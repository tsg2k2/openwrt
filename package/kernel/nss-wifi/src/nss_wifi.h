/* SPDX-License-Identifier: GPL-2.0-only */
/* The NSS Wi-Fi service's instance: the device's state and each engine's (nss_*.c). */
#ifndef NSS_WIFI_H
#define NSS_WIFI_H

/* vdev_type in a TDEV entry's lmac word (bits 23:16): ath11k's WMI_VDEV_TYPE_* */
#define NSS_TDEV_TYPE_AP	1u
#define NSS_TDEV_TYPE_STA	2u

#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/remoteproc.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/soc/qcom/nss_abi.h>
#include "nss_tables.h"
#include "nss_own.h"
#include "nss_exc.h"
#include "nss_wifi_flow.h"

struct dentry;
struct device;
struct device_node;
/* a radio's lane, from the device tree */
struct nss_wifi_lane_dt {
	struct device_node *wifi;
	u32 radio;
	int tcl;		/* < 0: counted from the device's last ring (-1 = the last) */
	bool pci;
	u32 spare;		/* extra RX buffers for the radio's refill pool (band default) */
};

/* the lane watchdog's view of one lane: every lane the service can stage is watched */
#define LANEWD_LANES		((int)NSS_DL_LANES_MAX)
struct lanewd_lane {
	u32 nowt;		/* the clock at the last change */
	unsigned long seen;	/* jiffies of that change */
	u32 frozen_ms;
	u32 nent;		/* its EDMA RX ring's depth (a power of two), set when it is staged */
	u32 queued;		/* DL frames waiting in that ring at the last look */
	u32 events;
	bool live;		/* its clock has been seen moving */
	bool stalled;
};

/*
 * The firmware's perf meter, unwrapped: its per-lane rows are u32 counts of the NSS 25 MHz clock
 * (they wrap every ~171 s) and of frames. The lane watchdog samples them every LANEWD_PERIOD_MS and
 * adds the deltas here, so these only grow: a firmware restart re-primes rather than going back.
 */
struct nss_wifi_lane_perf {
	u32 nowt, idlet, waitt, ul, dl;		/* the last sample */
	bool primed;
	u64 clock, idle, wait;			/* NSS clock ticks */
	u64 ul_frames, dl_frames;
};

#define WBM_RELAY_LANES	4

/*
 * The service's state: one instance, bound to the qcom,ipq8074-nss-wifi device at probe. The
 * ath11k provider ops, qca_ppe's ops and the module parameters reach it through nw.
 */
struct nss_wifi {
	/*
	 * The region map and the mailbox field offsets come from nss_abi*.h. The contract gives
	 * offsets; the region's base comes from the DT (nss_abi_region(), resolved once at init,
	 * which refuses to load without it). DDR_PA is that base, so every `DDR_PA + NSS_*_OFF`
	 * below is an address the DT chose, not one compiled in.
	 */
	phys_addr_t nss_base;
	/*
	 * the region lanes' downlink frame pools (ABI 3.5): the service node's memory-region, cut
	 * into NSS_DL_POOL_SLICES slices of pool_slice bytes (nss_wifi_pool_region); pool_pa 0 =
	 * the DT names none, and the fallback area of the NSS region holds them
	 */
	phys_addr_t pool_pa;
	u32 pool_slice;
	u32 pool_nslices;	/* whole slices the pool region holds (>= NSS_DL_POOL_SLICES: a spare one for a PCIe lane) */

	/*
	 * uplink: max EDMA-TX injects in flight per lane (MBF_UL_INFLIGHT_CAP). Each one's buffer
	 * waits in the fw's in-flight record until TxCmpl (the inject is in place), so the record's
	 * depth, NSS_UL_INFL_N, bounds it.
	 */
	int ulcap;

	/*
	 * The lanes, one worker thread per radio, all staged in one arm: an unload between lanes
	 * would free a PCIe lane's pool while its EDMA RXFILL ring still holds pointers into it.
	 * The arrays below are indexed by staged lane (0-based; lane_of[] names its device-tree lane),
	 * except lanebuf and lanecap, the per-lane settings, which follow the device tree's order;
	 * every lane stages held, and the uplink arm sets dl_spsc once all are staged. The CR1000A:
	 * lanedev 0,0,1, lanetcl -2,-1,-1, lanepci 0,0,1 (5 GHz and 2.4 GHz on the SoC's two
	 * reserved TCL rings, 6 GHz on the QCN's).
	 */
	int lanes;
	int lanedev[4];
	int lanetcl[4];

	/*
	 * Lanes whose geometry entry was fully written by this arm: a partly staged firmware must
	 * never be handed the REO rings.
	 */
	int lanes_staged;

	/*
	 * each lane's egress AP (its radio's first; set at arm): a lane transmits with its own
	 * radio's AP context -- staged with another radio's vdev, the steer would send that radio's
	 * clients' downlink tagged for the wrong radio. qca_ppe's wifi_dl_vif_rings steers each
	 * AP's clients to its lane.
	 */
	int lane_ifindex[4];
	int lanecap[4];
	int lane_aql_us[4], lane_codel_us[4], lane_capmax[4], lane_sparse_tid[4];	/* (ABI 3.8) each device-tree lane's live queue
							 * targets and cap ceiling (0 = the image's) */
	int lanepci[4];

	/*
	 * A lane's downlink frame pool, in buffers. The downlink is BDP-limited: throughput tracks
	 * the in-flight window almost linearly at the low end (112 -> 378 Mbit/s, 224 -> 781), so
	 * the pool is the most the lane holds (parse_dt sets lane_buffers_max); the in-flight cap
	 * (lanecap) is what bounds the window.
	 */
	int lanebuf[4];
	int updev;		/* the devices with a lane: set at arm from the lanes' slots */

	/*
	 * the fw's reserved TCL ring and ath11k's own, mapped at staging so the status file can
	 * print a descriptor from each side by side
	 */
	void *dbg_tcl_fw, *dbg_tcl_host;
	u32 dbg_tcl_esz;

	/* this service's device: the uevents' source and the PCIe lane's pool's DMA device */
	struct device *nss_wifi_device;
	void *pcibuf_va;
	dma_addr_t pcibuf_dma;
	size_t pcibuf_sz;

	/*
	 * serialises the lazily-mapped status state (dbg_tcl_*), the param setters that write the
	 * mailbox through ul_mb0, and the exit path that unmaps it
	 */
	struct mutex nss_wifi_lock;
	int inj_ring;
	int fwlanes;	/* lanes + 1 (tid0 + one worker per lane): set at arm */
	bool wbm_relay_on;
	bool wbm_relay_irq;	/* the relay runs from the core's doorbell as well as the poll */
	bool n2h_sub;		/* nss_n2h_irq holds the core's doorbell (exceptions, relay) */
	bool tx_reserved;	/* the reserved TCL rings are the firmware's (ath11k_nss_tx_release at stop) */
	unsigned long tx_reserve_j;	/* jiffies of the first reserve ask of this arm (0: none pending) */
	u32 grant_hb;		/* the heartbeat when the grant was scheduled: it must have moved */
	int lane_tcl_ring[WBM_RELAY_LANES];	/* the TCL ring each lane bound */
	/*
	 * requirement (p): who writes the radios' ring pointers this arm. fw_rings latches the
	 * module parameter at the arm; lane_dbown[li] is what lane li's geometry hands the firmware
	 * (NSS_LG_DB_OWN_*), reo_fw_tp[slot] the REO rings whose tail the firmware writes (BIT(ring)).
	 * The relays leave those registers alone: one writer per register.
	 */
	bool fw_rings;
	u32 lane_dbown[WBM_RELAY_LANES];
	u32 lane_rxflags[WBM_RELAY_LANES];	/* ... and its rx_flags (ABI 3.5, NSS_LG_RX_*) */
	u32 lanes_wbm;		/* BIT(li): lane li bound a WBM completion ring (the relay needs one) */
	u32 reo_fw_tp[4];
	void __iomem *ul_mb0;		/* the core0 mailbox (DDR_PA + NSS_MB0_OFF) */
	u32 upinj_rings;	/* the inject rings staged (BIT(ring)), for the unload readout */
	bool nss_wifi_granted;	/* ath11k_nss_grant() accepted: the radios are the firmware's */

	/* the lanes' ring blocks, where the fw publishes each lane's counters */
	void __iomem *ul_ext;
	u32 ul_ext_len;		/* span of the map above -- travels with the pointer */

	/*
	 * the handoff region: dev0's REO relay slot (the fw's TP words) and HP bridge, for the REO-
	 * fill readout
	 */
	void __iomem *ul_relay;
	struct dentry *ul_dbg;	/* /sys/kernel/debug/nss-wifi */
	struct lanewd_lane lanewd[LANEWD_LANES];
	struct nss_wifi_lane_perf perf[LANEWD_LANES];
	char lane_phy[4][16];	/* per device-tree lane: its AP's wiphy at the last arm */
	/* the core clock governor (nss_dvfs_tick): the per-lane totals at the last window, the busiest
	 * lane's busy share of the last window and its running average (%), the rate level in force
	 * (an index into nss_dvfs_rates; -1 = not yet read), windows below the down threshold in a row,
	 * and how often it stepped */
	u64 dvfs_busy[LANEWD_LANES], dvfs_clock[LANEWD_LANES];
	unsigned int dvfs_pct, dvfs_avg, dvfs_hold_n, dvfs_ups, dvfs_downs;
	int dvfs_level;
	/* the steps of the table the clock tree honours, ascending (nss_dvfs_ladder, once per load) */
	unsigned long dvfs_rates[4];
	unsigned int dvfs_nlevels;
	u32 lanewd_hb;
	unsigned long lanewd_hb_seen;
	bool lanewd_hb_live, lanewd_core_dead;
	bool lanewd_core_up;	/* between the core's subdevice start and stop */
	struct rproc *nss_core_rproc;	/* the NSS core this service runs on (its parent) */
	bool lanewd_crash_reported;
	int lanewd_fb_state;
	unsigned int lanewd_events;
	struct delayed_work lanewd_work;

	struct nss_wifi_lane_dt lane_dt[4];
	int nss_wifi_nlanes;
	u32 fw_caps;			/* NSS_CAP_* of the image on the core (its resource table) */

	/*
	 * The staged lanes are contiguous -- the firmware counts its workers as the leading lane
	 * entries with a TCL ring -- so staged lane li runs the device tree's lane lane_of[li]. A
	 * device-tree lane whose radio has no AP when the arm stops waiting is left out
	 * (lanes_missing, a device-tree lane mask).
	 */
	int lane_of[4];
	u32 lanes_missing;
	u32 lanes_down;		/* of those, the lanes whose radio's firmware was down */
	unsigned long lane_wait_from;	/* jiffies: a lane was ready, another not; 0 = not waiting */

	/*
	 * A radio that can carry a lane and is not in the arm -- a missing lane's AP came up, or a
	 * device is back from a teardown (slots_torn, handoff slots) -- asks userspace for a re-arm
	 * (NSS_WIFI_STATE=rearm), once per load.
	 */
	struct delayed_work lane_watch;
	unsigned long slots_torn;	/* set_bit: two devices can tear down at once */
	spinlock_t lane_gone_lock;	/* MBF_LANE_GONE's read-modify-write, for the same reason */
	bool rearm_asked;
	bool nss_wifi_armed_ok;
	/*
	 * armed since ath11k's grant state was last reset: a core that crashed or was stopped
	 * under the arm clears armed_ok with the firmware's buffers still out
	 */
	bool nss_wifi_was_armed;

	/*
	 * the core was stopped under this service (a recovery, a sysfs stop): it stays down until
	 * the module is loaded again -- the restarted image has nothing staged
	 */
	bool nss_wifi_core_stopped;
	bool nss_wifi_unloading;	/* nss_wifi_stop(): the core's stop is the unload, not a crash */
	struct mutex nss_wifi_arm_lock;
	struct delayed_work nss_wifi_arm_work;
	bool nss_wifi_arm_wanted;
	bool nss_wifi_arm_failed;
	int nss_wifi_grant_tries;
	u8 lane_said[4];	/* why each lane is not ready, as last logged */

	/* copies of nss_wifi.c's templates, so each callback finds this instance (container_of) */
	struct notifier_block reboot_nb, netdev_nb;
	struct rproc_subdev subdev;

	/* the shutdown manifest, between the request and the reclaim (nss_stop.c) */
	struct nss_shutdown *sd;

	/*
	 * The two mailbox words only the host writes, mirrored: FASTPATH_EN and GO. The hot paths
	 * (every RX-error return, every refill decision, every flow arm) read the mirror, not the
	 * uncached mailbox. Zeroed with the firmware session (the arm, a core stop).
	 */
	u32 mb_fastpath, mb_go;

	/* the engines' state */
	struct nss_tables tbl;
	struct nss_own own;
	struct nss_exc exc;
	struct nss_flow flow;
};

void nss_wifi_lane_event(struct nss_wifi *nw);
void nss_wifi_pcie_hold(struct nss_wifi *nw, bool on);
void nss_wifi_lanes_gone(struct nss_wifi *nw, int slot);

/* the host-written mailbox words go through here, so the mirror never disagrees with DDR */
static inline void nss_mb_fastpath_set(struct nss_wifi *nw, void __iomem *mb, u32 v)
{
	writel(v, mb + MBF_FASTPATH_EN);
	WRITE_ONCE(nw->mb_fastpath, v);
}

static inline void nss_mb_go_set(struct nss_wifi *nw, void __iomem *mb, u32 v)
{
	writel(v, mb + MBF_GO);
	WRITE_ONCE(nw->mb_go, v);
}

static inline bool nss_mb_fastpath(const struct nss_wifi *nw)
{
	return READ_ONCE(nw->mb_fastpath) != 0u;
}

static inline bool nss_mb_granted(const struct nss_wifi *nw)
{
	return READ_ONCE(nw->mb_go) == NSS_GO_GRANT;
}

static inline void nss_mb_session_reset(struct nss_wifi *nw)
{
	WRITE_ONCE(nw->mb_fastpath, 0u);
	WRITE_ONCE(nw->mb_go, 0u);
}

#endif
