// SPDX-License-Identifier: GPL-2.0
/*
 * The NSS Wi-Fi offload service: boots its NSS core and arms the Wi-Fi datapath on it.
 *
 * The core is a remoteproc (qcom_nss_rproc); this service is a child of the core's node. Probe
 * boots the core with the image its device tree names and registers a subdevice for the core's
 * start and stop (the image's resource table is checked before the release; a stop hands the
 * radios back first). Once every lane's radio has an AP up, the arm:
 *
 *   stages the downlink lanes   each one's reserved TCL/WBM ring, EDMA RXDESC/RXFILL rings,
 *                               frame pool and lane geometry entry; the firmware does not
 *                               start until the uplink is armed
 *   arms the uplink             the REO / refill geometry of every offloaded device, the
 *                               per-lane EDMA-TX inject rings, the exception and rx-error
 *                               return rings, the flow set -- and sets dl_spsc, the
 *                               firmware's config-ready flag
 *
 * and then grants the radios to the firmware (ath11k_nss_grant). For the life of the offload it
 * runs the downlink relay (in ath11k), the lane watchdog (with the opt-in fallback), the
 * ring-ownership map and nss-wifi/status. From the grant the module pins itself: an unload
 * under a grant hangs the SoC. The read-only probes are the separate nss-diag module.
 */
#include <linux/qca_edma_nss.h>	/* the EDMA rings this module stages are the fw's, not qca_edma's */
#include <linux/module.h>
#include <linux/io.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/dma-mapping.h>
#include <linux/platform_device.h>
#include <linux/ktime.h>
#include <linux/jiffies.h>
#include <linux/sched.h>
#include <linux/kthread.h>
#include <linux/reboot.h>
#include <linux/netdevice.h>
#include <net/cfg80211.h>	/* a lane radio's band */
#include <linux/math64.h>
#include <linux/log2.h>
#include <linux/debugfs.h>	/* the full readout: /sys/kernel/debug/nss-wifi/status */
#include <linux/uaccess.h>	/* ring_irq debugfs write (event-wake experiment) */
#include <linux/seq_file.h>
#include <linux/regmap.h>
#include <linux/mutex.h>
#include <linux/ioport.h>	/* region_intersects: is a handoff address system RAM? */
#include <linux/of_address.h>
#include <linux/remoteproc.h>		/* the core this service runs on */
#include <linux/soc/qcom/nss_abi.h>		/* shared host<->fw ABI: region map + mbox field offsets */
#include <linux/soc/qcom/nss_abi_rsc.h>		/* what the image says it is (NSS_RSC_SERVICE) */
#include <linux/soc/qcom/nss_wifi_ath11k.h>	/* the ath11k calls */
#include <linux/soc/qcom/nss_wifi_ppe.h>	/* what qca_ppe asks of this service */
#include <linux/soc/qcom/nss_rproc.h>	/* the core's doorbell to the host */
#include "nss_wifi_flow.h"
#include "nss_tables.h"
#include "nss_own.h"
#include "nss_exc.h"
/* the PPE belongs to the in-kernel qca_ppe driver: its register map */
#include "qca_ppe.h"
#include "nss_wifi.h"
#include "nss_wifi_util.h"
#include "nss_stop.h"

/*
 * Reserve before staging (RING-OWNERSHIP 3.4). Staging snapshots the reserved TCL ring's live HP
 * as the lane's inject seed, so ath11k must have stopped producing into the ring and its own
 * frames there must have completed first: otherwise the lane adopts a moved HP at its first
 * inject and refuses the host frames' completions as aliens, and those skbs never complete.
 * ath11k reports the latch + drain verdict. Polled, not waited for: the arm work holds the arm
 * lock, which a core stop and the sysfs knobs take, so it asks once per pass and comes back
 * (-EAGAIN) until the rings drained or STAGE_TCL_DRAIN_MS passed since the first ask.
 */
#define STAGE_TCL_DRAIN_MS	35000u	/* > ath11k's own 30 s drain backstop */
#define STAGE_TCL_POLL_MS	50u

static int stage_reserve_tcl(struct nss_wifi *nw)
{
	if (!nw->tx_reserve_j)
		nw->tx_reserve_j = jiffies;
	nw->tx_reserved = true;	/* latched from the first ask, drained or not */
	if (ath11k_nss_tx_reserve_for_stage()) {
		pr_info("stage: TCL reservation latched and drained -- the live HP snapshot is final\n");
		nw->tx_reserve_j = 0;
		return 0;
	}
	if (time_before(jiffies, nw->tx_reserve_j + msecs_to_jiffies(STAGE_TCL_DRAIN_MS)))
		return -EAGAIN;
	pr_err("stage: host TX still in flight on the reserved TCL rings after %u ms -- REFUSING to stage\n",
	       STAGE_TCL_DRAIN_MS);
	nw->tx_reserve_j = 0;
	return -ETIMEDOUT;
}

static struct nss_wifi *nss_wifi_inst;
/* nss_wifi_inst against the module-parameter setters, which can run before probe or during remove */
static DEFINE_MUTEX(nss_wifi_inst_lock);

static void nss_wifi_lane_watch_fn(struct work_struct *work);

static int nss_wifi_state_init(struct nss_wifi *w)
{
	int i;

	w->ulcap = 32;
	for (i = 0; i < 4; i++) {
		w->lanedev[i] = -1;
		w->lanetcl[i] = -1;
		w->lanebuf[i] = 1023;
		w->lane_tcl_ring[i] = -1;
	}
	mutex_init(&w->nss_wifi_lock);
	mutex_init(&w->nss_wifi_arm_lock);
	spin_lock_init(&w->lane_gone_lock);
	INIT_DELAYED_WORK(&w->lane_watch, nss_wifi_lane_watch_fn);
	nss_tables_setup(w);
	nss_own_setup(w);
	return nss_exc_setup(w);
}

/* the instance goes: its lanes' device-tree references with it */
static void nss_wifi_inst_free(void)
{
	struct nss_wifi *w;
	int n;

	mutex_lock(&nss_wifi_inst_lock);
	w = nss_wifi_inst;
	nss_wifi_inst = NULL;
	mutex_unlock(&nss_wifi_inst_lock);
	if (!w)
		return;
	for (n = 0; n < ARRAY_SIZE(w->lane_dt); n++)
		of_node_put(w->lane_dt[n].wifi);
	nss_exc_teardown(w);
	kfree(w);
}
static void ringmap_begin(struct nss_wifi *nw, u32 core);
static void ringmap_or(struct nss_wifi *nw, u32 core, size_t off, u32 bits);
#define RINGMAP_OR(nw, core, field, bits) \
	ringmap_or((nw), (core), offsetof(struct nss_ring_map, field), (bits))

/* the region's base, the DT's (nss_abi_region()): every DDR_PA + NSS_*_OFF is an address it chose */
#define DDR_PA		((u32)nw->nss_base)
#define DDR_SPAN	NSS_REGION_MIN_SZ	/* 16MB: both cores' halves */
#define MB0_OFF		NSS_MB0_OFF	/* NSS0 mailbox = 0x40210000 */
#define MB1_OFF		NSS_MB1_OFF	/* NSS1 mailbox = 0x40a10000 */
/*
 * The exception ring (the host stages base/capmask, the fw produces {buf_pa, len}, ath11k's drain
 * consumes) and the rx-error return ring (rbr: ath11k produces, the fw's rbr_reclaim consumes),
 * both carved from the region map inside the window ath11k's drain maps. The rbr carve ends
 * exactly where the live buf_table begins.
 */
#define EXC_RING_PA	(DDR_PA + NSS_RGN_EXC_OFF)
#define EXC_RING_OFF	(NSS_RGN_EXC_OFF - NSS_MB0_OFF)	/* from mb0 */
/*
 * The whole carve: the ring bounds the exception path per host drain tick, and a guest SSID
 * excepts every frame (at 256 it lost half its uplink at ~13 k frames/s, router idle).
 */
#define EXC_RING_SLOTS	1024u				/* power of two; capmask = SLOTS-1 */
#define EXC_RING_CAPMASK (EXC_RING_SLOTS - 1u)
static_assert(EXC_RING_SLOTS * NSS_EXC_ENT_SZ <= NSS_RGN_EXC_SZ,
	      "exc ring overflows its region carve");
#define RBR_RING_PA	(DDR_PA + NSS_RGN_RBR_OFF)
#define RBR_RING_OFF	(NSS_RGN_RBR_OFF - NSS_MB0_OFF)	/* from mb0 */
#define RBR_RING_SLOTS	NSS_RBR_SLOTS			/* power of two; capmask = SLOTS-1 */
#define RBR_RING_CAPMASK (RBR_RING_SLOTS - 1u)
static_assert(RBR_RING_SLOTS * NSS_RBR_ENT_SZ <= NSS_RGN_RBR_SZ,
	      "rbr ring overflows its region carve");
static_assert((RBR_RING_SLOTS & (RBR_RING_SLOTS - 1u)) == 0u,
	      "rbr slots must be a power of two (ath11k masks the head with capmask)");
#define EXT_PA		(DDR_PA + NSS_LANE_PAGE_OFF)
/*
 * the lane geometry table: up to 4 lanes of NSS_LANE_GEOM_W words (the fw finds it through
 * MB->dl_lane_geom)
 */
#define NSS_DL_LANE_GEOM_PA	(DDR_PA + NSS_RGN_LANEGEOM_OFF)

#define EDMA_RSIZE		128u	/* inject ring entries (its SIZE and inj_capmask) */
#define EDMA_RXFILL_BUF_SIZE_MASK 0x3fffu	/* the fill descriptor's size field (qca_edma.h's, private) */

/*
 * The stamp has to reach this translation unit: nss_abi.h defines it to 0 when the build did not
 * pass it, and a 0 stamp is a module the arm refuses -- a runtime failure for a build mistake.
 */
_Static_assert((unsigned int)NSS_ABI_STAMP != 0u,
	       "NSS_ABI_STAMP did not reach the compiler -- kbuild dropped the -D (see src/Makefile)");

/*
 * Both builds bake NSS_ABI_STAMP, the md5 of the contract headers (gen.sh for the fw, the package
 * Makefile here); the fw publishes its own at MBF_ABI_STAMP. This catches the artifact: an image
 * built against another contract.
 */
static bool nss_abi_ok(struct nss_wifi *nw, void __iomem *mb0, const char *rig)
{
	u32 fw = readl(mb0 + MBF_ABI_STAMP);
	u32 fw_lanes = readl(mb0 + MBF_FW_LANES);

	if (fw != (u32)NSS_ABI_STAMP) {
		pr_err("%s: fw ABI stamp 0x%08x != host 0x%08x -> REFUSING to arm (the image and the host were built against different contract revisions)\n",
		       rig, fw, (u32)NSS_ABI_STAMP);
		return false;
	}
	{
		/*
		 * The contract version: another major is a different contract, refused; a lower
		 * minor lacks words this host may read (they read as 0), tolerated with a warning.
		 */
		u32 ver = readl(mb0 + MBF_ABI_VERSION);

		if (NSS_ABI_MAJOR_OF(ver) != NSS_ABI_VERSION_MAJOR) {
			pr_err("%s: fw ABI version %u.%u, host %u.%u -> REFUSING to arm (a different contract major)\n",
			       rig, NSS_ABI_MAJOR_OF(ver), NSS_ABI_MINOR_OF(ver),
			       NSS_ABI_VERSION_MAJOR, NSS_ABI_VERSION_MINOR);
			return false;
		} else if (NSS_ABI_MINOR_OF(ver) < NSS_ABI_VERSION_MINOR) {
			pr_warn("%s: fw ABI version %u.%u is older than the host's %u.%u: the words it lacks read as 0\n",
				rig, NSS_ABI_MAJOR_OF(ver), NSS_ABI_MINOR_OF(ver),
				NSS_ABI_VERSION_MAJOR, NSS_ABI_VERSION_MINOR);
		}
		if (!(readl(mb0 + MBF_FW_BUILD) & NSS_FWB_SVC_WIFI) && ver)
			pr_warn("%s: this firmware does not advertise the Wi-Fi datapath service (fw_build bit3)\n", rig);
	}
	if (fw_lanes < (u32)nw->fwlanes) {	/* fewer workers than lanes; more is fine: the rest park */
		pr_err("%s: fw LANE_COUNT %u < %u (tid0 + one worker per device-tree lane) -> REFUSING to arm\n",
		       rig, fw_lanes, (u32)nw->fwlanes);
		return false;
	}
	return true;
}

/*
 * A register address out of TXGEOM (a ring's head or tail pointer register) must be a 4-aligned
 * address below the NSS DDR base; anything else (notably the 0xa5a5a5a5 poison an unwritten lane
 * entry reads back as) is refused before it reaches the firmware. This module never maps one:
 * ath11k writes and reads its own registers (ath11k_nss_dl_relay_start, ath11k_nss_tcl_hp), and
 * the firmware rings only the SoC's WCSS window (NSS_SOC_MMIO_LO..HI), refusing anything else.
 */
static inline bool nss_soc_mmio(u32 pa)
{
	return pa >= NSS_SOC_MMIO_LO && pa < NSS_SOC_MMIO_HI;
}

static bool wbm_tp_pa_sane(struct nss_wifi *nw, u32 pa)
{
	return pa && pa != 0xffffffffu && !(pa & 3u) && pa < DDR_PA;
}

/*
 * A ring or shadow address out of TXGEOM must be ath11k's dma_alloc memory, i.e. system RAM, the
 * whole span of it. TXGEOM lives in no-map DDR that survives a warm reboot, so it can name last
 * boot's ring. u64 throughout: the length is a product of two untrusted words.
 */
static bool nss_sysram_ok(u64 pa, u64 len)
{
	if (!pa || !len || pa + len < pa || pa + len > 0x100000000ull)
		return false;
	return region_intersects(pa, len, IORESOURCE_SYSTEM_RAM, IORES_DESC_NONE) ==
	       REGION_INTERSECTS;
}

/*
 * Requirement (p): the firmware writes every radio's ring pointers itself -- the lanes' TCL heads
 * and WBM tails, the REO destination rings' tails -- the 6 GHz QCN9074's PCIe BAR included, as the
 * OEM's does (osif_nss_wifili hands its NSS firmware the BAR base and every ring's register
 * address). fw_rings=N puts the ath11k relays back on them. Read at each arm.
 */
static bool fw_rings = true;
module_param(fw_rings, bool, 0644);
MODULE_PARM_DESC(fw_rings, "the firmware writes the radios' TCL heads, WBM tails and REO tails itself, PCIe BAR included (default Y; N = ath11k relays them); read at arm");

/*
 * The lanes' RXDESC rings in the NSS IMEM (on-chip SRAM, 0x38000000) instead of each lane's DDR
 * block: the firmware reads every descriptor uncached, 103 ns from IMEM vs 169 ns from DDR
 * (FINDINGS-11); the RXFILL ring likewise for its writes. Measured (2026-10-17): PPE q8 drops about
 * halved, downlink cost per frame -3..-12 %. The firmware adopts the ring bases the EDMA is given
 * and parks a lane whose base is neither carve, or whose depth its carve does not hold (nss
 * dl_config, park 0xf9 / 0xf8; 0xfa = a pool window outside DRAM); an image says it
 * does with NSS_CAP_IMEM_RINGS. An older one computes the DDR block itself, so it is never given
 * IMEM rings, whatever this asks. Read at arm.
 */
static int dl_imem = -1;
module_param(dl_imem, int, 0644);
MODULE_PARM_DESC(dl_imem, "the lanes' rings in NSS IMEM: -1 = both when the image supports it (default), 0 = DDR, 1 = RXDESC, 2 = RXFILL, 3 = both; read at arm");
#define DL_IMEM_RXDESC	1u
#define DL_IMEM_RXFILL	2u

/*
 * A PCIe radio's frame pool in the pool region's spare slice (ipq8074-nss.dtsi sizes the region
 * for three lanes), not a dma_alloc: an allocation without CMA gets 4 MB, 2047 buffers, which
 * under the lane's in-flight cap leaves it no backlog and a near-empty fill ring, so every sender
 * burst stops the EDMA and overflows the lane's PPE queue. The QCN9074 DMAs from the slice (the
 * NSS region, which holds the image, it must not). N, or a region without a spare slice: the
 * dma_alloc pool.
 */
static bool pci_pool_region = true;
module_param(pci_pool_region, bool, 0444);
MODULE_PARM_DESC(pci_pool_region, "a PCIe lane's frame pool in the pool region's spare slice, not a 4 MB dma_alloc (default Y)");

static bool nss_pci_pool_in_region(const struct nss_wifi *nw)
{
	return pci_pool_region && nw->pool_pa && nw->pool_nslices > NSS_DL_POOL_SLICES;
}

/* which of a lane's rings go to IMEM: what dl_imem asks, and only for an image that adopts them */
static u32 dl_imem_rings(const struct nss_wifi *nw)
{
	u32 want = dl_imem < 0 ? (DL_IMEM_RXDESC | DL_IMEM_RXFILL) : ((u32)dl_imem & (DL_IMEM_RXDESC | DL_IMEM_RXFILL));

	return (nw->fw_caps & NSS_CAP_IMEM_RINGS) ? want : 0u;
}

/*
 * Lane li (the firmware's index) takes the deep IMEM carve (ABI 3.7, NSS_CAP_DEEP_RINGS): rings of up
 * to NSS_DL_NENT_MAX_DEEP entries, one NSS_IMEM_DEEP_STRIDE per lane. Both of its rings must be in
 * IMEM (a DDR ring stays NSS_DL_NENT_MAX deep), the image must say it takes that layout, and the lane
 * must be one the IMEM has a deep carve for. An image without the bit keeps the 3.6 layout it checks.
 */
static bool nss_lane_deep(const struct nss_wifi *nw, int li)
{
	return dl_imem_rings(nw) == (DL_IMEM_RXDESC | DL_IMEM_RXFILL) &&
	       (nw->fw_caps & NSS_CAP_DEEP_RINGS) && li >= 0 && (u32)li < NSS_IMEM_DEEP_LANES;
}

/*
 * The downlink's DSCP -> 802.11 TID map (ABI 3.4 MBF_DSCP_TID). The native path classifies in
 * mac80211 with the AP's QoS map (cfg80211_classify8021d); the firmware must pick the same TID
 * for the same frame. OpenWrt's hostapd sets this map by default; the init script passes the
 * AP's iw_qos_map_set. Syntax as hostapd's qos_map_set: [DSCP,UP]* exception pairs, then 8
 * low,high DSCP ranges for UP 0..7 (255,255 = none). Empty = no QoS map: the RFC 8325 default.
 */
static char *qos_map = "0,0,2,16,1,1,255,255,18,22,24,38,40,40,44,46,48,56";
module_param(qos_map, charp, 0644);
MODULE_PARM_DESC(qos_map, "the AP's QoS map (hostapd qos_map_set syntax) the downlink's TID follows; empty = RFC 8325 default; read at arm");

/* RFC 8325's default and its section-4 exceptions, as cfg80211_classify8021d (6-bit DSCP) */
static u32 nss_dscp_rfc(u32 d6)
{
	switch (d6) {
	case 10: case 12: case 14: case 16:
		return 0;
	case 18: case 20: case 22:
		return 3;
	case 24: case 26: case 28: case 30:
		return 4;
	case 44: case 46:
		return 6;
	case 48:
		return 7;
	}
	return d6 >> 3;
}

/* Resolve qos_map into 8 words of 4-bit TIDs; false = no usable map (the RFC default applies) */
static bool nss_dscp_table(u32 *w)
{
	int v[58], n = 0, ex, i, d;
	const char *p = qos_map;

	if (!p || !*p)
		return false;
	while (*p && n < (int)ARRAY_SIZE(v)) {
		char *end;
		long x = simple_strtol(p, &end, 10);

		if (end == p)
			return false;
		v[n++] = (int)x;
		p = end;
		if (*p == ',')
			p++;
		else if (*p && !isspace(*p))
			return false;
		while (isspace(*p))	/* a sysfs write's newline */
			p++;
	}
	if (*p || n < 16 || (n - 16) % 2)
		return false;
	ex = (n - 16) / 2;
	memset(w, 0, NSS_DSCP_TID_WORDS * sizeof(*w));
	for (d = 0; d < 64; d++) {
		u32 up = nss_dscp_rfc((u32)d);
		bool hit = false;

		for (i = 0; i < ex && !hit; i++)
			if (v[2 * i] == d) {
				up = (u32)v[2 * i + 1] & 7u;
				hit = true;
			}
		for (i = 0; i < 8 && !hit; i++)
			if (d >= v[2 * ex + 2 * i] && d <= v[2 * ex + 2 * i + 1]) {
				up = (u32)i;
				hit = true;
			}
		w[d / 8] |= up << ((d % 8) * 4);
	}
	return true;
}

/* a register the firmware will write itself (the same windows its own guard admits) */
static bool nss_fw_ringable(u32 pa)
{
	if (!pa || (pa & 3u))
		return false;
	return nss_soc_mmio(pa) || (pa >= NSS_PCIE_MMIO_LO && pa < NSS_PCIE_MMIO_HI);
}

/*
 * No firmware write to a PCIe register from here until the next arm clears it: a PCIe device is
 * about to power down (reboot, teardown), and a BAR access after that is an SError. Every lane
 * reads the word with GO at the top of each pass, and a pass is under a millisecond (an idle lane
 * waits on the core's tick, 1 ms at most), so 3 ms covers the pass that read it clear.
 */
/*
 * The lanes of a device that tore down drain and drop from now on (MBF_LANE_GONE): their buffers
 * stranded in the dead radio would otherwise empty their RXFILL rings, and the EDMA's one RX engine
 * waiting on such a ring stops every RX ring, the host's own included. Until the next arm.
 */
void nss_wifi_lanes_gone(struct nss_wifi *nw, int slot)
{
	u32 m = 0;
	int li;

	if (!nw->ul_mb0)
		return;
	for (li = 0; li < WBM_RELAY_LANES && li < (int)ARRAY_SIZE(nw->lanedev); li++)
		if (li < nw->lanes_staged && nw->lanedev[li] == slot)
			m |= BIT(li);
	if (!m)
		return;
	spin_lock(&nw->lane_gone_lock);
	writel(readl(nw->ul_mb0 + MBF_LANE_GONE) | m, nw->ul_mb0 + MBF_LANE_GONE);
	wmb();
	spin_unlock(&nw->lane_gone_lock);
	pr_warn("nss-wifi: lane(s) %#x lost their radio (slot %d): they drain and drop until the next arm\n",
		m, slot);
}

void nss_wifi_pcie_hold(struct nss_wifi *nw, bool on)
{
	if (!nw->ul_mb0)
		return;
	writel(on ? 1u : 0u, nw->ul_mb0 + MBF_PCIE_HOLD);
	wmb();	/* out to the core before the wait */
	if (on)
		usleep_range(3000, 4000);
}

/*
 * The same for every other physical address this module takes out of the mailbox or the geometry
 * tables and maps. They live in no-map reserved DDR, which survives a warm reboot: the mailbox can
 * hold a previous session's values, or garbage that happens to carry the right magic, and a status
 * read would then map an arbitrary physical address. Range-check the value before any arithmetic.
 */
/* a DDR address (ring/table/shadow) */
static bool nss_dram_pa_sane(struct nss_wifi *nw, u32 pa, u32 len)
{
	return pa && pa != 0xffffffffu && !(pa & 3u) &&
	       pa >= DDR_PA && len && pa <= 0xffffffffu - len;
}

/* inside OUR reserved carve */
static bool nss_region_pa_sane(struct nss_wifi *nw, u32 pa, u32 len)
{
	return nss_dram_pa_sane(nw, pa, len) &&
	       pa >= DDR_PA && pa + len <= DDR_PA + DDR_SPAN;
}

/*
 * The downlink relay, for fw_rings=N (requirement p: by default the firmware writes these
 * registers itself and no relay starts): ath11k writes the WBM tails (and a PCIe lane's TCL
 * head) the firmware publishes; without it the WCSS sees a lane's completion ring full after one
 * lap and stops completing (ath11k_nss_dl_relay_start). Started once a lane is staged with its
 * WBM ring.
 */

/*
 * The core's doorbell (hard interrupt). One subscriber per core, so one dispatcher for every
 * reason the firmware rings it: a relayed lane published a new head or tail (fw_rings=N), or an
 * exception landed in a ring the host had drained. Subscribed while the firmware runs
 * (nss_n2h_sub at the uplink arm, nss_n2h_unsub when the core stops).
 */
static void nss_n2h_irq(void *arg)
{
	struct nss_wifi *nw = arg;

	if (READ_ONCE(nw->wbm_relay_irq))
		ath11k_nss_dl_relay_kick();
	nss_exc_kick_irq(nw);
}

static int nss_n2h_sub(struct nss_wifi *nw)
{
	int rc;

	if (nw->n2h_sub)
		return 0;
	rc = nw->nss_core_rproc ?
	     qcom_nss_doorbell_subscribe(nw->nss_core_rproc, nss_n2h_irq, nw) : -ENODEV;
	nw->n2h_sub = !rc;
	if (rc)
		pr_warn("nss-wifi: no core doorbell (%d): an idle exception ring waits for the relay tick\n",
			rc);
	return rc;
}

static void nss_n2h_unsub(struct nss_wifi *nw)
{
	if (!nw->n2h_sub)
		return;
	qcom_nss_doorbell_unsubscribe(nw->nss_core_rproc);	/* waits out a handler in flight */
	nw->n2h_sub = false;
}

static void wbm_relay_start(struct nss_wifi *nw)
{
	struct ath11k_nss_dl_lane l[WBM_RELAY_LANES];
	int n, nl = min(nw->lanes > 0 ? nw->lanes : nw->lanes_staged, WBM_RELAY_LANES), rc;

	int relayed = 0;

	if (!nw->ul_mb0)
		return;
	for (n = 0; n < nl; n++) {
		l[n].slot = nw->lanedev[n];
		l[n].tcl_ring = nw->lane_tcl_ring[n] < 0 ? 0xff : (u8)nw->lane_tcl_ring[n];
		if (nw->lane_dbown[n]) {	/* the firmware writes this lane's pointers: no words */
			l[n].wbm_tp_word = NULL;
			l[n].tcl_hp_word = NULL;
			continue;
		}
		/* lane n runs as HW thread NSS_GOACK_HWTID_FIRST + n: its rows in the mailbox */
		l[n].wbm_tp_word = nw->ul_mb0 + NSS_CRUMB_WBMTP + ((u32)n + NSS_GOACK_HWTID_FIRST) * 4u;
		l[n].tcl_hp_word = nw->ul_mb0 + NSS_CRUMB_TCLHP + ((u32)n + NSS_GOACK_HWTID_FIRST) * 4u;
		relayed++;
	}
	if (!relayed) {
		pr_info("wbm-relay: none -- the firmware writes every lane's TCL head and WBM tail itself (%d lane(s))\n", nl);
		return;
	}
	rc = ath11k_nss_dl_relay_start(l, nl);
	if (rc) {
		pr_err("wbm-relay: ath11k refused the downlink relay (%d)\n", rc);
		return;
	}
	nw->wbm_relay_on = true;
	/* the firmware rings the core's doorbell when it publishes a PCIe lane's head or tail: the
	 * relay then runs from the interrupt, and the poll falls back to its 5 ms cadence
	 */
	rc = nss_n2h_sub(nw);
	WRITE_ONCE(nw->wbm_relay_irq, !rc);
	ath11k_nss_dl_relay_irq(nw->wbm_relay_irq);
	pr_info("wbm-relay: ath11k relays %d lane(s): WBM tails and PCIe TCL heads, %s\n", nl,
		nw->wbm_relay_irq ? "from the firmware's doorbell (poll every 5 ms behind it)" :
		"polled (SoC ~5 ms, PCIe ~1 ms)");
}

static void wbm_relay_stop(struct nss_wifi *nw)
{
	if (!nw->wbm_relay_on)
		return;
	WRITE_ONCE(nw->wbm_relay_irq, false);	/* the doorbell stays subscribed for the exceptions */
	ath11k_nss_dl_relay_stop();
	nw->wbm_relay_on = false;
}

/*
 * The fw's idle nss_pass cadence must stay far under the host's F1.2 freeze window, or F1.2 flaps
 * engage/recover (a 1024-pass cadence lost ~30 ms of a 100 ms window). Asserted here, not in the
 * contract header, which is hashed into the ABI stamp. A floor of 20x (50x documented): it bounds
 * the hazard without pinning the tuning.
 */
#define NSS_IDLE_PASS_US	30u		/* measured idle pass cost; the ratio rests on it */
static_assert(NSS_PASS_IDLE_CADENCE * NSS_IDLE_PASS_US * 20u <= NSS_OWN_FREEZE_MS * 1000u,
	      "fw idle nss_pass cadence is too close to the host F1.2 freeze window -- "
	      "F1.2 will flap engage/recover; lower NSS_PASS_IDLE_CADENCE");

/*
 * Per-lane views: each region is its own type, and every view carries its span.
 *   - Distinct types: a counter offset cannot reach a ring view; the compiler rejects it (the
 *     firmware's ring_h rule, ported). Ring and counter offsets indexing the wrong mapping once
 *     wrote past an IMEM ring and panicked the box.
 *   - The span travels with the pointer: an offset past the mapping is a WARN_ONCE and a dropped
 *     access instead of a fault. Types cannot catch a runtime offset.
 */
struct ringv  { void __iomem *p; u32 len; };	/* RXDESC ring: DDR, or IMEM under imemrings */
struct rfillv { void __iomem *p; u32 len; };	/* RXFILL ring: follows the RXDESC placement */
struct ctrv   { void __iomem *p; u32 len; };	/* per-lane COUNTER block: ALWAYS DDR */

static inline bool view_ok(const char *what, u32 off, u32 len)
{
	return !WARN_ONCE(off + 4u > len,
			  "nss-wifi: %s offset 0x%x runs past a 0x%x-byte view -- access DROPPED "
			  "(this is the ring/counter view confusion that panicked the box)\n",
			  what, off, len);
}

static inline void ctr_wr(struct ctrv v, u32 off, u32 val)
{
	if (view_ok("counter", off, v.len))
		writel(val, v.p + off);
}

static inline u32 ctr_rd(struct ctrv v, u32 off)
{
	return view_ok("counter", off, v.len) ? readl(v.p + off) : 0u;
}

static inline void ring_wr(struct ringv v, u32 off, u32 val)
{
	if (view_ok("rxdesc", off, v.len))
		writel(val, v.p + off);
}

static inline void rfill_wr(struct rfillv v, u32 off, u32 val)
{
	if (view_ok("rxfill", off, v.len))
		writel(val, v.p + off);
}

/*
 * stage_dl_lane - stage downlink worker lane li (logical lane L = li + 1):
 *   1. bind the lane to its radio (lanedev[li]);
 *   2. read that radio's reserved TCL + WBM ring geometry (ath11k's TXGEOM);
 *   3. publish the TX context and the PEER/TDEV resolve tables;
 *   4. carve the lane's RXDESC/RXFILL rings + frame pool, prefill RXFILL from the EDMA's
 *      live fetch index, start the rings, publish the lane's geom-table entry.
 * The lane is staged held, dl_spsc clear: the fw reads its uplink geometry once, at config-ready,
 * so the inject rings must be published before dl_spsc goes high, and the uplink arm sets it last.
 * Otherwise the engine latches an uplink config nobody has written yet, and the lanes reap REO and
 * inject into a null ring. Counted in lanes_staged.
 */
/* a staging that fails after its reserve: the rings go back before anything ran on them */
static void stage_unreserve(u32 ringid, u32 rfid)
{
	const struct qca_edma_nss_rings r = { .rxdesc = BIT(ringid), .rxfill = BIT(rfid) };

	qca_edma_nss_unreserve(&r);
}

/* ... and the PCIe pool it allocated: nothing has been handed to hardware yet */
static void stage_pool_free(struct nss_wifi *nw)
{
	if (!nw->pcibuf_va)
		return;
	dma_free_coherent(nw->nss_wifi_device, nw->pcibuf_sz, nw->pcibuf_va, nw->pcibuf_dma);
	nw->pcibuf_va = NULL;
}

static int lane_buffers_max(struct nss_wifi *nw, int n);
static phys_addr_t nss_wifi_pool_pa(struct nss_wifi *nw);

static void stage_dl_lane(struct nss_wifi *nw, void __iomem *ddr, int li,
			  const struct nss_lane_depth *d)
{
	const int dev = nw->lanedev[li];
	const bool pci_rgn = nw->lanepci[li] && nss_pci_pool_in_region(nw);	/* pci_pool_region */
	const bool pci = nw->lanepci[li] && !pci_rgn;	/* the pool is a dma_alloc of its own */
	const int ifx = nw->lane_ifindex[li];
	const u32 L = (u32)li + 1u;
	void __iomem *mb0 = ddr + MB0_OFF;
	u32 g_base = 0, g_nent = 0, g_esz = 0, g_rbm = 0, g_hpmmio = 0, g_tcltp = 0, memphys = 0;
	u32 w_base = 0, w_hp_pa = 0, w_nent = 0, w_esz = 0, w_tp_mmio = 0;	/* reserved WBM ring */
	u32 v_meta = 0, v_search = 0, v_ast = 0, v_lmac = 0;
	u32 live_hp;
	int devn, found = 0, v_found = 0, fdev = -1;

	if (!nss_abi_ok(nw, mb0, "stage"))
		return;
	/*
	 * MBF_GO is the ownership code's word (nss_own.c: the REO grant): never written here. A fw
	 * that owns the rings is not restaged under it; the arm stages before the grant (GO=0).
	 */
	if (readl(mb0 + MBF_GO) == NSS_GO_GRANT) {
		pr_err("stage: MBF_GO=GRANT -- the running fw holds the REO rings; restaging would rewrite the geometry under it. Revoke the offload first -- REFUSING to stage\n");
		return;
	}

	/* ---- the device's TX geometry (ath11k's TXGEOM) + vdev ctx ---- */
	for (devn = 0; devn < 4 && !found; devn++) {
		u32 *g = memremap((DDR_PA + NSS_TXGEOM_OFF) + devn * NSS_TXGEOM_SLOT, NSS_TXGEOM_SLOT, MEMREMAP_WC);
		u32 *v;

		if (!g)
			continue;
		if (dev >= 0 && devn != dev) {
			memunmap(g);
			continue;
		}
		if (g[NSS_W(nss_txgeom, magic)] == NSS_TXGEOM_MAGIC && g[NSS_W(nss_txgeom, n_tcl)] >= 1 &&
		    g[NSS_W(nss_txgeom, n_tcl)] <= NSS_TXGEOM_RINGS_MAX) {	/* 'NSTX', 1 <= n_tcl <= slot capacity */
			u32 ntcl = g[NSS_W(nss_txgeom, n_tcl)];
			/*
			 * the reserved ring this staging binds: ath11k reserves a device's last
			 * rings (the SoC's last two: host keeps TCL0), so the SoC's lanes bind
			 * 1 and 2, the QCN's its last
			 */
			u32 ti = nss_tcl_ring(nw->lanetcl[li], ntcl);
			u32 *e = &g[NSS_W(nss_txgeom, tcl) + ti * NSS_WSZ(nss_txgeom_tcl)];	/* NSS-owned reserved TCL ring (ath11k skips it) */
			u32 *e0 = &g[NSS_W(nss_txgeom, tcl)];						/* ring 0 = ath11k's own */

			nw->lane_tcl_ring[li] = (int)ti;	/* the ring bound: the relay and the ring map */
			g_base = e[NSS_W(nss_txgeom_tcl, base)];
			g_tcltp = e[NSS_W(nss_txgeom_tcl, tp_pa)];
			g_nent = e[NSS_W(nss_txgeom_tcl, nent)];
			g_esz = e[NSS_W(nss_txgeom_tcl, esize)];
			mutex_lock(&nw->nss_wifi_lock);	/* the status file maps the same pointers lazily */
			if (!nw->dbg_tcl_fw) {
				/*
				 * ath11k's dma_alloc rings are kernel RAM, which arm64's ioremap refuses:
				 * memremap them. (The no-map reserved region is the opposite case.)
				 */
				nw->dbg_tcl_esz  = g_esz;
				/* only map what is RAM right now (TXGEOM may be last boot's) */
				nw->dbg_tcl_fw   = nss_sysram_ok(g_base, 512) ?
					       memremap(g_base, 512, MEMREMAP_WB) : NULL;
				nw->dbg_tcl_host = nss_sysram_ok(e0[NSS_W(nss_txgeom_tcl, base)], 512) ?
					       memremap(e0[NSS_W(nss_txgeom_tcl, base)], 512, MEMREMAP_WB) : NULL;
				pr_info("stage: tcl diff maps fw=0x%08x->%p host=0x%08x->%p\n",
					g_base, nw->dbg_tcl_fw, e0[NSS_W(nss_txgeom_tcl, base)], nw->dbg_tcl_host);
			}
			mutex_unlock(&nw->nss_wifi_lock);
			g_rbm = e[NSS_W(nss_txgeom_tcl, rbm)];
			g_hpmmio = e[NSS_W(nss_txgeom_tcl, hp_mmio)];
			memphys = g[NSS_W(nss_txgeom, mem_phys)];
			found = 1;
			fdev = devn;
			pr_info("stage: dev %d TCL%u(reserved) base=0x%08x nent=%u esize=%u ring_id=%u rbm=%u hp_mmio=0x%08x memphys=0x%08x\n",
				devn, ti, g_base, g_nent, g_esz, e[NSS_W(nss_txgeom_tcl, ring_id)], g_rbm, g_hpmmio, memphys);
			{	/* the matching reserved WBM completion ring */
				u32 *we = &g[NSS_W(nss_txgeom, wbm) + ti * NSS_WSZ(nss_txgeom_wbm)];

				w_base = we[NSS_W(nss_txgeom_wbm, base)];
				w_hp_pa = we[NSS_W(nss_txgeom_wbm, hp_pa)];
				w_nent = we[NSS_W(nss_txgeom_wbm, nent)];
				w_esz = we[NSS_W(nss_txgeom_wbm, esize)];
				w_tp_mmio = we[NSS_W(nss_txgeom_wbm, tp_mmio)];
				pr_info("stage: dev %d WBM%u(reserved) base=0x%08x hp_pa=0x%08x nent=%u esize=%u ring_id=%u tp_mmio=0x%08x\n",
					devn, ti, w_base, w_hp_pa, w_nent, w_esz, we[NSS_W(nss_txgeom_wbm, ring_id)], w_tp_mmio);
			}
		}
		memunmap(g);
		if (!found)
			continue;
		v = memremap((DDR_PA + NSS_VDEV_OFF) + devn * NSS_VDEV_SLOT, NSS_VDEV_SLOT, MEMREMAP_WC);
		if (v) {
			if (v[NSS_W(nss_tdev, magic)] == NSS_VDEV_MAGIC && v[NSS_W(nss_tdev, count)] >= 1) {	/* 'TDEV', count>=1 */
				u32 nv = v[NSS_W(nss_tdev, count)], k;
				u32 *ve = NULL;

				if (nv > NSS_VDEV_MAX)
					nv = NSS_VDEV_MAX;

				/*
				 * The first VALID entry, not entry 0: a deleted vdev keeps its place in the
				 * table without the bit (tbl_vdev_down). With a lane AP named, take exactly
				 * its vdev. This is the lane's arm-time snapshot only: a radio with one AP
				 * takes that AP's current context from the table (lane_dl.c dl_vc_check),
				 * so a `wifi reload` that re-creates the vdev does not strand the lane.
				 */
				for (k = 0; k < nv; k++) {
					u32 *cand = &v[NSS_W(nss_tdev, e) + k * NSS_WSZ(nss_tdev_entry)];

					if (!(cand[NSS_W(nss_tdev_entry, info0)] & NSS_TDEV_INFO0_VALID))
						continue;
					/* a 4-address station's context sends everything to that station */
					if (((cand[NSS_W(nss_tdev_entry, lmac)] >> 16) & 0xffu) ==
					    ATH11K_NSS_VDEV_TYPE_WDS)
						continue;
					if (ifx > 0) {	/* lanevif: exactly that interface's vdev */
						if (cand[NSS_W(nss_tdev_entry, ifindex)] == (u32)ifx) {
							ve = cand;
							break;
						}
						continue;
					}
					if (!ve)
						ve = cand;
				}
				if (ve) {
					v_meta = ve[NSS_W(nss_tdev_entry, tcl_metadata)];
					v_search = ve[NSS_W(nss_tdev_entry, search)];
					v_ast = ve[NSS_W(nss_tdev_entry, ast)];
					v_lmac = ve[NSS_W(nss_tdev_entry, lmac)];
					v_found = 1;
					pr_info("stage: dev %d vdev%u tcl_meta=0x%08x search=0x%08x ast=0x%08x lmac=0x%08x\n",
						devn, ve[NSS_W(nss_tdev_entry, vdev_id)], v_meta, v_search, v_ast, v_lmac);
				} else {
					pr_warn("stage: dev %d TDEV count=%u but NO valid entry%s\n",
						devn, v[NSS_W(nss_tdev, count)], ifx > 0 ? " for that interface (an ath11k that does not publish the ifindex leaves 0)" : " (all stale?)");
				}
			}
			memunmap(v);
		}
	}
	if (!found || !v_found) {
		pr_err("stage: no TX handoff (patch 954 built+flashed? ath11k_nss_handoff=1? AP up + a vdev?)\n");
		return;
	}

	/*
	 * Reject implausible geometry (wrong stride, unpublished ring) before anything is written
	 * to g_base or rung at g_hpmmio: a garbage address there panics or wedges the box. hp_mmio
	 * must be in the WLAN register window [memphys, memphys + 16M) (the PCIe device publishes an
	 * effective memphys so its windowed BAR doorbell lands there); that the rings are RAM is
	 * checked below, with the rest of the table.
	 */
	if (g_nent == 0 || g_nent > 8192 || g_esz == 0 || g_esz > 32 ||
	    g_hpmmio < memphys || g_hpmmio >= memphys + 0x1000000u) {
		pr_err("stage: implausible TCL geometry base=0x%08x hp_mmio=0x%08x nent=%u esz=%u (memphys=0x%08x) -- ABORT (no inject)\n",
		       g_base, g_hpmmio, g_nent, g_esz, memphys);
		return;
	}

	/*
	 * A stale TXGEOM: the table lives in no-map DDR that survives a warm reboot, so a radio that
	 * failed to probe this boot leaves last boot's ring addresses there -- the WBM zeroing below
	 * would then memset arbitrary kernel RAM. Every address must be RAM (rings, shadows) or a
	 * register (doorbells) now, sizes are bounded and computed in u64, anything else refuses.
	 */
	{
		const char *why = NULL;

		if (!nss_sysram_ok(g_base, (u64)g_nent * g_esz * 4u))
			why = "TCL ring is not system RAM";
		else if (g_tcltp && !nss_sysram_ok(g_tcltp, 4) && !wbm_tp_pa_sane(nw, g_tcltp))
			why = "TCL TP shadow is neither RAM nor a live register";
		else if (!wbm_tp_pa_sane(nw, g_hpmmio))
			why = "TCL HP doorbell is neither WCSS MMIO nor a present PCI BAR";
		else if (w_base || w_nent || w_esz) {
			if (!w_nent || w_nent > 65536u)
				why = "WBM nent out of range (1..65536)";
			else if (w_esz != 8u || (w_base & 31u))
				/* the firmware consumes an entry with a cached line writeback (lane_wbm.c):
				 * an entry must be exactly one 32-B line, or the writeback clobbers its
				 * neighbour's fresh completion
				 */
				why = "WBM entries are not whole 32-byte lines (8 words, 32-aligned base)";
			else if (!nss_sysram_ok(w_base, (u64)w_nent * w_esz * 4u))
				why = "WBM ring is not system RAM";
			else if (w_hp_pa && !nss_sysram_ok(w_hp_pa, 4) && !wbm_tp_pa_sane(nw, w_hp_pa))
				why = "WBM HP shadow is neither RAM nor a live register";
			else if (w_tp_mmio && !wbm_tp_pa_sane(nw, w_tp_mmio))
				why = "WBM TP register is neither WCSS MMIO nor a present PCI BAR";
		}
		if (why) {
			pr_err("stage: dev %d TXGEOM refused: %s (tcl base=0x%08x nent=%u esz=%u hp=0x%08x tp=0x%08x; wbm base=0x%08x nent=%u esz=%u hp=0x%08x tp=0x%08x) -- a stale table from a previous boot? Is that radio probed? NOT staging\n",
			       fdev, why, g_base, g_nent, g_esz, g_hpmmio, g_tcltp,
			       w_base, w_nent, w_esz, w_hp_pa, w_tp_mmio);
			return;
		}
	}

	/* ---- live TCL HP (ath11k's current producer index; word units) ---- */
	if (ath11k_nss_tcl_hp(fdev, (u8)nw->lane_tcl_ring[li], &live_hp)) {
		pr_err("stage: dev %d TCL ring %d: ath11k cannot read its head pointer (device gone?) -- ABORT\n",
		       fdev, nw->lane_tcl_ring[li]);
		return;
	}
	pr_info("stage: live TCL HP=%u (words; ring=%u)\n", live_hp, g_nent * g_esz);
	if (live_hp >= g_nent * g_esz) {
		pr_err("stage: live HP 0x%x out of ring bounds (corrupt ring) -- ABORT, no inject/doorbell\n",
		       live_hp);
		return;
	}

	/* ---- publish the TX geometry + vdev ctx (no GO write: GO is the ownership code's) ---- */
	writel(g_base,   mb0 + MBF_TX_BASE);			/* tx_base */
	writel(live_hp,  mb0 + MBF_TX_HP);			/* tx_hp (start slot) */
	writel(g_nent,   mb0 + MBF_TX_NENT);			/* tx_nent */
	writel(g_esz,    mb0 + MBF_TX_ESIZE);			/* tx_esize */
	writel(g_rbm,    mb0 + MBF_TX_RBM);			/* tx_rbm */
	writel(0,        mb0 + MBF_TX_HP_PA);			/* tx_hp_pa=0 -> fw skips doorbell */
	writel(v_meta,   mb0 + MBF_TX_TCLMETA);			/* tx_tclmeta */
	writel(v_search, mb0 + MBF_TX_SEARCH);			/* tx_search (search|addr<<8|encap<<16|enc<<24) */
	writel(v_ast,    mb0 + MBF_TX_AST);			/* tx_ast (ast_hash|ast_idx<<16) */
	writel(v_lmac & 0xffu, mb0 + MBF_TX_LMAC);		/* tx_lmac (lmac|pdev<<8|tid<<16); tid=0 */
	/*
	 * Per-frame dst-MAC -> vdev resolution: the PEER and TDEV tables, so the fw resolves the
	 * egress vdev from each frame's dst MAC instead of the staged ctx.
	 */
	{
		u32 peer_pa = (DDR_PA + NSS_PEER_OFF) + (u32)fdev * NSS_PEER_SLOT;	/* must match ATH11K_NSS_PEER_SLOT */
		u32 vdev_pa = (DDR_PA + NSS_VDEV_OFF) + (u32)fdev * NSS_VDEV_SLOT;

		writel(peer_pa, mb0 + MBF_TX_PEER_TBL);		/* tx_peer_tbl */
		writel(vdev_pa, mb0 + MBF_TX_VDEV_TBL);		/* tx_vdev_tbl */
		pr_info("stage: resolve mode -> peer_tbl=0x%08x vdev_tbl=0x%08x (dev %d)\n",
			peer_pa, vdev_pa, fdev);
		/*
		 * The resolve is each lane's own (the firmware's per-lane vdev cache, filled from
		 * these two tables): a lane never takes another lane's or another radio's context.
		 */
	}
	wmb();	/* the published TX geometry before the lane staging that reads it */

	/*
	 * The lane's EDMA rings and frame pool. Depth bounds are the contract's: MAX is the
	 * per-lane carve (deeper rings would overwrite the lane's counters).
	 */
	const u32 NENT = d->nent;
	/* logical lane L (fw engine li, HW thread L+1): EDMA RXDESC ring L+3, RXFILL ring L-1, both in the lane's block */
	u32 blk_pa = (DDR_PA + NSS_DL_RING_OFF) + L * NSS_DL_RING_STRIDE;	/* counters live here regardless */
	u32 rd_pa = blk_pa;					/* RXDESC ring = the lane block */
	u32 rf_pa = blk_pa + NSS_DL_RXFILL_OFF;		/* RXFILL ring, same block */
	/* the lane's own pool: a slice of the pool region, or a PCIe lane's dma_alloc (below) */
	u32 buf0 = 0;
	const u32 BUFSZ = NSS_DL_BUFSZ;
	u32 ringid = L + 3u, rfid = L - 1u;
	struct ringv  rdv = { ddr + (rd_pa - DDR_PA), NSS_DL_RING_STRIDE };
	struct rfillv rfv = { ddr + (rf_pa - DDR_PA), NSS_DL_RING_STRIDE - NSS_DL_RXFILL_OFF };
	struct ctrv   ctrv = { ddr + (blk_pa - DDR_PA), NSS_DL_RING_STRIDE };
	int nbuf = (int)d->nbuf, npre, k;	/* pool depth; npre = how many of it the ring is prefilled with */
	bool fill_fc;				/* the fill ring's flow control (below), named in the lane geom */
	u32 rf_prod = 0;	/* RXFILL PROD after the prefill, which continues from the live index */
	void __iomem *imem = NULL;	/* the lane's IMEM carve while the host writes rings there (dl_imem) */
	/* a lane past the deep carves stays in DDR (NSS_IMEM_DEEP_LANES): its 3.6 carve lies inside lane 0's deep one */
	const u32 im = (nw->fw_caps & NSS_CAP_DEEP_RINGS) && li >= (int)NSS_IMEM_DEEP_LANES ? 0u : dl_imem_rings(nw);

	/*
	 * Tell qca_edma these rings are the firmware's before touching them: it otherwise
	 * disables every ring when it stops and hardware-resets the EDMA on an eth0 MTU change.
	 */
	{
		const struct qca_edma_nss_rings r = { .rxdesc = BIT(ringid), .rxfill = BIT(rfid) };
		int rv = qca_edma_nss_reserve(&r);

		if (rv) {
			pr_err("rxtx: qca_edma refused EDMA rx ring %u / fill %u (%d) -- not staging\n",
			       ringid, rfid, rv);
			return;
		}
	}
	/*
	 * A pool may exceed its ring (nss_lane_depth_of): the ring is prefilled with what it holds
	 * and the fw stashes the rest, posting a buffer only into a slot the EDMA has fetched, and
	 * backlogs frames in it while the lane waits on its radio.
	 */
	if (nbuf > lane_buffers_max(nw, nw->lane_of[li]))
		nbuf = lane_buffers_max(nw, nw->lane_of[li]);
	if (nbuf < 1)
		nbuf = 1;
	npre = nbuf < (int)NENT - 1 ? nbuf : (int)NENT - 1;
	if (pci && nw->pcibuf_va) {
		/*
		 * The pcibuf_* globals hold one allocation: a second PCIe lane would orphan the
		 * first pool while its buffers are still in that lane's RXFILL ring. Refused.
		 */
		pr_err("rxtx: lane %u also asked for pcibuf but a pool is already allocated -- only ONE pcibuf lane is supported; skipping this lane\n",
		       L);
		stage_unreserve(ringid, rfid);
		return;
	}
	if (pci) {
		/*
		 * A PCIe radio DMAs its TX frames from the pool (and the EDMA fills it on
		 * ingress), so the pool must be in the card's inbound DMA window, not the region
		 * carve, which the card cannot reach: a coherent DMA pool against this service's
		 * own device, 32-bit (set at probe), held until nss_wifi_exit.
		 */
		if (nw->nss_wifi_device) {
			nw->pcibuf_sz = (size_t)nbuf * BUFSZ;
			nw->pcibuf_va = dma_alloc_coherent(nw->nss_wifi_device, nw->pcibuf_sz,
						       &nw->pcibuf_dma, GFP_KERNEL);
		}
		if (!nw->pcibuf_va) {
			pr_err("rxtx: pcibuf DL pool alloc failed -- ABORT (nss_region would crash the QCN)\n");
			stage_unreserve(ringid, rfid);
			return;
		}
		buf0 = (u32)nw->pcibuf_dma;
		pr_info("rxtx: DL pool in dma_alloc @phys 0x%08x (%d bufs) -- QCN/6GHz-DMA-reachable\n",
			buf0, nbuf);
	} else {
		/*
		 * the region lanes take the pool region's slices in lane order; the PCIe lanes
		 * (pci_pool_region) the spare slices past them, in the same order
		 */
		u32 ord = pci_rgn ? NSS_DL_POOL_SLICES : 0u;

		for (k = 0; k < li; k++)
			ord += pci_rgn ? !!nw->lanepci[k] : !nw->lanepci[k];
		if (ord >= (pci_rgn ? nw->pool_nslices : NSS_DL_POOL_SLICES)) {
			pr_err("rxtx: lane %u is region lane %u, the pool region has %u slices -- not staging\n",
			       L, ord + 1u, pci_rgn ? nw->pool_nslices : NSS_DL_POOL_SLICES);
			stage_unreserve(ringid, rfid);
			return;
		}
		buf0 = (u32)nss_wifi_pool_pa(nw) + ord * nw->pool_slice;
		/*
		 * The pool never leaves its slice: overlapping the next lane's pool would hand the
		 * EDMA the same buffers twice (wild DMA). lane_buffers_max holds a pool to it, so
		 * this is a backstop, not a limit.
		 */
		if ((u32)nbuf > nw->pool_slice / BUFSZ) {
			pr_warn("rxtx: pool of %d exceeds the %u-buf slice -> would collide with the next lane's pool; clamped\n",
				nbuf, nw->pool_slice / BUFSZ);
			nbuf = (int)(nw->pool_slice / BUFSZ);
		}
		pr_info("rxtx: DL pool slice %u @phys 0x%08x (%d bufs)\n", ord, buf0, nbuf);
	}

	fill_fc = !pci || (u32)nbuf < NENT;
	if (im & (DL_IMEM_RXDESC | DL_IMEM_RXFILL)) {
		/* the lane's IMEM carve: one stride per lane from the IMEM base (fw li = L - 1), RXDESC at
		 * +0, RXFILL at +rf_off; mapped until the prefill below is written. The deep layout (ABI
		 * 3.7) for an image that takes it, else the 3.6 one it checks the bases against. */
		const bool deep = nss_lane_deep(nw, (int)L - 1);
		const u32 stride = deep ? NSS_IMEM_DEEP_STRIDE : NSS_IMEM_RING_STRIDE;
		const u32 rf_off = deep ? NSS_IMEM_DEEP_RXFILL_OFF : NSS_IMEM_RXFILL_OFF;
		u32 im_pa = NSS_IMEM_PA_BASE + (L - 1u) * stride;

		if (NENT * 8u > rf_off) {	/* a ring deeper than its carve: nss_lane_depth bounds it */
			pr_err("rxtx: lane %u: %u entries do not fit its IMEM carve (%u B) -- not staging\n",
			       L, NENT, rf_off);
			if (pci)
				stage_pool_free(nw);
			stage_unreserve(ringid, rfid);
			return;
		}
		imem = ioremap(im_pa, stride);
		if (!imem) {
			pr_err("rxtx: lane %u: cannot map its IMEM carve at 0x%08x -- not staging\n", L, im_pa);
			if (pci)
				stage_pool_free(nw);
			stage_unreserve(ringid, rfid);
			return;
		}
		if (im & DL_IMEM_RXDESC) {
			rd_pa = im_pa;
			rdv = (struct ringv){ imem, rf_off };
		}
		if (im & DL_IMEM_RXFILL) {
			rf_pa = im_pa + rf_off;
			rfv = (struct rfillv){ imem + rf_off, stride - rf_off };
		}
		pr_info("rxtx: lane %u rings in IMEM:%s%s (%u entries%s)\n", L,
			im & DL_IMEM_RXDESC ? " RXDESC" : "", im & DL_IMEM_RXFILL ? " RXFILL" : "",
			NENT, deep ? ", deep carve" : "");
	}
	for (k = 0; k < (int)NENT * 2; k++) {
		ring_wr(rdv, k * 4, 0);
		rfill_wr(rfv, k * 4, 0);
	}
	/*
	 * The lane's counters survive a re-arm in the no-map region: zero them with the ring, or
	 * a run that never consumes shows the previous run's counters as live. The whole window
	 * the contract gives the per-lane counters (NSS_DL_CTR_REAPED up to the lane's RXFILL
	 * ring), so a counter added to the contract is cleared by construction; the one H2N word
	 * in it, CONSSEED, is written once the ring runs (below).
	 */
	if (view_ok("counter window", NSS_DL_RXFILL_OFF - 4u, ctrv.len))
		memset_io(ctrv.p + NSS_DL_CTR_REAPED, 0, NSS_DL_RXFILL_OFF - NSS_DL_CTR_REAPED);
	/*
	 * The EDMA's RXFILL fetch index persists the same way (a CPU write to the CONS register
	 * does not reset it). A prefill from slot 0 would leave the EDMA fetching just-zeroed
	 * slots at its old index and DMA frames to address 0, which takes the wired datapath
	 * down with it. The prefill continues from the live CONS.
	 */
	{
		u32 rf_start = 0;

		qca_edma_nss_rxfill_cons(rfid, &rf_start);
		rf_start &= NENT - 1u;

		if (rf_start)
			pr_info("rxtx: RXFILL prefill CONTINUES at live EDMA fetch index %u (re-arm on a dirty EDMA)\n",
				rf_start);
		for (k = 0; k < npre; k++) {		/* prefill this lane's RXFILL at the live index */
			u32 slot = (rf_start + (u32)k) & (NENT - 1u);

			rfill_wr(rfv, slot * 8, buf0 + (u32)k * BUFSZ);
			rfill_wr(rfv, slot * 8 + 4, BUFSZ & EDMA_RXFILL_BUF_SIZE_MASK);
		}
		rf_prod = (rf_start + (u32)npre) & (NENT - 1u);
		if (npre < nbuf)
			pr_info("rxtx: pool %d > ring %u: prefilled %d, the fw stashes buffers %d..%d until the EDMA frees slots\n",
				nbuf, NENT, npre, npre, nbuf - 1);
		if (!rf_prod)
			rf_prod = NENT;	/* fw prime guard treats 0 as unpublished; NENT masks back to slot 0 */
	}
	wmb();	/* the prefill in DDR before the EDMA can fetch it */
	if (imem)
		iounmap(imem);		/* the host writes neither ring again */
	{
		/*
		 * A flooded lane must not stall the others. The EDMA has one RX engine: a lane blocked
		 * on its radio lets its fill ring run dry, and the engine then waits on it with every
		 * ring behind it. With the fill ring's flow control the EDMA holds the lane's PPE queue
		 * back instead, and the excess drops there. A dma_alloc pool deeper than its ring fills
		 * the RXDESC ring too, which the flow control did not hold at any threshold; the
		 * firmware sheds for such a lane itself (dl_keep_fill), so it gets none here. A region
		 * pool deeper than its ring (ABI 3.5: the firmware backlogs frames in it) still runs its
		 * fill ring low once the backlog is full, and the flow control holds it then; the
		 * firmware leaves the excess to it (NSS_LG_RX_FILL_FC), shedding it frame by frame
		 * costs the shared core too much.
		 */
		const bool fc = fill_fc;
		const struct qca_edma_nss_rx rx = {
			.rxdesc = ringid, .rxfill = rfid,
			.desc_pa = rd_pa, .fill_pa = rf_pa, .nent = NENT,
			.fill_prod = rf_prod, .pl_off = NSS_DL_PREHDR_B, .mod_timer = 1000u,
			.fc_xoff = fc ? 16u : 0u, .fc_xon = fc ? 64u : 0u,
		};
		int rv = qca_edma_nss_rx_start(&rx);

		if (rv) {
			pr_err("rxtx: qca_edma refused to start rx ring %u / fill %u (%d)\n",
			       ringid, rfid, rv);
			if (pci)
				stage_pool_free(nw);
			stage_unreserve(ringid, rfid);
			return;
		}
	}
	{
		/*
		 * The EDMA's RXDESC PROD survives a re-arm (only a HW reset clears it; rx_start sets
		 * CONS to it): a fw starting at cons 0 would wait at slot 0 while the EDMA produces
		 * at its old index. The fw's starting cons is the PROD of the ring as started.
		 */
		struct qca_edma_nss_ring_state rs = {};
		u32 seed;

		qca_edma_nss_ring_state(QCA_EDMA_NSS_RXDESC, ringid, &rs);
		seed = rs.prod & (NENT - 1u);

		ctr_wr(ctrv, NSS_DL_CTR_CONSSEED, seed);
		if (seed)
			pr_info("rxtx: fw cons SEEDED to live EDMA PROD=%u (re-arm on a dirty EDMA ring)\n", seed);
	}

	/* per-lane egress: the fw rings the TCL doorbell itself (tx_hp_pa = the HP register) */
	writel(g_hpmmio, mb0 + MBF_TX_HP_PA);				/* tx_hp_pa */
	writel(NSS_DL_PREHDR_B, mb0 + MBF_DL_PREHDR);			/* dl_prehdr */
	/*
	 * The frame-pool window for the fw's buf_oob filter, which discards every frame outside
	 * it. Each lane has its own pool (the SoC lanes in the region, a PCIe lane wherever its
	 * dma_alloc lands) and the window is global: lane 1 starts it, later lanes extend it to
	 * the union. 0, 0xffffffff, unaligned and low addresses still stay out.
	 */
	{
		u32 lo = buf0, hi = buf0 + (u32)nbuf * BUFSZ;	/* hi exclusive */

		if (L > 1u) {
			u32 plo = readl(mb0 + MBF_DL_POOL_LO);
			u32 phi = readl(mb0 + MBF_DL_POOL_HI);

			if (plo && plo < lo)
				lo = plo;
			if (phi > hi)
				hi = phi;
		}
		writel(lo, mb0 + MBF_DL_POOL_LO);
		writel(hi, mb0 + MBF_DL_POOL_HI);
		pr_info("rxtx: DL pool window -> [0x%08x,0x%08x) (lane %u pool 0x%08x + %d bufs)\n",
			lo, hi, L, buf0, nbuf);
	}
	/* dl_nent: must match the EDMA SIZE registers (else the reap freezes) */
	writel(NENT,     mb0 + MBF_DL_NENT);
	writel(rf_prod,   mb0 + MBF_DL_RF_HP);				/* dl_rf_hp (rxfill prime = live index + prefill) */
	writel(BUFSZ & EDMA_RXFILL_BUF_SIZE_MASK, mb0 + MBF_DL_RF_BUFSZ);	/* dl_rf_bufsz */
	/*
	 * The reserved WBM ring keeps its last run's contents (ath11k's reserve never re-zeroes
	 * it). Stale nonzero markers would drain as fake completions at arm, underflow the
	 * in-flight count and throttle every live frame. ath11k zeroes its own ring (coherent
	 * memory, or synced to DRAM when it is cached): the SoC radio is not dma-coherent, and a
	 * cached memset through an alias could later be evicted over device-written completions.
	 */
	if (w_base && w_nent) {
		u32 nz = 0;
		int wrc = ath11k_nss_wbm_reset(fdev, (u8)nw->lane_tcl_ring[li], &nz);

		nw->lanes_wbm |= BIT(L - 1u);	/* the relay has a ring to turn (rig_uplinkarm) */
		if (wrc)
			pr_warn("rxtx: dev %d TCL ring %d: WBM ring not reset (%d) -- stale markers NOT cleared\n",
				fdev, nw->lane_tcl_ring[li], wrc);
		else
			pr_info("rxtx: WBM(reserved) @0x%08x ZEROED -- %u/%u stale nonzero markers (fake-completion fuel)\n",
				w_base, nz, w_nent);
	}
	/*
	 * The reserved WBM completion ring: the fw tracks TX completions and bounds the in-flight
	 * count (d->cap), so the TCL inject window drains under sustained load instead of filling
	 * and wedging. The descriptor-marker drain is the coherent path.
	 */
	writel(d->cap,   mb0 + MBF_DL_INFLIGHT_CAP);			/* dl_inflight_cap */
	writel(w_base,   mb0 + MBF_DL_WBM_BASE);			/* dl_wbm_base */
	writel(w_hp_pa,  mb0 + MBF_DL_WBM_HP_PA);				/* dl_wbm_hp_pa */
	writel(w_nent,   mb0 + MBF_DL_WBM_NENT);				/* dl_wbm_nent */
	writel(w_esz,    mb0 + MBF_DL_WBM_ESIZE);				/* dl_wbm_esize */
	writel(w_tp_mmio, mb0 + MBF_DL_WBM_TP_PA);				/* dl_wbm_tp_pa */
	{
		/*
		 * This lane's lane-geometry entry [L-1], from the TCL + WBM ring it bound: each fw
		 * worker li builds its rings from table[li] (struct lane_geom); it mirrors the
		 * mailbox writes above.
		 */
		const u32 lg_pa = NSS_DL_LANE_GEOM_PA;
		void __iomem *lg = ddr + (lg_pa - DDR_PA) + (L - 1u) * NSS_LANE_GEOM_W * 4u;

		if (L == 1u) {
			/*
			 * The first lane zeroes the whole table: an unstaged entry holding last boot's
			 * values would be a wild TCL/WBM config for a worker beyond the staged count; a
			 * zero entry parks that worker.
			 */
			int q, z;

			for (q = 0; q < (int)NSS_DL_LANES_MAX; q++) {
				for (z = 0; z < (int)(NSS_LANE_GEOM_DL_W * 4u); z += 4)	/* DL half ONLY */
					writel(0, ddr + (lg_pa - DDR_PA)
						  + q * NSS_LANE_GEOM_W * 4u + z);
				for (z = 0; z < (int)(NSS_LANE_GEOM_POOL_W * 4u); z += 4)	/* + the POOL half */
					writel(0, ddr + (lg_pa - DDR_PA)
						  + q * NSS_LANE_GEOM_W * 4u + NSS_LANE_GEOM_POOL_OFF + z);
				for (z = 0; z < (int)(NSS_LANE_GEOM_TCL_W * 4u); z += 4)	/* + the TCL half */
					writel(0, ddr + (lg_pa - DDR_PA)
						  + q * NSS_LANE_GEOM_W * 4u + NSS_LANE_GEOM_TCL_OFF + z);
			}
		}

		writel(g_base,                         lg + NSS_LG_OFF(tcl_base));		/* [0] tcl_base */
		writel(live_hp,                        lg + NSS_LG_OFF(tcl_hp));		/* [1] tcl_hp (seed slot = live HP, == tx_hp) */
		writel(g_hpmmio,                       lg + NSS_LG_OFF(tcl_hp_pa));		/* [2] tcl_hp_pa (NSS self-rings) */
		writel(g_nent,                         lg + NSS_LG_OFF(tcl_nent));	/* [3] tcl_nent */
		writel(g_esz,                          lg + NSS_LG_OFF(tcl_esize));	/* [4] tcl_esize */
		writel(g_rbm,                          lg + NSS_LG_OFF(tcl_rbm));	/* [5] tcl_rbm */
		writel(w_base,                         lg + NSS_LG_OFF(wbm_base));	/* [6] wbm_base (== dl_wbm_base) */
		writel(w_hp_pa,                        lg + NSS_LG_OFF(wbm_hp_pa));	/* [7] wbm_hp_pa */
		writel(w_tp_mmio,                      lg + NSS_LG_OFF(wbm_tp_pa));	/* [8] wbm_tp_pa */
		/*
		 * [16] who writes the lane's pointers (requirement p): both the firmware's when it
		 * may ring both registers, else both the relay's -- a lane is relayed whole or not
		 * at all. A SoC TCL head is the firmware's either way (its own guard).
		 */
		nw->lane_dbown[L - 1u] = (nw->fw_rings && nss_fw_ringable(g_hpmmio) &&
					  w_tp_mmio && nss_fw_ringable(w_tp_mmio)) ?
					 NSS_LG_DB_OWN_TCL | NSS_LG_DB_OWN_WBM : 0u;
		writel(nw->lane_dbown[L - 1u],         lg + NSS_LG_OFF(db_own));	/* [16] db_own */
		nw->lane_rxflags[L - 1u] = fill_fc ? NSS_LG_RX_FILL_FC : 0u;
		writel(nw->lane_rxflags[L - 1u],       lg + NSS_LG_OFF(rx_flags));	/* [17] rx_flags */
		pr_info("rxtx: lane%u TCL head 0x%08x / WBM tail 0x%08x: %s\n", L, g_hpmmio, w_tp_mmio,
			nw->lane_dbown[L - 1u] ? "the firmware writes both" :
			nss_soc_mmio(g_hpmmio) ? "the firmware the head, the relay the tail" :
			"the relay writes both");
		writel(w_nent,                         lg + NSS_LG_OFF(wbm_nent));	/* [9] wbm_nent */
		writel(w_esz,                          lg + NSS_LG_OFF(wbm_esize));	/* [10] wbm_esize */
		writel(1u,                             lg + NSS_LG_OFF(wbm_desc));	/* [11] wbm_desc (coherent marker drain) */
		/*
		 * [20][21] the lane's own RX ring depth: the shared MB->dl_nent is last-writer-wins,
		 * and the fw wraps both rings with it
		 */
		writel(NENT,                   lg + NSS_LG_OFF(rxdesc_nent));	/* [20] rxdesc_nent */
		writel(NENT,                   lg + NSS_LG_OFF(rxfill_nent));	/* [21] rxfill_nent */
		/*
		 * [22][23] the lane's own frame pool, for the identity recycle's per-buffer in-flight
		 * table (dl_pool_lo/hi is the union across lanes)
		 */
		writel(buf0,                   lg + NSS_LG_OFF(pool_base));	/* [22] pool_base */
		writel((u32)nbuf,              lg + NSS_LG_OFF(pool_nbuf));	/* [23] pool_nbuf */
		/*
		 * [24..27] the lane's own egress ctx, packed like the tx_* mailbox fields (which are
		 * last-writer-wins)
		 */
		writel(v_meta,                 lg + NSS_LG_OFF(tx_tclmeta));	/* [24] tcl_metadata */
		writel(v_search,               lg + NSS_LG_OFF(tx_search));	/* [25] search|addr_en|encap|encrypt */
		writel(v_ast,                  lg + NSS_LG_OFF(tx_ast));	/* [26] ast_hash|ast_idx<<16 */
		writel(v_lmac & 0xffu,         lg + NSS_LG_OFF(tx_lmac));	/* [27] lmac (tid stays per lane) */
		/*
		 * [28] the TCL ring's HW TP: the fw stops writing descriptors when the ring is full
		 * instead of lapping it
		 */
		writel(g_tcltp,                lg + NSS_LG_OFF(tcl_tp_pa));	/* [28] tcl_tp_pa */
		writel(d->cap,                 lg + NSS_LG_OFF(inflight_cap));	/* [29] this lane's in-flight cap */
		writel((DDR_PA + NSS_PEER_OFF) + (u32)fdev * NSS_PEER_SLOT, lg + NSS_LG_OFF(peer_tbl));	/* [30] its PEER table */
		writel((DDR_PA + NSS_VDEV_OFF) + (u32)fdev * NSS_VDEV_SLOT, lg + NSS_LG_OFF(vdev_tbl));	/* [31] its TDEV table */
		pr_info("rxtx: lane %u tcl tp_pa=0x%08x (fw bounds its TCL writes by it)\n", L - 1u, g_tcltp);
		pr_info("rxtx: lane %u egress ctx tcl_meta=0x%08x search=0x%08x ast=0x%08x lmac=0x%02x%s\n",
			L - 1u, v_meta, v_search, v_ast, v_lmac & 0xffu,
			ifx > 0 ? " (lanevif)" : "");
		wmb();	/* the entry before the pointer that publishes it */
		writel(lg_pa, mb0 + MBF_DL_LANE_GEOM);			/* dl_lane_geom -> table path (N>=1) */
		/*
		 * ring-ownership map (nss_abi.h): this lane's EDMA RX rings and the device's
		 * reserved TCL ring + its WBM completion ring; the first lane clears the slot
		 */
		if (!nw->lanes_staged)
			ringmap_begin(nw, 0);
		RINGMAP_OR(nw, 0, edma_rxdesc, BIT((L + 3u) & 31u));
		RINGMAP_OR(nw, 0, edma_rxfill, BIT((L - 1u) & 31u));
		if (dev >= 0 && dev < (int)NSS_LPDEVS / 2 && nw->lane_tcl_ring[li] >= 0) {
			RINGMAP_OR(nw, 0, wifi_tcl[(u32)dev * 2u], BIT((u32)nw->lane_tcl_ring[li] & 31u));
			RINGMAP_OR(nw, 0, wifi_wbm[(u32)dev * 2u], BIT((u32)nw->lane_tcl_ring[li] & 31u));
		}
		nw->lanes_staged++;
		if (li < LANEWD_LANES)
			nw->lanewd[li].nent = d->nent;	/* the watchdog's occupancy mask */
		pr_info("rxtx: dl_lane_geom table @0x%08x entry[%u] (tcl base=0x%08x hp_pa=0x%08x, wbm base=0x%08x nent=%u esize=%u desc=%u) -- fw worker li=%u reads this entry at arm\n",
			lg_pa, L - 1u, g_base, g_hpmmio, w_base, w_nent, w_esz, 1u, L - 1u);
		pr_info("rxtx: lane geom READBACK entry[%u] wbm base=0x%08x nent=%u esz=%u desc=%u rx_nent=%u (DDR truth via uncached ioremap)\n",
			L - 1u, readl(lg + NSS_LG_OFF(wbm_base)), readl(lg + NSS_LG_OFF(wbm_nent)),
			readl(lg + NSS_LG_OFF(wbm_esize)), readl(lg + NSS_LG_OFF(wbm_desc)),
			readl(lg + NSS_LG_OFF(rxdesc_nent)));
	}
	wmb();	/* the lane's config before the uplink arm sets dl_spsc */
	pr_info("rxtx: lane L=%u (HW tid%u) staged: RXDESC%u@0x%08x RXFILL%u@0x%08x nbuf=%d TCL(base=0x%08x hp_mmio=0x%08x) cap=%u\n",
		L, L + 1u, ringid, rd_pa, rfid, rf_pa, nbuf, g_base, g_hpmmio, d->cap);
}

/*
 * An EDMA-TX ring per worker lane, for the fw's egress_edma to inject the reaped uplink frames (in
 * place, in flow mode: the PPE routes and NATs each through its flow entry). Publishes
 * inj_base/capmask/cidx/hp_pa and the completion ring to the mailbox and the lane geometry.
 */

/* The worker lanes that can inject: the blob spawns tid0 + tid1 + LANE_COUNT-1 workers. */
static u32 ul_inject_lanes(struct nss_wifi *nw)
{
	u32 n = nw->fwlanes > 1 ? (u32)nw->fwlanes - 1u : 1u;

	return n > NSS_DL_LANES_MAX ? NSS_DL_LANES_MAX : n;
}
/*
 * nlanes: the worker lanes that get their own egress ring pair. Lane li gets EDMA TXDESC+TXCMPL
 * ring inj_ring+li and its own descriptor rings inside the inject region, published in the lane
 * geometry; lane 0 also goes to the shared MB->inj_* fields (the single-lane fallback).
 */
static int setup_inject_ring(struct nss_wifi *nw, void __iomem *ddr, u32 nlanes)
{
	void __iomem *mb0 = ddr + MB0_OFF;
	u32 t, li;
	int rv;

	if (nlanes < 1u)
		nlanes = 1u;
	if (nlanes > NSS_DL_LANES_MAX)
		nlanes = NSS_DL_LANES_MAX;
	BUILD_BUG_ON(EDMA_RSIZE * 8u > NSS_INJ_LANE_STRIDE);	/* a lane's descriptor ring must fit its stride */
	/*
	 * Clear the uplink half of every entry before staging, so a lane not staged here cannot
	 * inherit a previous arm's ring from the no-map region; the downlink half is the lane
	 * staging's and may already be written.
	 */
	for (li = 0; li < NSS_DL_LANES_MAX; li++)
		for (t = 0; t < NSS_LANE_GEOM_UL_W; t++)
			writel(0, ddr + (NSS_DL_LANE_GEOM_PA - DDR_PA)
				  + li * NSS_LANE_GEOM_W * 4u + NSS_LANE_GEOM_UL_OFF + t * 4u);
	/* ... but db_own and rx_flags, in that half, are the lane staging's (requirement p, ABI 3.5) */
	for (li = 0; li < NSS_DL_LANES_MAX && li < WBM_RELAY_LANES; li++) {
		writel(nw->lane_dbown[li], ddr + (NSS_DL_LANE_GEOM_PA - DDR_PA)
			  + li * NSS_LANE_GEOM_W * 4u + NSS_LG_OFF(db_own));
		writel(nw->lane_rxflags[li], ddr + (NSS_DL_LANE_GEOM_PA - DDR_PA)
			  + li * NSS_LANE_GEOM_W * 4u + NSS_LG_OFF(rx_flags));
	}

	for (li = 0; li < nlanes; li++) {
		const u32 inj_pa  = (DDR_PA + NSS_RGN_INJECT_OFF) + li * NSS_INJ_LANE_STRIDE;
		const u32 cmpl_pa = (DDR_PA + NSS_RGN_INJECT_OFF) + NSS_INJ_TXCMPL_OFF + li * NSS_INJ_LANE_STRIDE;
		const u32 ring    = (u32)nw->inj_ring + li;
		const struct qca_edma_nss_rings rr = { .txdesc = BIT(ring), .txcmpl = BIT(ring) };
		const struct qca_edma_nss_tx tx = {
			.ring = ring, .desc_pa = inj_pa, .cmpl_pa = cmpl_pa, .nent = EDMA_RSIZE,
		};
		struct qca_edma_nss_tx_regs tr;
		u32 cidx;

		/* the fw's inject ring pair: qca_edma must not disable or reset it (see stage_dl_lane) */
		rv = qca_edma_nss_reserve(&rr);
		if (rv) {
			pr_err("uplinkarm: qca_edma refused EDMA tx ring %u (%d), lane %u's inject ring -- not arming\n",
			       ring, rv, li);
			return rv;
		}
		for (t = 0; t < EDMA_RSIZE * 2u; t++)			/* clear the inject descriptor ring */
			writel(0, ddr + (inj_pa - DDR_PA) + t * 4u);
		rv = qca_edma_nss_tx_start(&tx, &tr);
		if (rv) {
			pr_err("uplinkarm: qca_edma refused to start EDMA tx ring %u (%d), lane %u's inject ring -- not arming\n",
			       ring, rv, li);
			return rv;
		}
		nw->upinj_rings |= BIT(ring);
		cidx = tr.start;
		/*
		 * No PPE writes here: the CPU port's L3 interface bind the injects need is qca_ppe's
		 * (ppe_cpu_l3_if_get, refcounted by the Wi-Fi flows), and an injected frame resolves its
		 * queue through the destination port's own profile.
		 */
		if (li == 0u) {		/* shared mailbox copy = the pre-per-lane fallback (identical for a 1-lane arm) */
			writel(inj_pa,                    mb0 + MBF_INJ_BASE);	/* inj_base */
			writel(EDMA_RSIZE - 1u,           mb0 + MBF_INJ_CAPMASK);	/* inj_capmask */
			writel((u32)tr.desc_prod_pa,      mb0 + MBF_INJ_HP_PA);	/* inj_hp_pa = TXDESC PROD reg MMIO (fw self-rings) */
			writel(cidx,                      mb0 + MBF_INJ_CIDX);	/* inj_cidx (ring start = CONS) */
			writel((u32)tr.cmpl_prod_pa,      mb0 + MBF_CMPL_PROD_PA);	/* cmpl_prod_pa (EDMA-written TxCmpl PROD) */
			writel((u32)tr.cmpl_cons_pa,      mb0 + MBF_CMPL_CONS_PA);	/* cmpl_cons_pa (fw advances to free TX descriptors) */
		}
		{	/* per-lane geom entry, the uplink half -- what a multi-lane fw reads */
			void __iomem *lg = ddr + (NSS_DL_LANE_GEOM_PA - DDR_PA) + li * NSS_LANE_GEOM_W * 4u;

			writel(inj_pa,                          lg + NSS_LG_OFF(inj_base));
			writel(EDMA_RSIZE - 1u,                 lg + NSS_LG_OFF(inj_capmask));
			writel(cidx,                            lg + NSS_LG_OFF(inj_cidx));
			writel((u32)tr.desc_prod_pa,            lg + NSS_LG_OFF(inj_hp_pa));
			writel((u32)tr.cmpl_prod_pa,            lg + NSS_LG_OFF(cmpl_prod_pa));
			writel((u32)tr.cmpl_cons_pa,            lg + NSS_LG_OFF(cmpl_cons_pa));
		}
		pr_info("uplinkarm: lane%u inject ring%u desc=0x%08x cmpl=0x%08x cidx=%u hp_pa=0x%08x (in place, flow mode)\n",
			li, ring, inj_pa, cmpl_pa, cidx, (u32)tr.desc_prod_pa);
	}
	wmb();	/* the inject rings and their geometry out before the arm continues */
	/*
	 * The geometry-table switch (MB->dl_lane_geom) is the lane staging's: an uplink-only arm
	 * leaves every entry's downlink half zero, which load_lane_cfg reads as "never staged" and
	 * parks the worker.
	 */
	if (readl(mb0 + MBF_DL_LANE_GEOM))
		pr_info("uplinkarm: %u INDEPENDENT egress ring pairs staged (rings %d..%u) -- lanes share no TX descriptor, bounce slot or completion cursor\n",
			nlanes, nw->inj_ring, (u32)nw->inj_ring + nlanes - 1u);
	else
		pr_info("uplinkarm: %u egress ring pair(s) staged into the geom table; dl_lane_geom is not set YET, so a single-lane fw would use the SHARED lane-0 fields -- the lanes/rxtx rig sets it when it stages the DL side\n",
			nlanes);
	return 0;
}

/*
 * Handoff slot devn is a PCIe device (its REO descriptors are the card's layout, its registers
 * in a BAR): what the lane on it says. A slot no lane names keeps the CR1000A's rule, slot 1.
 */
static bool nss_slot_pci(const struct nss_wifi *nw, int devn)
{
	int li;

	for (li = 0; li < nw->lanes && li < (int)ARRAY_SIZE(nw->lanedev); li++)
		if (nw->lanedev[li] == devn)
			return nw->lanepci[li] != 0;
	return devn == 1;
}

/*
 * The uplink arm: stage ath11k's REO handoff into the mailbox so the image's uplink reap starts --
 * the REO and refill rings of every offloaded device, the EAPOL exception ring, the flow set and
 * each worker lane's EDMA-TX inject ring. 0, or -errno with nothing armed.
 */
static int rig_uplinkarm(struct nss_wifi *nw, void __iomem *ddr)
{
	void __iomem *mb0 = ddr + MB0_OFF;
	u32 *h = NULL;
	void __iomem *ulg;
	int devn, j, rc;
	u32 n_reo, n_ref, devmask, qcnmask, r0, r1, desc_sz = 0x100u;
	struct ath11k_nss_rings rg;
	bool rgot;

	if (!nss_abi_ok(nw, mb0, "uplinkarm"))
		return -EPROTO;
	nss_n2h_sub(nw);	/* before any exception can be produced: an idle ring's first wakes the host */
	/*
	 * Every inject is a flow-mode inject: the fw injects only frames whose 5-tuple has a PPE
	 * entry, and the PPE routes and NATs them.
	 *
	 * Every device in the updev mask is staged. Each device's REO rings are appended to the UL
	 * geometry carve (8 words per ring) with the device's handoff slot, logical-pdev base
	 * (slot * 2) and rx_desc layout; its refill rings land at geometry index == logical pdev
	 * (slot * 2 + mac). The fw reads the carve at config; the mailbox carries the pointer, the
	 * totals and the device mask (exc_dev).
	 */
	ulg = memremap((DDR_PA + NSS_RGN_ULGEOM_OFF), NSS_RGN_ULGEOM_SZ, MEMREMAP_WC);
	if (!ulg) {
		pr_err("uplinkarm: memremap of the UL geometry carve failed\n");
		return -ENOMEM;
	}
	memset_io(ulg, 0, NSS_RGN_ULGEOM_SZ);
	n_reo = 0;
	n_ref = 0;
	devmask = 0;
	qcnmask = 0;
	for (devn = 0; devn < 4; devn++) {
		u32 *m, nr, nref, lpbase = (u32)devn * 2u;
		const bool qcn = nss_slot_pci(nw, devn);
		int p;

		if (!(nw->updev & (1 << devn)))
			continue;
		m = memremap((DDR_PA + NSS_RGN_HANDOFF_OFF) + (u32)devn * NSS_HANDOFF_SLOT, NSS_HANDOFF_SLOT, MEMREMAP_WC);
		if (!m)
			continue;
		if (m[NSS_W(nss_handoff, magic)] != NSS_HANDOFF_MAGIC) {	/* 'NSSW' */
			memunmap(m);
			continue;
		}
		h = m;
		devmask |= 1u << devn;
		if (qcn)
			qcnmask |= 1u << devn;
		nr = h[NSS_W(nss_handoff, n_reo)];
		if (nr > NSS_HANDOFF_REO_MAX)
			nr = NSS_HANDOFF_REO_MAX;
		pr_info("uplinkarm: dev %d handoff 'NSSW' OK, n_reo=%u reo_tp_relay_base=0x%08x lp_base=%u qcn=%u desc_sz=%u\n",
			devn, nr, h[NSS_W(nss_handoff, relay_pa)], lpbase, qcn ? 1u : 0u, h[NSS_W(nss_handoff, rx_desc_sz)]);
		/*
		 * requirement (p): the REO rings' tail registers, which the firmware writes itself
		 * when it may (else the relay tick does, from the relay TP word)
		 */
		rgot = nw->fw_rings && !ath11k_nss_rings_get(devn, &rg);
		for (j = 0; j < (int)nr && n_reo < NSS_MAX_RING; j++, n_reo++) {
			u32 *e = &h[NSS_W(nss_handoff, reo) + j * NSS_WSZ(nss_handoff_reo_ring)];	/* struct nss_handoff_reo_ring */
			u32 hwtp = (rgot && j < (int)rg.n_reo && nss_fw_ringable(rg.reo[j].tp_pa)) ?
				   rg.reo[j].tp_pa : 0u;
			u32 base = e[NSS_W(nss_handoff_reo_ring, base)], nent = e[NSS_W(nss_handoff_reo_ring, nent)];
			u32 rid = e[NSS_W(nss_handoff_reo_ring, ring_id)], hwhp = h[NSS_W(nss_handoff, reo_hw_hp_pa) + j];
			u32 off = NSS_ULG_REO_OFF + n_reo * NSS_ULG_ENT_SZ;

			writel(base,               ulg + off + NSS_ULG_REO_F(base));
			writel(nent * 16u,         ulg + off + NSS_ULG_REO_F(rsize));	/* words = num_entries * REO_ESIZE */
			writel(0,                  ulg + off + NSS_ULG_REO_F(relay_legacy));
			writel(e[NSS_W(nss_handoff_reo_ring, relay_hp_pa)], ulg + off + NSS_ULG_REO_F(relay_hp_pa));
			writel(hwhp,               ulg + off + NSS_ULG_REO_F(hw_hp_pa));	/* dmaprod moveio */
			writel(hwtp,               ulg + off + NSS_ULG_REO_F(hw_tp_pa));	/* 0: relayed */
			if (hwtp && devn < (int)ARRAY_SIZE(nw->reo_fw_tp))
				nw->reo_fw_tp[devn] |= BIT(j);
			writel(((u32)devn << NSS_ULG_W5_DEV_SH) | (lpbase << NSS_ULG_W5_LP_SH) |
			       ((qcn ? 1u : 0u) << NSS_ULG_W5_QCN_SH), ulg + off + NSS_ULG_REO_F(owner));
			writel(h[NSS_W(nss_handoff, rx_desc_sz)], ulg + off + NSS_ULG_REO_F(rx_desc_sz));
			RINGMAP_OR(nw, 0, wifi_reo[lpbase], BIT(rid & 31u));	/* ring-ownership map: REO ring id */
			pr_info("uplinkarm:  reo[%u] dev%d ring%d base=0x%08x nent=%u ring_id=%u hwhp=0x%08x tp=%s 0x%08x\n",
				n_reo, devn, j, base, nent, rid, hwhp, hwtp ? "fw" : "relayed", hwtp);
		}
		{							/* refill rings at geometry index == logical pdev */
			nref = h[NSS_W(nss_handoff, n_refill)];
			if (nref > 2u)
				nref = 2u;
			for (p = 0; p < (int)nref; p++) {
				u32 *r = &h[NSS_W(nss_handoff, refill) + p * NSS_WSZ(nss_handoff_refill_ring)];	/* struct nss_handoff_refill_ring */
				u32 mac = r[NSS_W(nss_handoff_refill_ring, mac_id)];
				u32 lp = lpbase + (mac & 1u);
				u32 roff = NSS_ULG_REF_OFF + lp * NSS_ULG_ENT_SZ;

				writel(r[NSS_W(nss_handoff_refill_ring, base)],   ulg + roff + NSS_ULG_REF_F(base));
				writel(r[NSS_W(nss_handoff_refill_ring, rsize)],  ulg + roff + NSS_ULG_REF_F(rsize));	/* words */
				writel(r[NSS_W(nss_handoff_refill_ring, cur_hp)], ulg + roff + NSS_ULG_REF_F(hp));
				writel(r[NSS_W(nss_handoff_refill_ring, hp_pa)],  ulg + roff + NSS_ULG_REF_F(hp_pa));	/* HW refill HP doorbell */
				writel(r[NSS_W(nss_handoff_refill_ring, tp_pa)],  ulg + roff + NSS_ULG_REF_F(tp_pa));	/* the relay's TP bridge word */
				writel(lp,   ulg + roff + NSS_ULG_REF_F(lp));
				if (lp + 1u > n_ref)
					n_ref = lp + 1u;
				RINGMAP_OR(nw, 0, wifi_refill[lp], 1u);		/* ring-ownership map: this pdev's refill ring */
				pr_info("uplinkarm:  ref[lp %u] dev%d mac%u base=0x%08x rsize_w=%u hp=%u hp_pa=0x%08x tp_pa=0x%08x\n",
					lp, devn, mac, r[NSS_W(nss_handoff_refill_ring, base)], r[NSS_W(nss_handoff_refill_ring, rsize)],
					r[NSS_W(nss_handoff_refill_ring, cur_hp)], r[NSS_W(nss_handoff_refill_ring, hp_pa)],
					r[NSS_W(nss_handoff_refill_ring, tp_pa)]);
			}
		}
		if (devn == 0)
			desc_sz = h[NSS_W(nss_handoff, rx_desc_sz)];	/* legacy words: the SoC's layout */
		memunmap(h);
		h = NULL;
	}
	if (!devmask) {
		pr_err("uplinkarm: no REO handoff for updev mask 0x%x @0x%08x (ath11k_nss_handoff=Y? AP up + client? patch950 flashed?)\n",
		       nw->updev, (DDR_PA + NSS_RGN_HANDOFF_OFF));
		memunmap(ulg);
		return -ENODEV;
	}
	wmb();	/* the geometry carve before its pointer */
	memunmap(ulg);
	writel((DDR_PA + NSS_RGN_ULGEOM_OFF), mb0 + MBF_UL_GEOM_PA);	/* the fw reads the carve at config */
	writel(n_ref, mb0 + MBF_N_REFILL);		/* n_refill = highest logical pdev + 1 */
	writel(desc_sz, mb0 + MBF_UP_DESC_SZ);	/* legacy up_desc_sz (per ring in the geom) */
	/* legacy up_is_qcn (per ring in the geom): every reaped device is a PCIe one */
	writel(devmask == qcnmask ? 1u : 0u, mb0 + MBF_UP_IS_QCN);
	/*
	 * One independent egress ring pair per staged lane (fwlanes - 1: the device tree's lanes;
	 * the image's other workers park).
	 */
	rc = setup_inject_ring(nw, ddr, ul_inject_lanes(nw));
	if (rc)
		return rc;
	/*
	 * The EAPOL exception ring: the NSS is the sole REO consumer under the offload, so it must
	 * hand control frames to ath11k, or a client deauths at its rekey. Inside ath11k's NSS_EXC_WIN.
	 */
	{
		u32 t;

		for (t = 0; t < EXC_RING_SLOTS * (NSS_EXC_ENT_SZ / 4u); t++)
			writel(0, mb0 + EXC_RING_OFF + t * 4u);	/* clear every slot word */
		wmb();
		writel(EXC_RING_PA,      mb0 + MBF_EXC_BASE);
		writel(EXC_RING_CAPMASK, mb0 + MBF_EXC_CAPMASK);
		writel(0u,          mb0 + MBF_EXC_CONS);	/* exc_cons (host consume idx, init 0) */
		writel(devmask,     mb0 + MBF_EXC_DEV);	/* exc_dev = MASK of the reaped device slots (ABI v2; each entry carries its own) */
		/*
		 * The rx-error buffer return ring (ath11k_nss_rbr_return -> the fw's rbr_reclaim).
		 * Without it ath11k frees and replenishes the buffers of RX errors itself: it frees
		 * buffers the fw still holds cookies for and produces into the fw-owned refill ring,
		 * and the fw later recycles a cookie whose skb the host freed. The host head starts at
		 * the fw's own consume cursor, which is non-zero on a re-arm.
		 */
		{
			u32 t, rtail;

			for (t = 0; t < RBR_RING_SLOTS * (NSS_RBR_ENT_SZ / 4u); t++)
				writel(0, mb0 + RBR_RING_OFF + t * 4u);
			wmb();	/* the cleared slots before the head and the enable */
			rtail = readl(mb0 + MBF_RBR_RETURNED);	/* fw tail (0 on a fresh blob) */
			writel(rtail,            mb0 + MBF_RBR_HEAD);
			writel(RBR_RING_CAPMASK, mb0 + MBF_RBR_CAPMASK);
			wmb();	/* head and capmask before the base, which is the enable */
			writel(RBR_RING_PA,      mb0 + MBF_RBR_BASE);	/* base LAST: it is the enable */
			pr_info("uplinkarm: rbr return ring @0x%08x cap=%u head=%u (ath11k re-posts rx-err buffers instead of free+replenish)\n",
				RBR_RING_PA, RBR_RING_CAPMASK, rtail);
		}
		/*
		 * The flow set, zeroed and staged before fastpath_en so the fw's classify never sees a
		 * half-armed set. qca_ppe publishes each offloaded Wi-Fi flow's pre-NAT 5-tuple; the fw
		 * injects only set hits and excepts everything else (EAPOL, multicast, to the router, a
		 * new flow's seed) to the exception ring: the PPE drops a flow miss.
		 */
		for (t = 0; t < (NSS_FP_SET_CAPMASK + 1u) * 4u; t++)
			writel(0, ddr + NSS_FP_SET_OFF + t * 4u);
		/*
		 * the per-bucket hit counters (the flowtable keepalive) too: a re-arm must not hand the
		 * host a stale delta that refreshes a flow that is not there
		 */
		for (t = 0; t < (NSS_FP_SET_CAPMASK + 1u); t++)
			writel(0, ddr + NSS_FP_HITS_OFF + t * 4u);
		writel(0u, mb0 + MBF_FP_HITS_BASE);	/* the fw republishes it once it runs */
		wmb();
		writel(NSS_FP_SET_CAPMASK,      mb0 + MBF_FP_SET_CAPMASK);
		writel(DDR_PA + NSS_FP_SET_OFF, mb0 + MBF_FP_SET_BASE);
		writel(0u,                      mb0 + MBF_FP_INJECTED);
		writel(0u,                      mb0 + MBF_FP_SEEDED);
		/*
		 * the NSS owns the refill pool: ath11k returns
		 * replacement rxbufs through the exception slots
		 * instead of producing into the refill ring
		 */
		nss_mb_fastpath_set(nw, mb0, 1u);
		wmb();	/* the exception path armed before dl_spsc */
		pr_info("uplinkarm: exc ring @0x%08x cap=%u devs=%#x fastpath_en=1 (EAPOL exception; ath11k delivers it once granted)\n",
			EXC_RING_PA, EXC_RING_CAPMASK, devmask);
	}
	/*
	 * injects in flight per lane: the fw's in-flight
	 * record bounds it (see MBF_UL_INFLIGHT_CAP)
	 */
	writel((u32)nw->ulcap, mb0 + MBF_UL_INFLIGHT_CAP);
	/*
	 * Republish the live buf_table base: ath11k writes it at its init, but the image's
	 * NSS_RSC_INIT zeroes the whole mailbox at load. With it 0 the fw falls back to a .bss
	 * snapshot covering 4096 of the 16384 buf_ids, and past that recycles the raw reaped word0.
	 */
	writel((DDR_PA + NSS_RGN_BUFTAB_OFF), mb0 + MBF_BUFTAB_BASE);
	writel(n_reo,  mb0 + MBF_N_REO);	/* n_reo */
	wmb();
	/*
	 * dl_spsc=1 last: the lanes leave wait_config_ready. The
	 * REO reap does not start here: the fw waits for ath11k's
	 * grant (MBF_GO=2), so an armed fw never shares the rings
	 * with the native reaper
	 */
	writel(0,      mb0 + MBF_PCIE_HOLD);	/* a fresh arm: the devices are up (requirement p) */
	writel(0,      mb0 + MBF_LANE_GONE);	/* ... and every lane's radio with them */
	{	/* the AP's DSCP -> TID map, before the lanes leave their config wait */
		u32 w[NSS_DSCP_TID_WORDS];
		int i;
		bool ok = nss_dscp_table(w);

		for (i = 0; ok && i < (int)NSS_DSCP_TID_WORDS; i++)
			writel(w[i], mb0 + MBF_DSCP_TID + i * 4);
		writel(ok ? NSS_DSCP_TID_MAGIC : 0u, mb0 + MBF_DSCP_TID_MAGIC);
		pr_info("uplinkarm: downlink TID from DSCP: %s%s%s\n", ok ? "the QoS map " : "RFC 8325 default",
			ok ? qos_map : "", (!ok && qos_map && *qos_map) ? " (qos_map unparsable)" : "");
	}
	writel(1u,     mb0 + MBF_DL_SPSC);
	wmb();	/* dl_spsc out before the ring map and the readback */
	{	/* every staged lane has an inject ring inj_ring + li (and its completion ring) */
		u32 li;

		for (li = 0; li < (u32)nw->lanes_staged && li < WBM_RELAY_LANES; li++) {
			RINGMAP_OR(nw, 0, edma_txdesc, BIT(((u32)nw->inj_ring + li) & 31u));
			RINGMAP_OR(nw, 0, edma_txcmpl, BIT(((u32)nw->inj_ring + li) & 31u));
		}
	}
	pr_info("uplinkarm: ARMED devmask=0x%x n_reo=%u n_refill=%u dl_spsc=1 go=%u(%s)\n",
		devmask, n_reo, n_ref, readl(mb0 + MBF_GO),
		readl(mb0 + MBF_GO) == 2 ? "reaping" : "awaiting the grant");
	/* liveness only: per-lane uplink totals are in nss-wifi/status `ulreap` */
	r0 = readl(mb0 + MBF_HEARTBEAT);
	r1 = readl(mb0 + MBF_HEARTBEAT);
	pr_info("uplinkarm: heartbeat %u->%u\n", r0, r1);
	/*
	 * dl_corrected: recycles whose reaped REO word0 was torn or off-base and corrected to the
	 * canonical pool base
	 */
	pr_info("uplinkarm: dl_corrected(torn word0 -> pool base)=%u\n", readl(mb0 + MBF_DL_CORRECTED));
	pr_info("uplinkarm: EXC ring exc_head(NSS-excepted)=%u exc_cons(ath11k-delivered)=%u\n",
		readl(mb0 + MBF_EXC_HEAD), readl(mb0 + MBF_EXC_CONS));
	if (nw->upinj_rings & BIT(nw->inj_ring)) {
		struct qca_edma_nss_ring_state ts = {};

		qca_edma_nss_ring_state(QCA_EDMA_NSS_TXDESC, nw->inj_ring, &ts);
		pr_info("uplinkarm: EDMA TXring%d PROD=%u CONS=%u (PROD==CONS => EDMA drained the injects)\n",
			nw->inj_ring, ts.prod, ts.cons);
	}

	/*
	 * Start the relay here when the lanes were all staged held (none of them started it).
	 * Without it the WCSS writes one ring lap of completions, the deferred recycle stalls at
	 * the in-flight cap, and the RXDESC ring and PPE queue back up until the wired path runs out
	 * of buffers. Only with a staged lane that has a WBM ring (lanes_wbm, the staging's).
	 */
	if (!nw->wbm_relay_on && nw->lanes_wbm)
		wbm_relay_start(nw);
	return 0;
}

/*
 * nss-wifi/status: the live counter readout. The NSS region is a no-map reserved node, so
 * /dev/mem cannot read the mailbox; this driver maps it once (torn down at exit) and prints it.
 */

/*
 * Granted by this service, or GO=2 from an arm outside it. GO alone reads 0 while the liveness
 * fallback has the firmware idled, and that is still a grant to hand back.
 */
static bool nss_wifi_holds_radios(struct nss_wifi *nw)
{
	return nw->nss_wifi_granted || (nw->ul_mb0 && readl(nw->ul_mb0 + MBF_GO) == NSS_GO_GRANT);
}

/*
 * The worker-context probe: the fw's tid0 can read another HW context's banked PC and trap cause
 * and publish them in MBF_WPC/MBF_WTRAP (the `wctx` row). MBF_WCTX_MODE is the fw-side policy:
 * 0 = sample a worker only once its `pass` counter has been frozen ~4 samples (a halted context
 * reads reliably), 1 = every heartbeat window, 2 = off. Written once at init.
 */
#define NSS_WCTX_MODE	0u

/*
 * The per-lane ring window is a view, like ringv/ctrv. The rows index it by a lane count from
 * MBF_FW_LANES, an untrusted no-map word that survives a warm reboot with no fw loaded, so
 * ext_rd() carries the span: an off-map offset is a WARN_ONCE and a 0, not a paging fault.
 */
#define NSS_UL_EXT_PA		(DDR_PA + NSS_DL_RING_OFF)
#define NSS_UL_EXT_SPAN		0x40000u		/* 8 lane strides; lanes live at 1..LANES_MAX */

/*
 * Read one word out of the per-lane ring window. Returns 0 (never a fault) for an offset
 * past the mapping, and says so once.
 */
static inline u32 ext_rd(struct nss_wifi *nw, u32 off)
{
	return (nw->ul_ext && view_ok("ul_ext", off, nw->ul_ext_len)) ? readl(nw->ul_ext + off) : 0u;
}

/*
 * The number of per-lane rows nss-wifi/status may read out of ul_ext. MBF_FW_LANES is
 * untrusted; rows are only ever staged for lanes 1..NSS_DL_LANES_MAX.
 */
static inline u32 ext_lanes(u32 published)
{
	return (published >= 1u && published <= NSS_DL_LANES_MAX) ? published : NSS_DL_LANES_MAX;
}

/*
 * The lane watchdog. A worker lane that stops making progress fills its rings, drains the PPE
 * buffer pool and takes the wired side down until a reboot. F1.2 cannot see it (it watches the
 * firmware as a whole, and only under a grant) and ath11k cannot read the per-lane counters;
 * this module maps them.
 *
 * Signal: each lane's perf clock NOWT, which the fw republishes about every 100 ms on every pass
 * (tid0's ticker wakes idle lanes each ~1 ms). A lane is judged only once its clock has been seen
 * moving (a held or unarmed lane is not hung). Stalled = frozen for LANEWD_STALL_MS with downlink
 * work queued in its EDMA ring, for LANEWD_IDLE_MS with nothing queued, or at once when the core
 * heartbeat (tid0) is frozen too.
 *
 * Always: one pr_crit per stall, a "resumed" line if it recovers, and the fixed-format "lanewd"
 * row in nss-wifi/status (LuCI shows it). The fallback -- nss_own_revoke(), every radio to
 * native reap until the next arm -- runs only when lanewd_fallback is set. It is off by default:
 * a stall must be noticed and reported, not silently papered over.
 */
#define LANEWD_PERIOD_MS	250u
#define LANEWD_STALL_MS		1000u
#define LANEWD_IDLE_MS		5000u

static bool lanewd_fallback;
static void nss_wifi_recovery_policy(struct nss_wifi *nw);
static int lanewd_fallback_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (!ret) {
		mutex_lock(&nss_wifi_inst_lock);
		if (nss_wifi_inst)
			nss_wifi_recovery_policy(nss_wifi_inst);
		mutex_unlock(&nss_wifi_inst_lock);
	}
	return ret;
}
static const struct kernel_param_ops lanewd_fallback_ops = {
	.set = lanewd_fallback_set,
	.get = param_get_bool,
};
module_param_cb(lanewd_fallback, &lanewd_fallback_ops, &lanewd_fallback, 0644);
MODULE_PARM_DESC(lanewd_fallback, "lane watchdog: on a stalled firmware lane, revoke the offload (every radio to native) until the next arm, and recover a core reported dead (default 0: detect and report only)");

enum { LANEWD_FB_NONE, LANEWD_FB_REVOKED, LANEWD_FB_ALREADY };
static const char *const lanewd_fb_name[] = { "none", "revoked", "already" };

static void nss_wifi_state_event(struct nss_wifi *nw, const char *state);

/*
 * One perf-meter sample of worker lane li (its page at off). The firmware writes the frame counts,
 * IDLET and WAITT, then NOWT last; NOWT read on both sides of the others names a sample written in
 * between (torn, skipped). A sample that cannot follow the last one -- the firmware restarted, the
 * lane was parked past a wrap -- re-primes instead of adding.
 */
#define LANE_PERF_MAX_TICKS	(25000000ull * 60u)	/* 60 s of the 25 MHz clock, far inside a wrap */

static void lane_perf_sample(struct nss_wifi *nw, int li, u32 off)
{
	struct nss_wifi_lane_perf *p = &nw->perf[li];
	u32 n1 = ext_rd(nw, off + NSS_LANE_CTR_NOWT);
	u32 ul = ext_rd(nw, off + NSS_UL_CTR_REAPED);
	u32 dl = ext_rd(nw, off + NSS_DL_CTR_REAPED);
	u32 idle = ext_rd(nw, off + NSS_LANE_CTR_IDLET);
	u32 wait = ext_rd(nw, off + NSS_LANE_CTR_WAITT);
	u32 n2 = ext_rd(nw, off + NSS_LANE_CTR_NOWT);
	u32 dn, di, dw, du, dd;

	if (n1 != n2 || !n2)
		return;
	dn = n2 - p->nowt;
	di = idle - p->idlet;
	dw = wait - p->waitt;
	du = ul - p->ul;
	dd = dl - p->dl;
	if (p->primed && dn && dn <= LANE_PERF_MAX_TICKS && (u64)di + dw <= dn &&
	    du <= dn && dd <= dn) {
		p->clock += dn;
		p->idle += di;
		p->wait += dw;
		p->ul_frames += du;
		p->dl_frames += dd;
	}
	p->nowt = n2;
	p->idlet = idle;
	p->waitt = wait;
	p->ul = ul;
	p->dl = dl;
	p->primed = true;
}

/*
 * THE CORE CLOCK GOVERNOR. The OEM driver scaled the NSS core between 748.8, 1497.6 and 1689.6 MHz
 * from its instructions per ms; this one uses the lanes' own meter. Over each LANEWD_PERIOD_MS
 * window the busiest lane's share of the NSS clock spent working (busy = clock - idle - wait;
 * waiting on the radio is its pace, not load) is the load. Up one level the moment a window
 * reads dvfs_up % (straight to the top at DVFS_SATURATED), down one level once the running
 * average (DVFS_AVG_WINDOWS windows, 1 s as the OEM's) has stayed under dvfs_down % for dvfs_hold
 * windows. Busy is measured in the clock that runs, so the same work reads 2.26x busier at the
 * bottom rate; the thresholds apply at the rate in force and the hysteresis falls out of that.
 * dvfs=0 leaves the rate where the device tree put it (the top), and puts it back there.
 * The table is the IPQ8074's; the steps another board's clock tree refuses are left out of
 * the ladder (nss_dvfs_ladder).
 */
static const unsigned long nss_dvfs_table[] = { 748800000ul, 1497600000ul, 1689600000ul };
#define DVFS_LEVELS		ARRAY_SIZE(nss_dvfs_table)
static_assert(DVFS_LEVELS <= sizeof_field(struct nss_wifi, dvfs_rates) / sizeof(unsigned long),
	      "the DVFS table fits the instance's ladder");
#define DVFS_AVG_WINDOWS	4u
#define DVFS_SATURATED		90u
static int dvfs = 1;
static unsigned int dvfs_up = 60, dvfs_down = 25, dvfs_hold = 8;
module_param(dvfs, int, 0644);
MODULE_PARM_DESC(dvfs, "scale the NSS core clock to the lanes' load (default 1; 0 = the device tree's rate)");
module_param(dvfs_up, uint, 0644);
MODULE_PARM_DESC(dvfs_up, "core clock governor: a window at this busy % steps the rate up (default 60)");
module_param(dvfs_down, uint, 0644);
MODULE_PARM_DESC(dvfs_down, "core clock governor: a running average under this busy % steps the rate down (default 25)");
module_param(dvfs_hold, uint, 0644);
MODULE_PARM_DESC(dvfs_hold, "core clock governor: windows (of 250 ms) under dvfs_down before stepping down (default 8)");

/*
 * The ladder: each table rate the core clock takes exactly, tried once at the governor's first
 * window (the rate in force goes back afterwards), so the governor never asks for a step the
 * clock tree lacks. The rproc refuses a rate it cannot take; one it takes may still run lower
 * under a thermal cap, so the clock read back is not the test.
 */
static void nss_dvfs_ladder(struct nss_wifi *nw, unsigned long was)
{
	unsigned int i;

	nw->dvfs_nlevels = 0;
	for (i = 0; i < DVFS_LEVELS; i++) {
		long got = qcom_nss_core_rate_set(nw->nss_core_rproc, nss_dvfs_table[i]);

		if (got < 0) {
			pr_info("nss-wifi: core clock %lu Hz is not a rate the clock tree has (%ld): not a governor step\n",
				nss_dvfs_table[i], got);
			continue;
		}
		nw->dvfs_rates[nw->dvfs_nlevels++] = nss_dvfs_table[i];
	}
	qcom_nss_core_rate_set(nw->nss_core_rproc, was);
}

static int nss_dvfs_level_of(const struct nss_wifi *nw, unsigned long hz)
{
	int i;

	for (i = (int)nw->dvfs_nlevels - 1; i > 0; i--)
		if (hz >= nw->dvfs_rates[i])
			break;
	return i;
}

static void nss_dvfs_set(struct nss_wifi *nw, int level)
{
	long ret = qcom_nss_core_rate_set(nw->nss_core_rproc, nw->dvfs_rates[level]);

	if (ret < 0) {
		pr_warn_ratelimited("nss-wifi: core clock %lu Hz refused (%ld)\n", nw->dvfs_rates[level], ret);
		return;
	}
	pr_debug("nss-wifi: core clock %d -> %d (%lu Hz), busy %u%% avg %u%%\n",
		 nw->dvfs_level, level, nw->dvfs_rates[level], nw->dvfs_pct, nw->dvfs_avg);
	if (level > nw->dvfs_level)
		nw->dvfs_ups++;
	else
		nw->dvfs_downs++;
	nw->dvfs_level = level;
	nw->dvfs_hold_n = 0;
}

/* one window: called from lanewd_fn after it sampled every lane's perf counters, under the lock */
static void nss_dvfs_tick(struct nss_wifi *nw)
{
	unsigned int pct = 0;
	int li, top;

	if (!nw->nss_core_rproc)
		return;
	if (nw->dvfs_level < 0) {
		unsigned long hz = qcom_nss_core_rate_get(nw->nss_core_rproc);

		if (!hz)
			return;			/* no core clock to govern */
		nss_dvfs_ladder(nw, hz);
		/* 0 with no ladder: probed once, not every window */
		nw->dvfs_level = nw->dvfs_nlevels ? nss_dvfs_level_of(nw, hz) : 0;
	}
	if (!nw->dvfs_nlevels)
		return;				/* no step of the table is the clock's: nothing to govern */
	top = (int)nw->dvfs_nlevels - 1;
	for (li = 0; li < LANEWD_LANES; li++) {
		struct nss_wifi_lane_perf *p = &nw->perf[li];
		u64 busy = p->clock - p->idle - p->wait;
		u64 dc = p->clock - nw->dvfs_clock[li], db = busy - nw->dvfs_busy[li];

		if (p->primed && dc && db <= dc) {
			unsigned int w = (unsigned int)div64_u64(db * 100u, dc);

			if (w > pct)
				pct = w;
		}
		nw->dvfs_clock[li] = p->clock;
		nw->dvfs_busy[li] = busy;
	}
	nw->dvfs_pct = pct;
	nw->dvfs_avg = (nw->dvfs_avg * (DVFS_AVG_WINDOWS - 1u) + pct) / DVFS_AVG_WINDOWS;
	if (!READ_ONCE(dvfs)) {
		if (nw->dvfs_level != top)
			nss_dvfs_set(nw, top);
		return;
	}
	if (pct >= DVFS_SATURATED && nw->dvfs_level < top) {
		nss_dvfs_set(nw, top);
	} else if (pct >= READ_ONCE(dvfs_up) && nw->dvfs_level < top) {
		nss_dvfs_set(nw, nw->dvfs_level + 1);
	} else if (nw->dvfs_avg < READ_ONCE(dvfs_down) && nw->dvfs_level > 0) {
		if (++nw->dvfs_hold_n >= READ_ONCE(dvfs_hold))
			nss_dvfs_set(nw, nw->dvfs_level - 1);
	} else {
		nw->dvfs_hold_n = 0;
	}
}

/* the fixed-format status rows: "dvfs ..." and "tick ..." (parsed by luci-app-nss -- do not reword) */
static void nss_dvfs_show(struct nss_wifi *nw, struct seq_file *m)
{
	u32 tick = nw->ul_mb0 ? readl(nw->ul_mb0 + MBF_FW_TICK) : 0;

	seq_printf(m, "dvfs %s rate=%lu busy=%u%% avg=%u%% ups=%u downs=%u up=%u down=%u hold=%u\n",
		   READ_ONCE(dvfs) ? "on" : "off",
		   nw->nss_core_rproc ? qcom_nss_core_rate_get(nw->nss_core_rproc) : 0ul,
		   nw->dvfs_pct, nw->dvfs_avg, nw->dvfs_ups, nw->dvfs_downs,
		   READ_ONCE(dvfs_up), READ_ONCE(dvfs_down), READ_ONCE(dvfs_hold));
	seq_printf(m, "tick mode=%s period_us=%u (fw word 0x%08x: how tid0 paces the lanes; hw = the core idles between ticks)\n",
		   NSS_FW_TICK_MODE(tick) == NSS_FW_TICK_HW ? "hw" :
		   NSS_FW_TICK_MODE(tick) == NSS_FW_TICK_SPIN ? "spin" : "unknown",
		   NSS_FW_TICK_PERIOD(tick) / 25u, tick);
	if (nw->ul_mb0)
		seq_printf(m, "intseen %08x %08x %08x %08x (fw diag: int_stat0..3 sources ever latched while the lanes were parked)\n",
			   readl(nw->ul_mb0 + MBF_FW_INTSEEN), readl(nw->ul_mb0 + MBF_FW_INTSEEN + 4),
			   readl(nw->ul_mb0 + MBF_FW_INTSEEN + 8), readl(nw->ul_mb0 + MBF_FW_INTSEEN + 12));
}

static void lanewd_fn(struct work_struct *work)
{
	struct nss_wifi *nw = container_of(to_delayed_work(work), struct nss_wifi, lanewd_work);
	unsigned long now = jiffies;
	int li, fire = -1;
	u32 hb;

	mutex_lock(&nw->nss_wifi_lock);	/* the maps vs exit */
	if (!nw->ul_mb0 || !nw->ul_ext || !nw->lanewd_core_up) {
		for (li = 0; li < LANEWD_LANES; li++)
			nw->perf[li].primed = false;	/* the next firmware counts from 0 */
		goto out;
	}
	hb = readl(nw->ul_mb0 + MBF_HEARTBEAT);
	if (hb != nw->lanewd_hb) {
		nw->lanewd_hb = hb;
		nw->lanewd_hb_seen = now;
		nw->lanewd_hb_live = true;
	}
	nw->lanewd_core_dead = nw->lanewd_hb_live &&
			   time_after(now, nw->lanewd_hb_seen + msecs_to_jiffies(LANEWD_STALL_MS));
	/*
	 * A frozen tid0 heartbeat is a dead core: reported once to its remoteproc ("crashed"; it is
	 * recovered only while the fallback switch is on). A stalled lane stays this service's.
	 */
	if (nw->lanewd_core_dead && !nw->lanewd_crash_reported && nw->nss_core_rproc) {
		nw->lanewd_crash_reported = true;
		rproc_report_crash(nw->nss_core_rproc, RPROC_WATCHDOG);
	}
	/* every worker lane: a lane that never ran is never "live" and never judged */
	for (li = 0; li < LANEWD_LANES; li++) {
		struct lanewd_lane *w = &nw->lanewd[li];
		u32 off = (u32)(li + 1) * NSS_DL_RING_STRIDE;
		u32 nowt = ext_rd(nw, off + NSS_LANE_CTR_NOWT);
		struct qca_edma_nss_ring_state rs = {};

		lane_perf_sample(nw, li, off);
		qca_edma_nss_ring_state(QCA_EDMA_NSS_RXDESC, 4u + (u32)li, &rs);
		w->queued = w->nent ? (rs.prod - rs.cons) & (w->nent - 1u) : 0u;
		if (nowt != w->nowt) {
			if (w->stalled)
				pr_warn("nss-wifi: LANE WATCHDOG: worker lane li%d resumed after %u ms\n",
					li, w->frozen_ms);
			w->nowt = nowt;
			w->seen = now;
			w->live = w->live || nowt;
			w->stalled = false;
			w->frozen_ms = 0;
			continue;
		}
		if (!w->live)
			continue;
		w->frozen_ms = jiffies_to_msecs(now - w->seen);
		if (w->stalled)
			continue;
		if ((w->queued && w->frozen_ms >= LANEWD_STALL_MS) ||
		    w->frozen_ms >= LANEWD_IDLE_MS || nw->lanewd_core_dead) {
			w->stalled = true;
			w->events++;
			nw->lanewd_events++;
			pr_crit("nss-wifi: LANE WATCHDOG: worker lane li%d STALLED -- clock frozen %u ms, %u downlink frames queued, core heartbeat %s, GO=%u ack=0x%08x; automatic fallback %s\n",
				li, w->frozen_ms, w->queued,
				nw->lanewd_core_dead ? "FROZEN" : "running",
				readl(nw->ul_mb0 + MBF_GO),
				readl(nw->ul_mb0 + NSS_CRUMB_GOACK + 4u * ((u32)li + NSS_GOACK_HWTID_FIRST)),
				READ_ONCE(lanewd_fallback) ?
				"ENABLED: revoking the offload" :
				"disabled (LuCI: NSS WiFi Offload -> Settings), the offload stays on -- please report this");
			if (fire < 0)
				fire = li;
		}
	}
	nss_dvfs_tick(nw);
out:
	mutex_unlock(&nw->nss_wifi_lock);

	if (fire >= 0 && READ_ONCE(lanewd_fallback) && nw->lanewd_fb_state == LANEWD_FB_NONE) {
		char why[64];

		snprintf(why, sizeof(why), "lane watchdog: worker lane li%d stalled", fire);
		/*
		 * the downlink steer first: every frame queued to the dead lane holds a PPE buffer,
		 * and the pool draining is what takes the wired side down with it
		 */
		qca_ppe_nss_dl_off(why);
		nw->lanewd_fb_state = nss_own_revoke(nw,
						     why) ? LANEWD_FB_REVOKED : LANEWD_FB_ALREADY;
		if (nw->lanewd_fb_state == LANEWD_FB_REVOKED)
			nss_wifi_state_event(nw, "revoked");
		pr_crit("nss-wifi: LANE WATCHDOG: fallback %s\n",
			nw->lanewd_fb_state == LANEWD_FB_REVOKED ?
			"done -- every radio is on the native path until the next arm" :
			"not needed: the offload was already revoked");
	}
	schedule_delayed_work(&nw->lanewd_work, msecs_to_jiffies(LANEWD_PERIOD_MS));
}

/* The fixed-format status row (parsed by luci-app-nss -- do not reword). */
static void lanewd_show(struct nss_wifi *nw, struct seq_file *m)
{
	int li;

	seq_printf(m, "lanewd   fallback=%s state=%s events=%u core=%s",
		   READ_ONCE(lanewd_fallback) ? "on" : "off", lanewd_fb_name[nw->lanewd_fb_state],
		   nw->lanewd_events, nw->lanewd_core_dead ? "FROZEN" : "ok");
	for (li = 0; li < LANEWD_LANES; li++)
		seq_printf(m, " li%d=%s:%u:%u", li,
			   !nw->lanewd[li].live ? "idle" : nw->lanewd[li].stalled ? "STALLED" : "ok",
			   nw->lanewd[li].frozen_ms, nw->lanewd[li].queued);
	seq_puts(m, "\n");
}

#ifdef CONFIG_NSS_WIFI_DEBUG	/* fault injection: built only with NSS_WIFI_DEBUG=1 */
/*
 * TEST ONLY: park worker lanes (bit li) in the firmware -- MBF_TEST_PARK -- to exercise the
 * watchdog on silicon. 0 resumes them.
 */
static int lanewd_park;
static int lanewd_park_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_int(val, kp);

	if (ret)
		return ret;
	mutex_lock(&nss_wifi_inst_lock);
	if (nss_wifi_inst) {
		struct nss_wifi *nw = nss_wifi_inst;

		mutex_lock(&nw->nss_wifi_lock);
		if (nw->ul_mb0) {
			writel((u32)lanewd_park, nw->ul_mb0 + MBF_TEST_PARK);
			wmb();	/* the park mask out to the fw now */
		}
		mutex_unlock(&nw->nss_wifi_lock);
	}
	mutex_unlock(&nss_wifi_inst_lock);
	pr_warn("nss-wifi: TEST: lane park mask = 0x%x\n", lanewd_park);
	return 0;
}
static const struct kernel_param_ops lanewd_park_ops = {
	.set = lanewd_park_set,
	.get = param_get_int,
};
module_param_cb(lanewd_park, &lanewd_park_ops, &lanewd_park, 0644);
MODULE_PARM_DESC(lanewd_park, "TEST ONLY: bit li parks worker lane li in the firmware (fault injection for the lane watchdog); 0 resumes");
#endif

/*
 * The ring-ownership map (struct nss_ring_map): every ring this core is given is recorded in the
 * core's slot as the arm proceeds -- the lanes' EDMA RX rings and TCL/WBM rings, then the REO and
 * refill rings and the EDMA TX inject/completion rings. It lives in no-map DDR, so the first lane
 * staged clears the slot. A second core's arm must refuse any overlap with a published map.
 */
static void __iomem *ringmap_slot(struct nss_wifi *nw, u32 core)
{
	return ioremap((DDR_PA + NSS_RGN_RINGMAP_OFF) + core * NSS_RINGMAP_SLOT, NSS_RINGMAP_SLOT);
}

static void ringmap_begin(struct nss_wifi *nw, u32 core)
{
	void __iomem *m = ringmap_slot(nw, core);

	if (!m)
		return;
	memset_io(m, 0, NSS_RINGMAP_SLOT);
	writel(core, m + offsetof(struct nss_ring_map, core));
	writel(NSS_ABI_VERSION, m + offsetof(struct nss_ring_map, abi_version));
	writel(NSS_FWB_SVC_WIFI, m + offsetof(struct nss_ring_map, services));
	writel(NSS_RINGMAP_MAGIC, m + offsetof(struct nss_ring_map, magic));
	wmb();	/* the map's header out before the first OR */
	iounmap(m);
}

static void ringmap_or(struct nss_wifi *nw, u32 core, size_t off, u32 bits)
{
	void __iomem *m = ringmap_slot(nw, core);

	if (!m)
		return;
	if (readl(m + offsetof(struct nss_ring_map, magic)) == NSS_RINGMAP_MAGIC) {
		writel(readl(m + off) | bits, m + off);
		wmb();	/* the bit out before the unmap */
	}
	iounmap(m);
}

/* Does @core's map overlap any OTHER published map? The rule a second core's arm enforces. */
static bool ringmap_overlaps(struct nss_wifi *nw, u32 core)
{
	void __iomem *a = ringmap_slot(nw, core), *b;
	bool hit = false;
	u32 o, w;

	if (!a)
		return false;
	for (o = 0; o < NSS_RINGMAP_CORES && !hit; o++) {
		if (o == core)
			continue;
		b = ringmap_slot(nw, o);
		if (!b)
			continue;
		if (readl(b + offsetof(struct nss_ring_map, magic)) == NSS_RINGMAP_MAGIC)
			for (w = offsetof(struct nss_ring_map, edma_rxdesc);
			     w < offsetof(struct nss_ring_map, _rsv); w += 4u)
				if (readl(a + w) & readl(b + w)) {
					hit = true;
					break;
				}
		iounmap(b);
	}
	iounmap(a);
	return hit;
}

static void ringmap_show(struct nss_wifi *nw, struct seq_file *m)
{
	void __iomem *r = ringmap_slot(nw, 0);
	u32 i;

	if (!r)
		return;
	if (readl(r + offsetof(struct nss_ring_map, magic)) != NSS_RINGMAP_MAGIC) {
		seq_puts(m, "ringmap  (none published)\n");
	} else {
		seq_printf(m, "ringmap  core=%u abi=%u.%u svc=0x%x edma rxdesc=0x%x rxfill=0x%x txdesc=0x%x txcmpl=0x%x",
			   readl(r + offsetof(struct nss_ring_map, core)),
			   NSS_ABI_MAJOR_OF(readl(r + offsetof(struct nss_ring_map, abi_version))),
			   NSS_ABI_MINOR_OF(readl(r + offsetof(struct nss_ring_map, abi_version))),
			   readl(r + offsetof(struct nss_ring_map, services)),
			   readl(r + offsetof(struct nss_ring_map, edma_rxdesc)),
			   readl(r + offsetof(struct nss_ring_map, edma_rxfill)),
			   readl(r + offsetof(struct nss_ring_map, edma_txdesc)),
			   readl(r + offsetof(struct nss_ring_map, edma_txcmpl)));
		for (i = 0; i < NSS_LPDEVS; i++)
			seq_printf(m, " lp%u{reo=0x%x refill=0x%x tcl=0x%x wbm=0x%x}", i,
				   readl(r + offsetof(struct nss_ring_map, wifi_reo) + 4u * i),
				   readl(r + offsetof(struct nss_ring_map, wifi_refill) + 4u * i),
				   readl(r + offsetof(struct nss_ring_map, wifi_tcl) + 4u * i),
				   readl(r + offsetof(struct nss_ring_map, wifi_wbm) + 4u * i));
		seq_printf(m, " overlap=%d\n", ringmap_overlaps(nw, 0));
	}
	iounmap(r);
}

static int nss_ul_show_locked(struct nss_wifi *nw, struct seq_file *m);

/*
 * one lock for the whole readout: concurrent readers would race the lazy dbg_tcl_* maps, and
 * exit unmaps them
 */
static int nss_ul_show(struct seq_file *m, void *v)
{
	struct nss_wifi *nw = m->private;
	int rv;

	mutex_lock(&nw->nss_wifi_lock);
	rv = nss_ul_show_locked(nw, m);
	mutex_unlock(&nw->nss_wifi_lock);
	return rv;
}

static int nss_ul_show_locked(struct nss_wifi *nw, struct seq_file *m)
{
	void __iomem *mb0 = nw->ul_mb0;

	if (!mb0) {
		seq_puts(m, "nss_ul: mbox not mapped\n");
		return 0;
	}
	/* the uplink totals are in the per-lane `ulreap` row below */
	seq_printf(m, "recyclag refg_dup=%u refill_nopd=%u | ul_throttled=%u (burst-bound reap_pass calls)\n",
		   readl(mb0 + MBF_REFG_DUP), readl(mb0 + MBF_REFILL_NOPD), readl(mb0 + MBF_UL_THROTTLED));
	seq_printf(m, "downlink dl_reaped=%u dl_resolved=%u dl_completed=%u dl_missed=%u dl_throttled=%u dl_badbuf=%u\n",
		   readl(mb0 + MBF_DL_REAPED), readl(mb0 + MBF_DL_RESOLVED), readl(mb0 + MBF_DL_COMPLETED),
		   readl(mb0 + MBF_DL_MISSED), readl(mb0 + MBF_DL_THROTTLED), readl(mb0 + MBF_DL_BADBUF));
	{
		int b, owed = 0;

		for (b = 0; b < EXC_SLOTS * EXC_POOL_MACS; b++)
			owed += atomic_read(&nw->exc.owed[b]);
		seq_printf(m, "hostexc delivered=%u returned=%u ret_fail=%u (err %d) owed=%d paid=%u nodeliver=%u wrong_take=%u | rbr restamped=%u\n",
			   nw->exc.nss_exc_stats.delivered, nw->exc.nss_exc_stats.returned, nw->exc.nss_exc_stats.ret_fail,
			   nw->exc.nss_exc_stats.ret_fail_err, owed, nw->exc.nss_exc_stats.owed_paid,
			   nw->exc.nss_exc_stats.nodeliver, nw->exc.nss_exc_stats.wrong_take,
			   nw->exc.nss_exc_stats.restamped);
	}
	seq_printf(m, "hostexc_ns read=%llu deliver=%llu return=%llu batches=%llu pool hit=%u miss=%u freed=%u\n",
		   nw->exc.nss_exc_stats.ns_read, nw->exc.nss_exc_stats.ns_deliver,
		   nw->exc.nss_exc_stats.ns_return, nw->exc.nss_exc_stats.batches,
		   nw->exc.nss_exc_stats.pool_hit, nw->exc.nss_exc_stats.pool_miss,
		   nw->exc.nss_exc_stats.pool_freed);
	/*
	 * The fw publishes these mailbox aggregates only every ~1024 batches, so below that the
	 * row above reads zero however much the lanes reaped: say so when the per-lane rows differ.
	 */
	if (nw->ul_ext) {
		u32 t, sum = 0, nlp = ext_lanes(readl(mb0 + MBF_FW_LANES));

		for (t = 1; t <= nlp; t++)
			sum += ext_rd(nw, t * NSS_DL_RING_STRIDE + NSS_DL_CTR_REAPED);
		if (sum != readl(mb0 + MBF_DL_REAPED))
			seq_printf(m, "         ⚠ the aggregate above is published only every ~1024 batches; "
				      "the per-lane dlreap row sums to %u. TRUST THE PER-LANE ROW.\n", sum);
	}
	seq_printf(m, "dl_corrected=%u   (torn/off-base REO word0 -> canonical pool base via buf_table[cookie])\n",
		   readl(mb0 + MBF_DL_CORRECTED));
	/*
	 * dl_active(), qca_ppe's gate for steering the downlink to the NSS rings: the lane's
	 * latched 0xD10E arm marker AND the GO grant. "CLOSED" = the downlink is on native TX.
	 */
	{
		u32 dld = readl(mb0 + MBF_DL_DONE), go = readl(mb0 + MBF_GO);
		int armed = ((dld & 0xffff0000u) == NSS_DL_DONE_SIG), granted = (go == NSS_GO_GRANT);

		seq_printf(m, "dl_active %s  dl_done=0x%08x (%s) go=%u (%s)%s\n",
			   (armed && granted) ? "OPEN" : "CLOSED", dld,
			   armed ? "lane armed" : "NO 0xD10E marker -- no lane is reaping the DL ring",
			   go, granted ? "granted" : "not GRANT",
			   (armed && granted) ? ""
			     : "  <-- ppe-flowtable wifi_dl returns -EOPNOTSUPP: the downlink is on NATIVE TX");
	}
	{
		/*
		 * laststat decoded: src TQM + reason 0 = FRAME_ACKED (the client's radio acked the
		 * MPDU: a silent client then points above the MAC); reason 1..3 = REM (TQM dropped it,
		 * it never left the AP)
		 */
		u32 ls = readl(mb0 + MBF_DL_WBM_LASTSTAT);
		u32 src = ls & 7u, tqm = (ls >> 13) & 0xfu, htt = (ls >> 9) & 0xfu;
		static const char *const srcs[8] = { "TQM", "RXDMA", "REO", "FW", "SW", "?", "?", "?" };

		seq_printf(m, "dl_txstat wbm_ok=%u wbm_err=%u laststat=0x%08x src=%s %s%u%s (TX success vs error/drop under offload=Y)\n",
			   readl(mb0 + MBF_DL_WBM_OK), readl(mb0 + MBF_DL_WBM_ERR), ls,
			   srcs[src], src == 3u ? "htt_status=" : "tqm_reason=",
			   src == 3u ? htt : tqm,
			   (src == 0u && tqm == 0u) ? " [FRAME_ACKED: client radio got it]" :
			   (src == 0u && tqm >= 1u && tqm <= 3u) ? " [REM: TQM DROPPED it]" : "");
	}
	seq_printf(m, "exc      head=%u cons=%u | heartbeat=%u nss_pass=%u dl_phase=0x%08x\n",
		   readl(mb0 + MBF_EXC_HEAD), readl(mb0 + MBF_EXC_CONS), readl(mb0 + MBF_HEARTBEAT),
		   readl(mb0 + MBF_NSS_PASS), readl(mb0 + MBF_DL_PHASE));
	seq_printf(m, "exc_geom base=0x%08x capmask=0x%x dev=%u fastpath_en=%u go=%u\n",
		   readl(mb0 + MBF_EXC_BASE), readl(mb0 + MBF_EXC_CAPMASK), readl(mb0 + MBF_EXC_DEV),
		   readl(mb0 + MBF_FASTPATH_EN), readl(mb0 + MBF_GO));
	{
		u32 hb = readl(mb0 + MBF_FP_HITS_BASE), nz = 0, tot = 0, top = 0, topb = 0, t;
		void __iomem *hw = hb ? ioremap(DDR_PA + NSS_FP_HITS_OFF,
						(NSS_FP_SET_CAPMASK + 1u) * 4u) : NULL;

		if (hw) {
			for (t = 0; t <= NSS_FP_SET_CAPMASK; t++) {
				u32 v = readl(hw + t * 4u);

				if (v) {
					nz++;
					tot += v;
					if (v > top) {
						top = v;
						topb = t;
					}
				}
			}
			iounmap(hw);
		}
		seq_printf(m, "fp_hits  base=0x%08x buckets_hit=%u total=%u top=bucket %u (%u) reads=%u moved=%u stamped=%u%s\n",
			   hb, nz, tot, topb, top, nw->flow.hits_reads, nw->flow.hits_moved,
			   nw->flow.hits_stamped,
			   hb ? "" : " -- this blob publishes no hit counters (no flowtable keepalive)");
	}
	seq_printf(m, "fp_set   base=0x%08x capmask=0x%x injected=%u seeded=%u (flow-set classify: hit=inject, miss=exc seed)\n",
		   readl(mb0 + MBF_FP_SET_BASE), readl(mb0 + MBF_FP_SET_CAPMASK),
		   readl(mb0 + MBF_FP_INJECTED), readl(mb0 + MBF_FP_SEEDED));
	{
		u32 w = readl(mb0 + MBF_FP_MISS_WHY);
		/* reason codes = nss/src/fp_classify.inc fp_lookup/fp_lookup6 FP_WHY() */
		static const char * const why[] = { "-", "etype!=0800", "IHL!=5",
						    "proto!=tcp/udp", "5tuple-not-in-set",
						    "ipv6-version!=6", "ipv4-fragment",
						    "frame-too-short" };

		seq_printf(m, "fp_miss  why=%s raw=0x%08x (last miss: etype=%02x%02x ver|ihl=%02x) -- distinguishes a LAYOUT reject from a real table miss\n",
			   (w & 0xff) < ARRAY_SIZE(why) ? why[w & 0xff] : "?", w,
			   (w >> 8) & 0xff, (w >> 16) & 0xff, (w >> 24) & 0xff);
	}
	seq_printf(m, "abi      fw_stamp=0x%08x host_stamp=0x%08x %s | fw_lanes=%u\n",
		   readl(mb0 + MBF_ABI_STAMP), (u32)NSS_ABI_STAMP,
		   readl(mb0 + MBF_ABI_STAMP) == (u32)NSS_ABI_STAMP ? "MATCH" : "MISMATCH",
		   readl(mb0 + MBF_FW_LANES));
	seq_printf(m, "abiver   fw=%u.%u host=%u.%u svc_wifi=%u caps=%#x imem_rings=%u\n",
		   NSS_ABI_MAJOR_OF(readl(mb0 + MBF_ABI_VERSION)), NSS_ABI_MINOR_OF(readl(mb0 + MBF_ABI_VERSION)),
		   NSS_ABI_VERSION_MAJOR, NSS_ABI_VERSION_MINOR,
		   !!(readl(mb0 + MBF_FW_BUILD) & NSS_FWB_SVC_WIFI), nw->fw_caps, dl_imem_rings(nw));
	{
		int n;

		seq_puts(m, "tune    ");
		for (n = 0; n < nw->nss_wifi_nlanes; n++)
			seq_printf(m, " dt%d aql_us=%d codel_us=%d capmax=%d sparse_tid=%d", n, nw->lane_aql_us[n],
				   nw->lane_codel_us[n], nw->lane_capmax[n], nw->lane_sparse_tid[n]);
		seq_printf(m, "%s\n", nw->fw_caps & NSS_CAP_LIVE_TUNE ? " (0 = the image's)" : " (image without live tuning: built-in targets)");
	}
	ringmap_show(nw, m);
	{
		u32 fb = readl(mb0 + MBF_FW_BUILD);

		seq_printf(m, "fwbuild  lanes=%u suspend=%u perlane_tid=%u diag=%u idleio=0x%02x ddrpoll=%u (raw=0x%08x) -- BUILD-TIME variant knobs; filenames/.def names are not reliable\n",
			   (fb >> 24) & 0xff, fb & 1u, (fb >> 1) & 1u, (fb >> 2) & 1u,
			   (fb >> 8) & 0xff, (fb >> 16) & 0xff, fb);
	}
	nss_dvfs_show(nw, m);
	{
		/*
		 * the lanes' EDMA rings: dl_reaped=0 is ambiguous between "frames never arrive on
		 * the ring" (RXDESC PROD frozen) and "frames arrive but are not reaped" (PROD
		 * advancing, CONS stuck); RXFILL prod==cons = the pool ran dry
		 */
		int L;

		for (L = 0; L < LANEWD_LANES; L++) {
			struct qca_edma_nss_ring_state rd = {}, rf = {};

			qca_edma_nss_ring_state(QCA_EDMA_NSS_RXDESC, 4u + (u32)L, &rd);
			qca_edma_nss_ring_state(QCA_EDMA_NSS_RXFILL, (u32)L, &rf);
			seq_printf(m, "edma_rx%d prod=%u cons=%u rx_en=%u | rxfill%d prod=%u cons=%u en=%u\n",
				   4 + L, rd.prod, rd.cons, rd.en, L, rf.prod, rf.cons, rf.en);
		}
		/* what is IN each lane's ring at its cursor: the fw's DDR poll stops on buf == 0 */
		if (nw->ul_ext) {
			for (L = 0; L < LANEWD_LANES; L++) {
				u32 off = (u32)(L + 1) * NSS_DL_RING_STRIDE, i;
				u32 cons = ext_rd(nw, off + NSS_DL_CTR_REAPED);	/* frames reaped == slots consumed */
				u32 mask = nw->lanewd[L].nent ? nw->lanewd[L].nent - 1u : 0u;

				seq_printf(m, "ring%d@cursor", 4 + L);
				for (i = 0; i < 6u; i++) {
					u32 slot = (cons + i) & mask;		/* the lane's staged depth */

					seq_printf(m, " [%u]=%08x", slot,
						   ext_rd(nw, off + slot * 8u));
				}
				seq_puts(m, "   (word0 of the next slots; 0 = the lane's poll stops here)\n");
			}
		}
	}
	{
		/*
		 * The TCL doorbell: a lane that resolves frames while no completion returns either
		 * never rings the TCL head pointer or rings it and the WCSS ignores the descriptors.
		 * The reserved ring's live HP (from ath11k) and TP (the DDR word the hardware mirrors
		 * the tail into), from TXGEOM, in words (8 per descriptor): HP past the seed = the
		 * inject reached the ring; HP frozen = the doorbell never lands. The lane geometry
		 * carries the seed HP for the delta.
		 */
		u32 tcl_base = 0, hp_pa = 0, tp_pa = 0, tcl_hp_seed = 0, lg_pa;
		u32 tcl_nent = 0, tcl_esz = 0;
		int dv, hp_dev = -1;
		/* the last staged lane's device and ring; before an arm, every device's last ring */
		const int sl = nw->lanes_staged - 1;
		const int sdev = sl >= 0 ? nw->lanedev[sl] : -1;
		const int stcl = sl >= 0 ? nw->lane_tcl_ring[sl] : -1;
		u32 hp_ring = 0;

		for (dv = 0; dv < 4; dv++) {
			u32 *g954;

			if (sdev >= 0 && dv != sdev)
				continue;	/* skip BEFORE mapping, not after */
			g954 = memremap((DDR_PA + NSS_TXGEOM_OFF) + (u32)dv * NSS_TXGEOM_SLOT,
					NSS_TXGEOM_SLOT, MEMREMAP_WC);
			if (!g954)
				continue;
			if (g954[NSS_W(nss_txgeom, magic)] == NSS_TXGEOM_MAGIC && g954[NSS_W(nss_txgeom, n_tcl)] >= 1 &&
			    g954[NSS_W(nss_txgeom, n_tcl)] <= NSS_TXGEOM_RINGS_MAX) {
				u32 ntcl = g954[NSS_W(nss_txgeom, n_tcl)];
				u32 ti = nss_tcl_ring(stcl, ntcl);
				u32 *e = &g954[NSS_W(nss_txgeom, tcl) + ti * NSS_WSZ(nss_txgeom_tcl)];
				u32 k;

				/*
				 * tcl_all: every TCL ring of this device, HP vs TP. Ring 0 is ath11k's own:
				 * HP climbing with TP flat there means the WCSS TX pipe is stalled for the
				 * host too, and the fw is a suspect only if its ring shows the same.
				 */
				seq_puts(m, "tcl_all ");
				for (k = 0; k < ntcl; k++) {	/* ntcl is bounded above */
					u32 *ek = &g954[NSS_W(nss_txgeom, tcl) + k * NSS_WSZ(nss_txgeom_tcl)];
					u32 ektp = ek[NSS_W(nss_txgeom_tcl, tp_pa)];
					u32 khp = 0, ktp = 0;
					bool hp_ok = false, tp_ok2 = false;

					hp_ok = !ath11k_nss_tcl_hp(dv, (u8)k, &khp);
					if (nss_sysram_ok(ektp, 4)) {
						void *t = memremap(ektp, 4, MEMREMAP_WB);

						if (t) {
							ktp = readl(t);
							tp_ok2 = true;
							memunmap(t);
						}
					}
					seq_printf(m, " [%u] hp=%s%u tp=%s%u nent=%u", k,
						   hp_ok ? "" : "?", khp, tp_ok2 ? "" : "?", ktp, ek[NSS_W(nss_txgeom_tcl, nent)]);
				}
				seq_puts(m, "   (WORDS; ring 0 = ath11k's own: hp climbs + tp flat => WCSS not consuming the HOST ring either)\n");
				tcl_base = e[NSS_W(nss_txgeom_tcl, base)];
				tp_pa = e[NSS_W(nss_txgeom_tcl, tp_pa)];		/* TCL TP DDR shadow */
				tcl_nent = e[NSS_W(nss_txgeom_tcl, nent)];
				tcl_esz = e[NSS_W(nss_txgeom_tcl, esize)];
				hp_pa = e[NSS_W(nss_txgeom_tcl, hp_mmio)];	/* SW HP doorbell (MMIO) */
				hp_dev = dv;
				hp_ring = ti;
				memunmap(g954);
				break;
			}
			memunmap(g954);
		}
		lg_pa = readl(mb0 + MBF_DL_LANE_GEOM);
		/* untrusted: a raw physical address read out of the nomap mailbox */
		if (nss_region_pa_sane(nw, lg_pa, 64)) {
			u32 __iomem *lg = memremap(lg_pa, 64, MEMREMAP_WT);

			if (lg) {
				tcl_hp_seed = readl(lg + NSS_LG_W(tcl_hp));	/* seed HP */
				memunmap(lg);
			}
		}
		/*
		 * hp_pa, tp_pa and tcl_base come out of the geometry table, as untrusted as the
		 * mailbox: each is validated before it is used
		 */
		if (!wbm_tp_pa_sane(nw, hp_pa))
			hp_pa = 0;
		if (!nss_sysram_ok(tp_pa, 4))
			tp_pa = 0;
		if (hp_pa || tp_pa) {
			u32 hp_live = 0;
			bool hp = hp_pa && !ath11k_nss_tcl_hp(hp_dev, (u8)hp_ring, &hp_live);
			u32 tp_live = 0;
			bool tp_ok = false;

			if (tp_pa) {
				void *tp = memremap(tp_pa, 4, MEMREMAP_WB);

				if (tp) {
					tp_live = readl(tp);
					tp_ok = true;
					memunmap(tp);
				}
			}
			seq_printf(m, "tcl_ring base=0x%08x hp_pa=0x%08x hp_live=%s%u seeded=%u tp_pa=0x%08x tp_live=%s%u  (HP/TP in WORDS, 8/desc; HP climbs+TP flat => WCSS not servicing the ring; TP tracks HP => consumed+discarded)\n",
				   tcl_base, hp_pa, hp ? "" : "unmapped:",
				   hp_live, tcl_hp_seed, tp_pa,
				   tp_ok ? "" : "unmapped:", tp_live);
			/*
			 * The last-posted TCL descriptor (8 words at hp - esize), decoded. Word map
			 * (after the TLV header word[0]): [1]=buf paddr-lo, [2]=paddr-hi|rbm[10:8]|
			 * cookie[31:11], [3]=info0(desc_type[0],encap[3:2],encrypt[7:4],search[13:12],
			 * addr_en[15:14]), [4]=info1(data_len[15:0],pkt_offset[31:23]),
			 * [6]=info3(search_index/ast_idx[25:6]). encap: 0=RAW 1=NATIVE_WIFI 2=ETHERNET
			 * 3=802.3 -- a forwarded 802.3 frame wants 2 or 3.
			 */
			if (tcl_esz && tcl_esz <= 32u && tcl_nent && tcl_nent <= 65536u &&
			    hp_live >= tcl_esz) {
				u32 rw = tcl_nent * tcl_esz;
				u32 doff = ((hp_live - tcl_esz) % rw) * 4u;
				void *dsc = nss_sysram_ok((u64)tcl_base + doff, 32) ?
					    memremap(tcl_base + doff, 32, MEMREMAP_WB) : NULL;

				if (dsc) {
					u32 w[8];
					int k;

					for (k = 0; k < 8; k++)
						w[k] = readl((u32 *)dsc + k);
					seq_printf(m, "tcl_desc @+%u:", doff);
					for (k = 0; k < 8; k++)
						seq_printf(m, " %08x", w[k]);
					seq_printf(m, "\n  decode: buf=0x%08x rbm=%u cookie=0x%x encap=%u encrypt=%u search=%u addr_en=%u data_len=%u pkt_off=%u ast_idx=%u\n",
						   w[1], (w[2] >> 8) & 0x7u, (w[2] >> 11),
						   (w[3] >> 2) & 0x3u, (w[3] >> 4) & 0xfu,
						   (w[3] >> 12) & 0x3u, (w[3] >> 14) & 0x3u,
						   w[4] & 0xffffu, (w[4] >> 23) & 0x1ffu,
						   (w[6] >> 6) & 0xfffffu);
					memunmap(dsc);
				}
			}
		}
	}
	{
		/*
		 * Per-HW-thread boot breadcrumbs (NSS_CRUMB_BOOT + tid * 4, past the mailbox, inside
		 * the mapping): how far each HW context got. Milestone bits: 1=dispatch 2=engine
		 * 4=cfgready 8=cfgloaded 10=reaploop; [15:8]=li [23:16]=hwtid.
		 */
		u32 nl = readl(mb0 + MBF_FW_LANES);
		bool fw_diag = (readl(mb0 + MBF_FW_BUILD) & NSS_FWB_DIAG) != 0u;	/* a nss-wifi-*-diag.bin blob */
		u32 nlx;			/* the same count, bounded for ul_ext indexing */
		int t;

		if (nl == 0 || nl > 9)
			/*
			 * mailbox breadcrumbs: mb0 + 0x400 + t*4, inside
			 * the 0x1000 ioremap for every t <= 9
			 */
			nl = 9;
		/*
		 * the ul_ext rows below: only lanes 1..LANES_MAX
		 * are staged, and the map ends there
		 */
		nlx = ext_lanes(nl);
		seq_puts(m, "bootcrumb");
		for (t = 1; t <= (int)nl; t++) {
			u32 bc = readl(mb0 + NSS_CRUMB_BOOT + (u32)t * 4u);

			seq_printf(m, " tid%d=%02x[li%u]", t, bc & 0xffu, (bc >> 8) & 0xffu);
		}
		seq_puts(m, "  (1=disp 2=eng 4=cfgrdy 40=postcfg 80=postwbm 8=cfgld 10=reap 20=parked; live=df park=27)\n");
		/*
		 * The per-pass phase trace: low byte = region (01=loop-top 03=UL-done 05=WBM-drained
		 * 06=recycled 07=pre-detect 08=detect!=0 04=batch-enter 09=batch-exit), upper 24 bits =
		 * pass count. A lane hung mid-pass shows the last region it completed.
		 */
		seq_puts(m, "phase2 (moveio per-pass)");
		for (t = 1; t <= (int)nl; t++) {
			u32 p2 = readl(mb0 + NSS_CRUMB_PHASE2 + (u32)t * 4u);

			seq_printf(m, " tid%d=%02x@%u", t, p2 & 0xffu, p2 >> 8);
		}
		seq_puts(m, "\n");
		seq_puts(m, "wbmtp  (moveio per-lane)");	/* the fw's WBM consumer index (the relay's input) */
		for (t = 1; t <= (int)nl; t++)
			seq_printf(m, " tid%d=%u", t, readl(mb0 + NSS_CRUMB_WBMTP + (u32)t * 4u));
		seq_puts(m, "\n");
		/*
		 * the GO each lane last acted on (NSS_CRUMB_GOACK): the host quiesce waits for every lane
		 * to read 0 here; '-' = never published (no pass run yet)
		 */
		seq_puts(m, "goack  (GO acted on, per-lane)");
		for (t = 1; t <= (int)nl; t++) {
			u32 ga = readl(mb0 + NSS_CRUMB_GOACK + (u32)t * 4u);

			if (ga == 0xffffffffu)
				seq_printf(m, " tid%d=-", t);
			else
				seq_printf(m, " tid%d=%u", t, ga);
		}
		seq_puts(m, "\n");
		/*
		 * The relay's own liveness, before any conclusion from the rows above: with writes
		 * not advancing, the WCSS is never told the ring drained, and a frozen wbmtp is the
		 * consequence, not the cause. `same` counts unchanged tail pointers written.
		 */
		{
			struct ath11k_nss_dl_relay_stats rs[WBM_RELAY_LANES] = {};

			for (t = 1; t <= (int)nl && t <= WBM_RELAY_LANES; t++)
				ath11k_nss_dl_relay_stats(t - 1, &rs[t - 1]);
			seq_puts(m, "wbmrelay(host TP writes)");
			for (t = 1; t <= (int)nl && t <= WBM_RELAY_LANES; t++)
				seq_printf(m, " tid%d=%u(same=%u bad=%u irq=%u)", t + 1,
					   rs[t - 1].wbm_writes, rs[t - 1].wbm_same, rs[t - 1].wbm_bad,
					   rs[t - 1].irq_kicks);
			seq_puts(m, "\n");
			/*
			 * the TCL-HP relay for a PCIe lane: a lane whose count advances is being rung
			 * by the host from NSS_CRUMB_TCLHP (its fw dl_doorbell refused= count is then
			 * by design)
			 */
			seq_puts(m, "tclrelay(host HP writes)");
			for (t = 1; t <= (int)nl && t <= WBM_RELAY_LANES; t++)
				seq_printf(m, " tid%d=%u(bad=%u same=%u)", t + 1, rs[t - 1].tcl_writes,
					   rs[t - 1].tcl_bad, rs[t - 1].tcl_same);
			seq_puts(m, "\n");
			/* the live pointers (words): a relayed lane stalls when the radio's head (reg)
			 * is behind the engine's (word), or when its tail (mem) sits at its head with
			 * the engine seeing a full ring */
			seq_puts(m, "relaylive");
			for (t = 1; t <= (int)nl && t <= WBM_RELAY_LANES; t++)
				seq_printf(m, " tid%d{tcl hp_word=%u hp_reg=%u tp_mem=%u | wbm hp_mem=%u tp_word=%u tp_reg=%u | kick gap_max=%uus pend_max=%u pend_big=%u}",
					   t + 1, rs[t - 1].hp_word, rs[t - 1].hp_reg, rs[t - 1].tp_mem,
					   rs[t - 1].wbm_hp_mem, rs[t - 1].wbm_tp_word, rs[t - 1].wbm_tp_reg,
					   rs[t - 1].kick_gap_max_us, rs[t - 1].kick_pend_max, rs[t - 1].kick_pend_big);
			seq_puts(m, "\n");
		}
		/*
		 * Per-lane uplink counters, from each lane's own ring block (unraced). nreo=0: the lane
		 * owns no REO rings and reaps nothing. Labelled by worker index li (ul_ext + t * 0x8000
		 * is worker li t-1, HW thread t+1), unlike the HW-thread rows above.
		 */
		seq_puts(m, "ulreap (per-worker li, unraced)");
		for (t = 1; t <= (int)nlx; t++) {
			u32 off = (u32)t * NSS_DL_RING_STRIDE;

			seq_printf(m, " li%d nreo=%u reaped=%u exc=%u inj=%u fpinj=%u fpseed=%u recyc=%u corrected=%u refgdup=%u dbrung=%u rbr=%u rbrbad=%u secdrop=%u", t - 1,
				   ext_rd(nw, off + NSS_UL_CTR_NREO),
				   ext_rd(nw, off + NSS_UL_CTR_REAPED),
				   ext_rd(nw, off + NSS_UL_CTR_EXCEPTED),
				   ext_rd(nw, off + NSS_UL_CTR_INJECTED),
				   ext_rd(nw, off + NSS_UL_CTR_FPINJ),
				   ext_rd(nw, off + NSS_UL_CTR_FPSEED),
				   ext_rd(nw, off + NSS_UL_CTR_RECYCLED),
				   ext_rd(nw, off + NSS_UL_CTR_CORRECTED),
				   ext_rd(nw, off + NSS_UL_CTR_REFGDUP),
				   ext_rd(nw, off + NSS_UL_CTR_DBRUNG),
				   ext_rd(nw, off + NSS_UL_CTR_RBR),
				   ext_rd(nw, off + NSS_UL_CTR_RBRBAD),
				   ext_rd(nw, off + NSS_UL_CTR_SECDROP));
		}
		seq_puts(m, "\n");
		/*
		 * Per-lane downlink counters, published every batch in each lane's ring block (the
		 * mailbox aggregate only every ~1024 batches). pass/idle come first: they say whether
		 * the lane is running. The phase crumb updates only on the busy path, so an idle lane
		 * looks like a wedged one there; a frozen pass is a stuck lane, an advancing pass with a
		 * frozen phase is a lane looping without entering the batch. Sample twice.
		 *
		 * The TCL descriptor maps are made lazily here from the lane geometry, in case the
		 * staging did not map them.
		 */
		if (!nw->dbg_tcl_fw) {
			u32 gpa = readl(mb0 + MBF_DL_LANE_GEOM);

			if (nss_region_pa_sane(nw, gpa, 128)) {	/* the geom table is OUR carve */
				void *gt = memremap(gpa, 128, MEMREMAP_WB);

				if (gt) {
					u32 base = ((u32 *)gt)[NSS_LG_W(tcl_base)];	/* entry[0] */

					nw->dbg_tcl_esz = ((u32 *)gt)[NSS_LG_W(tcl_esize)];
					if (nss_sysram_ok(base, 512))
						nw->dbg_tcl_fw = memremap(base, 512, MEMREMAP_WB);
					memunmap(gt);
				}
			}
		}
		if (nw->dbg_tcl_fw && !nw->dbg_tcl_host) {
			/*
			 * the known-good half of the diff: ath11k's own TCL0 (TXGEOM entry 0 of the first
			 * published device)
			 */
			int d;

			for (d = 0; d < 4 && !nw->dbg_tcl_host; d++) {
				u32 *g = memremap((DDR_PA + NSS_TXGEOM_OFF) + (u32)d * NSS_TXGEOM_SLOT,
						  0x100, MEMREMAP_WB);

				if (!g)
					continue;
				if (g[NSS_W(nss_txgeom, magic)] == NSS_TXGEOM_MAGIC && g[NSS_W(nss_txgeom, n_tcl)] >= 1 &&
				    nss_sysram_ok(g[NSS_W(nss_txgeom, tcl) + NSS_W(nss_txgeom_tcl, base)], 512))
					nw->dbg_tcl_host = memremap(g[NSS_W(nss_txgeom, tcl) + NSS_W(nss_txgeom_tcl, base)], 512, MEMREMAP_WB);
				memunmap(g);
			}
		}
		if (nw->dbg_tcl_fw && nw->dbg_tcl_esz) {
			u32 i;

			/*
			 * slot 0 of each ring, one written by the firmware and one by ath11k: a word that
			 * differs is a per-frame value (buffer address, length, cookie) or a bug
			 */
			seq_puts(m, "tcl_fw  ");
			for (i = 0; i < nw->dbg_tcl_esz && i < 8u; i++)
				seq_printf(m, " %08x", ((u32 *)nw->dbg_tcl_fw)[i]);
			seq_puts(m, "   (slot 0 of the NSS-owned reserved TCL ring)\n");
			if (nw->dbg_tcl_host) {
				seq_puts(m, "tcl_host");
				for (i = 0; i < nw->dbg_tcl_esz && i < 8u; i++)
					seq_printf(m, " %08x", ((u32 *)nw->dbg_tcl_host)[i]);
				seq_puts(m, "   (slot 0 of ath11k's OWN TCL ring 0 -- a known-good descriptor)\n");
			}
		}
		seq_puts(m, "dlreap (per-worker li, unraced)");
		for (t = 1; t <= (int)nlx; t++) {
			u32 off = (u32)t * NSS_DL_RING_STRIDE;
			u32 seed = ext_rd(nw, off + NSS_DL_CTR_TCLSEED);

			seq_printf(m, " li%d pass=%u idle=%u reaped=%u resolved=%u completed=%u wbmok=%u wbmerr=%u frame0=%08x tclw1=%08x tclw4=%08x tclseed=%s%u missed=%u throttled=%u badbuf=%u lastbad=0x%08x split=%u", t - 1,
				   ext_rd(nw, off + NSS_DL_CTR_PASS),
				   ext_rd(nw, off + NSS_DL_CTR_IDLE),
				   ext_rd(nw, off + NSS_DL_CTR_REAPED),
				   ext_rd(nw, off + NSS_DL_CTR_RESOLVED),
				   ext_rd(nw, off + NSS_DL_CTR_COMPLETED),
				   ext_rd(nw, off + NSS_DL_CTR_WBMOK),
				   ext_rd(nw, off + NSS_DL_CTR_WBMERR),
				   ext_rd(nw, off + NSS_DL_CTR_FRAME0),
				   ext_rd(nw, off + NSS_DL_CTR_TCLW1),
				   ext_rd(nw, off + NSS_DL_CTR_TCLW4),
				   (seed & NSS_DL_CTR_TCLSEED_GEOM) ? "GEOM-" :
				   (seed & NSS_DL_CTR_TCLSEED_DONE) ? "" : "unseeded-",
				   seed & ~(NSS_DL_CTR_TCLSEED_GEOM | NSS_DL_CTR_TCLSEED_DONE),
				   ext_rd(nw, off + NSS_DL_CTR_DBGVAL),
				   ext_rd(nw, off + NSS_DL_CTR_DBGPH),
				   ext_rd(nw, off + NSS_DL_CTR_BADBUF),
				   ext_rd(nw, off + NSS_DL_CTR_LASTBAD),
				   ext_rd(nw, off + NSS_DL_CTR_SPLIT));
			/*
			 * The lane's real window: every rejected completion is a pool buffer that never
			 * returns to RXFILL, so in-flight at idle == alien and the usable window is
			 * lanebuf - alien. The per-clause split names a leak.
			 */
			seq_printf(m, " tclfull=%u codel=%u prio=%u cap=%u inflight=%u", ext_rd(nw, off + NSS_DL_CTR_TCLFULL),
				   ext_rd(nw, off + NSS_DL_CTR_CODELDROP), ext_rd(nw, off + NSS_DL_CTR_PRIOBYPASS),
				   ext_rd(nw, off + NSS_DL_CTR_AQLCAP),
				   ext_rd(nw, off + NSS_DL_CTR_RESOLVED) - ext_rd(nw, off + NSS_DL_CTR_COMPLETED));
			seq_printf(m, " backlog=%u/%u", ext_rd(nw, off + NSS_DL_CTR_BLN), ext_rd(nw, off + NSS_DL_CTR_BLIN));
			seq_printf(m, " vc=%08x/%u/%08x/%08x", ext_rd(nw, off + NSS_DL_CTR_VCSTATE),
				   ext_rd(nw, off + NSS_DL_CTR_VCFILL), ext_rd(nw, off + NSS_DL_CTR_VCW3),
				   ext_rd(nw, off + NSS_DL_CTR_VCMAC));
			seq_printf(m, " alien=%u[lane=%u seq=%u slot=%u addr=%u] lastalien=%08x/%08x",
				   ext_rd(nw, off + NSS_DL_CTR_WBMALIEN),
				   ext_rd(nw, off + NSS_DL_CTR_WBMALIEN_LANE),
				   ext_rd(nw, off + NSS_DL_CTR_WBMALIEN_SEQ),
				   ext_rd(nw, off + NSS_DL_CTR_WBMALIEN_SLOT),
				   ext_rd(nw, off + NSS_DL_CTR_WBMALIEN_ADDR),
				   ext_rd(nw, off + NSS_DL_CTR_WBMLASTALIEN0),
				   ext_rd(nw, off + NSS_DL_CTR_WBMLASTALIEN));
		}
		seq_puts(m, "\n");
		/*
		 * The perf meter (fixed format, parsed by a tool -- do not reword): one line per worker
		 * li 0..3. idlet/nowt are the lane's 25 MHz idle accumulator and its clock at publish
		 * (u32, wrap ~171 s); between two samples utilisation = 1 - dIDLET/dNOWT and busy
		 * ticks/frame = (dNOWT - dIDLET) / d(ulreaped + dlreaped).
		 */
		for (t = 1; t <= LANEWD_LANES; t++) {
			u32 off = (u32)t * NSS_DL_RING_STRIDE;

			seq_printf(m, "perf li%d idlet=%u nowt=%u ulreaped=%u dlreaped=%u\n", t - 1,
				   ext_rd(nw, off + NSS_LANE_CTR_IDLET), ext_rd(nw, off + NSS_LANE_CTR_NOWT),
				   ext_rd(nw, off + NSS_UL_CTR_REAPED), ext_rd(nw, off + NSS_DL_CTR_REAPED));
		}
		lanewd_show(nw, m);
		/*
		 * The firmware's own refusals to hand an address to hardware (ath11k's soc_dp_stats show
		 * only the host side). hostowned = recycles refused because the host had already taken
		 * the buffer back (the first latched as pdev/bid + the address it would have posted);
		 * miss = recycles with no table entry that posted the raw reaped word0; skip = pd/bid out
		 * of range; wildpost/wildtcl/wildstore/rfhpseed/excbadcap/addrhi = the wild-write bounds
		 * checks. Published every 1024 DL batches and at idle: at most one refresh stale.
		 */
		seq_puts(m, "dlguard (fw refusals, per-worker li)");
		for (t = 1; t <= (int)nlx; t++) {
			u32 off = (u32)t * NSS_DL_RING_STRIDE;
			u32 hb = ext_rd(nw, off + NSS_DL_CTR_HOWNBID);
			u32 eb = ext_rd(nw, off + NSS_DL_CTR_EARLY_BID);
			u32 xb = ext_rd(nw, off + NSS_DL_CTR_EXCDUP_BID);

			seq_printf(m, " li%d hostowned=%u first=%s%u/%u@%08x excstale=%u excretout=%u first=%s%u/%u@%08x retoutby=%u/%u/%u early=%u/%u/%u efirst=%s%u:%u/%u@%08x age=%u unclaimed=%u rbrearly=%u excdup=%u xfirst=%s%u/%u@%08x xrefused=%u overrun=%u orefused=%u lagmax=%u miss=%u skip=%u wildpost=%u wildtcl=%u wildstore=%u rfhpseed=%u excbadcap=%u addrhi=%u",
				   t - 1,
				   ext_rd(nw, off + NSS_DL_CTR_HOSTOWNED),
				   hb ? "pd" : "none-", hb ? ((hb - 1u) >> 16) : 0u, hb ? ((hb - 1u) & 0xffffu) : 0u,
				   ext_rd(nw, off + NSS_DL_CTR_HOWNPA),
				   ext_rd(nw, off + NSS_DL_CTR_EXCSTALE),	/* exceptions refused: stale cookie */
				   ext_rd(nw, off + NSS_DL_CTR_EXCRETOUT),	/* replacement under a still-outstanding cookie */
				   ext_rd(nw, off + NSS_DL_CTR_EXCRETOUT_BID) ? "pd" : "none-",
				   ext_rd(nw, off + NSS_DL_CTR_EXCRETOUT_BID) ? ((ext_rd(nw, off + NSS_DL_CTR_EXCRETOUT_BID) - 1u) >> 16) : 0u,
				   ext_rd(nw, off + NSS_DL_CTR_EXCRETOUT_BID) ? ((ext_rd(nw, off + NSS_DL_CTR_EXCRETOUT_BID) - 1u) & 0xffffu) : 0u,
				   ext_rd(nw, off + NSS_DL_CTR_EXCRETOUT_PA),
				   ext_rd(nw, off + NSS_DL_CTR_EXCRETOUT_EG),	/* by the path that posted the outstanding buffer */
				   ext_rd(nw, off + NSS_DL_CTR_EXCRETOUT_EXC),
				   ext_rd(nw, off + NSS_DL_CTR_EXCRETOUT_RBR),
				   ext_rd(nw, off + NSS_DL_CTR_EARLY16),	/* reaps < 16/128/1024 admits after admit */
				   ext_rd(nw, off + NSS_DL_CTR_EARLY128),
				   ext_rd(nw, off + NSS_DL_CTR_EARLY1024),
				   eb ? "path" : "none-", eb ? ((eb - 1u) >> 28) : 0u,
				   eb ? (((eb - 1u) >> 16) & 0xfffu) : 0u, eb ? ((eb - 1u) & 0xffffu) : 0u,
				   ext_rd(nw, off + NSS_DL_CTR_EARLY_PA),
				   ext_rd(nw, off + NSS_DL_CTR_EARLY_AGE),
				   ext_rd(nw, off + NSS_DL_CTR_REAPUNCLAIMED),
				   ext_rd(nw, off + NSS_DL_CTR_RBREARLY),
				   ext_rd(nw, off + NSS_DL_CTR_EXCDUP),	/* second reap of a cookie already excepted */
				   xb ? "pd" : "none-", xb ? ((xb - 1u) >> 16) : 0u, xb ? ((xb - 1u) & 0xffffu) : 0u,
				   ext_rd(nw, off + NSS_DL_CTR_EXCDUP_PA),
				   ext_rd(nw, off + NSS_DL_CTR_EXCDUP_REFUSED),
				   ext_rd(nw, off + NSS_DL_CTR_EXCOVERRUN),	/* produce could overwrite an unreclaimed return */
				   ext_rd(nw, off + NSS_DL_CTR_EXCOVERRUN_REFUSED),
				   ext_rd(nw, off + NSS_DL_CTR_EXCLAGMAX),
				   ext_rd(nw, off + NSS_DL_CTR_BUFTABMISS),
				   ext_rd(nw, off + NSS_DL_CTR_BUFTABSKIP),
				   ext_rd(nw, off + NSS_DL_CTR_WILDPOST),
				   ext_rd(nw, off + NSS_DL_CTR_WILDTCL),
				   ext_rd(nw, off + NSS_DL_CTR_WILDSTORE),
				   ext_rd(nw, off + NSS_DL_CTR_RFHPSEED),
				   ext_rd(nw, off + NSS_DL_CTR_EXCBADCAP),
				   ext_rd(nw, off + NSS_DL_CTR_BADADDRHI));
		}
		seq_puts(m, "\n");
		/*
		 * Where the worker is, not what it last published (a DIAG image; see MBF_WCTX_MODE). pc=0
		 * trap=0 on a non-frozen worker under mode 0 is normal: tid0 has not sampled it. A
		 * nonzero trap cause says the context faulted, which crumbs cannot tell from a stall.
		 */
		if (fw_diag) {
			u32 wm = readl(mb0 + MBF_WCTX_MODE);

			seq_printf(m, "wctx   (tid0-sampled worker ctx) mode=%u", wm);
			for (t = 1; t <= (int)nl && t <= 2; t++) {
				u32 pc = readl(mb0 + MBF_WPC + (u32)(t - 1) * 4u);
				u32 tr = readl(mb0 + MBF_WTRAP + (u32)(t - 1) * 4u);

				/*
				 * bit31 = sampled while frozen; bit30 = republished live after the lane
				 * advanced; neither = never sampled
				 */
				seq_printf(m, " li%d(tid%d) pc=0x%08x trap=0x%06x %s", t - 1, t + 1,
					   pc, tr & 0x3fffffffu, (tr & 0x80000000u) ? "FROZEN" :
					   (tr & 0x40000000u) ? "live" : "unsampled");
			}
			seq_puts(m, "\n");
		}
	}
	if (nw->ul_mb0) {
		/* the firmware's refill queue (its forensic words, refreshed every 1024 fills): a
		 * buffer it cannot queue is parked for good, its id with it */
		u32 p1 = readl(nw->ul_mb0 + MBF_WPC + 4u), t0 = readl(nw->ul_mb0 + MBF_WTRAP);
		u32 t1 = readl(nw->ul_mb0 + MBF_WTRAP + 4u);

		seq_printf(m, "rfpool   written=%u q_lp0=%u hiwater_lp0=%u overflow=%u infl_overrun=%u tpbad=%u blmax=%u bl1k=%u\n",
			   readl(nw->ul_mb0 + MBF_WPC), p1 & 0xffffu, p1 >> 16, t1 >> 16, (t1 >> 8) & 0xffu,
			   t1 & 0xffu, t0 & 0xffffu, t0 >> 16);
	}
	nss_tables_wds_show(nw, m);
	if (nw->ul_ext) {
		int li;

		/*
		 * The doorbell guard: the fw refuses to ring a TCL head outside the SoC WCSS window (a
		 * UBI32 write into a PCIe BAR is answered Unsupported Request -> AER -> SoC reset).
		 * refused > 0 = a lane whose TCL head the firmware does not write (the relay's, or
		 * held); lastpa the address.
		 */
		seq_puts(m, "dl_doorbell");
		for (li = 0; li < LANEWD_LANES; li++) {
			u32 off = (u32)(li + 1) * NSS_DL_RING_STRIDE;

			seq_printf(m, " [%d] refused=%u lastpa=0x%08x", li,
				   ext_rd(nw, off + NSS_DL_CTR_BADDB),
				   ext_rd(nw, off + NSS_DL_CTR_LASTDB));
		}
		seq_printf(m, "  (fw-written windows 0x%08x-0x%08x, PCIe 0x%08x-0x%08x when handed over; fw_rings=%d hold=%u)\n",
			   NSS_SOC_MMIO_LO, NSS_SOC_MMIO_HI, NSS_PCIE_MMIO_LO, NSS_PCIE_MMIO_HI,
			   nw->fw_rings, nw->ul_mb0 ? readl(nw->ul_mb0 + MBF_PCIE_HOLD) : 0u);
	}
	if (nw->ul_relay) {
		int r;

		/*
		 * The REO destination rings' fill, from ath11k's relay slot: relayHP = the MAC's
		 * produced index (the tick's HP bridge, refreshed every 10 ms), relayTP = the index the
		 * fw consumed. Word indexes (/16 = entries). Fill climbing toward the ring size under the
		 * offload = the TP relay is not reaching the HW: MAC backpressure, then starved beacons.
		 */
		u32 rbase = (DDR_PA + NSS_RELAY_OFF) - (DDR_PA + NSS_RGN_HANDOFF_OFF);	/* ul_relay maps the handoff region */

		seq_puts(m, "reo ");
		for (r = 0; r < 4; r++) {
			/* ring size in words, from the handoff (slot 0, e[2] = num_entries) */
			u32 ne = readl(nw->ul_relay + NSS_OFF(nss_handoff, reo) + r * sizeof(struct nss_handoff_reo_ring)
				       + NSS_OFF(nss_handoff_reo_ring, nent)) * NSS_REO_ESIZE_W;
			u32 mask = (ne && !(ne & (ne - 1))) ? ne - 1 : 0x7fffu;
			u32 hp = readl(nw->ul_relay + rbase + NSS_RELAY_HP_OFF + 4 * r) & mask;
			u32 tp = readl(nw->ul_relay + rbase + NSS_RELAY_TP_OFF + 4 * r) & mask;

			seq_printf(m, " [%d] relayHP=%u relayTP=%u fill=%u/%u", r,
				   hp, tp, ((hp - tp) & mask) / NSS_REO_ESIZE_W, ne / NSS_REO_ESIZE_W);
		}
		seq_puts(m, "\n");
	}
	{
		int q7 = qca_edma_nss_queue_ring(7);

		if (q7 >= 0)
			seq_printf(m, "edma     q7->ring%d\n", q7);
	}
	return 0;
}

static int nss_ul_open(struct inode *ino, struct file *f)
{
	return single_open(f, nss_ul_show, ino->i_private);
}

static const struct file_operations nss_ul_fops = {
	.owner   = THIS_MODULE,
	.open    = nss_ul_open,
	.read    = seq_read,
	.llseek  = seq_lseek,
	.release = single_release,
};

/* the refill ids per logical pdev and the firmware's claim on them: a full scan of the buffer
 * table (~128 K uncached reads), kept out of status, which LuCI polls */
static int nss_buftab_show(struct seq_file *m, void *v)
{
	struct nss_wifi *nw = m->private;

	mutex_lock(&nw->nss_wifi_lock);
	nss_tables_buftab_show(nw, m);
	mutex_unlock(&nw->nss_wifi_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(nss_buftab);

/* Event-wake experiment (debugfs ring_irq): read = every staged lane's RXDESC ring with its
 * packet-interrupt mask, status and control words; write "<lane> <0|1>" = mask that ring's
 * interrupt off or on (qca_edma keeps it masked, nobody on the host serves it). With it on,
 * traffic on the lane shows whether the ring's interrupt line reaches the NSS core: a new
 * bit in the fw's intseen banks. Lane li's RXDESC ring is li + 4 (stage: ringid = L + 3,
 * L 1-based).
 */
static int nss_ring_irq_show(struct seq_file *m, void *v)
{
	struct nss_wifi *nw = m->private;
	u32 i, n = nw->lanes_staged, mask, stat, ctrl;

	for (i = 0; i < n; i++) {
		if (qca_edma_nss_rxdesc_irq_state(i + 4u, &mask, &stat, &ctrl))
			seq_printf(m, "lane%u ring%u: not held\n", i, i + 4u);
		else
			seq_printf(m, "lane%u ring%u: int_mask=%#x int_stat=%#x int_ctrl=%#x\n",
				   i, i + 4u, mask, stat, ctrl);
	}
	return 0;
}

static int nss_ring_irq_open(struct inode *ino, struct file *f)
{
	return single_open(f, nss_ring_irq_show, ino->i_private);
}

static ssize_t nss_ring_irq_write(struct file *f, const char __user *ubuf, size_t len, loff_t *off)
{
	struct nss_wifi *nw = ((struct seq_file *)f->private_data)->private;
	char buf[32];
	unsigned int li, on;
	int rc;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';
	if (sscanf(buf, "%u %u", &li, &on) != 2 || li >= nw->lanes_staged || on > 1)
		return -EINVAL;
	rc = qca_edma_nss_rxdesc_irq(li + 4u, on);
	if (rc)
		return rc;
	pr_info("nss-wifi: ring_irq: lane%u ring%u packet interrupt %s (event-wake experiment)\n",
		li, li + 4u, on ? "unmasked" : "masked");
	return len;
}

static const struct file_operations nss_ring_irq_fops = {
	.owner   = THIS_MODULE,
	.open    = nss_ring_irq_open,
	.read    = seq_read,
	.write   = nss_ring_irq_write,
	.llseek  = seq_lseek,
	.release = single_release,
};

/*
 * Stop every writer of the QCN9074's ring registers before the devices go down: the firmware's
 * (requirement p: MBF_PCIE_HOLD) and the relay's. A device shutdown is not a teardown either hears
 * about, and a BAR access after ath11k_pci's shutdown powered the card down is an asynchronous
 * SError (a panic). Reboot notifiers run before device_shutdown().
 */
static int nss_wifi_reboot(struct notifier_block *nb, unsigned long action, void *data)
{
	struct nss_wifi *nw = container_of(nb, struct nss_wifi, reboot_nb);

	cancel_delayed_work_sync(&nw->lanewd_work);	/* shutdown parks the lanes: not a stall */
	/* the firmware's own PCIe writes stop too: ath11k_pci's shutdown powers the card down */
	nss_wifi_pcie_hold(nw, true);
	if (nw->wbm_relay_on) {
		wbm_relay_stop(nw);
		pr_info("nss-wifi: reboot -- relay stopped before device shutdown\n");
	}
	return NOTIFY_DONE;
}

static const struct notifier_block nss_wifi_reboot_nb = {
	.notifier_call = nss_wifi_reboot,
	.priority = INT_MAX,	/* before anything that tears devices down */
};

/*
 * The fw's in-place in-flight record (UL_INFL_N): an in-place ulcap above it injects frames the fw
 * never records, one MAC RX buffer leaked per overrun. Host-only bound, so not in the stamped
 * contract headers.
 */
#define NSS_UL_INFL_N		64u
/*
 * An inject ring takes the TXCMPL ring of the same number, and the EDMA has eight of those
 * (qca_edma refuses a reserve past soc->txcmpl_ring); setup_inject_ring programs only
 * TXDESC2CMPL_MAP_0, 3 bits per ring for rings 0..9, so this is also under that.
 */
#define NSS_INJ_RING_LIMIT	8

/*
 * The arm's settings are indexes and depths: a lane picks its EDMA rings and DDR block, inj_ring +
 * lane an EDMA TX ring and a BIT() shift, ulcap the in-flight bound. A value the arm cannot honour
 * is refused before anything is mapped or staged.
 */
static int nss_wifi_check_params(struct nss_wifi *nw)
{
	u32 nl = ul_inject_lanes(nw);

	if (nw->lanes < 0 || nw->lanes > (int)NSS_DL_LANES_MAX || nw->lanes > (int)ARRAY_SIZE(nw->lanedev)) {
		pr_err("nss-wifi: lanes=%d outside 0..%u -- refusing\n", nw->lanes, NSS_DL_LANES_MAX);
		return -EINVAL;
	}
	if (nw->ulcap < 1 || nw->ulcap > (int)NSS_UL_INFL_N) {
		pr_err("nss-wifi: ulcap=%d must be 1..%u (the fw in-flight record) -- refusing\n",
		       nw->ulcap, NSS_UL_INFL_N);
		return -EINVAL;
	}
	if (nw->inj_ring < 0 || nw->inj_ring + (int)nl > NSS_INJ_RING_LIMIT) {
		pr_err("nss-wifi: inj_ring=%d + %u inject lanes exceeds EDMA TX rings 0..%d -- refusing\n",
		       nw->inj_ring, nl, NSS_INJ_RING_LIMIT - 1);
		return -EINVAL;
	}
	return 0;
}

/*
 * The service's lifetime state: the contract windows, nss-wifi/status, the lane watchdog and the
 * notifiers. Set up by probe, torn down by remove; arming is separate (nss_wifi_arm).
 */
static int nss_wifi_infra_up(struct nss_wifi *nw)
{
	/*
	 * the firmware rings the EDMA registers of its lanes' rings at NSS_EDMA_BASE: qca_edma's
	 * block must be there
	 */
	{
		phys_addr_t epa = qca_edma_nss_base();

		if (epa != NSS_EDMA_BASE) {
			pr_err("nss-wifi: %s (the firmware's EDMA is at 0x%08x) -- not loading\n",
			       epa ? "qca_edma's register block is elsewhere" : "qca_edma has not probed",
			       NSS_EDMA_BASE);
			return epa ? -ENODEV : -EPROBE_DEFER;
		}
	}

	/* the mailbox, for the status file and the watchdog (mapped while the module is loaded) */
	nw->ul_mb0 = ioremap(DDR_PA + MB0_OFF, 0x1000u);
	if (!nw->ul_mb0) {
		pr_err("nss-wifi: ioremap of the mailbox failed\n");
		return -ENOMEM;
	}
	/*
	 * publish the policy word now: a warm reboot leaves the no-map DDR holding whatever the
	 * previous run wrote
	 */
	writel(NSS_WCTX_MODE, nw->ul_mb0 + MBF_WCTX_MODE);
	/*
	 * and clear the samples: under mode 0 the fw writes them only once a worker freezes, so a
	 * previous arm's FROZEN pc would read as this one's
	 */
	writel(0, nw->ul_mb0 + MBF_WPC);
	writel(0, nw->ul_mb0 + MBF_WPC + 4u);
	writel(0, nw->ul_mb0 + MBF_WTRAP);
	writel(0, nw->ul_mb0 + MBF_WTRAP + 4u);
	wmb();	/* the policy and the cleared samples before the fw's next read */
	nw->ul_ext = ioremap(NSS_UL_EXT_PA, NSS_UL_EXT_SPAN);
	nw->ul_ext_len = nw->ul_ext ? NSS_UL_EXT_SPAN : 0u;
	nw->ul_relay = ioremap((DDR_PA + NSS_RGN_HANDOFF_OFF), 0x1000u);
	/*
	 * the full readout is a diagnostic, in debugfs; what the boot script and LuCI need are the
	 * device's sysfs attributes
	 */
	nw->ul_dbg = debugfs_create_dir("nss-wifi", NULL);
	debugfs_create_file("status", 0444, nw->ul_dbg, nw, &nss_ul_fops);
	debugfs_create_file("buftab", 0400, nw->ul_dbg, nw, &nss_buftab_fops);
	debugfs_create_file("ring_irq", 0644, nw->ul_dbg, nw, &nss_ring_irq_fops);
	/* past the only failing return: the lane watchdog may start (exit cancels it) */
	INIT_DELAYED_WORK(&nw->lanewd_work, lanewd_fn);
	nw->dvfs_level = -1;			/* the core clock governor reads the rate in force first */
	schedule_delayed_work(&nw->lanewd_work, msecs_to_jiffies(LANEWD_PERIOD_MS));
	/* past the only failing return: a failed init must not leave the notifier behind */
	register_reboot_notifier(&nw->reboot_nb);
	return 0;
}

/* lane li's depths from its settings (nss_lane_depth_of), as deep as its carve: see nss_lane_deep */
static void nss_lane_depth(struct nss_wifi *nw, int li, struct nss_lane_depth *d)
{
	if (nss_lane_depth_of(nw->lanebuf[nw->lane_of[li]], nw->lanecap[nw->lane_of[li]],
			      nw->lanepci[li] && !nss_pci_pool_in_region(nw),
			      nss_lane_deep(nw, li) ? NSS_DL_NENT_MAX_DEEP : NSS_DL_NENT_MAX, d))
		pr_warn("lanes: lanebuf=%d exceeds the fw deferred-recycle FIFO (NSS_PEND_N=%u) -- in-flight window clamped to %u\n",
			nw->lanebuf[nw->lane_of[li]], NSS_PEND_N, NSS_PEND_N - 1u);
}

/*
 * Every staged lane's queue targets and cap ceiling into its nss_lane_tune entry (ABI 3.8): at the
 * arm, after the staging, and whenever lane_aql_us / lane_codel_us / lane_capmax change. The
 * firmware reads it every 100 ms and takes each field in range (0 = its built-in default); an image
 * without NSS_CAP_LIVE_TUNE never looks, so nothing is written to it. Which values make a
 * "profile" is user space's (/etc/config/nss, LuCI): the driver only carries them.
 */
static void nss_lane_tune_write(struct nss_wifi *nw)
{
	void __iomem *t;
	int li;

	if (!(nw->fw_caps & NSS_CAP_LIVE_TUNE) || nw->lanes <= 0)
		return;
	t = ioremap(DDR_PA + NSS_RGN_LANEGEOM_OFF + NSS_LANE_TUNE_OFF,
		    NSS_DL_LANES_MAX * sizeof(struct nss_lane_tune));
	if (!t)
		return;
	for (li = 0; li < nw->lanes && li < (int)NSS_DL_LANES_MAX; li++) {
		const int n = nw->lane_of[li];
		void __iomem *e = t + li * sizeof(struct nss_lane_tune);

		writel((u32)nw->lane_aql_us[n], e + NSS_OFF(nss_lane_tune, aql_us));
		writel((u32)nw->lane_codel_us[n], e + NSS_OFF(nss_lane_tune, codel_us));
		writel((u32)nw->lane_capmax[n], e + NSS_OFF(nss_lane_tune, cap));
		/* an image without the bit reads the word as reserved: write it only for one that has it */
		writel(nw->fw_caps & NSS_CAP_SPARSE_TID ? (u32)nw->lane_sparse_tid[n] : 0u,
		       e + NSS_OFF(nss_lane_tune, sparse_tid));
	}
	wmb();	/* the entries out before anyone reads them back */
	iounmap(t);
}

/*
 * Stage every lane held, then arm the uplink -- only after every lane staged. The lane arrays
 * were filled by nss_wifi_resolve_lanes(). Returns 0 when the firmware is armed.
 */
static int nss_wifi_do_arm(struct nss_wifi *nw)
{
	void __iomem *ddr;
	int rc = nss_wifi_check_params(nw);

	if (rc)
		return rc;
	/* the TCL rings first (-EAGAIN: the caller asks again), before anything is mapped or staged */
	if (nw->lanes > 0) {
		rc = stage_reserve_tcl(nw);
		if (rc)
			return rc;
	}
	ddr = ioremap(DDR_PA, DDR_SPAN);
	if (!ddr)
		return -ENOMEM;
	nw->lanes_staged = 0;
	nss_mb_session_reset(nw);	/* a fresh image: its mailbox starts zeroed */
	nw->fw_rings = fw_rings;	/* requirement (p): this arm's writer of the radios' pointers */
	memset(nw->lane_dbown, 0, sizeof(nw->lane_dbown));
	memset(nw->lane_rxflags, 0, sizeof(nw->lane_rxflags));
	memset(nw->reo_fw_tp, 0, sizeof(nw->reo_fw_tp));
	nw->lanes_wbm = 0;
	/* one worker thread per radio, all staged held */
	if (nw->lanes > 0) {
		int li;

		for (li = 0; li < nw->lanes; li++) {
			struct nss_lane_depth d;

			nss_lane_depth(nw, li, &d);
			pr_info("lanes: staging lane %d/%d (dt lane %d dev=%d tcl=%d pci=%d pool=%u ring=%u cap=%u)\n",
				li + 1, nw->lanes, nw->lane_of[li], nw->lanedev[li], nw->lanetcl[li], nw->lanepci[li],
				d.nbuf, d.nent, d.cap);
			stage_dl_lane(nw, ddr, li, &d);
		}
		nss_lane_tune_write(nw);	/* the lanes' queue targets, before they are released */
	}
	/*
	 * Arm the uplink only on a complete staging: a lane that did not stage leaves the firmware
	 * waiting for its config, and the arm fails.
	 */
	if (nw->lanes > 0) {
		if (nw->lanes_staged == nw->lanes) {
			rc = rig_uplinkarm(nw, ddr);
		} else {
			pr_err("lanes: %d of %d lanes staged -- NOT arming the uplink\n", nw->lanes_staged, nw->lanes);
			rc = -EIO;
		}
	}

	iounmap(ddr);
	return rc;
}

static void nss_wifi_infra_down(struct nss_wifi *nw)
{
	cancel_delayed_work_sync(&nw->lanewd_work);	/* before any unmap below */

	unregister_reboot_notifier(&nw->reboot_nb);
	/*
	 * the readout first and WITHOUT nss_wifi_lock: debugfs removal waits for readers, and a
	 * reader holds that lock for the whole readout
	 */
	debugfs_remove_recursive(nw->ul_dbg);
	nw->ul_dbg = NULL;

	mutex_lock(&nw->nss_wifi_lock);	/* vs the param setters */
	if (nw->ul_mb0) {
		iounmap(nw->ul_mb0);
		nw->ul_mb0 = NULL;
	}
	if (nw->ul_ext) {
		iounmap(nw->ul_ext);
		nw->ul_ext = NULL;
		nw->ul_ext_len = 0u;
	}
	if (nw->dbg_tcl_fw) {
		memunmap(nw->dbg_tcl_fw);
		nw->dbg_tcl_fw = NULL;
	}
	if (nw->dbg_tcl_host) {
		memunmap(nw->dbg_tcl_host);
		nw->dbg_tcl_host = NULL;
	}
	if (nw->ul_relay) {
		iounmap(nw->ul_relay);
		nw->ul_relay = NULL;
	}
	mutex_unlock(&nw->nss_wifi_lock);
	pr_info("nss-wifi: unloaded\n");
}

/*
 * The service device: the qcom,ipq8074-nss-wifi child of the NSS core it runs on.
 * One lane@N child per radio the firmware serves, in worker order. qcom,radio = <&dev pdev>
 * names the radio: its ath11k device node (the SoC's wifi node, or the PCIe card's) and the pdev
 * on it (the SoC: 0 = 5 GHz, 1 = 2.4 GHz). Everything else about a lane is derived:
 *   the TCL ring    ath11k reserves the last data rings of a device the firmware drives; the
 *                   device's lanes take them in lane order, the last lane the last ring
 *   the frame pool  the most the lane holds (lane_buffers_max: the region carve for an AHB
 *                   radio, a dma_alloc pool the card DMAs from for a PCIe one)
 *   the in-flight cap and the spare pool  by the radio's band, at the arm (nss_wifi_band_defaults)
 * The pool and the in-flight cap can be changed through sysfs before the arm. The lane binds to
 * its radio's ath11k handoff slot by the phandle ath11k publishes in TXGEOM (ABI 2.2), and its
 * default egress vdev is the radio's first AP.
 */
#define NSS_WIFI_MAX_LANES	(sizeof_field(struct nss_wifi, lanedev) / sizeof(int))

/* Does a lane carry this ath11k device (ath11k asks: only a served device's rings are handed over)? */
bool nss_wifi_serves(void *priv, const struct device_node *np)
{
	struct nss_wifi *nw = priv;
	int n;

	for (n = 0; n < nw->nss_wifi_nlanes; n++)
		if (nw->lane_dt[n].wifi == np)
			return true;
	return false;
}

static bool nss_wifi_node_on_pci(struct device_node *np)
{
	struct device_node *p = of_get_parent(np);
	bool pci = false;

	for (; p && !pci; p = of_get_next_parent(p))
		pci = of_node_is_type(p, "pci");
	of_node_put(p);
	return pci;
}

/*
 * The region lanes' frame pools (ABI 3.5): the service node's memory-region -- no-map, below 4 GB,
 * NSS_DL_POOL_RGN_SZ on a board that sizes it as ipq8074-nss.dtsi does -- else the fallback area
 * of the NSS region (2048 buffers a lane). Cut into NSS_DL_POOL_SLICES slices of at most
 * NSS_DL_POOL_LANE, each a whole number of buffers. Before the lanes are parsed: a lane's largest
 * pool is its slice.
 */
static void nss_wifi_pool_region(struct nss_wifi *nw, struct device *dev)
{
	struct device_node *np = of_parse_phandle(dev->of_node, "memory-region", 0);
	struct reserved_mem *rmem = np ? of_reserved_mem_lookup(np) : NULL;
	u64 size = NSS_DL_POOL_LEGACY_SZ;

	of_node_put(np);
	nw->pool_pa = 0;
	if (rmem && rmem->base && rmem->size >= NSS_DL_POOL_LEGACY_SZ &&
	    rmem->base + rmem->size <= SZ_4G) {	/* every contract word is 32 bits */
		nw->pool_pa = rmem->base;
		size = rmem->size;
	} else {
		dev_warn(dev, "no frame-pool region (memory-region) of %u MB: the NSS region holds the pools\n",
			 NSS_DL_POOL_LEGACY_SZ >> 20);
	}
	{
		const u64 total = size;

		size = min_t(u64, div_u64(size, NSS_DL_POOL_SLICES), NSS_DL_POOL_LANE);
		nw->pool_slice = (u32)size & ~(NSS_DL_BUFSZ - 1u);
		nw->pool_nslices = nw->pool_slice ? (u32)min_t(u64, div_u64(total, nw->pool_slice), 4u) : 0u;
	}
	dev_info(dev, "frame pools: %u slices of %u buffers at %pa (%u in the region)\n", NSS_DL_POOL_SLICES,
		 nw->pool_slice / NSS_DL_BUFSZ, &nw->pool_pa, nw->pool_nslices);
}

static phys_addr_t nss_wifi_pool_pa(struct nss_wifi *nw)
{
	return nw->pool_pa ?: DDR_PA + NSS_DL_POOL_OFF;
}

/*
 * A lane's largest frame pool: its slice of the pool region, up to the firmware's in-flight table,
 * or what a dma_alloc gets when the pool is DMA memory of its own (a PCIe radio's lane).
 */
static int lane_buffers_max(struct nss_wifi *nw, int n)
{
	if (nw->lane_dt[n].pci && !nss_pci_pool_in_region(nw))
		return (int)NSS_DL_PCI_POOL_MAX - 1;
	return (int)min(nw->pool_slice / NSS_DL_BUFSZ, NSS_PEND_N) - 1;
}

static int nss_wifi_parse_dt(struct nss_wifi *nw, struct device *dev)
{
	struct device_node *child;
	int n = 0;

	for_each_available_child_of_node(dev->of_node, child) {
		struct of_phandle_args radio;
		u32 reg;
		int m;

		if (of_property_read_u32(child, "reg", &reg) || reg != (u32)n || n >= (int)NSS_WIFI_MAX_LANES) {
			of_node_put(child);
			return dev_err_probe(dev, -EINVAL, "lane nodes must be lane@0.. in order, at most %zu\n",
					     NSS_WIFI_MAX_LANES);
		}
		if (of_parse_phandle_with_fixed_args(child, "qcom,radio", 1, 0, &radio)) {
			of_node_put(child);
			return dev_err_probe(dev, -EINVAL, "lane %d: no qcom,radio = <&device pdev>\n", n);
		}
		if (radio.args[0] > 1u) {
			of_node_put(child);
			return dev_err_probe(dev, -EINVAL,
					     "lane %d: qcom,radio pdev %u: a device has pdev 0 and 1\n",
					     n, radio.args[0]);
		}
		nw->lane_dt[n].wifi = radio.np;
		nw->lane_dt[n].radio = radio.args[0];
		nw->lane_dt[n].pci = nss_wifi_node_on_pci(nw->lane_dt[n].wifi);
		nw->lane_dt[n].spare = 0;
		nw->lanebuf[n] = lane_buffers_max(nw, n);
		nw->lanecap[n] = 0;
		/* this lane takes the ring before the ones the device's later lanes take */
		nw->lane_dt[n].tcl = -1;
		for (m = 0; m < n; m++)
			if (nw->lane_dt[m].wifi == nw->lane_dt[n].wifi)
				nw->lane_dt[m].tcl--;
		n++;
	}
	if (!n)
		return dev_err_probe(dev, -EINVAL, "no lane@N child nodes\n");
	nw->nss_wifi_nlanes = n;
	for (n = 0; n < nw->nss_wifi_nlanes; n++)
		dev_info(dev, "lane %d: %pOFn pdev %u (%s), TCL ring %d from the last, %d buffers\n", n,
			 nw->lane_dt[n].wifi, nw->lane_dt[n].radio, nw->lane_dt[n].pci ? "PCIe" : "AHB",
			 -1 - nw->lane_dt[n].tcl, nw->lanebuf[n]);
	return 0;
}

/*
 * The lane defaults that follow the radio's band, set at the arm from its AP. The in-flight cap is
 * a CEILING: the firmware's airtime queue limit sets the depth in force below it from the radio's
 * queueing delay. On a PCIe radio (the QCN9074 at 6 GHz) it is seven eighths of the pool (1791 of
 * 2047; the rest keeps the EDMA's RXFILL ring supplied): half the pool, the old fixed cap,
 * starved the radio under a full queue and stood 10-30 ms of loaded RTT; with the limit +10 %
 * air and 5-9 ms (2026-10-15). On a 5 GHz SoC radio half the pool, at most 1023 (1023 of the
 * 8191-frame pool; the backlog holds what waits beyond it). 256 on a 2.4 GHz one: 128 held the
 * radio to ~59 MPDUs a PPDU and 0.30 Gbit/s against native's ~75 and 0.35-0.37; 256 is native's
 * rate (deeper adds nothing) at a loaded RTT no worse than native's (2026-10-17). The spare pool,
 * extra RX buffers that keep the radio's refill ring full while the firmware returns in-place
 * uplink buffers, is for the high-rate radios. A cap written through sysfs (lane_inflight) is kept.
 */
#define NSS_WIFI_INFLIGHT_2G	256
#define NSS_WIFI_INFLIGHT_MAX	1791
#define NSS_WIFI_INFLIGHT_SOC	1023
#define NSS_WIFI_SPARE_HI	2000u

static void nss_wifi_band_defaults(struct nss_wifi *nw, int n, int ifindex)
{
	struct net_device *nd;
	bool lo = false;

	rcu_read_lock();
	nd = dev_get_by_index_rcu(&init_net, ifindex);
	if (nd && nd->ieee80211_ptr && nd->ieee80211_ptr->wiphy) {
		struct wiphy *w = nd->ieee80211_ptr->wiphy;

		strscpy(nw->lane_phy[n], wiphy_name(w), sizeof(nw->lane_phy[n]));

		lo = w->bands[NL80211_BAND_2GHZ] && !w->bands[NL80211_BAND_5GHZ] &&
		     !w->bands[NL80211_BAND_6GHZ];
	}
	rcu_read_unlock();
	nw->lane_dt[n].spare = lo ? 0u : NSS_WIFI_SPARE_HI;
	if (!nw->lanecap[n])
		nw->lanecap[n] = lo ? NSS_WIFI_INFLIGHT_2G :
				 nw->lane_dt[n].pci ? min(nw->lanebuf[n] - nw->lanebuf[n] / 8, NSS_WIFI_INFLIGHT_MAX)
						    : min((nw->lanebuf[n] + 1) / 2, NSS_WIFI_INFLIGHT_SOC);
}

/* Why a lane is not ready. Said once, and again only when the reason changes. */
enum { LANE_SAID_NOTHING, LANE_SAID_NO_HANDOFF, LANE_SAID_FW_DOWN, LANE_SAID_NO_VIF };

static bool nss_wifi_lane_say(struct nss_wifi *nw, int n, u8 why)
{
	if (nw->lane_said[n] == why)
		return false;
	nw->lane_said[n] = why;
	return true;
}

/*
 * Whether device-tree lane n can run now: its device published its TX handoff (TXGEOM
 * of_phandle; *slot) and its radio has an AP (TDEV: valid, this pdev, an AP; *ifx). Read-only
 * (ath11k's tables), so it may run at any time. -EAGAIN while the device or the AP is missing,
 * -ENOLINK while the device's firmware is down. say: log the reason, when it is a new one.
 */
static int nss_wifi_lane_ready(struct nss_wifi *nw, int n, int *slot, int *ifx, bool say)
{
	struct device *dev = nw->nss_wifi_device;
	u32 ph = nw->lane_dt[n].wifi->phandle;
	int d, s = -1, x = 0;

	for (d = 0; d < (int)NSS_HANDOFF_DEVS && s < 0; d++) {
		u32 *g = memremap(DDR_PA + NSS_TXGEOM_OFF + (u32)d * NSS_TXGEOM_SLOT, NSS_TXGEOM_SLOT, MEMREMAP_WC);

		if (!g)
			continue;
		if (g[NSS_W(nss_txgeom, magic)] == NSS_TXGEOM_MAGIC && ph &&
		    g[NSS_W(nss_txgeom, of_phandle)] == ph)
			s = d;
		memunmap(g);
	}
	if (s < 0) {
		if (say && nss_wifi_lane_say(nw, n, LANE_SAID_NO_HANDOFF))
			dev_info(dev, "lane %d: waiting for %pOFn to publish its TX handoff\n",
				 n, nw->lane_dt[n].wifi);
		return -EAGAIN;
	}
	if (!ath11k_nss_slot_alive(s)) {	/* crashed, or its recovery failed: stale tables */
		if (say && nss_wifi_lane_say(nw, n, LANE_SAID_FW_DOWN))
			dev_info(dev, "lane %d: %pOFn's firmware is down\n",
				 n, nw->lane_dt[n].wifi);
		return -ENOLINK;
	}
	if (s >= (int)NSS_HANDOFF_DEVS_FIT) {
		/* the logical pdev in the exchanged buffers' words has room for two devices */
		dev_err(dev, "lane %d: %pOFn is ath11k's device %d, and the offload exchanges buffers with at most %u devices -- not served\n",
			n, nw->lane_dt[n].wifi, s, NSS_HANDOFF_DEVS_FIT);
		return -ENODEV;
	}
	{
		u32 *v = memremap(DDR_PA + NSS_VDEV_OFF + (u32)s * NSS_VDEV_SLOT, NSS_VDEV_SLOT, MEMREMAP_WB);
		u32 k, nv;

		if (!v)
			return -EAGAIN;	/* like the TXGEOM's: tried again, not a dead arm */
		nv = v[NSS_W(nss_tdev, magic)] == NSS_VDEV_MAGIC ? v[NSS_W(nss_tdev, count)] : 0u;
		if (nv > NSS_VDEV_MAX)
			nv = NSS_VDEV_MAX;
		int xsta = 0;

		/*
		 * The lane transmits with one vdev's TX context: the radio's first AP, or -- on a
		 * radio that is only a station (requirement h: a client, client bridge or repeater
		 * uplink) -- its station vdev, which ath11k publishes only once it is associated
		 * with its AP (the TX context steers every frame to that AP by AST index).
		 */
		for (k = 0; k < nv && !x; k++) {
			u32 *e = &v[NSS_W(nss_tdev, e) + k * NSS_WSZ(nss_tdev_entry)];
			u32 lm = e[NSS_W(nss_tdev_entry, lmac)];
			u32 type = (lm >> 16) & 0xffu;	/* lmac_id | pdev_idx << 8 | vdev_type << 16 */

			if (!(e[NSS_W(nss_tdev_entry, info0)] & NSS_TDEV_INFO0_VALID) ||
			    ((lm >> 8) & 0xffu) != nw->lane_dt[n].radio)
				continue;
			if (type == NSS_TDEV_TYPE_AP)
				x = (int)e[NSS_W(nss_tdev_entry, ifindex)];
			else if (type == NSS_TDEV_TYPE_STA && !xsta)
				xsta = (int)e[NSS_W(nss_tdev_entry, ifindex)];
		}
		if (x <= 0)
			x = xsta;
		memunmap(v);
	}
	if (x <= 0) {
		if (say && nss_wifi_lane_say(nw, n, LANE_SAID_NO_VIF))
			dev_info(dev, "lane %d: waiting for an AP or an associated station on %pOFn radio %u\n",
				 n, nw->lane_dt[n].wifi, nw->lane_dt[n].radio);
		return -EAGAIN;
	}
	if (say)
		nw->lane_said[n] = LANE_SAID_NOTHING;
	*slot = s;
	*ifx = x;
	return 0;
}

/*
 * Bind the lanes to what is running now. ath11k probes and hostapd brings the APs up in their
 * own time, so a lane that is not ready yet is waited for -- up to NSS_WIFI_LANE_WAIT_S after
 * another lane became ready, then the service arms with the lanes it has (a radio disabled in
 * the configuration, a card that did not probe) and lanes_missing names the rest. A lane whose
 * radio's firmware is down is left out at once. -EAGAIN while it waits, or while no lane is
 * ready.
 */
#define NSS_WIFI_LANE_WAIT_S	75u	/* > a 60 s DFS CAC: the radios' APs come up together otherwise */

static int nss_wifi_resolve_lanes(struct nss_wifi *nw)
{
	int slot[4], ifx[4], n, li = 0;
	u32 missing = 0, waiting = 0;

	for (n = 0; n < nw->nss_wifi_nlanes; n++) {
		int rc = nss_wifi_lane_ready(nw, n, &slot[n], &ifx[n], true);

		if (rc == -EAGAIN)
			waiting |= BIT(n);
		else if (rc == -ENOLINK)
			missing |= BIT(n);
		else if (rc)
			return rc;
	}
	missing |= waiting;
	if (missing == GENMASK(nw->nss_wifi_nlanes - 1, 0)) {
		nw->lane_wait_from = 0;
		return -EAGAIN;
	}
	/*
	 * Only a radio whose AP is still on its way (a DFS CAC) is worth the wait. A radio whose
	 * firmware is down is not waited for: a recovery that keeps failing crashes again sooner
	 * than the wait ends, and each crash re-arms, so the healthy radios would stay native for
	 * as long as it does. The lane comes back by a re-arm once its firmware and AP are up.
	 */
	if (waiting) {
		if (!nw->lane_wait_from)
			nw->lane_wait_from = jiffies | 1;
		if (time_before(jiffies, nw->lane_wait_from + NSS_WIFI_LANE_WAIT_S * HZ))
			return -EAGAIN;
	}
	nw->updev = 0;
	for (n = 0; n < nw->nss_wifi_nlanes; n++) {
		if (missing & BIT(n))
			continue;
		nw->lane_of[li] = n;
		nw->lanedev[li] = slot[n];
		nw->lanetcl[li] = nw->lane_dt[n].tcl;
		nw->lanepci[li] = nw->lane_dt[n].pci;
		nw->lane_ifindex[li] = ifx[n];
		nss_wifi_band_defaults(nw, n, ifx[n]);
		nw->updev |= 1 << slot[n];
		li++;
	}
	nw->lanes_missing = missing;
	nw->lanes_down = missing & ~waiting;
	nw->lanes = li;
	nw->fwlanes = nw->lanes + 1;	/* tid0 + one worker per lane: nss_abi_ok checks the blob agrees */
	return 0;
}

/*
 * Arm when ready. Writing 1 to `arm` asks for the offload; the service does the rest by itself,
 * with no userspace polling: it stages the lanes once every lane's radio has an AP up (ath11k
 * publishes the AP's vdev then -- a wireless interface coming up kicks the work, and it re-tries
 * while it waits), arms the uplink, and grants the radios once the firmware is live. Each state
 * change is a uevent on this device (NSS_WIFI_STATE=armed|granted|failed|stopped|revoked), which
 * userspace reacts to (the WLAN hardware flowtable). A failure before the grant stops the core --
 * the radios were never the firmware's -- and the service stays down until reloaded.
 */
#define NSS_WIFI_ARM_RETRY_MS	2000u	/* re-try while a lane waits for its radio's AP */
#define NSS_WIFI_GRANT_DELAY_MS	3000u	/* after the arm: the workers load their config */
#define NSS_WIFI_GRANT_TRIES	5

static int nss_wifi_grant(struct nss_wifi *nw, struct device *dev);

static void nss_wifi_state_event(struct nss_wifi *nw, const char *state)
{
	char ev[40];
	char *envp[] = { ev, NULL };

	if (!nw->nss_wifi_device)
		return;
	snprintf(ev, sizeof(ev), "NSS_WIFI_STATE=%s", state);
	kobject_uevent_env(&nw->nss_wifi_device->kobj, KOBJ_CHANGE, envp);
}

static void nss_wifi_arm_fn(struct work_struct *work)
{
	struct nss_wifi *nw = container_of(to_delayed_work(work), struct nss_wifi, nss_wifi_arm_work);
	struct device *dev = nw->nss_wifi_device;
	const char *ev = NULL;
	bool stop_core = false;
	int rc;

	mutex_lock(&nw->nss_wifi_arm_lock);
	if (!nw->nss_wifi_arm_wanted || nw->nss_wifi_arm_failed || nw->nss_wifi_core_stopped || nw->nss_wifi_granted)
		goto out;
	if (!nw->nss_wifi_armed_ok) {
		nss_tables_publish_rings(nw);	/* the radios' rings, as ath11k has them now */
		rc = nss_wifi_resolve_lanes(nw);
		if (rc == -EAGAIN) {
			schedule_delayed_work(&nw->nss_wifi_arm_work, msecs_to_jiffies(NSS_WIFI_ARM_RETRY_MS));
			goto out;
		}
		if (!rc)
			rc = nss_wifi_do_arm(nw);
		if (rc == -EAGAIN) {	/* the host's frames on the reserved TCL rings: not drained yet */
			schedule_delayed_work(&nw->nss_wifi_arm_work,
					      msecs_to_jiffies(STAGE_TCL_POLL_MS));
			goto out;
		}
		if (rc) {
			dev_err(dev, "arm failed (%d): %d of %d lanes staged -- stopping the NSS core, WiFi stays native\n",
				rc, nw->lanes_staged, nw->lanes);
			nw->nss_wifi_arm_failed = true;
			stop_core = true;
			ev = "failed";
			goto out;
		}
		/* here, not in the lane check: that runs again on every TCL-drain retry */
		if (nw->lanes_down)
			dev_warn(dev, "armed without lane(s) %#x: their radio's firmware is down -- they stay native until it is back\n",
				 nw->lanes_down);
		if (nw->lanes_missing & ~nw->lanes_down)
			dev_warn(dev, "armed without lane(s) %#x: their radio has no AP after %u s -- they stay native\n",
				 nw->lanes_missing & ~nw->lanes_down, NSS_WIFI_LANE_WAIT_S);
		nw->nss_wifi_armed_ok = true;
		nw->nss_wifi_was_armed = true;
		nw->nss_wifi_grant_tries = 0;
		ev = "armed";
		nw->grant_hb = readl(nw->ul_mb0 + MBF_HEARTBEAT);	/* the grant compares against it */
		schedule_delayed_work(&nw->nss_wifi_arm_work, msecs_to_jiffies(NSS_WIFI_GRANT_DELAY_MS));
		goto out;
	}
	rc = nss_wifi_grant(nw, dev);
	if (!rc) {
		ev = "granted";
	} else if (rc == -EIO && ++nw->nss_wifi_grant_tries < NSS_WIFI_GRANT_TRIES) {
		nw->grant_hb = readl(nw->ul_mb0 + MBF_HEARTBEAT);
		schedule_delayed_work(&nw->nss_wifi_arm_work, msecs_to_jiffies(NSS_WIFI_GRANT_DELAY_MS));
	} else {
		dev_err(dev, "the radios were not granted (%d) -- stopping the NSS core, WiFi stays native\n", rc);
		nw->nss_wifi_arm_failed = true;
		stop_core = true;
		ev = "failed";
	}
out:
	mutex_unlock(&nw->nss_wifi_arm_lock);
	if (ev)
		nss_wifi_state_event(nw, ev);
	if (stop_core && nw->nss_core_rproc)
		rproc_shutdown(nw->nss_core_rproc);	/* the subdevice stop runs: nothing was granted */
}

/* a wireless interface came up: maybe the AP a lane waits for */
/*
 * A change in the radios that can carry a lane re-arms the service with them: an AP on a lane
 * the arm left out, or a device that stopped under the offload (its firmware crashed; every
 * radio went native with it) -- the arm then goes on without it, and takes it back once its
 * firmware is up and its AP with it. The re-arm is userspace's (the hotplug handler restarts the
 * service on NSS_WIFI_STATE=rearm): a clean stop and a fresh arm, every radio native for the few
 * seconds between. Called on every AP vdev coming up (ath11k's vdev_up) and on a device's
 * teardown; the check runs once things settled.
 */
#define NSS_WIFI_WATCH_MS	3000u

void nss_wifi_lane_event(struct nss_wifi *nw)
{
	if (READ_ONCE(nw->nss_wifi_armed_ok) && !READ_ONCE(nw->rearm_asked) &&
	    (READ_ONCE(nw->lanes_missing) || READ_ONCE(nw->slots_torn)))
		mod_delayed_work(system_wq, &nw->lane_watch, msecs_to_jiffies(NSS_WIFI_WATCH_MS));
}

static void nss_wifi_lane_watch_fn(struct work_struct *work)
{
	struct nss_wifi *nw = container_of(to_delayed_work(work), struct nss_wifi, lane_watch);
	u32 late = 0, torn = READ_ONCE(nw->slots_torn);
	int n, slot, ifx;

	mutex_lock(&nw->nss_wifi_arm_lock);
	if (!nw->nss_wifi_armed_ok || nw->rearm_asked)
		goto out;
	if (torn) {
		/* every radio went native with it: the arm goes on with the devices still up */
		nw->rearm_asked = true;
		dev_warn(nw->nss_wifi_device, "device(s) %#x stopped under the offload: asking for a re-arm without them\n",
			 torn);
		nss_wifi_state_event(nw, "rearm");
		goto out;
	}
	for (n = 0; n < nw->nss_wifi_nlanes; n++)
		if ((nw->lanes_missing & BIT(n)) && !nss_wifi_lane_ready(nw, n, &slot, &ifx, false))
			late |= BIT(n);
	if (!late)
		goto out;
	nw->rearm_asked = true;
	dev_info(nw->nss_wifi_device, "lane(s) %#x can run now (their radio's AP came up): asking for a re-arm\n",
		 late);
	nss_wifi_state_event(nw, "rearm");
out:
	mutex_unlock(&nw->nss_wifi_arm_lock);
}

static int nss_wifi_netdev_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	struct nss_wifi *nw = container_of(nb, struct nss_wifi, netdev_nb);
	struct net_device *nd = netdev_notifier_info_to_dev(ptr);

	if (event == NETDEV_UP && nd->ieee80211_ptr && READ_ONCE(nw->nss_wifi_arm_wanted) &&
	    !READ_ONCE(nw->nss_wifi_armed_ok))
		mod_delayed_work(system_wq, &nw->nss_wifi_arm_work, msecs_to_jiffies(1000));
	return NOTIFY_DONE;
}

static const struct notifier_block nss_wifi_netdev_nb = {
	.notifier_call = nss_wifi_netdev_event,
};

static ssize_t arm_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t len)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);
	bool on;
	int rc = kstrtobool(buf, &on);

	if (rc)
		return rc;
	if (!on)
		return -EINVAL;		/* disarming is ath11k's revoke (or stopping the core), not this file */
	mutex_lock(&nw->nss_wifi_arm_lock);
	if (nw->nss_wifi_core_stopped || nw->nss_wifi_arm_failed) {
		dev_err(dev, "arm: the NSS core was stopped since this service loaded -- reload nss-wifi (or reboot) to arm again\n");
		rc = -ESHUTDOWN;
	} else if (nw->nss_wifi_arm_wanted) {
		rc = -EALREADY;
	} else {
		nw->nss_wifi_arm_wanted = true;
		memset(nw->lane_said, LANE_SAID_NOTHING, sizeof(nw->lane_said));
		mod_delayed_work(system_wq, &nw->nss_wifi_arm_work, 0);
	}
	mutex_unlock(&nw->nss_wifi_arm_lock);
	return rc ? rc : (ssize_t)len;
}

/*
 * The lanes, for qca_ppe's downlink steer (nss_wifi_flow.c): how many are staged, and which
 * one transmits for a radio (its ath11k handoff slot and pdev). Lockless: the lane layout is
 * fixed once the arm succeeded, and nothing reads it before.
 */
unsigned int nss_wifi_lanes_up(struct nss_wifi *nw)
{
	return READ_ONCE(nw->nss_wifi_armed_ok) ? (unsigned int)nw->lanes : 0u;
}

int nss_wifi_lane_of(struct nss_wifi *nw, int slot, u32 pdev)
{
	int n;

	if (!READ_ONCE(nw->nss_wifi_armed_ok))
		return -1;
	for (n = 0; n < nw->lanes; n++)
		if (nw->lanedev[n] == slot && nw->lane_dt[nw->lane_of[n]].radio == pdev)
			return n;
	return -1;
}

/*
 * The grant. After the arm, once the uplink staged its mailbox (exception ring, fastpath_en) and
 * the firmware's heartbeat has advanced since the arm work last sampled it (NSS_WIFI_GRANT_DELAY_MS
 * ago: no sleep under the arm lock), ath11k hands the radios' rings to the firmware
 * (ath11k_nss_grant). The lanes' spare buffers become the spare pool, by logical pdev (handoff
 * slot * 2 + radio). One-way for the boot: taking the radios back is ath11k's revoke (the lane
 * watchdog's fallback, or a device teardown).
 */
static int nss_wifi_grant(struct nss_wifi *nw, struct device *dev)
{
	/* the shipped image publishes its true REO TP (UL_REO_TP_PUB): no clamp */
	struct ath11k_nss_grant g = {};
	u32 hb0, hb1;
	int n, rc;

	if (!nw->nss_wifi_armed_ok || !nw->ul_mb0) {
		dev_err(dev, "grant: not armed\n");
		return -EINVAL;
	}
	if (!readl(nw->ul_mb0 + MBF_EXC_BASE) || !nss_mb_fastpath(nw)) {
		dev_err(dev, "grant: the uplink arm staged no datapath (exception ring / fastpath_en) -- refusing\n");
		return -EIO;
	}
	hb0 = nw->grant_hb;
	hb1 = readl(nw->ul_mb0 + MBF_HEARTBEAT);
	if (hb1 == hb0) {
		dev_err(dev, "grant: the firmware is not live (heartbeat %u for %u ms) -- refusing\n",
			hb0, NSS_WIFI_GRANT_DELAY_MS);
		return -EIO;
	}
	for (n = 0; n < nw->lanes; n++) {
		const struct nss_wifi_lane_dt *dt = &nw->lane_dt[nw->lane_of[n]];

		if (!dt->spare)
			continue;
		g.spare_bufs = max(g.spare_bufs, dt->spare);
		g.spare_lpdevs |= BIT(nw->lanedev[n] * 2 + dt->radio);
	}
	g.devices = nw->updev;
	rc = ath11k_nss_grant(&g);
	if (!rc)
		nss_own_start(nw);	/* the relay tick hands the rings over and keeps them relayed */
	if (rc) {
		dev_err(dev, "grant: ath11k refused (%d)\n", rc);
		return rc;
	}
	nw->nss_wifi_granted = true;
	dev_info(dev, "radios granted to the firmware (heartbeat %u -> %u, spare pool %u x lpdevs %#x)\n",
		 hb0, hb1, g.spare_bufs, g.spare_lpdevs);
	return 0;
}

static bool nss_wifi_revoked(void)
{
	return ath11k_nss_revoked();
}

/*
 * native: not asked to arm. waiting: asked, a lane's radio has no AP up yet. armed: the firmware
 * is armed, the radios are still ath11k's. granted: the firmware owns the radios' rings. revoked:
 * they went back to ath11k for the rest of the boot. failed: the arm or the grant failed and the
 * core was stopped. stopped: the core was stopped (or recovered) under the service. The last
 * three last until nss-wifi is loaded again.
 */
static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);
	const char *st = nw->nss_wifi_arm_failed ? "failed" :
			 nw->nss_wifi_core_stopped ? "stopped" :
			 !nw->nss_wifi_armed_ok ? (nw->nss_wifi_arm_wanted ? "waiting" : "native") :
			 !nw->nss_wifi_granted ? "armed" :
			 nss_wifi_revoked() ? "revoked" : "granted";

	return sysfs_emit(buf, "%s lanes_staged=%d/%d\n", st, nw->lanes_staged, nw->nss_wifi_nlanes);
}

/* the per-lane pool and in-flight cap, "a,b,c": the driver's values until changed, read at the arm */
static ssize_t lane_list_show(struct nss_wifi *nw, char *buf, const int *v)
{
	int n, len = 0;

	for (n = 0; n < nw->nss_wifi_nlanes; n++)
		len += sysfs_emit_at(buf, len, "%s%d", n ? "," : "", v[n]);
	return len + sysfs_emit_at(buf, len, "\n");
}

/* hi < 0: each lane's own lane_buffers_max(). live: taken while armed too (the firmware's
 * nss_lane_tune entry, rewritten at once); otherwise refused once the firmware has the lanes. */
static ssize_t lane_list_store_x(struct nss_wifi *nw, const char *buf, size_t len, int *v, int lo, int hi,
				 bool live)
{
	char tmp[64], *p = tmp, *tok;
	int n = 0, val[4];

	if (len >= sizeof(tmp))
		return -EINVAL;
	memcpy(tmp, buf, len);
	tmp[len] = 0;
	while ((tok = strsep(&p, ",")) && n < nw->nss_wifi_nlanes) {
		if (kstrtoint(strim(tok), 0, &val[n]) || val[n] < lo ||
		    val[n] > (hi < 0 ? lane_buffers_max(nw, n) : hi))
			return -EINVAL;
		n++;
	}
	if (n != nw->nss_wifi_nlanes || (tok && *strim(tok)))	/* too few, or values past the last lane */
		return -EINVAL;
	mutex_lock(&nw->nss_wifi_arm_lock);
	if (nw->nss_wifi_armed_ok && !live) {
		mutex_unlock(&nw->nss_wifi_arm_lock);
		return -EBUSY;		/* the firmware has the lanes: takes effect at the next boot */
	}
	memcpy(v, val, sizeof(int) * n);
	if (live && nw->nss_wifi_armed_ok)
		nss_lane_tune_write(nw);	/* the lanes take it within 100 ms */
	mutex_unlock(&nw->nss_wifi_arm_lock);
	return len;
}

static ssize_t lane_list_store(struct nss_wifi *nw, const char *buf, size_t len, int *v, int lo, int hi)
{
	return lane_list_store_x(nw, buf, len, v, lo, hi, false);
}

/*
 * The downlink queue knobs, one value per device-tree lane, live (ABI 3.8): the airtime queue
 * limit's radio sojourn target and the RXDESC backlog's CoDel target in us, and the in-flight
 * cap's ceiling in frames; 0 = the image's built-in value. The bandwidth-vs-latency profiles
 * that combine them are user space's (/etc/config/nss). Measured 2026-10-19 (dev box 2x2 HE160,
 * download / offloaded UDP RTT during it): 5 GHz 5000/2500/0 1.65 G 13.9 ms .. 2000/1000/512
 * 1.45 G 8.1 ms; 6 GHz 5000/2500/0 1.74 G 14.0 ms .. 2000/1000/896 1.51 G 7.6 ms.
 */
static ssize_t lane_aql_us_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return lane_list_show(dev_get_drvdata(dev), buf, ((struct nss_wifi *)dev_get_drvdata(dev))->lane_aql_us);
}

static ssize_t lane_aql_us_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t len)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);

	return lane_list_store_x(nw, buf, len, nw->lane_aql_us, 0, (int)NSS_LANE_TUNE_MAX_US, true);
}

static ssize_t lane_codel_us_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return lane_list_show(dev_get_drvdata(dev), buf, ((struct nss_wifi *)dev_get_drvdata(dev))->lane_codel_us);
}

static ssize_t lane_codel_us_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t len)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);

	return lane_list_store_x(nw, buf, len, nw->lane_codel_us, 0, (int)NSS_LANE_TUNE_MAX_US, true);
}

static ssize_t lane_capmax_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return lane_list_show(dev_get_drvdata(dev), buf, ((struct nss_wifi *)dev_get_drvdata(dev))->lane_capmax);
}

static ssize_t lane_capmax_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t len)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);

	return lane_list_store_x(nw, buf, len, nw->lane_capmax, 0, (int)NSS_PEND_N - 1, true);
}

/* (ABI 3.9) the TID sparse flows' frames go out on, per lane, live: 0 = off, 5 = video, 6 = voice */
static ssize_t lane_sparse_tid_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return lane_list_show(dev_get_drvdata(dev), buf, ((struct nss_wifi *)dev_get_drvdata(dev))->lane_sparse_tid);
}

static ssize_t lane_sparse_tid_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t len)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);

	return lane_list_store_x(nw, buf, len, nw->lane_sparse_tid, 0, 7, true);
}

static ssize_t lane_buffers_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);

	return lane_list_show(nw, buf, nw->lanebuf);
}

static ssize_t lane_buffers_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t len)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);

	return lane_list_store(nw, buf, len, nw->lanebuf, 64, -1);
}

/* each lane's largest pool, "a,b,c" (LuCI's limits) */
static ssize_t lane_buffers_max_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);
	int n, len = 0;

	for (n = 0; n < nw->nss_wifi_nlanes; n++)
		len += sysfs_emit_at(buf, len, "%s%d", n ? "," : "", lane_buffers_max(nw, n));
	return len + sysfs_emit_at(buf, len, "\n");
}

static ssize_t lane_inflight_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);

	return lane_list_show(nw, buf, nw->lanecap);
}

static ssize_t lane_inflight_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t len)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);

	return lane_list_store(nw, buf, len, nw->lanecap, 0, (int)NSS_PEND_N - 1);
}

/* the firmware's tid0 heartbeat (it ticks whether or not the radios are granted) */
static ssize_t heartbeat_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", nw->ul_mb0 ? readl(nw->ul_mb0 + MBF_HEARTBEAT) : 0u);
}

/* "match" when the running blob was built against this host's contract, else what differs */
static ssize_t abi_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);
	u32 st = nw->ul_mb0 ? readl(nw->ul_mb0 + MBF_ABI_STAMP) : 0u;
	u32 ver = nw->ul_mb0 ? readl(nw->ul_mb0 + MBF_ABI_VERSION) : 0u;

	if (st == NSS_ABI_STAMP && ver == NSS_ABI_VERSION)
		return sysfs_emit(buf, "match\n");
	return sysfs_emit(buf, "mismatch fw_stamp=0x%08x host_stamp=0x%08x fw=%u.%u host=%u.%u\n",
			  st, NSS_ABI_STAMP, NSS_ABI_MAJOR_OF(ver), NSS_ABI_MINOR_OF(ver),
			  NSS_ABI_VERSION_MAJOR, NSS_ABI_VERSION_MINOR);
}

/*
 * each lane's AP interface (the radio's first AP, resolved at the arm), comma-separated;
 * empty before the arm
 */
static ssize_t lane_ifaces_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);
	int n, len = 0;

	for (n = 0; n < nw->nss_wifi_nlanes; n++) {
		struct net_device *nd = NULL;
		int li;

		for (li = 0; li < nw->lanes && READ_ONCE(nw->nss_wifi_armed_ok); li++)
			if (nw->lane_of[li] == n && nw->lane_ifindex[li] > 0)
				nd = dev_get_by_index(&init_net, nw->lane_ifindex[li]);
		len += sysfs_emit_at(buf, len, "%s%s", n ? "," : "", nd ? netdev_name(nd) : "");
		dev_put(nd);
	}
	return len + sysfs_emit_at(buf, len, "\n");
}

static DEVICE_ATTR_WO(arm);
static DEVICE_ATTR_RO(lane_ifaces);
static DEVICE_ATTR_RO(state);
static DEVICE_ATTR_RO(heartbeat);
static DEVICE_ATTR_RO(abi);
static DEVICE_ATTR_RW(lane_buffers);
static DEVICE_ATTR_RO(lane_buffers_max);
static DEVICE_ATTR_RW(lane_inflight);
static DEVICE_ATTR_RW(lane_aql_us);
static DEVICE_ATTR_RW(lane_codel_us);
static DEVICE_ATTR_RW(lane_capmax);
static DEVICE_ATTR_RW(lane_sparse_tid);
static struct attribute *nss_wifi_attrs[] = {
	&dev_attr_arm.attr, &dev_attr_state.attr, &dev_attr_heartbeat.attr,
	&dev_attr_abi.attr,
	&dev_attr_lane_buffers.attr, &dev_attr_lane_buffers_max.attr, &dev_attr_lane_inflight.attr,
	&dev_attr_lane_ifaces.attr, &dev_attr_lane_aql_us.attr, &dev_attr_lane_codel_us.attr,
	&dev_attr_lane_capmax.attr, &dev_attr_lane_sparse_tid.attr, NULL,
};

static const struct attribute_group nss_wifi_group = {
	.attrs = nss_wifi_attrs,
};

/*
 * laneN/: worker lane N's load since the module loaded, from the firmware's perf meter. Time is in
 * ns of the NSS clock: busy_ns is work, wait_ns is passes that moved nothing while work was pending
 * (the in-flight cap, a full TX ring), idle_ns is suspended with nothing to do; the three add up to
 * clock_ns while the lane runs. ul_frames/dl_frames are the frames it reaped; phy is the radio it
 * served at the last arm (empty: none). Utilisation over an interval is d(busy_ns) / d(clock_ns).
 */
#define NSS_TICK_NS	40u		/* the 25 MHz NSS clock */

enum { PERF_BUSY, PERF_WAIT, PERF_IDLE, PERF_CLOCK, PERF_UL, PERF_DL };

static ssize_t lane_perf_show(struct device *dev, int li, int what, char *buf)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);
	struct nss_wifi_lane_perf *p = &nw->perf[li];
	u64 v;

	mutex_lock(&nw->nss_wifi_lock);
	switch (what) {
	case PERF_BUSY:
		v = (p->clock - p->idle - p->wait) * NSS_TICK_NS;
		break;
	case PERF_WAIT:
		v = p->wait * NSS_TICK_NS;
		break;
	case PERF_IDLE:
		v = p->idle * NSS_TICK_NS;
		break;
	case PERF_CLOCK:
		v = p->clock * NSS_TICK_NS;
		break;
	case PERF_UL:
		v = p->ul_frames;
		break;
	default:
		v = p->dl_frames;
		break;
	}
	mutex_unlock(&nw->nss_wifi_lock);

	return sysfs_emit(buf, "%llu\n", v);
}

static ssize_t lane_phy_show(struct device *dev, int li, char *buf)
{
	struct nss_wifi *nw = dev_get_drvdata(dev);
	ssize_t n;

	mutex_lock(&nw->nss_wifi_arm_lock);	/* lane_of and lane_phy are the arm's */
	n = sysfs_emit(buf, "%s\n", li < nw->lanes ? nw->lane_phy[nw->lane_of[li]] : "");
	mutex_unlock(&nw->nss_wifi_arm_lock);

	return n;
}

#define LANE_PERF_ATTR(l, name, what)						\
static ssize_t lane##l##_##name##_show(struct device *dev,			\
				       struct device_attribute *attr, char *buf)	\
{										\
	return lane_perf_show(dev, l, what, buf);				\
}										\
static struct device_attribute lane##l##_attr_##name = __ATTR(name, 0444, lane##l##_##name##_show, NULL)

#define LANE_PERF_GROUP(l)							\
LANE_PERF_ATTR(l, busy_ns, PERF_BUSY);						\
LANE_PERF_ATTR(l, wait_ns, PERF_WAIT);						\
LANE_PERF_ATTR(l, idle_ns, PERF_IDLE);						\
LANE_PERF_ATTR(l, clock_ns, PERF_CLOCK);					\
LANE_PERF_ATTR(l, ul_frames, PERF_UL);						\
LANE_PERF_ATTR(l, dl_frames, PERF_DL);						\
static ssize_t lane##l##_phy_show(struct device *dev,				\
				  struct device_attribute *attr, char *buf)	\
{										\
	return lane_phy_show(dev, l, buf);					\
}										\
static struct device_attribute lane##l##_attr_phy = __ATTR(phy, 0444, lane##l##_phy_show, NULL); \
static struct attribute *lane##l##_attrs[] = {					\
	&lane##l##_attr_busy_ns.attr, &lane##l##_attr_wait_ns.attr,		\
	&lane##l##_attr_idle_ns.attr, &lane##l##_attr_clock_ns.attr,		\
	&lane##l##_attr_ul_frames.attr, &lane##l##_attr_dl_frames.attr,		\
	&lane##l##_attr_phy.attr, NULL,						\
};										\
static const struct attribute_group lane##l##_group = {				\
	.name = "lane" #l,							\
	.attrs = lane##l##_attrs,						\
}

LANE_PERF_GROUP(0);
LANE_PERF_GROUP(1);
LANE_PERF_GROUP(2);
LANE_PERF_GROUP(3);
static_assert(LANEWD_LANES == 4, "one laneN/ group per watched lane");

static const struct attribute_group *nss_wifi_groups[] = {
	&nss_wifi_group, &lane0_group, &lane1_group, &lane2_group, &lane3_group, NULL,
};

/*
 * The service is a subdevice of its core's remoteproc: the remoteproc core calls these around
 * every start and stop of the core -- the boot and shutdown this driver asks for, a recovery after
 * a crash report, a stop written to the core's sysfs state. The core's driver knows nothing about
 * Wi-Fi.
 */

/*
 * What the image says it is (its NSS_RSC_SERVICE resource), checked before the core is released:
 * an image for another contract or another lane count is refused without running a cycle. The
 * same words are checked again from the mailbox once it runs (nss_abi_ok).
 */
static int nss_wifi_core_prepare(struct rproc_subdev *sd)
{
	struct nss_wifi *nw = container_of(sd, struct nss_wifi, subdev);
	struct rproc *rproc = nw->nss_core_rproc;
	struct resource_table *t = rproc->cached_table ?: rproc->table_ptr;
	const struct nss_rsc_service *svc = NULL;
	u32 i, ver, workers;
	bool ok;

	for (i = 0; t && i < t->num; i++) {
		u32 off = t->offset[i];
		const struct fw_rsc_hdr *hdr = (const void *)t + off;

		if ((size_t)off + sizeof(*hdr) + sizeof(*svc) <= rproc->table_sz &&
		    hdr->type == NSS_RSC_SERVICE) {
			svc = (const void *)hdr + sizeof(*hdr);
			break;
		}
	}
	if (!svc) {
		pr_err("nss-wifi: %s has no NSS_RSC_SERVICE resource: not an NSS Wi-Fi image -- not starting it\n",
		       rproc->firmware);
		return -EINVAL;
	}
	ver = le32_to_cpu(svc->abi_version);
	workers = le32_to_cpu(svc->workers);
	nw->fw_caps = NSS_ABI_MINOR_OF(ver) >= 6u ? le32_to_cpu(svc->caps) : 0u;	/* reserved before 3.6 */
	if (dl_imem > 0 && !(nw->fw_caps & NSS_CAP_IMEM_RINGS))
		pr_warn("nss-wifi: %s does not adopt IMEM rings (caps %#x): dl_imem=%d ignored, the rings stay in DDR\n",
			rproc->firmware, nw->fw_caps, dl_imem);
	ok = (le32_to_cpu(svc->services) & NSS_FWB_SVC_WIFI) &&
	     le32_to_cpu(svc->abi_stamp) == (u32)NSS_ABI_STAMP &&
	     NSS_ABI_MAJOR_OF(ver) == NSS_ABI_VERSION_MAJOR &&
	     workers >= (u32)nw->nss_wifi_nlanes &&	/* a worker without a lane parks */
	     le32_to_cpu(svc->mbox_da) == (u32)(nw->nss_base + NSS_MB0_OFF);
	if (!ok) {
		pr_err("nss-wifi: %s: services %#x, ABI stamp 0x%08x (host 0x%08x), version %u.%u (host %u.%u), %u worker lanes (device tree: %d), mailbox %#x -- %s\n",
		       rproc->firmware, le32_to_cpu(svc->services), le32_to_cpu(svc->abi_stamp),
		       (u32)NSS_ABI_STAMP, NSS_ABI_MAJOR_OF(ver), NSS_ABI_MINOR_OF(ver),
		       NSS_ABI_VERSION_MAJOR, NSS_ABI_VERSION_MINOR, workers, nw->nss_wifi_nlanes,
		       le32_to_cpu(svc->mbox_da), "not starting it");
		return -EINVAL;
	}
	return 0;
}

/* a fresh image: the watchdog judges it, and each of its lanes, from their own first progress */
static int nss_wifi_core_start(struct rproc_subdev *sd)
{
	struct nss_wifi *nw = container_of(sd, struct nss_wifi, subdev);

	mutex_lock(&nw->nss_wifi_lock);
	nw->lanewd_hb_live = false;
	nw->lanewd_core_dead = false;
	nw->lanewd_crash_reported = false;
	memset(nw->lanewd, 0, sizeof(nw->lanewd));
	nw->lanewd_core_up = true;
	mutex_unlock(&nw->nss_wifi_lock);
	return 0;
}

/*
 * The core is about to be held, and still runs: the downlink steer off (every frame queued to a
 * held lane would keep a PPE buffer), the radios back to ath11k (a held core under a grant leaves
 * nobody reaping the REO rings) and the relay stopped (it writes registers from rows a held core
 * no longer publishes). The service stays down until it is loaded again: a restarted core runs a
 * fresh image with nothing staged, and the radios, once revoked, stay ath11k's until the unload
 * resets ath11k's grant state.
 */
static void nss_wifi_core_stop(struct rproc_subdev *sd, bool crashed)
{
	struct nss_wifi *nw = container_of(sd, struct nss_wifi, subdev);
	bool armed;

	mutex_lock(&nw->nss_wifi_lock);
	nw->lanewd_core_up = false;		/* a held core's frozen heartbeat is not a crash */
	mutex_unlock(&nw->nss_wifi_lock);
	mutex_lock(&nw->nss_wifi_arm_lock);
	armed = nw->nss_wifi_armed_ok;
	nw->nss_wifi_core_stopped = true;
	mutex_unlock(&nw->nss_wifi_arm_lock);

	if (armed)
		qca_ppe_nss_dl_off(crashed ? "nss core crashed" : "nss core stopping");
	if (nss_wifi_holds_radios(nw)) {
		pr_warn("nss-wifi: the NSS core is stopping while it holds the radios -- revoking the offload first\n");
		nss_own_revoke(nw, crashed ? "nss core crashed" : "nss core stopping");
	}
	wbm_relay_stop(nw);
	nss_n2h_unsub(nw);
	nss_mb_session_reset(nw);	/* a held core reaps nothing and produces nowhere */
	mutex_lock(&nw->nss_wifi_arm_lock);
	nw->nss_wifi_armed_ok = false;
	nw->nss_wifi_granted = false;
	mutex_unlock(&nw->nss_wifi_arm_lock);
	if (!nw->nss_wifi_arm_failed)	/* a failed arm already said so */
		nss_wifi_state_event(nw, READ_ONCE(nw->nss_wifi_unloading) ? "unloaded" : "stopped");
}

/*
 * The core is held now: every staged lane's EDMA RX ring and its fill ring stop delivering. The
 * steer went off at the stop, so nothing should reach them; this makes sure nothing does, because
 * the next load zeroes the ring memory the fill descriptors live in (the image's NSS_RSC_INIT),
 * and a fill descriptor read as zero is a DMA to address 0. The ring bases stay programmed: a
 * disabled ring pointing at valid memory is harmless, zeroing a base under a fetch wedges the EDMA.
 */
static void nss_wifi_core_unprepare(struct rproc_subdev *sd)
{
	struct nss_wifi *nw = container_of(sd, struct nss_wifi, subdev);
	int l;

	mutex_lock(&nw->nss_wifi_lock);
	for (l = 1; l <= nw->lanes_staged; l++)
		qca_edma_nss_rx_stop((u32)l + 3u, (u32)l - 1u);
	mutex_unlock(&nw->nss_wifi_lock);
	if (nw->lanes_staged)
		pr_info("nss-wifi: NSS core held: the downlink EDMA rings of %d lanes disabled\n", nw->lanes_staged);
}

static const struct rproc_subdev nss_wifi_subdev = {
	.prepare = nss_wifi_core_prepare,
	.start = nss_wifi_core_start,
	.stop = nss_wifi_core_stop,
	.unprepare = nss_wifi_core_unprepare,
};

/*
 * The lane watchdog's fallback switch is also the core's recovery policy: with it on, a core
 * reported dead is stopped (steer off, radios revoked), dumped if coredumps are on, and booted
 * again; off, the report is a record ("crashed" in the core's sysfs state) and nothing more.
 */
static void nss_wifi_recovery_policy(struct nss_wifi *nw)
{
	if (nw->nss_core_rproc)
		WRITE_ONCE(nw->nss_core_rproc->recovery_disabled, !READ_ONCE(lanewd_fallback));
}

static int nss_wifi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct nss_wifi *nw;
	int rc;

	nw = kzalloc(sizeof(*nw), GFP_KERNEL);
	if (!nw)
		return -ENOMEM;
	mutex_lock(&nss_wifi_inst_lock);
	if (nss_wifi_inst) {
		mutex_unlock(&nss_wifi_inst_lock);
		kfree(nw);
		return dev_err_probe(dev, -EBUSY, "one NSS Wi-Fi service per system\n");
	}
	nss_wifi_inst = nw;
	mutex_unlock(&nss_wifi_inst_lock);
	if (nss_wifi_state_init(nw)) {
		rc = -ENOMEM;
		goto free;	/* nss_wifi_inst_free tears down what state_init allocated */
	}
	platform_set_drvdata(pdev, nw);
	nw->reboot_nb = nss_wifi_reboot_nb;
	nw->netdev_nb = nss_wifi_netdev_nb;
	nw->subdev = nss_wifi_subdev;
	nss_wifi_pool_region(nw, dev);
	rc = nss_wifi_parse_dt(nw, dev);
	if (rc)
		goto free;
	/*
	 * a PCIe lane's frame pool is allocated against this device: the card and the EDMA both
	 * reach it, so it must sit below 4 GB
	 */
	rc = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (rc) {
		dev_err_probe(dev, rc, "no 32-bit DMA\n");
		goto free;
	}
	nw->nss_base = nss_abi_region(NULL);	/* the image's mailbox is checked against it */
	if (!nw->nss_base) {
		rc = dev_err_probe(dev, -ENODEV, "no NSS reserved region (the core node's memory-region)\n");
		goto free;
	}
	/*
	 * the core this service runs on: its parent (qcom_nss_rproc creates this device under the
	 * core's rproc device and removes it before the core)
	 */
	nw->nss_core_rproc = rproc_get_by_child(dev);
	if (!nw->nss_core_rproc) {
		rc = dev_err_probe(dev, -ENODEV, "not a child of an NSS core\n");
		goto free;
	}
	get_device(&nw->nss_core_rproc->dev);
	nw->nss_wifi_core_stopped = false;
	rproc_add_subdev(nw->nss_core_rproc, &nw->subdev);
	nss_wifi_recovery_policy(nw);

	/* the tables the firmware reads about the radios, before it runs */
	rc = nss_tables_init(nw, nw->nss_base);
	if (rc) {
		dev_err(dev, "ath11k's device tables: %d\n", rc);
		goto put;
	}

	/*
	 * the core runs this service's image (its DT firmware-name, or what was written to the
	 * core's sysfs firmware file before this probe)
	 */
	rc = rproc_boot(nw->nss_core_rproc);
	if (rc) {
		dev_err(dev, "booting %s on %s: %d\n", nw->nss_core_rproc->firmware, nw->nss_core_rproc->name, rc);
		nss_tables_exit(nw);
		goto put;
	}
	rc = nss_wifi_infra_up(nw);
	if (rc)
		goto shutdown;
	rc = nss_own_init(nw, nw->ul_mb0, nw->nss_base);
	if (rc)
		goto infra;
	rc = nss_wifi_flow_start(nw, nw->nss_base);	/* qca_ppe arms uplink flows through us from here */
	if (rc)
		dev_warn(dev, "no flow-set ops for qca_ppe (%d): flows stay on the host path\n", rc);
	nw->nss_wifi_device = dev;
	INIT_DELAYED_WORK(&nw->nss_wifi_arm_work, nss_wifi_arm_fn);
	if (register_netdevice_notifier(&nw->netdev_nb))
		dev_warn(dev, "no netdev notifier: an arm waits on its re-try timer only\n");
	dev_info(dev, "Wi-Fi service on %s, %s (%d lanes)\n", nw->nss_core_rproc->name,
		 nw->nss_core_rproc->firmware, nw->nss_wifi_nlanes);
	return 0;

infra:
	nss_wifi_infra_down(nw);	/* the watchdog, the notifier, the readout and the maps */
shutdown:
	rproc_shutdown(nw->nss_core_rproc);
	qca_edma_nss_release();
	nss_tables_exit(nw);
	nss_own_exit(nw);
put:
	rproc_remove_subdev(nw->nss_core_rproc, &nw->subdev);
	put_device(&nw->nss_core_rproc->dev);
	nw->nss_core_rproc = NULL;
free:
	nss_wifi_inst_free();
	return rc;
}

/*
 * the PCIe lane's pool may be freed once every frame the lanes resolved has completed; a card
 * retrying a block-ack window to a busy station held one lane 65 frames short for over 2 s
 */
#define NSS_DL_DRAIN_MS		5000u
#define NSS_DL_DRAIN_SLOW_MS	500u

/*
 * With the downlink steer off nothing new reaches the lanes; wait (bounded) until each lane's
 * completions caught up with what it resolved -- the card reads a PCIe lane's frames out of its
 * pool until then. The firmware still runs and the relay still turns, so the completions flow.
 */
static bool nss_wifi_dl_drain(struct nss_wifi *nw)
{
	unsigned long t0 = jiffies, end = t0 + msecs_to_jiffies(NSS_DL_DRAIN_MS);
	u32 gone = nw->ul_mb0 ? readl(nw->ul_mb0 + MBF_LANE_GONE) : 0;
	u32 res = 0, cmp = 0;
	int li;

	for (;;) {
		bool all = true;

		for (li = 0; li < nw->lanes_staged; li++) {
			u32 off = (u32)(li + 1) * NSS_DL_RING_STRIDE;

			/* its radio restarted: the rings its frames were on are gone, none completes */
			if ((gone & BIT(li)) && li < (int)ARRAY_SIZE(nw->lanedev) &&
			    ath11k_nss_slot_alive(nw->lanedev[li]))
				continue;
			res = ext_rd(nw, off + NSS_DL_CTR_RESOLVED);
			cmp = ext_rd(nw, off + NSS_DL_CTR_COMPLETED);
			if (res != cmp) {
				all = false;
				break;
			}
		}
		if (all) {
			if (time_after(jiffies, t0 + msecs_to_jiffies(NSS_DL_DRAIN_SLOW_MS)))
				pr_info("nss-wifi: the downlink drained in %u ms\n",
					jiffies_to_msecs(jiffies - t0));
			return true;
		}
		if (time_after(jiffies, end))
			break;
		msleep(10);
	}
	pr_warn("nss-wifi: lane %d did not drain its downlink in %u ms (resolved %u, completed %u)\n",
		li, NSS_DL_DRAIN_MS, res, cmp);
	return false;
}

/*
 * The clean stop (docs/PLAN-unload-per-radio): the downlink drained, the radios back to ath11k,
 * every RX buffer the firmware held back to ath11k, the core held, the reserved TCL rings and the
 * PCIe frame pool released, and ath11k's grant state reset -- a later load arms a fresh image.
 * Without the firmware's manifest (an older image) the buffers it held stay with it, and ath11k
 * keeps the offload revoked until the reboot, as before.
 */
static void nss_wifi_stop(struct nss_wifi *nw)
{
	bool armed, was_armed, drained = false, manifest = false;

	mutex_lock(&nw->nss_wifi_arm_lock);
	armed = nw->nss_wifi_armed_ok;
	/* a core that crashed or was stopped under the arm: armed_ok is clear, its buffers are out */
	was_armed = nw->nss_wifi_was_armed;
	mutex_unlock(&nw->nss_wifi_arm_lock);
	if (armed) {
		qca_ppe_nss_dl_off("nss-wifi stopping");
		drained = nss_wifi_dl_drain(nw);
	}
	if (nss_wifi_holds_radios(nw))
		nss_own_revoke(nw, "nss-wifi stopping");
	mutex_lock(&nw->nss_wifi_arm_lock);
	nw->nss_wifi_granted = false;	/* handed back: the core's stop below has nothing to revoke */
	mutex_unlock(&nw->nss_wifi_arm_lock);
	if (armed) {
		manifest = nss_stop_manifest(nw);
		nss_exc_wait_drained(nw);
	}
	nss_own_halt(nw);
	WRITE_ONCE(nw->nss_wifi_unloading, true);
	rproc_shutdown(nw->nss_core_rproc);	/* the subdevice stop/unprepare: relay off, lanes' rings off */
	if (manifest)
		nss_stop_reclaim(nw);
	nss_exc_pool_flush(nw, -1);	/* the made replacements are ath11k's again */
	if (nw->tx_reserved) {
		ath11k_nss_tx_release();
		nw->tx_reserved = false;
	}
	if (nw->pcibuf_va) {
		if (drained) {
			dma_free_coherent(nw->nss_wifi_device, nw->pcibuf_sz, nw->pcibuf_va, nw->pcibuf_dma);
			nw->pcibuf_va = NULL;
		} else {
			pr_warn("nss-wifi: frame pool (%zu bytes @0x%llx) NOT FREED: its lane did not drain, the card may still read it. Reclaimed at the next reboot.\n",
				nw->pcibuf_sz, (unsigned long long)nw->pcibuf_dma);
		}
	}
	if (manifest || !was_armed) {
		ath11k_nss_reset();
		mutex_lock(&nw->nss_wifi_arm_lock);
		nw->nss_wifi_was_armed = false;
		mutex_unlock(&nw->nss_wifi_arm_lock);
	} else {
		pr_warn("nss-wifi: the firmware's buffers were not reclaimed: the offload stays revoked until the reboot\n");
	}
}

static void nss_wifi_remove(struct platform_device *pdev)
{
	struct nss_wifi *nw = platform_get_drvdata(pdev);

	unregister_netdevice_notifier(&nw->netdev_nb);
	WRITE_ONCE(nw->nss_wifi_arm_wanted, false);
	cancel_delayed_work_sync(&nw->nss_wifi_arm_work);
	nss_wifi_flow_stop(nw);
	nss_wifi_stop(nw);	/* the radios, the buffers and the rings back; the core held */
	nss_n2h_unsub(nw);	/* a core still running must not ring into an unloaded module */
	nss_tables_exit(nw);	/* no ath11k call into us after this */
	cancel_delayed_work_sync(&nw->lane_watch);
	nss_own_exit(nw);
	nss_wifi_infra_down(nw);
	/*
	 * the EDMA rings the firmware drove go back to qca_edma -- only from a core that is held: not
	 * one that still runs because something else booted it too, nor one reported crashed and left
	 * as it was (recovery off)
	 */
	if (nw->nss_core_rproc->state == RPROC_OFFLINE)
		qca_edma_nss_release();
	else
		pr_warn("nss-wifi: %s is %s, not held: its EDMA rings stay reserved\n",
			nw->nss_core_rproc->name,
			nw->nss_core_rproc->state == RPROC_CRASHED ? "crashed" : "still running");
	rproc_remove_subdev(nw->nss_core_rproc, &nw->subdev);
	put_device(&nw->nss_core_rproc->dev);
	nw->nss_core_rproc = NULL;
	nss_wifi_inst_free();
}

static const struct of_device_id nss_wifi_of[] = {
	{ .compatible = "qcom,ipq8074-nss-wifi" },
	{}
};
MODULE_DEVICE_TABLE(of, nss_wifi_of);

static struct platform_driver nss_wifi_drv = {
	.probe = nss_wifi_probe,
	.remove = nss_wifi_remove,
	.driver = {
		.name = "nss-wifi",
		.of_match_table = nss_wifi_of,
		.dev_groups = nss_wifi_groups,
		.suppress_bind_attrs = true,	/* no unbind from sysfs: an unbind under a grant hangs the SoC */
	},
};
module_platform_driver(nss_wifi_drv);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("NSS Wi-Fi datapath offload service on an IPQ807x NSS core");
