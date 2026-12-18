/* SPDX-License-Identifier: GPL-2.0-only OR BSD-3-Clause-Clear */
/*
 * nss_wifi_ath11k.h - the calls between nss-wifi (the NSS Wi-Fi datapath service) and ath11k's
 * NSS offload support (CONFIG_ATH11K_NSS_OFFLOAD).
 *
 * ath11k exports these (built with CONFIG_ATH11K_NSS_OFFLOAD); nss-wifi calls them, so it loads
 * only next to an ath11k that has the offload, and ath11k stays loaded while it is. nss-wifi
 * registers struct ath11k_nss_ops; ath11k asks it which devices the firmware serves (ops->serves)
 * and tells it about rings, vdevs, peers and buffers through it. ath11k touches no NSS memory.
 *
 * Ownership, in order:
 *   1. ath11k_nss_tx_reserve_for_stage()  before nss-wifi stages a lane: ath11k stops producing
 *      on the reserved TCL rings; true once its own frames there have completed.
 *   2. ath11k_nss_grant()                 after the firmware is armed and alive: the radios'
 *      REO / refill rings pass to the firmware (nss-wifi's relay tick hands them over).
 *   3. the revoke (nss-wifi, ath11k_nss_set_revoked + the handoff below) any time after: every
 *      radio goes back to native reap (the lane watchdog's fallback; a device teardown does the
 *      same through ops->device_teardown). ath11k_nss_revoked() reports it.
 *   4. once the firmware is held for good -- its image gone -- nss-wifi gives back what it held:
 *      ath11k_nss_rx_reclaim() for every RX buffer the firmware still had,
 *      ath11k_nss_tx_release() for the reserved TCL rings, then ath11k_nss_reset(), after which
 *      1 and 2 can run again for a fresh image.
 * There is no way back from 3 to 2 while that firmware runs: it keeps the ring addresses it was
 * armed with.
 */
#ifndef NSS_WIFI_ATH11K_H
#define NSS_WIFI_ATH11K_H

#include <linux/types.h>

struct napi_struct;
struct device_node;

struct ath11k_nss_grant {
	/* extra RX buffers per selected logical pdev handed to the firmware's refill pool at the
	 * grant (a UL_RF_POOL firmware: it fills its refill ring to TP-1 from a pool larger than
	 * the ring); 0 = none */
	u32 spare_bufs;
	u32 spare_lpdevs;	/* BIT(slot * 2 + mac) of the logical pdevs that get them */
	u32 devices;		/* BIT(slot) of the devices the engine was armed for; the other
				 * served devices stay native */
};

bool ath11k_nss_tx_reserve_for_stage(void);
int ath11k_nss_grant(const struct ath11k_nss_grant *g);
bool ath11k_nss_revoked(void);

/* The downlink lanes' ring registers the firmware cannot write itself (a PCIe device's TCL
 * head, every WBM completion tail): ath11k relays the values the firmware publishes from the
 * time nss-wifi stages the lanes until it stops them or the lane's device goes away. */
struct ath11k_nss_dl_lane {
	int slot;		/* the device's handoff slot (TXGEOM) */
	u8 tcl_ring;		/* the TCL data ring the lane transmits on */
	/* where the firmware publishes the lane's WBM tail and TCL head (0xffffffff: not yet) */
	void __iomem *wbm_tp_word;
	void __iomem *tcl_hp_word;
};

struct ath11k_nss_dl_relay_stats {
	u32 wbm_writes;		/* WBM tail writes */
	u32 wbm_same;		/* ... of a value equal to the previous one (the wrap aliasing) */
	u32 wbm_bad;		/* published values off the ring or off an entry: not written */
	u32 tcl_writes;
	u32 tcl_same;		/* polls skipped: the head had not moved */
	u32 tcl_bad;
	u32 irq_kicks;		/* relays run from the engine's doorbell interrupt */
	/* live, at the read: the head the engine published, the head the radio has (its register),
	 * the tail the radio wrote to host memory; the completion ring's head (radio-written) and
	 * the tail the engine published and the one the radio has */
	u32 hp_word, hp_reg, tp_mem, wbm_hp_mem, wbm_tp_word, wbm_tp_reg;
	/* since the previous read (read-clear): the longest gap between two doorbell kicks, the most
	 * TCL entries a kick found published beyond the head it had last written, and how many kicks
	 * found more than 64 of them */
	u32 kick_gap_max_us, kick_pend_max, kick_pend_big;
};

int ath11k_nss_dl_relay_start(const struct ath11k_nss_dl_lane *lanes, int n);
void ath11k_nss_dl_relay_stop(void);
int ath11k_nss_dl_relay_stats(int lane, struct ath11k_nss_dl_relay_stats *st);
/* the engine rang: relay every PCIe lane now (hard interrupt context) */
void ath11k_nss_dl_relay_kick(void);
/* the relay is kicked by the engine's doorbell: the poll backs off to its slow cadence */
void ath11k_nss_dl_relay_irq(bool on);
/* a lane's TCL head as the hardware has it, in words: the staging's seed */
int ath11k_nss_tcl_hp(int slot, u8 ring, u32 *hp);
/* the reserved TCL ring's completion ring zeroed for a stage (ath11k's memory, coherent or synced);
 * *stale = entries that were not empty, the last run's completions the engine would have drained */
int ath11k_nss_wbm_reset(int slot, u8 ring, u32 *stale);

/* A device's rings, as nss-wifi needs them to stage the firmware (ath11k_nss_rings_get, by
 * the device's handoff slot). Addresses are physical: "shadow" = the DDR word the hardware
 * mirrors a pointer into, "reg" = the pointer register. */
struct ath11k_nss_ring {
	u32 base;		/* ring base */
	u32 nent;		/* entries */
	u32 esize;		/* words per entry */
	u32 ring_id;		/* HAL ring id */
	u32 hp_pa;		/* head: REO, WBM, refill = shadow; TCL = reg */
	u32 tp_pa;		/* tail: refill, TCL = shadow; WBM = reg */
	u32 rbm;		/* return buffer manager (TCL, refill) */
	u32 hp;			/* the head now, in words (refill) */
};

struct ath11k_nss_rings {
	struct device_node *of_node;	/* the device's node (not referenced) */
	u32 mem_phys;			/* the register window */
	u32 n_reo, n_refill, n_tcl;
	struct ath11k_nss_ring reo[4];
	struct ath11k_nss_ring refill[2];	/* by mac id */
	struct ath11k_nss_ring tcl[3];
	struct ath11k_nss_ring wbm[3];		/* tcl[i]'s completion ring */
	/* where the RX descriptor keeps the frame's length, decap format and L3 padding */
	u32 rx_desc_sz;
	u32 msdulen_off, msdulen_mask;
	u32 decap_off, decap_mask;
	u32 l3pad_off, l3pad_mask;
	u32 max_buf_id;			/* the largest refill buffer id (cookie) ath11k hands out */
};

int ath11k_nss_rings_get(int slot, struct ath11k_nss_rings *r);

/* A vdev's TX context: what the firmware puts in a TCL descriptor it transmits for it. */
/*
 * A 4-address (WDS) station's own TX context, published like a vdev: the AP vdev's context with
 * the index search to the station's address-search entry, which is how a host behind the station
 * is reached. Its vdev_id is a key of its own (ATH11K_NSS_WDS_KEY + n, no WMI vdev id), its
 * vdev_type ATH11K_NSS_VDEV_TYPE_WDS (no WMI vdev type) and its ifindex the station's AP_VLAN.
 */
#define ATH11K_NSS_VDEV_TYPE_WDS	0x80u
#define ATH11K_NSS_WDS_KEY		0x80u

struct ath11k_nss_vdev {
	u32 vdev_id;
	u32 tcl_metadata;
	u32 search_type, addr_search_flags;
	u32 ast_hash, ast_idx;
	u32 lmac_id, pdev_idx, vdev_type;
	u32 encap_type;			/* the TCL encapsulation the firmware's frames use */
	int ifindex;			/* its netdev, 0 = none */
};

/*
 * What ath11k tells nss-wifi about its devices while it is registered. Every op gets the provider's
 * context, the priv it registered with. On registration ath11k replays the current vdevs and
 * peers. vdev_up, vdev_down and device_down run in process context; the peer calls run under
 * ath11k's peer lock (atomic) and rewrite a device's whole peer list: peers_begin, one peer per
 * peer, peers_end.
 */
struct ath11k_nss_ops {
	/* does the firmware serve this device (its DT node)? asked at the device's setup and at
	 * registration; only a served device's rings are handed over */
	bool (*serves)(void *priv, const struct device_node *np);
	void (*vdev_up)(void *priv, int slot, const struct ath11k_nss_vdev *v);
	/* the vdev is deleted: its TX context must not be used for another frame (process) */
	void (*vdev_down)(void *priv, int slot, u32 vdev_id);
	void (*peers_begin)(void *priv, int slot);
	void (*peer)(void *priv, int slot, const u8 *addr, u8 vdev_id, u8 pdev_idx);
	void (*peers_end)(void *priv, int slot);
	void (*device_down)(void *priv, int slot);
	/*
	 * The refill buffers the firmware may re-post, by cookie (mac, buf_id), while the offload
	 * is on: rx_buf when ath11k maps one (and for every live buffer at a grant), rx_buf_gone
	 * when ath11k takes one back. Softirq or process context; none sleeps.
	 */
	void (*rx_buf)(void *priv, int slot, int mac, u32 buf_id, u32 paddr);
	void (*rx_buf_gone)(void *priv, int slot, int mac, u32 buf_id);
	/*
	 * Who reaps a REO destination ring, asked by its NAPI poll (softirq) while the offload is
	 * on: ATH11K_NSS_RX_OWNED = the firmware does (the provider has relayed it), anything else
	 * = ath11k reaps it natively this poll, the value saying why (counted).
	 */
	int (*rx_owned)(void *priv, int slot, int ring);
	/*
	 * An offloaded device is tearing down (process context), before ath11k frees its rings:
	 * the firmware must be off them on return. The offload is revoked (ath11k_nss_revoked).
	 */
	void (*device_teardown)(void *priv, int slot);
	/*
	 * The firmware's own rings for buffers it hands back: exc_drain runs from each REO NAPI poll
	 * (the provider delivers through ath11k_nss_rx_deliver), rx_return re-posts a buffer an RX
	 * error path returned (buf_id holds exactly the buffer in its buffer-address words; false =
	 * not taken, ath11k frees and replenishes it). fastpath: the firmware is the only producer
	 * into the refill rings.
	 * fw_reaps: the firmware reaps under a grant. Softirq or process context; none sleeps.
	 */
	int (*exc_drain)(void *priv, int slot, struct napi_struct *napi);
	bool (*rx_return)(void *priv, int slot, int mac, u32 buf_id, u32 info0, u32 info1);
	bool (*fastpath)(void *priv);
	bool (*fw_reaps)(void *priv);
};

enum {
	ATH11K_NSS_RX_NATIVE,		/* the host owns the ring (no grant / handed back) */
	ATH11K_NSS_RX_OWNED,
	ATH11K_NSS_RX_NATIVE_ARMED,	/* native while the firmware should own it: a double-own risk */
	ATH11K_NSS_RX_NATIVE_QUIESCED,	/* native by a deliberate hand-back (revoke, unload) */
};

/*
 * The ring primitives the provider runs the offload with, by handoff slot. Each takes the
 * ring's lock and refuses a ring that is not set up (-ENODEV) -- a device mid-restart has
 * torn its rings down before ath11k tells the provider. "words" are the provider's arrays of
 * one u32 per REO ring in memory the firmware reads; flag bits in them are masked off.
 */
bool ath11k_nss_slot_offloaded(int slot);
bool ath11k_nss_slot_alive(int slot);
/*
 * The station with this MAC sent traffic the firmware forwarded itself (an armed flow's hit
 * counter moved): mac80211 never saw it, so the station's inactivity is counted from here.
 * Process context (the flow stats poll).
 */
void ath11k_nss_sta_active(const u8 *addr);
/*
 * One REO ring's relay, atomically under its lock: the hardware head into hp_words[ring], the
 * consumer tail in tp_words[ring] to the hardware (-EINVAL, not written, unless inside the
 * ring and on an entry).
 */
int ath11k_nss_reo_relay(int slot, int ring, void __iomem *hp_words, void __iomem *tp_words,
			 u32 tp_flags);
/* where the host's native reap stopped, into tp_words[ring] with flag (host -> firmware) */
int ath11k_nss_reo_publish_tp(int slot, int ring, void __iomem *tp_words, u32 flag);
int ath11k_nss_refill_tp(int slot, int mac, u32 *tp);	/* the refill ring's tail (words) */

/*
 * Firmware -> host handoff: move the host's cursors past what the firmware consumed: each REO
 * ring resumes at fw_tp_words[ring] when that is a valid cursor (NULL: at the head), the refill
 * rings at their live head. Spinlocks only (softirq safe). res accumulates across devices.
 */
struct ath11k_nss_resync {
	u32 rings_fw, rings_hp, adopted;
};
void ath11k_nss_resync(int slot, void __iomem *fw_tp_words, u32 tp_flags,
		       struct ath11k_nss_resync *res);

/* host -> firmware handoff: put every live refill buffer into the provider's table, hand the
 * firmware the grant's spare buffers (once per device) and the buffers the host took from its
 * pool while it reaped natively. Process context. */
void ath11k_nss_seed_buffers(int slot);
void ath11k_nss_seed_spares(int slot);
void ath11k_nss_topup(int slot);

/*
 * Buffers the firmware handed the host: deliver each entry's buffer (by its cookie) to mac80211
 * with the REO descriptor words it carried, replenishing the refill ring natively when asked
 * (the firmware is not the refill producer). Out: the pdev each was delivered for (-1 = not taken)
 * and its buf_id. napi: the caller's, for GRO; NULL from process context, with BH off.
 */
struct ath11k_nss_rx_entry {
	u32 cookie;
	bool eapol;
	bool reo_valid;			/* meta, msdu_info0, reo_info0 carry the REO descriptor */
	u32 meta, msdu_info0, reo_info0;
	bool paddr_valid;		/* paddr is the buffer the firmware reaped under the cookie */
	u32 paddr;
	s8 mac;
	u32 buf_id;
};
int ath11k_nss_rx_deliver(int slot, struct napi_struct *napi, struct ath11k_nss_rx_entry *e,
			  int n, bool replenish);
/* a fresh refill buffer for pdev mac, in the device's refill idr and the provider's table: its
 * buffer-address words for a return */
int ath11k_nss_rx_alloc(int slot, int mac, u32 *buf_id, u32 *info0, u32 *info1);
/* latch the revoke: ath11k's gates go native until ath11k_nss_reset(); false if already */
bool ath11k_nss_set_revoked(void);
/* with the firmware held: a buffer it held back to the host (idr out, unmapped, freed);
 * -ESTALE if the idr no longer names it */
int ath11k_nss_rx_reclaim(int slot, u32 info0, u32 info1);
/* with the firmware held and the downlink relay stopped: the reserved TCL rings are ath11k's again */
void ath11k_nss_tx_release(void);
/* with the firmware held and its buffers reclaimed: the grant state back to before the first grant */
void ath11k_nss_reset(void);


int ath11k_nss_register(const struct ath11k_nss_ops *ops, void *priv);
void ath11k_nss_unregister(void);

#endif
