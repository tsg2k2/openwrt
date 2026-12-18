// SPDX-License-Identifier: GPL-2.0-only
/*
 * The firmware's uplink flow set, armed for the PPE driver.
 *
 * Under the offload the firmware reaps a WiFi client's uplink frame and injects it into the PPE
 * only when the flow is armed in its flow set; everything else it excepts to the host, which is
 * four times slower. qca_ppe decides WHEN a flow may be armed: only once its PPE entry is
 * installed, because an armed bucket is a promise that the PPE catches the injected frame (a flow armed
 * without its entry is a black hole: its TCP streams die). This file owns WHAT arming means to the firmware -- the table's
 * address and geometry, the session salt, the words, the hash, the 4-way set and the write order
 * fp_lookup() relies on -- and hands qca_ppe the ops in nss_wifi_ppe.h, so qca_ppe holds no NSS
 * address and no copy of the contract.
 */
#include <linux/etherdevice.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/random.h>
#include <linux/soc/qcom/nss_abi.h>
#include <linux/soc/qcom/nss_wifi_ath11k.h>
#include <linux/soc/qcom/nss_wifi_ppe.h>
#include "nss_wifi_flow.h"
#include "nss_wifi.h"

/*
 * the window: the mailbox words read and written here, the flow set, the firmware's per-slot
 * hit counters -- all inside the host window the contract defines
 */
#define FP_SET_WIN_OFF		(NSS_FP_SET_OFF - NSS_MB0_OFF)
#define FP_HITS_WIN_OFF		(NSS_FP_HITS_OFF - NSS_MB0_OFF)
#define FP_CAPMASK_MAX		(NSS_HOST_WIN_SZ / NSS_FP_FLOW_SZ)
static_assert(FP_SET_WIN_OFF + NSS_RGN_FPSET_SZ <= NSS_HOST_WIN_SZ);
static_assert(FP_HITS_WIN_OFF + NSS_RGN_FPHITS_SZ <= NSS_HOST_WIN_SZ);

/*
 * Validate the published geometry before it indexes the window. The base must be the one this
 * mapping writes, and the capmask lives in nomap DDR that nothing clears, so a value from an
 * earlier session or never-initialised garbage is read even with no firmware loaded: a magnitude
 * ceiling applied before any arithmetic, and the window test in 64-bit so (cap + 1) * 16 cannot
 * wrap (that wrap once stored a source IP 2.7 GB outside the mapping). Does not test FASTPATH_EN
 * -- a bucket armed while the fast path was on must stay removable while it is momentarily off.
 */
static bool fp_geom(struct nss_wifi *nw, u32 *capmask)
{
	u32 base, cap;

	if (!nw->flow.fp_win)
		return false;
	/*
	 * the firmware looks the table up at the address published here, and the writes below go
	 * to a fixed offset in our mapping; a base anywhere else would land every bucket where
	 * nothing reads it
	 */
	base = readl(nw->flow.fp_win + MBF_FP_SET_BASE);
	if (base != nw->flow.fp_base + NSS_RGN_FPSET_OFF) {
		if (base)
			pr_warn_once("nss-wifi: flow set published at %#x, not %#x - not arming\n",
				     base, nw->flow.fp_base + NSS_RGN_FPSET_OFF);
		return false;
	}
	/*
	 * 4-way: the table must be whole 64-B sets (the firmware probes slots set .. set|3 over
	 * two lines), so cap & 3 == 3; the base is set-aligned by construction
	 */
	cap = readl(nw->flow.fp_win + MBF_FP_SET_CAPMASK);
	if (cap >= FP_CAPMASK_MAX || (cap & (cap + 1u)) != 0 ||
	    (cap & (NSS_FP_SET_WAYS - 1u)) != NSS_FP_SET_WAYS - 1u ||
	    (u64)FP_SET_WIN_OFF + ((u64)cap + 1u) * NSS_FP_FLOW_SZ > NSS_HOST_WIN_SZ)
		return false;
	*capmask = cap;
	return true;
}

/* the flow set is live: published, and the firmware's fast path on */
static bool fp_live(struct nss_wifi *nw, u32 *capmask)
{
	return fp_geom(nw, capmask) && nss_mb_fastpath(nw);
}

/*
 * The session salt: random per firmware session (the loader wipes the mailbox at arm), written
 * before the first entry of the session is armed.
 */
static u32 fp_salt(struct nss_wifi *nw)
{
	u32 salt = readl(nw->flow.fp_win + MBF_FP_SALT);

	if (!salt) {
		salt = get_random_u32() | 1u;
		writel(salt, nw->flow.fp_win + MBF_FP_SALT);
		wmb();	/* the salt before any entry tagged with it */
	}
	return salt;
}

static u32 mac_hi(const u8 *m)
{
	return (u32)m[0] << 24 | (u32)m[1] << 16 | (u32)m[2] << 8 | m[3];
}

static u32 fold_addr6(const struct in6_addr *a)
{
	return nss_fp_fold6(be32_to_cpu(a->s6_addr32[0]), be32_to_cpu(a->s6_addr32[1]),
			    be32_to_cpu(a->s6_addr32[2]), be32_to_cpu(a->s6_addr32[3]));
}

/*
 * The four words and the HASHED slot for @t in the current session (salt, capmask). The flow
 * may be armed in it or in another way of its set (fp_place()). IPv6 addresses are folded the
 * way the firmware folds the frame's (requirement k).
 */
static void fp_words(const struct nss_wifi_fp_tuple *t, u32 capmask, u32 salt, u32 *w, u32 *bucket)
{
	u32 sip = t->v6 ? fold_addr6(&t->src.v6) : be32_to_cpu(t->src.v4);
	u32 dip = t->v6 ? fold_addr6(&t->dst.v6) : be32_to_cpu(t->dst.v4);
	u16 sport = be16_to_cpu(t->sport), dport = be16_to_cpu(t->dport);

	w[0] = sip;
	w[1] = dip;
	w[2] = (u32)sport | ((u32)dport << NSS_FP_DST_PORT_SHIFT);
	w[3] = (u32)t->proto | NSS_FP_FLOW_VALID | (t->v6 ? NSS_FP_FLOW_V6 : 0) |
	       nss_fp_mactag(salt, mac_hi(t->mac), (u32)t->mac[4] << 8 | t->mac[5]);
	*bucket = nss_fp_hash(sip, dip, sport, dport, t->proto) & capmask;
}

/*
 * A bridged pair (NSS_FP_L2_PROTO): w0/w1 the destination MAC, w2 the egress (not part of the
 * key), w3 tagged with the SOURCE client's MAC.
 */
static void fp_words_l2(const u8 *src, const u8 *dst, u8 port, u16 vid, u32 capmask, u32 salt,
			u32 *w, u32 *bucket)
{
	w[0] = mac_hi(dst);
	w[1] = (u32)dst[4] << 24 | (u32)dst[5] << 16;
	w[2] = NSS_FP_L2_EG | port | ((u32)vid << NSS_FP_L2_VID_SH & NSS_FP_L2_VID_MASK);
	w[3] = NSS_FP_L2_PROTO | NSS_FP_FLOW_VALID |
	       nss_fp_mactag(salt, mac_hi(src), (u32)src[4] << 8 | src[5]);
	*bucket = nss_fp_hash(w[0], w[1], 0, 0, NSS_FP_L2_PROTO) & capmask;
}

static void __iomem *fp_slot(struct nss_wifi *nw, u32 slot)
{
	return nw->flow.fp_win + FP_SET_WIN_OFF + slot * NSS_FP_FLOW_SZ;
}

/* the firmware's hit counter of a slot (0 until it publishes the counters' base) */
static u32 fp_slot_hits(struct nss_wifi *nw, u32 slot)
{
	if (!readl(nw->flow.fp_win + MBF_FP_HITS_BASE) || slot >= FP_CAPMASK_MAX ||
	    FP_HITS_WIN_OFF + slot * 4u >= NSS_HOST_WIN_SZ)
		return 0;
	return readl(nw->flow.fp_win + FP_HITS_WIN_OFF + slot * 4u);
}

/* the flow holds @slot in this session: what fp_arm's fast path and fp_hits go by */
static void fp_hold(struct nss_wifi *nw, struct nss_wifi_fp *fp, const u32 *w, u32 slot,
		    const u8 *mac, u32 salt)
{
	memcpy(fp->w, w, sizeof(fp->w));
	fp->slot = slot;
	fp->salt = salt;
	fp->hits_seen = fp_slot_hits(nw, slot);	/* a count the slot had before is not this flow's */
	ether_addr_copy(fp->mac, mac);
	fp->armed = true;
}

static bool fp_holds(void __iomem *e, const u32 *w)
{
	return readl(e + NSS_FP_W_PROTO) == w[3] &&
	       readl(e + NSS_FP_W_SRC_IP) == w[0] &&
	       readl(e + NSS_FP_W_DST_IP) == w[1] &&
	       readl(e + NSS_FP_W_PORTS) == w[2];
}

/*
 * Publish: word 3 (VALID) last, the order the firmware's probe relies on. A slot another flow
 * still holds is invalidated first, so no probe can pair our first three words with its word 3.
 */
static void fp_publish(struct nss_wifi *nw, struct nss_wifi_fp *fp, const u32 *w, u32 slot,
		       const u8 *mac, u32 salt)
{
	void __iomem *e = fp_slot(nw, slot);

	if (readl(e + NSS_FP_W_PROTO) & NSS_FP_FLOW_VALID) {
		writel(0, e + NSS_FP_W_PROTO);
		wmb();	/* the old flow invalid before any of its words change */
	}
	writel(w[0], e + NSS_FP_W_SRC_IP);
	writel(w[1], e + NSS_FP_W_DST_IP);
	writel(w[2], e + NSS_FP_W_PORTS);
	wmb();	/* the key words before word 3 makes the slot VALID */
	writel(w[3], e + NSS_FP_W_PROTO);
	wmb();	/* armed before the caller reports it */
	fp_hold(nw, fp, w, slot, mac, salt);
}

/*
 * The 4-way set (NSS_FP_SET_WAYS): the set of @bucket is the four slots of its two 32-B lines,
 * bucket & ~3 .. bucket | 3; the firmware probes them in order. A flow is armed in at most ONE
 * way, and never evicts another flow (colliding flows would ping-pong a slot). In order:
 *  1. a way that already holds our current words: that one;
 *  2. the way holding our OWN earlier words (a new salt since): ours to replace;
 *  3. a free way (no VALID): the hashed slot, then its line partner (bucket ^ 1), then the other
 *     line's two ways -- the same line first keeps the common case on the line the firmware
 *     fetches first;
 *  4. none: full, the flow stays unarmed and its frames take the host path.
 * Rule 1 before 3 keeps a flow armed in another way from being armed a second time in the hashed
 * slot once that frees up. Not ours any more if we held a slot of an older session: our disarm
 * must never clear another flow's words, so FULL clears `armed`.
 */
static enum nss_wifi_fp_res fp_place(struct nss_wifi *nw, struct nss_wifi_fp *fp, u32 bucket,
				     const u32 *w, const u8 *mac, u32 salt)
{
	u32 way[NSS_FP_SET_WAYS] = { bucket, bucket ^ 1u, bucket ^ 2u, bucket ^ 3u };
	int i;

	for (i = 0; i < NSS_FP_SET_WAYS; i++)
		if (fp_holds(fp_slot(nw, way[i]), w)) {
			if (!fp->armed || fp->slot != way[i])
				fp_hold(nw, fp, w, way[i], mac, salt);
			return NSS_WIFI_FP_HELD;
		}
	for (i = 0; fp->armed && i < NSS_FP_SET_WAYS; i++)
		if (fp->slot == way[i] && fp_holds(fp_slot(nw, way[i]), fp->w)) {
			fp_publish(nw, fp, w, way[i], mac, salt);
			return way[i] == bucket ? NSS_WIFI_FP_ARMED : NSS_WIFI_FP_PARTNER;
		}
	for (i = 0; i < NSS_FP_SET_WAYS; i++)
		if (!(readl(fp_slot(nw, way[i]) + NSS_FP_W_PROTO) & NSS_FP_FLOW_VALID)) {
			fp_publish(nw, fp, w, way[i], mac, salt);
			return way[i] == bucket ? NSS_WIFI_FP_ARMED : NSS_WIFI_FP_PARTNER;
		}
	fp->armed = false;
	return NSS_WIFI_FP_FULL;
}

/*
 * The stats poll re-arms every flow about once a second (a flow installed while the set was off
 * or full gets its way later). A flow armed in the CURRENT session still holds its way -- no flow
 * evicts another, and only its own disarm clears it -- so that case costs one mailbox read, not
 * the set probe; a new session (the arm wipes the salt) goes through fp_place again.
 */
static bool fp_still_held(struct nss_wifi *nw, const struct nss_wifi_fp *fp, u32 *salt)
{
	*salt = fp_salt(nw);
	return fp->armed && fp->salt == *salt;
}

static enum nss_wifi_fp_res fp_arm(void *priv, struct nss_wifi_fp *fp,
				   const struct nss_wifi_fp_tuple *t)
{
	struct nss_wifi *nw = priv;
	u32 capmask, bucket, salt, w[4];

	if (!fp_live(nw, &capmask))
		return NSS_WIFI_FP_OFF;
	if (fp_still_held(nw, fp, &salt))
		return NSS_WIFI_FP_HELD;
	fp_words(t, capmask, salt, w, &bucket);
	return fp_place(nw, fp, bucket, w, t->mac, salt);
}

static enum nss_wifi_fp_res fp_arm_l2(void *priv, struct nss_wifi_fp *fp, const u8 *src,
				      const u8 *dst,
				      u8 port, u16 vid)
{
	struct nss_wifi *nw = priv;
	u32 capmask, bucket, salt, w[4];

	if (!fp_live(nw, &capmask))
		return NSS_WIFI_FP_OFF;
	if (fp_still_held(nw, fp, &salt))
		return NSS_WIFI_FP_HELD;
	fp_words_l2(src, dst, port, vid, capmask, salt, w, &bucket);
	return fp_place(nw, fp, bucket, w, src, salt);
}

/*
 * Clear our slot, but only if it still holds OUR words. The slot is the way the flow was armed
 * in, never recomputed; all four words are compared (omitting dst_ip let two flows to different
 * servers clear each other).
 */
static void fp_disarm(void *priv, struct nss_wifi_fp *fp)
{
	struct nss_wifi *nw = priv;
	void __iomem *e;
	u32 capmask;

	if (!fp->armed || !fp_geom(nw, &capmask))
		return;
	e = fp_slot(nw, fp->slot);
	if (fp_holds(e, fp->w)) {
		writel(0, e + NSS_FP_W_PROTO);
		wmb();	/* disarmed before the caller reports it */
	}
	fp->armed = false;
}

/*
 * The slot's hit counter, and the flow's client marked active when it moved: the frames an
 * armed flow carries never reach mac80211, whose station inactivity would otherwise age the
 * client out mid-transfer (ath11k reports the stamp as the station's inactive_time).
 */
static bool fp_hits(void *priv, struct nss_wifi_fp *fp, u32 *hits)
{
	struct nss_wifi *nw = priv;

	if (!nw->flow.fp_win || !fp->armed || !readl(nw->flow.fp_win + MBF_FP_HITS_BASE) ||
	    fp->slot >= FP_CAPMASK_MAX || FP_HITS_WIN_OFF + fp->slot * 4u >= NSS_HOST_WIN_SZ)
		return false;
	*hits = readl(nw->flow.fp_win + FP_HITS_WIN_OFF + fp->slot * 4u);
	nw->flow.hits_reads++;
	if (*hits != fp->hits_seen) {
		fp->hits_seen = *hits;
		nw->flow.hits_moved++;
		if (is_valid_ether_addr(fp->mac)) {
			nw->flow.hits_stamped++;
			ath11k_nss_sta_active(fp->mac);
		}
	}
	return true;
}

/*
 * A downlink lane is reaping: the host granted it the datapath (MBF_GO, which only nss_own.c writes
 * and every handoff back clears) AND it published its arm marker. The marker alone is latched in
 * nomap DDR and survives a lane that stopped, so it cannot be the whole test; the signature, not
 * merely non-zero, so residue from an earlier session does not read as armed.
 */
static bool dl_active(void *priv)
{
	struct nss_wifi *nw = priv;

	return nw->flow.fp_win && nss_mb_granted(nw) &&
	       (readl(nw->flow.fp_win + MBF_DL_DONE) & 0xffff0000u) == NSS_DL_DONE_SIG;
}

static unsigned int dl_lanes(void *priv)
{
	struct nss_wifi *nw = priv;

	return nss_wifi_lanes_up(nw);
}

/*
 * The lane of the AP with @ifindex: its vdev's entry in ath11k's per-device vdev table (TDEV:
 * the device's handoff slot, the vdev's pdev and netdev ifindex) names the radio, and the lane
 * staged for that (slot, radio) transmits for it -- for every AP of the radio. A 4-address
 * station's AP_VLAN has an entry of its own (its TX context): client @mac is a host behind the
 * station, and has the lane only once the firmware can address it (nss_tables.c).
 */
#define FP_VDEV_WIN_OFF		(NSS_VDEV_OFF - NSS_MB0_OFF)
static_assert(FP_VDEV_WIN_OFF + NSS_HANDOFF_DEVS * NSS_VDEV_SLOT <= NSS_HOST_WIN_SZ);

static int dl_lane(void *priv, int ifindex, const u8 *mac)
{
	struct nss_wifi *nw = priv;
	u32 d, k, nv;

	if (!nw->flow.fp_win || ifindex <= 0)
		return -1;
	for (d = 0; d < NSS_HANDOFF_DEVS; d++) {
		void __iomem *v = nw->flow.fp_win + FP_VDEV_WIN_OFF + d * NSS_VDEV_SLOT;

		if (readl(v + 4u * NSS_W(nss_tdev, magic)) != NSS_VDEV_MAGIC)
			continue;
		nv = min_t(u32, readl(v + 4u * NSS_W(nss_tdev, count)), NSS_VDEV_MAX);
		for (k = 0; k < nv; k++) {
			void __iomem *e = v + 4u * (NSS_W(nss_tdev, e) + k * NSS_WSZ(nss_tdev_entry));
			/* lmac word: lmac_id | pdev_idx << 8 | vdev_type << 16 */
			u32 lmac = readl(e + 4u * NSS_W(nss_tdev_entry, lmac));

			if (!(readl(e + 4u * NSS_W(nss_tdev_entry, info0)) & NSS_TDEV_INFO0_VALID) ||
			    readl(e + 4u * NSS_W(nss_tdev_entry, ifindex)) != (u32)ifindex)
				continue;
			if (((lmac >> 16) & 0xffu) == ATH11K_NSS_VDEV_TYPE_WDS &&
			    !nss_tables_wds_reachable(nw, d, ifindex, mac))
				return -1;
			return nss_wifi_lane_of(nw, d, (lmac >> 8) & 0xffu);
		}
	}
	return -1;
}

static const struct nss_wifi_ppe_ops nss_wifi_ppe_ops = {
	.dl_active	= dl_active,
	.dl_lanes	= dl_lanes,
	.dl_lane	= dl_lane,
	.fp_arm		= fp_arm,
	.fp_arm_l2	= fp_arm_l2,
	.fp_disarm	= fp_disarm,
	.fp_hits	= fp_hits,
};

/* Map the window and hand qca_ppe the ops. */
int nss_wifi_flow_start(struct nss_wifi *nw, phys_addr_t base)
{
	int rc;

	nw->flow.fp_base = (u32)base;
	nw->flow.fp_win = ioremap(base + NSS_HOST_WIN_OFF, NSS_HOST_WIN_SZ);
	if (!nw->flow.fp_win)
		return -ENOMEM;
	rc = qca_ppe_nss_register(&nss_wifi_ppe_ops, nw);
	if (rc) {
		iounmap(nw->flow.fp_win);
		nw->flow.fp_win = NULL;
	}
	return rc;
}

/* Take the ops back; qca_ppe has stopped calling them when this returns. */
void nss_wifi_flow_stop(struct nss_wifi *nw)
{
	if (!nw->flow.fp_win)
		return;
	qca_ppe_nss_unregister(&nss_wifi_ppe_ops);
	iounmap(nw->flow.fp_win);
	nw->flow.fp_win = NULL;
}
