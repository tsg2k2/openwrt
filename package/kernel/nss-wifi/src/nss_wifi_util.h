/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * nss-wifi's pure helpers: no hardware, no instance state. The kunit suite (../test/) runs them on
 * the build host; the driver uses the same definitions.
 */
#ifndef NSS_WIFI_UTIL_H
#define NSS_WIFI_UTIL_H

#include <linux/log2.h>
#include <linux/types.h>
#include <linux/soc/qcom/nss_abi.h>

/*
 * A host<->firmware ring of cap + 1 slots with free-running u32 cursors. A producer may write
 * while head - tail <= cap, read signed: the head is seeded from the firmware's consumed count,
 * which can momentarily pass it, and unsigned that reads as a full ring forever.
 */
static inline bool nss_ring_has_room(u32 head, u32 tail, u32 cap)
{
	return (s32)(head - tail) <= (s32)cap;
}

/* more entries outstanding than the ring holds: the cursors disagree, the ring is not drained */
static inline bool nss_ring_desynced(u32 head, u32 tail, u32 cap)
{
	return (u32)(head - tail) > cap + 1u;
}

/*
 * The reserved TCL ring a lane's tcl setting names on a device with ntcl (>= 1) data rings: >= 0
 * the ring, < 0 counted from the device's last (-1 = the last); out of range: the last.
 */
static inline u32 nss_tcl_ring(int idx, u32 ntcl)
{
	if (idx >= 0 && idx < (int)ntcl)
		return (u32)idx;
	if (idx < 0 && -idx <= (int)ntcl)
		return ntcl - (u32)-idx;
	return ntcl - 1u;
}

/* what the arm derives for one lane (nss_lane_depth_of) */
struct nss_lane_depth {
	u32 nbuf;	/* frame pool depth: the buffers prefilled */
	/*
	 * EDMA RXDESC/RXFILL ring depth, a power of two. A shallow ring (128) is exhausted by TCP
	 * bursts faster than the lane recycles, and the overflow backs up into a QM backpressure
	 * wedge; 4096 holds.
	 */
	u32 nent;
	/*
	 * in-flight TCL descriptors (the fw reads TCL HP-TP per batch): over it the fw drops
	 * (recycles without injecting), so a TCP burst that outruns the Wi-Fi TX is loss, not a
	 * wedge -- ath11k's num_tx_pending, in the fw. It needs the WBM completion drain, which
	 * every lane has: the fw reaps its reserved ring's WBM completion ring and counts.
	 */
	u32 cap;
};


/*
 * A lane's pool depth, EDMA ring depth and in-flight cap, derived together from its settings
 * (buf: the pool wanted, <= 0 = 256; cap: the in-flight cap, <= 0 = the pool; pci: a dma_alloc'd
 * pool): the cap must never exceed the pool, or backpressure never engages. The ring is the power
 * of two strictly greater than the pool, up to the deepest the carve holds (nent_max); a deeper pool runs past
 * it (the fw stashes what the ring cannot hold, and backlogs frames while the lane waits on its
 * radio). The pool is clamped to what its kind can have -- a region slice, NSS_PEND_N - 1 (the
 * fw's in-flight table), a dma_alloc pool NSS_DL_PCI_POOL_MAX - 1 -- and true says it was (the
 * caller says so, loudly). The staging clamps a region pool to its slice as well.
 */
static inline bool nss_lane_depth_of(int buf, int cap, bool pci, u32 nent_max, struct nss_lane_depth *d)
{
	const u32 max = pci ? NSS_DL_PCI_POOL_MAX - 1u : NSS_PEND_N - 1u;
	u32 want = buf > 0 ? (u32)buf : 256u;
	u32 nent = roundup_pow_of_two(want + 1u);
	bool clamped = false;

	if (nent < NSS_DL_NENT_MIN)
		nent = NSS_DL_NENT_MIN;
	if (nent > nent_max)	/* the carve's: NSS_DL_NENT_MAX, or NSS_DL_NENT_MAX_DEEP (ABI 3.7) */
		nent = nent_max;
	if (want > max) {
		want = max;
		clamped = true;
	}
	d->nbuf = want;
	d->nent = nent;
	d->cap = want;
	if (cap > 0 && (u32)cap < want)
		d->cap = cap;	/* below the pool: the rest is burst headroom */
	return clamped;
}

#endif
