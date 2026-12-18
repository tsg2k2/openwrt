// SPDX-License-Identifier: GPL-2.0-only
/*
 * The clean stop: every ath11k RX buffer the firmware holds goes back to ath11k before the core is
 * let go, so nss-wifi can be removed and loaded again without a reboot.
 *
 *   nss_stop_manifest()  under GO=0 (the radios already handed back), ask the firmware which
 *                        buffers it holds: its refill queues and its uplink in-flight injects
 *                        (struct nss_shutdown, ABI 3.1);
 *   nss_stop_reclaim()   with the core held, give them back -- and the RX-error returns it never
 *                        consumed -- through ath11k_nss_rx_reclaim().
 *
 * Inferring them from the rings instead is not safe: RXDMA prefetches refill entries before they
 * appear in a REO ring, so a buffer that looks unreferenced can still be DMA'd. The firmware knows.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/qca_edma_nss.h>
#include <linux/soc/qcom/nss_abi.h>
#include <linux/soc/qcom/nss_wifi_ath11k.h>
#include "nss_wifi.h"
#include "nss_stop.h"

#define SD_WAIT_MS	200u	/* every lane answers within a pass (~1 ms); a wedged one never does */
#define INJ_WAIT_MS	100u	/* the EDMA reads what is posted at once */

/*
 * GO=0 already: ask every staged lane for its part of the manifest, and copy it out once all
 * of them (and lane 0's refill queues) answered. False -- nothing to reclaim from -- for a
 * firmware older than ABI 3.1 or a lane that does not answer.
 */
bool nss_stop_manifest(struct nss_wifi *nw)
{
	void __iomem *mb = nw->ul_mb0, *sd;
	unsigned long end;
	u32 ver, seq, li, nl = min_t(u32, nw->lanes_staged, NSS_DL_LANES_MAX);
	bool ok = false;

	if (!mb)
		return false;
	ver = readl(mb + MBF_ABI_VERSION);
	if (NSS_ABI_MAJOR_OF(ver) != NSS_ABI_VERSION_MAJOR || NSS_ABI_MINOR_OF(ver) < 1u) {
		pr_warn("nss-wifi: firmware ABI %u.%u has no shutdown manifest: the RX buffers it holds stay with it\n",
			NSS_ABI_MAJOR_OF(ver), NSS_ABI_MINOR_OF(ver));
		return false;
	}
	sd = ioremap(nw->nss_base + NSS_RGN_SHUTDOWN_OFF, NSS_RGN_SHUTDOWN_SZ);
	if (!sd)
		return false;
	seq = readl(mb + MBF_SHUTDOWN) + 1u;
	if (!seq)
		seq = 1u;
	writel(0, sd + NSS_SD_F(rfq_seq));
	writel(0, sd + NSS_SD_F(exc_seq));
	for (li = 0; li < NSS_DL_LANES_MAX; li++)
		writel(0, sd + NSS_SD_F(lane_seq[li]));
	wmb();	/* the cleared echoes before the request */
	writel(seq, mb + MBF_SHUTDOWN);
	wmb();	/* the request out now */
	end = jiffies + msecs_to_jiffies(SD_WAIT_MS);
	for (;;) {
		ok = readl(sd + NSS_SD_F(rfq_seq)) == seq;
		for (li = 0; li < nl && ok; li++)
			ok = readl(sd + NSS_SD_F(lane_seq[li])) == seq;
		if (ok || time_after(jiffies, end))
			break;
		usleep_range(1000, 2000);
	}
	if (ok) {
		nw->sd = kmalloc(sizeof(*nw->sd), GFP_KERNEL);
		if (nw->sd)
			memcpy_fromio(nw->sd, sd, sizeof(*nw->sd));
		ok = nw->sd != NULL;
	} else {
		pr_err("nss-wifi: the firmware did not answer the shutdown request (lanes %u): the RX buffers it holds stay with it\n",
		       nl);
	}
	iounmap(sd);
	return ok;
}

/*
 * A device torn down under the offload (ath11k's recovery) freed every RX buffer of its idr, the
 * firmware's with them, and filled its rings anew: an entry naming that device is not reclaimed --
 * its id may name a new buffer by now, and one at the same address would pass the idr check.
 */
static bool sd_torn(struct nss_wifi *nw, int slot, u32 *torn)
{
	if (slot < 0 || slot >= 32 || !(READ_ONCE(nw->slots_torn) & BIT(slot)))
		return false;
	(*torn)++;
	return true;
}

static void sd_reclaim(struct nss_wifi *nw, const char *src, int slot, u32 lo, u32 info1,
		       u32 *ok, u32 *bad, u32 *torn)
{
	int rc;

	if (sd_torn(nw, slot, torn))
		return;
	rc = ath11k_nss_rx_reclaim(slot, lo, info1);
	if (!rc) {
		(*ok)++;
		return;
	}
	if ((*bad)++ < 4)
		pr_warn("nss-wifi: reclaim %s: slot %d lo 0x%08x info1 0x%08x refused (%d)\n",
			src, slot, lo, info1, rc);
}

/*
 * The core is held: the manifest's buffers are the host's. An in-flight inject is read by the
 * EDMA until its ring drained, so those wait for that; the refill queues are read where the
 * firmware left them. Then the RX-error returns it never consumed.
 */
void nss_stop_reclaim(struct nss_wifi *nw)
{
	struct nss_shutdown *m = nw->sd;
	unsigned long end = jiffies + msecs_to_jiffies(INJ_WAIT_MS);
	u32 ok = 0, bad = 0, torn = 0, li, i, pd, r;
	void __iomem *q;

	if (!m)
		return;
	for (r = 0; r < 32u; r++) {
		struct qca_edma_nss_ring_state ts = {};

		if (!(nw->upinj_rings & BIT(r)))
			continue;
		do {
			qca_edma_nss_ring_state(QCA_EDMA_NSS_TXDESC, r, &ts);
			if (ts.prod == ts.cons)
				break;
			usleep_range(1000, 2000);
		} while (!time_after(jiffies, end));
		if (ts.prod != ts.cons)
			pr_warn("nss-wifi: inject ring %u not drained (prod %u cons %u)\n", r, ts.prod, ts.cons);
	}
	/* only the lanes that answered wrote their part (an unstaged lane's words are whatever was there) */
	for (li = 0; li < min_t(u32, nw->lanes_staged, NSS_DL_LANES_MAX); li++) {
		u32 n = min_t(u32, le32_to_cpu(m->infl_n[li]), NSS_UL_INFL_N);

		if (n)
			pr_info("nss-wifi: lane %u: %u injects in flight\n", li, n);
		for (i = 0; i < n; i++)
			sd_reclaim(nw, "inflight", le32_to_cpu(m->infl[li][i].lp) >> 1,
				   le32_to_cpu(m->infl[li][i].lo), le32_to_cpu(m->infl[li][i].info1),
				   &ok, &bad, &torn);
	}
	q = ioremap(nw->nss_base + NSS_RGN_REFG_OFF + NSS_REFG_POOL_OFF,
		    NSS_LPDEVS * NSS_REFG_POOL_N * 8u);
	if (q) {
		for (pd = 0; pd < NSS_LPDEVS; pd++) {
			u32 hd = le32_to_cpu(m->rfq_hd[pd]), n = le32_to_cpu(m->rfq_n[pd]);

			if (hd >= NSS_REFG_POOL_N || n > NSS_REFG_POOL_N) {
				pr_err("nss-wifi: refill queue %u extent out of range (hd %u n %u): not reclaimed\n",
				       pd, hd, n);
				continue;
			}
			for (i = 0; i < n; i++) {
				void __iomem *e = q + (pd * NSS_REFG_POOL_N + (hd + i) % NSS_REFG_POOL_N) * 8u;

				sd_reclaim(nw, "queue", pd >> 1, readl(e), readl(e + 4), &ok, &bad, &torn);
			}
			if (n)
				pr_info("nss-wifi: refill queue %u: %u buffers from %u\n", pd, n, hd);
		}
		iounmap(q);
	}
	/* the exception ring's returns the firmware had not taken yet (ABI 3.11) */
	if ((nw->fw_caps & NSS_CAP_SD_EXC) && le32_to_cpu(m->exc_seq) == le32_to_cpu(m->rfq_seq)) {
		u32 eok = ok, ebad = bad;

		nss_exc_ret_reclaim(nw, le32_to_cpu(m->exc_ret_tail), le32_to_cpu(m->exc_head),
				    &ok, &bad, &torn);
		pr_info("nss-wifi: exception ring [%u, %u): %u returned buffers the firmware had not taken, %u refused\n",
			le32_to_cpu(m->exc_ret_tail), le32_to_cpu(m->exc_head), ok - eok, bad - ebad);
	} else if (nw->fw_caps & NSS_CAP_SD_EXC) {
		pr_warn("nss-wifi: exception ring cursors not in the manifest (seq %u, manifest %u)\n",
			le32_to_cpu(m->exc_seq), le32_to_cpu(m->rfq_seq));
	}
	{
		u32 qok = ok, qbad = bad;

		nss_exc_rbr_reclaim(nw, &ok, &bad, &torn);
		pr_info("nss-wifi: %u RX buffers the firmware held are ath11k's again (manifest %u, unconsumed returns %u)\n",
			ok, qok, ok - qok);
		if (bad)
			pr_warn("nss-wifi: %u entries named no buffer ath11k holds (manifest %u, returns %u)\n",
				bad, qbad, bad - qbad);
		if (torn)
			pr_info("nss-wifi: %u entries of a device torn down under the offload left alone (ath11k freed them then)\n",
				torn);
	}
	kfree(m);
	nw->sd = NULL;
}
