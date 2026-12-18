// SPDX-License-Identifier: GPL-2.0-only
/*
 * The tables the firmware reads about ath11k's devices, one slot per device (its handoff slot),
 * in the layouts of <linux/soc/qcom/nss_abi_wifi.h>:
 *   struct nss_handoff  the REO destination and refill rings, the RX descriptor geometry
 *   struct nss_txgeom   the TCL data and WBM completion rings, the device's DT node
 *   struct nss_tdev     each vdev's TX context (a seqlock: odd gen = being written; a deleted
 *                       vdev's entry loses VALID and keeps its place)
 *   struct nss_peer_tbl the peers' dst MAC -> vdev (magic cleared while rewritten)
 * and the refill buffers' cookie -> address table (NSS_RGN_BUFTAB_OFF): the firmware re-posts a
 * buffer only to the address the table holds for its cookie, never the reaped word.
 * ath11k gives the rings on request (ath11k_nss_rings_get) and pushes vdev and peer changes
 * (struct ath11k_nss_ops) while this service is registered. The tables sit in no-map NSS
 * memory, which survives a warm reboot: all of them are cleared at probe, so a table is
 * valid only once written this boot. Mappings are write-combining: the reader is the
 * non-coherent firmware, and wmb() drains WC stores to DRAM in order.
 */
#include <linux/etherdevice.h>
#include <linux/seq_file.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <net/cfg80211.h>
#include <net/switchdev.h>
#include <linux/soc/qcom/nss_abi.h>
#include <linux/soc/qcom/nss_wifi_ath11k.h>
#include <linux/soc/qcom/nss_wifi_ppe.h>
#include "nss_tables.h"
#include "nss_own.h"
#include "nss_exc.h"
#include "nss_wifi.h"

#define TBL_PA(off)	(nw->tbl.tbl_base + (u32)(off))

#define BUFTAB_SZ	(NSS_BUFTAB_PDEVS * NSS_BUFTAB_IDS * 4u)

static void tbl_zero(struct nss_wifi *nw, u32 off, u32 slot_sz)
{
	void *m = memremap(TBL_PA(off), (size_t)slot_sz * NSS_HANDOFF_DEVS, MEMREMAP_WC);

	if (!m)
		return;
	memset(m, 0, (size_t)slot_sz * NSS_HANDOFF_DEVS);
	wmb();	/* the zeroed tables out before the unmap */
	memunmap(m);
}

static void tbl_set_magic(u32 pa, u32 magic)
{
	__le32 *m = memremap(pa, 4, MEMREMAP_WC);

	if (!m)
		return;
	WRITE_ONCE(*m, cpu_to_le32(magic));
	wmb();	/* the magic out before the unmap */
	memunmap(m);
}

/* ---- the rings: pulled from ath11k, written before each arm ---- */

static void tbl_write_handoff(struct nss_wifi *nw, int slot, const struct ath11k_nss_rings *r)
{
	struct nss_handoff *h = memremap(TBL_PA(NSS_RGN_HANDOFF_OFF) + slot * NSS_HANDOFF_SLOT,
					 sizeof(*h), MEMREMAP_WC);
	u32 relay = TBL_PA(NSS_RELAY_OFF) + slot * NSS_RELAY_SLOT;
	u32 j;

	if (!h)
		return;
	h->magic = 0;
	wmb();	/* invalid before the contents change */
	h->n_reo = cpu_to_le32(r->n_reo);
	h->n_refill = cpu_to_le32(r->n_refill);
	h->relay_pa = cpu_to_le32(relay);
	for (j = 0; j < r->n_reo && j < NSS_HANDOFF_REO_MAX; j++) {
		struct nss_handoff_reo_ring *e = &h->reo[j];

		e->base = cpu_to_le32(r->reo[j].base);
		e->relay_hp_pa = cpu_to_le32(relay + NSS_RELAY_HP_OFF + j * 4u);
		e->nent = cpu_to_le32(r->reo[j].nent);
		e->ring_id = cpu_to_le32(r->reo[j].ring_id);
		h->reo_hw_hp_pa[j] = cpu_to_le32(r->reo[j].hp_pa);
	}
	for (j = 0; j < r->n_refill && j < NSS_HANDOFF_REFILL_MAX; j++) {
		struct nss_handoff_refill_ring *e = &h->refill[j];
		const struct ath11k_nss_ring *f = &r->refill[j];

		e->base = cpu_to_le32(f->base);
		e->hp_pa = cpu_to_le32(f->hp_pa);
		e->tp_pa = cpu_to_le32(f->tp_pa);
		e->rsize = cpu_to_le32(f->nent * f->esize);	/* words */
		e->ring_id = cpu_to_le32(f->ring_id);
		e->rbm = cpu_to_le32(f->rbm);
		e->mac_id = cpu_to_le32(j);
		e->cur_hp = cpu_to_le32(f->hp);
	}
	h->rx_desc_sz = cpu_to_le32(r->rx_desc_sz);
	h->l3pad_off = cpu_to_le32(r->l3pad_off);
	h->l3pad_mask = cpu_to_le32(r->l3pad_mask);
	h->msdulen_off = cpu_to_le32(r->msdulen_off);
	h->msdulen_mask = cpu_to_le32(r->msdulen_mask);
	h->decap_off = cpu_to_le32(r->decap_off);
	h->decap_mask = cpu_to_le32(r->decap_mask);
	wmb();	/* the contents before the magic that validates them */
	h->magic = cpu_to_le32(NSS_HANDOFF_MAGIC);
	wmb();	/* the magic out before the unmap */
	memunmap(h);
}

static void tbl_write_txgeom(struct nss_wifi *nw, int slot, const struct ath11k_nss_rings *r)
{
	struct nss_txgeom *t = memremap(TBL_PA(NSS_TXGEOM_OFF) + slot * NSS_TXGEOM_SLOT,
					sizeof(*t), MEMREMAP_WC);
	u32 i;

	if (!t)
		return;
	t->magic = 0;
	wmb();	/* invalid before the contents change */
	t->n_tcl = cpu_to_le32(r->n_tcl);
	t->n_wbm = cpu_to_le32(r->n_tcl);
	t->mem_phys = cpu_to_le32(r->mem_phys);
	t->of_phandle = cpu_to_le32(r->of_node ? r->of_node->phandle : 0);
	for (i = 0; i < r->n_tcl && i < NSS_TXGEOM_RINGS_MAX; i++) {
		struct nss_txgeom_tcl *e = &t->tcl[i];
		struct nss_txgeom_wbm *w = &t->wbm[i];

		e->base = cpu_to_le32(r->tcl[i].base);
		e->tp_pa = cpu_to_le32(r->tcl[i].tp_pa);
		e->nent = cpu_to_le32(r->tcl[i].nent);
		e->esize = cpu_to_le32(r->tcl[i].esize);
		e->ring_id = cpu_to_le32(r->tcl[i].ring_id);
		e->rbm = cpu_to_le32(r->tcl[i].rbm);
		e->hp_mmio = cpu_to_le32(r->tcl[i].hp_pa);
		e->_rsv = 0;
		w->base = cpu_to_le32(r->wbm[i].base);
		w->hp_pa = cpu_to_le32(r->wbm[i].hp_pa);
		w->nent = cpu_to_le32(r->wbm[i].nent);
		w->esize = cpu_to_le32(r->wbm[i].esize);
		w->ring_id = cpu_to_le32(r->wbm[i].ring_id);
		w->tp_mmio = cpu_to_le32(r->wbm[i].tp_pa);
		w->_rsv[0] = 0;
		w->_rsv[1] = 0;
	}
	wmb();	/* the contents before the magic that validates them */
	t->magic = cpu_to_le32(NSS_TXGEOM_MAGIC);
	wmb();	/* the magic out before the unmap */
	memunmap(t);
}

/* every device ath11k has a slot for: its rings into the handoff and TXGEOM tables */
void nss_tables_publish_rings(struct nss_wifi *nw)
{
	struct ath11k_nss_rings r;
	int slot;

	for (slot = 0; slot < (int)NSS_HANDOFF_DEVS; slot++) {
		if (ath11k_nss_rings_get(slot, &r))
			continue;
		/* the firmware re-posts by the table entry for a cookie: every buffer id ath11k
		 * can hand out needs one, or a high cookie falls back to the reaped word
		 */
		if (r.max_buf_id >= NSS_BUFTAB_IDS)
			pr_err("nss-wifi: dev %d hands out buffer ids up to %u, the buffer table holds %u\n",
			       slot, r.max_buf_id, NSS_BUFTAB_IDS);
		tbl_write_handoff(nw, slot, &r);
		tbl_write_txgeom(nw, slot, &r);
	}
}

/* ---- 4-address stations: the hosts behind them, after ath11k's peers ---- */

static const struct nss_wds_ctx *tbl_wds_ctx_of(struct nss_wifi *nw, int slot, int ifindex)
{
	u32 k;

	for (k = 0; ifindex > 0 && k < NSS_WDS_CTX; k++)
		if (nw->tbl.wds[slot][k].ifindex == ifindex)
			return &nw->tbl.wds[slot][k];
	return NULL;
}

/*
 * Write the hosts behind @slot's stations after ath11k's peers, mapped to their station's
 * context, and the count that covers them. Under peer_lock, the table's magic cleared.
 */
static void tbl_wds_tail(struct nss_wifi *nw, int slot)
{
	struct nss_peer_tbl *t = nw->tbl.peer_tbl[slot];
	u32 n = nw->tbl.peer_n[slot], i;

	for (i = 0; i < NSS_WDS_HOSTS; i++) {
		struct nss_wds_host *h = &nw->tbl.wds_host[i];
		const struct nss_wds_ctx *x;
		const u8 *a = h->mac;

		if (h->slot == slot)
			h->slot = -1;
		x = h->ifindex ? tbl_wds_ctx_of(nw, slot, h->ifindex) : NULL;
		if (!x)
			continue;
		if (n >= NSS_PEER_MAX) {
			pr_warn_ratelimited("nss-wifi: dev %d peer table full -- host %pM behind a 4-address station gets no offloaded downlink\n",
					    slot, a);
			continue;
		}
		t->e[n].lo = cpu_to_le32(a[0] | a[1] << 8 | a[2] << 16 | (u32)a[3] << 24);
		t->e[n].hi = cpu_to_le32(a[4] | a[5] << 8 | (u32)x->key << NSS_PEER_W1_VDEV_SH |
					 (u32)x->pdev << NSS_PEER_W1_PDEV_SH);
		n++;
		h->slot = slot;
	}
	t->count = cpu_to_le32(n);
}

/* The tail changed: rewrite it, unless ath11k is republishing (its peers_end writes it).
 * Under peer_lock. A table ath11k never published waits for its first peers_end too. */
static void tbl_wds_republish(struct nss_wifi *nw, int slot)
{
	struct nss_peer_tbl *t = nw->tbl.peer_tbl[slot];
	u32 gen;

	if (!t || nw->tbl.peer_busy[slot] || le32_to_cpu(t->magic) != NSS_PEER_MAGIC)
		return;
	gen = le32_to_cpu(t->gen);
	t->magic = 0;			/* the firmware keeps its cache while this is cleared */
	t->gen = cpu_to_le32(gen + 1);	/* and flushes it on the new generation */
	wmb();
	tbl_wds_tail(nw, slot);
	wmb();	/* the entries before the magic that validates them */
	t->magic = cpu_to_le32(NSS_PEER_MAGIC);
	wmb();
}

/* A station's context came up (@ifindex its AP_VLAN) or went (@ifindex 0); vdev_up/down. */
static void tbl_wds_ctx_set(struct nss_wifi *nw, int slot, u32 key, int ifindex, u32 pdev)
{
	struct nss_wds_ctx *x = NULL;
	unsigned long flags;
	u32 k, i;

	spin_lock_irqsave(&nw->tbl.peer_lock, flags);
	for (k = 0; k < NSS_WDS_CTX; k++) {
		struct nss_wds_ctx *e = &nw->tbl.wds[slot][k];

		if (e->ifindex && e->key == key) {
			x = e;
			break;
		}
		if (!e->ifindex && !x)
			x = e;
	}
	if (x && x->ifindex && x->ifindex != ifindex) {
		/* the hosts of the AP_VLAN it had: re-asked by qca_ppe, as the steer is rebuilt */
		for (i = 0; i < NSS_WDS_HOSTS; i++)
			if (nw->tbl.wds_host[i].ifindex == x->ifindex)
				nw->tbl.wds_host[i].ifindex = 0;
	}
	if (x && (ifindex || x->ifindex)) {
		x->ifindex = ifindex;
		x->key = key;
		x->pdev = pdev;
		tbl_wds_republish(nw, slot);
	}
	spin_unlock_irqrestore(&nw->tbl.peer_lock, flags);
	if (ifindex)
		qca_ppe_nss_remap();	/* the clients qca_ppe could not steer to it until now */
}

/* debugfs status: each device's station contexts and the hosts behind them (written / known) */
void nss_tables_wds_show(struct nss_wifi *nw, struct seq_file *m)
{
	unsigned long flags;
	u32 k, i, known = 0, wr[NSS_HANDOFF_DEVS] = { 0 };
	int slot;

	spin_lock_irqsave(&nw->tbl.peer_lock, flags);
	for (i = 0; i < NSS_WDS_HOSTS; i++) {
		const struct nss_wds_host *h = &nw->tbl.wds_host[i];

		if (!h->ifindex)
			continue;
		known++;
		if (h->slot >= 0 && h->slot < (int)NSS_HANDOFF_DEVS)
			wr[h->slot]++;
	}
	seq_printf(m, "wds      hosts=%u/%u", known, NSS_WDS_HOSTS);
	for (slot = 0; slot < (int)NSS_HANDOFF_DEVS; slot++) {
		seq_printf(m, " [%d] written=%u ctx=", slot, wr[slot]);
		for (k = 0; k < NSS_WDS_CTX; k++)
			if (nw->tbl.wds[slot][k].ifindex)
				seq_printf(m, "%#x:%d,", nw->tbl.wds[slot][k].key,
					   nw->tbl.wds[slot][k].ifindex);
	}
	spin_unlock_irqrestore(&nw->tbl.peer_lock, flags);
	seq_puts(m, "\n");
}

/* debugfs buftab: the buffer table's named ids per logical pdev -- every refill buffer ath11k has
 * an id for (its idr), wherever the buffer is; a taken one reads NSS_BUFTAB_HOST_OWNED and is not
 * counted. A count near NSS_REFILL_BUFID_MAX with a ring of 4096 means ids held by buffers nobody
 * posts or returns */
void nss_tables_buftab_show(struct nss_wifi *nw, struct seq_file *m)
{
	/* the named ids by the firmware's claim on them: 0 = not in its ring or queue, 1-3 = posted
	 * (egress recycle, exception return, error return), 4 = excepted to the host; the rest is
	 * the host's own (pool, a take in progress) or nobody's */
	u8 __iomem *refg;
	u32 lp, id;

	if (!nw->tbl.buftab)
		return;
	refg = ioremap(TBL_PA(NSS_RGN_REFG_OFF + NSS_REFG_OUT_OFF), NSS_BUFTAB_PDEVS * NSS_BUFTAB_IDS);
	for (lp = 0; lp < NSS_BUFTAB_PDEVS; lp++) {
		u32 n = 0, ho = 0, st[6] = { 0 };

		for (id = 0; id < NSS_BUFTAB_IDS; id++) {
			u32 w = readl(nw->tbl.buftab + (lp * NSS_BUFTAB_IDS + id) * 4u);
			u8 o;

			if (w == NSS_BUFTAB_HOST_OWNED) {
				ho++;
				continue;
			}
			if (!w)
				continue;
			n++;
			if (refg) {
				o = readb(refg + lp * NSS_BUFTAB_IDS + id);
				st[o < 5 ? o : 5]++;
			}
		}
		seq_printf(m, "buftab lp%u=%u(taken %u)", lp, n, ho);
		if (refg)
			seq_printf(m, " claim none=%u egress=%u exc=%u rbr=%u host=%u other=%u",
				   st[0], st[1], st[2], st[3], st[4], st[5]);
		seq_puts(m, "\n");
	}
	if (refg)
		iounmap(refg);
}

/*
 * qca_ppe asks for the lane of client @mac of the AP_VLAN @ifindex, a station's context in
 * @slot: the client is a host behind the station. Add it to the peer table if it is not there,
 * and answer whether it is: a steer the firmware cannot address loses every frame.
 */
bool nss_tables_wds_reachable(struct nss_wifi *nw, int slot, int ifindex, const u8 *mac)
{
	struct nss_wds_host *h = NULL, *free = NULL;
	unsigned long flags;
	bool ok = false;
	u32 i;

	if (slot < 0 || slot >= (int)NSS_HANDOFF_DEVS || !mac || !is_unicast_ether_addr(mac))
		return false;
	spin_lock_irqsave(&nw->tbl.peer_lock, flags);
	for (i = 0; i < NSS_WDS_HOSTS; i++) {
		struct nss_wds_host *e = &nw->tbl.wds_host[i];

		if (e->ifindex && ether_addr_equal(e->mac, mac)) {
			h = e;
			break;
		}
		if (!e->ifindex && !free)
			free = e;
	}
	if (h && h->ifindex != ifindex) {
		h->ifindex = ifindex;		/* moved to another station */
		h->slot = -1;
	} else if (!h && free) {
		h = free;
		ether_addr_copy(h->mac, mac);
		h->ifindex = ifindex;
		h->slot = -1;
	}
	if (h && h->slot != slot) {
		for (i = 0; i < NSS_HANDOFF_DEVS; i++)
			tbl_wds_republish(nw, i);	/* out of another device's tail, into this one */
	}
	ok = h && h->slot == slot;
	spin_unlock_irqrestore(&nw->tbl.peer_lock, flags);
	return ok;
}

/*
 * The bridge forgot a host behind a station, or learned it on another port: out of the tail.
 * The switchdev fdb notifier runs atomic.
 */
static int tbl_fdb_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	struct nss_wifi *nw = container_of(nb, struct nss_wifi, tbl.fdb_nb);
	struct switchdev_notifier_fdb_info *fdb;
	struct net_device *dev;
	unsigned long flags;
	bool gone = false;
	u32 i;

	if (event != SWITCHDEV_FDB_ADD_TO_DEVICE && event != SWITCHDEV_FDB_DEL_TO_DEVICE)
		return NOTIFY_DONE;
	fdb = container_of(ptr, struct switchdev_notifier_fdb_info, info);
	dev = switchdev_notifier_info_to_dev(ptr);
	if (fdb->is_local || !is_unicast_ether_addr(fdb->addr))
		return NOTIFY_DONE;
	spin_lock_irqsave(&nw->tbl.peer_lock, flags);
	for (i = 0; i < NSS_WDS_HOSTS; i++) {
		struct nss_wds_host *h = &nw->tbl.wds_host[i];

		if (!h->ifindex || !ether_addr_equal(h->mac, fdb->addr))
			continue;
		if ((event == SWITCHDEV_FDB_DEL_TO_DEVICE) == (h->ifindex == dev->ifindex)) {
			h->ifindex = 0;		/* deleted there, or added somewhere else */
			gone = h->slot >= 0;
		}
		break;
	}
	for (i = 0; gone && i < NSS_HANDOFF_DEVS; i++)
		tbl_wds_republish(nw, i);
	spin_unlock_irqrestore(&nw->tbl.peer_lock, flags);
	return NOTIFY_DONE;
}

/* ---- vdevs and peers: pushed by ath11k ---- */

static void tbl_vdev_up(void *priv, int slot, const struct ath11k_nss_vdev *v)
{
	struct nss_wifi *nw = priv;
	struct nss_tdev *t;
	struct nss_tdev_entry *e;
	u32 n, k, gen;
	int idx = -1;

	if (slot < 0 || slot >= (int)NSS_HANDOFF_DEVS)
		return;
	mutex_lock(&nw->tbl.tdev_lock);
	t = memremap(TBL_PA(NSS_VDEV_OFF) + slot * NSS_VDEV_SLOT, sizeof(*t), MEMREMAP_WC);
	if (!t) {
		mutex_unlock(&nw->tbl.tdev_lock);
		return;
	}
	n = le32_to_cpu(t->magic) == NSS_VDEV_MAGIC ? le32_to_cpu(t->count) : 0;
	if (le32_to_cpu(t->magic) != NSS_VDEV_MAGIC)
		t->gen = 0;	/* the seqlock starts even */
	for (k = 0; k < n && k < NSS_VDEV_MAX; k++) {
		u32 info0 = le32_to_cpu(t->e[k].info0);

		if ((info0 >> NSS_TDEV_INFO0_VDEV_SH) == v->vdev_id &&
		    ((info0 >> NSS_TDEV_INFO0_DEV_SH) & 0xff) == (u32)slot) {
			idx = k;	/* update in place */
			break;
		}
	}
	/* full: a retired entry (vdev_down) takes it, under the seqlock like any rewrite */
	for (k = 0; idx < 0 && n >= NSS_VDEV_MAX && k < NSS_VDEV_MAX; k++)
		if (!(le32_to_cpu(t->e[k].info0) & NSS_TDEV_INFO0_VALID))
			idx = k;
	/* still full: an interface outranks a 4-address station's context, whose hosts then
	 * fall back to the host path (their entries go first, so no frame for one is sent
	 * with the interface's context)
	 */
	for (k = 0; idx < 0 && n >= NSS_VDEV_MAX && k < NSS_VDEV_MAX &&
		    v->vdev_type != ATH11K_NSS_VDEV_TYPE_WDS; k++) {
		u32 key = le32_to_cpu(t->e[k].vdev_id);

		if (((le32_to_cpu(t->e[k].lmac) >> 16) & 0xff) != ATH11K_NSS_VDEV_TYPE_WDS)
			continue;
		tbl_wds_ctx_set(nw, slot, key, 0, 0);
		pr_info("nss-wifi: dev %d: TX context table full -- vdev %u takes 4-address station context %#x\n",
			slot, v->vdev_id, key);
		idx = k;
	}
	if (idx < 0) {
		if (n >= NSS_VDEV_MAX) {
			memunmap(t);
			mutex_unlock(&nw->tbl.tdev_lock);
			pr_warn("nss-wifi: dev %d: TX context table full (%u vdevs) -- vdev %u not offloaded\n",
				slot, NSS_VDEV_MAX, v->vdev_id);
			return;
		}
		idx = n++;
	}
	gen = le32_to_cpu(t->gen);
	t->gen = cpu_to_le32(gen + 1);		/* odd: being written */
	wmb();
	e = &t->e[idx];
	e->info0 = cpu_to_le32(NSS_TDEV_INFO0_VALID | ((u32)slot << NSS_TDEV_INFO0_DEV_SH) |
			       (v->vdev_id << NSS_TDEV_INFO0_VDEV_SH));
	e->tcl_metadata = cpu_to_le32(v->tcl_metadata);
	e->search = cpu_to_le32(v->search_type | (v->addr_search_flags << 8) | (v->encap_type << 16));
	e->ast = cpu_to_le32(v->ast_hash | (v->ast_idx << 16));
	e->lmac = cpu_to_le32(v->lmac_id | (v->pdev_idx << 8) | (v->vdev_type << 16));
	e->vdev_id = cpu_to_le32(v->vdev_id);
	e->ifindex = cpu_to_le32(v->ifindex > 0 ? (u32)v->ifindex : 0);
	e->_rsv = 0;
	wmb();	/* the entry before the count that exposes it */
	t->count = cpu_to_le32(n);
	t->magic = cpu_to_le32(NSS_VDEV_MAGIC);
	wmb();	/* the table before the even gen that says it is stable */
	t->gen = cpu_to_le32(gen + 2);		/* even: done */
	wmb();
	memunmap(t);
	mutex_unlock(&nw->tbl.tdev_lock);
	pr_info("nss-wifi: TX handoff: dev %d vdev %u ctx tcl_meta=0x%x ast=%u/%u search=%u/%u lmac=%u\n",
		slot, v->vdev_id, v->tcl_metadata, v->ast_hash, v->ast_idx, v->search_type,
		v->addr_search_flags, v->lmac_id);
	if (v->vdev_type == ATH11K_NSS_VDEV_TYPE_WDS) {
		tbl_wds_ctx_set(nw, slot, v->vdev_id, v->ifindex, v->pdev_idx);
		return;
	}
	nss_wifi_lane_event(nw);	/* a lane's radio may be able to join the offload now */
}

/*
 * The vdev is gone: its entry stays in the table (the count never shrinks, so a concurrent
 * reader's index stays meaningful) but loses VALID, under the same seqlock, so the firmware
 * neither picks its context for a frame nor counts it as one of the radio's APs. The next
 * vdev_up with the same id takes the entry back.
 */
static void tbl_vdev_down(void *priv, int slot, u32 vdev_id)
{
	struct nss_wifi *nw = priv;
	struct nss_tdev *t;
	u32 n, k, gen;

	if (slot < 0 || slot >= (int)NSS_HANDOFF_DEVS)
		return;
	mutex_lock(&nw->tbl.tdev_lock);
	t = memremap(TBL_PA(NSS_VDEV_OFF) + slot * NSS_VDEV_SLOT, sizeof(*t), MEMREMAP_WC);
	if (!t) {
		mutex_unlock(&nw->tbl.tdev_lock);
		return;
	}
	n = le32_to_cpu(t->magic) == NSS_VDEV_MAGIC ?
	    min_t(u32, le32_to_cpu(t->count), NSS_VDEV_MAX) : 0;
	for (k = 0; k < n; k++) {
		u32 info0 = le32_to_cpu(t->e[k].info0);

		if (!(info0 & NSS_TDEV_INFO0_VALID) ||
		    (info0 >> NSS_TDEV_INFO0_VDEV_SH) != vdev_id ||
		    ((info0 >> NSS_TDEV_INFO0_DEV_SH) & 0xff) != (u32)slot)
			continue;
		gen = le32_to_cpu(t->gen);
		t->gen = cpu_to_le32(gen + 1);		/* odd: being written */
		wmb();	/* the odd gen out before the entry changes */
		t->e[k].info0 = cpu_to_le32(info0 & ~NSS_TDEV_INFO0_VALID);
		wmb();	/* the entry before the even gen that says the table is stable */
		t->gen = cpu_to_le32(gen + 2);
		wmb();
		pr_info("nss-wifi: TX handoff: dev %d vdev %u ctx retired\n", slot, vdev_id);
		break;
	}
	memunmap(t);
	mutex_unlock(&nw->tbl.tdev_lock);
	if (vdev_id >= ATH11K_NSS_WDS_KEY)
		tbl_wds_ctx_set(nw, slot, vdev_id, 0, 0);
}

static void tbl_peers_begin(void *priv, int slot)
{
	struct nss_wifi *nw = priv;
	struct nss_peer_tbl *t = slot >= 0 && slot < (int)NSS_HANDOFF_DEVS ?
				 nw->tbl.peer_tbl[slot] : NULL;
	u32 gen;

	unsigned long flags;

	if (!t)
		return;
	spin_lock_irqsave(&nw->tbl.peer_lock, flags);
	nw->tbl.peer_busy[slot] = true;	/* the WDS tail waits for peers_end */
	gen = le32_to_cpu(t->magic) == NSS_PEER_MAGIC ? le32_to_cpu(t->gen) : 0;
	t->magic = 0;			/* invalid while rewritten */
	t->gen = cpu_to_le32(gen + 1);
	wmb();				/* the clear lands before any entry changes */
	nw->tbl.peer_n[slot] = 0;
	spin_unlock_irqrestore(&nw->tbl.peer_lock, flags);
}

static void tbl_peer(void *priv, int slot, const u8 *addr, u8 vdev_id, u8 pdev_idx)
{
	struct nss_wifi *nw = priv;
	struct nss_peer_tbl *t = slot >= 0 && slot < (int)NSS_HANDOFF_DEVS ?
				 nw->tbl.peer_tbl[slot] : NULL;
	struct nss_peer_entry *e;

	if (!t)
		return;
	if (nw->tbl.peer_n[slot] >= NSS_PEER_MAX) {
		/* the firmware finds no entry for the rest: their downlink is not offloaded */
		pr_warn_ratelimited("nss-wifi: dev %d peer table full at %u entries -- extra stations get no offloaded downlink\n",
				    slot, NSS_PEER_MAX);
		return;
	}
	e = &t->e[nw->tbl.peer_n[slot]++];
	e->lo = cpu_to_le32(addr[0] | addr[1] << 8 | addr[2] << 16 | (u32)addr[3] << 24);
	e->hi = cpu_to_le32(addr[4] | addr[5] << 8 | (u32)vdev_id << NSS_PEER_W1_VDEV_SH |
			    (u32)pdev_idx << NSS_PEER_W1_PDEV_SH);
}

static void tbl_peers_end(void *priv, int slot)
{
	struct nss_wifi *nw = priv;
	struct nss_peer_tbl *t = slot >= 0 && slot < (int)NSS_HANDOFF_DEVS ?
				 nw->tbl.peer_tbl[slot] : NULL;

	unsigned long flags;

	if (!t)
		return;
	spin_lock_irqsave(&nw->tbl.peer_lock, flags);
	tbl_wds_tail(nw, slot);		/* the hosts behind 4-address stations, and the count */
	t->_rsv = 0;
	wmb();	/* the list before the magic that validates it */
	t->magic = cpu_to_le32(NSS_PEER_MAGIC);
	wmb();	/* the magic out now: peers are written under ath11k's lock */
	nw->tbl.peer_busy[slot] = false;
	spin_unlock_irqrestore(&nw->tbl.peer_lock, flags);
}

/* the device went away: its rings and peers are no longer valid */
static void tbl_device_down(void *priv, int slot)
{
	struct nss_wifi *nw = priv;

	if (slot < 0 || slot >= (int)NSS_HANDOFF_DEVS)
		return;
	nss_own_device_down(nw, slot);	/* no tick pass on the slot from here */
	nss_exc_device_down(nw, slot);	/* nor its exception NAPI */
	tbl_set_magic(TBL_PA(NSS_RGN_HANDOFF_OFF) + slot * NSS_HANDOFF_SLOT, 0);
	tbl_set_magic(TBL_PA(NSS_TXGEOM_OFF) + slot * NSS_TXGEOM_SLOT, 0);
	if (nw->tbl.peer_tbl[slot]) {
		unsigned long flags;
		u32 i;

		spin_lock_irqsave(&nw->tbl.peer_lock, flags);
		nw->tbl.peer_tbl[slot]->magic = 0;
		nw->tbl.peer_tbl[slot]->count = 0;
		wmb();	/* the table invalid before the slot is reused */
		memset(nw->tbl.wds[slot], 0, sizeof(nw->tbl.wds[slot]));
		for (i = 0; i < NSS_WDS_HOSTS; i++)
			if (nw->tbl.wds_host[i].slot == slot)
				nw->tbl.wds_host[i].slot = -1;
		spin_unlock_irqrestore(&nw->tbl.peer_lock, flags);
	}
}

/* ---- the buffer table: one word per (logical pdev = slot * 2 + mac, buf_id) ---- */

static void __iomem *buftab_word(struct nss_wifi *nw, int slot, int mac, u32 buf_id)
{
	u32 lp = (u32)slot * 2u + (u32)mac;

	if (!nw->tbl.buftab || slot < 0 || mac < 0 || mac > 1 || lp >= NSS_BUFTAB_PDEVS ||
	    !buf_id || buf_id >= NSS_BUFTAB_IDS)
		return NULL;
	return nw->tbl.buftab + (lp * NSS_BUFTAB_IDS + buf_id) * 4u;
}

static void tbl_rx_buf(void *priv, int slot, int mac, u32 buf_id, u32 paddr)
{
	struct nss_wifi *nw = priv;
	void __iomem *w = buftab_word(nw, slot, mac, buf_id);

	/* relaxed: the ring head's writel that exposes the buffer orders this word before it */
	if (w)
		writel_relaxed(paddr, w);
}

/* the host took it back: the firmware must not re-post it (a sentinel, never an address) */
static void tbl_rx_buf_gone(void *priv, int slot, int mac, u32 buf_id)
{
	struct nss_wifi *nw = priv;
	void __iomem *w = buftab_word(nw, slot, mac, buf_id);

	if (w)
		writel_relaxed(NSS_BUFTAB_HOST_OWNED, w);	/* ordered by the consume publish */
}

/*
 * An RX-error return proved that buf_id holds the buffer at paddr (the error descriptor named
 * it and ath11k's idr holds exactly that address). The firmware re-posts by this table, so a
 * stale word for the id is corrected before the hand-over; true when one was.
 */
bool nss_tables_rx_buf_fix(struct nss_wifi *nw, int slot, int mac, u32 buf_id, u32 paddr)
{
	void __iomem *w = buftab_word(nw, slot, mac, buf_id);

	if (!w || readl(w) == paddr)
		return false;
	writel(paddr, w);
	return true;
}

/* empty: a stale entry would be re-posted unchecked, an absent one falls back safely */
static void tbl_rx_bufs_reset(struct nss_wifi *nw)
{
	if (nw->tbl.buftab)
		memset_io(nw->tbl.buftab, 0, BUFTAB_SZ);
}

void nss_tables_reset_buffers(struct nss_wifi *nw)
{
	tbl_rx_bufs_reset(nw);
}

static const struct ath11k_nss_ops nss_tables_ops = {
	.serves		= nss_wifi_serves,
	.vdev_up	= tbl_vdev_up,
	.vdev_down	= tbl_vdev_down,
	.peers_begin	= tbl_peers_begin,
	.peer		= tbl_peer,
	.peers_end	= tbl_peers_end,
	.device_down	= tbl_device_down,
	.rx_buf		= tbl_rx_buf,
	.rx_buf_gone	= tbl_rx_buf_gone,
	.rx_owned	= nss_own_rx_owned,
	.device_teardown = nss_own_device_teardown,
	.exc_drain	= nss_exc_drain,
	.rx_return	= nss_exc_rx_return,
	.fastpath	= nss_exc_fastpath,
	.fw_reaps	= nss_exc_fw_reaps,
};

/* Clear the previous boot's tables, map the peer tables and take ath11k's events (it replays
 * the current vdevs and peers).
 */
int nss_tables_init(struct nss_wifi *nw, phys_addr_t base)
{
	int slot, rc;

	nw->tbl.tbl_base = (u32)base;
	rc = nss_exc_init(nw, base);	/* before the ops: ath11k may call them at once */
	if (rc)
		return rc;
	tbl_zero(nw, NSS_RGN_HANDOFF_OFF, NSS_HANDOFF_SLOT);
	tbl_zero(nw, NSS_TXGEOM_OFF, NSS_TXGEOM_SLOT);
	tbl_zero(nw, NSS_VDEV_OFF, NSS_VDEV_SLOT);
	tbl_zero(nw, NSS_PEER_OFF, NSS_PEER_SLOT);
	nw->tbl.buftab = ioremap(TBL_PA(NSS_RGN_BUFTAB_OFF), BUFTAB_SZ);
	if (!nw->tbl.buftab) {
		rc = -ENOMEM;
		goto unmap;
	}
	tbl_rx_bufs_reset(nw);
	for (slot = 0; slot < (int)NSS_HANDOFF_DEVS; slot++) {
		nw->tbl.peer_tbl[slot] = memremap(TBL_PA(NSS_PEER_OFF) + slot * NSS_PEER_SLOT,
					  NSS_PEER_SLOT, MEMREMAP_WC);
		if (!nw->tbl.peer_tbl[slot]) {
			rc = -ENOMEM;
			goto unmap;
		}
	}
	nw->tbl.fdb_nb.notifier_call = tbl_fdb_event;
	rc = register_switchdev_notifier(&nw->tbl.fdb_nb);
	if (rc)
		goto unmap;
	rc = ath11k_nss_register(&nss_tables_ops, nw);
	if (rc) {
		unregister_switchdev_notifier(&nw->tbl.fdb_nb);
		goto unmap;
	}
	nss_tables_publish_rings(nw);
	return 0;

unmap:
	nss_tables_exit_maps(nw);
	nss_exc_exit(nw);
	return rc;
}

void nss_tables_exit_maps(struct nss_wifi *nw)
{
	int slot;

	if (nw->tbl.buftab)
		iounmap(nw->tbl.buftab);
	nw->tbl.buftab = NULL;

	for (slot = 0; slot < (int)NSS_HANDOFF_DEVS; slot++) {
		if (nw->tbl.peer_tbl[slot])
			memunmap(nw->tbl.peer_tbl[slot]);
		nw->tbl.peer_tbl[slot] = NULL;
	}
}

void nss_tables_exit(struct nss_wifi *nw)
{
	nss_exc_pool_flush(nw, -1);	/* the made buffers back while ath11k still names them */
	ath11k_nss_unregister();	/* no ath11k call is running into us after this */
	unregister_switchdev_notifier(&nw->tbl.fdb_nb);
	nss_tables_exit_maps(nw);
	nss_exc_exit(nw);
}

/* the instance's table state, at its allocation */
void nss_tables_setup(struct nss_wifi *nw)
{
	u32 i;

	mutex_init(&nw->tbl.tdev_lock);
	spin_lock_init(&nw->tbl.peer_lock);
	for (i = 0; i < NSS_WDS_HOSTS; i++)
		nw->tbl.wds_host[i].slot = -1;
}
