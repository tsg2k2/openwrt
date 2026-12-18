// SPDX-License-Identifier: GPL-2.0
/*
 * Read-only NSS Wi-Fi debug probes that need no armed lane and touch no mailbox state:
 *   ppestat=<ms>  the PPE loss probe (per-queue QM counters + HPPE drop-code table)
 *   rdpa=<pa>     raw physical dump at load;  dumppa=<pa>  the same, writable while armed
 *   canary=<MB> / canaryscan=1   the stray-write canary
 *   /proc/nss_diag   the DIAG-build breadcrumb rows (a DIAG image only)
 * A debugging aid in its own module, nss-diag.ko, never loaded in production.
 */
#include <linux/vmalloc.h>
#include <linux/mm.h>		/* vmalloc_to_pfn */
#include <linux/module.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/ktime.h>
#include <linux/jiffies.h>
#include <linux/seq_file.h>
#include <linux/regmap.h>
#include "ppe_dropcode.h"
#include <linux/soc/qcom/nss_abi.h>
#include <linux/proc_fs.h>

/*
 * The PPE belongs to the in-kernel qca_ppe driver: the probes read it through that driver's
 * regmap and register map, the same addresses and field masks its debugfs uses.
 */
#include "qca_ppe.h"

/* Every PPE counter entry: a 32-bit packet count then a 40-bit byte count. */
#define PPE_CNT_WORDS		3

static struct regmap *ppe_rm(void)
{
	struct regmap *rm = qca_ppe_regmap_get();

	if (!rm)
		pr_err("ppestat: the PPE driver has not probed -- no PPE register access\n");

	return rm;
}


/*
 * HPPE DROP_CPU_CNT_TBL: the per-drop-code counter that tells where in the PPE pipeline a frame
 * died. 1280 entries, word0 = pkt_cnt. Index 0..255 = CPU/redirect codes (ppe_cpucode[]); 256.. =
 * drop codes laid out as [256 + dropcode * 8 + src_port] (ppe_dropcode[], 8 ports each). The
 * geometry is the PPE driver's.
 */
#define PPE_DROP_CNT_NUM	PPE_DROP_CPU_ENTRIES
#define PPE_CPU_CODE_MAX	PPE_CPU_CODE_ENTRIES

/* ---- HPPE drop-code counters: WHERE in the PPE pipeline a frame died ---- */

/*
 * CPU-code index -> ppe_cpucode[] name: qca-ssdk's non-contiguous HPPE mapping
 * (adpt_hppe_debug_cpu_code_counter_get); APPE-only ranges omitted.
 */
static const char *ppe_cpucode_name(u32 i)
{
	u32 j;

	if (i <= 70u)
		j = i;
	else if (i >= 79u && i <= 92u)
		j = i - 8u;
	else if (i >= 97u && i <= 102u)
		j = i - 12u;
	else if (i >= 107u && i <= 110u)
		j = i - 16u;
	else if (i >= 113u && i <= 127u)
		j = i - 18u;
	else if (i >= 136u && i <= 143u)
		j = i - 26u;
	else if (i >= 148u && i <= 174u)
		j = i - 30u;
	else if (i >= 178u && i <= 180u)
		j = i - 33u;
	else if (i >= 254u && i <= 255u)
		j = i - 106u;
	else
		return "Reserved";

	return j < ARRAY_SIZE(ppe_cpucode) ? ppe_cpucode[j] : "Reserved";
}

/* snapshot all 1280 pkt_cnts into snap[] (caller allocs PPE_DROP_CNT_NUM u32s) */
static void ppe_dropcnt_snap(struct regmap *rm, u32 *snap)
{
	u32 i;

	for (i = 0; i < PPE_DROP_CNT_NUM; i++)
		if (regmap_read(rm, PPE_DROP_CPU_CNT_TBL(i), &snap[i]))
			snap[i] = 0;
}

/*
 * print every code whose pkt_cnt changed between before[] and after[]; if before
 * is NULL, print every nonzero (absolute) entry (the read-only baseline dump)
 */
static void ppe_dropcnt_report(const u32 *before, const u32 *after, const char *tag)
{
	u32 i, shown = 0;

	for (i = 0; i < PPE_DROP_CNT_NUM; i++) {
		u32 d = before ? after[i] - before[i] : after[i];

		if (!d)
			continue;
		shown++;
		if (i < PPE_CPU_CODE_MAX) {
			pr_info("%s: cpucode %3u  +%-10u %s\n",
				tag, i, d, ppe_cpucode_name(i));
		} else {
			u32 code = (i - PPE_CPU_CODE_MAX) / 8u;
			u32 port = (i - PPE_CPU_CODE_MAX) % 8u;

			pr_info("%s: dropcode %3u port %u  +%-10u %s\n",
				tag, code, port, d,
				code < ARRAY_SIZE(ppe_dropcode) ? ppe_dropcode[code] : "Reserved");
		}
	}
	if (!shown)
		pr_info("%s: no PPE cpu-code or drop-code moved\n", tag);
}

/*
 * rdpa: an ARM-side raw physical read at load. For a word the fw reads as frozen (a REO HP
 * shadow, say): if the ARM sees it advance, the fw is not seeing the device's DMA writes; if the
 * ARM sees it frozen too, the address is wrong or a snapshot.
 */
static unsigned int rdpa;
module_param(rdpa, uint, 0444);
MODULE_PARM_DESC(rdpa, "ARM-coherent raw phys read: ioremap rdpa, dump 8 words x6 over ~4s. 0=off.");

/*
 * ppestat: where the downlink is lost before the NSS lane. A lane that reaps less than is
 * offered while its own counters show no drop and an empty ring loses the rest upstream, on the
 * WAN -> PPE -> QID2RID queue -> EDMA RXDESC path, which nothing on the NSS side can see. This
 * reads that path from the PPE's side.
 *
 * Two counter families, sampled around the same window so they can be compared:
 *   - the per-queue QM counters (PPE_QUEUE_TX_CNT_TBL): tx_packets is what the queue
 *     actually DEQUEUED toward the ring, pending_buff_num is its instantaneous depth,
 *     and drop_packets[0..5] is what admission control threw away. A queue that is
 *     tail-dropping names itself here, and dequeue-pps vs the fw's reap-pps says
 *     whether the queue or the ring is the narrow part.
 *   - the HPPE cpu-code/drop-code table, which names the pipeline stage a frame died
 *     at, for losses that never reach a queue at all (ingress/forwarding).
 * Together they tell a queue tail-drop from a loss in ingress/forwarding before the steer.
 *
 * Read-only and arm-free: it touches no mailbox and no ring, so it can run against a live
 * downlink, or against a native run, the control that makes the numbers mean anything.
 */
/* queue counts from the PPE driver's header */
#define PPE_QUEUE_ID_MAX	PPE_L0_QUEUES
#define PPE_UCAST_QUEUE_MAX	PPE_L0_UCAST_QUEUES

static int ppestat;
static void rig_ppestat(unsigned int ms);

/*
 * The probe runs at load (`ppestat=<ms>`) and again on every write to the parameter
 * (`echo 5000 > /sys/module/nss_diag/parameters/ppestat`), so it samples an armed lane's delivery
 * path without reloading anything. Parameters are parsed before module init runs: ppestat_live,
 * set by init, keeps a load-time value from running twice.
 */
static bool ppestat_live;

static int ppestat_set(const char *val, const struct kernel_param *kp)
{
	int rv = param_set_int(val, kp);

	/* the store sleeps for the window, holding the module: a minute is the most it may */
	if (rv == 0 && ppestat_live && ppestat > 0)
		rig_ppestat(min_t(unsigned int, ppestat, 60000u));
	return rv;
}

static const struct kernel_param_ops ppestat_ops = {
	.set = ppestat_set,
	.get = param_get_int,
};
module_param_cb(ppestat, &ppestat_ops, &ppestat, 0644);
MODULE_PARM_DESC(ppestat, "PPE loss probe (read-only, no arm): sample the per-queue QM counters (dequeued pkts, queue depth, 6 admission-control drop reasons) AND the HPPE cpu-code/drop-code table over N ms of live traffic, then print every queue and every code that MOVED. Answers where the downlink is lost between WAN ingress and the NSS DL ring. Writable: echo <ms> to re-run it against an ARMED lane. 0=off.");

/*
 * one egress queue as the hardware keeps it: what the editor counted out of it, what it is
 * holding, and its six drop reasons
 */
struct ppe_q_stat {
	u64 tx_packets;
	u64 tx_bytes;
	u32 pending;
	u32 drop[PPE_UNI_DROP_TYPES];
};

static int ppe_q_stat_get(struct regmap *rm, u32 q, struct ppe_q_stat *st)
{
	const u32 force = PPE_UNI_DROP_TYPES - PPE_MUL_DROP_TYPES;
	u32 w[PPE_CNT_WORDS], val, t;

	memset(st, 0, sizeof(*st));

	if (regmap_bulk_read(rm, PPE_QUEUE_TX_CNT_TBL(q), w, ARRAY_SIZE(w)))
		return -EIO;
	st->tx_packets = ppe_entry_get(w, 0, 32);
	st->tx_bytes = ppe_entry_get(w, 32, 40);

	if (q < PPE_UCAST_QUEUE_MAX) {
		if (!regmap_read(rm, PPE_QM_AC_UNI_CNT(q), &val))
			st->pending = FIELD_GET(PPE_AC_UNI_PEND_CNT, val);
	} else {
		if (!regmap_read(rm, PPE_QM_AC_MUL_CNT(q - PPE_UCAST_QUEUE_MAX), &val))
			st->pending = FIELD_GET(PPE_AC_MUL_PEND_CNT, val);
	}

	for (t = 0; t < PPE_UNI_DROP_TYPES; t++) {
		u32 reg;

		if (q < PPE_UCAST_QUEUE_MAX) {
			reg = PPE_QM_UNI_DROP_CNT(q, t);
		} else {
			/*
			 * A multicast queue has only the forced drops, and its
			 * table is one block per port.
			 */
			u32 mq = q - PPE_UCAST_QUEUE_MAX, port = 0;

			if (t < force)
				continue;
			if (mq >= PPE_MUL_QUEUES_CPU) {
				mq -= PPE_MUL_QUEUES_CPU;
				port = 1 + mq / PPE_MUL_QUEUES_PORT;
				mq %= PPE_MUL_QUEUES_PORT;
			}
			reg = PPE_QM_MUL_DROP_CNT(port, mq, t - force);
		}

		if (!regmap_bulk_read(rm, reg, w, ARRAY_SIZE(w)))
			st->drop[t] = (u32)ppe_entry_get(w, 0, 32);
	}

	return 0;
}

/*
 * The queue counters only tick while EG_BRIDGE_CONFIG.queue_cnt_en is set, and nothing else
 * turns it on: unread, it returns a convincing-looking table of zeroes.
 */
static int ppe_queue_cnt_enable(struct regmap *rm, bool *was_on)
{
	u32 cfg;
	int rv;

	rv = regmap_read(rm, PPE_EG_BRIDGE_CONFIG, &cfg);
	if (rv)
		return rv;

	*was_on = cfg & PPE_EG_QUEUE_CNT_EN;
	if (*was_on)
		return 0;

	return regmap_update_bits(rm, PPE_EG_BRIDGE_CONFIG,
				  PPE_EG_QUEUE_CNT_EN, PPE_EG_QUEUE_CNT_EN);
}

/*
 * Why a queue drops: its admission-control configuration. Counters say which queue refuses
 * frames; only its AC config says why. Dumped for every queue that moved, so a saturating queue
 * and a healthy one come out of the same sample.
 *
 * The three things that decide whether an enqueue is admitted, in the order they bite:
 * whether AC is even enabled for the queue, the guaranteed (prealloc) buffers it owns
 * outright, and then the shared-pool limit -- dynamic (a ceiling plus a weight against
 * the group's free pool) or static (a fixed green/yellow/red threshold). A queue with
 * no prealloc and a low shared ceiling cannot absorb a burst no matter how fast it
 * drains, and that is exactly the shape a hard pps saturation with tail-drop takes.
 */
static void ppe_ac_dump(u32 q)
{
	struct regmap *rm = ppe_rm();
	u32 w0, w3;

	/*
	 * The per-queue entry is the unicast one; a multicast queue's admission
	 * control lives in its own table and carries no shared-pool fields.
	 */
	if (!rm || q >= PPE_UCAST_QUEUE_MAX)
		return;

	if (regmap_read(rm, PPE_QM_AC_UNI_W0(q), &w0) ||
	    regmap_read(rm, PPE_QM_AC_UNI_W3(q), &w3)) {
		pr_info("ppestat: q%-3u AC config unreadable\n", q);
		return;
	}

	/*
	 * force_en is what makes the limit bind: with it clear the ceiling is
	 * advisory and the queue overruns it, which is why a queue can look
	 * tightly configured and still not drop.  There is no per-queue
	 * prealloc in the entry - the guaranteed buffers are the group's, and
	 * ppe_ac_group_dump() prints them.
	 */
	pr_info("ppestat: q%-3u AC en=%u force_en=%u group=%u %s ceiling=%u buffers weight=%u grn_resume_off=%u\n",
		q, !!(w0 & PPE_AC_EN), !!(w0 & PPE_AC_FORCE_AC_EN),
		(u32)FIELD_GET(PPE_AC_GRP_ID, w0),
		(w0 & PPE_AC_SHARED_DYNAMIC) ? "dynamic" : "static ",
		(u32)FIELD_GET(PPE_AC_SHARED_CEILING, w0),
		(u32)FIELD_GET(PPE_AC_SHARED_WEIGHT, w0),
		(u32)FIELD_GET(PPE_AC_GRN_RESUME_OFF, w3));

	if (!regmap_read(rm, PPE_QM_AC_UNI_CNT(q), &w0))
		pr_info("ppestat: q%-3u AC holding %u buffers right now\n",
			q, (u32)FIELD_GET(PPE_AC_UNI_PEND_CNT, w0));
}

/*
 * Why a queue that is not dropping still will not go faster: a queue that settles at a fixed
 * rate with no drops and a stable backlog however much is offered is flow-controlling its
 * ingress, and the limit is how fast the scheduler dequeues it. Two settings decide that, and
 * both are readable:
 *   - the SCHEDULER entry (PPE_TM_L0/L1_FLOW_MAP: L0 = queue->flow, L1 = flow->port):
 *     which strict-priority id the queue hangs off (sp_id / c_pri / e_pri) and its DRR
 *     weight (c_drr_wt / e_drr_wt, 0-1023, byte- or packet-based). A queue on a low SP
 *     priority or a small DRR weight is serviced less often no matter how much it holds --
 *     the shape of a hard pps plateau with an idle-but-nonempty queue.
 *   - a per-queue shaper (PPE_TM_L0_SHP_CFG): a cir/eir rate limit caps the queue directly.
 *     Nothing programs one, which is worth printing rather than assuming.
 * Both are read for every queue that moved.
 */
static void ppe_sched_dump(u32 q)
{
	struct regmap *rm = ppe_rm();
	u32 fm, sp, drr_c, drr_e, port, shp0, shp1, shp2;

	if (!rm || q >= PPE_L0_QUEUES)
		return;

	/*
	 * L0: the queue's own scheduler input - which flow node it feeds, at
	 * what strict priority, and with what DRR weight against its siblings.
	 */
	if (regmap_read(rm, PPE_TM_L0_FLOW_MAP(q), &fm) ||
	    regmap_read(rm, PPE_TM_L0_C_SP(q), &drr_c) ||
	    regmap_read(rm, PPE_TM_L0_E_SP(q), &drr_e) ||
	    regmap_read(rm, PPE_TM_L0_PORT_MAP(q), &port)) {
		pr_info("ppestat: q%-3u SCHED L0 unreadable\n", q);
		return;
	}
	sp = FIELD_GET(PPE_L0_SP_ID, fm);
	pr_info("ppestat: q%-3u SCHED L0 port=%u node=%u c_pri=%u e_pri=%u c_drr(id=%u wt=%u) e_drr(id=%u wt=%u)\n",
		q, (u32)FIELD_GET(PPE_L0_PORT_NUM, port), sp,
		(u32)FIELD_GET(PPE_L0_C_PRI, fm), (u32)FIELD_GET(PPE_L0_E_PRI, fm),
		(u32)FIELD_GET(PPE_L0_SP_DRR_ID, drr_c), (u32)FIELD_GET(PPE_L0_C_DRR_WT, fm),
		(u32)FIELD_GET(PPE_L0_SP_DRR_ID, drr_e), (u32)FIELD_GET(PPE_L0_E_DRR_WT, fm));

	/* L1: the same again one level up, for the node this queue feeds. */
	if (!regmap_read(rm, PPE_TM_L1_FLOW_MAP(sp), &fm) &&
	    !regmap_read(rm, PPE_TM_L1_C_SP(sp), &drr_c) &&
	    !regmap_read(rm, PPE_TM_L1_E_SP(sp), &drr_e) &&
	    !regmap_read(rm, PPE_TM_L1_PORT_MAP(sp), &port))
		pr_info("ppestat: q%-3u SCHED L1 node=%u port=%u c_pri=%u e_pri=%u c_drr(id=%u wt=%u) e_drr(id=%u wt=%u)\n",
			q, sp, (u32)FIELD_GET(PPE_L1_PORT_NUM, port),
			(u32)FIELD_GET(PPE_L1_C_PRI, fm), (u32)FIELD_GET(PPE_L1_E_PRI, fm),
			(u32)FIELD_GET(PPE_L1_SP_DRR_ID, drr_c), (u32)FIELD_GET(PPE_L1_C_DRR_WT, fm),
			(u32)FIELD_GET(PPE_L1_SP_DRR_ID, drr_e), (u32)FIELD_GET(PPE_L1_E_DRR_WT, fm));

	/*
	 * The per-queue shaper: two token buckets, committed and excess, with
	 * the units and both enables in the third word.  Printed even when
	 * disabled - the point is to SEE the value rather than assume it, and
	 * an unexpectedly enabled shaper would explain a pps plateau outright.
	 */
	if (regmap_read(rm, PPE_TM_L0_SHP_CFG(q), &shp0) ||
	    regmap_read(rm, PPE_TM_L0_SHP_CFG(q) + 0x4, &shp1) ||
	    regmap_read(rm, PPE_TM_L0_SHP_CFG(q) + 0x8, &shp2)) {
		pr_info("ppestat: q%-3u SHAPER unreadable\n", q);
		return;
	}
	pr_info("ppestat: q%-3u SHAPER c_en=%u cir=%u cbs=%u | e_en=%u eir=%u ebs=%u | unit=%s%s\n",
		q, !!(shp2 & PPE_SHP_C_EN),
		(u32)FIELD_GET(PPE_SHP_CIR, shp0), (u32)FIELD_GET(PPE_SHP_CBS, shp0),
		!!(shp2 & PPE_SHP_E_EN),
		(u32)FIELD_GET(PPE_SHP_CIR, shp1), (u32)FIELD_GET(PPE_SHP_CBS, shp1),
		(shp2 & PPE_SHP_METER_UNIT) ? "frame" : "byte",
		(shp2 & (PPE_SHP_C_EN | PPE_SHP_E_EN)) ? "   <-- RATE-LIMITED" : "   (no rate limit)");
}

/*
 * The shared pool the dynamic ceiling is a fraction of: a queue can look generously configured
 * and still tail-drop if its group has no buffers left, so the group totals are read too.
 */
static void ppe_ac_group_dump(void)
{
	struct regmap *rm = ppe_rm();
	u32 g;

	if (!rm)
		return;

	for (g = 0; g < PPE_AC_GROUPS; g++) {
		u32 cfg, cnt;

		if (regmap_read(rm, PPE_QM_AC_GRP_W0(g), &cfg) ||
		    regmap_read(rm, PPE_QM_AC_GRP_CNT(g), &cnt))
			continue;

		pr_info("ppestat: AC group %u: limit=%u prealloc=%u buffers, holding %u (alloc used %u)\n",
			g, (u32)FIELD_GET(PPE_AC_GRP_LIMIT, cfg),
			(u32)FIELD_GET(PPE_AC_GRP_PALLOC, cfg),
			(u32)FIELD_GET(PPE_AC_GRP_PEND_CNT, cnt),
			(u32)FIELD_GET(PPE_AC_GRP_ALLOC_USED, cnt));
	}
}
static void rig_ppestat(unsigned int ms)
{
	struct ppe_q_stat *b = NULL, *a = NULL;
	u32 *db = NULL, *da = NULL;
	struct regmap *rm = ppe_rm();
	bool cnt_en = false;
	u32 q, moved = 0, top_q = 0, top_drop = 0;
	u64 tot_tx = 0, tot_drop = 0;
	ktime_t t0, t1;
	u32 el;

	b  = kvcalloc(PPE_QUEUE_ID_MAX, sizeof(*b), GFP_KERNEL);
	a  = kvcalloc(PPE_QUEUE_ID_MAX, sizeof(*a), GFP_KERNEL);
	db = kvcalloc(PPE_DROP_CNT_NUM, sizeof(*db), GFP_KERNEL);
	da = kvcalloc(PPE_DROP_CNT_NUM, sizeof(*da), GFP_KERNEL);
	if (!b || !a || !db || !da) {
		pr_err("ppestat: alloc failed\n");
		goto out;
	}
	if (!rm)
		goto out;

	/*
	 * Enable the counters BEFORE the first snapshot, so both samples span the
	 * same armed window, and say which it was.
	 */
	if (ppe_queue_cnt_enable(rm, &cnt_en)) {
		pr_err("ppestat: could not reach the PPE queue-counter gate\n");
		goto out;
	}
	if (!cnt_en)
		pr_info("ppestat: PPE queue counters were DISABLED -- enabled for this window\n");

	for (q = 0; q < PPE_QUEUE_ID_MAX; q++)
		ppe_q_stat_get(rm, q, &b[q]);
	ppe_dropcnt_snap(rm, db);

	t0 = ktime_get();
	msleep(ms);
	t1 = ktime_get();

	for (q = 0; q < PPE_QUEUE_ID_MAX; q++)
		ppe_q_stat_get(rm, q, &a[q]);
	ppe_dropcnt_snap(rm, da);
	if (!cnt_en)	/* a read-only probe: the gate back as it was found */
		regmap_update_bits(rm, PPE_EG_BRIDGE_CONFIG, PPE_EG_QUEUE_CNT_EN, 0);

	/* real elapsed wall time; msleep only guarantees a lower bound */
	el = (u32)ktime_to_ms(ktime_sub(t1, t0));
	if (el == 0u)
		el = ms ? ms : 1u;

	pr_info("ppestat: %u ms window -- queues that moved (tx = dequeued toward the ring)\n", el);
	for (q = 0; q < PPE_QUEUE_ID_MAX; q++) {
		u32 dtx = (u32)(a[q].tx_packets - b[q].tx_packets);
		u64 dby = a[q].tx_bytes - b[q].tx_bytes;
		u32 dd[PPE_UNI_DROP_TYPES];
		u32 i, dsum = 0;

		for (i = 0; i < PPE_UNI_DROP_TYPES; i++) {
			dd[i] = a[q].drop[i] - b[q].drop[i];
			dsum += dd[i];
		}
		if (!dtx && !dsum && !a[q].pending)
			continue;
		moved++;
		tot_tx += dtx;
		tot_drop += dsum;
		if (dsum > top_drop) {
			top_drop = dsum;
			top_q = q;
		}
		/*
		 * Packets and pps only, no derived Mbit/s: the QM tx_bytes counter does not reconcile
		 * with pps x frame size, not even by a constant factor (a ~1450-byte flow read back as
		 * 4977 B/pkt at one rate and 3088 at another). Its raw delta is printed, labelled.
		 */
		pr_info("ppestat: q%-3u %s tx +%-9u (%u pps) pend %u->%u drop +%u [%u %u %u %u %u %u] rawbytes +%llu (%llu/pkt, UNVERIFIED)\n",
			q, q < PPE_UCAST_QUEUE_MAX ? "uni" : "mul", dtx,
			(u32)div_u64((u64)dtx * 1000u, el),
			b[q].pending, a[q].pending, dsum,
			dd[0], dd[1], dd[2], dd[3], dd[4], dd[5],
			dby, dtx ? div_u64(dby, dtx) : 0);
		/* the WHY, right under the WHAT, for the same queue in the same window */
		ppe_ac_dump(q);
		/*
		 * ...and, now that admission control is no longer what binds, WHY a
		 * non-dropping queue still will not go faster: its scheduler service
		 * (SP priority / DRR weight) and any per-queue rate limit.
		 */
		ppe_sched_dump(q);
	}
	if (!moved)
		pr_info("ppestat: NO queue moved -- either there was no traffic in the window, or the flow never reaches a PPE egress queue\n");
	ppe_ac_group_dump();

	ppe_dropcnt_report(db, da, "ppestat");

	pr_info("ppestat: TOTAL dequeued %llu pkts (%u pps), admission-control dropped %llu pkts%s\n",
		tot_tx, (u32)div_u64(tot_tx * 1000u, el), tot_drop,
		tot_drop ? "" : " -- NO queue tail-drop in this window");
	/*
	 * pending_buff_num is an instantaneous depth, not a high-water mark: two zero samples do
	 * not prove the queue never backed up between them
	 */
	pr_info("ppestat: (pend is an instantaneous depth at each sample, not a high-water mark)\n");
	if (tot_drop)
		pr_info("ppestat: worst queue = q%u with +%u drops -- compare against the fw reap rate to see if this is the missing ~1 Gbit/s\n",
			top_q, top_drop);

out:
	kvfree(da);
	kvfree(db);
	kvfree(a);
	kvfree(b);
}


/* the load-time PPE probe: true = it ran */
static bool nss_diag_ppestat_once(void)
{
	ppestat_live = true;	/* from here on, a write to the parameter re-runs the probe */
	if (ppestat > 0) {
		rig_ppestat((unsigned int)ppestat);
		return true;
	}
	return false;
}

/*
 * rdpa=<pa>: the load-time raw physical dump. ath11k's rings are kernel RAM, which ioremap refuses:
 * memremap first, ioremap for the no-map region. WB reads can be cache-stale; a diagnostic.
 */
static void nss_diag_rdpa(void)
{
	if (rdpa) {
		void *rm = memremap(rdpa & ~3u, 0x80, MEMREMAP_WB);
		void __iomem *rv = rm ? (void __iomem *)rm : ioremap(rdpa & ~3u, 0x80);
		int k;

		if (rv) {
			for (k = 0; k < 32; k += 8)
				pr_info("rdpa 0x%08x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
					(rdpa & ~3u) + (u32)k * 4u,
					readl(rv + k * 4),      readl(rv + k * 4 + 4),
					readl(rv + k * 4 + 8),  readl(rv + k * 4 + 12),
					readl(rv + k * 4 + 16), readl(rv + k * 4 + 20),
					readl(rv + k * 4 + 24), readl(rv + k * 4 + 28));
			if (rm)
				memunmap(rm);
			else
				iounmap(rv);
		}
	}
}

/*
 * dumppa: rdpa, writable while armed. `echo 0x45ae0000 > /sys/module/nss_diag/parameters/dumppa`
 * prints 64 words (256 B) from that physical address to dmesg -- eight TCL/WBM descriptors' worth
 * (there is no devmem, and /dev/mem is STRICT_DEVMEM-blocked). Same mapping rule as rdpa.
 */
static unsigned int dumppa;
static int dumppa_set(const char *val, const struct kernel_param *kp)
{
	int rv = param_set_uint(val, kp);
	void *rm;
	void __iomem *rv2;
	int k;

	if (rv != 0 || !dumppa)
		return rv;
	rm = memremap(dumppa & ~3u, 0x100, MEMREMAP_WB);
	rv2 = rm ? (void __iomem *)rm : ioremap(dumppa & ~3u, 0x100);
	if (!rv2) {
		pr_info("dumppa: 0x%08x unmappable\n", dumppa);
		return 0;
	}
	for (k = 0; k < 64; k += 8)
		pr_info("dumppa %08x: %08x %08x %08x %08x %08x %08x %08x %08x\n",
			(dumppa & ~3u) + (u32)k * 4u,
			readl(rv2 + k * 4), readl(rv2 + k * 4 + 4), readl(rv2 + k * 4 + 8),
			readl(rv2 + k * 4 + 12), readl(rv2 + k * 4 + 16), readl(rv2 + k * 4 + 20),
			readl(rv2 + k * 4 + 24), readl(rv2 + k * 4 + 28));
	if (rm)
		memunmap(rm);
	else
		iounmap(rv2);
	return 0;
}
static const struct kernel_param_ops dumppa_ops = {
	.set = dumppa_set,
	.get = param_get_uint,
};
module_param_cb(dumppa, &dumppa_ops, &dumppa, 0644);
MODULE_PARM_DESC(dumppa, "writable: dump 64 words at this phys addr to dmesg (memremap, ioremap fallback). 0=off.");

/*
 * The stray-write canary. SLUB, KASAN and ARM hardware watchpoints only observe accesses the ARM
 * CPU makes; a DMA engine's write or a store from the NSS core traps in none of them. A poisoned
 * canary does not depend on the CPU making the access: allocate a large region, fill it with a
 * known pattern, and scan it -- any damage is a write nothing on this CPU performed, reported
 * with its physical address, which can name the source (a stray ring write lands at a fixed
 * offset from a ring base; random corruption does not).
 *
 *   canary=<MB>   allocate and poison (0 frees it). The physical range is logged.
 *   canaryscan=1  scan now; logs damaged 8-byte words with their physical address and content.
 *
 * A writer that targets specific live structures will never hit an unrelated canary: a clean
 * scan proves nothing about that kind.
 */
static void *canary_va;
static size_t canary_bytes;
static phys_addr_t canary_pa;
static unsigned int canary;
#define CANARY_PAT 0x5a5adead5a5abeefULL

static int canary_set(const char *val, const struct kernel_param *kp)
{
	unsigned int mb;
	u64 *p;
	size_t i;

	if (kstrtouint(val, 0, &mb))
		return -EINVAL;
	if (canary_va) {
		vfree(canary_va);
		canary_va = NULL;
		canary_bytes = 0;
		pr_info("nss-diag canary: freed\n");
	}
	canary = mb;
	if (!mb)
		return 0;
	canary_bytes = (size_t)mb << 20;
	/*
	 * vmalloc, not alloc_pages_exact: coverage matters, and the buddy allocator will not hand
	 * out tens of MB physically contiguous. The scan resolves each damaged page's physical
	 * address through vmalloc_to_pfn.
	 */
	canary_va = vmalloc(canary_bytes);
	if (!canary_va) {
		pr_warn("nss-diag canary: vmalloc of %u MB failed\n", mb);
		canary_bytes = 0;
		canary = 0;
		return 0;
	}
	for (i = 0, p = canary_va; i < canary_bytes / 8; i++)
		p[i] = CANARY_PAT;
	canary_pa = (phys_addr_t)vmalloc_to_pfn(canary_va) << PAGE_SHIFT;
	pr_info("nss-diag canary: %u MB poisoned (vmalloc va %p, first page pa 0x%llx, pattern %016llx)\n",
		mb, canary_va, (u64)canary_pa, (u64)CANARY_PAT);
	return 0;
}
static const struct kernel_param_ops canary_ops = { .set = canary_set, .get = param_get_uint };
module_param_cb(canary, &canary_ops, &canary, 0644);
MODULE_PARM_DESC(canary, "stray-write canary: allocate and poison N MB (0=free). Detects writes no CPU made -- DMA or the NSS core -- which SLUB/KASAN/watchpoints all miss, and reports WHERE.");

static int canaryscan_set(const char *val, const struct kernel_param *kp)
{
	size_t i, n, bad = 0;
	const u64 *p = canary_va;

	if (!p) {
		pr_info("nss-diag canaryscan: no canary allocated\n");
		return 0;
	}
	n = canary_bytes / 8;
	for (i = 0; i < n; i++) {
		u64 pfn;

		if (likely(p[i] == CANARY_PAT))
			continue;
		/*
		 * this page's physical address: the canary is vmalloc'd, so the offset within it
		 * says nothing on its own
		 */
		pfn = vmalloc_to_pfn((const char *)canary_va + (i * 8 & PAGE_MASK));
		if (bad < 16)
			pr_warn("nss-diag CANARY DAMAGED: pa 0x%llx (va +0x%lx) = %016llx\n",
				((u64)pfn << PAGE_SHIFT) + (u64)(i * 8 & ~PAGE_MASK),
				(unsigned long)(i * 8), p[i]);
		bad++;
	}
	pr_info("nss-diag canaryscan: %zu of %zu words damaged over %zu MB\n",
		bad, n, canary_bytes >> 20);
	return 0;
}
static const struct kernel_param_ops canaryscan_ops = { .set = canaryscan_set };
static unsigned int canaryscan;
module_param_cb(canaryscan, &canaryscan_ops, &canaryscan, 0200);
MODULE_PARM_DESC(canaryscan, "scan the canary now; logs damaged words with their physical addresses.");

/*
 * The DIAG-build crumb rows: the config/prime/consume breadcrumbs only a DIAG image publishes
 * (DIAG_CRUMB in the firmware). On a production image every one of these rows reads stale.
 */
static void nss_diag_crumbs_show(struct seq_file *m, void __iomem *mb0, u32 nl)
{
	int t;

	seq_puts(m, "bc2 (load_lane_cfg sub-stage)");
	for (t = 1; t <= (int)nl; t++)
		seq_printf(m, " tid%d=%02x", t, readl(mb0 + NSS_CRUMB_BC2 + (u32)t * 4u) & 0xffu);
	seq_puts(m, "  (1=enter 2=txvcfg 4=syncblk 8=geominv 10=pre-vdev 20=done)\n");
	/*
	 * the reap loop's phase bitmap and its steady idle-detect read value, both written by the
	 * fw with moveio (no cache ops)
	 */
	seq_puts(m, "bc3 (reap sub-phase)");
	for (t = 1; t <= (int)nl; t++)
		seq_printf(m, " tid%d=%02x/rv=0x%08x", t,
			   readl(mb0 + NSS_CRUMB_BC3 + (u32)t * 4u) & 0xffu,
			   readl(mb0 + NSS_CRUMB_BCVAL + (u32)t * 4u));
	seq_puts(m, "  (1=looptop 2=pre-rd 4=rd-done 8=idle 10=post-yield 20=consume)\n");
	/*
	 * The WBM producer index (the fw's read of the ring HP register), against wbmtp: the
	 * producer advancing while wbmtp is frozen = the drain is stuck; both frozen = the WCSS
	 * TX pipe stalled on the lane's descriptor.
	 */
	seq_puts(m, "wbmprod(moveio HP reg)  ");
	for (t = 1; t <= (int)nl; t++)
		seq_printf(m, " tid%d=%u", t, readl(mb0 + NSS_CRUMB_WBMPROD + (u32)t * 4u));
	seq_puts(m, "\n");
	seq_puts(m, "detect (pre-while: dl_ne/cons/ddrpoll)");
	for (t = 1; t <= (int)nl; t++) {
		u32 d = readl(mb0 + NSS_CRUMB_DETECT + (u32)t * 4u);

		seq_printf(m, " tid%d=dl_ne%u/cons%u/dp%u", t, d & 0xffffu, (d >> 16) & 0xffu, (d >> 24) & 0xffu);
	}
	seq_puts(m, "\n");
	seq_puts(m, "cbuf   (consume 1st read)");	/* buf low16 | cons<<16 | slotidx<<24 */
	for (t = 1; t <= (int)nl; t++) {
		u32 cb = readl(mb0 + NSS_CRUMB_CBUF + (u32)t * 4u);

		seq_printf(m, " tid%d=buf%04x/cons%u/slot%u", t, cb & 0xffffu, (cb >> 16) & 0xffu, (cb >> 24) & 0xffu);
	}
	seq_puts(m, "\n");
	seq_puts(m, "prime (gated slot0 probe)");
	for (t = 1; t <= (int)nl; t++)
		seq_printf(m, " tid%d @0x%08x c=0x%08x io=0x%08x", t,
			   readl(mb0 + NSS_CRUMB_PRIME_A + (u32)t * 4u),
			   readl(mb0 + NSS_CRUMB_PRIME_C + (u32)t * 4u),
			   readl(mb0 + NSS_CRUMB_PRIME_IO + (u32)t * 4u));
	seq_puts(m, "\n");
	/*
	 * The latched config the lane runs with (K = ddrpoll|idleio<<8|wbm<<16|cap<<24), the raw
	 * RXFILL/RXDESC PROD reads at config time, and the gate (0xBBxxxxxx = releaser readback,
	 * 0xAAxxxxxx = waiter observed).
	 */
	seq_puts(m, "primek (latched cfg)");
	for (t = 1; t <= (int)nl; t++)
		seq_printf(m, " tid%d K=0x%08x rfP=0x%08x rdP=0x%08x lK=0x%08x g=0x%08x cfgx=0x%08x", t,
			   readl(mb0 + NSS_CRUMB_PRIME_K + (u32)t * 4u),
			   readl(mb0 + NSS_CRUMB_PRIME_R + (u32)t * 4u),
			   readl(mb0 + NSS_CRUMB_PRIME_P + (u32)t * 4u),
			   readl(mb0 + NSS_CRUMB_LOOPK + (u32)t * 4u),
			   readl(mb0 + NSS_CRUMB_GATE + (u32)t * 4u),
			   readl(mb0 + NSS_CRUMB_CFGX + (u32)t * 4u));
	seq_puts(m, "\n");
	/* per-lane reaped/resolved through moveio crumbs */
	seq_puts(m, "lreap (moveio per-lane)");
	for (t = 1; t <= (int)nl; t++)
		seq_printf(m, " tid%d reaped=%u resolved=%u wbmhead=0x%08x", t,
			   readl(mb0 + NSS_CRUMB_LREAP + (u32)t * 4u),
			   readl(mb0 + NSS_CRUMB_LRES + (u32)t * 4u),
			   readl(mb0 + NSS_CRUMB_WBM + (u32)t * 4u));
	seq_puts(m, "\n");
	seq_puts(m, "geom (moveio per-lane, s53t)");
	for (t = 1; t <= (int)nl; t++)
		seq_printf(m, " tid%d gp=0x%08x rawg[9|10|11]=0x%08x", t,
			   readl(mb0 + NSS_CRUMB_GEOM + (u32)t * 4u),
			   readl(mb0 + NSS_CRUMB_GEOM2 + (u32)t * 4u));
	seq_puts(m, "\n");
}

/* ---- the module: the load-time probes, then /proc/nss_diag for the crumb rows ---- */
static void __iomem *diag_mb0;
static struct proc_dir_entry *diag_proc;

static int nss_diag_show(struct seq_file *m, void *v)
{
	u32 nl;

	if (!diag_mb0)
		return 0;
	nl = readl(diag_mb0 + MBF_FW_LANES);
	if (nl > NSS_DL_LANES_MAX + 1u)
		nl = NSS_DL_LANES_MAX + 1u;	/* an untrusted mailbox word */
	if (!(readl(diag_mb0 + MBF_FW_BUILD) & NSS_FWB_DIAG))
		seq_puts(m, "(not a DIAG firmware build: these rows are stale)\n");
	nss_diag_crumbs_show(m, diag_mb0, nl ? nl - 1u : 0u);
	return 0;
}

static int nss_diag_open(struct inode *ino, struct file *f)
{
	return single_open(f, nss_diag_show, NULL);
}

static const struct proc_ops nss_diag_pops = {
	.proc_open	= nss_diag_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static int __init nss_diag_init(void)
{
	phys_addr_t base = nss_abi_region(NULL);

	nss_diag_rdpa();
	nss_diag_ppestat_once();
	if (base)
		diag_mb0 = ioremap(base + NSS_MB0_OFF, NSS_MB_SIZE + 0x1000u);	/* mailbox + crumb rows */
	if (diag_mb0)
		diag_proc = proc_create("nss_diag", 0444, NULL, &nss_diag_pops);
	return 0;
}

static void __exit nss_diag_exit(void)
{
	if (diag_proc)
		remove_proc_entry("nss_diag", NULL);
	if (diag_mb0)
		iounmap(diag_mb0);
	vfree(canary_va);	/* a canary still allocated goes with the module */
}

module_init(nss_diag_init);
module_exit(nss_diag_exit);
MODULE_DESCRIPTION("NSS Wi-Fi offload read-only debug probes (PPE loss, raw physical dumps, stray-write canary, DIAG crumbs)");
MODULE_LICENSE("GPL");
