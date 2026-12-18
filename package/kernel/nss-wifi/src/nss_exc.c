// SPDX-License-Identifier: GPL-2.0-only
/*
 * The firmware's exception ring and RX-error return ring (the NSS side of the contract;
 * ath11k delivers and allocates the buffers, nss_wifi_ath11k.h).
 *
 * Exception ring: the firmware hands the host frames it does not forward itself (EAPOL, ARP,
 * DHCP, every new flow's first frame). An entry is 8 words in one global ring: word0 = the
 * buffer's cookie | the owning device's slot (NSS_EXC_W0_*), word1 = the length | the EAPOL flag,
 * words 2..5 the reaped REO descriptor's metadata. Every device drains the one ring with its own
 * tail; only the owner of an entry (its slot bits) delivers it. Each consumed slot ends up either
 * a RETURN (a replacement buffer the firmware reclaims into its refill ring: fast path, where the
 * firmware is the only refill producer) or the CONSUMED marker (the firmware skips it). The
 * firmware reclaims by content and stops at a slot that is still an entry or the 0 a drain zeroed
 * it to, and it takes exc_cons as both its backpressure watermark and its reclaim boundary --
 * so exc_cons is published only once every slot behind it carries its return or marker, and as
 * the slowest live owner's completed position (owners are a mask; last-writer-wins moved it
 * backwards and froze the ring).
 *
 * RX-error return ring (rbr): under the fast path the host does not free a buffer an RX-error
 * path hands back -- the firmware keeps cookie->buffer bindings -- but re-posts it here, and the
 * firmware reclaims it into its refill ring. Spare buffers ride the same ring.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/hrtimer.h>
#include <linux/sched/clock.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/lockdep.h>
#include <linux/netdevice.h>
#include <linux/percpu.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/soc/qcom/nss_abi.h>
#include <linux/soc/qcom/nss_wifi_ath11k.h>
#include "nss_exc.h"
#include "nss_tables.h"
#include "nss_wifi.h"
#include "nss_wifi_util.h"

#define EXC_BATCH		64
/* a healthy deferred-consume window is one synchronous drain; a printk burst to a 115200
 * serial console alone exceeds 100 ms, so the latch backstop is well above that
 */
#define EXC_BUSY_MS		500u

#define EXC_SLOT_BITS		(NSS_EXC_W0_COOKIE | NSS_EXC_W0_DEV)

/* one batch of entries per CPU: too big for the stack, and the drain runs only inside a NAPI
 * poll, i.e. with bottom halves disabled -- which is what makes a per-CPU batch exclusive: on
 * a plain kernel softirqs do not nest on a CPU, and on PREEMPT_RT local_bh_disable() is the
 * per-CPU softirq lock, so two polls on one CPU never interleave inside it either. The drain
 * asserts that context rather than rely on its callers remembering it.
 */
static DEFINE_PER_CPU(struct ath11k_nss_rx_entry [EXC_BATCH], exc_batch);


/* the slowest live owner's completed position; a done[] implausibly far from head is ignored */
static u32 exc_cons(struct nss_wifi *nw, u32 owner, u32 cap)
{
	u32 head = readl(nw->exc.win + MBF_EXC_HEAD), lag = 0, v = head;
	int i;

	for (i = 0; i < EXC_SLOTS; i++) {
		if (!(owner & BIT(i)) || !nw->exc.exc_live[i])
			continue;
		if (nss_ring_desynced(head, nw->exc.exc_done[i], cap))
			continue;
		if (head - nw->exc.exc_done[i] >= lag) {
			lag = head - nw->exc.exc_done[i];
			v = nw->exc.exc_done[i];
		}
	}
	return v;
}

/* Take a device out of the exc_cons minimum (it drains nothing more), and republish without it:
 * its frozen done[] would hold exc_cons down until the firmware refused every exception.
 */
void nss_exc_retire(struct nss_wifi *nw, int idx)
{
	u32 cap, owner;

	spin_lock_bh(&nw->exc.exc_lock);
	if (nw->exc.exc_live[idx]) {
		nw->exc.exc_live[idx] = false;
		if (nw->exc.win) {
			cap = readl(nw->exc.win + MBF_EXC_CAPMASK);
			owner = readl(nw->exc.win + MBF_EXC_DEV) & 0xfu;
			if (cap && cap < 0x10000u && !(cap & (cap + 1u)))
				writel(exc_cons(nw, owner, cap), nw->exc.win + MBF_EXC_CONS);
		}
	}
	nw->exc.exc_busy[idx] = false;
	spin_unlock_bh(&nw->exc.exc_lock);
}

static void exc_retire_all_locked(struct nss_wifi *nw)
{
	int i;

	for (i = 0; i < EXC_SLOTS; i++)
		nw->exc.exc_live[i] = false;
}

/* a replacement buffer into the consumed slot: data before flag -- word0 is what makes the slot
 * a RETURN, and the firmware then trusts word1 as the cookie, so word1 lands first
 */
/* process context, any CPU: top every wanted pool up (the allocation is outside the lock). Up to
 * EXC_POOL_WORKERS of these run at once on different CPUs: one made ~0.2 of what a 6 GHz station
 * download consumes. */
static void exc_pool_fill(struct work_struct *w)
{
	struct nss_wifi *nw = container_of(w, struct exc_pool_work, w)->nw;
	unsigned long want = READ_ONCE(nw->exc.pool_want);
	int b;

	for_each_set_bit(b, &want, EXC_SLOTS * EXC_POOL_MACS) {
		struct exc_pool *p = &nw->exc.pool[b];
		struct exc_pool_ent x;

		/* the debts first, each a buffer the firmware's refill ring is short of; taken before
		 * it is paid, as the workers run at once and two paying one debt overfill the ring */
		while (!READ_ONCE(nw->exc.pool_closed) && atomic_dec_if_positive(&nw->exc.owed[b]) >= 0) {
			if (ath11k_nss_rx_alloc(b / EXC_POOL_MACS, b % EXC_POOL_MACS,
						&x.id, &x.info0, &x.info1)) {
				atomic_inc(&nw->exc.owed[b]);
				break;
			}
			if (!nss_exc_rx_return(nw, b / EXC_POOL_MACS, b % EXC_POOL_MACS,
					       x.id, x.info0, x.info1)) {
				ath11k_nss_rx_reclaim(b / EXC_POOL_MACS, x.info0, x.info1);
				atomic_inc(&nw->exc.owed[b]);
				break;
			}
			nw->exc.nss_exc_stats.owed_paid++;
		}
		for (;;) {
			bool room;

			spin_lock_bh(&p->lock);
			room = !READ_ONCE(nw->exc.pool_closed) && p->head - p->tail < EXC_POOL_N;
			spin_unlock_bh(&p->lock);
			if (!room || ath11k_nss_rx_alloc(b / EXC_POOL_MACS, b % EXC_POOL_MACS,
							 &x.id, &x.info0, &x.info1))
				break;
			spin_lock_bh(&p->lock);
			if (READ_ONCE(nw->exc.pool_closed) || p->head - p->tail >= EXC_POOL_N) {
				spin_unlock_bh(&p->lock);
				/* closed under us: nobody takes it -- straight back to ath11k */
				ath11k_nss_rx_reclaim(b / EXC_POOL_MACS, x.info0, x.info1);
				break;
			}
			p->e[p->head % EXC_POOL_N] = x;
			p->head++;
			spin_unlock_bh(&p->lock);
		}
		clear_bit(b, &nw->exc.pool_kicked);	/* the next dip kicks again */
		cond_resched();
	}
}

static void exc_pool_kick(struct nss_wifi *nw)
{
	int i;

	if (!nw->exc.pool_wq)
		return;
	for (i = 0; i < EXC_POOL_WORKERS; i++)
		queue_work(nw->exc.pool_wq, &nw->exc.pool_work[i].w);	/* no-op while pending */
}

/* softirq (the drain): a made replacement for (idx, mac), and a refill when the pool runs low */
static bool exc_pool_pop(struct nss_wifi *nw, int idx, int mac, struct exc_pool_ent *x)
{
	u32 b = (u32)idx * EXC_POOL_MACS + (u32)mac, left = 0;
	struct exc_pool *p;
	bool ok = false;

	if (!nw->exc.pool || mac < 0 || mac >= EXC_POOL_MACS || READ_ONCE(nw->exc.pool_closed))
		return false;
	p = &nw->exc.pool[b];
	if (!test_bit(b, &nw->exc.pool_want)) {
		set_bit(b, &nw->exc.pool_want);	/* the device's first fast-path return */
		exc_pool_kick(nw);
		return false;
	}
	spin_lock(&p->lock);
	if (p->head != p->tail) {
		*x = p->e[p->tail % EXC_POOL_N];
		p->tail++;
		ok = true;
	}
	left = p->head - p->tail;
	spin_unlock(&p->lock);
	/* once per dip under the mark, not per frame: the worker clears the bit when it tops up */
	if (left < EXC_POOL_N * 3 / 4 && !test_and_set_bit(b, &nw->exc.pool_kicked))
		exc_pool_kick(nw);
	return ok;
}

/*
 * Process context, nothing draining the device (its NAPI is stopped, or the core is held):
 * the made buffers back to ath11k. idx < 0: every device, and the pools stay closed until the
 * next nss_exc_init.
 */
void nss_exc_pool_flush(struct nss_wifi *nw, int idx)
{
	int b;

	if (!nw->exc.pool)
		return;
	if (idx < 0)
		WRITE_ONCE(nw->exc.pool_closed, true);
	for (b = 0; b < EXC_SLOTS * EXC_POOL_MACS; b++)
		if (idx < 0 || b / EXC_POOL_MACS == idx)
			clear_bit(b, &nw->exc.pool_want);
	for (b = 0; b < EXC_POOL_WORKERS; b++)
		cancel_work_sync(&nw->exc.pool_work[b].w);
	for (b = 0; b < EXC_SLOTS * EXC_POOL_MACS; b++) {
		struct exc_pool *p = &nw->exc.pool[b];

		if (idx >= 0 && b / EXC_POOL_MACS != idx)
			continue;
		atomic_set(&nw->exc.owed[b], 0);	/* the engine's pool is rebuilt at the next grant */
		for (;;) {
			struct exc_pool_ent x;

			spin_lock_bh(&p->lock);
			if (p->head == p->tail) {
				spin_unlock_bh(&p->lock);
				break;
			}
			x = p->e[p->tail % EXC_POOL_N];
			p->tail++;
			spin_unlock_bh(&p->lock);
			if (!ath11k_nss_rx_reclaim(b / EXC_POOL_MACS, x.info0, x.info1))
				nw->exc.nss_exc_stats.pool_freed++;
		}
	}
	/* another device's drain may want its pool again (idx >= 0): its bit comes back on its next pop */
	if (nw->exc.nss_exc_stats.pool_freed)
		pr_info("nss-wifi: exception replacement pool%s: %u made buffers back to ath11k so far\n",
			idx < 0 ? "s closed" : " of a device gone", nw->exc.nss_exc_stats.pool_freed);
}

static int exc_return_one(struct nss_wifi *nw, int idx, int mac, u32 off, u32 slot, u32 *id_out)
{
	u32 buf_id, info0, info1;
	struct exc_pool_ent x;
	int rc;

	if (exc_pool_pop(nw, idx, mac, &x)) {
		buf_id = x.id;
		info0 = x.info0;
		info1 = x.info1;
		nw->exc.nss_exc_stats.pool_hit++;
	} else {
		rc = ath11k_nss_rx_alloc(idx, mac, &buf_id, &info0, &info1);
		if (rc)
			return rc;
		nw->exc.nss_exc_stats.pool_miss++;
	}
	writel(info1, nw->exc.win + off + slot * 32u + 4u);
	wmb();	/* the entry before the word that publishes it */
	/* info0's low bits are free (the address is 128-aligned): the logical pdev, so the
	 * firmware picks the refill ring without decoding the cookie
	 */
	writel(info0 | ((u32)(idx * 2 + mac) & 3u), nw->exc.win + off + slot * 32u);
	*id_out = buf_id;
	return 0;
}

static void exc_mark_consumed(struct nss_wifi *nw, u32 off, u32 slot)
{
	writel(NSS_EXC_W0_CONSUMED, nw->exc.win + off + slot * 32u);
}

/* Drain device idx's entries from a NAPI poll (napi, for GRO): deliver them through ath11k, then
 * return a buffer or a marker into every own slot and publish the consume position. Returns the
 * entries snapshotted.
 */
int nss_exc_drain(void *priv, int idx, struct napi_struct *napi)
{
	struct nss_wifi *nw = priv;
	struct ath11k_nss_rx_entry *e = *this_cpu_ptr(&exc_batch);
	u32 base, cap, head, off, start_tail, fastpath, owner;
	u8 own[EXC_BATCH];
	int n = 0, k;
	bool desync;
	u64 t0, t1, t2;

	if (idx < 0 || idx >= EXC_SLOTS || !nw->exc.win)
		return 0;
	lockdep_assert_in_softirq();	/* the per-CPU batch is ours only inside a bh-disabled section */
	if (!ath11k_nss_slot_offloaded(idx)) {
		if (READ_ONCE(nw->exc.exc_live[idx]))
			nss_exc_retire(nw, idx);
		return 0;
	}
	/* one drain at a time: concurrent NAPIs skip rather than race the tails */
	if (!spin_trylock_bh(&nw->exc.exc_lock))
		return 0;
	if (nw->exc.exc_busy[idx]) {
		/* a prior fast-path drain of this device is still returning buffers; a flag held far
		 * longer than a drain latched -- clear it and leave (continuing would publish
		 * exc_cons past slots whose returns are not written)
		 */
		if (time_after(jiffies, nw->exc.exc_busy_j[idx] + msecs_to_jiffies(EXC_BUSY_MS)))
			nw->exc.exc_busy[idx] = false;
		spin_unlock_bh(&nw->exc.exc_lock);
		return 0;
	}
	/* "nothing left to consume" is tail == head, not "head unchanged": a burst > 64 leaves a
	 * backlog behind a static head
	 */
	head = readl(nw->exc.win + MBF_EXC_HEAD);
	if (head == nw->exc.exc_tail[idx]) {
		if (!nw->exc.exc_live[idx]) {
			nw->exc.exc_live[idx] = true;
			nw->exc.exc_done[idx] = head;
		}
		spin_unlock_bh(&nw->exc.exc_lock);
		return 0;
	}
	base = readl(nw->exc.win + MBF_EXC_BASE);
	cap = readl(nw->exc.win + MBF_EXC_CAPMASK);
	if (!base || base < nw->exc.win_pa || !cap || cap >= 0x10000u || (cap & (cap + 1u))) {
		spin_unlock_bh(&nw->exc.exc_lock);
		return 0;
	}
	off = base - nw->exc.win_pa;
	if (off + (cap + 1u) * 32u > NSS_EXC_WIN_SZ) {
		spin_unlock_bh(&nw->exc.exc_lock);
		return 0;
	}
	/* a backlog larger than the ring is a re-stage or a lost sync (not the u32 wrap, a small
	 * forward distance): drop it, and every device leaves the minimum (their done[] belong to
	 * the old produce sequence)
	 */
	desync = nss_ring_desynced(head, nw->exc.exc_tail[idx], cap);
	if (desync) {
		nw->exc.exc_tail[idx] = head;
		nw->exc.exc_done[idx] = head;
		exc_retire_all_locked(nw);
		memset(nw->exc.repl_birth, 0, NSS_BUFTAB_PDEVS * sizeof(*nw->exc.repl_birth));
	}
	if (!nw->exc.exc_live[idx]) {
		nw->exc.exc_live[idx] = true;
		nw->exc.exc_done[idx] = nw->exc.exc_tail[idx];
	}
	start_tail = nw->exc.exc_tail[idx];
	t0 = local_clock();
	while (nw->exc.exc_tail[idx] != head && n < EXC_BATCH) {
		u32 slot = nw->exc.exc_tail[idx] & cap, w0;
		void __iomem *sp = nw->exc.win + off + slot * 32u;
		/*
		 * Three relaxed 64-bit reads, not five ordered 32-bit ones: each uncached readl is a
		 * bus round trip plus a barrier, and the entry read is the drain's largest stage. The
		 * slot is 32-byte aligned, the words little-endian (word n in the low half of qword
		 * n/2). The head's readl above orders these after it; the exc_cons writel orders the
		 * consume marks below before the publish.
		 */
		u64 q0 = readq_relaxed(sp);

		w0 = lower_32_bits(q0);
		/* an entry carries only the cookie and the slot bits; a RETURN word (an address, or
		 * the marker) always has another bit set. Only an own entry is read further.
		 */
		own[n] = w0 && !(w0 & ~EXC_SLOT_BITS) && (int)FIELD_GET(NSS_EXC_W0_DEV, w0) == idx;
		memset(&e[n], 0, sizeof(e[n]));
		e[n].mac = -1;
		if (own[n]) {
			u32 w1 = upper_32_bits(q0);

			e[n].cookie = w0 & NSS_EXC_W0_COOKIE;
			e[n].eapol = !!(w1 & NSS_EXC_W1_EAPOL);
			if (w1 & NSS_EXC_W1_REOINFO) {
				e[n].reo_valid = true;
				u64 q1 = readq_relaxed(sp + 8u), q2 = readq_relaxed(sp + 16u);

				e[n].meta = lower_32_bits(q1);		/* word 2 */
				e[n].msdu_info0 = upper_32_bits(q1);	/* word 3 */
				e[n].reo_info0 = upper_32_bits(q2);	/* word 5 */
			}
			if (w1 & NSS_EXC_W1_BUFADDR) {
				e[n].paddr_valid = true;
				e[n].paddr = lower_32_bits(readq_relaxed(sp + NSS_EXC_W_BUF_LO * 4u));
			}
			/* consume once: a re-scan of this slot must not re-deliver a stale cookie
			 * whose buf_id has been reused (a live buffer stolen from the MAC)
			 */
			writel_relaxed(0, sp);
		} else if (w0 && !(w0 & ~EXC_SLOT_BITS) &&
			   !ath11k_nss_slot_offloaded(FIELD_GET(NSS_EXC_W0_DEV, w0))) {
			/* an entry of a device that is gone: nobody will deliver it or return into
			 * it, and the firmware's reclaim would stop there for good
			 */
			exc_mark_consumed(nw, off, slot);
			nw->exc.exc_orphaned++;
			pr_info_ratelimited("nss-wifi: exc: slot %lu has no device -- marked its pending entry CONSUMED (%u so far)\n",
					    FIELD_GET(NSS_EXC_W0_DEV, w0), nw->exc.exc_orphaned);
		}
		n++;
		nw->exc.exc_tail[idx]++;
	}
	/* the consume position: on the slow path now; on the fast path only once the returns
	 * are in their slots (exc_busy holds other owner drains off until then)
	 */
	fastpath = nss_mb_fastpath(nw);
	owner = readl(nw->exc.win + MBF_EXC_DEV) & 0xfu;
	if ((owner & BIT(idx)) && !fastpath) {
		nw->exc.exc_done[idx] = nw->exc.exc_tail[idx];
		writel(exc_cons(nw, owner, cap), nw->exc.win + MBF_EXC_CONS);
	} else if ((owner & BIT(idx)) && fastpath && n) {
		nw->exc.exc_busy[idx] = true;
		nw->exc.exc_busy_j[idx] = jiffies;
	} else if ((owner & BIT(idx)) && desync) {
		/* n == 0: the word may still hold a pre-re-stage minimum */
		writel(exc_cons(nw, owner, cap), nw->exc.win + MBF_EXC_CONS);
	}
	spin_unlock_bh(&nw->exc.exc_lock);
	if (!n)
		return 0;

	t1 = local_clock();
	ath11k_nss_rx_deliver(idx, napi, e, n, !fastpath);
	t2 = local_clock();
	nw->exc.nss_exc_stats.ns_read += t1 - t0;
	nw->exc.nss_exc_stats.ns_deliver += t2 - t1;
	nw->exc.nss_exc_stats.batches++;
	for (k = 0; k < n; k++) {
		u32 lp, bid;

		if (e[k].mac < 0)
			continue;
		nw->exc.nss_exc_stats.delivered++;
		lp = (u32)idx * 2u + (u32)e[k].mac;
		bid = e[k].buf_id;
		if (lp < NSS_BUFTAB_PDEVS && bid < NSS_BUFTAB_IDS) {
			u32 birth = nw->exc.repl_birth[lp][bid];

			if (birth && (s32)(start_tail + (u32)k - (birth - 1u)) < 0)
				nw->exc.nss_exc_stats.wrong_take++;	/* predates its id's replacement */
			nw->exc.repl_birth[lp][bid] = 0;
		}
	}
	/* every own slot ends a RETURN or a marker: the slow path replenished natively (markers),
	 * and so did a device MBF_EXC_DEV does not list
	 */
	if (!fastpath || !(owner & BIT(idx))) {
		for (k = 0; k < n; k++)
			if (own[k])
				exc_mark_consumed(nw, off, (start_tail + (u32)k) & cap);
	}
	if (fastpath && (owner & BIT(idx))) {
		u32 rid[EXC_BATCH], hb;

		for (k = 0; k < n; k++) {
			u32 slot = (start_tail + (u32)k) & cap;
			int rerr;

			rid[k] = 0;
			if (e[k].mac < 0) {
				if (own[k]) {
					exc_mark_consumed(nw, off, slot);
					nw->exc.nss_exc_stats.nodeliver++;
				}
				continue;
			}
			rerr = exc_return_one(nw, idx, e[k].mac, off, slot, &rid[k]);
			if (rerr || !rid[k]) {
				exc_mark_consumed(nw, off, slot);
				nw->exc.nss_exc_stats.ret_fail++;
				nw->exc.nss_exc_stats.ret_fail_err = rerr;
				/* a failed return is owed, not lost: the slot is consumed with no buffer,
				 * which leaves the firmware's refill ring one short for good (a ring
				 * that drains this way runs the radio out of the reorder window); the
				 * pool worker gives the buffer through the return ring once it can make one
				 */
				if (e[k].mac < EXC_POOL_MACS) {
					u32 b = (u32)idx * EXC_POOL_MACS + (u32)e[k].mac;

					atomic_inc(&nw->exc.owed[b]);
					set_bit(b, &nw->exc.pool_want);
					exc_pool_kick(nw);
				}
			} else {
				nw->exc.nss_exc_stats.returned++;
			}
		}
		wmb();	/* the returns out before the head sample they are stamped against */
		/* every entry the firmware has produced by now predates these replacements */
		hb = readl(nw->exc.win + MBF_EXC_HEAD) + 1u;
		if (!hb)
			hb = 1u;
		for (k = 0; k < n; k++) {
			u32 lp = (u32)idx * 2u + (u32)e[k].mac;

			if (rid[k] && e[k].mac >= 0 && lp < NSS_BUFTAB_PDEVS && rid[k] < NSS_BUFTAB_IDS)
				nw->exc.repl_birth[lp][rid[k]] = hb;
		}
		nw->exc.nss_exc_stats.ns_return += local_clock() - t2;
		/* our own snapshot's end: a concurrent drain may have moved the global tail */
		spin_lock_bh(&nw->exc.exc_lock);
		nw->exc.exc_done[idx] = start_tail + (u32)n;
		writel(exc_cons(nw, owner, cap), nw->exc.win + MBF_EXC_CONS);
		nw->exc.exc_busy[idx] = false;
		spin_unlock_bh(&nw->exc.exc_lock);
	}
	return n;
}

/* ---- the exception NAPI ----
 * One NAPI per offloaded device, on a dummy netdev, kicked by an hrtimer every EXCQ_US while
 * the ring has work, so a burst drains back to back in softirq and frames get GRO. After
 * EXCQ_IDLE_POLLS empty polls the hrtimer stops; the relay tick schedules the NAPI each pass, and
 * the first poll that finds work restarts the cadence -- an idle arm costs one poll per tick.
 */
#define EXCQ_US			100u
#define EXCQ_IDLE_POLLS		64u

static enum hrtimer_restart excq_timer(struct hrtimer *t)
{
	struct excq *q = container_of(t, struct excq, timer);

	napi_schedule(&q->napi);	/* a no-op once napi_disable() has run */
	return HRTIMER_NORESTART;
}

static int excq_poll(struct napi_struct *napi, int budget)
{
	struct excq *q = container_of(napi, struct excq, napi);
	struct nss_wifi *nw = q->nw;
	int done = 0, got;

	if (budget <= 0)
		return 0;
	while (done + EXC_BATCH <= budget) {
		got = nss_exc_drain(nw, q->idx, napi);
		done += got;
		if (got < EXC_BATCH)
			break;
	}
	if (done + EXC_BATCH > budget && done >= EXC_BATCH)
		return budget;		/* entries remain: poll again straight away */
	napi_complete_done(napi, done);
	if (done)
		q->idle = 0;
	else if (q->idle < EXCQ_IDLE_POLLS)
		q->idle++;
	if (READ_ONCE(q->up) && q->idle < EXCQ_IDLE_POLLS)
		hrtimer_start(&q->timer, ns_to_ktime(EXCQ_US * 1000u), HRTIMER_MODE_REL);
	return done;
}

/* process context (the tick): bring device idx's NAPI up once, then kick it */
void nss_exc_service(struct nss_wifi *nw, int idx)
{
	struct excq *q = &nw->exc.excq[idx];

	if (!READ_ONCE(q->up)) {
		q->ndev = alloc_netdev_dummy(0);
		if (!q->ndev)
			return;
		netif_napi_add(q->ndev, &q->napi, excq_poll);
		hrtimer_setup(&q->timer, excq_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
		q->idx = idx;
		q->nw = nw;
		q->idle = 0;
		napi_enable(&q->napi);
		WRITE_ONCE(q->up, true);
		pr_info("nss-wifi: exception NAPI up (slot %d, %u us while busy)\n", idx, EXCQ_US);
	}
	local_bh_disable();
	napi_schedule(&q->napi);
	local_bh_enable();
}

/*
 * The core's doorbell (hard interrupt): the firmware rings it when it produces into an exception
 * ring the host had drained. A parked NAPI (EXCQ_IDLE_POLLS empty polls, the hrtimer stopped)
 * otherwise waits for the next relay tick -- 10 ms at HZ=100, ~20 ms in practice: every frame the
 * host forwards (a ping to the WAN, a flow's first packets) waited 2-20 ms on the uplink
 * (2026-10-16, 5 GHz ping to the WAN 14 ms avg vs 3.8 ms native). A NAPI not up yet is left to the
 * tick, which brings it up; napi_schedule() on one being disabled is a no-op.
 */
void nss_exc_kick_irq(struct nss_wifi *nw)
{
	int idx;

	for (idx = 0; idx < EXC_SLOTS; idx++) {
		struct excq *q = &nw->exc.excq[idx];

		if (READ_ONCE(q->up))
			napi_schedule(&q->napi);
	}
}

/* up=false first so a running poll does not re-arm; napi_disable waits for that poll */
static void excq_stop(struct nss_wifi *nw, int idx)
{
	struct excq *q = &nw->exc.excq[idx];

	if (!q->up)
		return;
	WRITE_ONCE(q->up, false);
	napi_disable(&q->napi);
	hrtimer_cancel(&q->timer);
	netif_napi_del(&q->napi);
	free_netdev(q->ndev);
	q->ndev = NULL;
}

void nss_exc_device_down(struct nss_wifi *nw, int idx)
{
	if (idx < 0 || idx >= EXC_SLOTS)
		return;
	excq_stop(nw, idx);
	nss_exc_pool_flush(nw, idx);	/* nothing drains it now: its made buffers back to ath11k */
	nss_exc_retire(nw, idx);
}

/* ---- the RX-error return ring ---- */

/* A buffer (ath11k's buffer-address words) into the return ring; false if the ring is not set
 * up or full -- ath11k then frees and replenishes it itself, which beats a monotonic pool drain.
 * NAPIs and process context (the spare pool) both produce here.
 */
bool nss_exc_rx_return(void *priv, int slot, int mac, u32 buf_id, u32 info0, u32 info1)
{
	struct nss_wifi *nw = priv;

	static DEFINE_SPINLOCK(rbr_lock);
	u32 base, cap, off, head, ret;

	if (!nw->exc.win)
		return false;
	/* the firmware re-posts by the buffer table: it must name this buffer under buf_id */
	if (nss_tables_rx_buf_fix(nw, slot, mac, buf_id, info0))
		nw->exc.nss_exc_stats.restamped++;
	base = readl(nw->exc.win + MBF_RBR_BASE);
	cap = readl(nw->exc.win + MBF_RBR_CAPMASK);
	if (!base || base < nw->exc.win_pa || !cap || cap >= 0x10000u || (cap & (cap + 1u))) {
		pr_warn_ratelimited("nss-wifi: rbr return ring not configured (base=0x%08x cap=0x%x): the host frees RX-error buffers\n",
				    base, cap);
		return false;
	}
	off = base - nw->exc.win_pa;
	if (off + (cap + 1u) * 8u > NSS_EXC_WIN_SZ)
		return false;
	spin_lock_bh(&rbr_lock);
	head = readl(nw->exc.win + MBF_RBR_HEAD);
	ret = readl(nw->exc.win + MBF_RBR_RETURNED);
	/* signed: the head is seeded from the firmware's returned count, which can momentarily
	 * pass it; unsigned that read as a full ring forever
	 */
	if (!nss_ring_has_room(head, ret, cap)) {
		spin_unlock_bh(&rbr_lock);
		pr_warn_ratelimited("nss-wifi: rbr return ring FULL (head=%u returned=%u cap=0x%x) -- the host reclaims this RX-error buffer\n",
				    head, ret, cap);
		return false;
	}
	writel(info0 | ((u32)(slot * 2 + mac) & 3u), nw->exc.win + off + (head & cap) * 8u);
	writel(info1, nw->exc.win + off + (head & cap) * 8u + 4u);
	wmb();	/* the entry before the head that publishes it */
	writel(head + 1u, nw->exc.win + MBF_RBR_HEAD);
	spin_unlock_bh(&rbr_lock);
	return true;
}

/* the fast path is on: the firmware is the only producer into the refill rings */
bool nss_exc_fastpath(void *priv)
{
	struct nss_wifi *nw = priv;

	return nw->exc.win && nss_mb_fastpath(nw);
}

/* the firmware reaps under a grant (GO == 2) */
bool nss_exc_fw_reaps(void *priv)
{
	struct nss_wifi *nw = priv;

	return nw->exc.win && nss_mb_granted(nw);
}

int nss_exc_init(struct nss_wifi *nw, phys_addr_t base)
{
	nw->exc.win_pa = (u32)base + NSS_EXC_WIN_OFF;
	WRITE_ONCE(nw->exc.pool_closed, false);
	nw->exc.win = ioremap(nw->exc.win_pa, NSS_EXC_WIN_SZ);
	return nw->exc.win ? 0 : -ENOMEM;
}

void nss_exc_exit(struct nss_wifi *nw)
{
	int i;

	for (i = 0; i < EXC_SLOTS; i++)
		excq_stop(nw, i);
	if (nw->exc.win)
		iounmap(nw->exc.win);
	nw->exc.win = NULL;
}

/* the instance's exception state, at its allocation: before any op can reach it */
int nss_exc_setup(struct nss_wifi *nw)
{
	int b;

	spin_lock_init(&nw->exc.exc_lock);
	for (b = 0; b < EXC_POOL_WORKERS; b++) {
		INIT_WORK(&nw->exc.pool_work[b].w, exc_pool_fill);
		nw->exc.pool_work[b].nw = nw;
	}
	nw->exc.pool_wq = alloc_workqueue("nss_exc_pool", WQ_UNBOUND | WQ_HIGHPRI, EXC_POOL_WORKERS);
	nw->exc.pool = kvcalloc(EXC_SLOTS * EXC_POOL_MACS, sizeof(*nw->exc.pool), GFP_KERNEL);
	if (nw->exc.pool)
		for (b = 0; b < EXC_SLOTS * EXC_POOL_MACS; b++)
			spin_lock_init(&nw->exc.pool[b].lock);
	nw->exc.repl_birth = kvcalloc(NSS_BUFTAB_PDEVS, sizeof(*nw->exc.repl_birth), GFP_KERNEL);
	return nw->exc.repl_birth && nw->exc.pool && nw->exc.pool_wq ? 0 : -ENOMEM;
}

void nss_exc_teardown(struct nss_wifi *nw)
{
	kvfree(nw->exc.repl_birth);
	nw->exc.repl_birth = NULL;
	if (nw->exc.pool_wq)
		destroy_workqueue(nw->exc.pool_wq);	/* drains it: nothing may be left running */
	nw->exc.pool_wq = NULL;
	kvfree(nw->exc.pool);
	nw->exc.pool = NULL;
}

/*
 * The core is held: the RX-error returns it never consumed -- the slots between what it returned
 * and the host's head -- are the host's again.
 */
void nss_exc_rbr_reclaim(struct nss_wifi *nw, u32 *ok, u32 *bad, u32 *torn)
{
	u32 base, cap, off, head, ret;

	if (!nw->exc.win)
		return;
	base = readl(nw->exc.win + MBF_RBR_BASE);
	cap = readl(nw->exc.win + MBF_RBR_CAPMASK);
	if (!base || base < nw->exc.win_pa || !cap || cap >= 0x10000u || (cap & (cap + 1u)))
		return;
	off = base - nw->exc.win_pa;
	if (off + (cap + 1u) * 8u > NSS_EXC_WIN_SZ)
		return;
	head = readl(nw->exc.win + MBF_RBR_HEAD);
	ret = readl(nw->exc.win + MBF_RBR_RETURNED);
	/* both unsigned: a RETURNED past the HEAD (the seeding race nss_exc_rx_return tolerates)
	 * is a walk of ~4 G slots here, not a ring with room
	 */
	if (head - ret > cap + 1u)
		return;		/* the cursors disagree: nothing that can be read safely */
	for (; ret != head; ret++) {
		u32 w0 = readl(nw->exc.win + off + (ret & cap) * 8u);
		u32 w1 = readl(nw->exc.win + off + (ret & cap) * 8u + 4u);

		int slot = (w0 & 3u) >> 1;

		if (READ_ONCE(nw->slots_torn) & BIT(slot))	/* see nss_stop.c: sd_torn() */
			(*torn)++;
		else if (!ath11k_nss_rx_reclaim(slot, w0 & ~3u, w1))
			(*ok)++;
		else
			(*bad)++;
	}
}

/*
 * The core is held: the slots in [tail, head) of the exception ring the firmware had not walked yet
 * (its manifest's cursors). A slot the host returned a replacement into still holds it -- give it
 * back; a producer entry the host never finished, the CONSUMED marker and a zeroed slot hold none.
 */
void nss_exc_ret_reclaim(struct nss_wifi *nw, u32 tail, u32 head, u32 *ok, u32 *bad, u32 *torn)
{
	u32 base, cap, off;

	if (!nw->exc.win)
		return;
	base = readl(nw->exc.win + MBF_EXC_BASE);
	cap = readl(nw->exc.win + MBF_EXC_CAPMASK);
	if (!base || base < nw->exc.win_pa || !cap || cap >= 0x10000u || (cap & (cap + 1u)))
		return;
	off = base - nw->exc.win_pa;
	if (off + (cap + 1u) * 32u > NSS_EXC_WIN_SZ || head - tail > cap + 1u)
		return;		/* the cursors disagree with the ring: nothing that can be read safely */
	for (; tail != head; tail++) {
		u32 w0 = readl(nw->exc.win + off + (tail & cap) * 32u);
		u32 w1 = readl(nw->exc.win + off + (tail & cap) * 32u + 4u);
		int slot = (w0 & 3u) >> 1;

		if (!(w0 & ~EXC_SLOT_BITS) || w0 == NSS_EXC_W0_CONSUMED)
			continue;	/* an entry, a zeroed slot or delivered without a replacement */
		if (READ_ONCE(nw->slots_torn) & BIT(slot))
			(*torn)++;
		else if (!ath11k_nss_rx_reclaim(slot, w0 & ~3u, w1))
			(*ok)++;
		else
			(*bad)++;
	}
}

/*
 * Under GO=0 the firmware excepts nothing new: wait (bounded) until the exception NAPI delivered
 * what it had, so no excepted buffer is left behind when the core is held.
 */
void nss_exc_wait_drained(struct nss_wifi *nw)
{
	unsigned long end = jiffies + msecs_to_jiffies(100);

	if (!nw->exc.win)
		return;
	while (readl(nw->exc.win + MBF_EXC_CONS) != readl(nw->exc.win + MBF_EXC_HEAD)) {
		if (time_after(jiffies, end)) {
			pr_warn("nss-wifi: exception ring not drained (head %u cons %u)\n",
				readl(nw->exc.win + MBF_EXC_HEAD), readl(nw->exc.win + MBF_EXC_CONS));
			return;
		}
		usleep_range(1000, 2000);
	}
}
