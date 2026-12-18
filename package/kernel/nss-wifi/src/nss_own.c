// SPDX-License-Identifier: GPL-2.0-only
/*
 * Who reaps the radios' rings: the firmware (GO = NSS_GO_GRANT in the mailbox) or ath11k.
 *
 * Exactly one reaper may own a REO / refill ring at any instant. Every handoff is serialized
 * on host-owned state (own_state), not on MBF_GO, which flips before the firmware has exited:
 *   ARMED       the offload is on but the firmware does not own the rings yet (or the liveness
 *               fallback took them back): ath11k reaps, subject to the fallback's phase
 *   GRANTED     the firmware owns the rings (this file wrote GO=2)
 *   TRANSITION  nobody reaps: the firmware is draining, or about to re-latch
 *   NATIVE      ath11k owns them (the firmware provably exited: every lane acked GO=0)
 * Firmware -> host: GO=0, wait for every lane's ack (nss_own_quiesce), move ath11k's cursors
 * past what the firmware consumed (resync). Host -> firmware: put the live buffers in the
 * buffer table, hand back the buffers the host took from the firmware's pool, publish where the
 * native reap stopped, GO=2. ath11k does the ring work (the ath11k_nss_* primitives); this file
 * decides when.
 *
 * Every transition is made in process context by the tick (a delayed work, never two of it) or
 * by a take-back that has stopped the tick first, and the state is the only thing the REO NAPI
 * reads to decide who reaps a ring this poll (nss_own_rx_owned); the liveness verdict and its
 * memory belong to the tick alone. A station's 4-way handshake needs none of this: the firmware
 * excepts its EAPOL frames to the host (nss_exc.c), and the handshake completes under the grant
 * (silicon 10-10: 22 of 22 under load, with and without a quiesce around it). A ring is relayed only under GRANTED: the
 * relay words are the firmware's publication, meaningless before the grant seeds them.
 *
 * The relay tick runs every OWN_TICK_MS while the offload is granted: under the offload the
 * REO interrupts nearly stop, so the REO tail relay, the refill-tail relay and the exception
 * drain would otherwise run at the interrupts' ~0.2 Hz, the REO ring would look full to the MAC
 * for seconds at a time and its beacons starve.
 * A REO ring whose tail register the firmware writes itself (requirement p, nss_wifi fw_rings)
 * gets only the head mirror from it; the tail relay is for fw_rings=N.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/printk.h>
#include <linux/workqueue.h>
#include <linux/soc/qcom/nss_abi.h>
#include <linux/soc/qcom/nss_wifi_ath11k.h>
#include <linux/soc/qcom/nss_wifi_ppe.h>
#include "nss_own.h"
#include "nss_exc.h"
#include "nss_wifi.h"

#define OWN_SLOTS		NSS_HANDOFF_DEVS
#define OWN_REO_RINGS		NSS_HANDOFF_REO_MAX
#define OWN_TICK_MS		10
/* bit 31 of a relay TP word: written by the host at a grant = "the native reaper stopped here,
 * resume from it". A valid cursor never has it; the firmware clears it with its first publish.
 */
#define RELAY_TP_HOST		BIT(31)

enum { OWN_ARMED, OWN_GRANTED, OWN_TRANSITION, OWN_NATIVE };
/* the liveness fallback's phase while ARMED: none, the grace window (nobody reaps), native */
enum { F12_NONE, F12_GRACE, F12_NATIVE };
static void own_tick_fn(struct work_struct *w);

static void __iomem *relay_slot(struct nss_wifi *nw, int slot)
{
	return nw->own.relay + slot * NSS_RELAY_SLOT;
}

/* ---- firmware -> host ---- */

/*
 * Stop the firmware's reap before the host takes the rings: GO=0, then wait until every lane
 * has acknowledged it (NSS_CRUMB_GOACK: a lane writes its row at the top of the first pass that
 * reads the changed GO, i.e. once the pass run under the old GO has completed), and only then
 * lower FASTPATH_EN -- with it 0 the firmware's final pass would drop its whole budget as flow
 * seeds. Bounded: a wedged lane never acks; a core whose heartbeat is frozen (held in reset or
 * hung) acks nothing and is not waited for. Process context.
 */
#define OWN_QUIESCE_ACK_MS	40u
#define OWN_QUIESCE_HB_US	10000u
void nss_own_quiesce(struct nss_wifi *nw)
{
	u32 ack[NSS_GOACK_HWTID_LAST + 1];
	unsigned long deadline;
	bool acked, hb_checked = false, dead = false;
	ktime_t t0;
	u32 t, hb0;

	if (!nw->own.mb)
		return;
	nss_mb_go_set(nw, nw->own.mb, 0);
	wmb();	/* GO=0 out before the heartbeat sample the wait starts from */
	hb0 = readl(nw->own.mb + MBF_HEARTBEAT);
	t0 = ktime_get();
	deadline = jiffies + msecs_to_jiffies(OWN_QUIESCE_ACK_MS);
	for (;;) {
		acked = true;
		for (t = NSS_GOACK_HWTID_FIRST; t <= NSS_GOACK_HWTID_LAST; t++) {
			ack[t] = readl(nw->own.mb + NSS_CRUMB_GOACK + t * 4u);
			if (ack[t] != 0 && ack[t] != NSS_GOACK_NEVER)
				acked = false;
		}
		if (acked || time_after(jiffies, deadline))
			break;
		if (!hb_checked && ktime_us_delta(ktime_get(), t0) >= OWN_QUIESCE_HB_US) {
			hb_checked = true;
			if (readl(nw->own.mb + MBF_HEARTBEAT) == hb0) {
				dead = true;
				break;
			}
		}
		usleep_range(1000, 1500);	/* msleep(1) is a whole jiffy at HZ=100 */
	}
	if (dead)
		pr_info_ratelimited("nss-wifi: quiesce: heartbeat frozen for %u us (core reset/hung) -- not waiting for GO acks\n",
				    OWN_QUIESCE_HB_US);
	else if (!acked)
		pr_warn_ratelimited("nss-wifi: quiesce: not every lane acknowledged GO=0 within %u ms (goack li0..li3 = 0x%08x 0x%08x 0x%08x 0x%08x) -- proceeding\n",
				    OWN_QUIESCE_ACK_MS, ack[2], ack[3], ack[4], ack[5]);
	nss_mb_fastpath_set(nw, nw->own.mb, 0);
	wmb();	/* FASTPATH_EN=0 out before the host reaps */
}

/* every offloaded device's cursors past what the firmware consumed (spinlocks only) */
static void own_resync(struct nss_wifi *nw)
{
	struct ath11k_nss_resync res = {};
	int s;

	/* the relay words are zero until a grant seeds them (nss_own_init): a zero adopted as a
	 * tail rewinds the ring and replays what the host already consumed
	 */
	for (s = 0; s < OWN_SLOTS; s++)
		if (ath11k_nss_slot_offloaded(s))
			ath11k_nss_resync(s,
					  nw->own.relay && nw->own.relay_seeded ?
					  relay_slot(nw, s) + NSS_RELAY_TP_OFF : NULL,
					  RELAY_TP_HOST, &res);
	nw->own.relay_seeded = false;
	pr_info("nss-wifi: handoff: native resumes from the fw TP on %u ring(s) (%u entries adopted), from HP on %u\n",
		res.rings_fw, res.adopted, res.rings_hp);
}

/* ---- host -> firmware ---- */

/* where the native reaper stopped, flagged, so the firmware seeds its consumer there instead
 * of at the head (which would lose every entry the MAC delivered in the native window)
 */
static void own_publish_host_tp(struct nss_wifi *nw)
{
	int s, r;

	for (s = 0; s < OWN_SLOTS && nw->own.relay; s++) {
		if (!ath11k_nss_slot_offloaded(s))
			continue;
		for (r = 0; r < OWN_REO_RINGS; r++)
			ath11k_nss_reo_publish_tp(s, r, relay_slot(nw, s) + NSS_RELAY_TP_OFF,
						  RELAY_TP_HOST);
	}
	wmb();	/* the host TPs out before the GO that makes the firmware read them */
}

static void own_topup(void)
{
	int s;

	for (s = 0; s < OWN_SLOTS; s++)
		ath11k_nss_topup(s);
}

/* the grant: native reap off first, and an in-flight NAPI poll finishes its batch */
#define OWN_SETTLE_MS		20	/* > one NAPI poll */

/* ---- liveness (F1.2) ----
 * Is the firmware's datapath actually reaping? While it should own the rings and does not, the
 * host must reap or RX dies silently. nss_pass advances only while the uplink reap loop runs and
 * dl_reaped only while the downlink lanes reap, so a firmware counts as frozen only when BOTH
 * stop -- each alone is sparse under one-directional load. Their publish cadence leaves a
 * healthy loaded lane's words unchanged for >= 2.5 s, so frozen means OWN_FREEZE_MS of wall
 * time. Under a grant a freeze is only an alarm: the rings stay the firmware's (a dead firmware
 * leaves RX dead until the arm is torn down, which is chosen over a wild DMA). Without a grant
 * the firmware is told to idle, nobody reaps for a grace window, then the host takes over. The
 * verdict is shared: the tick must not re-grant while it says dead.
 *
 * The tick is the only caller (once per tick): the verdict's memory is unlocked, and the
 * fallback writes the mailbox. What the REO NAPI needs of it is the phase in own.f12_phase.
 */
#define OWN_STALL_MAX		8
#define OWN_GRACE_MS		50
#define OWN_FREEZE_MS		NSS_OWN_FREEZE_MS

static bool own_fw_alive(struct nss_wifi *nw)
{
	u32 pass, dl;

	if (!nw->own.mb)
		return false;
	switch (atomic_read(&nw->own.own_state)) {
	case OWN_NATIVE:
		return false;
	case OWN_TRANSITION:
		return true;		/* a handoff is in flight: hold native reap off */
	default:
		break;
	}
	pass = readl(nw->own.mb + MBF_NSS_PASS);
	dl = readl(nw->own.mb + MBF_DL_REAPED);
	if (pass != nw->own.alive_last_pass || dl != nw->own.alive_last_dl) {
		nw->own.alive_last_pass = pass;
		nw->own.alive_last_dl = dl;
		nw->own.alive_stall = 0;
		if (unlikely(nw->own.f12_dead)) {
			nw->own.f12_dead = false;
			atomic_set(&nw->own.f12_phase, F12_NONE);
			pr_warn("nss-wifi: F1.2 fallback #%u RECOVERED after %ums (nss_pass -> %u, dl_reaped -> %u)\n",
				nw->own.alive_falls,
				jiffies_to_msecs(jiffies - nw->own.alive_dead_j), pass, dl);
		}
		return true;
	}
	if (nw->own.alive_stall == 0)
		nw->own.alive_frozen_j = jiffies;
	if (nw->own.alive_stall < OWN_STALL_MAX) {
		nw->own.alive_stall++;
		return true;
	}
	if (time_before(jiffies, nw->own.alive_frozen_j + msecs_to_jiffies(OWN_FREEZE_MS)))
		return true;
	if (atomic_read(&nw->own.own_state) == OWN_GRANTED) {
		if (unlikely(!nw->own.f12_dead)) {
			nw->own.f12_dead = true;
			nw->own.alive_dead_j = jiffies;
			nw->own.alive_falls++;
			nw->own.nss_own_f12_alarms++;
			pr_warn("nss-wifi: F1.2 ALARM #%u: nss_pass AND dl_reaped frozen %ums under an active grant -- rings stay with the fw (nss_pass=%u dl_reaped=%u)\n",
				nw->own.alive_falls,
				jiffies_to_msecs(jiffies - nw->own.alive_frozen_j), pass, dl);
		}
		return true;
	}
	if (unlikely(!nw->own.f12_dead)) {
		u32 fp = READ_ONCE(nw->mb_fastpath);	/* read once: the guard and the save agree */

		nw->own.f12_dead = true;
		nw->own.alive_dead_j = jiffies;
		nw->own.alive_falls++;
		/* a "dead" firmware may be wedged but still DMAing: idle it now, and hold native
		 * reap off for the grace window so the two reapers never overlap
		 */
		if (fp)
			nw->own.f12_fastpath = fp;
		nss_mb_fastpath_set(nw, nw->own.mb, 0);
		nss_mb_go_set(nw, nw->own.mb, 0);
		wmb();	/* the fallback words out before the grace window starts */
		nw->own.f12_resync = true;
		atomic_set(&nw->own.f12_phase, F12_GRACE);
		pr_warn("nss-wifi: F1.2 LIVENESS-FALLBACK #%u ENGAGED: nss_pass AND dl_reaped both frozen (%u) -> quiesce cmd + %ums grace -> NATIVE reap\n",
			nw->own.alive_falls, pass, OWN_GRACE_MS);
	}
	if (time_before(jiffies, nw->own.alive_dead_j + msecs_to_jiffies(OWN_GRACE_MS)))
		return true;
	if (nw->own.f12_resync) {
		nw->own.f12_resync = false;
		own_resync(nw);
		atomic_set(&nw->own.f12_phase, F12_NATIVE);	/* the cursors moved: the host may reap */
	}
	return false;
}

/* ---- the relays ---- */

/*
 * The relay TP words of a slot, or NULL for a ring whose tail register the firmware writes itself
 * (requirement p): the relay then only mirrors the head. One writer per register.
 */
static void __iomem *own_tp_words(struct nss_wifi *nw, int slot, int ring, void __iomem *rs)
{
	if (slot >= 0 && slot < (int)ARRAY_SIZE(nw->reo_fw_tp) && (nw->reo_fw_tp[slot] & BIT(ring)))
		return NULL;
	return rs + NSS_RELAY_TP_OFF;
}

static void own_relay_slot(struct nss_wifi *nw, int s)
{
	void __iomem *rs = relay_slot(nw, s);
	u32 tp;
	int r, mac;

	for (r = 0; r < OWN_REO_RINGS; r++)
		ath11k_nss_reo_relay(s, r, rs + NSS_RELAY_HP_OFF, own_tp_words(nw, s, r, rs),
				     RELAY_TP_HOST);
	/* the refill ring's tail: the firmware's refill dup-gate takes its consumed watermark
	 * from it, and the non-coherent firmware cannot read the hardware's shadow
	 */
	for (mac = 0; mac < (int)NSS_HANDOFF_REFILL_MAX; mac++)
		if (!ath11k_nss_refill_tp(s, mac, &tp))
			writel(tp, rs + NSS_RELAY_RFTP_OFF + mac * 4);
}

/*
 * ath11k's REO NAPI asks who reaps this ring this poll (softirq). Decided from the state alone,
 * which process context moves with the handoff; the firmware's ring is relayed from here as well
 * as from the tick, so a burst the tick is late for still moves the tail.
 */
int nss_own_rx_owned(void *priv, int slot, int ring)
{
	struct nss_wifi *nw = priv;

	if (!ath11k_nss_slot_offloaded(slot) || !nw->own.relay)
		return ATH11K_NSS_RX_NATIVE;
	switch (atomic_read(&nw->own.own_state)) {
	case OWN_GRANTED:	/* the firmware's, frozen or not (the alarm in own_fw_alive) */
		ath11k_nss_reo_relay(slot, ring, relay_slot(nw, slot) + NSS_RELAY_HP_OFF,
				     own_tp_words(nw, slot, ring, relay_slot(nw, slot)), RELAY_TP_HOST);
		return ATH11K_NSS_RX_OWNED;
	case OWN_TRANSITION:	/* a handoff is in flight: nobody reaps */
		return ATH11K_NSS_RX_OWNED;
	case OWN_NATIVE:	/* a deliberate hand-back: revoke, unload */
		return ATH11K_NSS_RX_NATIVE_QUIESCED;
	default:
		break;
	}
	/* ARMED: the host's rings, unless the liveness fallback is mid-way */
	switch (atomic_read(&nw->own.f12_phase)) {
	case F12_GRACE:		/* a wedged firmware may still DMA: nobody reaps */
		return ATH11K_NSS_RX_OWNED;
	case F12_NATIVE:
		if (!nw->own.stall_seen) {
			nw->own.stall_seen = true;
			pr_warn("nss-wifi: NATIVE REO reap while offloaded: the firmware stalled (double-own risk)\n");
		}
		return ATH11K_NSS_RX_NATIVE_ARMED;
	default:		/* not granted yet */
		return ATH11K_NSS_RX_NATIVE;
	}
}

/* ---- the tick ---- */

/*
 * Host -> firmware, the first time and after a liveness fallback recovered. From the tick, which
 * is the only thing that moves the state while it runs. Nobody reaps while the host's TP is
 * published: the native reap is off first, an in-flight NAPI batch drains, then the firmware is
 * seeded with where it stopped and GO=2 -- and only then does the state tell the NAPI the rings
 * are relayed.
 */
static void own_grant(struct nss_wifi *nw)
{
	int s;

	atomic_set(&nw->own.own_state, OWN_TRANSITION);
	msleep(OWN_SETTLE_MS);
	/* the table first, authoritative: wiped, then every live buffer, so the firmware's
	 * first re-post already finds the right address
	 */
	nss_tables_reset_buffers(nw);
	for (s = 0; s < OWN_SLOTS; s++)
		ath11k_nss_seed_buffers(s);
	for (s = 0; s < OWN_SLOTS; s++)
		ath11k_nss_seed_spares(s);
	/* an F1.2 engage zeroed FASTPATH_EN with GO: restore it with the re-grant */
	if (nw->own.f12_fastpath && !nss_mb_fastpath(nw)) {
		nss_mb_fastpath_set(nw, nw->own.mb, nw->own.f12_fastpath);
		pr_info("nss-wifi: F1.2 FASTPATH_EN=%u restored with re-grant\n", nw->own.f12_fastpath);
	}
	nw->own.f12_fastpath = 0;
	own_topup();
	own_publish_host_tp(nw);
	nw->own.relay_seeded = true;
	nss_mb_go_set(nw, nw->own.mb, NSS_GO_GRANT);
	wmb();	/* GO=2 out before the state says the firmware reaps */
	nw->own.stall_seen = false;	/* the next stall after this grant is reported again */
	atomic_set(&nw->own.own_state, OWN_GRANTED);
	pr_info("nss-wifi: REO ownership GRANTED (GO=2: fw owns the UL REO reap)\n");
}

static void own_tick_fn(struct work_struct *w)
{
	struct nss_wifi *nw = container_of(to_delayed_work(w), struct nss_wifi, own.own_tick);
	bool alive;
	int s;

	/* the reserved TCL rings: the host stops producing at once, and the grant waits until
	 * its own frames there have completed, so the two sides never share a ring. One-way
	 * until the release (nss_own_start clears it for the next grant).
	 */
	if (!nw->own.tx_staged) {
		if (!ath11k_nss_tx_reserve_for_stage())
			goto requeue;
		nw->own.tx_staged = true;
	}
	/* the liveness verdict, once per tick (its side effects: the fallback) */
	alive = own_fw_alive(nw);
	/* Grant once ARMED, the offload not revoked and the firmware provably reaping. The
	 * verdict is read after the call that sets it: on an engaging pass own_fw_alive() reports
	 * alive for the grace window while GO was just zeroed.
	 */
	if (atomic_read(&nw->own.own_state) == OWN_ARMED && !READ_ONCE(nw->own.own_revoked) &&
	    alive && !nw->own.f12_dead && !nss_mb_granted(nw))
		own_grant(nw);
	for (s = 0; s < OWN_SLOTS; s++) {
		if (!ath11k_nss_slot_offloaded(s))
			continue;
		if (!alive)
			continue;	/* the host reaps (F1.2) */
		if (atomic_read(&nw->own.own_state) == OWN_GRANTED)
			own_relay_slot(nw, s);
		nss_exc_service(nw, s);	/* the exception NAPI drains; this keeps it running */
	}
requeue:
	if (READ_ONCE(nw->own.own_ticking))
		schedule_delayed_work(&nw->own.own_tick, msecs_to_jiffies(OWN_TICK_MS));
}

static void own_tick_sync(struct nss_wifi *nw)
{
	if (READ_ONCE(nw->own.own_ticking))
		cancel_delayed_work_sync(&nw->own.own_tick);
}

static void own_tick_kick(struct nss_wifi *nw)
{
	if (READ_ONCE(nw->own.own_ticking))
		schedule_delayed_work(&nw->own.own_tick, msecs_to_jiffies(OWN_TICK_MS));
}

/* the offload was granted to the firmware: the tick takes it from here */
void nss_own_start(struct nss_wifi *nw)
{
	if (nw->own.own_ticking)
		return;
	nw->own.tx_staged = false;
	WRITE_ONCE(nw->own.own_ticking, true);
	schedule_delayed_work(&nw->own.own_tick, msecs_to_jiffies(OWN_TICK_MS));
	pr_info("nss-wifi: relay tick ARMED\n");
}

/* ---- giving the rings back for good ---- */

static void own_take_back(struct nss_wifi *nw)
{
	/* no more ticks: nothing is relayed or re-granted until the next arm starts them again */
	WRITE_ONCE(nw->own.own_ticking, false);
	cancel_delayed_work_sync(&nw->own.own_tick);
	nss_own_quiesce(nw);
	own_resync(nw);
	atomic_set(&nw->own.own_state, OWN_NATIVE);
}

/* every radio to native reap until the next arm (the lane watchdog's fallback, an unload or a
 * core stop under a grant). Process context. False if already revoked.
 */
bool nss_own_revoke(struct nss_wifi *nw, const char *why)
{
	if (!ath11k_nss_set_revoked())
		return false;
	WRITE_ONCE(nw->own.own_revoked, true);
	own_take_back(nw);
	pr_warn("nss-wifi: offload REVOKED on every radio (native reap) until the next arm: %s\n",
		why ? why : "requested");
	return true;
}

/* an offloaded device tears down (ath11k latched the revoke): the firmware off its rings */
void nss_own_device_teardown(void *priv, int slot)
{
	struct nss_wifi *nw = priv;

	/* its lanes drop from now on: their RXFILL must not run dry under the EDMA */
	nss_wifi_lanes_gone(nw, slot);
	/* no firmware write reaches a PCIe register until the next arm (requirement p) */
	nss_wifi_pcie_hold(nw, true);
	if (slot >= 0 && slot < 32)	/* its buffers are ath11k's to free (nss_stop.c) */
		set_bit(slot, &nw->slots_torn);
	/* called at the crash and again at the DP free: the rings come back once */
	if (!xchg(&nw->own.own_revoked, true)) {
		qca_ppe_nss_dl_off("a WiFi device stopped under the offload");
		own_take_back(nw);
	}
	nss_wifi_lane_event(nw);	/* re-arm with the devices still up */
}

/* a device left ath11k: no tick pass is still on its slot when this returns */
void nss_own_device_down(struct nss_wifi *nw, int slot)
{
	own_tick_sync(nw);
	own_tick_kick(nw);
}

int nss_own_init(struct nss_wifi *nw, void __iomem *mailbox, phys_addr_t base)
{
	nw->own.mb = mailbox;
	nw->own.relay = ioremap((u32)base + NSS_RELAY_OFF, OWN_SLOTS * NSS_RELAY_SLOT);
	if (!nw->own.relay)
		return -ENOMEM;
	memset_io(nw->own.relay, 0, OWN_SLOTS * NSS_RELAY_SLOT);
	nw->own.relay_seeded = false;
	return 0;
}

/* a stop: no more ticks (each would take the TCL reservation again) */
void nss_own_halt(struct nss_wifi *nw)
{
	WRITE_ONCE(nw->own.own_ticking, false);
	cancel_delayed_work_sync(&nw->own.own_tick);
}

void nss_own_exit(struct nss_wifi *nw)
{
	WRITE_ONCE(nw->own.own_ticking, false);
	cancel_delayed_work_sync(&nw->own.own_tick);
	if (nw->own.relay)
		iounmap(nw->own.relay);
	nw->own.relay = NULL;
	nw->own.mb = NULL;
}

/* the instance's ownership state, at its allocation: before any op can reach it */
void nss_own_setup(struct nss_wifi *nw)
{
	atomic_set(&nw->own.own_state, OWN_ARMED);
	atomic_set(&nw->own.f12_phase, F12_NONE);
	INIT_DELAYED_WORK(&nw->own.own_tick, own_tick_fn);
}
