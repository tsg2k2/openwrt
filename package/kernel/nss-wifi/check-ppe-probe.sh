#!/bin/sh
# check-ppe-probe.sh — THE PPE PIPELINE-LOSS PROBE MUST STAY WIRED END TO END.
#
# The NSS lane can only ever report on frames it actually receives. When the 2026-08-28
# like-for-like control showed ~1.05 Gbit/s of a 2.50 G UDP downlink dying BEFORE the lane
# (fw reaps 1.45 G with throttled=0, missed=0, wbmerr=0 and 91-96% idle passes), every
# counter on the NSS side was blind to it by construction. The only instruments that can
# see that loss are the PPE's own: the per-queue QM counters and the HPPE cpu/drop-code
# table.
#
# That instrumentation had ALREADY been written once, and by the time it was needed it was
# gone. What was left in the tree was the CONVINCING PART: four #defines (PPE_DROP_CNT_PA,
# _NUM, _INC, PPE_CPU_CODE_MAX), a 339-line auto-extracted name-table header, an #include
# of it, and four comment blocks describing functions -- "snapshot all 1280 pkt_cnts into
# snap[]", "print every code whose pkt_cnt changed" -- that no longer existed. Nothing
# failed to build, because a #define with no reader and a static const table in a header
# warn about nothing. It read exactly like working tooling right up until someone went to
# use it.
#
# This is the same shape as the three bugs of 2026-08-27/28 (NSS_PEND_N restating its own
# literal, the pool-slice assert checking `== 256u` instead of `>= what it must cover`,
# NSS_PASS_IDLE_CADENCE with no consumer at all): the safety mechanism existed and had no
# teeth. A rule that is only described decays; only the unwritable is enforced. So the
# chain is asserted here, link by link -- constants -> snapshot -> report -> rig ->
# dispatch. Break any link and the package does not build.
#
# usage: check-ppe-probe.sh <nss_peek.c> <ppe_dropcode.h>
set -e

C="$1"
H="$2"
[ -r "$C" ] || { echo "check-ppe-probe: cannot read $C" >&2; exit 1; }
[ -r "$H" ] || { echo "check-ppe-probe: cannot read $H" >&2; exit 1; }

fail=0
bad() { echo "check-ppe-probe: FAIL: $*" >&2; fail=1; }

# --- link 0: the PPE is reached through the driver that owns it.
# The probe used to ioremap 0x3a160000 itself. On 6.18 the in-kernel qca_ppe driver
# owns the block and is actively writing it, so a private mapping is a second owner
# and a hard-coded address that no longer has to agree with anything. Take the
# regmap from the driver, or this is not a probe of the hardware in use.
grep -q "qca_ppe_regmap_get(" "$C" || bad "the probe does not take the PPE regmap from the driver" \
	"-- a private ioremap of a block another driver owns is how the address silently goes stale"
if grep -q "ioremap(PPE_" "$C"; then
	bad "the probe still maps PPE registers itself -- use the driver's regmap"
fi

# --- link 1: every PPE_* constant must have a reader, not just a definition.
# A #define nobody reads is the exact thing that survived the gutting.
# A mention in a COMMENT does not count -- the gutted version kept four comment blocks
# describing the very functions it had deleted, so prose is precisely what must not
# satisfy this check. Strip the #define itself and every comment line, then look for a
# real reader in code.
code=$(grep -v "^[[:space:]]*[*/]" "$C")
for sym in PPE_DROP_CNT_NUM PPE_CPU_CODE_MAX; do
	uses=$(printf '%s\n' "$code" | grep -v "^#define[[:space:]]*$sym\b" | grep -c "\b$sym\b" || true)
	[ "$uses" -ge 1 ] || bad "$sym is defined in $(basename "$C") but never read in code" \
		"-- a constant with no consumer is not instrumentation, it is decoration"
done

# --- link 2: every name table the auto-extracted header ships must be consumed.
# The header is regenerated from the SDK; a new table that nobody reads is dead weight
# that looks like tooling. Either wire it up or drop it from the header.
for tbl in $(sed -n 's/^static const char \* const \([a-z_]*\)\[\].*/\1/p' "$H"); do
	grep -q "\b$tbl\b" "$C" || bad "$(basename "$H") defines $tbl[] but $(basename "$C") never reads it"
done

# --- link 3: the two functions the orphaned comments used to describe must exist.
for fn in ppe_cpucode_name ppe_dropcnt_snap ppe_dropcnt_report; do
	grep -q "^static .*[ *]$fn(" "$C" || bad "$fn() is missing -- the drop-code probe is gutted again"
done

# --- link 4: the rig must exist AND be reachable from module init. A rig with no
# dispatch is a rig that silently never runs, which is worse than no rig at all.
grep -q "^static void rig_ppestat(" "$C" || bad "rig_ppestat() is missing"
grep -q "rig_ppestat(" "$C" || bad "rig_ppestat() is never called"
[ "$(grep -c "rig_ppestat(" "$C")" -ge 2 ] || bad "rig_ppestat() is defined but never dispatched from nss_peek_init()"
# The parameter must stay WRITABLE (module_param_cb + a set() that re-runs the rig).
# The probe has to work in both legs of its own experiment: the native control loads
# the module fresh, but the offload leg has it already loaded with a lane armed, where
# insmod is unavailable and rmmod is the initramfs-crash trap. A read-only param would
# quietly make half the experiment unmeasurable.
grep -q "module_param_cb(ppestat" "$C" || bad "ppestat is not a writable module_param_cb" \
	"-- it could then only run at insmod, so an ARMED lane could never be probed"
grep -q "rig_ppestat((unsigned int)ppestat);" "$C" || bad "the ppestat write callback does not re-run the rig"

# --- link 5: the rig must actually read BOTH counter families.  Named by the
# registers now rather than by ssdk's FAL calls: the PPE belongs to the in-kernel
# driver and the probe reads its tables directly, so the register is the thing that
# can go missing. Reading only one of them
# cannot discriminate "the steer queue tail-drops" from "the loss is before the queue",
# which is the entire question the rig exists to answer.
grep -q "PPE_QUEUE_TX_CNT_TBL(" "$C" || bad "rig reads no per-queue QM counters"
grep -q "ppe_dropcnt_snap(" "$C"     || bad "rig reads no HPPE cpu/drop-code table"
# ...and it must ENABLE the queue counters. They are off by default and read as a
# convincing table of zeroes, which is a silent no-op dressed as a measurement.
grep -q "PPE_EG_QUEUE_CNT_EN" "$C" || bad "rig never enables the QM queue counters" \
	"-- they are OFF by default and would read as an all-zero table"

# --- link 6: counters say WHICH queue refuses frames; only the admission-control config
# says WHY. The 2026-08-28 run localised the whole downlink gap to q8 and then could not
# explain it, because the AC side was not being read. Both halves ship together or the
# rig can localise a bottleneck it cannot account for.
grep -q "^static void ppe_ac_dump(" "$C"       || bad "ppe_ac_dump() is missing -- the rig can name a dropping queue but not say why"
grep -q "^static void ppe_ac_group_dump(" "$C" || bad "ppe_ac_group_dump() is missing -- a queue can look generous and still starve on an empty group pool"
[ "$(grep -c "ppe_ac_dump(" "$C")" -ge 2 ]       || bad "ppe_ac_dump() is never called for the queues that moved"
[ "$(grep -c "ppe_ac_group_dump(" "$C")" -ge 2 ] || bad "ppe_ac_group_dump() is never called"
# The admission-control entry (enable, force-enable, group, dynamic-vs-static and the
# shared ceiling live in W0; the green resume offset in W3), what the queue is holding
# right now, and the group pool the ceiling is a fraction OF. The per-queue prealloc the
# old FAL call reported has no register behind it - the guaranteed buffers are the
# group's - so it is asserted on the group, where it exists.
for reg in PPE_QM_AC_UNI_W0 PPE_QM_AC_UNI_W3 PPE_AC_GRP_ID PPE_QM_AC_UNI_CNT \
           PPE_QM_AC_GRP_W0 PPE_AC_GRP_PALLOC PPE_QM_AC_GRP_CNT; do
	grep -q "$reg" "$C" || bad "the AC dump does not read $reg -- an admission decision it cannot see is one it will misattribute"
done

# --- link 7: once admission control stops dropping, the queue still has a RATE, and the
# rig must be able to say where that rate comes from. 2026-08-30: q8 carried ~121k pps with
# ZERO drops under a 3.2 G offer (four parallel streams delivered exactly what one did), so
# the binding constraint moved from "what will it admit" to "how fast is it served". That is
# the scheduler entry (SP priority + DRR weight) and any per-queue shaper. Without these the
# rig can prove a queue is not dropping and still not say why it will not go faster --
# exactly the dead end link 6 was added to close one layer earlier.
grep -q "^static void ppe_sched_dump(" "$C" || bad "ppe_sched_dump() is missing -- the rig can prove a queue is not dropping but not say why it is slow"
[ "$(grep -c "ppe_sched_dump(" "$C")" -ge 2 ] || bad "ppe_sched_dump() is never called for the queues that moved"
for reg in PPE_TM_L0_FLOW_MAP PPE_TM_L0_SHP_CFG; do
	grep -q "$reg(" "$C" || bad "the scheduler dump does not read $reg -- a service decision it cannot see is one it will misattribute"
done
# the shaper entry is three words and the enables live in the third: reading only the
# rate would report a shaper that is configured but off as if it were binding.
grep -q "PPE_SHP_C_EN" "$C" || bad "the shaper dump never reads the enables -- a configured-but-off shaper would read as a rate limit"
# both scheduler LEVELS: L0 is queue->flow, L1 is flow->port. Reading only one leaves half
# the service path invisible, and the interesting asymmetry may live in either.
grep -q "PPE_TM_L0_FLOW_MAP(" "$C" || bad "the scheduler dump never reads L0 (queue->flow)"
grep -q "PPE_TM_L1_FLOW_MAP(" "$C" || bad "the scheduler dump never reads L1 (flow->port)"

[ "$fail" -eq 0 ] || exit 1
echo "check-ppe-probe: OK (PPE pipeline-loss probe wired: constants -> tables -> snap/report -> rig -> dispatch -> AC + scheduler)"
