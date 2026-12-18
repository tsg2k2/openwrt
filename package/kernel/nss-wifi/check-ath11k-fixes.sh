#!/bin/sh
# check-ath11k-fixes.sh — THE HOST-SIDE FIXES MUST STILL BE IN THE PATCH SET.
#
# Several of the hardest bugs in this project were fixed on the ath11k side, in patches that a
# backports bump, a refresh or a rebase can silently drop or reorder. Unlike the mailbox offsets
# (check-ath11k-mbf.sh), these are BEHAVIOURS -- a missing gate does not fail to compile and does
# not fail to boot. It fails hours later on silicon, as a corruption or a wedge, and the last
# three times that happened the cause took a session each to re-find.
#
# Every entry below cost real silicon time. The marker is the smallest string unique to the fix;
# the reason is what comes back if it goes missing.
set -u
PATCHDIR=$1
fail=0

check() {	# marker, reason
	# ★ KEY EACH MARKER BY NAME, ON AN ADDED CODE LINE. The first form grepped the marker
	# anywhere under $PATCHDIR, so a string that also occurs in commit prose kept the gate
	# green after the code was deleted -- the refill-TP-relay marker was the bare word
	# "SW2RXDMA", present in 16 patches, and deleting 993 outright still passed. The second
	# anchored it to a patch-NUMBER glob, which a renumber broke and a glob matching two
	# files silently shifted into the marker argument. Now: the marker must be on a `+`
	# line that is not a comment, in whichever patch carries it.
	owner=$(grep -lF -- "$1" "$PATCHDIR"/*.patch 2>/dev/null | while read -r pat; do
		grep -F -- "$1" "$pat" | grep '^+' |
			grep -qvE '^\+[[:space:]]*(/\*|\*|//)' && basename "$pat"
	done | head -n 1)
	if [ -z "$owner" ]; then
		echo "CHECK-ATH11K-FIXES FAIL: no patch ADDS code containing '$1'."
		echo "    $2"
		fail=1
	else
		echo "check-ath11k-fixes: '$1' <- $owner"
	fi
}

check_in_fn() {	# function signature, marker, reason
	# A marker too common to be unique on its own (a bare offload test) is checked where
	# it matters: an added line carrying it within the first lines after the function's
	# signature, in whichever patch has both.
	owner=$(for pat in "$PATCHDIR"/*.patch; do
		awk -v fn="$1" -v m="$2" '
			index($0, fn) { n = 8; next }
			n > 0 { n--; if (/^\+/ && index($0, m)) { found = 1; exit } }
			END { exit !found }' "$pat" && basename "$pat"
	done | head -n 1)
	if [ -z "$owner" ]; then
		echo "CHECK-ATH11K-FIXES FAIL: no patch ADDS '$2' to $1()."
		echo "    $3"
		fail=1
	else
		echo "check-ath11k-fixes: $1(): '$2' <- $owner"
	fi
}

check_count() {	# marker, floor, reason
	# A fix that is a CALL at every site of a kind (every host free clears the cookie map)
	# is not one line in one patch, and a single-marker test passes on the definition
	# alone. Count the added code lines that carry it instead; the floor is today's count,
	# so dropping a patch or losing a site in a refresh fails. Raise it when a site is added.
	n=$(cat "$PATCHDIR"/*.patch | grep -F -- "$1" | grep '^+' |
		grep -vE '^\+[[:space:]]*(/\*|\*|//)|^\+static ' | wc -l)
	if [ "$n" -lt "$2" ]; then
		echo "CHECK-ATH11K-FIXES FAIL: $n added lines carry '$1', expected at least $2."
		echo "    $3"
		fail=1
	else
		echo "check-ath11k-fixes: '$1' at $n sites (floor $2)"
	fi
}

[ -d "$PATCHDIR" ] || { echo "CHECK-ATH11K-FIXES FAIL: no ath11k patch dir at $PATCHDIR"; exit 1; }

check "ath11k_nss_owns_refill" \
"HOST2RXDMA would replenish the FIRMWARE-OWNED refill ring again -- 20k+ host writes per bench
      into a ring the fw owns, gated by nothing. One of the three ownership bugs behind the
      SW2RXDMA corruption; the MAC ends up DMA-ing into a buffer the NSS still holds."

# Floor 8 since the series was squashed (2026-10-04): the five dp_rx.c host free sites, the
# spare-pool unwind in nss_offload.c and the declaration / definition. The patch history used to
# add and then move the same sites, which is how it read 16. The REO reap clears through
# ath11k_nss_buftab_clr_batch().
check_count "ath11k_nss_buftab_clr(" 8 \
"The cookie->pool-base map would keep stale entries at host free sites, so a recycle
      canonicalises a freed cookie to a buffer that has been handed back -- the clobbered-skb
      panic class."

check_in_fn "ath11k_nss_fastpath_active" "if (!ath11k_nss_offload)" \
"The RX-error path would run the fast path with no offload check again: a stale MBF_FASTPATH_EN
      leaks one buffer per RX error until the pool drains, which is the assoc wedge after
      sustained uplink (fixed 9e4b60f66c, cost a session to find)."

# The refill TP shadow relay: the fw reads it to gate recycles, and when it is never written the
# fw sees a frozen 0 and refuses most recycles. The REO HP had the identical bug and its fix was
# sitting next to this one for weeks. ath11k gives the tail (the primitive below); nss-wifi's
# tick writes it into the relay slot. The markers are symbols, not prose: prose ("SW2RXDMA")
# appeared in 16 patches and deleting the fix outright still passed the gate.
check "ath11k_nss_refill_tp" \
"The refill tail primitive is gone. Unrelayed, the fw reads a frozen 0, the dup-gate's
      watermark goes permanently negative and it refuses ~85% of recycles -- uplink collapses to
      a third of line rate with every counter looking healthy."
OWN=$(dirname "$0")/src/nss_own.c
if grep -q 'ath11k_nss_refill_tp(' "$OWN" && grep -q 'NSS_RELAY_RFTP_OFF' "$OWN"; then
	echo "check-ath11k-fixes: refill tail relayed <- nss_own.c"
else
	echo "CHECK-ATH11K-FIXES FAIL: nss_own.c no longer writes the refill tail into the relay slot."
	echo "    The fw's refill dup-gate reads a frozen 0 and refuses ~85% of recycles."
	fail=1
fi

[ "$fail" = 0 ] && echo "CHECK-ATH11K-FIXES: PASS (4 host-side silicon fixes still present)"
exit $fail
