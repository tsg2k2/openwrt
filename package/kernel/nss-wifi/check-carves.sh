#!/bin/sh
# check-carves.sh — EVERY pair of NSS DDR carves must be disjoint, not just the pairs
# somebody remembered to write an assert for.
#
# nss_mbox.h carries NSS_RGN_DISJOINT() asserts, and they work -- but they are hand-listed,
# so a new carve is only as safe as the author's memory of what it might collide with. That
# is not a theoretical gap: dl_wbm_ok/err/laststat were once carved straight over the ath11k
# rbr mailbox words and silently disabled the rx-error buffer return for weeks, and the rbr
# ring added in 2026-08 had to be squeezed between the exc window and the live buf_table by
# hand. A carve that lands on a live region does not fail; it corrupts.
#
# So enumerate. The C COMPILER evaluates each region's base and size (they are expressions --
# NSS_BOUNCE_SLOTS * NSS_DL_BUFSZ, NSS_DL_POOL_END - NSS_RGN_SCRATCH_PA, ...), this script
# does the O(n^2) comparison. Nothing is re-implemented, so nothing can drift.
set -eu
HDR=${1:?usage: check-carves.sh <nss_mbox.h>}
CC=${HOSTCC:-cc}
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT

# every region that declares a base; MBOX carries its size as NSS_MB_SIZE
ALL=$(dirname "$HDR")/nss_abi*.h	# the carves are spread over the core and service headers
NAMES=$(grep -ohE '#define[[:space:]]+NSS_RGN_[A-Z0-9]+_PA' $ALL | sed 's/.*NSS_RGN_//; s/_PA//' | sort -u)

{
  echo '#include <stdio.h>'
  echo '#include <stdint.h>'
  echo 'typedef uint32_t u32; typedef uint8_t u8; typedef uint32_t __le32;'
  echo '#define static_assert(c, m) extern int _sa_##__LINE__'
  echo "#include \"$(basename "$HDR")\""
  echo 'int main(void) {'
  for n in $NAMES; do
    if grep -q "NSS_RGN_${n}_SZ" $ALL; then SZ="NSS_RGN_${n}_SZ"; else SZ="NSS_MB_SIZE"; fi
    printf '  printf("%s %%u %%u\\n", (unsigned)NSS_RGN_%s_PA, (unsigned)%s);\n' "$n" "$n" "$SZ"
  done
  echo '  return 0; }'
} > "$T/carves.c"

$CC -I "$(dirname "$HDR")" -o "$T/carves" "$T/carves.c" 2>"$T/cc.log" || {
  echo "check-carves: could not evaluate the region table"; sed -n 1,10p "$T/cc.log"; exit 1; }
"$T/carves" > "$T/table"

awk '
{ name[NR]=$1; lo[NR]=$2; sz[NR]=$3; hi[NR]=$2+$3; n=NR }
END {
  fail=0
  for (i=1;i<=n;i++) {
    if (sz[i]==0) { printf "check-carves FAIL %s has ZERO size\n", name[i]; fail=1 }
    if (lo[i] < 1073741824 || hi[i] > 1073741824+268435456) {
      printf "check-carves FAIL %s [0x%x,0x%x) is outside the NSS reserved DDR window\n", name[i], lo[i], hi[i]; fail=1 }
    for (j=i+1;j<=n;j++)
      if (lo[i] < hi[j] && lo[j] < hi[i]) {
        printf "check-carves FAIL %s [0x%x,0x%x) OVERLAPS %s [0x%x,0x%x) -- a carve on a live region does not fail, it corrupts\n",
               name[i], lo[i], hi[i], name[j], lo[j], hi[j]; fail=1 }
  }
  if (fail) { print "check-carves: FAIL"; exit 1 }
  printf "check-carves: PASS (%d regions, all %d pairs disjoint and inside the reserved window)\n", n, n*(n-1)/2
}' "$T/table"

# ★ The per-lane counter page has no region of its own: its rows are offsets in the lane page, spread
# over three blocks (NSS_LANE_CTR_*, NSS_DL_CTR_*, NSS_UL_CTR_*). Two counters on one offset do not
# fail, they corrupt: 2026-10-17 the backlog counters landed on the perf meter's IDLET and NOWT, and
# NOWT is the lane watchdog's liveness word.
dup=$(grep -ohE '#define[[:space:]]+NSS_(LANE|DL|UL)_CTR_[A-Z0-9_]+[[:space:]]+0x[0-9a-fA-F]+u' $ALL | awk '{print $3, $2}' |
      sort | awk '$1 == p { print pn " and " $2 " are both " $1 } { p = $1; pn = $2 }')
if [ -n "$dup" ]; then
	echo "$dup" | sed 's/^/check-carves FAIL lane counters: /'
	echo "check-carves: FAIL"; exit 1
fi
echo "check-carves: PASS (lane counter offsets distinct)"
