#!/bin/sh
# check-blob.sh — a shipped firmware image (.elf, or a flat .bin) must be what its filename says it is.
#
# Once a .bin is copied into the openwrt package it is opaque, and its NAME IS NOT EVIDENCE.
# The shipped nss-wifi-4l.bin is really the -susp variant (IDLEIO=0x0f + the 3-worker config
# barrier); building the plain wifi-rxtx8-4l.def instead yields a blob that is silicon-broken
# at three workers, and the two are indistinguishable by inspection. That trap has cost time
# twice, most recently by sending a session down a false "the blob is not reproducible" path.
#
# So gen.sh writes a manifest beside every image, and this verifies a shipped one against it:
#   1. the image still hashes to what the manifest recorded  (nobody hand-edited or half-copied it)
#   2. its ABI stamp equals md5(nss_abi*.h) TODAY             (not a stale blob against a newer contract)
#
# (2) is the one that matters most: the runtime rigs already refuse to arm on a stamp mismatch,
# but that is a silicon session spent to learn something a build could have said in a second.
#
# usage: check-blob.sh <nss_abi.h> <image> [image ...]
set -u
[ $# -ge 2 ] || { echo "usage: $0 <nss_abi.h> <image>..." >&2; exit 2; }
HDR=$1; shift
WANT_STAMP=0x$(cd "$(dirname "$HDR")" && LC_ALL=C cat $(LC_ALL=C ls nss_abi*.h) | md5sum | cut -c1-8)	# every nss_abi*.h (= gen.sh)
fail=0

for BIN; do
  MAN=$BIN.manifest
  NAME=$(basename "$BIN")
  if [ ! -f "$MAN" ]; then
    echo "CHECK-BLOB: $NAME has NO manifest -- rebuild it with gen.sh so it can be identified"
    fail=1; continue
  fi
  got_sha=$(sha256sum "$BIN" | cut -d' ' -f1)
  man_sha=$(awk '$1=="sha256"{print $2}' "$MAN")
  man_stamp=$(awk '$1=="abi_stamp"{print $2}' "$MAN")
  man_lanes=$(awk '$1=="lane_count"{print $2}' "$MAN")
  man_variant=$(awk '$1=="variant"{print $2}' "$MAN")

  [ "$got_sha" = "$man_sha" ] || {
    echo "CHECK-BLOB FAIL $NAME: content does not match its manifest (built from something else, or copied incompletely)"
    fail=1; }
  [ "$man_stamp" = "$WANT_STAMP" ] || {
    echo "CHECK-BLOB FAIL $NAME: built against ABI stamp $man_stamp, but nss_abi*.h is $WANT_STAMP today."
    echo "                 The contract moved after this blob was built -- rebuild it, or the rigs will refuse to arm."
    fail=1; }
  # (The filename no longer names a lane count: one image serves every board, built for the most
  # workers that fit; the board stages fewer. nss-wifi checks the image's workers against the
  # device tree's lanes before the core runs it.)
  [ "$fail" = 0 ] && echo "CHECK-BLOB ok   $NAME: variant $man_variant, $man_lanes lanes, stamp $man_stamp"
done
[ "$fail" = 0 ] && echo "CHECK-BLOB: PASS" || { echo "CHECK-BLOB: FAIL"; exit 1; }
