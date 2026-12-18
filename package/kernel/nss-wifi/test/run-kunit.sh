#!/bin/sh
# run-kunit.sh [kernel tree]: nss-wifi's KUnit suite, under UML on the build host.
#
# kunit.py needs a clean kernel tree and the test inside it, so this works on a scratch copy: the
# given tree (default: a fresh extract of the build's kernel tarball from dl/), with the suite,
# src/nss_wifi_util.h and the contract headers dropped into drivers/misc/nss_wifi_kunit/.
# Nothing in the OpenWrt tree is touched.
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
TOP=$(cd "$HERE/../../../.." && pwd)
WORK=${WORK:-$(mktemp -d)}
TREE=${1:-}
if [ -z "$TREE" ]; then
	TB=$(ls "$TOP"/dl/linux-6.*.tar.xz 2>/dev/null | sort -V | tail -n 1)
	[ -n "$TB" ] || { echo "run-kunit: no kernel tarball in $TOP/dl" >&2; exit 1; }
	tar -C "$WORK" -xf "$TB"
	TREE=$(ls -d "$WORK"/linux-6.* | head -n 1)
fi
D="$TREE/drivers/misc/nss_wifi_kunit"
mkdir -p "$D" "$TREE/include/linux/soc/qcom"
cp "$HERE/nss_wifi_kunit.c" "$TOP/package/kernel/nss-wifi/src/nss_wifi_util.h" "$D/"
cp "$TOP"/target/linux/qualcommax/files/include/linux/soc/qcom/nss_*.h "$TREE/include/linux/soc/qcom/"
cat > "$D/Kconfig" <<'K'
config NSS_WIFI_KUNIT_TEST
	tristate "nss-wifi helpers KUnit test" if !KUNIT_ALL_TESTS
	depends on KUNIT
	default KUNIT_ALL_TESTS
K
echo 'obj-$(CONFIG_NSS_WIFI_KUNIT_TEST) += nss_wifi_kunit.o' > "$D/Makefile"
grep -q nss_wifi_kunit "$TREE/drivers/misc/Kconfig" ||
	sed -i '$i source "drivers/misc/nss_wifi_kunit/Kconfig"' "$TREE/drivers/misc/Kconfig"
grep -q nss_wifi_kunit "$TREE/drivers/misc/Makefile" ||
	echo 'obj-y += nss_wifi_kunit/' >> "$TREE/drivers/misc/Makefile"
printf 'CONFIG_KUNIT=y\nCONFIG_NSS_WIFI_KUNIT_TEST=y\n' > "$WORK/nss_wifi.kunitconfig"
cd "$TREE"
exec python3 tools/testing/kunit/kunit.py run --arch=um --build_dir="$WORK/um" \
	--kunitconfig="$WORK/nss_wifi.kunitconfig" --jobs="$(nproc)"
