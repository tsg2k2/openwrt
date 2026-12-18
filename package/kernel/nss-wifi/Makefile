include $(TOPDIR)/rules.mk
PKG_NAME:=nss-wifi
PKG_RELEASE:=113
PKG_LICENSE:=GPL-2.0
include $(INCLUDE_DIR)/kernel.mk
include $(INCLUDE_DIR)/package.mk

# ★ ABI stamp: first 8 md5 hex of the canonical host<->fw contract header. The fw
# build (nss/build/gen.sh) bakes the SAME hash and publishes it in the mbox at boot;
# nss-wifi refuses to arm on mismatch (stale nss-wifi.bin vs contract). Identical
# header content <=> identical stamp -- no manual version bumping.
# The in-kernel PPE driver this board runs (CONFIG_QCOM_80211AX_PPE), whose
# register map and regmap the PPE probes use now that qca-ssdk is gone.
PPE_SRC:=$(TOPDIR)/target/linux/qualcommax/files/drivers/net/ethernet/qualcomm
# ★ THE contract header (release-2 phase 1): one file in the kernel include tree, included by
# this package, ath11k, qca_ppe and the firmware build. Nothing else defines an offset.
NSS_ABI_H:=$(TOPDIR)/target/linux/qualcommax/files/include/linux/soc/qcom/nss_abi.h
NSS_ABI_FILES:=$(sort $(wildcard $(dir $(NSS_ABI_H))nss_abi*.h))
# the host-side calls nss-wifi makes and answers (ath11k's grant, qca_ppe's flow set)
NSS_HOST_API_FILES:=$(wildcard $(dir $(NSS_ABI_H))nss_wifi_*.h)
PKG_FILE_DEPENDS:=$(PPE_SRC)/qca_ppe.h $(NSS_ABI_FILES) $(NSS_HOST_API_FILES)

# every nss_abi*.h, in byte order (= gen.sh); no trailing comment: make would keep the tab
NSS_ABI_STAMP:=0x$(shell cat $(NSS_ABI_FILES) | md5sum | cut -c1-8)u

define KernelPackage/nss-wifi
  SECTION:=kernel
  CATEGORY:=Kernel modules
  SUBMENU:=Network Devices
  TITLE:=NSS Wi-Fi datapath offload for the IPQ807x NSS cores
  DEPENDS:=@TARGET_qualcommax_ipq807x +nss-wifi-firmware +kmod-ath11k
  FILES:=$(PKG_BUILD_DIR)/nss-wifi.ko
endef

define KernelPackage/nss-wifi/description
  The Wi-Fi datapath service on an IPQ807x NSS core: it boots the core through
  the remoteproc framework (the in-kernel qcom_nss_rproc driver, the image named
  by the core's device-tree firmware-name), stages one lane per radio from the
  device tree and grants the firmware the radios on a sysfs write; its relay,
  lane watchdog and status are in sysfs and debugfs. Needs ath11k built with
  ATH11K_NSS_OFFLOAD.
endef

define KernelPackage/nss-diag
  SECTION:=kernel
  CATEGORY:=Kernel modules
  SUBMENU:=Network Devices
  TITLE:=Read-only debug probes for the NSS Wi-Fi offload
  DEPENDS:=@TARGET_qualcommax_ipq807x +kmod-nss-wifi
  FILES:=$(PKG_BUILD_DIR)/nss-diag.ko
endef

define KernelPackage/nss-diag/description
  PPE loss probe (ppestat=), raw physical dumps (rdpa=, dumppa=), the stray-write
  canary and the DIAG-firmware crumb rows (/proc/nss_diag). A debugging aid, never
  loaded in production.
endef

# Build-time checks. Each guards a mistake that compiles, boots and then fails on silicon:
#   check-carves.sh        every pair of reserved-region carves is disjoint
#   check-ath11k-fixes.sh  the host-side ath11k fixes are still in the patch set
# Not run by the build (it needs a UML kernel build): test/run-kunit.sh, the KUnit suite for the
# pure helpers (src/nss_wifi_util.h) and the flow-set hashes of the contract.
#   check-ppe-probe.sh     the PPE pipeline-loss probe in nss-diag is wired end to end
define Build/Configure
	$(CURDIR)/check-carves.sh $(NSS_ABI_H)
	$(CURDIR)/check-ath11k-fixes.sh $(TOPDIR)/package/kernel/mac80211/patches/ath11k
	$(CURDIR)/check-ppe-probe.sh $(CURDIR)/src/nss_diag.c $(CURDIR)/src/ppe_dropcode.h
endef

define Build/Compile
	$(KERNEL_MAKE) M=$(PKG_BUILD_DIR) \
		NSS_ABI_STAMP="$(NSS_ABI_STAMP)" \
		modules
endef

define Build/Prepare
	mkdir -p $(PKG_BUILD_DIR)
	$(CP) ./src/* $(PKG_BUILD_DIR)/
	# The PPE probes read and write the PPE through the in-kernel qca_ppe
	# driver's regmap, using that driver's own register map rather than a
	# second copy of the offsets.  Its header is not exported anywhere, so
	# take it from the target's own source, the way kmod-rtl930x-spi takes
	# the realtek target's.
	$(CP) $(PPE_SRC)/qca_ppe.h $(PKG_BUILD_DIR)/
endef

$(eval $(call KernelPackage,nss-wifi))
$(eval $(call KernelPackage,nss-diag))
