# SPDX-License-Identifier: GPL-2.0-only
#
# The NSS Wi-Fi offload firmware for the IPQ807x NSS cores, built from source with the
# Ubicom32 cross toolchain (ubi32-binutils / ubi32-gcc host packages) against this tree's
# host<->firmware contract (include/linux/soc/qcom/nss_abi*.h). The build must reproduce the
# image the firmware repository certifies (build/release.sha256): a mismatch means the
# contract headers, the toolchain or the source differ from what was tested.

include $(TOPDIR)/rules.mk

PKG_NAME:=nss-wifi-firmware
PKG_RELEASE:=39

PKG_SOURCE_PROTO:=git
PKG_SOURCE_URL:=https://github.com/tsg2k2/nss-wifi-firmware.git
PKG_SOURCE_DATE:=2026-12-16
PKG_SOURCE_VERSION:=41a21a2b084f9870c6d0cf936b03dbd3b086d978
PKG_MIRROR_HASH:=907d7bc7131d0d114a550b7f2b895a670e8bb022e0f456009b1a342596ee3ff1

PKG_LICENSE:=GPL-2.0-only
# mac80211: not to build against (the firmware carries frozen copies of the ath11k layouts it
# lifts), but to check those copies against this tree's ath11k before an image is built
PKG_BUILD_DEPENDS:=ubi32-gcc/host mac80211

include $(INCLUDE_DIR)/kernel.mk
include $(INCLUDE_DIR)/package.mk

# the production image: one for every board (built for the most worker lanes the NSS core holds;
# a board's device tree lists fewer when it has fewer radios, and the other workers park). An ELF
# image with a remoteproc resource table (nss_abi_rsc.h).
NSS_FW_VARIANTS:=wifi
NSS_ABI_DIR:=$(TOPDIR)/target/linux/qualcommax/files/include/linux/soc/qcom

define Package/nss-wifi-firmware
  SECTION:=firmware
  CATEGORY:=Firmware
  TITLE:=NSS Wi-Fi offload firmware for the IPQ807x NSS cores
  DEPENDS:=@TARGET_qualcommax_ipq807x
endef

define Package/nss-wifi-firmware/description
  The firmware the NSS Wi-Fi service (kmod-nss-wifi) runs on an IPQ807x NSS
  core: it reaps the ath11k REO and refill rings, recycles their buffers and injects the
  downlink. Built from source; checked against the certified image hash.
endef

define Build/Compile
	mkdir -p $(PKG_BUILD_DIR)/out
	$(foreach v,$(NSS_FW_VARIANTS), \
		UBI32_TOOLCHAIN=$(STAGING_DIR_HOSTPKG)/ubi32 \
		A11K_TREE=$(wildcard $(KERNEL_BUILD_DIR)/mac80211-regular/backports-*/drivers/net/wireless/ath/ath11k) \
		A11K_REQUIRE=1 \
		NSS_LOADER_SRC=$(TOPDIR)/package/kernel/nss-wifi/src \
		NSS_ABI_H=$(NSS_ABI_DIR)/nss_abi.h \
			sh $(PKG_BUILD_DIR)/build/gen.sh $(PKG_BUILD_DIR)/variants/$(v).def \
				$(PKG_BUILD_DIR)/out/nss-$(v).elf && ) true
	# each image carries today's ABI stamp and its lane count (its manifest), and each is an
	# image the firmware repository certifies
	$(TOPDIR)/package/kernel/nss-wifi/check-blob.sh $(NSS_ABI_DIR)/nss_abi.h \
		$(foreach v,$(NSS_FW_VARIANTS),$(PKG_BUILD_DIR)/out/nss-$(v).elf)
	cd $(PKG_BUILD_DIR)/out && sha256sum -c $(PKG_BUILD_DIR)/build/release.sha256
endef

define Package/nss-wifi-firmware/install
	$(INSTALL_DIR) $(1)/lib/firmware/qcom/ipq8074
	$(INSTALL_DATA) $(foreach v,$(NSS_FW_VARIANTS),$(PKG_BUILD_DIR)/out/nss-$(v).elf) $(1)/lib/firmware/qcom/ipq8074/
endef

$(eval $(call BuildPackage,nss-wifi-firmware))
