# SPDX-License-Identifier: GPL-2.0-only
#
# WLAN.HK 2.12 / 2.13 radio firmware for the IPQ8074 and the QCN9074.
#
# The newest builds in ath11k-firmware / linux-firmware are 2.9.0.1 for both
# chips. On 2.9.0.1-02146 the IPQ8074 radio, once it has sent MU-MIMO frames,
# stops chaining frames to a single client until it is restarted (the channel
# idles 28 % instead of 9 %); 2.12-01460 does not. The 2.12 / 2.13 builds are
# only published in the "testing" directories of this mirror of Qualcomm's
# upstream-wifi-fw repository.

include $(TOPDIR)/rules.mk

PKG_NAME:=ath11k-firmware-hk212
PKG_SOURCE_DATE:=2025-12-11
PKG_SOURCE_VERSION:=573fef3a3cb545bb7ab12b78beb46ec78fe8df70
PKG_MIRROR_HASH:=84f0698652ffef266839d287e932178d5d20cf4177c0612bb539db51529b39f0
PKG_RELEASE:=1

PKG_SOURCE_PROTO:=git
PKG_SOURCE_URL:=https://github.com/qosmio/upstream-wifi-fw.git

PKG_LICENSE_FILES:=Notice.txt

include $(INCLUDE_DIR)/package.mk

RSTRIP:=:
STRIP:=:

IPQ8074_FW:=ath11k-firmware/IPQ8074/hw2.0/testing/2.12/WLAN.HK.2.12-01460-QCAHKSWPL_SILICONZ-1
QCN9074_FW:=ath11k-firmware/QCN9074/hw1.0/testing/2.13/WLAN.HK.2.13-01309-QCAHKSWPL_SILICONZ-1

define Package/ath11k-firmware-hk212/Default
  SECTION:=firmware
  CATEGORY:=Firmware
  URL:=$(PKG_SOURCE_URL)
endef

define Package/ath11k-firmware-ipq8074-hk212
$(Package/ath11k-firmware-hk212/Default)
  TITLE:=IPQ8074 ath11k firmware (WLAN.HK.2.12-01460)
  PROVIDES:=ath11k-firmware-ipq8074
  CONFLICTS:=ath11k-firmware-ipq8074
endef

define Package/ath11k-firmware-qcn9074-hk213
$(Package/ath11k-firmware-hk212/Default)
  TITLE:=QCN9074 ath11k firmware (WLAN.HK.2.13-01309)
  PROVIDES:=ath11k-firmware-qcn9074
  CONFLICTS:=ath11k-firmware-qcn9074
endef

define Build/Compile
endef

define Package/ath11k-firmware-ipq8074-hk212/install
	$(INSTALL_DIR) $(1)/lib/firmware/IPQ8074
	$(INSTALL_DATA) \
		$(PKG_BUILD_DIR)/$(IPQ8074_FW)/q6_fw.* \
		$(PKG_BUILD_DIR)/$(IPQ8074_FW)/m3_fw.* \
		$(PKG_BUILD_DIR)/$(IPQ8074_FW)/Notice.txt \
		$(1)/lib/firmware/IPQ8074/
endef

define Package/ath11k-firmware-qcn9074-hk213/install
	$(INSTALL_DIR) $(1)/lib/firmware/ath11k/QCN9074/hw1.0
	$(INSTALL_DATA) \
		$(PKG_BUILD_DIR)/$(QCN9074_FW)/amss.bin \
		$(PKG_BUILD_DIR)/$(QCN9074_FW)/m3.bin \
		$(1)/lib/firmware/ath11k/QCN9074/hw1.0/
endef

$(eval $(call BuildPackage,ath11k-firmware-ipq8074-hk212))
$(eval $(call BuildPackage,ath11k-firmware-qcn9074-hk213))
