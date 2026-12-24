# SPDX-License-Identifier: GPL-2.0-only
#
# Binutils for the Ubicom32 (UBI32) cores of the IPQ807x NSS: the assembler and linker the
# NSS Wi-Fi firmware is built with (package/firmware/nss-wifi-firmware). The backend is not
# upstream; this is Qualcomm's final ubi32 binutils 2.28 tree. Host only, installed under
# $(STAGING_DIR_HOSTPKG)/ubi32 so nothing else on the host sees it.

include $(TOPDIR)/rules.mk

PKG_NAME:=ubi32-binutils
PKG_VERSION:=2.28
PKG_RELEASE:=1

PKG_SOURCE_PROTO:=git
PKG_SOURCE_URL:=https://git.codelinaro.org/clo/external-ubicom/ubi32-binutils-gdb.git
PKG_SOURCE_DATE:=2018-09-04
PKG_SOURCE_VERSION:=eeefdf6126c6393f696ba004d780d8a543a09759
PKG_MIRROR_HASH:=8c3f167c7280319a3419b369c0f0717e99d8040a4aa90d8afa74e912f5467fe6

PKG_LICENSE:=GPL-3.0-or-later
PKG_LICENSE_FILES:=COPYING3

HOST_BUILD_PARALLEL:=1

include $(INCLUDE_DIR)/host-build.mk
include $(INCLUDE_DIR)/package.mk

UBI32_PREFIX:=$(STAGING_DIR_HOSTPKG)/ubi32
# 2018 sources: GCC 14 made these errors, and GCC 15 defaults to C23
UBI32_HOST_CFLAGS:=$(HOST_CFLAGS) -std=gnu17 -Wno-error=implicit-function-declaration -Wno-error=implicit-int \
	-Wno-error=int-conversion -Wno-error=incompatible-pointer-types

ifdef CONFIG_GCC_USE_GRAPHITE
  GRAPHITE_CONFIGURE:= --with-isl=$(STAGING_DIR_HOST)
else
  GRAPHITE_CONFIGURE:= --without-isl --without-cloog
endif

define Package/ubi32-binutils
  SECTION:=devel
  CATEGORY:=Development
  TITLE:=Binutils for the IPQ807x NSS Ubicom32 cores (host)
  URL:=https://git.codelinaro.org/clo/external-ubicom/ubi32-binutils-gdb
  BUILDONLY:=1
endef

define Host/Configure
	mkdir -p $(HOST_BUILD_DIR)/build
	(cd $(HOST_BUILD_DIR)/build && \
		CC="$(HOSTCC)" CFLAGS="$(UBI32_HOST_CFLAGS)" CXX="$(HOSTCXX)" CXXFLAGS="$(HOST_CXXFLAGS)" \
		LDFLAGS="$(HOST_LDFLAGS)" \
		../configure \
			--target=ubi32-elf \
			--prefix=$(UBI32_PREFIX) \
			--disable-gdb \
			--disable-sim \
			--disable-werror \
			--disable-nls \
			--without-zstd \
			MAKEINFO=true)
endef

define Host/Compile
	+$(MAKE) $(HOST_JOBS) -C $(HOST_BUILD_DIR)/build MAKEINFO=true
endef

define Host/Install
	$(MAKE) -C $(HOST_BUILD_DIR)/build install MAKEINFO=true
endef

define Host/Clean
	rm -f $(UBI32_PREFIX)/bin/ubi32-elf-{addr2line,ar,as,c++filt,elfedit,gprof,ld,ld.bfd,nm,objcopy,objdump,ranlib,readelf,size,strings,strip}
	$(call Host/Clean/Default)
endef

$(eval $(call HostBuild))
$(eval $(call BuildPackage,ubi32-binutils))
