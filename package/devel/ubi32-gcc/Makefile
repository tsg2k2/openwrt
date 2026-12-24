# SPDX-License-Identifier: GPL-2.0-only
#
# GCC (C only) for the Ubicom32 (UBI32) cores of the IPQ807x NSS: the compiler the NSS Wi-Fi
# firmware is built with (package/firmware/nss-wifi-firmware). The backend is not upstream;
# this is Qualcomm's final ubi32 GCC 8.1 tree. Freestanding: no C library, libgcc only. Host
# only, installed under $(STAGING_DIR_HOSTPKG)/ubi32 beside ubi32-binutils.

include $(TOPDIR)/rules.mk

PKG_NAME:=ubi32-gcc
PKG_VERSION:=8.1.1
PKG_RELEASE:=1

PKG_SOURCE_PROTO:=git
PKG_SOURCE_URL:=https://git.codelinaro.org/clo/external-ubicom/ubi32-gcc.git
PKG_SOURCE_DATE:=2018-08-23
PKG_SOURCE_VERSION:=cbbfc47c6c2246e2d1839400fdf22bb23d25ff2f
PKG_MIRROR_HASH:=143cf45c064092cad4527bd8ee40ae353caceb1683b445cfa5e240533fab03d3

PKG_LICENSE:=GPL-3.0-or-later
PKG_LICENSE_FILES:=COPYING3

HOST_BUILD_DEPENDS:=ubi32-binutils/host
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

define Package/ubi32-gcc
  SECTION:=devel
  CATEGORY:=Development
  TITLE:=GCC for the IPQ807x NSS Ubicom32 cores (host)
  URL:=https://git.codelinaro.org/clo/external-ubicom/ubi32-gcc
  BUILDONLY:=1
endef

define Host/Configure
	mkdir -p $(HOST_BUILD_DIR)/build
	(cd $(HOST_BUILD_DIR)/build && \
		PATH=$(UBI32_PREFIX)/bin:$$$$PATH \
		CC="$(HOSTCC)" CFLAGS="$(UBI32_HOST_CFLAGS)" CXX="$(HOSTCXX)" CXXFLAGS="$(HOST_CXXFLAGS)" \
		LDFLAGS="$(HOST_LDFLAGS)" \
		../configure \
			--target=ubi32-elf \
			--prefix=$(UBI32_PREFIX) \
			--enable-languages=c \
			--without-headers \
			--with-newlib \
			--with-gnu-as \
			--with-gnu-ld \
			--with-gmp=$(STAGING_DIR_HOST) \
			--with-mpfr=$(STAGING_DIR_HOST) \
			--with-mpc=$(STAGING_DIR_HOST) \
			$(GRAPHITE_CONFIGURE) \
			--disable-nls \
			--disable-shared \
			--disable-threads \
			--disable-libssp \
			--disable-libgomp \
			--disable-libquadmath \
			--disable-libatomic \
			--disable-werror \
			MAKEINFO=missing)
endef

define Host/Compile
	+PATH=$(UBI32_PREFIX)/bin:$$$$PATH $(MAKE) $(HOST_JOBS) -C $(HOST_BUILD_DIR)/build \
		all-gcc all-target-libgcc MAKEINFO=missing
endef

define Host/Install
	PATH=$(UBI32_PREFIX)/bin:$$$$PATH $(MAKE) -C $(HOST_BUILD_DIR)/build \
		install-gcc install-target-libgcc MAKEINFO=missing
endef

define Host/Clean
	rm -rf $(UBI32_PREFIX)/bin/ubi32-elf-{cpp,gcc,gcc-8.1.1,gcc-ar,gcc-nm,gcc-ranlib,gcov,gcov-dump,gcov-tool} \
		$(UBI32_PREFIX)/lib/gcc/ubi32-elf $(UBI32_PREFIX)/libexec/gcc/ubi32-elf
	$(call Host/Clean/Default)
endef

$(eval $(call HostBuild))
$(eval $(call BuildPackage,ubi32-gcc))
