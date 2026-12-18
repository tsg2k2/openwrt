obj-m := nss-wifi.o nss-diag.o
nss-wifi-y := nss_wifi.o nss_wifi_flow.o nss_tables.o nss_own.o nss_exc.o nss_stop.o
nss-diag-y := nss_diag.o

# 6.18 dropped EXTRA_CFLAGS from kbuild (it is gone from scripts/Makefile.lib), so
# the ABI stamp passed that way silently never reached the compiler and nss_mbox.h's
# "unstamped build" fallback baked 0 -- which the rigs then refuse at arm time, on a
# module that built perfectly. ccflags-y is the supported spelling.
ccflags-y += -DNSS_ABI_STAMP=$(NSS_ABI_STAMP)
# NSS_WIFI_DEBUG=1 builds the fault-injection knobs (lanewd_park) into nss-wifi.ko
ccflags-$(NSS_WIFI_DEBUG) += -DCONFIG_NSS_WIFI_DEBUG
