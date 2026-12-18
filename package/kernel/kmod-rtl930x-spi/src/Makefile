# -I$(src) lets the compiler find our stub asm/mach-rtl-otto/mach-rtl-otto.h
# in place of the real Realtek MIPS header.
# -DCONFIG_NET_DSA_RTL83XX_EXTERNAL_SPI activates the #ifdef guards in dsa/otto_dsa.c
# that skips the realtek,otto-mdio / realtek,otto-switch DT lookups.
# -I$(src)/include carries the realtek target's <linux/soc/realtek/*.h>,
# which upstream's rtl83xx driver now includes
ccflags-y += -I$(src) -I$(src)/include -DCONFIG_NET_DSA_RTL83XX_EXTERNAL_SPI

# Debug-only: a raw-SPI passthrough cdev (/dev/spidevX.Y) for poking the switch
# from userspace while this driver owns it.  Off by default; uncomment to enable.
#ccflags-y += -DRTL930X_SPI_SPIDEV

obj-m := rtl930x-spi.o rtl930x-otto-table.o rtl930x-otto-mdio.o rtl930x-dsa.o \
         rtl930x-thermal.o

rtl930x-spi-objs    := rtl930x_spi.o pcs-rtl-otto-core.o pcs-rtl-otto-rtl83xx.o \
                       pcs-rtl-otto-rtl93xx.o pcs-rtl-otto-rtl930x.o \
                       pcs-rtl-otto-rtl931x.o mdio-realtek-otto-serdes.o
rtl930x-otto-table-objs := otto_table.o
rtl930x-otto-mdio-objs  := mdio-realtek-otto.o
rtl930x-thermal-objs    := realtek-thermal.o
# its "thermal_hwmon.h" is private to the kernel's drivers/thermal
CFLAGS_realtek-thermal.o += -I$(srctree)/drivers/thermal

rtl930x-dsa-objs    := dsa/otto_dsa.o \
                        dsa/otto_fdb.o      \
                        dsa/otto_mac.o      \
                        dsa/otto_iso.o      \
                        dsa/otto_rma.o      \
                        dsa/otto_qos.o      \
                        dsa/otto_tc.o       \
                        dsa/otto_l2.o       \
                        dsa/otto_l3.o       \
                        dsa/otto_lag.o      \
                        dsa/otto_pie.o      \
                        dsa/otto_stats.o    \
                        dsa/otto_stp.o      \
                        dsa/otto_mirror.o   \
                        dsa/otto_vlan.o     \
                        dsa/otto_storm.o    \
                        dsa/otto_led.o
