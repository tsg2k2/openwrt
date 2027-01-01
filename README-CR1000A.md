# Building OpenWrt for the Verizon CR1000A

This tree builds the CR1000A images, NSS Wi-Fi offload included. Every source, feed and
firmware is pinned, so a build at a given commit uses exactly what that release was built
and tested with.

## Requirements

- A Linux x86-64 build host with OpenWrt's build prerequisites
  ([list per distribution](https://openwrt.org/docs/guide-developer/toolchain/install-buildsystem)).
- Network access during `make download`. Every source, feed and firmware is fetched at a
  pinned commit and checked against its hash.

## Build

From a checkout of this tree:

```
./scripts/feeds update -a
./scripts/feeds install -a
cp cr1000a-nss.diffconfig .config
make defconfig
make download
make -j$(nproc)
```

`cr1000a-nss.diffconfig` is the configuration the release images are built from. Change it
with `make menuconfig` after `make defconfig`. To stamp a version string into the image, set
Global build settings → Image configuration → Version code (`CONFIG_VERSION_CODE`); release
builds set it to the release name.

The images land in `bin/targets/qualcommax/ipq807x/`:

| File | Use |
|---|---|
| `openwrt-qualcommax-ipq807x-verizon_cr1000a-squashfs-sysupgrade.bin` | Upgrade from OpenWrt; keeps the configuration |
| `openwrt-qualcommax-ipq807x-verizon_cr1000a-squashfs-factory.ubi` | Fresh install |
| `openwrt-qualcommax-ipq807x-verizon_cr1000a-initramfs-uImage.itb` | TFTP boot from RAM, without writing flash |
| `openwrt-qualcommax-ipq807x-verizon_cr1000a.manifest` | Package list of the image |

## What the build pulls in

| Part | Comes from |
|---|---|
| NSS Wi-Fi offload firmware | Built from [nss-wifi-firmware](https://github.com/tsg2k2/nss-wifi-firmware) by `package/firmware/nss-wifi-firmware`, with the Ubicom32 cross toolchain built as host packages (`package/devel/ubi32-binutils`, `ubi32-gcc`). The build checks the image against the hash that repository certifies, so a mismatch fails the build instead of producing untested firmware. |
| MoCA driver and firmware | The `mxl` feed, [kmod-phy-mxl371x](https://github.com/tsg2k2/kmod-phy-mxl371x); its `mxl-firmware` package downloads the firmware from [mxl371x-firmware](https://github.com/tsg2k2/mxl371x-firmware). |
| MoCA and NSS pages in LuCI | The `luci_moca` and `luci_nss` feeds: [luci-app-moca](https://github.com/tsg2k2/luci-app-moca), [luci-app-nss](https://github.com/tsg2k2/luci-app-nss). |
| LuCI | The `luci` feed, a [fork](https://github.com/tsg2k2/luci) that adds EEE, green Ethernet and downshift to the device dialog, draws the statistics in the browser and fits the status pages to a phone. |
| Everything else | The OpenWrt feeds, pinned in `feeds.conf.default` to the commits the release was built from. |

## Install

- From OpenWrt: `sysupgrade` with the sysupgrade image.
- Fresh install: the factory image. The initramfs image runs from RAM if you want to try
  the build first.
- The first boot of an installed OpenWrt formats the stock firmware's encrypted data
  partition as `/mnt/data`: what stock kept there is gone, also if you go back to stock.
  The stock slot itself is left alone, and a system running from RAM formats nothing.
- After the first boot, set Network → Firewall → Routing/NAT offloading to **Hardware**.
  The Wi-Fi offload arms about two minutes after boot; its settings are under
  Network → NSS WiFi Offload.

## Defaults that differ from stock OpenWrt

- **Flow control** is off on `wan` and negotiated on `lan1`, `lan2`, `lan10g` and `moca`, so a
  10G host streaming to a 2.5G port is slowed down instead of losing packets.
- **Energy Efficient Ethernet** is off on `lan10g`: with it on, the 10G host often ignored
  the flow control. To turn it on: Network → Interfaces → Devices → lan10g.
- **MoCA** is part of `br-lan`. Its chip joins the coax network when the `moca` port comes up
  and leaves it about ten seconds after the port goes down.
- **MoCA transmit power control** is in mode 2. With it off and the router as network
  coordinator, an adapter that restarts can join without passing traffic.
- **Port queues** are deeper from a gigabit up, so a faster client does not lose packets into
  a 1 Gbit/s WAN. To set a size: Network → NSS WiFi Offload → Priority → Upload buffer.
- **DNS over HTTPS** (`https-dns-proxy`) and the No-IP updater are installed, both off.
