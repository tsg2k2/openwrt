#!/bin/sh
# Old name, kept for firewall configs whose fw4 include was written before the
# sw and hw renderers were merged (a sysupgrade keeps /etc/config/firewall).
exec /usr/libexec/wifi-fastpath.sh
