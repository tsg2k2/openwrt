#!/bin/sh
# Fastpath flowtable for WLAN interfaces -- the ONE place that decides whether
# wifi flows go to the kernel software fastpath or to the hardware one.
#
# With flow_offloading_hw=1, fw4 builds a single hardware flowtable and
# keeps wlan netdevs out of it (a plain ath11k vif cannot be hardware-
# offloaded), so wifi traffic would take the full netfilter slowpath. This
# script maintains a second flowtable holding the wlan devices plus the wan
# uplink. Its forward rule runs just before fw4's, so wifi flows are claimed
# here while wired flows fall through to fw4's table: 'flow add' only accepts
# a connection whose resolved ingress devices have hooks in the rule's
# flowtable, which makes the two tables self-classifying.
#
# The table is rendered in one of two modes:
#   sw  wifi_sw_fastpath, a software-only flowtable.
#   hw  wifi_hw_fastpath, an `flags offload` flowtable, while the NSS WiFi
#       offload holds the radios (nss-wifi state: granted) AND qca_ppe takes WiFi flows
#       (wifi_flows=Y): the firmware injects the vifs' LAN->WAN flows into the
#       PPE, so nf_flow_table must drive the vif's ndo_setup_tc instead of the
#       software fastpath. Without wifi_flows qca_ppe refuses the vif's flow
#       block, and an offload flowtable whose bind fails is not created at all.
# At most one of the two exists. They used to be two scripts that each made
# the decision, and when the sw one lost its "hand off to hw" block every fw4
# reload and wlan hotplug re-created the sw table beside the hw one; both
# rules sit at filter - 1, so which table claimed a wifi flow was
# registration order, and the ones the sw table took never reached the PPE.
#
# Runs from a fw4 script include, from a net hotplug hook and from the
# nss-offload service; safe to re-run at any time.
#
# EDITED IN PLACE, NOT RE-CREATED. Deleting the table
# destroys every flow it holds -- with the hw table that is every offloaded WiFi
# PPE flow, re-learned over the next seconds (a throughput dip and flow-set churn)
# -- and this ran on EVERY fw4 reload and every wlan netdev add/remove. Now:
#   - table + flowtable + chain present, same mode, same device set: nothing to do;
#   - same mode, device set differs: add / delete just those devices in one nft
#     transaction (the flowtable's flags are restated, the kernel refuses an update
#     that would change them);
#   - anything else, or the in-place edit failing: re-render the whole table in one
#     nft transaction as before (which keeps the previous state on failure).

SW_TABLE="wifi_sw_fastpath"
HW_TABLE="wifi_hw_fastpath"
WIFI_FLOWS="/sys/module/qca_ppe/parameters/wifi_flows"

exec 1000>/var/lock/wifi-fastpath.lock
flock 1000

drop_tables() {
	nft delete table inet $SW_TABLE 2>/dev/null
	nft delete table inet $HW_TABLE 2>/dev/null
	exit 0
}

[ "$(uci -q get firewall.@defaults[0].flow_offloading_hw)" = "1" ] || drop_tables

if [ "$(cut -d' ' -f1 /sys/bus/platform/drivers/nss-wifi/*/state 2>/dev/null | head -1)" = "granted" ] &&
   [ "$(cat $WIFI_FLOWS 2>/dev/null)" = "Y" ]; then
	table=$HW_TABLE other=$SW_TABLE flags="flags offload" what="hardware"
else
	table=$SW_TABLE other=$HW_TABLE flags="" what="software"
fi

devs=""
for path in /sys/class/net/*; do
	grep -qx 'DEVTYPE=wlan' "$path/uevent" 2>/dev/null || continue
	devs="$devs${devs:+, }\"${path##*/}\""
done

[ -n "$devs" ] || drop_tables

# ★ LATE BRIDGE PORTS (2026-10-28, requirement o). fw4 hooks a bridge's ports into its own
# flowtable when it loads, and a flow routed through the bridge is claimed there (its iif is the
# bridge, not one in @wlan). The AP_VLAN hostapd creates for a 4-address (WDS) station joins
# the bridge later, so the hosts behind the station were never offloaded at all: 0.94 Gbit/s
# uplink at 47 % router CPU, 97 % idle once the port was hooked. Hook such a port into fw4's
# flowtable as its next load would (at hotplug time the AP_VLAN is not a bridge port yet).
#
# A flowtable keeps a hooked name after its device is gone (Linux 6.16+ hooks by name), so
# such a port, once its radio is disabled, stayed in fw4's flowtable until fw4's next load,
# and when the interface came back the kernel hooked it there again by name, so it could not
# join this script's table (one ingress flowtable per device at a priority). The name of a
# wireless interface that no longer exists is taken out of fw4's flowtable here (forum #1479).
wlan_name() { case "$1" in phy[0-9]*-*) return 0 ;; esac; return 1; }
fw4_ft=$(nft list flowtable inet fw4 ft 2>/dev/null)
if [ -n "$fw4_ft" ]; then
	fw4_devs=$(echo "$fw4_ft" | sed -n 's/^[[:space:]]*devices = //p' | tr -d '{}" \t' | tr ',' '\n')
	spec="hook ingress priority filter;"
	echo "$fw4_ft" | grep -q 'flags offload' && spec="$spec flags offload;"
	echo "$fw4_ft" | grep -qw 'counter' && spec="$spec counter;"
	gone=""
	for d in $fw4_devs; do
		case "$d" in *\*) continue ;; esac
		wlan_name "$d" && [ ! -e "/sys/class/net/$d" ] && gone="$gone${gone:+, }\"$d\""
	done
	if [ -n "$gone" ]; then
		nft delete flowtable inet fw4 ft "{ $spec devices = { $gone }; }" 2>/dev/null ||
			logger -t wifi-fastpath "could not take $gone out of fw4's flowtable"
		fw4_ft=$(nft list flowtable inet fw4 ft 2>/dev/null)
		fw4_devs=$(echo "$fw4_ft" | sed -n 's/^[[:space:]]*devices = //p' | tr -d '{}" \t' | tr ',' '\n')
	fi
	late=""
	for path in /sys/class/net/*; do
		d=${path##*/}
		grep -qx 'DEVTYPE=wlan' "$path/uevent" 2>/dev/null || continue
		echo "$fw4_devs" | grep -qx "$d" && continue
		# fw4 hooks <bss>.sta* by prefix (Linux 6.17+), which already covers this port; a
		# second, exact hook for it in the same flowtable is refused (EEXIST)
		covered=0
		for p in $(echo "$fw4_devs" | grep '\*$'); do
			case "$d" in ${p%\*}*) covered=1; break ;; esac
		done
		[ $covered = 1 ] && continue
		[ -e "$path/brport" ] || iw dev "$d" info 2>/dev/null | grep -q 'type AP/VLAN' || continue
		late="$late${late:+, }\"$d\""
	done
	if [ -n "$late" ]; then
		nft add flowtable inet fw4 ft "{ $spec devices = { $late }; }" 2>/dev/null ||
			logger -t wifi-fastpath "could not hook $late into fw4's flowtable"
	fi
fi

. /lib/functions/network.sh
network_get_device wandev wan || wandev=wan

# The wired side: 'flow add' takes a connection only when BOTH of its ingress devices hook
# this table, so it holds every wired device fw4's own flowtable holds, not only the wan.
# A routed WiFi station uplink (requirement h: OpenWrt's wwan, a LAN host forwarded over
# the station) has a LAN port on its other side, which the wan alone never matched.
# ★ ONLY FLOWS WITH A WLAN END (2026-10-19). With every wired device here, a wired-only
# flow has both its devices in this table too, and this rule runs before fw4's: it took
# them all. Harmless in hw mode; in sw mode -- the NSS offload stopped -- every wired flow
# went to this software flowtable instead of fw4's hardware one (10G WAN<->LAN 9.4 ->
# 1.65 Gbit/s). The rule now adds a flow only when its in or out device is a wlan vif
# (the set @wlan, edited in place with the flowtable); fw4 takes the rest.
wired=$(nft list flowtable inet fw4 ft 2>/dev/null | sed -n 's/^[[:space:]]*devices = //p' |
	tr -d '{}"' | tr ',' '\n' | tr -d ' \t' | grep -v '^$')
# fw4 lists the WDS ports of every wireless member as a name prefix (<bss>.sta*, Linux 6.17+).
# Those are wlan ports, not wired ones, and this table already names each one that exists; a
# prefix that covers one of them in the same flowtable makes the kernel refuse the whole table
# (EEXIST), which left WiFi with no fastpath table at all while a 4-address station was associated.
for d in $wired; do
	[ "$d" = "$wandev" ] && continue
	case "$d" in *\*) continue ;; esac
	case " $devs " in *"\"$d\""*) continue ;; esac
	# a wireless interface's name without the interface is not a wired device (#1479)
	wlan_name "$d" && continue
	wiredq="$wiredq, \"$d\""
done

# Free the wlan vifs' ingress hook from the other mode's table first: a device
# can be bound to only one ingress-hook flowtable at a given priority.
nft delete table inet $other 2>/dev/null

# one device name per line, sorted, quotes stripped
dev_lines() {
	echo "$1" | tr ',' '\n' | tr -d '"{} \t' | grep -v '^$' | sort -u
}

# the lines of $1 that are not lines of $2
setminus() {
	printf '%s\n' "$1" | awk -v b="$2" '
		BEGIN { n = split(b, x, "\n"); for (i = 1; i <= n; i++) in_b[x[i]] = 1 }
		$0 != "" && !($0 in in_b)'
}

want=$(dev_lines "$devs, \"$wandev\"$wiredq")
wlan_want=$(dev_lines "$devs")
cur_ft=$(nft list flowtable inet $table ft 2>/dev/null)
if [ -n "$cur_ft" ] && nft list chain inet $table forward 2>/dev/null | grep -q '@wlan' &&
   { [ -z "$flags" ] || echo "$cur_ft" | grep -q 'flags offload'; }; then
	have=$(dev_lines "$(echo "$cur_ft" | sed -n 's/^[[:space:]]*devices = //p')")
	# every quoted name in the listing: nft breaks a long element list over several lines
	wlan_have=$(nft list set inet $table wlan 2>/dev/null | grep -o '"[^"]*"' | tr -d '"' | sort -u)
	[ "$have" = "$want" ] && [ "$wlan_have" = "$wlan_want" ] && exit 0
	add=$(setminus "$want" "$have")
	del=$(setminus "$have" "$want")
	wadd=$(setminus "$wlan_want" "$wlan_have")
	wdel=$(setminus "$wlan_have" "$wlan_want")
	q() { sed 's/.*/"&"/' | tr '\n' ',' | sed 's/,$//'; }
	spec="hook ingress priority filter; ${flags:+$flags;} counter;"
	{
		[ -n "$add" ] && echo "add flowtable inet $table ft { $spec devices = { $(echo "$add" | q) }; }"
		[ -n "$wadd" ] && echo "add element inet $table wlan { $(echo "$wadd" | q) }"
		[ -n "$wdel" ] && echo "delete element inet $table wlan { $(echo "$wdel" | q) }"
		[ -n "$del" ] && echo "delete flowtable inet $table ft { $spec devices = { $(echo "$del" | q) }; }"
	} | nft -f - 2>/dev/null && exit 0
	logger -t wifi-fastpath "in-place device update of $table failed; re-rendering the table"
fi

nft -f - <<EOT
table inet $table
delete table inet $table
table inet $table {
	flowtable ft {
		hook ingress priority filter
		devices = { $devs, "$wandev"$wiredq }
		$flags
		counter
	}

	set wlan {
		type ifname
		elements = { $devs }
	}

	chain forward {
		type filter hook forward priority filter - 1; policy accept;
		meta l4proto { tcp, udp } iifname @wlan flow add @ft comment "wifi $what fastpath"
		meta l4proto { tcp, udp } oifname @wlan flow add @ft comment "wifi $what fastpath"
	}
}
EOT
