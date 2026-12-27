// SPDX-License-Identifier: GPL-2.0-or-later OR MIT
/* Copyright (c) 2026 Julius Bairaktaris <julius@bairaktaris.de> */
/* netfilter flowtable offload for the Qualcomm PPE.
 *
 * The kernel hands us one rule per direction of a connection; each becomes one
 * PPE flow entry, and the two are unrelated as far as this driver is concerned.
 * A rule that rewrites the source address is an SNAT entry, one that rewrites
 * the destination is a DNAT entry, and one that rewrites neither is a plain
 * route. The hardware overlays the SNAT and DNAT fields on the same bits, so a
 * rule that rewrites both is declined and stays in software.
 *
 * Three side tables carry what does not fit in the flow entry: the egress L3
 * interface holds the source MAC and the PPPoE session, the nexthop holds the
 * destination MAC, the egress port, the VLAN tag and the DNAT address, and the
 * public-address table holds the SNAT address. All three are shared between
 * flows that need the same contents and are reference counted.
 */

#include <linux/ath11k_wifi_ft.h>
#include <linux/qca_edma_nss.h>
#include <linux/bitfield.h>
#include <linux/qca_edma.h>
#include <linux/hash.h>
#include <linux/dsa/8021q.h>
#include <linux/if_pppox.h>
#include <linux/if_vlan.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/pci.h>
#include <linux/if_bridge.h>
#include <net/switchdev.h>
#include <linux/jhash.h>
#include <linux/netfilter_bridge.h>
#include <linux/netfilter.h>
#include <linux/ppp_defs.h>
#include <linux/rhashtable.h>
#include <linux/unaligned.h>
#include <net/arp.h>
#include <net/dsa.h>
#include <net/ndisc.h>
#include <net/flow_offload.h>
#include <net/dsfield.h>
#include <net/gso.h>
#include <net/dst_metadata.h>
#include <net/ipv6.h>
#include <linux/netfilter_netdev.h>
#include <net/netfilter/nf_conntrack.h>
#include <net/netfilter/nf_flow_table.h>
#include <net/pkt_cls.h>
#include <net/sch_generic.h>
#include <net/route.h>
#include <net/ip6_route.h>
#include <net/tcp.h>

#include "qca_ppe.h"

/* ---- NSS WiFi fast path: the firmware's flow set, through nss-wifi -------
 *
 * Under the NSS offload the firmware reaps a WiFi client's uplink frame and
 * injects it into the PPE only when the flow is armed in its flow set;
 * everything else it excepts to the host, which is four times slower.
 *
 * Arming a bucket is therefore a promise that a PPE entry exists to catch the
 * injected frame - break it and the flow black-holes on a flow miss. Only this
 * driver knows whether an install succeeded, which is why the decision lives
 * here (measured 2026-09-22: a side channel armed 34 buckets against 6
 * installed entries, and every TCP stream that got one of the other 28 died).
 * What arming means to the firmware - its table, salt, words, hash, 4-way set
 * and write order - is nss-wifi's (release-2 phase 5): it registers the ops in
 * nss_wifi_ppe.h, and with none registered nothing is armed or steered. This
 * driver holds no NSS address and no copy of the firmware contract.
 */
#include <linux/soc/qcom/nss_wifi_ppe.h>

static const struct nss_wifi_ppe_ops __rcu *ppe_nss_ops;
/* the provider's context, passed to every op: set before the ops are published */
static void *ppe_nss_priv;
static DEFINE_MUTEX(ppe_nss_ops_lock);

static void ppe_dl_provider_up(void);

int qca_ppe_nss_register(const struct nss_wifi_ppe_ops *ops, void *priv)
{
	scoped_guard(mutex, &ppe_nss_ops_lock) {
		if (rcu_access_pointer(ppe_nss_ops))
			return -EBUSY;
		ppe_nss_priv = priv;
		rcu_assign_pointer(ppe_nss_ops, ops);
	}
	ppe_dl_provider_up();		/* the steer follows the provider's lanes from here */
	return 0;
}
EXPORT_SYMBOL_GPL(qca_ppe_nss_register);

/* Every caller of an op holds rcu_read_lock(); none runs once this returns. */
void qca_ppe_nss_unregister(const struct nss_wifi_ppe_ops *ops)
{
	guard(mutex)(&ppe_nss_ops_lock);
	if (rcu_access_pointer(ppe_nss_ops) != ops)
		return;
	RCU_INIT_POINTER(ppe_nss_ops, NULL);
	synchronize_rcu();
	ppe_nss_priv = NULL;
}
EXPORT_SYMBOL_GPL(qca_ppe_nss_unregister);


/* NSS WiFi offload: accept flows whose ingress is a WiFi netdev by standing in
 * the bridge's VSI for the switch port they never crossed. Only correct while the
 * NSS firmware is injecting those flows at the CPU port: taken only while an NSS
 * Wi-Fi provider (nss-wifi) is registered. wifi_flows=0 turns it off regardless.
 */
static bool wifi_flows = true;
module_param(wifi_flows, bool, 0644);
MODULE_PARM_DESC(wifi_flows, "install PPE entries for NSS-injected WiFi flows while nss-wifi is loaded (default 1)");

static bool ppe_wifi_flows_on(void)
{
	return READ_ONCE(wifi_flows) && rcu_access_pointer(ppe_nss_ops);
}

/* ---- NSS WiFi downlink steer --------------------------------------------
 *
 * A WAN->client flow whose egress is a WiFi vif is routed to the CPU port
 * instead, with the client's MAC already on it, and a post-routing ACL puts it
 * on PPE_DL_QID, which EDMA hands to the ring the firmware's downlink lane
 * reaps. The lane transmits it to the client; the host never sees it.
 *
 * Everything global is set up when wifi_dl is written, at zero load - on 6.12
 * installing it under the first flow's slow start killed the wired path 3 runs
 * in 4 - and only while the lane is demonstrably reaping (ppe_dl_active()). A
 * watchdog takes it all down again the moment that stops being true: a steered
 * queue nobody reaps black-holes every client flow, and the uplink keeps the
 * flows alive to re-offload into it.
 *
 * Queue 12: 0..11 are the CPU port's three bands of four, which the host's
 * RSS spreads over its rings (steering one stole host traffic on 6.12);
 * 12..15 are scheduled (l0_port0[]) and selected by nothing else. Ring 4 is
 * the one nss-peek stages for DL lane 1 and reserves with qca_edma.
 *
 * Lane n of the NSS Wi-Fi service is EDMA ring 4 + n, fed by queue 12 + n. A
 * lane transmits for one radio, so a client's frames go to the lane of the
 * radio its AP is on: nss-wifi answers that from the vdev tables ath11k
 * publishes (dl_lane), for every AP of the radio (a guest SSID shares its
 * radio's lane: the MAC resolves the peer by destination address and
 * transmits on the peer's vdev). A client whose AP no lane serves stays on
 * the host path.
 */
#define PPE_DL_QID		PPE_CPU_UCAST_QUEUES
#define PPE_DL_RING		4
#define PPE_DL_RINGS		3	/* ring 4 + i for queue 12 + i: two SoC lanes + the QCN9074 lane (2026-09-26) */
#define PPE_DL_GROUP		4	/* q12..q15: every one needs its AC bound */
static_assert(PPE_DL_RINGS <= PPE_DL_GROUP);
/* A static ceiling for the steered queue, so an offer above what the client
 * can take drops there instead of draining the shared buffer pool out from
 * under the host's queues. The field is 11 bits: 2048 wraps to 0 and admits
 * nothing, which is how 6.12 shipped its downlink ceiling for two weeks.
 */
#define PPE_DL_QDEPTH		1024
static_assert(PPE_DL_QDEPTH <= GENMASK(10, 0));	/* PPE_AC_SHARED_CEILING is 11 bits */
#define PPE_DL_RING_Q_WORDS	10	/* one bit per queue, 300 queues */
/* Steer slots. A whole-ring client costs one single-slice ACL entry per (client MAC,
 * ingress port, ring) whatever its addresses (B23); the port split costs up to two per
 * (IPv4 address, port). The ACL has 64 lists x 8 entries = 512, shared with tc/ethtool
 * rules and the small-packet promotion (2): 128 slots take at most 256 of them.
 */
#define PPE_DL_CLIENTS		128
static_assert(PPE_DL_CLIENTS <= S16_MAX);

static bool wifi_dl;
static bool ppe_dl_armed;
static u32 ppe_dl_ac_saved[PPE_DL_GROUP][4];
static u32 ppe_dl_rqmap_saved[PPE_DL_RINGS][PPE_DL_RING_Q_WORDS];
static unsigned int ppe_dl_nrings;	/* lanes nss-wifi staged, at the arm */
static unsigned int ppe_dl_rings;	/* rings the armed steer feeds */

/* One steer rule per client and ingress port, shared by that client's flows: a post-routing
 * MAC_DA rule queueing to its lane, for IPv4 and IPv6 alike -- one slot however many
 * addresses the client uses (privacy addresses, dual stack).
 */
struct ppe_dl_client {
	u8 mac[ETH_ALEN];	/* the key (ppe_acl_nss_dl_add_mac) */
	u8 port;
	s8 lane;		/* the lane serving the client's AP */
	u16 ref;
	struct ppe_acl_group *acl;	/* the rule; with a length bound, the IPv4 one */
	struct ppe_acl_group *acl6;	/* the IPv6 rule of a bounded pair, else NULL */
};

/* The lane serving AP interface @vif (nss-wifi, from ath11k's vdev tables), or -1. Under rcu. */
static int ppe_dl_lane(const struct net_device *vif, const u8 *mac)
{
	const struct nss_wifi_ppe_ops *ops = rcu_dereference(ppe_nss_ops);
	int lane = vif && ops ? ops->dl_lane(ppe_nss_priv, vif->ifindex, mac) : -1;

	return lane < PPE_DL_RINGS ? lane : -1;
}

static struct ppe_dl_client ppe_dl_clients[PPE_DL_CLIENTS];

/* A downlink lane is armed and the radios are granted (nss-wifi's verdict). */
static bool ppe_dl_active(void)
{
	const struct nss_wifi_ppe_ops *ops;
	bool on;

	rcu_read_lock();
	ops = rcu_dereference(ppe_nss_ops);
	on = ops && ops->dl_active(ppe_nss_priv);
	rcu_read_unlock();
	return on;
}

/* Which side of the flow a WiFi netdev is on. Only an INGRESS vif's frames are
 * reaped and injected by the firmware, so only those flows may arm a flow-set
 * bucket; the downlink steer will produce EGRESS flows, which are WiFi too and
 * must never be armed as uplink (6.12 kept that apart with `wifi && snat`).
 */
enum ppe_flow_wifi {
	PPE_FLOW_WIRED,
	PPE_FLOW_WIFI_INGRESS,
	PPE_FLOW_WIFI_EGRESS,
};

struct ppe_flow_data {
	struct ethhdr eth;
	u16 addr_type;
	u8 l4proto;

	__be32 v4_src, v4_dst, v4_src_new, v4_dst_new;
	struct in6_addr v6_src, v6_dst;
	__be16 sport, dport, sport_new, dport_new;

	u16 vlan_id;
	bool vlan_valid;
	u16 ivid;
	/* The tag_8021q ctag a cascaded switch puts on frames it sends us, when
	 * the rule ingresses from one; zero when it does not.
	 */
	u16 casc_ivid;
	enum ppe_flow_wifi wifi;
	/* Routed WiFi -> WiFi (requirement l): an INGRESS flow whose egress is a client of
	 * another vif. It enters at the CPU port and leaves there, for the egress client's lane.
	 */
	bool ww;
	/* The bridge a WiFi-ingress flow's vif belongs to: the frame the NSS
	 * injects is addressed to it, and the proxy port the entry is built on
	 * may not be one of its members (on a cascading board it is the conduit).
	 */
	u8 wifi_mac[ETH_ALEN];
	u32 wifi_mtu;
	int wifi_br_ifindex;	/* that bridge, for the client's neighbour entry */
	struct net *wifi_net;
	u8 casc_mac[ETH_ALEN];
	u32 casc_mtu;
	u16 pppoe_sid;
	bool pppoe_valid;

	struct net_device *odev;
	/* The profile the entry is given; filled only where the flowtable
	 * reports a priority, and zero means DSCP still decides.
	 */
	u8 priority;
};

/* One owner's slot in the NSS flow set: the words it armed and where (a routed flow's
 * entry, or a bridged pair).
 */
struct ppe_fp_state {
	struct nss_wifi_fp nf;	/* the flow's place in the firmware's flow set (nss-wifi's) */
	bool full_counted;	/* counted once in fp_set_full */
};

struct ppe_flow_entry {
	/* What ppe_flow_xmit() reads, first so that it shares a cache line:
	 * the egress, and the tuple every frame of the flow leaves the PPE
	 * with, after translation, source first.
	 */
	u64 xdev;
	/* The device xdev names, by pointer: set with the index and cleared by
	 * the netdev notifier when the device unregisters, before the grace
	 * period its readers are bound by.
	 */
	struct net_device __rcu *xndev;
	unsigned long ct;
	u16 vid;
	u8 xport;
	u8 dscp;
	union {
		__be32 v4[2];
		struct in6_addr v6[2];
	} addr;
	__be16 port[2];
	u8 proto;
	bool v6;

	struct rhash_head node;
	struct list_head list;
	struct flow_block *block;
	unsigned long cookie;
	u32 index;
	u32 words[PPE_FLOW_ENTRY_WORDS_V6];
	u8 nwords;
	u32 hwords[PPE_HOST_ENTRY_WORDS_V6];
	u8 nhwords;
	u8 profile;
	u8 quiet;
	bool sparse;
	struct ppe_fp_state fp;		/* the NSS flow-set slot armed for this entry */
	/* The tuple the bucket is armed from, kept so the stats refresh can arm it
	 * late (installed while FASTPATH_EN=0 / the set unpublished) or once a way
	 * of its full 4-way set frees up (ppe_fp_refresh).
	 */
	bool fp_have;
	struct nss_wifi_fp_tuple fp_t;	/* the pre-NAT tuple the firmware sees */
	/* the WiFi-ingress bridge, for a MAC change on a port-less one */
	int wifi_br_ifindex;
	struct net *wifi_net;
	bool cpu_l3_if;			/* holds the CPU port's L3 interface bind */
	s16 dl_client;			/* ppe_dl_clients[] slot, -1 when not steered */
	/* a steered entry's client, to follow it when it changes AP (roaming) */
	int dl_odev_ifindex;
	struct net *dl_net;
	u8 dl_mac[ETH_ALEN];
	u8 src_if;
	u32 host_index;
	int nexthop;
	int my_mac;
	int l3_if;
	int eg_l3_if;
	int pub_ip;
	int uplink;
	int in_uplink;
	int session;
	struct ppe_vp_flow vpf;
	u8 iport;
	u8 oport;
	u16 ivid;
	u16 ovid;
	u64 packets;
	u64 bytes;
	u64 unread_packets;
	u64 unread_bytes;
	unsigned long last_used;
	struct rcu_head rcu;
};

/* The client's MAC: the neighbour entry of its source address on the bridge it came
 * in on. No valid entry -> the bucket is not armed and the flow's frames keep going
 * through the host (correct, just not fast).
 */
static bool ppe_fp_neigh_mac(const struct ppe_flow_data *data, struct net_device *dev, u8 *mac)
{
	struct neighbour *n;

	if (data->addr_type == FLOW_DISSECTOR_KEY_IPV4_ADDRS)
		n = __ipv4_neigh_lookup_noref(dev, (__force u32)data->v4_src);
	else
		n = __ipv6_neigh_lookup_noref(dev, &data->v6_src);
	if (!n || !(READ_ONCE(n->nud_state) & NUD_VALID))
		return false;
	neigh_ha_snapshot(mac, n, dev);
	return is_valid_ether_addr(mac);
}

/* A WiFi vif that is no bridge's port: routed. The case that matters is a station uplink
 * (requirement h: OpenWrt's wwan); an unbridged AP is the same to everything here. Its own vif
 * stands where an AP's bridge stands. (The vif's iftype lives in cfg80211's wireless_dev,
 * which is mac80211-backports' and not this kernel's: not read here.)
 */
static bool ppe_flow_is_routed_wifi(struct net_device *dev)
{
	return dev && dev->ieee80211_ptr && !netdev_master_upper_dev_get_rcu(dev);
}

/* The source MAC a routed vif's frames carry (the 802.3 SA after decap): the neighbour entry of
 * the route's nexthop toward the flow's source, on the vif. For a station that is the upstream
 * router, whatever host sent the packet; for an unbridged AP's client the source is on-link and
 * the nexthop is the client itself. Under rcu_read_lock.
 */
static bool ppe_fp_gateway_mac(const struct ppe_flow_data *data, struct net_device *dev, u8 *mac)
{
	struct neighbour *n = NULL;

	if (data->addr_type == FLOW_DISSECTOR_KEY_IPV4_ADDRS) {
		struct flowi4 fl4 = { .daddr = data->v4_src, .flowi4_oif = dev->ifindex };
		struct rtable *rt = ip_route_output_key(dev_net(dev), &fl4);

		if (IS_ERR(rt))
			return false;
		if (rt->dst.dev == dev)
			n = __ipv4_neigh_lookup_noref(dev,
						      (__force u32)rt_nexthop(rt, data->v4_src));
		ip_rt_put(rt);
	} else if (IS_ENABLED(CONFIG_IPV6)) {
		struct flowi6 fl6 = { .daddr = data->v6_src, .flowi6_oif = dev->ifindex };
		struct dst_entry *dst = ip6_route_output(dev_net(dev), NULL, &fl6);

		if (!dst->error && dst->dev == dev)
			n = __ipv6_neigh_lookup_noref(dev,
					rt6_nexthop(dst_rt6_info(dst), &data->v6_src));
		dst_release(dst);
	}
	if (!n || !(READ_ONCE(n->nud_state) & NUD_VALID))
		return false;
	neigh_ha_snapshot(mac, n, dev);
	return is_valid_ether_addr(mac);
}

/* The sender's MAC on a bridge (or its VLAN device): the source's own neighbour entry, or,
 * for a source that is not on-link, the router it is reached through. That is a WiFi client
 * routing for hosts behind it -- a station of another OpenWrt (requirement h) whose LAN is
 * routed here via its address: the frames carry the station's MAC, the source has no
 * neighbour entry here, and without the nexthop the flow was never armed (every frame went
 * through the host).
 */
static bool ppe_fp_bridge_mac(const struct ppe_flow_data *data, struct net_device *dev, u8 *mac)
{
	return ppe_fp_neigh_mac(data, dev, mac) || ppe_fp_gateway_mac(data, dev, mac);
}

/* The client's MAC: the neighbour entry of its source address (or of the nexthop toward
 * it) on the bridge it came in on -- or, on a VLAN-filtering bridge, on the VLAN device on
 * top of it that holds the address (br-lan.1). No valid entry -> the bucket is not armed
 * and the flow's frames keep going through the host (correct, just not fast).
 */
static bool ppe_fp_client_mac(const struct ppe_flow_data *data, u8 *mac)
{
	struct net_device *br, *upper;
	struct list_head *iter;
	bool ok = false;

	if (!data->wifi_net)
		return false;
	rcu_read_lock();
	br = dev_get_by_index_rcu(data->wifi_net, data->wifi_br_ifindex);
	if (br && ppe_flow_is_routed_wifi(br)) {
		ok = ppe_fp_gateway_mac(data, br, mac);
	} else if (br) {
		ok = ppe_fp_bridge_mac(data, br, mac);
		if (!ok && br_vlan_enabled(br))
			netdev_for_each_upper_dev_rcu(br, upper, iter)
				if (is_vlan_dev(upper) && ppe_fp_bridge_mac(data, upper, mac)) {
					ok = true;
					break;
				}
	}
	rcu_read_unlock();
	return ok;
}

/* The tuple the firmware sees on the frame it reaps: pre-NAT. Only this fills one, so a flow
 * the firmware does not inject cannot reach ppe_fp_arm() at all.
 */
static bool ppe_fp_uplink_tuple(const struct ppe_flow_data *data,
				struct nss_wifi_fp_tuple *t)
{
	if (data->wifi != PPE_FLOW_WIFI_INGRESS)
		return false;

	memset(t, 0, sizeof(*t));
	if (data->addr_type == FLOW_DISSECTOR_KEY_IPV4_ADDRS) {
		t->src.v4 = data->v4_src;
		t->dst.v4 = data->v4_dst;
	} else if (data->addr_type == FLOW_DISSECTOR_KEY_IPV6_ADDRS) {
		t->src.v6 = data->v6_src;
		t->dst.v6 = data->v6_dst;
		t->v6 = true;
	} else {
		return false;
	}
	if (!ppe_fp_client_mac(data, t->mac))
		return false;
	t->sport = data->sport;
	t->dport = data->dport;
	t->proto = data->l4proto;
	return true;
}

/* What a placement did, for the debugfs counters: armed in another way of its set, or not at
 * all because every way is held by another live flow (counted once per flow).
 */
static void ppe_fp_count(struct qca_ppe_priv *priv, struct ppe_fp_state *st,
			 enum nss_wifi_fp_res r)
{
	if (r == NSS_WIFI_FP_PARTNER) {
		priv->fp_partner++;
	} else if (r == NSS_WIFI_FP_FULL && !st->full_counted) {
		st->full_counted = true;
		priv->fp_set_full++;
	}
}

/* Arm (or re-arm, after a new firmware session) @entry from its stored tuple. */
static void ppe_fp_place_arm(struct qca_ppe_priv *priv, struct ppe_flow_entry *entry)
{
	const struct nss_wifi_ppe_ops *ops;

	rcu_read_lock();
	ops = rcu_dereference(ppe_nss_ops);
	if (ops)
		ppe_fp_count(priv, &entry->fp,
			     ops->fp_arm(ppe_nss_priv, &entry->fp.nf, &entry->fp_t));
	rcu_read_unlock();
}

static void ppe_fp_arm(struct qca_ppe_priv *priv, struct ppe_flow_entry *entry,
		       const struct nss_wifi_fp_tuple *t)
{
	/* kept even when the set cannot take it now: ppe_fp_refresh() arms it later */
	entry->fp_t = *t;
	entry->fp_have = true;
	ppe_fp_place_arm(priv, entry);
}

/* Clear the flow's slot if it still holds its words (nss-wifi compares all four). */
static void ppe_fp_disarm(struct ppe_fp_state *st)
{
	const struct nss_wifi_ppe_ops *ops;

	if (!st->nf.armed)
		return;
	rcu_read_lock();
	ops = rcu_dereference(ppe_nss_ops);
	if (ops)
		ops->fp_disarm(ppe_nss_priv, &st->nf);
	rcu_read_unlock();
}

/* the firmware's hit counter of the flow's slot (a moved count marks the client active) */
static bool ppe_fp_hits(struct ppe_fp_state *st, u32 *hits)
{
	const struct nss_wifi_ppe_ops *ops;
	bool ok = false;

	rcu_read_lock();
	ops = rcu_dereference(ppe_nss_ops);
	if (ops)
		ok = ops->fp_hits(ppe_nss_priv, &st->nf, hits);
	rcu_read_unlock();
	return ok;
}

/* From the stats poll (about once a second per flow), with the PPE entry known present
 * (B34). One installed while the fast path was off or the set unpublished was never armed
 * at all (a refresh REPLACE returns early for an intact entry), and one that found its set
 * full may find a way free now; a new firmware session re-places it (new salt, maybe a new
 * set). A way held by other flows is never stolen back. (The hit counters that keep a flow's
 * Wi-Fi client from aging out are read by ppe_l2p_age, on its own cadence.)
 */
static void ppe_fp_refresh(struct qca_ppe_priv *priv, struct ppe_flow_entry *entry)
{
	if (!entry->fp_have)
		return;
	ppe_fp_place_arm(priv, entry);
}

/* One bound flowtable block. Entries remember which block installed them,
 * because a dying flowtable unbinds from every port before the core flushes
 * its flows - the FLOW_CLS_DESTROY commands never arrive, and the block
 * callback's release, which the core invokes after the last unbind, is the
 * one point where that block's flows are known dead.
 */
struct ppe_flow_block {
	struct list_head list;
	/* NULL from ppe_flow_offload_stop() until a new bind of the block */
	struct qca_ppe_priv *priv;
	struct flow_block *block;
	/* The namespace of the flowtable, which its ingress ifindex is in */
	struct net *net;
};

static const struct rhashtable_params ppe_flow_ht_params = {
	.head_offset = offsetof(struct ppe_flow_entry, node),
	.key_offset = offsetof(struct ppe_flow_entry, cookie),
	.key_len = sizeof(unsigned long),
	.automatic_shrinking = true,
};

/* Reference-counted allocation over one hardware side table. Entries are
 * compared by content so that every flow leaving by the same nexthop, or
 * sourced from the same MAC, shares one slot; without that, the nexthops would
 * run out long before the flow entries do.
 */
static int ppe_res_get(struct ppe_res *tbl, u32 count, const u32 *words,
		       int nwords)
{
	int free_idx = -1;
	u32 i;

	for (i = 0; i < count; i++) {
		if (!tbl[i].refcount) {
			if (free_idx < 0)
				free_idx = i;
			continue;
		}
		if (!memcmp(tbl[i].words, words, nwords * sizeof(*words))) {
			tbl[i].refcount++;
			return i;
		}
	}

	if (free_idx < 0)
		return -ENOSPC;

	memcpy(tbl[free_idx].words, words, nwords * sizeof(*words));
	tbl[free_idx].refcount = 1;

	return free_idx;
}

static bool ppe_res_put(struct ppe_res *tbl, int idx)
{
	if (idx < 0)
		return false;

	return --tbl[idx].refcount == 0;
}

/* The hardware find-or-creates a host entry from the source address, so every
 * flow from one host lands on the same slot and the slot outlives any single
 * flow that referenced it.
 */
static void ppe_host_ref_get(struct qca_ppe_priv *priv, u32 index)
{
	priv->host_ref[index]++;
}

static void ppe_host_ref_put(struct qca_ppe_priv *priv, u32 index)
{
	if (!--priv->host_ref[index])
		ppe_host_del(priv, index);
}

/* The age of the entry in @index, or -ENOENT if the slot no longer holds this
 * flow. Word 0 on its own is not an identity - its host index, protocol and
 * forwarding type are shared by every flow of one client - so a slot the
 * hardware aged out and handed to a sibling would read back as still ours.
 */
static int ppe_flow_entry_age(struct qca_ppe_priv *priv,
			      struct ppe_flow_entry *entry)
{
	u32 w[PPE_FLOW_ENTRY_WORDS_V6];
	u32 age;
	int ret;

	/* Only a read that says the slot is empty means the flow is gone; any
	 * other failure leaves it unknown, and reporting "gone" would strand a
	 * live entry pointing at side-table slots about to be handed on.
	 */
	ret = ppe_flow_entry_read(priv, entry->index, w, entry->nwords);
	if (ret)
		return ret;

	age = FIELD_GET(PPE_FLOW_E_AGE_MASK, w[0]);
	w[0] &= ~PPE_FLOW_E_AGE_MASK;

	if (memcmp(w, entry->words, entry->nwords * sizeof(*w)))
		return -ENOENT;

	return age;
}

static void ppe_tbl_write(struct qca_ppe_priv *priv, u32 reg, const u32 *words,
			  int nwords)
{
	int i;

	for (i = 0; i < nwords; i++)
		regmap_write(priv->regmap, reg + i * 4, words[i]);
}

static void ppe_tbl_clear(struct qca_ppe_priv *priv, u32 reg, int nwords)
{
	int i;

	for (i = 0; i < nwords; i++)
		regmap_write(priv->regmap, reg + i * 4, 0);
}

/* An entry of a multi-word table takes the write to its last word as the
 * commit: a word 0 written on its own is staged and reads back unchanged.
 *
 * MRU is also how an interface is retired: teardown clears the entry, leaving
 * MRU 0, so a frame still matching a flow whose interface is gone fails the
 * MRU check and L3_ROUTE_CTRL decides what happens to it. The driver never
 * writes that register and depends on its reset, which redirects to the CPU;
 * writing it is how teardown would become a black hole.
 */
static void ppe_l3_if_mtu_set(struct qca_ppe_priv *priv, u32 vsi, u32 mtu)
{
	u32 words[PPE_L3_IF_WORDS];
	int i;

	/* A bridge takes an mtu wider than the field holds, and the value that
	 * survives the truncation reads back as a retired interface.
	 */
	mtu = min_t(u32, mtu, FIELD_MAX(PPE_L3_IF_MRU));

	for (i = 0; i < PPE_L3_IF_WORDS; i++)
		regmap_read(priv->regmap, PPE_IN_L3_IF_TBL(vsi) + i * 4,
			    &words[i]);

	words[0] &= ~(PPE_L3_IF_MRU | PPE_L3_IF_MTU);
	words[0] |= FIELD_PREP(PPE_L3_IF_MRU, mtu) |
		    FIELD_PREP(PPE_L3_IF_MTU, mtu);

	ppe_tbl_write(priv, PPE_IN_L3_IF_TBL(vsi), words, PPE_L3_IF_WORDS);
}

/* The egress half of an L3 interface answers the mtu check and nothing else:
 * no route enables and no my-mac bitmap, because no VSI resolves to it.
 */
static void ppe_eg_l3_if_mtu_set(struct qca_ppe_priv *priv, u32 idx, u32 mtu)
{
	u32 words[PPE_L3_IF_WORDS] = {};

	words[0] = FIELD_PREP(PPE_L3_IF_MRU, mtu) |
		   FIELD_PREP(PPE_L3_IF_MTU, mtu);

	ppe_tbl_write(priv, PPE_IN_L3_IF_TBL(idx), words, PPE_L3_IF_WORDS);
}

static void ppe_entry_set_addr6(u32 *words, u32 offset,
				const struct in6_addr *addr)
{
	int i;

	/* The hardware stores the address least significant word first. */
	for (i = 3; i >= 0; i--)
		ppe_entry_set(words, offset + (3 - i) * 32, 32,
			      ntohl(addr->s6_addr32[i]));
}

/* GRE is the one protocol the flowtable offers whose tuple has no ports: the
 * entry keys on the IP protocol instead, which the hardware selects by naming
 * no L4 protocol at all.
 */
static int ppe_flow_proto(u8 l4proto)
{
	switch (l4proto) {
	case IPPROTO_TCP:
		return PPE_FLOW_PROTO_TCP;
	case IPPROTO_UDP:
		return PPE_FLOW_PROTO_UDP;
	case IPPROTO_GRE:
		return PPE_FLOW_PROTO_OTHER;
	default:
		return -EOPNOTSUPP;
	}
}

static int ppe_flow_mangle_eth(const struct flow_action_entry *act,
			       struct ethhdr *eth)
{
	void *dest = (void *)eth + act->mangle.offset;
	const void *src = &act->mangle.val;

	/* The core writes the egress header as mangles at byte offsets into
	 * struct ethhdr, so the destination follows from the offset alone.
	 */
	if (act->mangle.offset > 8)
		return -EOPNOTSUPP;

	if (act->mangle.mask == 0xffff) {
		src += 2;
		dest += 2;
	}

	memcpy(dest, src, act->mangle.mask ? 2 : 4);

	return 0;
}

static int ppe_flow_mangle_ports(const struct flow_action_entry *act,
				 struct ppe_flow_data *data)
{
	u32 val = ntohl(act->mangle.val);

	switch (act->mangle.offset) {
	case 0:
		if (act->mangle.mask == ~htonl(0xffff))
			data->dport_new = cpu_to_be16(val);
		else
			data->sport_new = cpu_to_be16(val >> 16);
		break;
	case 2:
		data->dport_new = cpu_to_be16(val);
		break;
	default:
		return -EOPNOTSUPP;
	}

	return 0;
}

static int ppe_flow_mangle_ipv4(const struct flow_action_entry *act,
				struct ppe_flow_data *data)
{
	__be32 *dest;

	switch (act->mangle.offset) {
	case offsetof(struct iphdr, saddr):
		dest = &data->v4_src_new;
		break;
	case offsetof(struct iphdr, daddr):
		dest = &data->v4_dst_new;
		break;
	default:
		return -EOPNOTSUPP;
	}

	memcpy(dest, &act->mangle.val, sizeof(u32));

	return 0;
}

/* How far below this switch a cascaded switch may sit before its ports stop
 * being named. One hop covers a switch hanging off one of our user ports; the
 * bound only keeps a malformed chain from spinning.
 */
#define PPE_CASCADE_MAX_HOPS 4

/* Name the port of this switch that a flow's netdev is reached through.
 *
 * A board may hang a second switch off one of our user ports - the Verizon
 * CR1000A cascades an RTL9303 off the lan port - and then the flow's ingress
 * or egress netdev is a user port of THAT switch, not of ours. The frame still
 * reaches this switch, on the port carrying the cascaded switch's conduit, so
 * walk the conduit chain up and name that port.
 *
 * Called under rcu_read_lock() for dev_get_by_index_rcu()'s sake.
 */
static int ppe_flow_port_by_cascade(struct qca_ppe_priv *priv,
				    struct net_device *dev, u16 *casc_vid,
				    u8 *casc_mac, u32 *casc_mtu, bool rx)
{
	int hops;

	for (hops = 0; dev && hops < PPE_CASCADE_MAX_HOPS; hops++) {
		struct dsa_port *below;

		if (!dsa_user_dev_check(dev))
			break;

		below = dsa_port_from_netdev(dev);
		if (IS_ERR(below))
			break;

		if (below->ds == &priv->ds)
			return below->index;

		/* The address a cascaded client sends to is the address of
		 * whatever routes for it, which is the bridge the cascaded
		 * port is in - NOT the conduit port of ours the frame arrives
		 * on, whose MAC is its own. The L3 stage only accepts a frame
		 * whose destination matches a MY_MAC entry, so taking the
		 * wrong one here means nothing is ever routed and every packet
		 * falls back to the CPU. Copy it out rather than keeping the
		 * pointer: this walk runs under rcu, the use does not.
		 */
		if (casc_mac && below->bridge && below->bridge->dev) {
			ether_addr_copy(casc_mac, below->bridge->dev->dev_addr);
			*casc_mtu = below->bridge->dev->mtu;
		} else if (casc_mac && !below->bridge) {
			/* A standalone port routes for itself: a WAN moved
			 * onto a LAN port is addressed to that port's MAC.
			 */
			ether_addr_copy(casc_mac, dev->dev_addr);
			*casc_mtu = dev->mtu;
		}

		/* The tag the cascaded switch puts on a frame crossing to us.
		 * Our own ingress has to classify it before the L3 stage will
		 * parse through to the tuple the flow keys on. A standalone
		 * port carries its own standalone VID both ways. A bridged
		 * port's frames go to it in the bridge VID, which the switch
		 * delivers by its FDB (rx false: the port's own VLAN is gone
		 * while it is bridged); toward us (rx) they carry the bridge
		 * VID too, unless the switch names the port they came in on
		 * (the RTL9303 under rtl_otto-8021q copies the port's own VID
		 * into them), and then its standalone VID.
		 *
		 * Without the standalone VID (forum #1446: WAN moved onto
		 * lan1) the entry for a download from the port never matched
		 * the tagged frame. To a wired LAN port that only cost the
		 * hardware path; to a WiFi client the PPE still handed the
		 * frame to the CPU port under the flow's hash, unrouted, and
		 * it went to the client as it came in: every forwarded TCP
		 * connection stalled in its handshake.
		 */
		if (casc_vid && !*casc_vid) {
			unsigned int br = dsa_port_bridge_num_get(below);
			struct net_device *brdev = dsa_port_bridge_dev_get(below);
			u16 pvid;

			/* A VLAN-filtering bridge forwards in its own VLANs, and the cascade's
			 * CPU port is a tagged member of them: an untagged member port's frames
			 * cross tagged with its PVID, not with the tag_8021q bridge VID.
			 */
			if (br && brdev && br_vlan_enabled(brdev)) {
				if (!br_vlan_get_pvid_rcu(dev, &pvid) && pvid)
					*casc_vid = pvid;
			} else if (br) {
				*casc_vid = rx && below->ds->dst->tag_ops->proto ==
					    DSA_TAG_PROTO_RTL_OTTO_8021Q ?
					    dsa_tag_8021q_standalone_vid(below) :
					    dsa_tag_8021q_bridge_vid(br);
			} else if (!brdev) {
				*casc_vid = dsa_tag_8021q_standalone_vid(below);
			}
		}

		dev = dsa_port_to_conduit(below);
	}

	return -EOPNOTSUPP;
}

/* An ifindex names a device only within its namespace, and a port can be
 * moved to another one.
 */
static int ppe_flow_port_by_ifindex_vid(struct qca_ppe_priv *priv,
					struct net *net, int ifindex,
					u16 *casc_vid, u8 *casc_mac,
					u32 *casc_mtu, bool rx)
{
	struct net_device *dev;
	struct dsa_port *dp;
	int port;

	dsa_switch_for_each_user_port(dp, &priv->ds)
		if (dp->user && dp->user->ifindex == ifindex &&
		    net_eq(dev_net(dp->user), net))
			return dp->index;

	rcu_read_lock();
	dev = dev_get_by_index_rcu(net, ifindex);
	port = dev ? ppe_flow_port_by_cascade(priv, dev, casc_vid, casc_mac,
					      casc_mtu, rx) : -EOPNOTSUPP;
	rcu_read_unlock();

	return port;
}

/* Whether a device is one of our switch ports, a cascaded port included. */
static bool ppe_flow_is_port_dev(struct qca_ppe_priv *priv, int ifindex)
{
	u8 mac[ETH_ALEN];
	u32 mtu;
	u16 vid;

	return ppe_flow_port_by_ifindex_vid(priv, &init_net, ifindex, &vid, mac,
					    &mtu, false) >= 0;
}

/* NSS WiFi offload: name a port whose VSI stands in for a WiFi ingress.
 *
 * A flow from a WiFi client never crosses a switch port, which is why the
 * resolver above rejects it. Under the NSS offload the firmware reaps that
 * frame and injects it at the CPU port carrying the bridge's MY_MAC, so the L3
 * stage accepts it and the flow lookup runs - and the identity the entry needs
 * is not a port at all but the VSI the frame classifies into, which is the
 * BRIDGE's. entry->src_if is that VSI, and ppe_flow_ingress_vsi() derives it
 * from any member port, so naming one of ours in the same bridge produces
 * exactly the entry an injected frame matches.
 *
 * Off by default: without the firmware injecting, an entry for traffic the
 * hardware never sees is dead weight, and a published NSS flow-set bucket whose
 * PPE entry is missing black-holes the flow instead (which is what happens with
 * this disabled - see kmod-nss-fastpath).
 */
/* ★ VLAN-FILTERING BRIDGES (requirement l, 2026-10-01). With bridge VLANs the routed device
 * is a VLAN upper of the bridge (br-lan.1), never the bridge itself: look through it to the
 * bridge, which is what holds the WiFi ports. Anything else is returned unchanged.
 */
static struct net_device *ppe_flow_vlan_bridge(struct net_device *dev)
{
	struct net_device *real;

	if (!dev || !is_vlan_dev(dev))
		return dev;
	real = vlan_dev_real_dev(dev);
	return netif_is_bridge_master(real) && br_vlan_enabled(real) ? real : dev;
}

static bool ppe_flow_dev_is_wifi(struct net_device *dev)
{
	struct net_device *wdev;
	bool hit = false;

	dev = ppe_flow_vlan_bridge(dev);
	if (!dev)
		return false;
	if (dev->ieee80211_ptr)
		return true;
	if (!netif_is_bridge_master(dev))
		return false;

	/* A bridged client's flow resolves its ingress to the bridge, because
	 * mac80211 vifs have no ndo_fill_forward_path.
	 */
	for_each_netdev_rcu(dev_net(dev), wdev)
		if (wdev->ieee80211_ptr &&
		    netdev_master_upper_dev_get_rcu(wdev) == dev) {
			hit = true;
			break;
		}

	return hit;
}

static int ppe_flow_wifi_proxy_port(struct qca_ppe_priv *priv, int ifindex,
				    u8 *br_mac, u32 *br_mtu, int *br_ifindex,
				    struct net **br_net)
{
	struct net_device *dev, *br = NULL;
	struct net *net = NULL;
	struct dsa_port *dp;
	int port = -EOPNOTSUPP;

	if (!ppe_wifi_flows_on())
		return -EOPNOTSUPP;

	dsa_switch_for_each_user_port(dp, &priv->ds) {
		if (dp->user) {
			net = dev_net(dp->user);
			break;
		}
	}
	if (!net)
		return -EOPNOTSUPP;

	rcu_read_lock();
	dev = dev_get_by_index_rcu(net, ifindex);
	if (ppe_flow_dev_is_wifi(dev))
		br = dev->ieee80211_ptr ? netdev_master_upper_dev_get_rcu(dev) :
		     ppe_flow_vlan_bridge(dev);
	/* A routed vif -- a station uplink (requirement h) -- has no bridge: the vif is the
	 * identity. Frames come in addressed to its own MAC, and no switch port is in it, so the
	 * proxy port is the CPU port (below), as for a guest SSID's bridge.
	 */
	if (!br && ppe_flow_is_routed_wifi(dev))
		br = dev;
	/* Copied under the lock that found it: br is only compared, never
	 * dereferenced, after this.
	 */
	if (br) {
		ether_addr_copy(br_mac, br->dev_addr);
		*br_mtu = br->mtu;
		*br_ifindex = br->ifindex;
		*br_net = net;
	}
	rcu_read_unlock();

	if (!br)
		return -EOPNOTSUPP;

	/* Any of our ports in that bridge carries its VSI - but on a board that
	 * cascades (the CR1000A hangs an RTL9303 off the lan port) the bridge
	 * holds the CASCADED switch's ports, and ours is their conduit rather
	 * than a member. So take a DSA port from the bridge and walk the conduit
	 * chain the same way an ordinary flow does.
	 *
	 * No casc_vid is collected on purpose: an injected frame never crossed
	 * the cascaded switch, so it carries none of its tags.
	 */
	dsa_switch_for_each_user_port(dp, &priv->ds) {
		if (priv->port_br_dev[dp->index] == br) {
			port = dp->index;
			break;
		}
	}
	if (port >= 0)
		return port;

	rcu_read_lock();
	for_each_netdev_rcu(net, dev) {
		if (netdev_master_upper_dev_get_rcu(dev) != br ||
		    !dsa_user_dev_check(dev))
			continue;
		port = ppe_flow_port_by_cascade(priv, dev, NULL, NULL, NULL, false);
		if (port >= 0)
			break;
	}
	rcu_read_unlock();

	/* A bridge holding none of our ports - a guest SSID's own bridge - still gets
	 * an identity: the injected frame never enters on a switch port anyway, the
	 * entry names the CPU port's WiFi L3 interface (ppe_flow_alloc_wifi_ingress),
	 * and what it may reach is decided by the flowtable, which only offers flows
	 * the firewall accepted.
	 */
	if (port < 0)
		port = QCA_PPE_CPU_PORT;

	return port;
}

/* Whether the uplink's VLAN, if it has one, is the single 802.1Q tag that the
 * switch side builds and matches: the uplink this driver sets up keys on the
 * C-tag VID and pushes a C-tag, and a flow whose tag is another protocol stays
 * in software (ppe_flow_offload_replace()).
 */
static bool ppe_flow_ul_ctag(const struct qca_ppe_priv *priv)
{
	return !priv->ul_vid || priv->ul_tpid == htons(ETH_P_8021Q);
}

/* A flowtable flow ends at the first device of its path with a qdisc or a tc
 * hook, which on a shaped uplink is the WAN's L3 device: the shaper's
 * redirect sits there, in a clsact that ends both directions of the flow.
 * The PPE shapes that uplink's flows itself, through the shaper devices, so
 * such a flow is still built whole in hardware, from the port, VLAN, session
 * and addresses the driver keeps for the uplink; a direction without a
 * shaper is forwarded at line rate (ppe_flow_shape()). Without a shaper of
 * this driver the qdisc on that device is someone else's, and the flow stays
 * in software to pass it. The device is the one ppe_flow_shaper_path()
 * resolves the uplink from.
 */
static bool ppe_flow_uplink_dev(struct qca_ppe_priv *priv, int ifindex)
{
	lockdep_assert_held(&priv->flow_lock);

	return ifindex && ifindex == (priv->uplink_dev ?: priv->ul_shaper) &&
	       priv->ul_port >= 0 && ppe_flow_ul_ctag(priv) &&
	       (priv->ul_shaper || priv->dl_shaper);
}

/* The L3 interface an untagged frame of the port resolves: its VSI's for a
 * bridged port, and for a port outside every bridge an interface of its own,
 * which the port is bound to or, while it carries a tagged uplink, its private
 * untagged VSI names (ppe_port_l3_if_update()).
 */
static u32 ppe_port_l3_if(struct qca_ppe_priv *priv, int port)
{
	if (priv->port_br_dev[port])
		return priv->port_vsi[port];

	return PPE_PORT_L3_IF(port);
}

/* Which of our addresses an ingress L3 interface accepts. Accepting all of
 * them (as this driver once did, "the table only holds our own addresses") has
 * an interface route frames addressed to an address that belongs to another:
 * on a board whose WAN and cascaded switch are both standalone ports, the PPE
 * routed whatever a LAN host sent br-lan's address on such an interface - IPv6
 * neighbour discovery, DNS to the router - which it cannot, and it punted them
 * without the cascade's tag for its tagger to drop (silicon 2026-09-22).
 */
static u32 ppe_l3_if_mac_bitmap(struct qca_ppe_priv *priv, u32 l3_if)
{
	u32 bitmap = 0;
	int i;

	for (i = 0; i < PPE_MY_MAC_ENTRIES; i++)
		if (priv->l3_if_mac_ref[l3_if][i])
			bitmap |= BIT(i);

	return bitmap;
}

static void ppe_l3_if_mac_bitmap_write(struct qca_ppe_priv *priv, u32 l3_if)
{
	u32 words[PPE_L3_IF_WORDS];
	int i;

	for (i = 0; i < PPE_L3_IF_WORDS; i++)
		regmap_read(priv->regmap, PPE_IN_L3_IF_TBL(l3_if) + i * 4,
			    &words[i]);
	words[1] &= ~PPE_L3_IF_MAC_BITMAP;
	words[1] |= FIELD_PREP(PPE_L3_IF_MAC_BITMAP,
			       ppe_l3_if_mac_bitmap(priv, l3_if));
	ppe_tbl_write(priv, PPE_IN_L3_IF_TBL(l3_if), words, PPE_L3_IF_WORDS);
}

/* A port's own interface is programmed for the switch's lifetime, a VSI's
 * while it has users; until then ppe_l3_if_route_init() writes the bitmap.
 */
static bool ppe_l3_if_live(struct qca_ppe_priv *priv, u32 l3_if)
{
	return l3_if >= PPE_VSI_MAX || priv->l3_if_ref[l3_if];
}

/* Take and drop an ingress L3 interface's use of one MY_MAC entry. */
static void ppe_l3_if_mac_get(struct qca_ppe_priv *priv, u32 l3_if, int my_mac)
{
	if (!priv->l3_if_mac_ref[l3_if][my_mac]++ && ppe_l3_if_live(priv, l3_if))
		ppe_l3_if_mac_bitmap_write(priv, l3_if);
}

static void ppe_l3_if_mac_put(struct qca_ppe_priv *priv, u32 l3_if, int my_mac)
{
	if (!--priv->l3_if_mac_ref[l3_if][my_mac] && ppe_l3_if_live(priv, l3_if))
		ppe_l3_if_mac_bitmap_write(priv, l3_if);
}

/* An ingress L3 interface that routes, accepts the addresses its users hold,
 * and hands an expiring TTL to the CPU.
 */
static void ppe_l3_if_route_init(struct qca_ppe_priv *priv, u32 idx, u32 mtu)
{
	regmap_write(priv->regmap, PPE_IN_L3_IF_TBL(idx),
		     PPE_L3_IF_IPV4_ROUTE_EN | PPE_L3_IF_IPV6_ROUTE_EN);
	regmap_write(priv->regmap, PPE_IN_L3_IF_TBL(idx) + 4,
		     FIELD_PREP(PPE_L3_IF_TTL_EXCEED_CMD,
				PPE_L3_IF_TTL_EXCEED_TO_CPU) |
		     FIELD_PREP(PPE_L3_IF_MAC_BITMAP,
				ppe_l3_if_mac_bitmap(priv, idx)));
	ppe_l3_if_mtu_set(priv, idx, mtu);
}

/* A VSI's ingress interface, numbered as the VSI, is programmed with the first
 * user and cleared with the last.
 */
static void ppe_l3_if_get(struct qca_ppe_priv *priv, u32 l3_if, u32 mtu)
{
	if (priv->l3_if_ref[l3_if]++)
		return;

	ppe_l3_if_route_init(priv, l3_if, mtu);
	regmap_write(priv->regmap, PPE_L3_VSI_TBL(l3_if),
		     PPE_L3_VSI_IF_VALID | FIELD_PREP(PPE_L3_VSI_IF_INDEX, l3_if));
}

static void ppe_l3_if_put(struct qca_ppe_priv *priv, u32 l3_if)
{
	if (--priv->l3_if_ref[l3_if])
		return;

	regmap_write(priv->regmap, PPE_L3_VSI_TBL(l3_if), 0);
	ppe_tbl_clear(priv, PPE_IN_L3_IF_TBL(l3_if), PPE_L3_IF_WORDS);
}

/**
 * ppe_flow_port_l3_if_init - program a user port's own L3 interface
 * @priv: the switch
 * @port: the user port, outside every bridge
 *
 * The interface stays programmed for the switch's lifetime, so no window
 * exists in which a standalone port's frames resolve another interface;
 * ppe_flow_port_l3_if_mtu() keeps its mtu.
 */
void ppe_flow_port_l3_if_init(struct qca_ppe_priv *priv, int port)
{
	lockdep_assert_held(&priv->vlan_lock);

	ppe_l3_if_route_init(priv, PPE_PORT_L3_IF(port), ETH_DATA_LEN + ETH_HLEN);
	ppe_port_l3_if_set(priv, port, true);
}

/**
 * ppe_flow_port_l3_if_mtu - follow a user port's mtu on its own L3 interface
 * @priv: the switch
 * @port: the user port
 * @mtu: the port's new mtu
 */
void ppe_flow_port_l3_if_mtu(struct qca_ppe_priv *priv, int port, int mtu)
{
	guard(mutex)(&priv->vlan_lock);

	ppe_l3_if_mtu_set(priv, PPE_PORT_L3_IF(port), mtu + ETH_HLEN);
}

static int ppe_flow_ingress_l3_if(struct qca_ppe_priv *priv, int iport,
				  u16 vid);

static unsigned long ppe_port_tagged_uplinks(struct qca_ppe_priv *priv,
					     int port)
{
	unsigned long mask = 0;
	int i;

	for (i = 0; i < PPE_PPPOE_SESSIONS; i++)
		if (priv->uplink[i].ref && priv->uplink[i].port == port &&
		    priv->uplink[i].vid)
			mask |= BIT(i);

	return mask;
}

/**
 * ppe_port_l3_if_update - resolve a port's untagged frames to its interface
 * @priv: the switch
 * @port: the user port
 *
 * A bound port interface (L3_VP_PORT_TBL) wins over the interface of the VSI
 * a VLAN translation rule classifies a frame into, so a bound port would key
 * every frame of its tagged uplinks on its own interface, where none of their
 * flows is. Only the PPPoE session entry, which names its interface, is
 * resolved ahead of it. A standalone port that carries a tagged uplink is
 * therefore unbound, and its untagged frames are classified into a VSI of
 * their own whose L3_VSI_TBL entry names the port's interface: they keep
 * resolving the interface their flows and an untagged PPPoE session are keyed
 * on, and the tagged ones resolve their uplink's. A port without a tagged
 * uplink stays bound in VSI 0 and holds no VSI. While the port stays outside
 * a bridge, each switch-over is ordered so that its untagged frames resolve
 * the port's interface throughout.
 *
 * Return: 0, or -ENOSPC when no VSI is left; the port is then bound, and the
 * frames of its tagged uplinks resolve its own interface.
 */
static int ppe_port_l3_if_update(struct qca_ppe_priv *priv, int port)
{
	bool standalone = !priv->port_br_dev[port];
	bool own = standalone && ppe_port_tagged_uplinks(priv, port);
	u32 vsi = priv->port_untag_vsi[port];
	int ret = 0;

	lockdep_assert_held(&priv->vlan_lock);

	if (own && !vsi) {
		ret = ppe_vsi_alloc(priv);
		if (ret >= 0) {
			vsi = ret;
			ppe_vsi_member_set(priv, vsi,
					   BIT(port) | BIT(QCA_PPE_CPU_PORT));
			regmap_write(priv->regmap, PPE_L3_VSI_TBL(vsi),
				     PPE_L3_VSI_IF_VALID |
				     FIELD_PREP(PPE_L3_VSI_IF_INDEX,
						PPE_PORT_L3_IF(port)));
			ppe_port_vsi_set(priv, port, vsi);
			priv->port_untag_vsi[port] = vsi;
			ret = 0;
		} else {
			own = false;
		}
	}

	ppe_port_l3_if_set(priv, port, standalone && !own);

	if (!own && vsi) {
		ppe_port_vsi_set(priv, port, priv->port_vsi[port]);
		regmap_write(priv->regmap, PPE_L3_VSI_TBL(vsi), 0);
		ppe_vsi_free(priv, vsi);
		priv->port_untag_vsi[port] = 0;
	}

	return ret;
}

static int ppe_uplink_find(struct qca_ppe_priv *priv, int port, u16 vid)
{
	int i;

	for (i = 0; i < PPE_PPPOE_SESSIONS; i++)
		if (priv->uplink[i].ref && priv->uplink[i].port == port &&
		    priv->uplink[i].vid == vid)
			return i;

	return -ENOENT;
}

/* Make an uplink route its ingress traffic in hardware, so the download
 * direction of an offloaded connection reaches the flow lookup on its inner
 * tuple.
 *
 * A dedicated VSI keeps a tagged uplink out of any L2 domain: the ingress VLAN
 * is classified into it with the 802.1Q tag stripped, and the VSI carries a
 * routing L3 interface holding the router's MAC. A frame that misses the flow
 * table is still forwarded to the CPU, with the tag the hardware stripped
 * re-added on that path, so the software stack sees on-wire frames throughout.
 * The MRU leaves room for the tag and a PPPoE header whether or not either is
 * there. An untagged uplink, which only PPPoE makes, has no VSI of its own.
 */
static void ppe_uplink_put(struct qca_ppe_priv *priv, int i);

static int ppe_uplink_get(struct qca_ppe_priv *priv, int port, u16 vid,
			  const u8 *mac, u32 mtu)
{
	u32 words[PPE_MY_MAC_WORDS] = {};
	struct ppe_uplink *up;
	int i, vsi = -1, l3_if, xlt = -1, ret;

	i = ppe_uplink_find(priv, port, vid);
	if (i >= 0) {
		priv->uplink[i].ref++;
		return i;
	}

	for (i = 0; i < PPE_PPPOE_SESSIONS && priv->uplink[i].ref; i++)
		;
	if (i == PPE_PPPOE_SESSIONS)
		return -ENOSPC;
	up = &priv->uplink[i];

	/* The translation rule shares one table with the bridge VLANs, so its
	 * index comes from the allocator they share.
	 */
	if (vid) {
		xlt = ppe_xlt_idx_alloc(priv);
		if (xlt < 0)
			return xlt;
	}

	if (vid) {
		vsi = ppe_vsi_alloc(priv);
		if (vsi < 0) {
			ret = vsi;
			goto err_xlt;
		}
		ppe_vsi_member_set(priv, vsi,
				   BIT(port) | BIT(QCA_PPE_CPU_PORT));
		l3_if = vsi;
	} else {
		/* Nothing tells the port's untagged frames apart, and the
		 * flowtable's key does not say which of its flows came in
		 * over PPPoE: the session routes on the interface the port's
		 * other untagged frames resolve, so that every flow from the
		 * port is keyed on the one interface its frames reach.
		 */
		l3_if = ppe_flow_ingress_l3_if(priv, port, 0);
		if (l3_if < 0)
			return l3_if;
		if (l3_if < PPE_VSI_MAX)
			ppe_l3_if_get(priv, l3_if,
				      priv->port_br_dev[port]->mtu + ETH_HLEN);
	}

	ppe_entry_set(words, PPE_MY_MAC_ADDR_OFF, PPE_MY_MAC_ADDR_LEN,
		      ether_addr_to_u64(mac));
	ppe_entry_set(words, PPE_MY_MAC_VALID_OFF, PPE_MY_MAC_VALID_LEN, 1);
	ret = ppe_res_get(priv->my_mac, PPE_MY_MAC_ENTRIES, words,
			  PPE_MY_MAC_WORDS);
	if (ret < 0)
		goto err_l3_if;
	up->mymac = ret;
	if (priv->my_mac[ret].refcount == 1)
		ppe_tbl_write(priv, PPE_MY_MAC_TBL(ret), words, PPE_MY_MAC_WORDS);

	/* Only the uplink's own address: see ppe_l3_if_mac_bitmap(). */
	ppe_l3_if_mac_get(priv, l3_if, up->mymac);
	if (vid) {
		ppe_l3_if_route_init(priv, vsi,
				     mtu + VLAN_ETH_HLEN + PPPOE_SES_HLEN);
		regmap_write(priv->regmap, PPE_L3_VSI_TBL(vsi),
			     PPE_L3_VSI_IF_VALID |
			     FIELD_PREP(PPE_L3_VSI_IF_INDEX, vsi));
	}

	if (vid) {
		/* The L3 stage does not parse through a residual 802.1Q tag:
		 * a PPPoE session is only recognised, and the inner tuple
		 * only reaches the flow lookup, once the rule also strips the
		 * tag. The hardware re-adds it toward the CPU (below), so a
		 * frame that misses the flow table still reaches the software
		 * stack in its on-wire form. Action and re-tag are in place
		 * before the rule goes live.
		 */
		regmap_write(priv->regmap, PPE_XLT_ACTION_TBL(xlt),
			     FIELD_PREP(PPE_XLT_CVID_CMD, PPE_XLT_CVID_DEL));
		regmap_write(priv->regmap, PPE_XLT_ACTION_W1(xlt),
			     PPE_XLT_VSI_CMD | FIELD_PREP(PPE_XLT_VSI, vsi));

		/* An egress translation rule, keyed on the VSI, puts the tag
		 * back on everything leaving toward the CPU port. Nothing else
		 * uses the egress table, so the ingress index names its entry
		 * too rather than needing a second allocator.
		 */
		regmap_write(priv->regmap, PPE_EG_XLT_ACTION(xlt),
			     FIELD_PREP(PPE_EG_XLT_CVID_CMD,
					PPE_EG_XLT_CVID_ADD) |
			     FIELD_PREP(PPE_EG_XLT_CVID, vid));
		regmap_write(priv->regmap, PPE_EG_XLT_ACTION_W1(xlt), 0);
		regmap_write(priv->regmap, PPE_EG_XLT_RULE(xlt),
			     PPE_EG_XLT_VALID |
			     FIELD_PREP(PPE_EG_XLT_PORT_BMP,
					BIT(QCA_PPE_CPU_PORT)) |
			     PPE_EG_XLT_VSI_INCL |
			     FIELD_PREP(PPE_EG_XLT_VSI, vsi) |
			     PPE_EG_XLT_VSI_VALID |
			     FIELD_PREP(PPE_EG_XLT_SKEY_FMT,
					PPE_XLT_SKEY_UNTAGGED));
		regmap_write(priv->regmap, PPE_EG_XLT_RULE_W1(xlt),
			     FIELD_PREP(PPE_EG_XLT_CKEY_FMT,
					PPE_XLT_SKEY_UNTAGGED));

		/* The frame-format fields are match bitmaps: a zero matches no
		 * frame at all. The uplink is single (C-)tagged, so the S-tag
		 * side must accept the untagged format for the rule to hit.
		 */
		regmap_write(priv->regmap, PPE_XLT_RULE_TBL(xlt),
			     PPE_XLT_VALID |
			     FIELD_PREP(PPE_XLT_PORT_BMP, BIT(port)) |
			     FIELD_PREP(PPE_XLT_SKEY_FMT,
					PPE_XLT_SKEY_UNTAGGED));
		regmap_write(priv->regmap, PPE_XLT_RULE_W1(xlt),
			     FIELD_PREP(PPE_XLT_CKEY_FMT_1,
					PPE_XLT_CKEY_TAGGED >> 1) |
			     PPE_XLT_CKEY_VID_INCL |
			     FIELD_PREP(PPE_XLT_CKEY_VID, vid));
		regmap_write(priv->regmap, PPE_XLT_RULE_TBL(xlt) + 8, 0);
	}

	up->ref = 1;
	up->port = port;
	up->vid = vid;
	up->vsi = vsi;
	up->l3_if = l3_if;
	up->xlt = xlt;

	if (vid) {
		ret = ppe_port_l3_if_update(priv, port);
		if (ret) {
			ppe_uplink_put(priv, i);
			return ret;
		}
	}

	return i;

err_l3_if:
	if (vid)
		ppe_vsi_free(priv, vsi);
	else if (l3_if < PPE_VSI_MAX)
		ppe_l3_if_put(priv, l3_if);
err_xlt:
	if (xlt >= 0)
		ppe_xlt_idx_free(priv, &xlt);
	return ret;
}

/* An untagged uplink shares the interface the port's untagged frames resolve,
 * which outlives it: stop terminating PPPoE there once no untagged uplink of a
 * port that resolves it is left.
 */
static void ppe_uplink_pppoe_end(struct qca_ppe_priv *priv,
				 const struct ppe_uplink *up)
{
	u32 w[PPE_L3_IF_WORDS];
	int i;

	for (i = 0; i < PPE_PPPOE_SESSIONS; i++)
		if (priv->uplink[i].ref && !priv->uplink[i].vid &&
		    priv->uplink[i].l3_if == up->l3_if)
			return;

	for (i = 0; i < PPE_L3_IF_WORDS; i++)
		regmap_read(priv->regmap, PPE_IN_L3_IF_TBL(up->l3_if) + i * 4,
			    &w[i]);
	w[1] &= ~PPE_L3_IF_PPPOE_EN;
	ppe_tbl_write(priv, PPE_IN_L3_IF_TBL(up->l3_if), w, PPE_L3_IF_WORDS);
}

static void ppe_uplink_put(struct qca_ppe_priv *priv, int i)
{
	struct ppe_uplink *up = &priv->uplink[i];
	int xlt = up->xlt;

	if (--up->ref)
		return;

	if (xlt >= 0) {
		/* Ingress first: the egress rule is what puts the tag back on
		 * a frame the ingress rule stripped, so taking it down first
		 * would surface stripped frames on the port device. Within the
		 * ingress rule the allocator clears the three key words before
		 * the action's, since a key left live over a zeroed action
		 * blackholes every frame it matches.
		 */
		ppe_xlt_idx_free(priv, &up->xlt);
		regmap_write(priv->regmap, PPE_EG_XLT_RULE(xlt), 0);
		regmap_write(priv->regmap, PPE_EG_XLT_RULE_W1(xlt), 0);
		regmap_write(priv->regmap, PPE_EG_XLT_ACTION(xlt), 0);
		regmap_write(priv->regmap, PPE_EG_XLT_ACTION_W1(xlt), 0);
	}
	ppe_l3_if_mac_put(priv, up->l3_if, up->mymac);
	if (up->vid) {
		regmap_write(priv->regmap, PPE_L3_VSI_TBL(up->vsi), 0);
		ppe_tbl_clear(priv, PPE_IN_L3_IF_TBL(up->vsi), PPE_L3_IF_WORDS);
	} else {
		ppe_uplink_pppoe_end(priv, up);
		if (up->l3_if < PPE_VSI_MAX)
			ppe_l3_if_put(priv, up->l3_if);
	}
	if (ppe_res_put(priv->my_mac, up->mymac))
		ppe_tbl_clear(priv, PPE_MY_MAC_TBL(up->mymac),
			      PPE_MY_MAC_WORDS);
	if (up->vid) {
		ppe_vsi_free(priv, up->vsi);
		ppe_port_l3_if_update(priv, up->port);
	}
}

/* Recognise a PPPoE session on its uplink, so the header is parsed through to
 * the inner IP. A re-dialled session has a new id and gets an entry of its own;
 * the old one goes with the last flow that used it. The uplink terminates PPPoE
 * from its first session on. Like the kernel's session lookup, the entry
 * matches only frames from the server's address.
 */
static int ppe_pppoe_session_get(struct qca_ppe_priv *priv, int up, u16 sid,
				 const u8 *smac)
{
	int port = priv->uplink[up].port;
	u32 l3_if = priv->uplink[up].l3_if;
	u32 w[PPE_L3_IF_WORDS];
	int i, free = -1;

	for (i = 0; i < PPE_PPPOE_SESSIONS; i++) {
		struct ppe_pppoe_session *s = &priv->pppoe[i];

		if (!s->ref) {
			if (free < 0)
				free = i;
			continue;
		}
		if (s->sid != sid || priv->uplink[s->uplink].port != port ||
		    !ether_addr_equal(s->smac, smac))
			continue;
		/* The same id on another VLAN of the port would match the
		 * same entry.
		 */
		if (s->uplink != up)
			return -ENOSPC;
		s->ref++;
		return i;
	}

	if (free < 0)
		return -ENOSPC;

	for (i = 0; i < PPE_L3_IF_WORDS; i++)
		regmap_read(priv->regmap, PPE_IN_L3_IF_TBL(l3_if) + i * 4,
			    &w[i]);
	w[1] |= PPE_L3_IF_PPPOE_EN;
	ppe_tbl_write(priv, PPE_IN_L3_IF_TBL(l3_if), w, PPE_L3_IF_WORDS);

	priv->pppoe[free].ref = 1;
	priv->pppoe[free].sid = sid;
	priv->pppoe[free].uplink = up;
	ether_addr_copy(priv->pppoe[free].smac, smac);
	regmap_write(priv->regmap, PPE_PPPOE_SESSION(free),
		     FIELD_PREP(PPE_PPPOE_SESSION_ID, sid) |
		     FIELD_PREP(PPE_PPPOE_SESSION_PORT_BMP, BIT(port)) |
		     FIELD_PREP(PPE_PPPOE_SESSION_L3_IF, l3_if));
	regmap_write(priv->regmap, PPE_PPPOE_SESSION_EXT1(free),
		     get_unaligned_be32(smac));
	regmap_write(priv->regmap, PPE_PPPOE_SESSION_EXT(free),
		     PPE_PPPOE_EXT_L3_IF_VALID | PPE_PPPOE_EXT_UC_VALID |
		     PPE_PPPOE_EXT_SMAC_VALID |
		     FIELD_PREP(PPE_PPPOE_EXT_SMAC_LO,
				get_unaligned_be16(smac + 4)));

	return free;
}

static void ppe_pppoe_session_put(struct qca_ppe_priv *priv, int i)
{
	if (--priv->pppoe[i].ref)
		return;

	regmap_write(priv->regmap, PPE_PPPOE_SESSION(i), 0);
	regmap_write(priv->regmap, PPE_PPPOE_SESSION_EXT(i), 0);
	regmap_write(priv->regmap, PPE_PPPOE_SESSION_EXT1(i), 0);
}

/* A port's PVID only classifies while the bridge enforces its VLANs; until
 * then the bridge VLANs are recorded and name no port.
 */
static u16 ppe_port_pvid(struct qca_ppe_priv *priv, int port)
{
	return priv->vlan_filtering & BIT(port) ? priv->port_pvid[port] : 0;
}

/* The L3 interface the ingress classification gives this rule's packets - the
 * routing domain the flow belongs to, and the one ingress identifier its
 * hardware entry can carry. A domain that cannot be named is declined rather
 * than encoded as the bare tuple, which would let the flow forward traffic
 * from another VLAN.
 */
static int ppe_flow_ingress_l3_if(struct qca_ppe_priv *priv, int iport,
				  u16 vid)
{
	struct qca_ppe_vlan_entry *vlan;

	lockdep_assert_held(&priv->vlan_lock);

	/* A VLAN-filtering bridge classifies a tagged frame into its VLAN's
	 * VSI and an untagged one into the PVID's, so the port's own
	 * interface answers only without either.
	 */
	if (!vid)
		vid = ppe_port_pvid(priv, iport);
	if (!vid)
		return ppe_port_l3_if(priv, iport);
	if (!priv->port_br_dev[iport])
		return -EOPNOTSUPP;

	vlan = ppe_vlan_find(priv, priv->port_br_dev[iport], vid);

	return vlan && (vlan->ports & priv->vlan_filtering & BIT(iport)) ?
	       (int)vlan->vsi : -EOPNOTSUPP;
}

/* The L3 interface a flow from this port and tag is keyed on: the uplink's,
 * or the one the port's classification resolves.
 */
static int ppe_flow_src_if(struct qca_ppe_priv *priv, int iport, u16 vid)
{
	int up = vid ? ppe_uplink_find(priv, iport, vid) : -ENOENT;

	return up >= 0 ? priv->uplink[up].l3_if :
			 ppe_flow_ingress_l3_if(priv, iport, vid);
}

/* A VLAN device on a port that no bridge VLAN classifies, such as lan1.20 on a
 * port of its own or on a port of a bridge that does not filter VLANs, routes
 * on an uplink of its own, as the WAN's VLAN does. Its frames are addressed to
 * the device, or to the bridge it is a port of.
 */
static int ppe_flow_vlan_uplink_get(struct qca_ppe_priv *priv, int iport,
				    u16 vid)
{
	struct dsa_port *dp = dsa_to_port(&priv->ds, iport);
	struct net_device *vdev, *br;
	u8 mac[ETH_ALEN];

	rcu_read_lock();
	vdev = __vlan_find_dev_deep_rcu(dp->user, htons(ETH_P_8021Q), vid);
	if (!vdev) {
		rcu_read_unlock();
		return -EOPNOTSUPP;
	}
	br = netif_is_bridge_port(vdev) ?
	     netdev_master_upper_dev_get_rcu(vdev) : NULL;
	ether_addr_copy(mac, (br ?: vdev)->dev_addr);
	rcu_read_unlock();

	return ppe_uplink_get(priv, iport, vid, mac, dp->user->mtu);
}

/* The NSS injects a WiFi client's frame at the CPU port with no egress
 * directive, and that port has no VSI - it must not have one, or the host's
 * own broadcasts flood back to it and are dropped (silicon: code 117). With
 * neither a VSI nor an L3 interface of its own the frame is never routed, so
 * bind the port to the L3 interface the flow's entry names, as the ssdk-era
 * driver did. The host is unaffected: every frame it sends through a user port
 * carries a directed egress, which bypasses the lookup.
 *
 * The entry latches on its last word, so the whole entry is written back.
 */
static void ppe_cpu_l3_if_write(struct qca_ppe_priv *priv, bool valid, u32 l3_if)
{
	u32 w[PPE_L3_VP_WORDS];
	int i;

	for (i = 0; i < PPE_L3_VP_WORDS; i++)
		regmap_read(priv->regmap,
			    PPE_L3_VP_PORT_TBL(QCA_PPE_CPU_PORT) + i * 4, &w[i]);

	w[0] &= ~(PPE_L3_VP_L3_IF_VALID | PPE_L3_VP_L3_IF);
	if (valid)
		w[0] |= PPE_L3_VP_L3_IF_VALID |
			FIELD_PREP(PPE_L3_VP_L3_IF, l3_if);

	for (i = 0; i < PPE_L3_VP_WORDS; i++)
		regmap_write(priv->regmap,
			     PPE_L3_VP_PORT_TBL(QCA_PPE_CPU_PORT) + i * 4, w[i]);
}

static int ppe_cpu_l3_if_get(struct qca_ppe_priv *priv, u8 my_mac)
{
	lockdep_assert_held(&priv->vlan_lock);

	/* The CPU port binds to the one WiFi L3 interface; every WiFi bridge's MAC
	 * (br-lan, a guest bridge) sits in that interface's MY_MAC bitmap, taken per
	 * entry by ppe_l3_if_mac_get(). Which client may use which entry is the
	 * firmware's check (the flow-set's per-client MAC tag), so one bridge's
	 * station cannot ride another bridge's flow.
	 */
	if (!priv->cpu_l3_if_ref++)
		ppe_cpu_l3_if_write(priv, true, PPE_WIFI_L3_IF);
	return 0;
}

/* The ingress half of a WiFi-ingress flow. The frame the NSS injects enters on
 * the CPU port, which has no VSI, so it gets an L3 interface of its own and the
 * entry names that. It must not be the L3 interface of the proxy port's VSI:
 * route-enabling that one, with the bridge's address in MY_MAC, had the PPE try
 * to route every frame a LAN host sent the router itself on that VSI (IPv6
 * neighbour discovery, SSH) and punt it (CPU code 162) stripped of the
 * cascaded switch's tag, which its tagger then dropped - silicon 2026-09-22,
 * with a vlan_do_receive WARN on top. Its MAC bitmap names only the bridge's
 * entry for the same reason: the generic interfaces accept every MY_MAC.
 */
static int ppe_flow_alloc_wifi_ingress(struct qca_ppe_priv *priv,
				       const struct ppe_flow_data *data,
				       struct ppe_flow_entry *entry)
{
	u32 words[PPE_MY_MAC_WORDS] = {};
	int ret;

	lockdep_assert_held(&priv->vlan_lock);

	/* The address every client resolves for its gateway: the vif's bridge,
	 * not the proxy port's own (on this board the cascade's conduit).
	 */
	ppe_entry_set(words, PPE_MY_MAC_ADDR_OFF, PPE_MY_MAC_ADDR_LEN,
		      ether_addr_to_u64(data->wifi_mac));
	ppe_entry_set(words, PPE_MY_MAC_VALID_OFF, PPE_MY_MAC_VALID_LEN, 1);
	ret = ppe_res_get(priv->my_mac, PPE_MY_MAC_ENTRIES, words,
			  PPE_MY_MAC_WORDS);
	if (ret < 0)
		return ret;
	entry->my_mac = ret;
	if (priv->my_mac[ret].refcount == 1)
		ppe_tbl_write(priv, PPE_MY_MAC_TBL(ret), words,
			      PPE_MY_MAC_WORDS);

	ret = ppe_cpu_l3_if_get(priv, entry->my_mac);
	if (ret) {
		if (ppe_res_put(priv->my_mac, entry->my_mac))
			ppe_tbl_clear(priv, PPE_MY_MAC_TBL(entry->my_mac),
				      PPE_MY_MAC_WORDS);
		entry->my_mac = -1;
		return ret;
	}
	entry->cpu_l3_if = true;

	entry->src_if = PPE_WIFI_L3_IF;
	entry->ivid = 0;
	entry->l3_if = PPE_WIFI_L3_IF;
	ppe_l3_if_mac_get(priv, PPE_WIFI_L3_IF, entry->my_mac);
	if (priv->l3_if_ref[PPE_WIFI_L3_IF]++)
		return 0;

	regmap_write(priv->regmap, PPE_IN_L3_IF_TBL(PPE_WIFI_L3_IF),
		     PPE_L3_IF_IPV4_ROUTE_EN | PPE_L3_IF_IPV6_ROUTE_EN);
	regmap_write(priv->regmap, PPE_IN_L3_IF_TBL(PPE_WIFI_L3_IF) + 4,
		     FIELD_PREP(PPE_L3_IF_TTL_EXCEED_CMD,
				PPE_L3_IF_TTL_EXCEED_TO_CPU) |
		     FIELD_PREP(PPE_L3_IF_MAC_BITMAP, BIT(entry->my_mac)));
	ppe_l3_if_mtu_set(priv, PPE_WIFI_L3_IF, data->wifi_mtu + ETH_HLEN);
	return 0;
}

static void ppe_cpu_l3_if_put(struct qca_ppe_priv *priv)
{
	lockdep_assert_held(&priv->vlan_lock);

	if (!--priv->cpu_l3_if_ref)
		ppe_cpu_l3_if_write(priv, false, 0);
}

/* The flow lookup only runs on packets the L3 stage accepted, and nothing in
 * the L2 half of this driver sets that up: the ingress interface has to route,
 * and the frame's destination address has to match a MY_MAC entry. Both are
 * built here from the ports the flow actually uses, and torn down with the last
 * flow that needed them.
 *
 * One ingress L3 interface per VSI is enough, and using the VSI number as its
 * index keeps the two in step without a second allocator. A standalone port's
 * own interface sits above them, at PPE_PORT_L3_IF().
 */
static int ppe_flow_alloc_ingress(struct qca_ppe_priv *priv, int iport,
				  u16 vid, const struct ppe_flow_data *data,
				  struct ppe_flow_entry *entry)
{
	struct dsa_port *dp = dsa_to_port(&priv->ds, iport);
	u32 words[PPE_MY_MAC_WORDS] = {};
	struct net_device *l3dev;
	int l3_if, ret;

	lockdep_assert_held(&priv->vlan_lock);

	if (data->wifi == PPE_FLOW_WIFI_INGRESS)
		return ppe_flow_alloc_wifi_ingress(priv, data, entry);

	/* The frame reached us from a switch cascaded below this port, still
	 * carrying that switch's tag_8021q ctag. That is an uplink like any
	 * tagged one: its own VSI, the tag stripped on ingress and put back
	 * toward the CPU. Without it the L3 stage never parses through to the
	 * tuple and the entry, though installed, never matches. The flow holds
	 * the uplink's reference, released with its ingress.
	 */
	if (data->casc_ivid && !is_zero_ether_addr(data->casc_mac)) {
		ret = ppe_uplink_get(priv, iport, data->casc_ivid,
				     data->casc_mac, data->casc_mtu);
		if (ret < 0)
			return ret;
		entry->in_uplink = ret;
		entry->src_if = priv->uplink[ret].l3_if;
		entry->ivid = data->casc_ivid;
		return 0;
	}

	/* An uplink's ingress interface belongs to the uplink, so take a
	 * reference rather than programming anything: a sibling flow going away
	 * must not pull the classification out from under this one. A tag no
	 * bridge VLAN classifies gets an uplink here, before any flow egresses
	 * it. An untagged uplink classifies nothing: its flows take the port's
	 * interface below.
	 */
	ret = vid ? ppe_uplink_find(priv, iport, vid) : -ENOENT;
	if (ret >= 0) {
		priv->uplink[ret].ref++;
	} else if (vid && ppe_flow_ingress_l3_if(priv, iport, vid) < 0) {
		ret = ppe_flow_vlan_uplink_get(priv, iport, vid);
		if (ret < 0)
			return ret;
	}
	if (ret >= 0) {
		entry->in_uplink = ret;
		entry->src_if = priv->uplink[ret].l3_if;
		entry->ivid = vid;
		return 0;
	}

	l3_if = ppe_flow_ingress_l3_if(priv, iport, vid);
	if (l3_if < 0)
		return l3_if;

	entry->src_if = l3_if;
	entry->ivid = vid ? vid : ppe_port_pvid(priv, iport);

	/* The address the packet is sent to is the address of the device that
	 * routes for this port, which is the bridge when there is one. That
	 * pointer is this driver's own, kept in step under this lock; DSA's is
	 * only safe to follow under rtnl, which the flowtable does not hold.
	 */
	l3dev = priv->port_br_dev[iport];
	if (!l3dev)
		l3dev = dp->user;

	ppe_entry_set(words, PPE_MY_MAC_ADDR_OFF, PPE_MY_MAC_ADDR_LEN,
		      ether_addr_to_u64(l3dev->dev_addr));
	ppe_entry_set(words, PPE_MY_MAC_VALID_OFF, PPE_MY_MAC_VALID_LEN, 1);

	ret = ppe_res_get(priv->my_mac, PPE_MY_MAC_ENTRIES, words,
			  PPE_MY_MAC_WORDS);
	if (ret < 0)
		return ret;
	entry->my_mac = ret;
	if (priv->my_mac[ret].refcount == 1)
		ppe_tbl_write(priv, PPE_MY_MAC_TBL(ret), words,
			      PPE_MY_MAC_WORDS);

	/* Only the addresses this interface's flows route to; see
	 * ppe_l3_if_mac_bitmap().
	 */
	entry->l3_if = l3_if;
	ppe_l3_if_mac_get(priv, l3_if, entry->my_mac);

	/* A port's own interface lives as long as the switch. */
	if (l3_if < PPE_VSI_MAX)
		ppe_l3_if_get(priv, l3_if, l3dev->mtu + ETH_HLEN);

	return 0;
}

static void ppe_flow_entry_destroy(struct qca_ppe_priv *priv,
				   struct ppe_flow_entry *entry);

/* ppe_flow_xmit() may still hold the entry from its slot, and takes the
 * conntrack from it: both go once every poll that could have found the entry
 * has finished. The conntrack core may be a module: put it through its hook.
 */
static void ppe_flow_entry_free_rcu(struct rcu_head *head)
{
	struct ppe_flow_entry *entry = container_of(head, struct ppe_flow_entry,
						    rcu);

	if (IS_ENABLED(CONFIG_NF_CONNTRACK) && entry->ct)
		nf_conntrack_put(&((struct nf_conn *)(entry->ct & ~1UL))->ct_general);
	kfree(entry);
}

static void ppe_flow_free(struct qca_ppe_priv *priv,
			  struct ppe_flow_entry *entry)
{
	rhashtable_remove_fast(&priv->flow_table, &entry->node,
			       ppe_flow_ht_params);
	list_del(&entry->list);
	ppe_flow_entry_destroy(priv, entry);
	call_rcu(&entry->rcu, ppe_flow_entry_free_rcu);
}

static void ppe_flow_drop(struct qca_ppe_priv *priv,
			  struct ppe_flow_entry *entry)
{
	priv->flow_stale++;
	ppe_flow_free(priv, entry);
}

/* Only flows hold an uplink, so dropping every flow that holds one of @mask
 * releases it, and with it the reference its interface holds.
 */
static void ppe_flow_drop_uplinks(struct qca_ppe_priv *priv, unsigned long mask)
{
	struct ppe_flow_entry *entry, *tmp;

	if (!mask)
		return;

	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list)
		if (entry->uplink >= 0 && mask & BIT(entry->uplink))
			ppe_flow_drop(priv, entry);
}

/**
 * ppe_flow_port_untagged_sync - follow a change of a port's untagged interface
 * @priv: the switch
 * @port: the user port
 *
 * An untagged uplink routes on the interface the port's untagged frames
 * resolved when it was made, and its sessions name that interface. Once a
 * bridge join or leave, a PVID change, a PVID VLAN going away or a change of
 * VLAN filtering makes the port resolve another, the uplink's flows are
 * dropped, which releases the uplink; the flowtable rebuilds what is still
 * live against the interface the port resolves now. Called under flow_lock
 * and vlan_lock, never from a flow's teardown.
 */
void ppe_flow_port_untagged_sync(struct qca_ppe_priv *priv, int port)
{
	int l3_if = ppe_flow_ingress_l3_if(priv, port, 0);
	unsigned long mask = 0;
	int i;

	lockdep_assert_held(&priv->flow_lock);
	lockdep_assert_held(&priv->vlan_lock);

	for (i = 0; i < PPE_PPPOE_SESSIONS; i++) {
		const struct ppe_uplink *up = &priv->uplink[i];

		if (up->ref && up->port == port && !up->vid &&
		    (int)up->l3_if != l3_if)
			mask |= BIT(i);
	}

	ppe_flow_drop_uplinks(priv, mask);
}

/**
 * ppe_flow_port_l3_if_sync - follow a bridge join or leave of a port
 * @priv: the switch
 * @port: the user port
 *
 * Called under flow_lock and vlan_lock, never from a flow's teardown. A port
 * outside every bridge routes its untagged frames on its own interface, and
 * one in a bridge on the bridge's: the flows keyed on the own interface of a
 * port that joined can never match again. They are dropped, and the flowtable
 * reinstalls whatever is still live against the bridge's interface. The
 * port's untagged uplink moves with it (ppe_flow_port_untagged_sync()).
 */
void ppe_flow_port_l3_if_sync(struct qca_ppe_priv *priv, int port)
{
	u32 l3_if = PPE_PORT_L3_IF(port);
	struct ppe_flow_entry *entry, *tmp;

	lockdep_assert_held(&priv->flow_lock);
	lockdep_assert_held(&priv->vlan_lock);

	/* Joining with a private untagged VSI frees it; leaving with a tagged
	 * uplink takes one. When none is left the port is bound, where the
	 * frames of its tagged uplinks would resolve its own interface: their
	 * flows are dropped, and ppe_uplink_get() refuses them until a VSI is
	 * free.
	 */
	if (ppe_port_l3_if_update(priv, port))
		ppe_flow_drop_uplinks(priv,
				      ppe_port_tagged_uplinks(priv, port));

	if (priv->port_br_dev[port])
		list_for_each_entry_safe(entry, tmp, &priv->flow_list, list)
			if (entry->src_if == l3_if)
				ppe_flow_drop(priv, entry);

	ppe_flow_port_untagged_sync(priv, port);
}

/* The ingress L3 interface holds its own MTU and is programmed with the first
 * flow that needs it, so a routing domain whose MTU changes while flows are
 * live keeps being forwarded to the old limit unless the change reaches it.
 */
static void ppe_flow_l3_mtu_set(struct qca_ppe_priv *priv, int port, int mtu)
{
	u32 l3_if;
	int i;

	lockdep_assert_held(&priv->vlan_lock);

	for (i = 0; i < PPE_PPPOE_SESSIONS; i++)
		if (priv->uplink[i].ref && priv->uplink[i].port == port &&
		    priv->uplink[i].vid)
			ppe_l3_if_mtu_set(priv, priv->uplink[i].vsi,
					  mtu + VLAN_ETH_HLEN + PPPOE_SES_HLEN);

	/* A port's own interface follows its mtu in qca_ppe_port_change_mtu(). */
	l3_if = ppe_port_l3_if(priv, port);
	if (l3_if < PPE_VSI_MAX && priv->l3_if_ref[l3_if])
		ppe_l3_if_mtu_set(priv, l3_if, mtu + ETH_HLEN);

	for (i = 0; i < PPE_VSI_MAX; i++) {
		struct qca_ppe_vlan_entry *vlan = &priv->vlans[i];

		if (vlan->br_dev && vlan->ports & BIT(port) &&
		    priv->l3_if_ref[vlan->vsi])
			ppe_l3_if_mtu_set(priv, vlan->vsi, mtu + ETH_HLEN);
	}
}

/* A MAC the entries were built against is changing: it is the address the
 * ingress accepts and the source the egress writes, so neither half can match
 * any more. Drop them and let the flowtable rebuild against the new one. A
 * shaped flow leaves by the CPU port and the shaper sends its frames on to
 * the switch port in xport, so that port is matched too.
 */
static void ppe_flow_drop_port(struct qca_ppe_priv *priv, int port)
{
	struct ppe_flow_entry *entry, *tmp;

	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list)
		if (entry->iport == port || entry->oport == port ||
		    entry->xport == port + 1)
			ppe_flow_drop(priv, entry);
}

/* Whether @q, the root qdisc of @port, is one the host runs rather than one
 * this driver offloads to the port's own shaper: a tbf, an ets or prio, an
 * mqprio it took. The kind counts as well as the handle, since a replace may
 * give a host qdisc the handle of the offloaded one it replaces. A default
 * root (noqueue, or one with no handle) is no qdisc of the user's.
 */
static bool ppe_qdisc_host(struct qca_ppe_priv *priv, int port,
			   const struct Qdisc *q)
{
	const struct ppe_port_shaper *sh = &priv->shaper[port];
	const char *kind = q->ops->id;

	if ((q->flags & TCQ_F_BUILTIN) || !q->handle)
		return false;
	if (!strcmp(kind, "tbf"))
		return q->handle != READ_ONCE(sh->tbf_handle);
	if (!strcmp(kind, "ets") || !strcmp(kind, "prio"))
		return q->handle != READ_ONCE(sh->bands_handle);
	if (!strcmp(kind, "mqprio"))
		return !READ_ONCE(sh->mqprio_users);

	return true;
}

/* A root qdisc the host runs on a switch port, such as the CAKE an SQM script
 * puts on a plain Ethernet WAN, sees only what the port's netdev transmits:
 * a flow the PPE forwards to or from that port would pass it by, so it stays
 * in software, where the flowtable transmits through the port's qdisc.
 *
 * The answer is read from the root the port has. qdisc_graft() changes it with
 * the port's transmit queues deactivated, and destroys the root it replaces
 * before it activates them again, so while they are deactivated (or the port
 * is down) the root the port ends up with and the state its destroy clears are
 * not settled: the flow stays in software then, and the flowtable offers it
 * again with its next packet. ppe_flow_root_qdisc() drops the flows of the
 * port in that interval. The graft reaches the driver only while the port
 * offloads tc (qdisc_offload_graft_helper()); without it no graft can be
 * followed, so none of the port's flows is offloaded.
 */
static bool ppe_port_host_qdisc(struct qca_ppe_priv *priv, int port)
{
	struct dsa_port *dp = dsa_to_port(&priv->ds, port);
	struct net_device *dev;
	bool host;

	lockdep_assert_held(&priv->flow_lock);

	if (!dp || !dp->user)
		return false;
	dev = dp->user;
	if (!tc_can_offload(dev))
		return true;

	rcu_read_lock();
	host = qdisc_tx_is_noop(dev) ||
	       ppe_qdisc_host(priv, port, rcu_dereference(dev->qdisc));
	rcu_read_unlock();

	return host;
}

/* Whether a flow in the table crosses such a port, in or out. */
static bool ppe_flow_entry_host_qdisc(struct qca_ppe_priv *priv,
				      const struct ppe_flow_entry *entry)
{
	if (!entry->vpf.key.vp && ppe_port_host_qdisc(priv, entry->iport))
		return true;
	if (entry->oport != QCA_PPE_CPU_PORT &&
	    ppe_port_host_qdisc(priv, entry->oport))
		return true;

	return entry->xport && ppe_port_host_qdisc(priv, entry->xport - 1);
}

/**
 * ppe_flow_root_qdisc() - follow the root qdisc of a switch port
 * @priv: the switch
 * @port: the port whose root qdisc is grafted
 * @opt: the graft, which the device does not hold yet
 *
 * The flows to and from the port were built for the root qdisc it had, so
 * they are dropped and the flowtable offloads them again under the rule of
 * ppe_port_host_qdisc(). The port's queues are deactivated by now, so no flow
 * of the port is offloaded again before the graft is complete. An ingress
 * qdisc is no root and changes nothing.
 *
 * Return: 0.
 */
int ppe_flow_root_qdisc(struct qca_ppe_priv *priv, int port,
			const struct tc_root_qopt_offload *opt)
{
	if (opt->command != TC_ROOT_GRAFT || opt->ingress)
		return 0;

	ppe_flow_root_gone(priv, port);

	return 0;
}

/**
 * ppe_flow_root_gone() - drop the flows of a port whose root qdisc changed
 * @priv: the switch
 * @port: the port
 *
 * Called on a graft and when an offloaded root (tbf, ets or prio, mqprio)
 * gives up the port's shaper. That destroy normally runs inside the graft,
 * with the port's queues deactivated; one a reference held elsewhere defers
 * past it would otherwise leave flows the root was offloaded for in place
 * under the host root that replaced it.
 */
void ppe_flow_root_gone(struct qca_ppe_priv *priv, int port)
{
	guard(mutex)(&priv->flow_lock);
	guard(mutex)(&priv->vlan_lock);

	ppe_flow_drop_port(priv, port);
}

/* Only the flows of one direction change path when its shaper does: those
 * already handed to a shaper of it, and those it would now take, by the rules
 * of ppe_flow_shape(). A download flow is also taken by the port it enters
 * on: one of an untagged uplink holds no uplink (in_uplink stays -1).
 */
static void ppe_flow_shaper_drop(struct qca_ppe_priv *priv, bool upload)
{
	struct ppe_flow_entry *entry, *tmp;

	lockdep_assert_held(&priv->flow_lock);

	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list) {
		bool hit;

		if (upload)
			hit = entry->xdev & PPE_XDEV_UL ||
			      entry->oport == priv->ul_port ||
			      (entry->oport != QCA_PPE_CPU_PORT &&
			       !priv->port_br_dev[entry->oport]);
		else
			hit = entry->xdev & PPE_XDEV_DL ||
			      entry->in_uplink >= 0 ||
			      entry->iport == priv->ul_port ||
			      !priv->port_br_dev[entry->iport];
		if (hit)
			ppe_flow_drop(priv, entry);
	}
}

/* Find where the uplink device - or, unnamed, the upload shaper's - meets the
 * switch, the way the flowtable resolves a device: down through PPPoE and
 * VLAN to a port of this switch. A path that reaches no switch port leaves
 * ul_port at PPE_UL_UNKNOWN. Returns whether it changed.
 *
 * The VLAN is the one the frames carry on the port, as the walk leaves it in
 * the path context: a VLAN device adds its tag, and a VLAN-filtering bridge
 * adds its PVID's tag for a port that is a tagged member of it or takes the
 * tag off for a port that is an untagged one (br_fill_forward_path()). With
 * two tags on the port only the topmost VID and no protocol are recorded, as
 * nothing that builds the uplink's frames puts on more than one tag.
 *
 * The first switch port decides. The path goes on to its conduit, and that of
 * a port of another switch may be a port of this one, which the frames only
 * reach with the other switch's tag. No port of this switch is such an uplink
 * (PPE_UL_FOREIGN).
 */
static bool ppe_flow_shaper_path(struct qca_ppe_priv *priv)
{
	int port = PPE_UL_UNKNOWN, vid = 0, sid = 0, i;
	u64 h_dest = 0, h_source = 0;
	__be16 tpid = 0;
	struct net_device_path_ctx ctx = {};
	struct net_device_path_stack stack;
	struct dsa_port *dp = NULL;
	struct net_device *dev;
	bool changed;

	lockdep_assert_held(&priv->flow_lock);

	rcu_read_lock();
	i = priv->uplink_dev ?: priv->ul_shaper;
	dev = i ? dev_get_by_index_rcu(&init_net, i) : NULL;
	ctx.dev = dev;
	if (dev && !dev_fill_forward_path(&ctx, &stack)) {
		for (i = 0; i < stack.num_paths && !dp; i++) {
			const struct net_device_path *path = &stack.path[i];

			switch (path->type) {
			case DEV_PATH_PPPOE:
				sid = path->encap.id;
				h_dest = ether_addr_to_u64(path->encap.h_dest);
				break;
			case DEV_PATH_VLAN:
			case DEV_PATH_BRIDGE:
				if (!h_source)
					h_source = ether_addr_to_u64(path->dev->dev_addr);
				break;
			case DEV_PATH_DSA:
				dp = dsa_port_from_netdev((struct net_device *)path->dev);
				port = !IS_ERR(dp) && dp->ds == &priv->ds ?
				       path->dsa.port : PPE_UL_FOREIGN;
				if (!h_source)
					h_source = ether_addr_to_u64(path->dev->dev_addr);
				break;
			default:
				break;
			}
		}
	}
	rcu_read_unlock();

	if (port < 0) {
		sid = 0;
	} else if (ctx.num_vlans) {
		vid = ctx.vlan[0].id;
		tpid = ctx.num_vlans == 1 ? ctx.vlan[0].proto : 0;
	}
	changed = port != priv->ul_port || vid != priv->ul_vid ||
		  tpid != priv->ul_tpid || sid != priv->ul_sid;
	write_seqlock_bh(&priv->ul_seq);
	priv->ul_dev = priv->uplink_dev;
	WRITE_ONCE(priv->ul_port, port);
	priv->ul_vid = vid;
	priv->ul_tpid = tpid;
	priv->ul_sid = sid;
	priv->ul_h_dest = h_dest;
	priv->ul_h_source = h_source;
	write_sequnlock_bh(&priv->ul_seq);

	return changed;
}

/* Takes the egress device of a flow handed to the host: its index goes where
 * ppe_flow_xmit() reads the flags beside it, and the device itself where it
 * reads it from. The netdev notifier clears the pointer when the device
 * unregisters, and the entry is in the flow list that it walks by the time the
 * flow lock this is called with is released.
 */
static void ppe_flow_xdev_set(struct qca_ppe_priv *priv,
			      struct ppe_flow_entry *entry, int ifindex)
{
	lockdep_assert_held(&priv->flow_lock);

	entry->xdev = ifindex;
	rcu_read_lock();
	rcu_assign_pointer(entry->xndev,
			   dev_get_by_index_rcu(&init_net, ifindex));
	rcu_read_unlock();
}

/* No flow hands a frame to a device that is unregistering. Frames already on
 * their way to it hold it under RCU, which the unregistration waits out after
 * this notification.
 */
static void ppe_flow_xdev_forget(struct qca_ppe_priv *priv,
				 struct net_device *dev)
{
	struct ppe_flow_entry *entry;

	lockdep_assert_held(&priv->flow_lock);

	list_for_each_entry(entry, &priv->flow_list, list)
		if (rcu_access_pointer(entry->xndev) == dev)
			RCU_INIT_POINTER(entry->xndev, NULL);
}

/* The devices a frame is handed to by the indices that name them: the
 * download shaper and the uplink. Called under the flow lock after either
 * index changed.
 */
static void ppe_flow_ndev_refresh(struct qca_ppe_priv *priv)
{
	int dl = priv->dl_shaper, up = priv->uplink_dev;

	lockdep_assert_held(&priv->flow_lock);

	rcu_read_lock();
	rcu_assign_pointer(priv->dl_ndev,
			   dl ? dev_get_by_index_rcu(&init_net, dl) : NULL);
	rcu_assign_pointer(priv->uplink_ndev,
			   up ? dev_get_by_index_rcu(&init_net, up) : NULL);
	rcu_read_unlock();
}

/* A shaper is named, and the device of that name can go and come back with
 * another ifindex: a PPPoE session that reconnects brings up a new ppp
 * device. While it is gone that direction is not shaped rather than sent
 * to an ifindex that no longer exists, and a device that takes the name
 * becomes the shaper again.
 */
static void ppe_flow_shaper_track(struct qca_ppe_priv *priv,
				  struct net_device *dev, unsigned long event)
{
	int i;

	lockdep_assert_held(&priv->flow_lock);

	if (!net_eq(dev_net(dev), &init_net))
		return;

	for (i = 0; i < 3; i++) {
		bool upload = i == 1, uplink = i == 2;
		int *shaper = uplink ? &priv->uplink_dev :
			      upload ? &priv->ul_shaper : &priv->dl_shaper;
		const char *name = uplink ? priv->uplink_name :
				   upload ? priv->ul_shaper_name :
				   priv->dl_shaper_name;
		int now = *shaper;

		if (!*name)
			continue;

		if (now == dev->ifindex &&
		    (event == NETDEV_UNREGISTER || strcmp(dev->name, name)))
			now = 0;
		else if (event != NETDEV_UNREGISTER && !strcmp(dev->name, name))
			now = dev->ifindex;

		if (now == *shaper) {
			/* A PPPoE device is up before its session is. */
			if ((upload || uplink) && now && now == dev->ifindex &&
			    event == NETDEV_UP && ppe_flow_shaper_path(priv)) {
				ppe_flow_shaper_drop(priv, true);
				ppe_flow_shaper_drop(priv, false);
			}
			continue;
		}

		WRITE_ONCE(*shaper, now);
		if (upload || uplink) {
			ppe_flow_shaper_path(priv);
			ppe_flow_shaper_drop(priv, false);
		}
		ppe_flow_shaper_drop(priv, upload || uplink);
	}

	/* On every event: the devices of the names may have changed under an
	 * unchanged index, and a device that is going must not be left behind.
	 */
	ppe_flow_ndev_refresh(priv);
}

/* The device outside the switch whose size bounds the one a flow leaves at, or
 * 0: the one it is handed to, or for an upload the uplink that device hands it
 * on to. A flow whose headers the PPE pushes passes no such device.
 */
static int ppe_flow_size_ifindex(struct qca_ppe_priv *priv,
				 const struct ppe_flow_entry *entry)
{
	int up = READ_ONCE(priv->uplink_dev);

	if (!entry->xdev || (entry->xdev & PPE_XDEV_PUSH))
		return 0;
	if ((entry->xdev & PPE_XDEV_UL) && up)
		return up;

	return entry->xdev & PPE_XDEV_IFINDEX;
}

/* The flows whose egress size was taken from @dev's mtu, by
 * ppe_flow_egress_path(): those leaving by @port, the switch port @dev is (or
 * -1), whether straight out of it or through a shaper that sends them on to
 * it (xport), and those handed to @dev or sent on to it as the uplink.
 */
static void ppe_flow_drop_mtu(struct qca_ppe_priv *priv,
			      struct net_device *dev, int port)
{
	struct ppe_flow_entry *entry, *tmp;
	int ifindex = 0;

	lockdep_assert_held(&priv->flow_lock);

	if (net_eq(dev_net(dev), &init_net))
		ifindex = dev->ifindex;

	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list)
		if ((port >= 0 &&
		     (entry->oport == port || entry->xport == port + 1)) ||
		    (ifindex && ppe_flow_size_ifindex(priv, entry) == ifindex))
			ppe_flow_drop(priv, entry);
}

/* Each half of the size check follows the device that owns it: the routing
 * domain's MRU follows the device that routes for the port, and the egress size
 * a flow was built with follows the port itself and the device outside the
 * switch it is handed to (ppe_flow_drop_mtu()).
 *
 * Neither can be taken from DSA's port_change_mtu. That runs before the bridge
 * recomputes its own MTU, so a bridged port reads the previous one there, and
 * `ip link set br-lan mtu N` never reaches it at all. By the NETDEV_CHANGEMTU
 * of the device the value belongs to, both have settled - whichever of the two
 * the user set, and however the bridge chose to answer it.
 *
 * The egress size is part of the key that picks the interface entry, and that
 * slot is shared by every flow leaving the same way at the old size, so a live
 * flow cannot be moved to the new one. Drop those and let the flowtable rebuild
 * them against the size it has now.
 */
static int ppe_flow_netdev_event(struct notifier_block *nb, unsigned long event,
				 void *ptr)
{
	struct qca_ppe_priv *priv = container_of(nb, struct qca_ppe_priv,
						 netdev_nb);
	struct net_device *dev = netdev_notifier_info_to_dev(ptr);
	struct ppe_flow_entry *entry, *tmp;
	struct dsa_port *dp;
	int i, port;

	if (event == NETDEV_REGISTER || event == NETDEV_UNREGISTER ||
	    event == NETDEV_CHANGENAME || event == NETDEV_UP) {
		guard(mutex)(&priv->flow_lock);
		guard(mutex)(&priv->vlan_lock);
		if (event == NETDEV_UNREGISTER)
			ppe_flow_xdev_forget(priv, dev);
		ppe_flow_shaper_track(priv, dev, event);
		return NOTIFY_DONE;
	}

	/* Whether the port offloads tc decides whether its flows may be
	 * offloaded (ppe_port_host_qdisc()); those offloaded before are
	 * rebuilt under the rule it gives now.
	 */
	if (event == NETDEV_FEAT_CHANGE) {
		dp = dsa_port_from_netdev(dev);
		if (!IS_ERR(dp) && dp->ds == &priv->ds)
			ppe_flow_root_gone(priv, dp->index);
		return NOTIFY_DONE;
	}

	if (event != NETDEV_CHANGEMTU && event != NETDEV_CHANGEADDR)
		return NOTIFY_DONE;

	guard(mutex)(&priv->flow_lock);
	guard(mutex)(&priv->vlan_lock);

	/* Reached through the netdev itself rather than by walking the switch:
	 * this notifier is live before the switch is registered, and every
	 * netdev in the system passes through it. An uplink's MY_MAC is the
	 * address of the VLAN device on the port, so that one counts too.
	 */
	if (event == NETDEV_CHANGEADDR && is_vlan_dev(dev))
		dp = dsa_port_from_netdev(vlan_dev_real_dev(dev));
	else
		dp = dsa_port_from_netdev(dev);
	port = !IS_ERR(dp) && dp->ds == &priv->ds ? dp->index : -1;
	if (event == NETDEV_CHANGEADDR) {
		if (port >= 0)
			ppe_flow_drop_port(priv, port);
	} else {
		ppe_flow_drop_mtu(priv, dev, port);
		if (port >= 0 && !priv->port_br_dev[port])
			ppe_flow_l3_mtu_set(priv, port, dev->mtu);
	}

	for (i = 0; i < QCA_PPE_MAX_PORTS; i++) {
		if (priv->port_br_dev[i] != dev)
			continue;

		if (event == NETDEV_CHANGEADDR)
			ppe_flow_drop_port(priv, i);
		else
			ppe_flow_l3_mtu_set(priv, i, dev->mtu);
	}

	/* A bridge holding none of our ports (a guest SSID's) is in no port_br_dev slot,
	 * but its WiFi-ingress flows accept its MAC (MY_MAC) and its steered flows write
	 * it as their source: drop those by the bridge itself.
	 */
	if (event == NETDEV_CHANGEADDR && netif_is_bridge_master(dev)) {
		struct net *net = dev_net(dev);

		list_for_each_entry_safe(entry, tmp, &priv->flow_list, list)
			if ((entry->wifi_net && net_eq(entry->wifi_net, net) &&
			     entry->wifi_br_ifindex == dev->ifindex) ||
			    (entry->dl_client >= 0 && entry->dl_net &&
			     net_eq(entry->dl_net, net) &&
			     entry->dl_odev_ifindex == dev->ifindex))
				ppe_flow_drop(priv, entry);
	}

	return NOTIFY_DONE;
}

static void ppe_flow_free_ingress(struct qca_ppe_priv *priv,
				  struct ppe_flow_entry *entry)
{
	lockdep_assert_held(&priv->vlan_lock);

	if (entry->in_uplink >= 0) {
		ppe_uplink_put(priv, entry->in_uplink);
		return;
	}

	if (entry->cpu_l3_if) {
		ppe_cpu_l3_if_put(priv);
		entry->cpu_l3_if = false;
	}

	if (entry->l3_if >= 0 && entry->my_mac >= 0)
		ppe_l3_if_mac_put(priv, entry->l3_if, entry->my_mac);

	if (entry->l3_if >= 0 && entry->l3_if < PPE_VSI_MAX)
		ppe_l3_if_put(priv, entry->l3_if);

	if (ppe_res_put(priv->my_mac, entry->my_mac))
		ppe_tbl_clear(priv, PPE_MY_MAC_TBL(entry->my_mac),
			      PPE_MY_MAC_WORDS);
}

/**
 * ppe_flow_drop_vp - drop flows that ingress on a virtual port
 * @priv: the switch
 * @vp: the virtual port, or -1 for any
 * @br: the bridge the flows were built for, or NULL for any
 *
 * Both locks held. The flowtable offers again whatever is still live.
 */
void ppe_flow_drop_vp(struct qca_ppe_priv *priv, int vp,
		      const struct net_device *br)
{
	struct ppe_flow_entry *entry, *tmp;

	lockdep_assert_held(&priv->flow_lock);
	lockdep_assert_held(&priv->vlan_lock);

	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list) {
		if (!entry->vpf.key.vp ||
		    (vp >= 0 && entry->vpf.key.vp != vp) ||
		    (br && priv->port_br_dev[entry->iport] != br))
			continue;

		ppe_flow_drop(priv, entry);
	}
}

/* The routing domain a set of flows was built for is going away. Their entries
 * name its VSI as the ingress they match on, and that number is about to be
 * handed to another domain, so they cannot be left behind: they would match the
 * new domain's traffic, and their own teardown would later clear the new
 * owner's L3 interface out from under it. The flowtable reinstalls whatever is
 * still live, against whatever domain it belongs to then.
 */
void ppe_flow_purge_vsi(struct qca_ppe_priv *priv, u32 vsi)
{
	struct ppe_flow_entry *entry, *tmp;
	unsigned long mask = 0;
	int i;

	lockdep_assert_held(&priv->flow_lock);

	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list) {
		if (entry->src_if != vsi)
			continue;

		ppe_flow_drop(priv, entry);
	}

	/* An untagged uplink routing on the VSI's interface holds a reference
	 * on it through its upload flows, which match elsewhere.
	 */
	for (i = 0; i < PPE_PPPOE_SESSIONS; i++)
		if (priv->uplink[i].ref && !priv->uplink[i].vid &&
		    priv->uplink[i].l3_if == vsi)
			mask |= BIT(i);
	ppe_flow_drop_uplinks(priv, mask);
}

/* A flow that ingresses on the uplink's port and VLAN and was installed before
 * the uplink had a classification named the port's plain VSI, and can never
 * match now that one exists. Drop those entries: the flowtable reinstalls
 * whatever is still live.
 */
static void ppe_flow_purge_ingress(struct qca_ppe_priv *priv,
				   const struct ppe_uplink *up)
{
	struct ppe_flow_entry *entry, *tmp;

	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list) {
		if (entry->iport != up->port || entry->ivid != up->vid ||
		    entry->src_if == up->l3_if)
			continue;

		ppe_flow_drop(priv, entry);
	}
}

/* The bridge port @mac sits behind. vid 0 is the whole answer only on a bridge without VLAN
 * filtering; on a filtering one the fdb entry is keyed by the VLAN the client's untagged
 * frames were classified into - the bridge's PVID, or the PVID of the WiFi port it joined
 * through (B33). Under rcu_read_lock.
 */
static struct net_device *ppe_br_fdb_port(struct net_device *br, const u8 *mac)
{
	struct net_device *port, *wdev;
	u16 pvid, tried = 0;

	port = br_fdb_find_port_rcu(br, mac, 0);
	if (port || !br_vlan_enabled(br))
		return port;
	if (!br_vlan_get_pvid_rcu(br, &pvid) && pvid) {
		port = br_fdb_find_port_rcu(br, mac, pvid);
		if (port)
			return port;
		tried = pvid;
	}
	for_each_netdev_rcu(dev_net(br), wdev) {
		if (!wdev->ieee80211_ptr || netdev_master_upper_dev_get_rcu(wdev) != br ||
		    br_vlan_get_pvid_rcu(wdev, &pvid) || !pvid || pvid == tried)
			continue;
		port = br_fdb_find_port_rcu(br, mac, pvid);
		if (port)
			return port;
	}
	return NULL;
}

/* The WiFi vif a client sits on: the flow's egress device when it is the vif itself, or the
 * bridge port the fdb names for the client's MAC when the flowtable handed us the bridge
 * master (the usual case for a bridged AP). NULL when unknown.
 */
static struct net_device *ppe_dl_client_vif(const struct ppe_flow_data *data)
{
	struct net_device *dev = data->odev;

	if (!dev)
		return NULL;
	if (dev->ieee80211_ptr)
		return dev;
	if (is_vlan_dev(dev) && ppe_flow_vlan_bridge(dev) != dev) {
		struct net_device *br = ppe_flow_vlan_bridge(dev);

		return br_fdb_find_port_rcu(br, data->eth.h_dest, vlan_dev_vlan_id(dev)) ?:
		       ppe_br_fdb_port(br, data->eth.h_dest);
	}
	if (netif_is_bridge_master(dev))
		return ppe_br_fdb_port(dev, data->eth.h_dest);	/* under our rcu_read_lock (no RTNL here) */
	return NULL;
}

/* ★ ROAMING (2026-09-29, requirement j). A client that moves to another radio on the same
 * SSID kept its steer: its download went on into the old radio's lane, whose MAC has no
 * such peer, and every frame was lost -- 20 s of 0 bit/s on silicon, until it moved back.
 * The flowtable asks for every offloaded flow's stats about once a second; this re-resolves
 * the client's AP (the bridge's fdb follows it: hostapd's layer-2 update frame at the
 * association) and returns true when the steer no longer fits, so the caller drops the
 * entry. Its frames then take the software flowtable, which forwards them right, and the
 * flowtable offers the flow again within about a second -- rebuilt for the new AP.
 */
static bool ppe_dl_client_moved(const struct ppe_flow_entry *entry)
{
	const struct ppe_dl_client *c;
	struct net_device *dev, *vif = NULL;
	bool moved = false;

	if (entry->dl_client < 0 || entry->dl_client >= PPE_DL_CLIENTS || !entry->dl_net)
		return false;
	c = &ppe_dl_clients[entry->dl_client];
	rcu_read_lock();
	dev = dev_get_by_index_rcu(entry->dl_net, entry->dl_odev_ifindex);
	if (dev && dev->ieee80211_ptr)
		vif = dev;
	else if (dev && netif_is_bridge_master(dev))
		vif = ppe_br_fdb_port(dev, entry->dl_mac);
	if (vif) {	/* no fdb entry (left, not moved): leave it to the flow's own timeout */
		moved = !ppe_flow_dev_is_wifi(vif) || ppe_dl_lane(vif, entry->dl_mac) != c->lane;
		if (moved)
			pr_info("qca_ppe: wifi_dl: client %pM moved to %s - dropping its steered entry\n",
				entry->dl_mac, netdev_name(vif));
	}
	rcu_read_unlock();
	return moved;
}

/* The lane of the client's AP, and the AP's name for the log. */
static int ppe_dl_client_lane(const struct ppe_flow_data *data, char *via, size_t len)
{
	struct net_device *vif;
	int lane;

	rcu_read_lock();
	vif = ppe_dl_client_vif(data);
	strscpy(via, vif ? netdev_name(vif) : "?", len);
	lane = ppe_dl_lane(vif, data->eth.h_dest);
	rcu_read_unlock();
	return lane;
}

/* @mac is the client's (the routed frame's destination): the key and the rule. B16: a
 * post-routing MAC_DA rule only matches what a flow entry's nexthop rewrote, so it never
 * catches a frame the PPE did not route to the client (a new connection's SYN, ICMP) and
 * queues it to the lane still wearing the router's MAC, where the firmware drops it.
 */
/* The steer's length bound: a frame longer than the AP interface's MTU stays on the host (see
 * ppe_acl_nss_dl_add_mac). Off, every frame for the client goes to the lane, which drops the
 * ones it cannot carry whole and counts them (its split counter) - the rig that proves it.
 */
static bool ppe_dl_len_check = true;
module_param_named(wifi_dl_len_check, ppe_dl_len_check, bool, 0644);
MODULE_PARM_DESC(wifi_dl_len_check,
		 "Keep frames longer than the AP interface's MTU off the NSS downlink lanes (default on)");

/*
 * Routed WiFi -> WiFi (requirement l): a client of one vif to a client of another through the
 * router (a guest SSID to the LAN, a station uplink to a local AP). The frame the NSS injected at
 * the CPU port is routed back out of it; routing, unlike bridging, is not source-port filtered,
 * and the egress client's steer, keyed on the CPU port, queues it to that client's lane
 * (silicon 2026-10-14: guest 5 GHz <-> LAN 6 GHz 0.56/0.91 -> 0.76-0.84/1.24 Gbit/s, router
 * 68 -> 98 % idle). A redirect-to-CPU forward command on that steer lost the frames. Needs the
 * firmware to except TCP FIN and RST: the PPE's flag redirect hands an injected frame back to
 * port 0, so with both halves injected the teardown never reached the flowtable.
 */
static bool ppe_ww_routed = true;
module_param_named(wifi_ww_routed, ppe_ww_routed, bool, 0644);
MODULE_PARM_DESC(wifi_ww_routed, "Offload routed WiFi->WiFi flows through the PPE (default on)");

static int ppe_dl_client_get(struct qca_ppe_priv *priv, const u8 *mac, u8 port, int lane,
			     u16 mtu, const char *who)
{
	struct ppe_acl_group *acl, *acl6 = NULL;
	struct ppe_dl_client *c;
	int i, free = -1;
	u16 l3_max;

	lockdep_assert_held(&priv->flow_lock);
	if ((unsigned int)lane >= ppe_dl_rings) {
		pr_warn_ratelimited("qca_ppe: wifi_dl: client %s wants lane %d but only %u lane(s) are steered - not steered\n",
				    who, lane, ppe_dl_rings);
		return -ENODEV;
	}
	for (i = 0; i < PPE_DL_CLIENTS; i++) {
		c = &ppe_dl_clients[i];

		if (c->ref && ether_addr_equal(c->mac, mac) && c->port == port && c->lane == lane) {
			c->ref++;
			return i;
		}
		if (!c->ref && free < 0)
			free = i;
	}
	if (free < 0)
		return -ENOSPC;

	/* The key has to be stored, or the lookup above never matches: every flow
	 * then takes a slot (and an ACL rule) of its own, and past PPE_DL_CLIENTS
	 * steered flows the rest fall back to the host.
	 */
	l3_max = READ_ONCE(ppe_dl_len_check) ? mtu : 0;
	acl = ppe_acl_nss_dl_add_mac(priv, mac, BIT(port), PPE_DL_QID + lane,
				     l3_max, 4);
	if (IS_ERR(acl)) {
		pr_warn_ratelimited("qca_ppe: wifi_dl: ACL add failed %ld for %s\n", PTR_ERR(acl), who);
		return PTR_ERR(acl);
	}
	if (l3_max) {
		acl6 = ppe_acl_nss_dl_add_mac(priv, mac, BIT(port), PPE_DL_QID + lane,
					      l3_max, 6);
		if (IS_ERR(acl6)) {
			pr_warn_ratelimited("qca_ppe: wifi_dl: IPv6 ACL add failed %ld for %s\n",
					    PTR_ERR(acl6), who);
			ppe_acl_nss_dl_del(priv, acl);
			return PTR_ERR(acl6);
		}
	}
	c = &ppe_dl_clients[free];
	*c = (struct ppe_dl_client){ .port = port, .lane = lane, .ref = 1, .acl = acl, .acl6 = acl6 };
	ether_addr_copy(c->mac, mac);
	return free;
}

static void ppe_dl_client_put(struct qca_ppe_priv *priv, int i)
{
	struct ppe_dl_client *c;

	lockdep_assert_held(&priv->flow_lock);

	if (i < 0 || i >= PPE_DL_CLIENTS)
		return;
	c = &ppe_dl_clients[i];
	if (!c->ref || --c->ref)
		return;
	ppe_acl_nss_dl_del(priv, c->acl);
	c->acl = NULL;
	if (c->acl6) {
		ppe_acl_nss_dl_del(priv, c->acl6);
		c->acl6 = NULL;
	}
}

/* Is this rule's egress a WiFi client the armed downlink lane can take? A plain
 * IPv4 or IPv6 egress: the lane transmits the frame as it leaves the PPE, and
 * there is no VLAN or PPPoE on a vif.
 */
static bool ppe_dl_wifi_egress(const struct ppe_flow_data *data)
{
	bool wifi;

	if (!ppe_dl_armed || data->pppoe_valid ||
	    (data->addr_type != FLOW_DISSECTOR_KEY_IPV4_ADDRS &&
	     data->addr_type != FLOW_DISSECTOR_KEY_IPV6_ADDRS))
		return false;

	rcu_read_lock();
	wifi = ppe_flow_dev_is_wifi(data->odev);
	/* A tag is acceptable only toward a VLAN device on a filtering bridge: it is that
	 * bridge VLAN, and the lane strips one 802.1Q tag before the WiFi MAC sees it.
	 */
	if (wifi && data->vlan_valid &&
	    ppe_flow_vlan_bridge(data->odev) == data->odev)
		wifi = false;
	rcu_read_unlock();

	return wifi && ppe_dl_active();
}

static void ppe_flow_free_egress(struct qca_ppe_priv *priv,
				 struct ppe_flow_entry *entry)
{
	if (ppe_res_put(priv->nexthop, entry->nexthop))
		ppe_tbl_clear(priv, PPE_IN_NEXTHOP_TBL(entry->nexthop),
			      PPE_NEXTHOP_WORDS);
	if (ppe_res_put(priv->pub_ip, entry->pub_ip))
		regmap_write(priv->regmap, PPE_PUB_IP_TBL(entry->pub_ip), 0);
	if (ppe_res_put(priv->eg_l3_if, entry->eg_l3_if)) {
		ppe_tbl_clear(priv, PPE_EG_L3_IF_TBL(entry->eg_l3_if),
			      PPE_EG_L3_IF_WORDS);
		ppe_tbl_clear(priv, PPE_IN_L3_IF_TBL(entry->eg_l3_if),
			      PPE_L3_IF_WORDS);
	}

	if (entry->session >= 0)
		ppe_pppoe_session_put(priv, entry->session);
	if (entry->uplink >= 0)
		ppe_uplink_put(priv, entry->uplink);

	if (entry->dl_client >= 0) {
		ppe_dl_client_put(priv, entry->dl_client);
		entry->dl_client = -1;
	}
}

static bool ppe_cpu_xmit = true;
module_param_named(cpu_xmit, ppe_cpu_xmit, bool, 0644);
MODULE_PARM_DESC(cpu_xmit,
		 "Route flows to devices outside the switch in hardware and pass them out through the CPU port");

/* A flow out of a device the switch cannot reach, such as a Wi-Fi interface,
 * is still routed by the PPE. Its frames come to the CPU finished, and the
 * driver only queues them on the device. The device has to take Ethernet
 * frames as the nexthop builds them, with no tag or session to push, and be
 * one of the initial namespace, which the transmit side looks its ifindex up
 * in.
 */
static bool ppe_cpu_xmit_ok(const struct ppe_flow_data *data)
{
	return ppe_cpu_xmit && data->odev->type == ARPHRD_ETHER &&
	       !data->vlan_valid && !data->pppoe_valid &&
	       net_eq(dev_net(data->odev), &init_net);
}

/* Whether a flow's side of the switch is the shaped uplink: the port, VLAN
 * and, upstream, the PPPoE session the upload shaper's device sits on. A
 * second routed port, a DMZ or another VLAN on the WAN port is not, and its
 * flows stay in hardware. Until the path is known, any routed port is. With an
 * uplink on another switch, none is.
 */
static bool ppe_flow_on_uplink(struct qca_ppe_priv *priv, int port, u16 vid,
			       u16 sid, bool upload)
{
	/* A frame the NSS injected for a Wi-Fi client enters at the CPU port,
	 * which is never the uplink.
	 */
	if (port == QCA_PPE_CPU_PORT)
		return false;
	if (priv->ul_port == PPE_UL_UNKNOWN)
		return !priv->port_br_dev[port];

	/* The VLAN of a flow in hardware is an 802.1Q one: a flow with the
	 * same VID under another protocol is not the uplink's.
	 */
	return port == priv->ul_port && vid == priv->ul_vid &&
	       ppe_flow_ul_ctag(priv) && (!upload || sid == priv->ul_sid);
}

static bool ppe_flow_ul_push(struct qca_ppe_priv *priv);

/* The PPE has no queue that can run CAKE or an L4S AQM: it drops on a
 * buffer count and cannot mark. Where the shaping is done by a qdisc
 * instead, the flows that cross the shaped link still have their lookup,
 * NAT and nexthop done in hardware, and only their frames come to the CPU,
 * finished, to pass the qdisc on the way out: a download flow through the
 * ifb that carries the download qdisc, an upload flow through the uplink
 * device, whose own qdisc, PPPoE and VLAN stack then do the rest. The
 * uplink is where the upload shaper's device meets the switch; a download
 * enters by it. Returns the port the frames leave the switch by.
 */
static int ppe_flow_shape(struct qca_ppe_priv *priv, struct ppe_flow_data *data,
			  struct ppe_flow_entry *entry, int port)
{
	int ul = READ_ONCE(priv->ul_shaper), dl = READ_ONCE(priv->dl_shaper);

	/* The shapers and the uplink are devices of the initial namespace */
	if (!net_eq(dev_net(data->odev), &init_net))
		return port;

	if (ul && port != QCA_PPE_CPU_PORT &&
	    ppe_flow_on_uplink(priv, port,
			       data->vlan_valid ? data->vlan_id : 0,
			       data->pppoe_valid ? data->pppoe_sid : 0, true)) {
		ppe_flow_xdev_set(priv, entry, ul);
		entry->xdev |= PPE_XDEV_UL;
		entry->xport = port + 1;
		/* From a virtual port the frame is the host's before the PPE
		 * sees it, so it is shaped then and the PPE sends it on out of
		 * the uplink's port. That takes the driver's own shaper device,
		 * which injects it after the qdisc (ppe_flow_vp_shape()).
		 */
		if (entry->vpf.key.vp && ppe_flow_ul_push(priv)) {
			entry->xdev |= PPE_XDEV_VPQ;
			return port;
		}
		return QCA_PPE_CPU_PORT;
	}

	/* A download to a tagged LAN VLAN comes to the CPU untagged:
	 * ppe_flow_xmit() adds the tag, as the VLAN stack would, whether the
	 * frame then goes through the shaper or straight to its device.
	 */
	if (dl && !data->pppoe_valid &&
	    ppe_flow_on_uplink(priv, entry->iport, data->ivid, 0, false)) {
		if (port != QCA_PPE_CPU_PORT) {
			ppe_flow_xdev_set(priv, entry, data->odev->ifindex);
			entry->xport = port + 1;
		}
		entry->xdev |= PPE_XDEV_DL;
		entry->vid = data->vlan_valid ? data->vlan_id : 0;
		return QCA_PPE_CPU_PORT;
	}

	return port;
}

/* An upload frame arrives NATed, without the conntrack the stack would have
 * attached, so the qdisc could not tell the LAN host behind it: CAKE's nat
 * mode finds the connection by the frame's own tuple, which after NAT is
 * neither of the connection's. The conntrack goes with the frame as it would
 * on the forward path. The entry's reference outlives every poll that found
 * the entry in its slot (ppe_flow_entry_free_rcu()).
 */
static void ppe_flow_ct_attach(const struct ppe_flow_entry *entry,
			       struct sk_buff *skb)
{
	struct nf_conn *ct = (struct nf_conn *)(entry->ct & ~1UL);

	if (ct) {
		nf_conntrack_get(&ct->ct_general);
		nf_ct_set(skb, ct, entry->ct & 1 ? IP_CT_ESTABLISHED_REPLY :
					   IP_CT_ESTABLISHED);
	}
}

/* The flowtable's cookie is the tuple of the offloaded direction. */
static unsigned long ppe_flow_ct_get(unsigned long cookie)
{
	const struct flow_offload_tuple *tuple = (void *)cookie;
	struct flow_offload_tuple_rhash *th;
	struct flow_offload *flow;

	th = container_of(tuple, struct flow_offload_tuple_rhash, tuple);
	flow = container_of(th, struct flow_offload, tuplehash[tuple->dir]);
	nf_conntrack_get(&flow->ct->ct_general);

	return (unsigned long)flow->ct | (tuple->dir == FLOW_OFFLOAD_DIR_REPLY);
}

/* The DSCP a firewall rule stamped into the conntrack mark on the flow's
 * first packets, as act_ctinfo reads it: bit 7 says it is set, bits 0-5 are
 * the value. An offloaded flow's later packets pass no such rule, so its
 * frames are given it when they are handed over.
 */
static u8 ppe_flow_ct_dscp(unsigned long cookie)
{
#if IS_ENABLED(CONFIG_NF_CONNTRACK_MARK)
	const struct flow_offload_tuple *tuple = (void *)cookie;
	struct flow_offload_tuple_rhash *th;
	struct flow_offload *flow;
	u32 mark;

	th = container_of(tuple, struct flow_offload_tuple_rhash, tuple);
	flow = container_of(th, struct flow_offload, tuplehash[tuple->dir]);
	mark = READ_ONCE(flow->ct->mark);
	if (mark & 0x80)
		return 0x80 | (mark & 0x3f);
#endif
	return 0;
}

/* Only the DSCP bits: the ECN field stays as the sender and the path set it. */
static void ppe_flow_dscp_apply(struct sk_buff *skb, u8 dscp)
{
	if (skb->protocol == htons(ETH_P_IP))
		ipv4_change_dsfield(ip_hdr(skb), INET_ECN_MASK, dscp << 2);
	else if (skb->protocol == htons(ETH_P_IPV6))
		ipv6_change_dsfield(ipv6_hdr(skb), INET_ECN_MASK, dscp << 2);
}

/* The DSCP on every segment of a frame list too, whose segments keep their
 * own headers when the qdisc cuts it. A segment whose header is shared with a
 * clone keeps the DSCP it has.
 */
static int ppe_flow_dscp_segs(struct sk_buff *skb, u8 dscp)
{
	unsigned int hlen = skb->protocol == htons(ETH_P_IP) ?
			    sizeof(struct iphdr) : sizeof(struct ipv6hdr);
	struct sk_buff *seg;
	int err;

	err = skb_ensure_writable(skb, skb_network_offset(skb) + hlen);
	if (err)
		return err;
	ppe_flow_dscp_apply(skb, dscp);

	skb_walk_frags(skb, seg) {
		const u8 *nh = skb_network_header(seg);

		/* GRO left each segment's network header where it was */
		if (!seg->network_header || skb_header_cloned(seg) ||
		    nh + hlen > skb_tail_pointer(seg) ||
		    nh[0] >> 4 != (skb->protocol == htons(ETH_P_IP) ? 4 : 6))
			continue;
		if (skb->protocol == htons(ETH_P_IP))
			ipv4_change_dsfield(ip_hdr(seg), INET_ECN_MASK, dscp << 2);
		else
			ipv6_change_dsfield(ipv6_hdr(seg), INET_ECN_MASK,
					    dscp << 2);
	}

	return 0;
}

/* The small-packet rule of the switch classifier, for the egress it cannot
 * reach: a frame to a Wi-Fi client leaves by the CPU port and mac80211 then
 * picks its access category from skb->priority, which nothing on the way from
 * the switch has set. The rule is the switch's own: a frame whose L3 length is
 * at most small_pkt_len, and that is not a TCP segment with PSH, gets
 * small_pkt_prio, here as the direct 802.1d tag cfg80211_classify8021d() reads
 * from 256 to 263. A segment with PSH ends a write of a flow whose others are
 * full size, and in a higher access category it would overtake them.
 */
static void ppe_flow_wifi_prio(struct sk_buff *skb)
{
	unsigned int len = READ_ONCE(ppe_small_pkt_len), l3, off = ETH_HLEN;
	const u8 *nh = skb->data + ETH_HLEN;
	u8 proto;

	if (!len)
		return;

	if (skb->protocol == htons(ETH_P_IP)) {
		const struct iphdr *iph = (const void *)nh;

		l3 = ntohs(iph->tot_len);
		proto = iph->protocol;
		off += iph->ihl * 4;
	} else {
		const struct ipv6hdr *ip6h = (const void *)nh;

		l3 = sizeof(*ip6h) + ntohs(ip6h->payload_len);
		proto = ip6h->nexthdr;
		off += sizeof(*ip6h);
	}

	if (l3 > len)
		return;

	if (proto == IPPROTO_TCP &&
	    (skb_headlen(skb) < off + sizeof(struct tcphdr) ||
	     tcp_flag_byte((const struct tcphdr *)(skb->data + off)) & TCPHDR_PSH))
		return;

	skb->priority = 256 + READ_ONCE(ppe_small_pkt_prio);
}

/* A slot is one pointer, so a poll finds a flow's egress, port, VLAN, DSCP
 * and conntrack together, and none of them change while the entry is in it.
 */
static void ppe_flow_slot_set(struct qca_ppe_priv *priv,
			      struct ppe_flow_entry *entry, u32 index)
{
	rcu_assign_pointer(priv->flow_slot[index], entry);
}

/* Only the entry's own: the hardware may have handed the index on. */
static void ppe_flow_slot_clear(struct qca_ppe_priv *priv,
				struct ppe_flow_entry *entry, u32 index)
{
	if (rcu_access_pointer(priv->flow_slot[index]) == entry)
		RCU_INIT_POINTER(priv->flow_slot[index], NULL);
}

/* The shaper device. It stands where an ifb would, in front of the devices
 * a direction's flows leave by, and carries that direction's qdisc. What the
 * host forwards or sends itself is redirected to it, as to an ifb, and it
 * hands that on to the device the redirect came from, or back to the receive
 * path. A frame the PPE built for a flow is handed to it by ppe_flow_xmit()
 * instead: one for a switch port goes straight into the conduit's ring once
 * the qdisc lets it go, with no other device or qdisc on its way; one for a
 * device outside the switch, such as Wi-Fi, to that device.
 */
struct ppe_shaper {
	struct qca_ppe_priv *priv;
	struct net_device *conduit;
	/* By shaper queue: a frame of the batch the qdisc is handing over went
	 * into the conduit's ring with netdev_xmit_more() set, so the ring's
	 * doorbell is still to ring (ppe_shaper_held_set()).
	 */
	unsigned long held;
};

static const struct net_device_ops ppe_shaper_ops;

static bool ppe_shaper_is(const struct net_device *dev)
{
	return dev->netdev_ops == &ppe_shaper_ops;
}

/* Whether upload flows are built whole by the PPE: their shaper is this
 * driver's device, which sends them to the conduit.
 */
static bool ppe_flow_ul_push(struct qca_ppe_priv *priv)
{
	struct net_device *sh = priv->shaper_dev[1];

	lockdep_assert_held(&priv->flow_lock);

	return sh && priv->ul_shaper == sh->ifindex;
}

/* The driver's shaper devices take the queue wait bits of struct
 * qca_ppe_priv in two halves, download first, a bit per transmit queue.
 */
#define PPE_SHAPER_WAIT_QUEUES	(BITS_PER_LONG / 2)

/* The qdisc offers a refused frame again only once its queue runs, so the
 * queue stops until the conduit's queue @qi has room: the conduit's TX
 * completion or its open then calls ppe_shaper_tx_wake(). The stop is
 * ordered before the look at the conduit's queue, which goes on at once
 * when the room came meanwhile, or when the queue was only frozen for a
 * moment by its lock holder. A device on its way out, no longer the
 * shaper of either direction, is not stopped.
 */
static void ppe_shaper_wait(struct net_device *dev, u16 sq, u16 qi)
{
	struct ppe_shaper *sh = netdev_priv(dev);
	struct qca_ppe_priv *priv = sh->priv;
	struct netdev_queue *txq = netdev_get_tx_queue(dev, sq);
	unsigned int bit = sq;

	if (dev == READ_ONCE(priv->shaper_dev[1]))
		bit += PPE_SHAPER_WAIT_QUEUES;
	else if (dev != READ_ONCE(priv->shaper_dev[0]))
		return;
	if (sq >= PPE_SHAPER_WAIT_QUEUES)
		return;

	set_bit(bit, &priv->shaper_wait);
	netif_tx_stop_queue(txq);
	/* pairs with the smp_mb() in edma_tx_ready() */
	smp_mb();
	if (qca_edma_port_xmit_ready(sh->conduit, qi))
		netif_tx_wake_queue(txq);
}

/**
 * ppe_shaper_tx_wake - the conduit's transmit queue has room again
 * @ds: the switch
 * @queue: the conduit queue
 *
 * Wakes every queue of the driver's shaper devices that stopped for @queue
 * (ppe_shaper_wait()), by the folding ppe_shaper_conduit_xmit() uses now,
 * so that a queue that stopped before the conduit's queues changed in
 * number is woken by the conduit's open that follows the change.
 * Called with bottom halves off; the shaper devices are freed only after
 * an RCU grace period once they are no longer named here.
 */
void ppe_shaper_tx_wake(struct dsa_switch *ds, unsigned int queue)
{
	struct qca_ppe_priv *priv = ds_to_priv(ds);
	unsigned long wait = READ_ONCE(priv->shaper_wait);
	unsigned int d, sq, n, bit;

	if (!wait)
		return;

	for (d = 0; d < ARRAY_SIZE(priv->shaper_dev); d++) {
		struct net_device *dev = READ_ONCE(priv->shaper_dev[d]);
		struct ppe_shaper *sh;

		if (!dev)
			continue;
		sh = netdev_priv(dev);
		n = READ_ONCE(sh->conduit->real_num_tx_queues);
		for (sq = 0; sq < min_t(unsigned int, dev->real_num_tx_queues,
					PPE_SHAPER_WAIT_QUEUES); sq++) {
			bit = d * PPE_SHAPER_WAIT_QUEUES + sq;
			if (!(wait & BIT(bit)) || !n || sq % n != queue)
				continue;
			if (test_and_clear_bit(bit, &priv->shaper_wait))
				netif_tx_wake_queue(netdev_get_tx_queue(dev, sq));
		}
	}
}

/* What ppe_shaper_conduit_xmit() leaves for the end of the batch. A queue
 * past the bits of @held is always taken as holding frames.
 */
static void ppe_shaper_held_set(struct ppe_shaper *sh, u16 sq, bool held)
{
	if (sq >= BITS_PER_LONG)
		return;
	if (held) {
		if (!test_bit(sq, &sh->held))
			set_bit(sq, &sh->held);
	} else if (test_bit(sq, &sh->held)) {
		clear_bit(sq, &sh->held);
	}
}

static bool ppe_shaper_held_take(struct ppe_shaper *sh, u16 sq)
{
	if (sq >= BITS_PER_LONG)
		return true;

	return test_bit(sq, &sh->held) && test_and_clear_bit(sq, &sh->held);
}

/* Into the conduit's ring for switch port @port, as the conduit's own
 * transmit would be called from its qdisc, on the queue of the ring the
 * frame arrived on. A full ring leaves the frame in the shaper's qdisc,
 * which offers it again. With @src, @port is the port the switch takes the
 * frame as received on, which it then looks up and forwards itself.
 */
static netdev_tx_t ppe_shaper_conduit_xmit(struct sk_buff *skb,
					   struct net_device *dev,
					   unsigned int port, bool src)
{
	struct ppe_shaper *sh = netdev_priv(dev);
	struct net_device *conduit = sh->conduit;
	struct netdev_queue *txq;
	unsigned int len = skb->len;
	netdev_tx_t rc;
	u16 qi, sq;

	/* The conduit's transmit picks its ring by the frame's queue mapping,
	 * which has to name the queue locked here: the conduit can have fewer
	 * queues than the shaper. A refused frame goes back to the qdisc with
	 * the shaper's queue it came from.
	 */
	sq = skb_get_queue_mapping(skb);
	qi = sq;
	if (unlikely(qi >= conduit->real_num_tx_queues))
		qi %= conduit->real_num_tx_queues;
	txq = netdev_get_tx_queue(conduit, qi);

	skb->dev = conduit;
	skb_set_queue_mapping(skb, qi);
	__netif_tx_lock(txq, smp_processor_id());
	if (unlikely(netif_xmit_frozen_or_stopped(txq)))
		rc = NETDEV_TX_BUSY;
	else if (src)
		rc = qca_edma_src_port_xmit(skb, conduit, port);
	else
		rc = qca_edma_port_xmit(skb, conduit, port);
	/* The refusal ends the batch. A queue the conduit stopped has had its
	 * doorbell rung; one that is only frozen, or one that refused a
	 * source-port frame behind the frames waiting there for room, may
	 * still hold the batch's earlier frames.
	 */
	if (unlikely(rc == NETDEV_TX_BUSY) && !netif_tx_queue_stopped(txq))
		qca_edma_port_flush(conduit, qi);
	__netif_tx_unlock(txq);

	if (unlikely(rc == NETDEV_TX_BUSY)) {
		ppe_shaper_held_set(sh, sq, false);
		skb->dev = dev;
		skb_set_queue_mapping(skb, sq);
		atomic_inc(&sh->priv->shaper_busy);
		ppe_shaper_wait(dev, sq, qi);
		return NETDEV_TX_BUSY;
	}
	ppe_shaper_held_set(sh, sq, netdev_xmit_more());
	dev_sw_netstats_tx_add(dev, 1, len);

	return NETDEV_TX_OK;
}

/* A frame of a batch that does not go into the conduit's ring rings the
 * doorbell for the frames of the batch before it when it is the last.
 */
static void ppe_shaper_conduit_flush(struct net_device *conduit, u16 qi)
{
	struct netdev_queue *txq;

	if (unlikely(qi >= conduit->real_num_tx_queues))
		qi %= conduit->real_num_tx_queues;
	txq = netdev_get_tx_queue(conduit, qi);

	__netif_tx_lock(txq, smp_processor_id());
	if (!netif_tx_queue_stopped(txq))
		qca_edma_port_flush(conduit, qi);
	__netif_tx_unlock(txq);
}

/* The uplink's path as ppe_flow_shaper_path() last wrote it, for a reader
 * that does not hold flow_lock.
 */
struct ppe_ul_path {
	u64 h_dest;
	u64 h_source;
	int dev;
	int port;
	u16 vid;
	__be16 tpid;
	u16 sid;
};

static void ppe_flow_ul_read(struct qca_ppe_priv *priv, struct ppe_ul_path *ul)
{
	unsigned int seq;

	do {
		seq = read_seqbegin(&priv->ul_seq);
		ul->dev = priv->ul_dev;
		ul->port = priv->ul_port;
		ul->vid = priv->ul_vid;
		ul->tpid = priv->ul_tpid;
		ul->sid = priv->ul_sid;
		ul->h_dest = priv->ul_h_dest;
		ul->h_source = priv->ul_h_source;
	} while (read_seqretry(&priv->ul_seq, seq));
}

/* What the host routed to a PPPoE uplink, redirected here from its egress:
 * built the way the switch builds an offloaded upload frame, with the
 * session, the VLAN tag and the port the uplink's own path resolves to, so
 * that it too goes straight to the conduit rather than through the PPP,
 * PPPoE, VLAN and switch port devices. The tag is the uplink VLAN's own,
 * 802.1Q or 802.1ad. Anything else, a path with two VLANs included, goes the
 * ifb way.
 */
static int ppe_shaper_ul_frame(struct qca_ppe_priv *priv, struct sk_buff *skb,
			       struct net_device *to, struct net_device *conduit)
{
	struct ppe_ul_path ul;
	struct pppoe_hdr *ph;
	struct ethhdr *eth;
	__be16 proto;
	int len;

	ppe_flow_ul_read(priv, &ul);
	if (to->ifindex != ul.dev ||
	    to->type != ARPHRD_PPP || ul.port < 0 || !ul.sid ||
	    (ul.vid && !ul.tpid) || skb_is_gso(skb) ||
	    skb->from_ingress || skb_network_offset(skb))
		return -1;

	if (skb->protocol == htons(ETH_P_IP))
		proto = htons(PPP_IP);
	else if (skb->protocol == htons(ETH_P_IPV6))
		proto = htons(PPP_IPV6);
	else
		return -1;

	if (skb->ip_summed == CHECKSUM_PARTIAL && skb_checksum_help(skb))
		return -1;
	if (skb_cow_head(skb, ETH_HLEN + PPPOE_SES_HLEN +
			 conduit->needed_headroom))
		return -1;

	len = skb->len;
	*(__be16 *)__skb_push(skb, sizeof(proto)) = proto;
	ph = __skb_push(skb, sizeof(*ph));
	ph->ver = 1;
	ph->type = 1;
	ph->code = 0;
	ph->sid = htons(ul.sid);
	ph->length = htons(len + sizeof(proto));
	eth = __skb_push(skb, ETH_HLEN);
	u64_to_ether_addr(ul.h_dest, eth->h_dest);
	u64_to_ether_addr(ul.h_source, eth->h_source);
	eth->h_proto = htons(ETH_P_PPP_SES);
	skb_reset_mac_header(skb);
	skb->protocol = htons(ETH_P_PPP_SES);
	if (ul.vid)
		__vlan_hwaccel_put_tag(skb, ul.tpid, ul.vid);

	return ul.port;
}

static void ppe_shaper_port_set(struct qca_ppe_priv *priv, struct sk_buff *skb,
				unsigned int port)
{
	skb_dst_drop(skb);
	skb_dst_set(skb, dst_clone(&priv->shaper_md[port]->dst));
}

static int ppe_shaper_port_get(struct qca_ppe_priv *priv,
			       const struct sk_buff *skb)
{
	struct metadata_dst *md = skb_metadata_dst(skb);
	u32 port;

	if (!md || md->type != METADATA_HW_PORT_MUX)
		return -1;

	port = md->u.port_info.port_id;
	if (port >= PPE_NUM_PORTS || md != priv->shaper_md[port])
		return -1;

	return port;
}

/* The PPPoE session header of a frame the PPE built for the uplink, behind
 * its C-tag when the tag is in the frame, or NULL.
 */
static struct pppoe_hdr *ppe_shaper_pppoe(struct sk_buff *skb)
{
	unsigned int off = ETH_HLEN;
	__be16 type;

	/* only a frame that starts at its Ethernet header, an IP packet
	 * redirected from the uplink has its network header at the start
	 */
	if (skb_network_offset(skb) < ETH_HLEN + PPPOE_SES_HLEN ||
	    skb_headlen(skb) < ETH_HLEN + VLAN_HLEN + PPPOE_SES_HLEN)
		return NULL;
	type = ((struct ethhdr *)skb->data)->h_proto;
	if (type == htons(ETH_P_8021Q)) {
		type = ((struct vlan_hdr *)(skb->data + off))->h_vlan_encapsulated_proto;
		off += VLAN_HLEN;
	}
	if (type != htons(ETH_P_PPP_SES))
		return NULL;

	return (struct pppoe_hdr *)(skb->data + off);
}

/* A segment of a merged upload carries the session length of the aggregate,
 * which skb_segment_list() copied from its head: each frame gets its own
 * here, before it leaves. Return: false when the frame cannot be written.
 */
static bool ppe_shaper_pppoe_len(struct qca_ppe_priv *priv, struct sk_buff *skb)
{
	struct pppoe_hdr *ph = ppe_shaper_pppoe(skb);
	__be16 len;

	if (!ph)
		return true;
	len = htons(skb->len - ((u8 *)(ph + 1) - skb->data));
	if (ph->length == len)
		return true;

	if (skb_header_cloned(skb)) {
		if (pskb_expand_head(skb, 0, 0, GFP_ATOMIC))
			return false;
		ph = ppe_shaper_pppoe(skb);
	}
	ph->length = len;
	atomic_inc(&priv->shaper_pppoe_len);

	return true;
}

/* A frame for a switch port goes into the conduit's ring by
 * qca_edma_port_xmit(), and a virtual port's upload queued here before the PPE
 * by qca_edma_src_port_xmit(), past the validation the stack gives a frame of
 * the conduit's own. So it is validated here as one: against the conduit's
 * features and its features check, so that a GSO frame the engine cannot cut
 * itself is segmented on the way out of the shaper, as it would be on the
 * way into the conduit. Any other frame is validated again by the device it
 * is handed on to. A merged upload is cut here, by the stack before the
 * transmit, as the qdisc's own split would: whether the engine's segmentation
 * rewrites a PPPoE session's length is not known, so it is not asked to.
 */
static netdev_features_t ppe_shaper_features_check(struct sk_buff *skb,
						   struct net_device *dev,
						   netdev_features_t features)
{
	struct ppe_shaper *sh = netdev_priv(dev);
	struct net_device *conduit = sh->conduit;

	if (skb_is_gso(skb) && ppe_shaper_pppoe(skb))
		features &= ~NETIF_F_GSO_MASK;

	features = vlan_features_check(skb, features);
	if (ppe_shaper_port_get(sh->priv, skb) < 0) {
		/* Only a frame for a switch port is sent as a frame list
		 * whole; any other leaves the shaper as before, cut.
		 */
		features &= ~NETIF_F_GSO_FRAGLIST;
		if (ppe_vp_shaper_port(sh->priv, skb) < 0)
			return features;
	}

	features = netdev_intersect_features(features, conduit->features);
	if (conduit->netdev_ops->ndo_features_check)
		features = conduit->netdev_ops->ndo_features_check(skb, conduit,
								   features);

	return features;
}

/* A frame ppe_flow_xmit() built for a switch port carries this driver's dst
 * for that port, and one a virtual port's flow put here before the PPE the
 * dst of that port (ppe_vp_shaper_port()), which goes into the PPE as
 * received on it; anything else came by a redirect and names the device to
 * hand it on to in skb_iif, as for an ifb, which drops the rest.
 */
static netdev_tx_t __ppe_shaper_xmit(struct sk_buff *skb,
				     struct net_device *dev)
{
	struct ppe_shaper *sh = netdev_priv(dev);
	bool more = netdev_xmit_more();
	struct net_device *to = NULL;
	int port;

	port = ppe_shaper_port_get(sh->priv, skb);
	if (port >= 0) {
		if (unlikely(!ppe_shaper_pppoe_len(sh->priv, skb))) {
			if (!more &&
			    ppe_shaper_held_take(sh, skb_get_queue_mapping(skb)))
				ppe_shaper_conduit_flush(sh->conduit,
							 skb_get_queue_mapping(skb));
			dev_core_stats_tx_dropped_inc(dev);
			kfree_skb(skb);
			return NETDEV_TX_OK;
		}
		return ppe_shaper_conduit_xmit(skb, dev, port, false);
	}

	port = ppe_vp_shaper_port(sh->priv, skb);
	if (port >= 0)
		return ppe_shaper_conduit_xmit(skb, dev, port, true);

	if (skb->redirected)
		to = dev_get_by_index_rcu(dev_net(dev), skb->skb_iif);
	if (unlikely(!to)) {
		if (!more &&
		    ppe_shaper_held_take(sh, skb_get_queue_mapping(skb)))
			ppe_shaper_conduit_flush(sh->conduit,
						 skb_get_queue_mapping(skb));
		dev_core_stats_tx_dropped_inc(dev);
		kfree_skb(skb);
		return NETDEV_TX_OK;
	}

	if (dev == READ_ONCE(sh->priv->shaper_dev[1])) {
		port = ppe_shaper_ul_frame(sh->priv, skb, to, sh->conduit);
		if (port >= 0)
			return ppe_shaper_conduit_xmit(skb, dev, port, false);
	}

	/* more was read on entry: the transmit this frame is handed to
	 * below sets the flag for its own batch. Only a batch that left a
	 * frame in the conduit's ring takes the conduit's locks here.
	 */
	if (!more && ppe_shaper_held_take(sh, skb_get_queue_mapping(skb)))
		ppe_shaper_conduit_flush(sh->conduit,
					 skb_get_queue_mapping(skb));

	/* As an ifb hands a frame on: tc and netfilter are skipped on the
	 * way out, so that the redirect that brought it is not taken again.
	 */
	dev_sw_netstats_tx_add(dev, 1, skb->len);
	skb->redirected = 0;
#ifdef CONFIG_NET_CLS_ACT
	skb->tc_skip_classify = 1;
#endif
	nf_skip_egress(skb, true);
	skb->dev = to;
	skb->skb_iif = dev->ifindex;

	if (skb->from_ingress) {
		skb_pull_rcsum(skb, skb->mac_len);
		netif_rx(skb);
	} else {
		dev_queue_xmit(skb);
	}

	return NETDEV_TX_OK;
}

/* The device counts what its qdisc hands it as received and what it passes
 * on as sent, as an ifb does, so that a tool written for the ifb it stands in
 * for reads the shaped rate from either counter. A frame the conduit refuses
 * goes back to the qdisc and is counted when it comes again.
 */
static netdev_tx_t ppe_shaper_xmit(struct sk_buff *skb, struct net_device *dev)
{
	unsigned int len = skb->len;
	netdev_tx_t rc;

	rc = __ppe_shaper_xmit(skb, dev);
	if (rc == NETDEV_TX_OK)
		dev_sw_netstats_rx_add(dev, len);

	return rc;
}

static const struct net_device_ops ppe_shaper_ops = {
	.ndo_start_xmit = ppe_shaper_xmit,
	.ndo_features_check = ppe_shaper_features_check,
	.ndo_validate_addr = eth_validate_addr,
	.ndo_get_stats64 = dev_get_tstats64,
};

/* The checksum is offered per protocol, as the conduit offers it. A frame
 * for the conduit's ring is validated with the features
 * ppe_shaper_features_check() takes from the conduit, which
 * netif_skb_features() applies as a mask of these: NETIF_F_HW_CSUM here
 * would mask out the conduit's NETIF_F_IP_CSUM and NETIF_F_IPV6_CSUM, so the
 * stack would checksum and segment every such frame in software.
 */
#define PPE_SHAPER_FEATURES	(NETIF_F_IP_CSUM | NETIF_F_IPV6_CSUM | \
				 NETIF_F_SG | NETIF_F_FRAGLIST | \
				 NETIF_F_TSO_ECN | NETIF_F_TSO | NETIF_F_TSO6 | \
				 NETIF_F_GSO_ENCAP_ALL | NETIF_F_HIGHDMA | \
				 NETIF_F_HW_VLAN_CTAG_TX | \
				 NETIF_F_HW_VLAN_STAG_TX)

static void ppe_shaper_setup(struct net_device *dev)
{
	dev->netdev_ops = &ppe_shaper_ops;
	ether_setup(dev);
	dev->tx_queue_len = 32;
	dev->features |= PPE_SHAPER_FEATURES;
	/* for a switch port's frame only (ppe_shaper_features_check()) */
	dev->features |= NETIF_F_GSO_FRAGLIST;
	dev->hw_features |= dev->features;
	dev->hw_enc_features |= dev->features;
	dev->vlan_features |= PPE_SHAPER_FEATURES & ~(NETIF_F_HW_VLAN_CTAG_TX |
						      NETIF_F_HW_VLAN_STAG_TX);
	dev->vlan_features |= NETIF_F_GSO_FRAGLIST;
	dev->flags |= IFF_NOARP;
	dev->flags &= ~IFF_MULTICAST;
	dev->priv_flags &= ~IFF_TX_SKB_SHARING;
	dev->lltx = true;
	dev->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
	netif_keep_dst(dev);
	eth_hw_addr_random(dev);
	dev->needs_free_netdev = true;
	dev->min_mtu = 0;
	dev->max_mtu = 0;
	netif_set_tso_max_size(dev, GSO_MAX_SIZE);
}

static struct net_device *ppe_shaper_create(struct qca_ppe_priv *priv,
					    const char *name)
{
	struct net_device *dev;
	struct ppe_shaper *sh;
	int ret;

	dev = alloc_netdev_mqs(sizeof(*sh), name, NET_NAME_USER,
			       ppe_shaper_setup, num_possible_cpus(), 1);
	if (!dev)
		return ERR_PTR(-ENOMEM);
	sh = netdev_priv(dev);
	sh->priv = priv;
	sh->conduit = dsa_to_port(&priv->ds, QCA_PPE_CPU_PORT)->conduit;

	ret = register_netdev(dev);
	if (ret) {
		free_netdev(dev);
		return ERR_PTR(ret);
	}

	return dev;
}

/* An upload frame the PPE built for the shaper device carries its PPPoE
 * header already; the qdisc classifies and marks by the IP header behind it,
 * which the network header points at. The uplink's VLAN tag, @vid, is in the
 * frame or, when the engine took it off on the way to the CPU, added on the
 * way out as the host would.
 */
static bool ppe_flow_push_parse(struct sk_buff *skb, u16 vid)
{
	unsigned int off = ETH_HLEN;
	__be16 type = eth_hdr(skb)->h_proto;

	if (eth_type_vlan(type)) {
		if (skb_headlen(skb) < off + VLAN_HLEN)
			return false;
		type = ((struct vlan_hdr *)(skb->data + off))->h_vlan_encapsulated_proto;
		off += VLAN_HLEN;
	} else if (vid) {
		__vlan_hwaccel_put_tag(skb, htons(ETH_P_8021Q), vid);
	}

	if (type == htons(ETH_P_PPP_SES)) {
		__be16 ppp;

		if (skb_headlen(skb) < off + PPPOE_SES_HLEN)
			return false;
		ppp = *(__be16 *)(skb->data + off + sizeof(struct pppoe_hdr));
		type = ppp == htons(PPP_IP) ? htons(ETH_P_IP) :
		       ppp == htons(PPP_IPV6) ? htons(ETH_P_IPV6) : 0;
		off += PPPOE_SES_HLEN;
	}

	if (type != htons(ETH_P_IP) && type != htons(ETH_P_IPV6))
		return false;

	skb->protocol = type;
	skb_set_network_header(skb, off);
	/* the segmentation of a merged frame copies this much of the head */
	skb_reset_mac_len(skb);

	return true;
}

/* The index in a frame's preheader is all that names its flow, and a frame the
 * PPE routed before its flow's entry was deleted may be read after the index
 * went to another flow. The PPE wrote its flow's translated tuple into it,
 * so a frame whose tuple is not the entry's is another flow's. An IPv6 frame
 * with an extension header is told by its addresses alone. A frame whose
 * headers end before the tuple, or that carries neither IPv4 nor IPv6, is
 * told neither way.
 */
enum ppe_flow_frame {
	PPE_FRAME_OF_FLOW,
	PPE_FRAME_OTHER_FLOW,
	PPE_FRAME_UNPARSED,
};

static enum ppe_flow_frame ppe_flow_frame_of(const struct ppe_flow_entry *entry,
					     const struct sk_buff *skb)
{
	unsigned int len = skb_headlen(skb), off = ETH_HLEN;
	const u8 *d = skb->data;
	const __be16 *ports;
	__be16 type;
	int i;

	if (len < ETH_HLEN)
		return PPE_FRAME_UNPARSED;
	type = ((const struct ethhdr *)d)->h_proto;
	for (i = 0; i < 2 && eth_type_vlan(type); i++) {
		if (len < off + VLAN_HLEN)
			return PPE_FRAME_UNPARSED;
		type = ((const struct vlan_hdr *)(d + off))->h_vlan_encapsulated_proto;
		off += VLAN_HLEN;
	}
	if (type == htons(ETH_P_PPP_SES)) {
		__be16 ppp;

		if (len < off + PPPOE_SES_HLEN)
			return PPE_FRAME_UNPARSED;
		ppp = *(const __be16 *)(d + off + sizeof(struct pppoe_hdr));
		type = ppp == htons(PPP_IP) ? htons(ETH_P_IP) :
		       ppp == htons(PPP_IPV6) ? htons(ETH_P_IPV6) : 0;
		off += PPPOE_SES_HLEN;
	}

	if (type == htons(ETH_P_IP)) {
		const struct iphdr *iph = (const void *)(d + off);

		if (len < off + sizeof(*iph) || iph->ihl < 5)
			return PPE_FRAME_UNPARSED;
		if (entry->v6 || iph->protocol != entry->proto ||
		    iph->saddr != entry->addr.v4[0] ||
		    iph->daddr != entry->addr.v4[1])
			return PPE_FRAME_OTHER_FLOW;
		off += iph->ihl * 4;
	} else if (type == htons(ETH_P_IPV6)) {
		const struct ipv6hdr *ip6h = (const void *)(d + off);

		if (len < off + sizeof(*ip6h))
			return PPE_FRAME_UNPARSED;
		if (!entry->v6 ||
		    !ipv6_addr_equal(&ip6h->saddr, &entry->addr.v6[0]) ||
		    !ipv6_addr_equal(&ip6h->daddr, &entry->addr.v6[1]))
			return PPE_FRAME_OTHER_FLOW;
		if (ip6h->nexthdr != entry->proto)
			return ipv6_ext_hdr(ip6h->nexthdr) ? PPE_FRAME_OF_FLOW :
							     PPE_FRAME_OTHER_FLOW;
		off += sizeof(*ip6h);
	} else {
		return PPE_FRAME_UNPARSED;
	}

	if (entry->proto == IPPROTO_GRE)
		return PPE_FRAME_OF_FLOW;
	if (len < off + sizeof(entry->port))
		return PPE_FRAME_UNPARSED;
	ports = (const __be16 *)(d + off);

	return ports[0] == entry->port[0] && ports[1] == entry->port[1] ?
	       PPE_FRAME_OF_FLOW : PPE_FRAME_OTHER_FLOW;
}

/**
 * ppe_flow_gso - what the egress of a flow takes as one GSO frame
 * @ds: the switch
 * @skb: a frame of the flow, with skb->data at its Ethernet header
 * @flow: the flow index from the frame's receive preheader
 * @gso: filled with the limits of the devices the frame passes
 *
 * ppe_flow_xmit() sends a frame to the flow's device, or into the download
 * shaper in front of it, by dev_queue_xmit(), so a merged frame meets the
 * same qdiscs as a single one, and a qdisc that splits GSO frames splits it
 * into the frames it was made of. The limits are those of the devices the
 * frame passes: the flow's device, or for a download flow the shaper device
 * and what it hands the frame to, which for a switch port behind this
 * driver's own shaper is the conduit, not the flow's device. An upload the
 * PPE built whole for the driver's own upload shaper device takes it with the
 * limits of that device, which cuts it into its frames
 * (ppe_shaper_features_check()) and gives each its own PPPoE length; any
 * other upload flow is not merged: the uplink is shaped per frame. A
 * download for a switch port behind the driver's own shaper device is merged
 * into a frame list (@gso's flist), which the shaper's qdisc cuts back into
 * the frames received, and which the conduit sends whole as one TSO frame.
 *
 * Called from the EDMA NAPI poll.
 *
 * Return: false when the flow has no egress that takes a merged frame, or
 * @skb is not of the flow.
 */
bool ppe_flow_gso(struct dsa_switch *ds, const struct sk_buff *skb, u32 flow,
		  struct qca_edma_gso *gso)
{
	struct qca_ppe_priv *priv = ds_to_priv(ds);
	const struct ppe_flow_entry *entry;
	struct net_device *dev, *shaper;
	u64 xdev;

	if (flow >= priv->data->num_flow_entries)
		return false;
	entry = rcu_dereference_bh(priv->flow_slot[flow]);
	if (!entry || ppe_flow_frame_of(entry, skb) != PPE_FRAME_OF_FLOW)
		return false;
	xdev = entry->xdev;

	dev = rcu_dereference_bh(entry->xndev);
	if (!dev || !netif_running(dev))
		return false;

	gso->flist = false;
	if ((xdev & (PPE_XDEV_UL | PPE_XDEV_PUSH | PPE_XDEV_VPQ)) ==
	    (PPE_XDEV_UL | PPE_XDEV_PUSH)) {
		if (!ppe_shaper_is(dev))
			return false;
		gso->features = dev->features;
		gso->max_segs = dev->gso_max_segs;
		gso->max_size = dev->gso_max_size;
		return true;
	}
	if (xdev & (PPE_XDEV_UL | PPE_XDEV_PUSH))
		return false;

#if IS_ENABLED(CONFIG_CFG80211_HEADERS)
	/* The segments of a frame that ppe_flow_wifi_prio() ranks by its own
	 * length would be ranked by the length of the whole.
	 */
	if (dev->ieee80211_ptr &&
	    skb->len - ETH_HLEN <= READ_ONCE(ppe_small_pkt_len))
		return false;
#endif

	gso->features = dev->features;
	gso->max_segs = dev->gso_max_segs;
	gso->max_size = dev->gso_max_size;

	if (xdev & PPE_XDEV_DL) {
		shaper = rcu_dereference_bh(priv->dl_ndev);
		if (shaper && netif_running(shaper)) {
			/* as ppe_flow_xmit() and ppe_shaper_xmit() send it */
			if (entry->xport && ppe_shaper_is(shaper)) {
				struct ppe_shaper *sh = netdev_priv(shaper);

				dev = sh->conduit;
				gso->features = dev->features;
				gso->max_segs = dev->gso_max_segs;
				gso->max_size = dev->gso_max_size;
			}
			gso->features &= shaper->features;
			gso->max_segs = min(gso->max_segs, shaper->gso_max_segs);
			gso->max_size = min(gso->max_size, shaper->gso_max_size);
			/* The shaper's qdisc may cut the frame; whole, it goes
			 * into the conduit's ring, which sends a frame list as
			 * one TSO frame.
			 */
			gso->flist = entry->xport && ppe_shaper_is(shaper) &&
				     (gso->features & NETIF_F_GSO_FRAGLIST);
		}
	}

	return true;
}

/**
 * ppe_flow_xmit - send a frame the PPE routed to the CPU port for a flow
 * @ds: the switch
 * @skb: the frame, with skb->data at its Ethernet header
 * @flow: the flow index from the frame's receive preheader
 *
 * The flow's egress is a device outside the switch, or behind a software
 * shaper. The frame arrives finished, so it goes straight out. Called from
 * the EDMA NAPI poll.
 *
 * Return: false, with @skb untouched, when the index names no flow with such
 * an egress or a flow the frame is not of; true once @skb has been sent or
 * freed.
 */
bool ppe_flow_xmit(struct dsa_switch *ds, struct sk_buff *skb, u32 flow)
{
	struct qca_ppe_priv *priv = ds_to_priv(ds);
	struct net_device *dev, *shaper, *uplink;
	const struct ppe_flow_entry *entry;
	enum ppe_flow_frame match;
	u64 xdev;
	int up;
	u8 xport;

	if (flow >= priv->data->num_flow_entries)
		return false;
	entry = rcu_dereference_bh(priv->flow_slot[flow]);
	if (!entry)
		return false;
	match = ppe_flow_frame_of(entry, skb);
	if (unlikely(match != PPE_FRAME_OF_FLOW)) {
		atomic_inc(match == PPE_FRAME_OTHER_FLOW ?
			   &priv->flow_xmit_other_flow :
			   &priv->flow_xmit_unparsed);
		return false;
	}
	xdev = entry->xdev;

	dev = rcu_dereference_bh(entry->xndev);
	if (unlikely(!dev || !netif_running(dev)))
		goto drop;

	/* An upload shaper may sit on an ifb in front of the uplink, as the
	 * download one does: the frame is then built for the uplink and the
	 * ifb hands it on there once its qdisc lets it go. A frame the PPE
	 * built whole needs no uplink.
	 */
	uplink = dev;
	up = READ_ONCE(priv->uplink_dev);
	if ((xdev & (PPE_XDEV_UL | PPE_XDEV_PUSH)) == PPE_XDEV_UL && up &&
	    up != dev->ifindex) {
		uplink = rcu_dereference_bh(priv->uplink_ndev);
		if (unlikely(!uplink || !netif_running(uplink)))
			goto drop;
	}

	/* What the egress classifies on - tc, the Wi-Fi access category -
	 * reads the IP header and the flow hash, so both are set as the
	 * receive path would have. The flow index is unique per flow.
	 */
	skb->dev = dev;
	skb_reset_mac_header(skb);
	skb_set_network_header(skb, ETH_HLEN);
	skb->protocol = eth_hdr(skb)->h_proto;
	skb_set_hash(skb, hash_32(flow, 32), PKT_HASH_TYPE_L4);

	if (xdev & PPE_XDEV_PUSH) {
		if (unlikely(!ppe_flow_push_parse(skb, READ_ONCE(priv->ul_vid))))
			goto drop;
	} else if ((xdev & PPE_XDEV_UL) && uplink->type != ARPHRD_ETHER) {
		/* An uplink that is not Ethernet, PPPoE's ppp device, takes
		 * the IP packet and builds its own link header.
		 */
		__skb_pull(skb, ETH_HLEN);
		skb_reset_network_header(skb);
		skb_reset_mac_header(skb);
	}

	/* an aggregate's frame list keeps a header per segment */
	if (entry->dscp && ppe_flow_dscp_segs(skb, entry->dscp & 0x3f))
		goto drop;

	if ((xdev & PPE_XDEV_PUSH) && skb_is_gso(skb)) {
		atomic_inc(&priv->flow_ul_aggs);
		atomic_add(skb_shinfo(skb)->gso_segs, &priv->flow_ul_agg_segs);
	}

#if IS_ENABLED(CONFIG_CFG80211_HEADERS)
	if (dev->ieee80211_ptr)
		ppe_flow_wifi_prio(skb);
#endif

	xport = entry->xport;

	/* Into the download shaper the way act_mirred sends an egress frame
	 * to an ifb: the ifb sends it on to skb_iif once its qdisc lets it go.
	 * The driver's own shaper device sends a frame for a switch port to
	 * the conduit instead. A shaper that has gone away leaves the frame
	 * unshaped, not lost. The LAN VLAN tag is the egress's, so the frame
	 * carries it either way.
	 */
	if (xdev & PPE_XDEV_DL) {
		if (entry->vid)
			__vlan_hwaccel_put_tag(skb, htons(ETH_P_8021Q),
					       entry->vid);
		shaper = rcu_dereference_bh(priv->dl_ndev);
		if (likely(shaper && netif_running(shaper))) {
			skb->dev = shaper;
			if (xport && ppe_shaper_is(shaper)) {
				ppe_shaper_port_set(priv, skb, xport - 1);
			} else {
				skb->skb_iif = dev->ifindex;
				skb_set_redirected(skb, false);
			}
		} else {
			atomic_inc(&priv->flow_shaper_miss);
		}
	} else if (xdev & PPE_XDEV_UL) {
		ppe_flow_ct_attach(entry, skb);
		if (xdev & PPE_XDEV_PUSH) {
			if (unlikely(!xport))
				goto drop;
			ppe_shaper_port_set(priv, skb, xport - 1);
		} else if (uplink != dev) {
			skb->skb_iif = uplink->ifindex;
			skb_set_redirected(skb, false);
		}
	}

	dev_queue_xmit(skb);
	return true;

drop:
	atomic_inc(&priv->flow_xmit_drop);
	kfree_skb(skb);
	return true;
}

/**
 * ppe_flow_vp_shape - queue a virtual port's upload frame in the upload qdisc
 * @priv: the switch
 * @f: the flow the frame belongs to, found under RCU
 * @skb: the frame, with skb->data at its network header and its Ethernet
 *	header in front
 * @md: the virtual port's dst (ppe_vp_shaper_port())
 *
 * The frame of a flow ppe_flow_shape() gave PPE_XDEV_VPQ goes into the upload
 * shaper's qdisc as it arrived, and from there into the PPE as received on its
 * virtual port, which looks it up, translates it, adds PPPoE and VLAN and sends
 * it out of the uplink's port. Before the qdisc it is given what a frame of
 * the same connection on the host's path has there, so that the qdisc keys
 * both alike: the connection's conntrack, for CAKE's nat mode to see the
 * station; the DSCP of the conntrack mark; and the queue and hash the host's
 * frame gets. A host frame reaches the shaper through the uplink's single
 * transmit queue, which resets the queue mapping, and keeps the receive hash;
 * CAKE takes that hash as the flow's unless conntrack changed its keys, which
 * is the case for a translated frame. This frame is not translated yet, so
 * its hash is kept for the transmit queue but not offered to CAKE as an L4
 * one, which makes CAKE hash the conntrack's keys for it as well. An IPv6 or
 * an untranslated IPv4 frame keeps the hash CAKE takes for the host's frame.
 *
 * A frame longer than the uplink's MTU is left to the host's path, which
 * fragments it or answers it: the PPE would hand it back after the qdisc, and
 * the host's path would queue it a second time. Called from the virtual
 * port's ingress hook, under RCU.
 *
 * Return: what was done with @skb, see enum ppe_vp_shape.
 */
enum ppe_vp_shape ppe_flow_vp_shape(struct qca_ppe_priv *priv,
				    const struct ppe_vp_flow *f,
				    struct sk_buff *skb,
				    struct metadata_dst *md)
{
	const struct ppe_flow_entry *entry =
		container_of(f, struct ppe_flow_entry, vpf);
	struct net_device *dev, *up;
	unsigned int mtu;

	dev = rcu_dereference(entry->xndev);
	if (unlikely(!dev || !netif_running(dev) || !ppe_shaper_is(dev))) {
		atomic_inc(&priv->flow_shaper_miss);
		return PPE_VP_SHAPE_PPE;
	}

	up = rcu_dereference(priv->uplink_ndev);
	mtu = up ? READ_ONCE(up->mtu) : 0;
	if (mtu && (skb_is_gso(skb) ? !skb_gso_validate_network_len(skb, mtu) :
				      skb->len > mtu))
		return PPE_VP_SHAPE_HOST;

	if (entry->dscp && ppe_flow_dscp_segs(skb, entry->dscp & 0x3f))
		return PPE_VP_SHAPE_HOST;

	if (!skb_get_nfct(skb))
		ppe_flow_ct_attach(entry, skb);

	if (!entry->v6 &&
	    (entry->addr.v4[0] != f->key.addr.v4[0] ||
	     entry->addr.v4[1] != f->key.addr.v4[1] ||
	     entry->port[0] != f->key.port[0] ||
	     entry->port[1] != f->key.port[1]) && skb->l4_hash) {
		skb->l4_hash = 0;
		skb->sw_hash = 1;
	}
	skb_set_queue_mapping(skb, 0);

	__skb_push(skb, ETH_HLEN);
	skb_dst_drop(skb);
	skb_dst_set(skb, dst_clone(&md->dst));
	skb->dev = dev;
	dev_queue_xmit(skb);

	return PPE_VP_SHAPE_QUEUED;
}

/* Flows already handed over keep the DSCP they were built with, so a change
 * rebuilds them.
 */
void ppe_flow_ct_dscp_set(struct qca_ppe_priv *priv, bool on)
{
	guard(mutex)(&priv->flow_lock);
	guard(mutex)(&priv->vlan_lock);

	if (priv->ct_dscp == on)
		return;
	priv->ct_dscp = on;
	ppe_flow_shaper_drop(priv, false);
	ppe_flow_shaper_drop(priv, true);
}

void ppe_flow_uplink_get(struct qca_ppe_priv *priv, char *name)
{
	guard(mutex)(&priv->flow_lock);

	strscpy(name, priv->uplink_name, IFNAMSIZ);
}

/* Name the WAN's L3 device, or clear it with an empty name. It decides which
 * flows are the shaped ones in both directions, so the flows of both are
 * rebuilt.
 */
int ppe_flow_uplink_set(struct qca_ppe_priv *priv, const char *name)
{
	struct net_device *dev;
	int ifindex = 0;

	if (*name) {
		dev = dev_get_by_name(&init_net, name);
		if (!dev)
			return -ENODEV;
		ifindex = dev->ifindex;
		dev_put(dev);
	}

	guard(mutex)(&priv->flow_lock);
	guard(mutex)(&priv->vlan_lock);

	WRITE_ONCE(priv->uplink_dev, ifindex);
	strscpy(priv->uplink_name, name, IFNAMSIZ);
	ppe_flow_ndev_refresh(priv);
	ppe_flow_shaper_path(priv);
	ppe_flow_shaper_drop(priv, false);
	ppe_flow_shaper_drop(priv, true);

	return 0;
}

void ppe_flow_shaper_get(struct qca_ppe_priv *priv, bool upload, char *name)
{
	guard(mutex)(&priv->flow_lock);

	strscpy(name, upload ? priv->ul_shaper_name : priv->dl_shaper_name,
		IFNAMSIZ);
}

/* Name the device whose qdisc shapes one direction, or clear it with an
 * empty name. A name no device has yet gets the driver's own shaper device,
 * which goes again once the direction is cleared or named another device.
 * The flows of that direction already in the table were built for the old
 * path, so they are dropped and the flowtable offloads them again on the new
 * one.
 */
int ppe_flow_shaper_set(struct qca_ppe_priv *priv, bool upload,
			const char *name)
{
	struct net_device *dev, *own = NULL, *old;
	int ifindex = 0;

	if (*name) {
		dev = dev_get_by_name(&init_net, name);
		if (!dev) {
			own = ppe_shaper_create(priv, name);
			if (IS_ERR(own))
				return PTR_ERR(own);
			dev = own;
			dev_hold(dev);
		}
		ifindex = dev->ifindex;
		dev_put(dev);
	}

	scoped_guard(mutex, &priv->flow_lock) {
		guard(mutex)(&priv->vlan_lock);

		old = priv->shaper_dev[upload];
		if (old && old->ifindex == ifindex)
			old = NULL;
		else
			WRITE_ONCE(priv->shaper_dev[upload], own);

		if (upload) {
			WRITE_ONCE(priv->ul_shaper, ifindex);
			strscpy(priv->ul_shaper_name, name, IFNAMSIZ);
			/* The uplink decides which downloads are shaped as well. */
			ppe_flow_shaper_path(priv);
			ppe_flow_shaper_drop(priv, false);
		} else {
			WRITE_ONCE(priv->dl_shaper, ifindex);
			strscpy(priv->dl_shaper_name, name, IFNAMSIZ);
			ppe_flow_ndev_refresh(priv);
		}

		ppe_flow_shaper_drop(priv, upload);
	}

	/* Frames on their way to it found it by ifindex under RCU, which the
	 * unregistration waits out.
	 */
	if (old)
		unregister_netdev(old);

	return 0;
}

/* One path's egress L3 interface and nexthop words: out of @port with the
 * headers pushed in hardware (@push), or handed over through the CPU port for
 * the host to build them. Returns the egress interface index.
 */
static int ppe_flow_egress_path(struct qca_ppe_priv *priv,
				struct ppe_flow_data *data,
				struct ppe_flow_entry *entry, int port,
				int nh_port, bool push, bool snat, bool dnat,
				u16 casc_ovid, u32 *nh)
{
	const struct flow_offload_tuple *tuple = (void *)entry->cookie;
	u32 words[PPE_NEXTHOP_WORDS] = {};
	struct dsa_port *odp;
	int eg_l3_if, ifindex, ret;
	u32 eg_mtu;
	u64 mac;

	mac = ether_addr_to_u64(data->eth.h_source);
	ppe_entry_set(words, PPE_EG_L3_IF_MAC_OFF, PPE_EG_L3_IF_MAC_LEN, mac);
	if (data->pppoe_valid && push) {
		ppe_entry_set(words, PPE_EG_L3_IF_SESSION_OFF,
			      PPE_EG_L3_IF_SESSION_LEN, data->pppoe_sid);
		ppe_entry_set(words, PPE_EG_L3_IF_PPPOE_EN_OFF,
			      PPE_EG_L3_IF_PPPOE_EN_LEN, 1);
	}
	/* The size a routed frame leaves at. The hardware compares the length of
	 * the IP packet with it, without any header in front, and sends a larger
	 * one to the CPU. A pppoe session header the nexthop pushes rides inside
	 * the port's mtu rather than on top of it. The route may allow less than
	 * the port. The size joins the key because two interfaces sharing a
	 * source address need separate entries when they do not share a size.
	 */
	odp = dsa_to_port(&priv->ds, port);
	/* The CPU port has no user netdev; the size that matters is the vif's. */
	if (data->wifi == PPE_FLOW_WIFI_EGRESS || data->ww)
		eg_mtu = data->odev->mtu;
	else
		eg_mtu = odp->user->mtu -
			 (data->pppoe_valid && push ? PPPOE_SES_HLEN : 0);
	eg_mtu = min_t(u32, eg_mtu, tuple->mtu);
	/* A flow handed to a host device leaves at that device's size: the
	 * uplink's, which for PPPoE is under the port's, or for a flow routed
	 * out of the CPU port the size of the device outside the switch, not
	 * that of the conduit standing for the port. A larger frame then takes
	 * the host's path, which fragments it or answers with ICMP.
	 */
	ifindex = ppe_flow_size_ifindex(priv, entry);
	if (ifindex) {
		struct net_device *ul;

		rcu_read_lock();
		ul = dev_get_by_index_rcu(&init_net, ifindex);
		if (ul)
			eg_mtu = min_t(u32, eg_mtu, ul->mtu);
		rcu_read_unlock();
	}
	words[PPE_EG_L3_IF_WORDS] = eg_mtu;

	/* An L3 interface is one index with an ingress half and an egress half.
	 * ppe_flow_alloc_ingress() keys the ingress half by VSI or by port, so
	 * an egress interface allocated below PPE_L3_IF_FIXED would answer the
	 * size check out of some VSI's or port's ingress mtu, or overwrite it.
	 * Allocating above that range is what keeps the two halves from
	 * sharing an entry.
	 */
	ret = ppe_res_get(priv->eg_l3_if + PPE_L3_IF_FIXED,
			  PPE_EG_L3_IF_ENTRIES - PPE_L3_IF_FIXED, words,
			  PPE_EG_L3_IF_WORDS + 1);
	if (ret < 0)
		return ret;
	eg_l3_if = ret + PPE_L3_IF_FIXED;
	if (priv->eg_l3_if[eg_l3_if].refcount == 1) {
		ppe_tbl_write(priv, PPE_EG_L3_IF_TBL(eg_l3_if), words,
			      PPE_EG_L3_IF_WORDS);
		ppe_eg_l3_if_mtu_set(priv, eg_l3_if, eg_mtu);
	}

	memset(nh, 0, PPE_NEXTHOP_WORDS * sizeof(*nh));
	/* Type selects how the port field is read: as a physical port (1) or,
	 * left at 0, as a VSI whose FDB resolves the port. The egress port is
	 * known exactly here, so name it directly; left at 0 the port number
	 * would be read as a VSI.
	 */
	ppe_entry_set(nh, PPE_NEXTHOP_TYPE_OFF, PPE_NEXTHOP_TYPE_LEN,
		      PPE_NEXTHOP_TYPE_PORT);
	ppe_entry_set(nh, PPE_NEXTHOP_PORT_OFF, PPE_NEXTHOP_PORT_LEN, nh_port);
	ppe_entry_set(nh, PPE_NEXTHOP_POST_L3_IF_OFF,
		      PPE_NEXTHOP_POST_L3_IF_LEN, eg_l3_if);
	if ((data->vlan_valid || casc_ovid) && push) {
		ppe_entry_set(nh, PPE_NEXTHOP_CTAG_FMT_OFF,
			      PPE_NEXTHOP_CTAG_FMT_LEN, 1);
		ppe_entry_set(nh, PPE_NEXTHOP_CVID_OFF,
			      PPE_NEXTHOP_CVID_LEN,
			      data->vlan_valid ? data->vlan_id : casc_ovid);
	}
	if (snat)
		ppe_entry_set(nh, PPE_NEXTHOP_PUB_IP_IDX_OFF,
			      PPE_NEXTHOP_PUB_IP_IDX_LEN, entry->pub_ip);
	ppe_entry_set(nh, PPE_NEXTHOP_MAC_OFF, PPE_NEXTHOP_MAC_LEN,
		      ether_addr_to_u64(data->eth.h_dest));
	if (dnat)
		ppe_entry_set(nh, PPE_NEXTHOP_DNAT_IP_OFF,
			      PPE_NEXTHOP_DNAT_IP_LEN, ntohl(data->v4_dst_new));

	return eg_l3_if;
}

/* Build the egress L3 interface, nexthop and public-address entries this rule
 * needs, and program any that were not already in use by another flow.
 */
static int ppe_flow_alloc_egress(struct qca_ppe_priv *priv,
				 struct ppe_flow_data *data, bool snat,
				 bool dnat, struct ppe_flow_entry *entry)
{
	u32 words[PPE_NEXTHOP_WORDS] = {};
	struct dsa_port *odp;
	int port, nh_port, ret;
	u16 casc_ovid = 0;
	bool push;

	/* A bridged port of a cascaded switch is reached the way the host's own
	 * tagger reaches it: with the bridge VID, so the switch forwards by the
	 * FDB of that bridge. Left untagged, the frame lands in VLAN 1, misses
	 * every learned entry (they live in the bridge VID) and is flooded to
	 * every LAN port - which also caps the flow at the slowest one.
	 */
	port = ppe_flow_port_by_ifindex_vid(priv, dev_net(data->odev),
					    data->odev->ifindex,
					    &casc_ovid, NULL, NULL, false);
	/* A WiFi egress leaves through the CPU port, into the downlink lane. */
	if (port < 0 && ppe_dl_wifi_egress(data)) {
		/* B17: WiFi -> WiFi (e.g. LAN SSID -> guest SSID). The ingress is a proxy
		 * port - the conduit on a cascading board, the CPU port for a port-less
		 * bridge (that one is the hairpin below) - but the frames are injected at the
		 * CPU port, so a steer rule keyed on the proxy port never matches them and
		 * they would leave with the client's MAC on the host queue, which has no
		 * user netdev for it. Marking the flow EGRESS also dropped its ingress
		 * identity, so its uplink bucket was never armed: a PPE entry, a steer slot
		 * and a rule nothing could use. Unless wifi_ww_routed keeps it in software, the
		 * flow stays INGRESS (its uplink bucket arms) and the egress client's steer is
		 * keyed on the CPU port, where the frame really enters. Routing, unlike
		 * bridging, is not source-port filtered.
		 */
		if (data->wifi == PPE_FLOW_WIFI_INGRESS && READ_ONCE(ppe_ww_routed))
			data->ww = true;
		else if (data->wifi == PPE_FLOW_WIFI_INGRESS)
			return entry->iport == QCA_PPE_CPU_PORT ? -EBUSY : -EOPNOTSUPP;
		else
			data->wifi = PPE_FLOW_WIFI_EGRESS;
		port = QCA_PPE_CPU_PORT;
	}
	/* Frames the steer does not take still reach the vif through the host. A
	 * frame the NSS injected is never handed back to the host this way.
	 */
	if (port == QCA_PPE_CPU_PORT || port < 0) {
		if (data->wifi != PPE_FLOW_WIFI_INGRESS && ppe_cpu_xmit_ok(data)) {
			port = QCA_PPE_CPU_PORT;
			ppe_flow_xdev_set(priv, entry, data->odev->ifindex);
		}
	}
	if (port < 0)
		return port;
	odp = dsa_to_port(&priv->ds, port);

	/* A flow handed to a shaper leaves the switch by the CPU port with its
	 * link headers still to be built by the host: an upload's PPPoE and
	 * VLAN by the uplink device, a download's LAN VLAN tag by
	 * ppe_flow_xmit(). An upload keeps the uplink below, which is what
	 * lets its reverse offload.
	 */
	nh_port = ppe_flow_shape(priv, data, entry, port);
	/* A shaped download passes the host's qdisc, which the lane would skip. */
	if (data->wifi == PPE_FLOW_WIFI_EGRESS && (entry->xdev & PPE_XDEV_DL)) {
		if (!(entry->xdev & PPE_XDEV_IFINDEX)) {
			entry->xdev = 0;
			RCU_INIT_POINTER(entry->xndev, NULL);
			return -EOPNOTSUPP;
		}
		data->wifi = PPE_FLOW_WIRED;
	}
	/* The cascade's tag rides on a download the host shapes, as a VLAN's does. */
	if ((entry->xdev & PPE_XDEV_DL) && casc_ovid && !data->vlan_valid)
		entry->vid = casc_ovid;
	push = !(entry->xdev & (PPE_XDEV_UL | PPE_XDEV_DL));
	if ((entry->xdev & PPE_XDEV_UL) && ppe_flow_ul_push(priv)) {
		push = true;
		entry->xdev |= PPE_XDEV_PUSH;
	}

	entry->oport = nh_port;
	/* An untagged egress is credited to the port's PVID VLAN, the one an
	 * untagged frame on that port belongs to.
	 */
	entry->ovid = data->vlan_valid && !(entry->xdev & PPE_XDEV_UL) ?
		      data->vlan_id :
		      ppe_port_pvid(priv, nh_port);

	if (snat) {
		u32 pub = ntohl(data->v4_src_new);

		ret = ppe_res_get(priv->pub_ip, PPE_PUB_IP_ENTRIES, &pub, 1);
		if (ret < 0)
			goto err;
		entry->pub_ip = ret;
		if (priv->pub_ip[ret].refcount == 1)
			regmap_write(priv->regmap, PPE_PUB_IP_TBL(ret), pub);
	}

	ret = ppe_flow_egress_path(priv, data, entry, port, nh_port, push,
				   snat, dnat, casc_ovid, words);
	if (ret < 0)
		goto err;
	entry->eg_l3_if = ret;

	ret = ppe_res_get(priv->nexthop, priv->data->num_nexthop_entries, words,
			  PPE_NEXTHOP_WORDS);
	if (ret < 0)
		goto err;
	entry->nexthop = ret;
	if (priv->nexthop[ret].refcount == 1)
		ppe_tbl_write(priv, PPE_IN_NEXTHOP_TBL(ret), words,
			      PPE_NEXTHOP_WORDS);

	/* The reverse of a flow that egresses PPPoE, or a VLAN of a port no
	 * bridge classifies, arrives the same way on this port; set the port up
	 * to route it so that direction offloads too.
	 */
	if (data->pppoe_valid ||
	    (data->vlan_valid && !priv->port_br_dev[port])) {
		ret = ppe_uplink_get(priv, port,
				     data->vlan_valid ? data->vlan_id : 0,
				     data->eth.h_source, odp->user->mtu);
		if (ret < 0)
			goto err;
		entry->uplink = ret;
	}

	if (data->pppoe_valid) {
		ret = ppe_pppoe_session_get(priv, entry->uplink,
					    data->pppoe_sid, data->eth.h_dest);
		if (ret < 0)
			goto err;
		entry->session = ret;
	}

	if (entry->uplink >= 0 && priv->uplink[entry->uplink].ref == 1)
		ppe_flow_purge_ingress(priv, &priv->uplink[entry->uplink]);

	/* The queue the steered frame must land on is chosen by the client's
	 * rule, not by the entry - every flow-entry queue key tried on 6.12
	 * (VP nexthop, priority profile, service code alone) was ignored for
	 * accelerated frames on this silicon.
	 */
	if (data->wifi == PPE_FLOW_WIFI_EGRESS || data->ww) {
		bool v6 = data->addr_type == FLOW_DISSECTOR_KEY_IPV6_ADDRS;
		int sport = data->ww ? QCA_PPE_CPU_PORT : entry->iport;
		u32 ip = v6 ? 0 : ntohl(dnat ? data->v4_dst_new : data->v4_dst);
		char who[48], via[IFNAMSIZ];	/* "%pI6c" or "%pI4h" */
		int lane;

		if (v6)
			snprintf(who, sizeof(who), "%pI6c", &data->v6_dst);	/* no IPv6 NAT here */
		else
			snprintf(who, sizeof(who), "%pI4h", &ip);
		lane = ppe_dl_client_lane(data, via, sizeof(via));
		if (lane < 0) {
			/* no lane transmits for this AP's radio */
			pr_info_ratelimited("qca_ppe: wifi_dl: client %s via %s has no NSS lane - stays on the host path\n",
					    who, via);
			ret = -EOPNOTSUPP;
		} else {
			ret = ppe_dl_client_get(priv, data->eth.h_dest, sport, lane,
						data->odev->mtu, who);
			if (ret < 0)
				pr_warn_ratelimited("qca_ppe: wifi_dl: client %s iport %d: get failed %d\n",
						    who, sport, ret);
			else if (ppe_dl_clients[ret].ref == 1)
				pr_info("qca_ppe: wifi_dl: client %s via %s -> lane %d%s\n", who, via, lane,
					data->ww ? " (from WiFi)" : "");
		}
		if (ret < 0)
			goto err;
		entry->dl_client = ret;
		entry->dl_odev_ifindex = data->odev->ifindex;
		entry->dl_net = dev_net(data->odev);
		ether_addr_copy(entry->dl_mac, data->eth.h_dest);
	}

	return 0;

err:
	ppe_flow_free_egress(priv, entry);
	return ret;
}

/* The counters are cumulative and narrower than u64 - 32-bit packets, 40-bit
 * bytes - so the deltas are computed in the counters' own widths to survive
 * wraparound.
 */
static u32 ppe_flow_counter_delta(struct qca_ppe_priv *priv,
				  struct ppe_flow_entry *entry, u64 *bytes)
{
	u64 packets, total;
	u32 pkts;

	ppe_flow_counter_read(priv, entry->index, &packets, &total);
	pkts = (u32)(packets - entry->packets);
	*bytes = (total - entry->bytes) & PPE_FLOW_CNT_BYTES;
	entry->packets = packets;
	entry->bytes = total;

	return pkts;
}

static void ppe_flow_dev_add(struct net_device *dev, bool rx, u32 pkts,
			     u64 bytes)
{
	local_bh_disable();
	if (is_vlan_dev(dev)) {
		struct vlan_pcpu_stats *s;

		s = this_cpu_ptr(vlan_dev_priv(dev)->vlan_pcpu_stats);
		u64_stats_update_begin(&s->syncp);
		u64_stats_add(rx ? &s->rx_packets : &s->tx_packets, pkts);
		u64_stats_add(rx ? &s->rx_bytes : &s->tx_bytes, bytes);
		u64_stats_update_end(&s->syncp);
	} else if (netif_is_bridge_master(dev)) {
		struct pcpu_sw_netstats *s = this_cpu_ptr(dev->tstats);

		u64_stats_update_begin(&s->syncp);
		u64_stats_add(rx ? &s->rx_packets : &s->tx_packets, pkts);
		u64_stats_add(rx ? &s->rx_bytes : &s->tx_bytes, bytes);
		u64_stats_update_end(&s->syncp);
	}
	local_bh_enable();
}

static void ppe_flow_account_side(struct qca_ppe_priv *priv, int port,
				  u16 vid, bool rx, u32 pkts, u64 bytes)
{
	struct net_device *dev = priv->port_br_dev[port];

	if (dev)
		ppe_flow_dev_add(dev, rx, pkts, bytes);
	else
		dev = dsa_to_port(&priv->ds, port)->user;

	if (dev && vid) {
		dev = __vlan_find_dev_deep_rcu(dev, htons(ETH_P_8021Q), vid);
		if (dev)
			ppe_flow_dev_add(dev, rx, pkts, bytes);
	}
}

/* What the hardware forwarded never crossed the software interfaces on the
 * way: the bridge a port is in and the VLAN interface of the VLAN the frame
 * carries, received on the ingress side and sent on the egress side. Their
 * counters get the flow's deltas so they read as without offload. The port
 * itself is left alone; its MIB already counts the frames.
 *
 * A delta can be read only once, because the read moves the baseline, so the
 * flowtable is answered from what this banks rather than from the counter.
 *
 * The bridge pointer is written under the flow lock by the bridge join and
 * leave ops, and a VLAN interface is found under RCU rather than held.
 */
static void ppe_flow_account(struct qca_ppe_priv *priv,
			     struct ppe_flow_entry *entry, u32 pkts, u64 bytes)
{
	lockdep_assert_held(&priv->flow_lock);

	if (!pkts)
		return;

	entry->unread_packets += pkts;
	entry->unread_bytes += bytes;

	rcu_read_lock();
	ppe_flow_account_side(priv, entry->iport, entry->ivid, true, pkts,
			      bytes);
	ppe_flow_account_side(priv, entry->oport, entry->ovid, false, pkts,
			      bytes);
	rcu_read_unlock();
}

/* Both locks: the release below reaches the VLAN side, and a routing domain
 * going away destroys flows with that lock already held, so taking it here
 * would be the same task asking for it twice.
 */
static void ppe_flow_entry_destroy(struct qca_ppe_priv *priv,
				   struct ppe_flow_entry *entry)
{
	u64 bytes;
	int age;

	lockdep_assert_held(&priv->flow_lock);
	lockdep_assert_held(&priv->vlan_lock);

	/* Whatever reason this entry is leaving hardware for - flow destroy,
	 * teardown, eviction, a VLAN change - its flow-set bucket must go with
	 * it, or the firmware keeps injecting a flow the PPE can no longer
	 * match and the connection black-holes. There are five callers; put it
	 * here so none of them can forget.
	 */
	ppe_fp_disarm(&entry->fp);

	/* Delete by index - the key does not have to be restaged. Only a read
	 * that says the slot belongs to another flow is a reason not to: the
	 * hardware removes an idle entry on its own and may have handed the
	 * slot on, but a read that failed leaves it unknown, and leaving a live
	 * entry pointing at side tables about to be reused is the worse half of
	 * that trade.
	 */
	ppe_vp_flow_del(priv, &entry->vpf);
	age = ppe_flow_entry_age(priv, entry);
	if (age >= 0) {
		u32 pkts = ppe_flow_counter_delta(priv, entry, &bytes);

		ppe_flow_account(priv, entry, pkts, bytes);
	}
	/* The delete stops new frames, and the frames already routed keep
	 * finding the entry until the clear; under flow_lock no other flow
	 * takes the index in between.
	 */
	if (age != -ENOENT)
		ppe_flow_entry_delete(priv, entry->index);
	ppe_flow_slot_clear(priv, entry, entry->index);
	ppe_host_ref_put(priv, entry->host_index);
	ppe_flow_free_egress(priv, entry);
	ppe_flow_free_ingress(priv, entry);
}

/* Encode the flow entry and its host half. The key is always the tuple as the
 * packet arrives: the destination address in the flow entry, the source address
 * in the host entry.
 */
static void ppe_flow_encode(struct ppe_flow_data *data, bool v6, bool snat,
			    bool dnat, u32 nexthop, u32 src_if, u32 *fw,
			    u32 *hw)
{
	u32 fwd;

	ppe_entry_set(fw, PPE_FLOW_E_VALID_OFF, PPE_FLOW_E_VALID_LEN, 1);

	/* The key is a bare 5-tuple otherwise, so the same addresses on two
	 * VLANs - or on two ports that route separately - would alias. The
	 * ingress L3 interface is the one ingress identifier the entry can
	 * hold; a packet that resolves another one misses to the CPU.
	 */
	ppe_entry_set(fw, PPE_FLOW_E_SRC_IF_VALID_OFF,
		      PPE_FLOW_E_SRC_IF_VALID_LEN, 1);
	ppe_entry_set(fw, PPE_FLOW_E_SRC_IF_OFF, PPE_FLOW_E_SRC_IF_LEN, src_if);
	ppe_entry_set(fw, PPE_FLOW_E_TYPE_OFF, PPE_FLOW_E_TYPE_LEN, v6);
	ppe_entry_set(fw, PPE_FLOW_E_PROTO_OFF, PPE_FLOW_E_PROTO_LEN,
		      ppe_flow_proto(data->l4proto));
	ppe_entry_set(fw, PPE_FLOW_E_AGE_OFF, PPE_FLOW_E_AGE_LEN,
		      PPE_FLOW_AGE_MAX);
	ppe_entry_set(fw, PPE_FLOW_E_PRI_PROFILE_OFF,
		      PPE_FLOW_E_PRI_PROFILE_LEN, data->priority);

	fwd = snat ? PPE_FLOW_FWD_SNAT : dnat ? PPE_FLOW_FWD_DNAT :
						PPE_FLOW_FWD_ROUTE;
	ppe_entry_set(fw, PPE_FLOW_E_FWD_TYPE_OFF, PPE_FLOW_E_FWD_TYPE_LEN, fwd);
	ppe_entry_set(fw, PPE_FLOW_E_NEXTHOP_OFF, PPE_FLOW_E_NEXTHOP_LEN,
		      nexthop);
	if (snat)
		ppe_entry_set(fw, PPE_FLOW_E_NEW_PORT_OFF,
			      PPE_FLOW_E_NEW_PORT_LEN, ntohs(data->sport_new));
	else if (dnat)
		ppe_entry_set(fw, PPE_FLOW_E_NEW_PORT_OFF,
			      PPE_FLOW_E_NEW_PORT_LEN, ntohs(data->dport_new));

	if (ppe_flow_proto(data->l4proto) == PPE_FLOW_PROTO_OTHER) {
		ppe_entry_set(fw, PPE_FLOW_E_IP_PROTO_OFF,
			      PPE_FLOW_E_IP_PROTO_LEN, data->l4proto);
	} else {
		ppe_entry_set(fw, PPE_FLOW_E_SPORT_OFF, PPE_FLOW_E_SPORT_LEN,
			      ntohs(data->sport));
		ppe_entry_set(fw, PPE_FLOW_E_DPORT_OFF, PPE_FLOW_E_DPORT_LEN,
			      ntohs(data->dport));
	}

	ppe_entry_set(hw, PPE_HOST_E_VALID_OFF, PPE_HOST_E_VALID_LEN, 1);

	if (v6) {
		ppe_entry_set_addr6(fw, PPE_FLOW_E_IPV6_OFF, &data->v6_dst);
		ppe_entry_set(hw, PPE_HOST_E_KEY_TYPE_OFF,
			      PPE_HOST_E_KEY_TYPE_LEN, PPE_HOST_KEY_IPV6);
		ppe_entry_set_addr6(hw, PPE_HOST_E_IPV6_OFF, &data->v6_src);
	} else {
		ppe_entry_set(fw, PPE_FLOW_E_IPV4_OFF, PPE_FLOW_E_IPV4_LEN,
			      ntohl(data->v4_dst));
		ppe_entry_set(hw, PPE_HOST_E_KEY_TYPE_OFF,
			      PPE_HOST_E_KEY_TYPE_LEN, PPE_HOST_KEY_IPV4);
		ppe_entry_set(hw, PPE_HOST_E_IPV4_OFF, PPE_HOST_E_IPV4_LEN,
			      ntohl(data->v4_src));
	}
}

static bool reject_log;
module_param(reject_log, bool, 0644);
MODULE_PARM_DESC(reject_log, "log the device of each flow refused at ingress (ratelimited)");

static void ppe_flow_log_dev(const char *side, struct qca_ppe_priv *priv, int ifindex)
{
	struct net_device *dev = NULL;
	struct dsa_port *dp;

	rcu_read_lock();
	dsa_switch_for_each_user_port(dp, &priv->ds)
		if (dp->user) {
			dev = dev_get_by_index_rcu(dev_net(dp->user), ifindex);
			break;
		}
	pr_info_ratelimited("qca_ppe: flow reject at %s: dev=%s (ifindex %d)%s\n", side,
			    dev ? netdev_name(dev) : "?", ifindex,
			    dev && is_vlan_dev(dev) ? " (vlan device)" : "");
	rcu_read_unlock();
}

static int ppe_flow_reject(struct qca_ppe_priv *priv, enum ppe_flow_reject why)
{
	priv->flow_reject[why]++;

	return -EOPNOTSUPP;
}

static int ppe_flow_offload_replace(struct ppe_flow_block *fb,
				    struct flow_cls_offload *f)
{
	struct flow_rule *rule = flow_cls_offload_flow_rule(f);
	struct qca_ppe_priv *priv = fb->priv;
	u32 fw[PPE_FLOW_ENTRY_WORDS_V6] = {};
	u32 hw[PPE_HOST_ENTRY_WORDS_V6] = {};
	struct ppe_flow_entry *entry;
	struct ppe_flow_data data = {};
	struct flow_action_entry *act;
	struct nss_wifi_fp_tuple fpt;
	bool snat, dnat, v6, uplink_in = false;
	int i, ret, nfw, nhw, iport;
	u8 vp = 0;

	guard(mutex)(&priv->flow_lock);
	guard(mutex)(&priv->vlan_lock);

	if (!flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_META) ||
	    !flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_CONTROL) ||
	    !flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_BASIC))
		return ppe_flow_reject(priv, PPE_REJECT_KEY);

	{
		struct flow_match_meta match;

		flow_rule_match_meta(rule, &match);
		/* The index is the flowtable's, in the flowtable's namespace,
		 * and the uplink device is one of the initial namespace. A
		 * flow that did not arrive on a switch port, Wi-Fi included,
		 * has no source port to match.
		 */
		iport = ppe_flow_port_by_ifindex_vid(priv, fb->net,
						     match.key->ingress_ifindex,
						     &data.casc_ivid,
						     data.casc_mac,
						     &data.casc_mtu, true);
		if (iport < 0 && net_eq(fb->net, &init_net) &&
		    ppe_flow_uplink_dev(priv, match.key->ingress_ifindex)) {
			iport = priv->ul_port;
			data.ivid = priv->ul_vid;
			uplink_in = true;
		}
		/* A Wi-Fi port of a radio the NSS offload runs: the firmware
		 * injects its frames, so the flow keys on a proxy port. This
		 * goes first; a radio the offload does not run falls through
		 * to its virtual port below.
		 */
		if (iport < 0 && net_eq(fb->net, &init_net)) {
			iport = ppe_flow_wifi_proxy_port(priv,
							 match.key->ingress_ifindex,
							 data.wifi_mac,
							 &data.wifi_mtu,
							 &data.wifi_br_ifindex,
							 &data.wifi_net);
			if (iport >= 0)
				data.wifi = PPE_FLOW_WIFI_INGRESS;
		}
		/* A bridge port outside the switch is classified into the
		 * bridge's VSI by its virtual port, as the switch's own are.
		 * Virtual ports are devices of the initial namespace.
		 */
		if (iport < 0 && net_eq(fb->net, &init_net)) {
			int vport;

			if (!ppe_vp_ingress(priv, match.key->ingress_ifindex,
					    &vport, &vp))
				iport = vport;
		}
		if (iport < 0) {
			if (READ_ONCE(reject_log))
				ppe_flow_log_dev("ingress", priv, match.key->ingress_ifindex);
			return ppe_flow_reject(priv, PPE_REJECT_INGRESS_PORT);
		}
	}

	/* A virtual port has the bridge's VSI and no VLAN classification, so a
	 * flow from one is only that of a bridge that does not filter, with no
	 * tag in its key.
	 */
	if (vp && (priv->vlan_filtering & BIT(iport) ||
		   flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_VLAN)))
		return ppe_flow_reject(priv, PPE_REJECT_INGRESS_VLAN);

	/* An ingress tag is matched by the VSI it is classified into - the
	 * uplink's tag on a PPPoE port, a bridge VLAN the port is a member
	 * of - never by the tag itself, which the hardware key cannot hold.
	 * A tag this driver has no classification for, and a second tag,
	 * stay in software.
	 */
	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_CVLAN))
		return ppe_flow_reject(priv, PPE_REJECT_INGRESS_VLAN);
	if (!uplink_in && flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_VLAN)) {
		struct flow_match_vlan match;

		flow_rule_match_vlan(rule, &match);
		if (match.key->vlan_tpid != htons(ETH_P_8021Q))
			return ppe_flow_reject(priv, PPE_REJECT_INGRESS_VLAN);
		data.ivid = match.key->vlan_id;
	}
	/* The NSS injects a WiFi client's frame untagged at the CPU port, whatever bridge VLAN
	 * the host path saw it in: an entry keyed on that VLAN would never be hit, and the PPE
	 * drops what misses. Its identity is the WiFi L3 interface, not a VSI.
	 */
	if (data.wifi == PPE_FLOW_WIFI_INGRESS)
		data.ivid = 0;

	/* A replace for a cookie already held is the kernel refreshing a flow
	 * whose packets it saw in the software path. If the hardware entry is
	 * intact and its port still classifies into the VSI it is keyed on, the
	 * refresh is a no-op. Otherwise the hardware has lost it or no longer
	 * matches it - a bridge join or a PVID change moves the port - and this
	 * is the moment to reinstall, or the flow would stay in software until
	 * the entry ages out.
	 */
	entry = rhashtable_lookup_fast(&priv->flow_table, &f->cookie,
				       ppe_flow_ht_params);
	if (entry) {
		if (entry->src_if == ppe_flow_src_if(priv, iport, data.ivid) &&
		    entry->vpf.key.vp == vp &&
		    !ppe_flow_entry_host_qdisc(priv, entry) &&
		    ppe_flow_entry_age(priv, entry) >= 0)
			return 0;

		priv->flow_reinstalled++;
		ppe_flow_free(priv, entry);
	}

	if (!vp && ppe_port_host_qdisc(priv, iport))
		return ppe_flow_reject(priv, PPE_REJECT_HOST_QDISC);

	{
		struct flow_match_control match;

		flow_rule_match_control(rule, &match);
		if (flow_rule_has_control_flags(match.mask->flags,
						f->common.extack))
			return ppe_flow_reject(priv, PPE_REJECT_KEY);
		data.addr_type = match.key->addr_type;
	}

	{
		struct flow_match_basic match;

		flow_rule_match_basic(rule, &match);
		data.l4proto = match.key->ip_proto;
	}

	if (ppe_flow_proto(data.l4proto) < 0 ||
	    (vp && data.l4proto != IPPROTO_TCP && data.l4proto != IPPROTO_UDP))
		return ppe_flow_reject(priv, PPE_REJECT_PROTO);

	/* The entry matches any flags; a flag the rule excludes is only
	 * honoured if its exception takes it to the CPU.
	 */
	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_TCP)) {
		struct flow_match_tcp match;

		flow_rule_match_tcp(rule, &match);
		if (match.key->flags & match.mask->flags ||
		    match.mask->flags & ~htons(PPE_FLOW_TCP_TRAP))
			return ppe_flow_reject(priv, PPE_REJECT_KEY);
	}

	flow_action_for_each(i, act, &rule->action) {
		switch (act->id) {
		case FLOW_ACTION_MANGLE:
			if (act->mangle.htype == FLOW_ACT_MANGLE_HDR_TYPE_ETH)
				ret = ppe_flow_mangle_eth(act, &data.eth);
			else
				ret = 0;
			if (ret)
				return ppe_flow_reject(priv, PPE_REJECT_ACTION);
			break;
		case FLOW_ACTION_REDIRECT:
			data.odev = act->dev;
			break;
		case FLOW_ACTION_CSUM:
			break;
		case FLOW_ACTION_VLAN_PUSH:
			if (data.vlan_valid ||
			    act->vlan.proto != htons(ETH_P_8021Q))
				return ppe_flow_reject(priv, PPE_REJECT_ACTION);
			data.vlan_id = act->vlan.vid;
			data.vlan_valid = true;
			break;
		case FLOW_ACTION_VLAN_POP:
			/* Routed egress rebuilds the L2 header from the
			 * nexthop, which sheds the ingress encapsulation on
			 * its own.
			 */
			break;
		case FLOW_ACTION_PRIORITY:
			/* A priority the profiles cannot hold, such as the
			 * 802.1d tags of 256 and up that Wi-Fi stamps take,
			 * leaves the flow to DSCP: refusing it would send the
			 * whole flow to the CPU for the sake of its queue.
			 */
			if (act->priority <= PPE_QOS_MAX_PRI)
				data.priority = act->priority;
			break;
		case FLOW_ACTION_PPPOE_PUSH:
			if (data.pppoe_valid)
				return ppe_flow_reject(priv, PPE_REJECT_ACTION);
			data.pppoe_sid = act->pppoe.sid;
			data.pppoe_valid = true;
			break;
		default:
			return ppe_flow_reject(priv, PPE_REJECT_ACTION);
		}
	}

	/* Only a device that is not a switch port: a plain port uplink keeps
	 * its VLAN devices, such as IPTV's, on the port's own path.
	 */
	if (data.odev && net_eq(dev_net(data.odev), &init_net) &&
	    !ppe_flow_is_port_dev(priv, data.odev->ifindex) &&
	    ppe_flow_uplink_dev(priv, data.odev->ifindex)) {
		struct dsa_port *dp = dsa_to_port(&priv->ds, priv->ul_port);

		if (data.vlan_valid || data.pppoe_valid || !dp->user)
			return ppe_flow_reject(priv, PPE_REJECT_ACTION);

		data.odev = dp->user;
		data.vlan_id = priv->ul_vid;
		data.vlan_valid = !!priv->ul_vid;
		data.pppoe_sid = priv->ul_sid;
		data.pppoe_valid = !!priv->ul_sid;
		/* The L3 device of a PPPoE uplink has no link addresses: the
		 * frame goes to the session's peer from the port's own.
		 */
		if (data.pppoe_valid) {
			u64_to_ether_addr(priv->ul_h_dest, data.eth.h_dest);
			u64_to_ether_addr(priv->ul_h_source, data.eth.h_source);
		}
	}

	if (!data.odev || !is_valid_ether_addr(data.eth.h_source) ||
	    !is_valid_ether_addr(data.eth.h_dest))
		return ppe_flow_reject(priv, PPE_REJECT_L2);

	i = ppe_flow_port_by_ifindex_vid(priv, dev_net(data.odev),
					 data.odev->ifindex, NULL, NULL, NULL,
					 false);
	if (i >= 0 && ppe_port_host_qdisc(priv, i))
		return ppe_flow_reject(priv, PPE_REJECT_HOST_QDISC);

	switch (data.addr_type) {
	case FLOW_DISSECTOR_KEY_IPV4_ADDRS: {
		struct flow_match_ipv4_addrs match;

		flow_rule_match_ipv4_addrs(rule, &match);
		data.v4_src = match.key->src;
		data.v4_dst = match.key->dst;
		v6 = false;
		break;
	}
	case FLOW_DISSECTOR_KEY_IPV6_ADDRS: {
		struct flow_match_ipv6_addrs match;

		flow_rule_match_ipv6_addrs(rule, &match);
		data.v6_src = match.key->src;
		data.v6_dst = match.key->dst;
		v6 = true;
		break;
	}
	default:
		return ppe_flow_reject(priv, PPE_REJECT_KEY);
	}

	if (ppe_flow_proto(data.l4proto) != PPE_FLOW_PROTO_OTHER) {
		struct flow_match_ports match;

		if (!flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_PORTS))
			return ppe_flow_reject(priv, PPE_REJECT_KEY);

		flow_rule_match_ports(rule, &match);
		data.sport = match.key->src;
		data.dport = match.key->dst;
	}

	data.v4_src_new = data.v4_src;
	data.v4_dst_new = data.v4_dst;
	data.sport_new = data.sport;
	data.dport_new = data.dport;

	flow_action_for_each(i, act, &rule->action) {
		if (act->id != FLOW_ACTION_MANGLE)
			continue;

		switch (act->mangle.htype) {
		case FLOW_ACT_MANGLE_HDR_TYPE_IP4:
			ret = ppe_flow_mangle_ipv4(act, &data);
			break;
		case FLOW_ACT_MANGLE_HDR_TYPE_TCP:
		case FLOW_ACT_MANGLE_HDR_TYPE_UDP:
			ret = ppe_flow_mangle_ports(act, &data);
			break;
		case FLOW_ACT_MANGLE_HDR_TYPE_IP6:
			/* The IPv6 flow entry has no L4 port rewrite fields and
			 * the nexthop's NAT address is 32 bits wide, so IPv6
			 * address translation cannot be expressed at all.
			 */
			return ppe_flow_reject(priv, PPE_REJECT_NAT_IPV6);
		default:
			ret = 0;
			break;
		}
		if (ret)
			return ppe_flow_reject(priv, PPE_REJECT_ACTION);
	}

	snat = data.v4_src_new != data.v4_src || data.sport_new != data.sport;
	dnat = data.v4_dst_new != data.v4_dst || data.dport_new != data.dport;

	/* SNAT and DNAT share the same bits of the flow entry, so a rule that
	 * needs both - a hairpinned connection - has no hardware expression.
	 */
	if (snat && dnat)
		return ppe_flow_reject(priv, PPE_REJECT_NAT_BOTH);

	if (v6 && (snat || dnat))
		return ppe_flow_reject(priv, PPE_REJECT_NAT_IPV6);

	entry = kzalloc(sizeof(*entry), GFP_KERNEL);
	if (!entry)
		return -ENOMEM;

	entry->cookie = f->cookie;
	entry->block = fb->block;
	entry->nexthop = -1;
	entry->eg_l3_if = -1;
	entry->pub_ip = -1;
	entry->my_mac = -1;
	entry->l3_if = -1;
	entry->uplink = -1;
	entry->in_uplink = -1;
	entry->session = -1;
	entry->dl_client = -1;
	entry->iport = iport;
	entry->proto = data.l4proto;
	entry->port[0] = data.sport_new;
	entry->port[1] = data.dport_new;
	entry->v6 = v6;
	if (v6) {
		entry->addr.v6[0] = data.v6_src;
		entry->addr.v6[1] = data.v6_dst;
	} else {
		entry->addr.v4[0] = data.v4_src_new;
		entry->addr.v4[1] = data.v4_dst_new;
	}
	if (data.wifi == PPE_FLOW_WIFI_INGRESS) {
		entry->wifi_br_ifindex = data.wifi_br_ifindex;
		entry->wifi_net = data.wifi_net;
	}

	ret = ppe_flow_alloc_ingress(priv, iport, data.ivid, &data, entry);
	if (ret) {
		pr_warn_ratelimited("qca_ppe: flow reject at ingress: ret=%d iport=%d wifi=%d\n",
				    ret, iport, data.wifi);
		priv->flow_reject[ret == -EOPNOTSUPP ? PPE_REJECT_INGRESS_VLAN :
				  PPE_REJECT_RESOURCE]++;
		goto err_free;
	}

	/* ppe_flow_shape() tells a virtual port's flow by it. */
	entry->vpf.key.vp = vp;
	ret = ppe_flow_alloc_egress(priv, &data, snat, dnat, entry);
	if (ret) {
		/* -EOPNOTSUPP: no PPE egress for that port (WiFi with the steer off), only counted */
		if (ret != -EOPNOTSUPP)
			pr_warn_ratelimited("qca_ppe: flow reject at egress: ret=%d iport=%d wifi=%d odev=%s vlan=%d/%u\n",
					    ret, iport, data.wifi,
					    data.odev ? netdev_name(data.odev) : "-",
					    data.vlan_valid, data.vlan_id);
		priv->flow_reject[ret == -ENOSPC ? PPE_REJECT_RESOURCE :
				  ret == -EBUSY ? PPE_REJECT_HAIRPIN :
				  PPE_REJECT_EGRESS_PORT]++;
		goto err_ingress;
	}

	/* A flow that would leave through the CPU for a device outside the
	 * switch gains nothing from a trip through the PPE: the frame comes
	 * back to be queued on the host's interface, as it was received.
	 */
	if (vp && entry->xdev && !(entry->xdev & PPE_XDEV_UL)) {
		priv->flow_reject[PPE_REJECT_VP_EGRESS]++;
		ret = -EOPNOTSUPP;
		goto err_egress;
	}

	/* The tuple as the frame arrives, which the egress half of the flow
	 * has already rewritten in the entry.
	 */
	if (vp) {
		struct ppe_vp_key *key = &entry->vpf.key;

		entry->vpf.shaped = !!(entry->xdev & PPE_XDEV_VPQ);
		key->proto = data.l4proto;
		key->v6 = v6;
		key->port[0] = data.sport;
		key->port[1] = data.dport;
		if (v6) {
			key->addr.v6[0] = data.v6_src;
			key->addr.v6[1] = data.v6_dst;
		} else {
			key->addr.v4[0] = data.v4_src;
			key->addr.v4[1] = data.v4_dst;
		}
	}

	ppe_flow_encode(&data, v6, snat, dnat, entry->nexthop, entry->src_if,
			fw, hw);

	nfw = v6 ? PPE_FLOW_ENTRY_WORDS_V6 : PPE_FLOW_ENTRY_WORDS_V4;
	nhw = v6 ? PPE_HOST_ENTRY_WORDS_V6 : PPE_HOST_ENTRY_WORDS_V4;

	ret = ppe_flow_op(priv, PPE_TBL_OP_ADD, fw, nfw, hw, nhw, &entry->index,
			  &entry->host_index);
	if (ret) {
		priv->flow_reject[PPE_REJECT_HW_OP]++;
		goto err_egress;
	}

	ppe_host_ref_get(priv, entry->host_index);
	if (entry->xdev & PPE_XDEV_UL)
		entry->ct = ppe_flow_ct_get(f->cookie);
	if (entry->xdev && priv->ct_dscp)
		entry->dscp = ppe_flow_ct_dscp(f->cookie);
	if (entry->xdev)
		ppe_flow_slot_set(priv, entry, entry->index);

	/* The hardware writes the host index it resolved into the entry and
	 * counts the age down from there, so the stored image carries the one
	 * and drops the other for readbacks to compare equal.
	 */
	memcpy(entry->words, fw, nfw * sizeof(*fw));
	entry->nwords = nfw;
	memcpy(entry->hwords, hw, nhw * sizeof(*hw));
	entry->nhwords = nhw;
	entry->profile = data.priority;
	entry->words[0] = (fw[0] | entry->host_index << PPE_FLOW_E_HOST_IDX_OFF) &
			  ~PPE_FLOW_E_AGE_MASK;

	/* The counter survives the entry that filled it, so a recycled slot has
	 * to start from zero rather than from the previous flow's total.
	 */
	ppe_flow_counter_clear(priv, entry->index);
	entry->last_used = jiffies;

	ret = rhashtable_insert_fast(&priv->flow_table, &entry->node,
				     ppe_flow_ht_params);
	if (ret)
		goto err_hw;

	list_add_tail(&entry->list, &priv->flow_list);
	priv->flow_offloaded++;
	ppe_vp_flow_add(priv, &entry->vpf);

	/* The entry is in hardware now, so the promise a bucket makes can be
	 * kept.
	 */
	if (ppe_fp_uplink_tuple(&data, &fpt))
		ppe_fp_arm(priv, entry, &fpt);

	return 0;

err_hw:
	ppe_flow_entry_delete(priv, entry->index);
	ppe_flow_slot_clear(priv, entry, entry->index);
	ppe_host_ref_put(priv, entry->host_index);
err_egress:
	ppe_flow_free_egress(priv, entry);
err_ingress:
	ppe_flow_free_ingress(priv, entry);
err_free:
	call_rcu(&entry->rcu, ppe_flow_entry_free_rcu);

	return ret;
}

static int ppe_flow_offload_destroy(struct qca_ppe_priv *priv,
				    struct flow_cls_offload *f)
{
	struct ppe_flow_entry *entry;

	guard(mutex)(&priv->flow_lock);
	guard(mutex)(&priv->vlan_lock);

	entry = rhashtable_lookup_fast(&priv->flow_table, &f->cookie,
				       ppe_flow_ht_params);
	if (!entry) {
		priv->flow_destroy_miss++;
		return -ENOENT;
	}

	ppe_flow_free(priv, entry);

	return 0;
}

static int ppe_flow_offload_stats(struct qca_ppe_priv *priv,
				  struct flow_cls_offload *f)
{
	struct ppe_flow_entry *entry;
	int age;

	guard(mutex)(&priv->flow_lock);

	entry = rhashtable_lookup_fast(&priv->flow_table, &f->cookie,
				       ppe_flow_ht_params);
	if (!entry)
		return -ENOENT;

	if (ppe_dl_client_moved(entry)) {
		guard(mutex)(&priv->vlan_lock);
		ppe_flow_drop(priv, entry);
		return -ENOENT;
	}

	/* The hit counter does not advance for every forwarding type, but any
	 * hit rewinds the entry's age to its maximum while the hardware
	 * decrements it once per aging period - so an entry still at maximum
	 * age was used within the last period, which is all the flowtable's
	 * idle detection needs. The comparison excludes an entry whose slot
	 * the hardware has aged out and handed to another flow.
	 */
	age = ppe_flow_entry_age(priv, entry);
	/* The slot no longer holds this flow (aged out and handed on): an armed bucket
	 * would have the firmware inject frames the PPE now misses and drops. Drop the
	 * entry - its bucket and side tables with it; the software flowtable carries the
	 * flow and offers it again.
	 */
	if (age == -ENOENT) {
		guard(mutex)(&priv->vlan_lock);
		ppe_flow_drop(priv, entry);
		return -ENOENT;
	}
	if (age >= 0) {
		u64 bytes;
		u32 pkts = ppe_flow_counter_delta(priv, entry, &bytes);

		/* What the sparse work has not yet read, so that the answer
		 * is as current as the counter.
		 */
		ppe_flow_account(priv, entry, pkts, bytes);
		if (entry->unread_packets || age == PPE_FLOW_AGE_MAX)
			entry->last_used = jiffies;
		ppe_fp_refresh(priv, entry);
	}

	flow_stats_update(&f->stats, entry->unread_bytes, entry->unread_packets,
			  0, entry->last_used, FLOW_ACTION_HW_STATS_DELAYED);
	entry->unread_packets = 0;
	entry->unread_bytes = 0;

	return 0;
}

/* Guards the blocks, their priv and ft_stopped. Taken before flow_lock. */
static DEFINE_MUTEX(ppe_block_lock);
static LIST_HEAD(ppe_block_list);

static int ppe_flow_block_cb(enum tc_setup_type type, void *type_data,
			     void *cb_priv)
{
	struct flow_cls_offload *cls = type_data;
	struct ppe_flow_block *fb = cb_priv;
	struct qca_ppe_priv *priv;

	if (type != TC_SETUP_CLSFLOWER)
		return -EOPNOTSUPP;

	guard(mutex)(&ppe_block_lock);

	priv = fb->priv;
	if (!priv)
		return -EOPNOTSUPP;

	switch (cls->command) {
	case FLOW_CLS_REPLACE:
		return ppe_flow_offload_replace(fb, cls);
	case FLOW_CLS_DESTROY:
		return ppe_flow_offload_destroy(priv, cls);
	case FLOW_CLS_STATS:
		return ppe_flow_offload_stats(priv, cls);
	default:
		return -EOPNOTSUPP;
	}
}

static void ppe_flow_block_flush(struct qca_ppe_priv *priv,
				 struct flow_block *block)
{
	struct ppe_flow_entry *entry, *tmp;

	guard(mutex)(&priv->flow_lock);
	guard(mutex)(&priv->vlan_lock);

	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list)
		if (entry->block == block)
			ppe_flow_free(priv, entry);
}

static void ppe_flow_block_release(void *cb_priv)
{
	struct ppe_flow_block *fb = cb_priv;

	scoped_guard(mutex, &ppe_block_lock) {
		list_del(&fb->list);
		if (fb->priv)
			ppe_flow_block_flush(fb->priv, fb->block);
	}

	kfree(fb);
}

/* Every user port of the switch binds the same flowtable block, so it is shared
 * and reference counted rather than refused as busy. It is identified by the
 * device, which stays the same over an unbind of the driver.
 */
int ppe_setup_ft_block(struct qca_ppe_priv *priv,
		       struct flow_block_offload *f)
{
	struct device *dev = priv->ds.dev;
	struct flow_block_cb *block_cb;
	struct ppe_flow_block *fb;

	if (f->binder_type != FLOW_BLOCK_BINDER_TYPE_CLSACT_INGRESS)
		return -EOPNOTSUPP;

	guard(mutex)(&ppe_block_lock);

	block_cb = flow_block_cb_lookup(f->block, ppe_flow_block_cb, dev);

	switch (f->command) {
	case FLOW_BLOCK_BIND:
		if (priv->ft_stopped)
			return -EOPNOTSUPP;

		if (block_cb) {
			fb = block_cb->cb_priv;
			fb->priv = priv;
			flow_block_cb_incref(block_cb);
			return 0;
		}

		fb = kzalloc(sizeof(*fb), GFP_KERNEL);
		if (!fb)
			return -ENOMEM;
		fb->priv = priv;
		fb->block = f->block;
		fb->net = f->net;

		block_cb = flow_block_cb_alloc(ppe_flow_block_cb, dev, fb,
					       ppe_flow_block_release);
		if (IS_ERR(block_cb)) {
			kfree(fb);
			return PTR_ERR(block_cb);
		}

		flow_block_cb_incref(block_cb);
		flow_block_cb_add(block_cb, f);
		list_add_tail(&fb->list, &ppe_block_list);
		return 0;
	case FLOW_BLOCK_UNBIND:
		if (!block_cb)
			return -ENOENT;

		if (!flow_block_cb_decref(block_cb))
			flow_block_cb_remove(block_cb, f);
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

/* No flowtable reaches the switch once this returns, and no flow is left. Needs
 * the switch's ports, which freeing a flow looks up to count its last packets.
 */
void ppe_flow_offload_stop(struct qca_ppe_priv *priv)
{
	struct ppe_flow_entry *entry, *tmp;
	struct ppe_flow_block *fb;

	guard(mutex)(&ppe_block_lock);

	priv->ft_stopped = true;
	list_for_each_entry(fb, &ppe_block_list, list)
		if (fb->priv == priv)
			fb->priv = NULL;

	guard(mutex)(&priv->flow_lock);
	guard(mutex)(&priv->vlan_lock);

	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list)
		ppe_flow_free(priv, entry);
}

/* A shared queue gives a sparse flow the loss rate the bulk imposes on it,
 * and a flow that sends a few packets a second recovers a lost one by a
 * retransmission timer, not by the next packet: a speed test's latency
 * probe stalls for hundreds of milliseconds while the download it measures
 * is unharmed. The hardware has no queue per flow, but a flow entry names a
 * priority profile the classifier ranks above every other source, so a flow
 * the counters show to be sparse is moved to the list the scheduler serves
 * ahead of the band, inside the band's shaper, and back the moment it is
 * not. A flow is sparse after ten periods under the packet count, one
 * second, which a TCP flow that is ramping never spends; a promoted flow
 * that bursts is demoted at the end of the period it burst in.
 */
#define PPE_SPARSE_PERIOD_MS	100
#define PPE_SPARSE_PKTS		8
#define PPE_SPARSE_QUIET	10

/* A flow that is not ranked in a shaped queue has nothing to be promoted to,
 * so its counter is read once in this many periods, each flow in the period
 * its slot number falls in, rather than in every one. What it moved is
 * banked a little later and the deltas stay exact; the flowtable's stats
 * request and the removal of the flow read the counter themselves.
 */
#define PPE_SPARSE_SLICES	10

static bool ppe_sparse_flows = true;
module_param_named(sparse_flows, ppe_sparse_flows, bool, 0644);
MODULE_PARM_DESC(sparse_flows,
		 "Serve flows of under 80 packets a second ahead of a shaped port's bulk queue");

/* The entry is replaced rather than rewritten in place: an IPv6 entry's
 * words are spread over two slots in a layout only the op engine holds. The
 * host entry is the same one, found again by its key; the counter starts
 * over with the new slot, and so does everything derived from it.
 */
static int ppe_flow_profile_set(struct qca_ppe_priv *priv,
				struct ppe_flow_entry *entry, u8 profile)
{
	u32 w[PPE_FLOW_ENTRY_WORDS_V6];
	u32 index, host_index, pkts;
	u64 bytes;
	int ret;

	lockdep_assert_held(&priv->flow_lock);

	/* The hardware ages an idle entry out and hands its slot on, and a
	 * flow under the count is the likeliest to have been; a delete by
	 * index would then take the sibling's entry.
	 */
	ret = ppe_flow_entry_age(priv, entry);
	if (ret < 0)
		return ret;

	pkts = ppe_flow_counter_delta(priv, entry, &bytes);
	ppe_flow_account(priv, entry, pkts, bytes);

	/* The stored image carries the host index and no age; an add is
	 * staged the way the encoder stages it, at full age and with no host
	 * index, for the hardware to write the one it resolves.
	 */
	memcpy(w, entry->words, entry->nwords * sizeof(*w));
	w[0] = (w[0] & ~PPE_FLOW_E_HOST_IDX_MASK) |
	       FIELD_PREP(PPE_FLOW_E_AGE_MASK, PPE_FLOW_AGE_MAX);
	ppe_entry_clear(w, PPE_FLOW_E_PRI_PROFILE_OFF,
			PPE_FLOW_E_PRI_PROFILE_LEN);
	ppe_entry_set(w, PPE_FLOW_E_PRI_PROFILE_OFF, PPE_FLOW_E_PRI_PROFILE_LEN,
		      profile);

	/* Between the delete and the add the PPE has no entry for the flow, and a frame
	 * the firmware injects meanwhile misses and is dropped: take the bucket down
	 * first (its frames go to the host) and put it back once the entry is in.
	 */
	ppe_fp_disarm(&entry->fp);

	ret = ppe_flow_entry_delete(priv, entry->index);
	if (ret)	/* state unknown: the stats refresh re-arms once the entry reads back intact */
		return ret;
	ppe_flow_slot_clear(priv, entry, entry->index);

	ret = ppe_flow_op(priv, PPE_TBL_OP_ADD, w, entry->nwords,
			  entry->hwords, entry->nhwords, &index, &host_index);
	if (ret)
		return ret;	/* bucket stays down; the caller drops the entry */
	/* The re-added entry may sit in another slot, and its frames name it. */
	if (entry->xdev)
		ppe_flow_slot_set(priv, entry, index);

	if (host_index != entry->host_index) {
		ppe_host_ref_get(priv, host_index);
		ppe_host_ref_put(priv, entry->host_index);
		entry->host_index = host_index;
	}
	memcpy(entry->words, w, entry->nwords * sizeof(*w));
	entry->words[0] = (w[0] | host_index << PPE_FLOW_E_HOST_IDX_OFF) &
			  ~PPE_FLOW_E_AGE_MASK;
	entry->index = index;
	ppe_flow_counter_clear(priv, index);
	entry->packets = 0;
	entry->bytes = 0;
	ppe_fp_refresh(priv, entry);

	return 0;
}

static void ppe_sparse_work(struct work_struct *work)
{
	struct qca_ppe_priv *priv = container_of(work, struct qca_ppe_priv,
						 sparse_work.work);
	struct ppe_flow_entry *entry, *tmp;
	u32 pkts, delta, tick;
	bool shaped;
	int ret;

	mutex_lock(&priv->flow_lock);
	tick = priv->sparse_tick++;
	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list) {
		u64 bytes;

		/* The list is a queue of a shaped user port, so only a flow
		 * that leaves by one has a use for it. Anywhere else the profile
		 * buys nothing and costs the flow the DSCP its ACL rule writes,
		 * which the switch stops applying once the flow's profile
		 * outranks the ACL.
		 */
		shaped = entry->oport != QCA_PPE_CPU_PORT &&
			 ppe_port_shaped(priv, entry->oport);

		/* A promoted flow is looked at every period, so that it is
		 * demoted at the end of the one it burst in.
		 */
		if ((!shaped || !ppe_sparse_flows) && !entry->sparse &&
		    (entry->index + tick) % PPE_SPARSE_SLICES)
			continue;

		regmap_read(priv->regmap, PPE_IN_FLOW_CNT_TBL(entry->index),
			    &pkts);
		delta = pkts - (u32)entry->packets;

		/* The age read costs the entry's words and only a flow that
		 * moved has anything to attribute, so it is taken on the
		 * delta rather than every period.
		 */
		if (delta && ppe_flow_entry_age(priv, entry) >= 0) {
			u32 acct = ppe_flow_counter_delta(priv, entry, &bytes);

			ppe_flow_account(priv, entry, acct, bytes);
		}

		if (delta > PPE_SPARSE_PKTS || !ppe_sparse_flows || !shaped) {
			entry->quiet = 0;
			if (!entry->sparse)
				continue;
			ret = ppe_flow_profile_set(priv, entry, entry->profile);
			if (!ret) {
				entry->sparse = false;
				priv->flow_sparse_demoted++;
			}
		} else {
			if (entry->sparse)
				continue;
			if (entry->quiet < PPE_SPARSE_QUIET) {
				entry->quiet++;
				continue;
			}
			ret = ppe_flow_profile_set(priv, entry, PPE_QOS_SPARSE_PRI);
			if (!ret) {
				entry->sparse = true;
				priv->flow_sparse_promoted++;
			}
		}
		/* The slot was aged out and handed on (or the re-add failed after the
		 * delete): the entry is gone from the hardware, so it goes here too, with
		 * its bucket - not retried every period with the bucket still armed.
		 */
		if (ret == -ENOENT || (ret && ppe_flow_entry_age(priv, entry) == -ENOENT)) {
			mutex_lock(&priv->vlan_lock);
			ppe_flow_drop(priv, entry);
			mutex_unlock(&priv->vlan_lock);
		}
	}
	mutex_unlock(&priv->flow_lock);

	schedule_delayed_work(&priv->sparse_work,
			      msecs_to_jiffies(PPE_SPARSE_PERIOD_MS));
}

static void ppe_shaper_md_free(struct qca_ppe_priv *priv)
{
	int i;

	/* A frame still queued holds its own reference. */
	for (i = 0; i < PPE_NUM_PORTS; i++) {
		if (priv->shaper_md[i])
			dst_release(&priv->shaper_md[i]->dst);
		priv->shaper_md[i] = NULL;
	}
}

static int ppe_shaper_md_alloc(struct qca_ppe_priv *priv)
{
	int i;

	for (i = 0; i < PPE_NUM_PORTS; i++) {
		struct metadata_dst *md;

		md = metadata_dst_alloc(0, METADATA_HW_PORT_MUX, GFP_KERNEL);
		if (!md) {
			ppe_shaper_md_free(priv);
			return -ENOMEM;
		}
		md->u.port_info.port_id = i;
		priv->shaper_md[i] = md;
	}

	return 0;
}

/* ---- the WiFi vif's flow block ------------------------------------------
 *
 * mac80211 forwards a vif's TC_SETUP_FT to ath11k's .net_setup_tc op, which
 * hands it to whoever registers here. Bound at RUNTIME via symbol_get: ath11k
 * is a module and this driver is built in, so there is no link-time
 * relationship. The signature is <linux/ath11k_wifi_ft.h>, which ath11k's
 * definition includes too.
 */
static struct qca_ppe_priv *ppe_ft_priv;

/* Admission control and backpressure for the steered queue, then the steer
 * itself - last, so no frame reaches the ring before its protections exist.
 * The host EDMA driver sets these up for the ring it reaps and nothing did for
 * this one: on 6.12 a steered flow above ~40 Mbit/s wedged the queue->ring
 * dequeue without them, and with only q8 bound the wedge moved to q11.
 */
/* ---- Requirement (l): bridged LAN -> WiFi downlink ------------------------
 *
 * A LAN host sending to a WiFi client on the same bridge is never routed, so no
 * flowtable entry and no post-routing rule ever sees it: the frame reaches the
 * host bridge and ath11k one by one. The downlink lane needs nothing new for
 * it -- it strips the cascade's bridge-VID tag and transmits on the hardware's
 * lookup of the destination -- so one INGRESS rule per client does it: frames
 * from the bridge's PPE ports (the conduit on a cascading board) addressed to
 * the client go to its lane's queue.
 *
 * The client list is the bridge's own: every fdb entry it learns on a WiFi port
 * reaches us through the switchdev notifier, as does its ageing and a move to
 * another port (a roam, or the laptop that docked). Measured 2026-09-30, 5 GHz:
 * LAN10g -> client 938 M at 61 % idle on the host bridge, 1.53 G at 89 % idle
 * through the lane.
 */
#define PPE_L2_CLIENTS	64

/* A MAC names a client only within its bridge, and frames of several bridges can cross one
 * PPE port: a cascaded switch's ports share its conduit, and the CPU port carries whatever
 * the host sends. A rule keyed on the MAC alone took them all. Silicon 2026-12-22, R10-19:
 * with a MAC known on Wi-Fi in one bridge, none of the frames sent to it, or arriving for
 * it, in another bridge got through; they went to the lane. So a rule also asks for the tag:
 *   from a cascade, the VIDs its ports of this bridge tag their frames with (a VLAN-filtering
 *   bridge: the entry's own VLAN);
 *   from the CPU port, none: that is how the firmware injects a WiFi -> WiFi frame, and what
 *   the host sends to a cascade is tagged.
 * That is one more ACL entry per rule, so it is only asked for when a cascaded port in use is
 * outside the bridge, or the bridge filters VLANs.
 */
#define PPE_L2_RUNS	4	/* ranges of cascade VIDs; a bridge needing more is not steered */
#define PPE_L2_RULES	(3 * (1 + PPE_L2_RUNS))	/* a length-bounded set is three rules */

struct ppe_l2_place {
	u32 ports;			/* PPE ports of the bridge, frames as they are */
	u32 casc;			/* PPE ports a cascaded switch's members come in on */
	u16 mtu;
	s8 ring;
	bool tagged;			/* ask for the tag */
	u8 nruns;
	struct {
		u16 lo, hi;
	} run[PPE_L2_RUNS];
};

struct ppe_l2_client {
	u8 mac[ETH_ALEN];
	int ifindex;			/* the WiFi port the bridge learned it on; 0 = free */
	struct net *net;		/* held while the slot is used */
	u16 vid;			/* the VLAN of its fdb entry, 0 for none */
	struct ppe_acl_group *g[PPE_L2_RULES];	/* the rules, while the steer is armed */
	struct ppe_acl_group *gw[3];	/* WiFi -> WiFi: for frames injected at the CPU port */
	struct ppe_l2_place at;		/* what the rules were written for */
};

struct ppe_l2_event {
	struct work_struct work;
	struct qca_ppe_priv *priv;
	struct net *net;
	u8 mac[ETH_ALEN];
	u16 vid;
	int ifindex;
	bool add;
	bool wifi;
};

static struct ppe_l2_client ppe_l2_clients[PPE_L2_CLIENTS];	/* under flow_lock */
static void ppe_l2p_drop_mac(struct qca_ppe_priv *priv, const struct net *net, const u8 *mac);
static void ppe_l2p_drop_src(struct qca_ppe_priv *priv, const struct net *net, const u8 *mac);
static unsigned int ppe_l2_full, ppe_l2_acl_fail, ppe_l2_unmapped;
static struct workqueue_struct *ppe_l2_wq;
static bool l2_dl = true;
module_param(l2_dl, bool, 0644);
/* ★ WiFi -> WiFi (step 3, 2026-10-01). A pair whose destination is another WiFi client is
 * injected with no directive and enters the PPE at the CPU port, which has no VSI to bridge
 * it in. A second per-client rule, keyed on the CPU port, takes it from there. Its action is
 * the whole question, and only one works (silicon, 5G <-> 6G):
 *   1 the queue alone                     -> dropped (the lane reaped nothing)
 *   2 the queue + a CPU-port destination  -> dropped
 *   3 the queue + the redirect-to-CPU forward command -> delivered: 5G->6G 0.5 -> 1.23 G,
 *     6G->5G 0.8 -> 1.38 G, router 64 % -> 93-97 % idle.
 * 0 keeps WiFi -> WiFi on the host. Applies at the next arm or fdb event.
 */
static int l2_ww = 3;
module_param(l2_ww, int, 0644);
MODULE_PARM_DESC(l2_ww, "bridged WiFi->WiFi through the PPE at the CPU port: 0 off, 3 on (default; 1 and 2 are the dropped variants, kept for experiments)");
MODULE_PARM_DESC(l2_dl, "steer bridged LAN->WiFi frames to the NSS downlink lane while wifi_dl is armed (default 1; a change applies at the next arm or the next fdb event)");

struct ppe_l2_walk {
	struct netdev_nested_priv data;	/* the walk hands this back; container_of finds us */
	struct qca_ppe_priv *priv;
	struct net_device *br;
	struct ppe_l2_place *at;
	DECLARE_BITMAP(vids, VLAN_N_VID);	/* the cascade VIDs of the bridge's ports */
};

/* A bridge member that is, or cascades to, a PPE port of ours. Every lower is visited, a
 * cascaded member's conduit too: that is a port of ours, but not one of this bridge.
 */
static int ppe_l2_port_of(struct net_device *lower, struct netdev_nested_priv *np)
{
	struct ppe_l2_walk *w = container_of(np, struct ppe_l2_walk, data);
	struct dsa_port *dp, *other;
	u16 vid = 0;
	int p;

	if (netdev_uses_dsa(lower))
		return 0;
	p = ppe_flow_port_by_cascade(w->priv, lower, &vid, NULL, NULL, true);
	if (p <= QCA_PPE_CPU_PORT)
		return 0;
	dp = dsa_port_from_netdev(lower);
	if (dp->ds == &w->priv->ds) {
		w->at->ports |= BIT(p);
		return 0;
	}
	w->at->casc |= BIT(p);
	if (vid)
		__set_bit(vid, w->vids);
	dsa_switch_for_each_user_port(other, dp->ds)
		if (other->user && netif_running(other->user) &&
		    dsa_port_bridge_dev_get(other) != w->br)
			w->at->tagged = true;
	return 0;
}

/* The lane ring, the PPE ports and the tags a client of @ifindex is steered from. No
 * MTU when its AP has no lane (unmapped, as for routed flows); no port when its bridge has
 * none.
 */
static void ppe_l2_where(struct qca_ppe_priv *priv, const struct ppe_l2_client *c,
			 struct ppe_l2_place *at)
{
	static struct ppe_l2_walk walk;		/* under flow_lock */
	struct net_device *vif, *br;
	unsigned long lo, hi;
	int r;

	lockdep_assert_held(&priv->flow_lock);
	memset(at, 0, sizeof(*at));	/* padding too: it is compared whole */
	rcu_read_lock();
	vif = dev_get_by_index_rcu(c->net, c->ifindex);
	if (!vif || !vif->ieee80211_ptr)
		goto out;
	br = netdev_master_upper_dev_get_rcu(vif);
	if (!br || !netif_is_bridge_master(br))
		goto out;
	r = ppe_dl_lane(vif, c->mac);
	if (r < 0 || r >= ppe_dl_rings)
		goto out;
	at->ring = r;
	at->mtu = vif->mtu;
	walk.priv = priv;
	walk.br = br;
	walk.at = at;
	bitmap_zero(walk.vids, VLAN_N_VID);
	netdev_walk_all_lower_dev_rcu(br, ppe_l2_port_of, &walk.data);
	if (br_vlan_enabled(br)) {
		at->tagged = true;
		bitmap_zero(walk.vids, VLAN_N_VID);
		if (c->vid)
			__set_bit(c->vid, walk.vids);
	}
	if (at->tagged && at->casc) {
		for_each_set_bitrange(lo, hi, walk.vids, VLAN_N_VID) {
			if (at->nruns == PPE_L2_RUNS) {
				at->nruns = 0;
				break;
			}
			at->run[at->nruns].lo = lo;
			at->run[at->nruns++].hi = hi - 1;
		}
		if (!at->nruns)
			at->casc = 0;	/* cannot be told apart: the host bridges them */
	}
out:
	rcu_read_unlock();
}

static void ppe_l2_rules_del(struct qca_ppe_priv *priv, struct ppe_acl_group **g, int n)
{
	int i;

	for (i = 0; i < n; i++) {
		if (g[i])
			ppe_acl_nss_dl_del(priv, g[i]);
		g[i] = NULL;
	}
}

static void ppe_l2_remove(struct qca_ppe_priv *priv, struct ppe_l2_client *c)
{
	bool ww = c->gw[0];

	ppe_l2_rules_del(priv, c->g, ARRAY_SIZE(c->g));
	ppe_l2_rules_del(priv, c->gw, ARRAY_SIZE(c->gw));
	/* every WiFi -> WiFi pair to this client relied on that rule: without it the PPE drops
	 * their frames at the CPU port
	 */
	if (ww)
		ppe_l2p_drop_mac(priv, c->net, c->mac);
}

/* Does the WiFi client @mac have its CPU-port rule? A WiFi -> WiFi pair is armed only then. */
static bool ppe_l2_has_gw(const struct net *net, const u8 *mac)
{
	int i;

	for (i = 0; i < PPE_L2_CLIENTS; i++) {
		const struct ppe_l2_client *c = &ppe_l2_clients[i];

		if (c->ifindex && c->gw[0] && c->net == net && ether_addr_equal(c->mac, mac))
			return true;
	}
	return false;
}

/* One steer: a single rule, or with a length bound three. IPv4 and IPv6 under the bound, and
 * the non-IP frames (ARP, EAPOL) the bound does not apply to. Silicon 2026-10-13: with the
 * first two alone a loaded station's ARP replies to another station were lost and every
 * WiFi -> WiFi flow stalled when the neighbour entry was re-probed (~40 s in).
 */
static bool ppe_l2_rules_add(struct qca_ppe_priv *priv, const struct ppe_l2_client *c,
			     struct ppe_acl_group **g, u32 ports, int redirect,
			     const struct ppe_acl_tag *tag)
{
	static const u8 family[] = { 4, 6, 0 };
	u16 l3_max = READ_ONCE(ppe_dl_len_check) ? c->at.mtu : 0;
	int i;

	for (i = 0; i < (l3_max ? ARRAY_SIZE(family) : 1); i++) {
		g[i] = ppe_acl_nss_l2_add_mac(priv, c->mac, ports, PPE_DL_QID + c->at.ring,
					      redirect, l3_max, family[i], tag);
		if (IS_ERR(g[i])) {
			g[i] = NULL;
			ppe_l2_acl_fail++;
			ppe_l2_rules_del(priv, g, i);
			return false;
		}
	}
	return true;
}

static void ppe_l2_install(struct qca_ppe_priv *priv, struct ppe_l2_client *c)
{
	struct ppe_acl_tag tag = { PPE_ACL_TAG_ANY };
	struct ppe_l2_place at;
	int i, n = 0;

	lockdep_assert_held(&priv->flow_lock);
	ppe_l2_remove(priv, c);
	if (!READ_ONCE(l2_dl) || !ppe_dl_armed)
		return;
	ppe_l2_where(priv, c, &at);
	memcpy(&c->at, &at, sizeof(at));	/* also when it fails: no retry until it changes */
	if (!at.mtu)
		ppe_l2_unmapped++;
	if (!at.ports && !at.casc)
		return;
	if (at.ports) {
		if (!ppe_l2_rules_add(priv, c, &c->g[n], at.ports, 0, &tag))
			goto fail;
		n += 3;
	}
	for (i = 0; at.casc && i < (at.tagged ? at.nruns : 1); i++, n += 3) {
		if (at.tagged) {
			tag.match = PPE_ACL_TAG_VIDS;
			tag.lo = at.run[i].lo;
			tag.hi = at.run[i].hi;
		}
		if (!ppe_l2_rules_add(priv, c, &c->g[n], at.casc, 0, &tag))
			goto fail;
	}
	if (READ_ONCE(l2_ww) > 0) {
		tag.match = at.tagged ? PPE_ACL_TAG_NONE : PPE_ACL_TAG_ANY;
		ppe_l2_rules_add(priv, c, c->gw, BIT(QCA_PPE_CPU_PORT), READ_ONCE(l2_ww), &tag);
	}
	return;
fail:
	ppe_l2_remove(priv, c);
}

/* A port that joined or left a bridge, came up or went down, changes what tells a client's
 * bridge apart. No fdb event says so; ppe_l2p_age() asks.
 */
static bool ppe_l2_moved(struct qca_ppe_priv *priv, const struct ppe_l2_client *c)
{
	struct ppe_l2_place at;

	ppe_l2_where(priv, c, &at);
	return memcmp(&at, &c->at, sizeof(at));
}

/* Every known client's rule in (arm) or out (disarm). */
static void ppe_l2_sync(struct qca_ppe_priv *priv, bool on)
{
	int i;

	lockdep_assert_held(&priv->flow_lock);
	for (i = 0; i < PPE_L2_CLIENTS; i++) {
		struct ppe_l2_client *c = &ppe_l2_clients[i];

		if (!c->ifindex)
			continue;
		if (on)
			ppe_l2_install(priv, c);
		else
			ppe_l2_remove(priv, c);
	}
}

static void ppe_l2_free(struct qca_ppe_priv *priv, struct ppe_l2_client *c)
{
	/* The bridge learns the client again, and steers it again, from its next frame: it has
	 * to see one, so none may take an uplink pair past it.
	 */
	ppe_l2p_drop_src(priv, c->net, c->mac);
	ppe_l2_remove(priv, c);
	put_net(c->net);
	memset(c, 0, sizeof(*c));
}

static void ppe_l2_work(struct work_struct *work)
{
	struct ppe_l2_event *ev = container_of(work, struct ppe_l2_event, work);
	struct qca_ppe_priv *priv = ev->priv;
	struct ppe_l2_client *c = NULL, *slot = NULL;
	int i;

	mutex_lock(&priv->flow_lock);
	for (i = 0; i < PPE_L2_CLIENTS; i++) {
		struct ppe_l2_client *e = &ppe_l2_clients[i];

		if (!e->ifindex) {
			if (!slot)
				slot = e;
			continue;
		}
		if (e->net == ev->net && ether_addr_equal(e->mac, ev->mac)) {
			c = e;
			break;
		}
	}

	if (ev->add && ev->wifi) {
		/* A new fdb entry of a known client (a roam, or its port's VLAN changed): its
		 * uplink pairs were armed for the old one -- with a VLAN-filtering bridge,
		 * possibly with the wrong egress VLAN, and frames that hit a pair never reach
		 * the bridge to correct it. They re-arm from the next frame the bridge forwards.
		 */
		if (c)
			ppe_l2p_drop_src(priv, ev->net, ev->mac);
		if (c && c->ifindex == ev->ifindex && c->vid == ev->vid)
			goto out;		/* nothing moved */
		if (!c) {
			if (!slot) {
				ppe_l2_full++;
				goto out;
			}
			c = slot;
			ether_addr_copy(c->mac, ev->mac);
			c->net = get_net(ev->net);
		}
		c->ifindex = ev->ifindex;
		c->vid = ev->vid;
		ppe_l2_install(priv, c);
		/* a host now on WiFi is no wired destination any more: its uplink pairs would
		 * send to the switch, which learned it on the CPU port and drops them
		 */
		ppe_l2p_drop_mac(priv, ev->net, ev->mac);
	} else if (c && (!ev->wifi || (c->ifindex == ev->ifindex && c->vid == ev->vid))) {
		/* aged or deleted on its WiFi port, or now learned on a wired one */
		ppe_l2_free(priv, c);
	}
out:
	mutex_unlock(&priv->flow_lock);
	put_net(ev->net);
	kfree(ev);
}

/*
 * nss-wifi can address clients it refused before: a 4-address station's TX context comes up
 * with the station's first downlink frame, after the bridge learned the hosts behind it, and
 * the fdb has no new event for them. Install every known client that has no rule.
 */
static void ppe_l2_remap_work(struct work_struct *work)
{
	struct qca_ppe_priv *priv = READ_ONCE(ppe_ft_priv);
	int i;

	if (!priv)
		return;
	mutex_lock(&priv->flow_lock);
	for (i = 0; ppe_dl_armed && i < PPE_L2_CLIENTS; i++) {
		struct ppe_l2_client *c = &ppe_l2_clients[i];

		if (c->ifindex && !c->g[0])
			ppe_l2_install(priv, c);
	}
	mutex_unlock(&priv->flow_lock);
}

static DECLARE_WORK(ppe_l2_remap_wk, ppe_l2_remap_work);

void qca_ppe_nss_remap(void)
{
	if (ppe_l2_wq)
		queue_work(ppe_l2_wq, &ppe_l2_remap_wk);
}
EXPORT_SYMBOL_GPL(qca_ppe_nss_remap);

static int ppe_l2_switchdev_event(struct notifier_block *nb,
				  unsigned long event, void *ptr)
{
	struct switchdev_notifier_fdb_info *fdb;
	struct qca_ppe_priv *priv = READ_ONCE(ppe_ft_priv);
	struct net_device *dev;
	struct ppe_l2_event *ev;

	if (event != SWITCHDEV_FDB_ADD_TO_DEVICE &&
	    event != SWITCHDEV_FDB_DEL_TO_DEVICE)
		return NOTIFY_DONE;
	fdb = container_of(ptr, struct switchdev_notifier_fdb_info, info);
	dev = switchdev_notifier_info_to_dev(ptr);
	if (!priv || !ppe_l2_wq || fdb->is_local || !is_unicast_ether_addr(fdb->addr))
		return NOTIFY_DONE;

	ev = kzalloc(sizeof(*ev), GFP_ATOMIC);
	if (!ev)
		return NOTIFY_DONE;
	INIT_WORK(&ev->work, ppe_l2_work);
	ev->priv = priv;
	ev->net = get_net(dev_net(dev));
	ether_addr_copy(ev->mac, fdb->addr);
	ev->vid = fdb->vid;
	ev->ifindex = dev->ifindex;
	ev->add = event == SWITCHDEV_FDB_ADD_TO_DEVICE;
	ev->wifi = !!dev->ieee80211_ptr;
	queue_work(ppe_l2_wq, &ev->work);
	return NOTIFY_DONE;
}

static struct notifier_block ppe_l2_switchdev_nb = {
	.notifier_call = ppe_l2_switchdev_event,
};

static int ppe_l2_stats_get(char *buf, const struct kernel_param *kp)
{
	int i, n = 0, armed = 0;

	for (i = 0; i < PPE_L2_CLIENTS; i++) {
		n += !!ppe_l2_clients[i].ifindex;
		armed += !!ppe_l2_clients[i].g[0];
	}
	return sysfs_emit(buf, "clients=%d steered=%d full=%u acl_fail=%u unmapped=%u\n",
			  n, armed, ppe_l2_full, ppe_l2_acl_fail, ppe_l2_unmapped);
}

static const struct kernel_param_ops ppe_l2_stats_ops = {
	.get = ppe_l2_stats_get,
};
module_param_cb(l2_dl_stats, &ppe_l2_stats_ops, NULL, 0444);

/* ---- Requirement (l), step 2: bridged WiFi -> LAN uplink --------------------------
 *
 * A WiFi client's frame to a wired host on its own bridge is reaped by the firmware, misses
 * every 5-tuple entry (nothing routed it) and goes to the host as an exception. The host
 * bridge forwards it; a hook at the END of the bridge's forward chain sees that decision --
 * the bridge, its port isolation and any bridge filter have all said yes -- and arms a
 * LAYER-2 pair in the flow set: destination MAC + the source client's tag, with the egress
 * the firmware uses for every later frame of the pair (the PPE port the wired port sits
 * behind, and the bridge VID a cascaded switch forwards by). The firmware then sends them
 * straight out that port; the host sees none.
 *
 * Nothing in the bridge sees those frames any more, so two things it used to learn from
 * them are kept here: the pair's own lifetime (the firmware's per-slot hit counters; idle
 * PPE_L2P_IDLE_MS -> disarmed, the next frame is an exception again and re-arms it), and
 * the source client's fdb entry, marked externally learned while any pair of it is live --
 * the bridge would age it out after 300 s, and with it the downlink steer (step 1). A
 * disarmed pair keeps the entry until the bridge's own ageing time has passed since the
 * client's last frame, as the bridge would have: a client that only listens for a while
 * keeps its entry, and its downlink is neither flooded nor taken off the steer.
 */
#define PPE_L2P_PAIRS		256
#define PPE_L2P_IDLE_MS		30000
#define PPE_L2P_PERIOD_MS	2000
#define PPE_L2P_ASK_SLOTS	256	/* the hook's "asked recently" filter */
#define PPE_L2P_EG(port, vid)	((u32)(port) | (u32)(vid) << 16)
#define PPE_L2P_EG_PORT(eg)	((u8)((eg) & 0xffu))
#define PPE_L2P_EG_VID(eg)	((u16)(((eg) >> 16) & 0xfffu))

struct ppe_l2_pair {
	u8 src[ETH_ALEN], dst[ETH_ALEN];
	struct net *net;		/* held while used */
	int vif_ifindex;		/* the source client's WiFi port */
	u32 eg;				/* PPE_L2P_EG(port, vid); port 0 = back in at the CPU port */
	struct ppe_fp_state fp;
	u32 hits;			/* the slot's counter at the last look */
	unsigned long active;		/* jiffies of the last sign of life */
	bool used;
	bool extlearn;			/* we marked src's fdb entry externally learned */
};

struct ppe_l2p_event {
	struct work_struct work;
	struct qca_ppe_priv *priv;
	struct net *net;
	u8 src[ETH_ALEN], dst[ETH_ALEN];
	int in_ifindex, out_ifindex;
	u16 vid;		/* the frame's bridge VLAN (VLAN-filtering bridge), else 0 */
};

static struct ppe_l2_pair ppe_l2_pairs[PPE_L2P_PAIRS];	/* under flow_lock */
static unsigned int ppe_l2p_full, ppe_l2p_armed_total, ppe_l2p_expired, ppe_l2p_refused;
static unsigned long ppe_l2p_asked[PPE_L2P_ASK_SLOTS];	/* racy by design: a filter, not a lock */
static struct delayed_work ppe_l2p_age_work;
static bool ppe_l2p_hook_on;
static bool l2_ul = true;
module_param(l2_ul, bool, 0644);
MODULE_PARM_DESC(l2_ul, "arm bridged WiFi->LAN pairs in the NSS flow set (default 1; 0 stops new pairs, live ones age out)");

static void ppe_l2p_arm(struct qca_ppe_priv *priv, struct ppe_l2_pair *pr)
{
	const struct nss_wifi_ppe_ops *ops;

	rcu_read_lock();
	ops = rcu_dereference(ppe_nss_ops);
	if (ops)
		ppe_fp_count(priv, &pr->fp,
			     ops->fp_arm_l2(ppe_nss_priv, &pr->fp.nf, pr->src, pr->dst,
					    PPE_L2P_EG_PORT(pr->eg), PPE_L2P_EG_VID(pr->eg)));
	rcu_read_unlock();
}

/* Keep (or stop keeping) the source client's fdb entry alive: the bridge would age it out,
 * and the downlink steer with it, while every frame of the client skips the bridge.
 */
static void ppe_l2p_extlearn(struct ppe_l2_pair *pr, bool on)
{
	struct switchdev_notifier_fdb_info info = {};
	struct net_device *vif;

	if (pr->extlearn == on)
		return;
	rcu_read_lock();
	vif = dev_get_by_index_rcu(pr->net, pr->vif_ifindex);
	if (vif && vif->ieee80211_ptr && netif_is_bridge_port(vif)) {
		struct net_device *br = netdev_master_upper_dev_get_rcu(vif);
		u16 pvid = 0;

		/* a VLAN-filtering bridge keys its entries by VLAN: the client's is in
		 * its port's PVID, and a VID 0 entry would leave that one to age out
		 */
		if (br && br_vlan_enabled(br))
			br_vlan_get_pvid_rcu(vif, &pvid);
		info.addr = pr->src;
		info.vid = pvid;
		call_switchdev_notifiers(on ? SWITCHDEV_FDB_ADD_TO_BRIDGE :
					 SWITCHDEV_FDB_DEL_TO_BRIDGE, vif, &info.info, NULL);
	}
	rcu_read_unlock();
	pr->extlearn = on;
	/* Off deletes the entry without a switchdev event, so the client's downlink steer
	 * outlives it; ppe_l2p_age() frees clients the bridge no longer knows -- there, never
	 * here: freeing a client drops its pairs, and this runs while a pair is being freed.
	 */
}

/* Is another live pair keeping @pr's source alive? */
static bool ppe_l2p_src_shared(const struct ppe_l2_pair *pr)
{
	int i;

	for (i = 0; i < PPE_L2P_PAIRS; i++) {
		const struct ppe_l2_pair *o = &ppe_l2_pairs[i];

		if (o != pr && o->used && o->extlearn && o->net == pr->net &&
		    ether_addr_equal(o->src, pr->src))
			return true;
	}
	return false;
}

/* How long the bridge keeps an entry it learned itself: the source client's bridge. */
static unsigned long ppe_l2p_ageing(const struct ppe_l2_pair *pr)
{
	unsigned long t = 300 * HZ;
	struct net_device *vif, *br;

	rcu_read_lock();
	vif = dev_get_by_index_rcu(pr->net, pr->vif_ifindex);
	br = vif ? netdev_master_upper_dev_get_rcu(vif) : NULL;
	if (br && netif_is_bridge_master(br))
		t = clock_t_to_jiffies(br_get_ageing_time(br));
	rcu_read_unlock();
	return max(t, msecs_to_jiffies(PPE_L2P_IDLE_MS));
}

static void ppe_l2p_free(struct qca_ppe_priv *priv, struct ppe_l2_pair *pr)
{
	ppe_fp_disarm(&pr->fp);
	if (pr->extlearn && ppe_l2p_src_shared(pr))
		pr->extlearn = false;	/* another pair keeps the entry: hand it over silently */
	ppe_l2p_extlearn(pr, false);
	put_net(pr->net);
	memset(pr, 0, sizeof(*pr));
}

static void ppe_l2p_drop_src(struct qca_ppe_priv *priv, const struct net *net, const u8 *mac)
{
	int i;

	for (i = 0; i < PPE_L2P_PAIRS; i++) {
		struct ppe_l2_pair *pr = &ppe_l2_pairs[i];

		if (pr->used && pr->net == net && ether_addr_equal(pr->src, mac))
			ppe_l2p_free(priv, pr);
	}
}

/* Does @pr's egress VLAN still match its source's port? On a VLAN-filtering bridge a
 * WiFi port's PVID is the VLAN its clients' untagged frames are bridged in. Under rcu.
 */
static bool ppe_l2p_vlan_stale(const struct ppe_l2_pair *pr)
{
	struct net_device *vif = dev_get_by_index_rcu(pr->net, pr->vif_ifindex);
	struct net_device *br = vif ? netdev_master_upper_dev_get_rcu(vif) : NULL;
	u16 pvid;

	if (!vif || !br || !netif_is_bridge_master(br))
		return true;
	if (!br_vlan_enabled(br))
		return false;
	if (br_vlan_get_pvid_rcu(vif, &pvid) || !pvid)
		return true;
	/* a WiFi -> WiFi pair (port 0) carries no VLAN; any other must carry the PVID */
	return PPE_L2P_EG_PORT(pr->eg) && PPE_L2P_EG_VID(pr->eg) != pvid;
}

static void ppe_l2p_drop_mac(struct qca_ppe_priv *priv, const struct net *net, const u8 *mac)
{
	int i;

	for (i = 0; i < PPE_L2P_PAIRS; i++) {
		struct ppe_l2_pair *pr = &ppe_l2_pairs[i];

		if (pr->used && pr->net == net && ether_addr_equal(pr->dst, mac))
			ppe_l2p_free(priv, pr);
	}
}

/* The egress of a bridged frame from WiFi port @in to bridge port @out: the PPE port @out is
 * (or cascades to) and the VID the cascade forwards by. False when it is not ours, or @in
 * and @out are not ports of one bridge. Under rcu.
 */
static bool ppe_l2p_egress(struct qca_ppe_priv *priv, struct net_device *in,
			   struct net_device *out, const u8 *dst, u16 fvid, u32 *eg)
{
	struct net_device *br = netdev_master_upper_dev_get_rcu(in);
	u16 vid = 0;
	int port;

	if (!br || !netif_is_bridge_master(br) || netdev_master_upper_dev_get_rcu(out) != br)
		return false;
	/* ★ ONLY A FORWARD THE BRIDGE KNOWS (2026-10-28). A frame for a destination the bridge
	 * has no entry for is flooded, and the hook sees every copy: a pair armed from one sends
	 * all the flow's later frames out that one port. Silicon, WDS host -> 5 GHz client: the
	 * client's entry went with an expired pair, its next frame flooded, the pair took lan1,
	 * and the flow carried 0 bit/s for 20-50 s (until TCP's backoff let the pair go idle).
	 */
	if (ppe_br_fdb_port(br, dst) != out)
		return false;
	if (out->ieee80211_ptr) {
		/* WiFi -> WiFi: no directive, into the PPE at the CPU port, where the
		 * destination client's CPU-port rule queues it to its lane
		 */
		if (READ_ONCE(l2_ww) <= 0 || !ppe_l2_has_gw(dev_net(out), dst))
			return false;
		*eg = PPE_L2P_EG(0, 0);
		return true;
	}
	/* A VLAN-filtering bridge forwards in a bridge VLAN: the frame must reach the switch
	 * tagged with it (the CPU port is a tagged member of every bridge VLAN), as the
	 * PPE's routed egress already sends it. The bridge's egress policy may already have
	 * removed the tag by the time the hook sees the frame; a WiFi client's frame is
	 * then in its port's PVID. No VLAN known = stay in software.
	 */
	if (br_vlan_enabled(br) && !fvid)
		br_vlan_get_pvid_rcu(in, &fvid);
	if (br_vlan_enabled(br) && !fvid)
		return false;
	port = ppe_flow_port_by_cascade(priv, out, &vid, NULL, NULL, false);
	if (br_vlan_enabled(br))
		vid = fvid;
	if (port <= QCA_PPE_CPU_PORT || port > U8_MAX)
		return false;
	*eg = PPE_L2P_EG(port, vid & 0xfffu);
	return true;
}

static void ppe_l2p_work(struct work_struct *work)
{
	struct ppe_l2p_event *ev = container_of(work, struct ppe_l2p_event, work);
	struct qca_ppe_priv *priv = ev->priv;
	struct ppe_l2_pair *pr = NULL, *slot = NULL, *idle = NULL;
	struct net_device *in, *out;
	u32 eg = 0;
	bool ok;
	int i;

	mutex_lock(&priv->flow_lock);
	rcu_read_lock();
	in = dev_get_by_index_rcu(ev->net, ev->in_ifindex);
	out = dev_get_by_index_rcu(ev->net, ev->out_ifindex);
	ok = in && out && in->ieee80211_ptr && ppe_l2p_egress(priv, in, out, ev->dst, ev->vid, &eg);
	rcu_read_unlock();
	if (!ok) {
		ppe_l2p_refused++;
		goto out;
	}

	for (i = 0; i < PPE_L2P_PAIRS; i++) {
		struct ppe_l2_pair *e = &ppe_l2_pairs[i];

		if (!e->used) {
			if (!slot)
				slot = e;
			continue;
		}
		if (e->net == ev->net && ether_addr_equal(e->src, ev->src) &&
		    ether_addr_equal(e->dst, ev->dst)) {
			pr = e;
			break;
		}
		if (!e->fp.nf.armed && (!idle || time_before(e->active, idle->active)))
			idle = e;
	}
	if (!pr && !slot && idle) {
		/* full: the pair that has been out of the flow set longest makes room */
		ppe_l2p_free(priv, idle);
		slot = idle;
	}
	if (!pr) {
		if (!slot) {
			ppe_l2p_full++;
			goto out;
		}
		pr = slot;
		pr->used = true;
		pr->net = get_net(ev->net);
		ether_addr_copy(pr->src, ev->src);
		ether_addr_copy(pr->dst, ev->dst);
		ppe_l2p_armed_total++;
	}
	if (pr->eg != eg && pr->fp.nf.armed)
		ppe_fp_disarm(&pr->fp);	/* the wired host moved behind another port */
	if (pr->vif_ifindex != ev->in_ifindex) {
		ppe_l2p_extlearn(pr, false);	/* roamed: the bridge takes the entry over */
		pr->vif_ifindex = ev->in_ifindex;
	}
	pr->eg = eg;
	pr->active = jiffies;
	ppe_l2p_arm(priv, pr);
	if (pr->fp.nf.armed)
		ppe_l2p_extlearn(pr, true);
out:
	mutex_unlock(&priv->flow_lock);
	put_net(ev->net);
	kfree(ev);
}

/* Last on the bridge's forward chain: every unicast frame the bridge sends from a WiFi port
 * to a wired one. Asks for its pair at most once per second per pair (a frame of an armed
 * pair no longer comes here at all).
 */
static unsigned int ppe_l2p_br_forward(void *data, struct sk_buff *skb,
				       const struct nf_hook_state *state)
{
	struct qca_ppe_priv *priv = READ_ONCE(ppe_ft_priv);
	const struct ethhdr *eth = eth_hdr(skb);
	struct ppe_l2p_event *ev;
	unsigned long now = jiffies;
	u32 h;

	if (!priv || !READ_ONCE(l2_ul) || !ppe_l2_wq || !state->in || !state->out ||
	    !state->in->ieee80211_ptr ||
	    (state->out->ieee80211_ptr && READ_ONCE(l2_ww) <= 0) ||
	    !is_unicast_ether_addr(eth->h_dest))
		return NF_ACCEPT;

	h = jhash(eth->h_dest, 2 * ETH_ALEN, 0) % PPE_L2P_ASK_SLOTS;	/* dest + source, adjacent */
	if (time_before(now, READ_ONCE(ppe_l2p_asked[h]) + HZ))
		return NF_ACCEPT;
	WRITE_ONCE(ppe_l2p_asked[h], now);

	ev = kzalloc(sizeof(*ev), GFP_ATOMIC);
	if (!ev)
		return NF_ACCEPT;
	INIT_WORK(&ev->work, ppe_l2p_work);
	ev->priv = priv;
	ev->net = get_net(state->net);
	ether_addr_copy(ev->src, eth->h_source);
	ether_addr_copy(ev->dst, eth->h_dest);
	ev->in_ifindex = state->in->ifindex;
	ev->out_ifindex = state->out->ifindex;
	/* on a VLAN-filtering bridge the ingress check has put the frame's VLAN in the skb */
	ev->vid = skb_vlan_tag_present(skb) ? skb_vlan_tag_get_id(skb) : 0;
	queue_work(ppe_l2_wq, &ev->work);
	return NF_ACCEPT;
}

static const struct nf_hook_ops ppe_l2p_ops = {
	.hook = ppe_l2p_br_forward,
	.pf = NFPROTO_BRIDGE,
	.hooknum = NF_BR_FORWARD,
	.priority = NF_BR_PRI_LAST,
};

/* Ages pairs by the firmware's hit counters and re-arms the ones a new firmware session
 * (salt, geometry) or a full set left unarmed.
 */
static void ppe_l2p_age(struct work_struct *work)
{
	struct qca_ppe_priv *priv = READ_ONCE(ppe_ft_priv);
	int i;

	if (!priv)
		return;
	mutex_lock(&priv->flow_lock);
	for (i = 0; i < PPE_L2P_PAIRS; i++) {
		struct ppe_l2_pair *pr = &ppe_l2_pairs[i];
		u32 h;

		if (!pr->used)
			continue;
		if (ppe_fp_hits(&pr->fp, &h) && h != pr->hits) {
			pr->hits = h;
			pr->active = jiffies;
		}
		if (!READ_ONCE(l2_ul)) {
			ppe_l2p_expired++;
			ppe_l2p_free(priv, pr);
			continue;
		}
		if (time_after(jiffies, pr->active + msecs_to_jiffies(PPE_L2P_IDLE_MS))) {
			/* idle: out of the flow set now; the client's entry goes when the
			 * bridge would have aged it out
			 */
			if (pr->fp.nf.armed) {
				ppe_l2p_expired++;
				ppe_fp_disarm(&pr->fp);
			}
			if (!pr->extlearn ||
			    time_after(jiffies, pr->active + ppe_l2p_ageing(pr)))
				ppe_l2p_free(priv, pr);
			continue;
		}
		rcu_read_lock();
		h = ppe_l2p_vlan_stale(pr);
		rcu_read_unlock();
		if (h) {
			ppe_l2p_free(priv, pr);	/* re-armed from the next frame the bridge forwards */
			continue;
		}
		ppe_l2p_arm(priv, pr);		/* held -> nothing written; lost -> re-placed */
		if (pr->fp.nf.armed)
			ppe_l2p_extlearn(pr, true);
	}
	/* Clients the bridge forgot (an expired pair's externally learned entry is deleted
	 * without a switchdev event): their steer goes, which also drops the WiFi -> WiFi
	 * pairs to them. Their next frame reaches the bridge and re-steers them.
	 */
	for (i = 0; i < PPE_L2_CLIENTS; i++) {
		struct ppe_l2_client *c = &ppe_l2_clients[i];
		struct net_device *vif, *br;
		bool known = false;

		if (!c->ifindex)
			continue;
		rcu_read_lock();
		vif = dev_get_by_index_rcu(c->net, c->ifindex);
		br = vif ? netdev_master_upper_dev_get_rcu(vif) : NULL;
		if (br && netif_is_bridge_master(br))
			known = ppe_br_fdb_port(br, c->mac) != NULL;
		rcu_read_unlock();
		if (!known)
			ppe_l2_free(priv, c);
		else if (READ_ONCE(l2_dl) && ppe_dl_armed && ppe_l2_moved(priv, c))
			ppe_l2_install(priv, c);
	}
	/* Every armed L3 flow's hit counter too: the read marks the flow's Wi-Fi client active
	 * (nss-wifi), and this is the one place that reads it on a fixed cadence -- the
	 * flowtable asks for a flow's statistics only every 30-70 s, too rarely for a station's
	 * inactivity to follow its traffic.
	 */
	{
		struct ppe_flow_entry *entry;
		u32 h;

		list_for_each_entry(entry, &priv->flow_list, list)
			if (entry->fp.nf.armed)
				ppe_fp_hits(&entry->fp, &h);
	}
	mutex_unlock(&priv->flow_lock);
	schedule_delayed_work(&ppe_l2p_age_work, msecs_to_jiffies(PPE_L2P_PERIOD_MS));
}

static int ppe_l2p_stats_get(char *buf, const struct kernel_param *kp)
{
	int i, n = 0, armed = 0;

	for (i = 0; i < PPE_L2P_PAIRS; i++) {
		n += ppe_l2_pairs[i].used;
		armed += ppe_l2_pairs[i].used && ppe_l2_pairs[i].fp.nf.armed;
	}
	return sysfs_emit(buf, "pairs=%d armed=%d learned=%u expired=%u full=%u refused=%u hook=%d\n",
			  n, armed, ppe_l2p_armed_total, ppe_l2p_expired, ppe_l2p_full,
			  ppe_l2p_refused, ppe_l2p_hook_on);
}

static const struct kernel_param_ops ppe_l2p_stats_ops = {
	.get = ppe_l2p_stats_get,
};
module_param_cb(l2_ul_stats, &ppe_l2p_stats_ops, NULL, 0444);

/* every pair: source, destination, egress port/VID, armed, hit count, ms since its last sign
 * of life, whether it holds the source's fdb entry, the source's WiFi port */
static int ppe_l2p_list_get(char *buf, const struct kernel_param *kp)
{
	struct qca_ppe_priv *priv = READ_ONCE(ppe_ft_priv);
	int i, len = 0;

	if (!priv)
		return 0;
	mutex_lock(&priv->flow_lock);
	for (i = 0; i < PPE_L2P_PAIRS && len < PAGE_SIZE - 128; i++) {
		const struct ppe_l2_pair *pr = &ppe_l2_pairs[i];

		if (!pr->used)
			continue;
		len += sysfs_emit_at(buf, len, "%pM > %pM eg=%u/%u armed=%d hits=%u idle=%u ext=%d vif=%d\n",
				     pr->src, pr->dst, PPE_L2P_EG_PORT(pr->eg), PPE_L2P_EG_VID(pr->eg),
				     pr->fp.nf.armed, pr->hits,
				     jiffies_to_msecs(jiffies - pr->active), pr->extlearn,
				     pr->vif_ifindex);
	}
	mutex_unlock(&priv->flow_lock);
	return len;
}

static const struct kernel_param_ops ppe_l2p_list_ops = {
	.get = ppe_l2p_list_get,
};
module_param_cb(l2_pairs, &ppe_l2p_list_ops, NULL, 0400);

static int ppe_dl_arm(struct qca_ppe_priv *priv)
{
	int q, i, r, ret;
	u32 rb;

	lockdep_assert_held(&priv->flow_lock);
	lockdep_assert_held(&priv->vlan_lock);

	if (ppe_dl_armed)
		return 0;
	if (!ppe_dl_active()) {
		pr_warn("qca_ppe: wifi_dl: the NSS downlink lane is not reaping (GO/arm marker) - not steering\n");
		return -EAGAIN;
	}
	{
		const struct nss_wifi_ppe_ops *ops;

		rcu_read_lock();
		ops = rcu_dereference(ppe_nss_ops);
		ppe_dl_nrings = ops ? min_t(unsigned int, ops->dl_lanes(ppe_nss_priv),
					      PPE_DL_RINGS) : 0;
		rcu_read_unlock();
		if (!ppe_dl_nrings)
			return -EAGAIN;
	}

	for (q = 0; q < PPE_DL_GROUP; q++)
		for (i = 0; i < 4; i++)
			regmap_read(priv->regmap,
				    PPE_QM_AC_UNI_W0(PPE_DL_QID + q) + i * 4,
				    &ppe_dl_ac_saved[q][i]);

	for (q = 0; q < PPE_DL_GROUP; q++) {
		u32 w[4];

		memcpy(w, ppe_dl_ac_saved[q], sizeof(w));
		/* Without FORCE the limit is advisory (see PPE_AC_FORCE_AC_EN). */
		w[0] |= PPE_AC_EN | PPE_AC_FORCE_AC_EN;
		if (q < ppe_dl_nrings) {
			w[0] &= ~(PPE_AC_SHARED_DYNAMIC | PPE_AC_SHARED_CEILING);
			w[0] |= FIELD_PREP(PPE_AC_SHARED_CEILING, PPE_DL_QDEPTH);
			w[1] = 0;
			w[2] = 0;
			w[3] = FIELD_PREP(PPE_AC_GRN_RESUME_OFF,
					  PPE_DL_QDEPTH / 4);
		}
		/* the entry takes effect on its last word */
		for (i = 0; i < 4; i++)
			regmap_write(priv->regmap,
				     PPE_QM_AC_UNI_W0(PPE_DL_QID + q) + i * 4,
				     w[i]);
	}
	/* A write that silently did not take is the failure that cost 6.12 its
	 * downlink ceiling for two weeks; read it back.
	 */
	for (r = 0; r < ppe_dl_nrings; r++) {
		regmap_read(priv->regmap, PPE_QM_AC_UNI_W0(PPE_DL_QID + r), &rb);
		if (FIELD_GET(PPE_AC_SHARED_CEILING, rb) != PPE_DL_QDEPTH ||
		    (rb & PPE_AC_SHARED_DYNAMIC)) {
			pr_err("qca_ppe: wifi_dl: q%d tail-drop did not take (W0 %#x) - not steering\n",
			       PPE_DL_QID + r, rb);
			ret = -EIO;
			goto err_ac;
		}
	}

	/* Each ring backpressures the one queue steered into it. The map
	 * latches on its last word, so every ring is written whole.
	 */
	for (r = 0; r < ppe_dl_nrings; r++) {
		u32 qid = PPE_DL_QID + r;

		for (i = 0; i < PPE_DL_RING_Q_WORDS; i++)
			regmap_read(priv->regmap,
				    PPE_TM_RING_Q_MAP(PPE_DL_RING + r) + i * 4,
				    &ppe_dl_rqmap_saved[r][i]);
		for (i = 0; i < PPE_DL_RING_Q_WORDS; i++)
			regmap_write(priv->regmap,
				     PPE_TM_RING_Q_MAP(PPE_DL_RING + r) + i * 4,
				     i == qid / 32 ? BIT(qid % 32) : 0);
	}

	/* The first ring is the steer; each further one is a lane nss-peek
	 * may not have staged (one worker stages one), and qca_edma refuses a
	 * ring the NSS does not hold, so stop at the first it refuses.
	 */
	for (r = 0; r < ppe_dl_nrings; r++) {
		ret = qca_edma_nss_steer(PPE_DL_QID + r, PPE_DL_RING + r);
		if (!ret)
			continue;
		if (!r) {
			pr_err("qca_ppe: wifi_dl: qca_edma would not steer q%d to ring %d (%d) - is the lane staged?\n",
			       PPE_DL_QID, PPE_DL_RING, ret);
			goto err_rqmap;
		}
		for (q = r; q < ppe_dl_nrings; q++)
			for (i = 0; i < PPE_DL_RING_Q_WORDS; i++)
				regmap_write(priv->regmap,
					     PPE_TM_RING_Q_MAP(PPE_DL_RING + q) + i * 4,
					     ppe_dl_rqmap_saved[q][i]);
		break;
	}
	ppe_dl_rings = r;

	ppe_dl_armed = true;
	ppe_l2_sync(priv, true);
	pr_info("qca_ppe: wifi_dl armed: WiFi-egress flows -> CPU port q%d.. -> EDMA ring %d.. (%u of %u ring(s), tail-drop %d)\n",
		PPE_DL_QID, PPE_DL_RING, ppe_dl_rings, ppe_dl_nrings,
		PPE_DL_QDEPTH);
	return 0;

err_rqmap:
	for (r = 0; r < ppe_dl_nrings; r++)
		for (i = 0; i < PPE_DL_RING_Q_WORDS; i++)
			regmap_write(priv->regmap,
				     PPE_TM_RING_Q_MAP(PPE_DL_RING + r) + i * 4,
				     ppe_dl_rqmap_saved[r][i]);
err_ac:
	for (q = 0; q < PPE_DL_GROUP; q++)
		for (i = 0; i < 4; i++)
			regmap_write(priv->regmap,
				     PPE_QM_AC_UNI_W0(PPE_DL_QID + q) + i * 4,
				     ppe_dl_ac_saved[q][i]);
	return ret;
}

/* In the reverse order: stop delivering to the ring, take the steered flows
 * out of the hardware - the flowtable carries them in software from there -
 * and then give the queue and the ring back their defaults.
 */
static void ppe_dl_disarm(struct qca_ppe_priv *priv, const char *why)
{
	struct ppe_flow_entry *entry, *tmp;
	int q, i, r, n = 0;

	lockdep_assert_held(&priv->flow_lock);
	lockdep_assert_held(&priv->vlan_lock);

	if (!ppe_dl_armed)
		return;

	for (r = 0; r < ppe_dl_rings; r++)
		qca_edma_nss_unsteer(PPE_DL_QID + r);
	ppe_dl_armed = false;
	ppe_l2_sync(priv, false);

	list_for_each_entry_safe(entry, tmp, &priv->flow_list, list) {
		if (entry->dl_client < 0)
			continue;
		ppe_flow_drop(priv, entry);
		n++;
	}

	for (r = 0; r < ppe_dl_rings; r++)
		for (i = 0; i < PPE_DL_RING_Q_WORDS; i++)
			regmap_write(priv->regmap,
				     PPE_TM_RING_Q_MAP(PPE_DL_RING + r) + i * 4,
				     ppe_dl_rqmap_saved[r][i]);
	for (q = 0; q < PPE_DL_GROUP; q++)
		for (i = 0; i < 4; i++)
			regmap_write(priv->regmap,
				     PPE_QM_AC_UNI_W0(PPE_DL_QID + q) + i * 4,
				     ppe_dl_ac_saved[q][i]);
	ppe_dl_rings = 0;

	pr_info("qca_ppe: wifi_dl disarmed (%s): %d steered flows back to software\n",
		why, n);
}

#define PPE_DL_WATCH_MS		1000
#define PPE_DL_WATCH_MISSES	3
#define PPE_DL_WATCH_HITS	3	/* active samples in a row before an automatic re-arm */
#define PPE_DL_REARM_BACKOFF	30	/* samples to wait after a re-arm that failed */
static void ppe_dl_watch_fn(struct work_struct *w);
static DECLARE_DELAYED_WORK(ppe_dl_watch, ppe_dl_watch_fn);
static int ppe_dl_watch_missed;
static int ppe_dl_watch_hits;
/* The steer is wanted: set when an NSS Wi-Fi provider registers (or by wifi_dl=1) and kept
 * until the user's wifi_dl=0 (or the lane watchdog's fallback, which writes it). Only this
 * keeps the watch running: the watch's own disarm leaves it set, so the steer comes back by
 * itself when the lanes reap again. Written under flow_lock.
 */
static bool ppe_dl_want;
static bool ppe_dl_user_off;	/* wifi_dl=0 was written: a provider registering does not re-want it */

/* The interlock is not only an install-time test: 6.12 consulted it only
 * there, so a lane that stopped after the steer went in kept receiving (in
 * silicon, into a ring nobody reaped) for as long as the uplink kept the flows
 * alive.
 *
 * One inactive sample is not a stopped lane: ath11k's auto-quiesce hands the
 * datapath back to native for every STA handshake on any radio (MBF_GO clear
 * for ~0.1-0.2 s) and re-grants it, and the lane then drains what the PPE
 * queued meanwhile. Disarming on that sample turned the steer off for every
 * client at the first (re)association. Only consecutive misses disarm.
 */
/*
 * B18: a GO clear longer than the misses (wifi reload, CSA/radar, a recovery) used to
 * disarm for good -- the boot service arms once -- leaving every downlink on the host
 * until a reboot. The watch now keeps sampling after its own disarm and re-arms once the
 * lane has been reaping for PPE_DL_WATCH_HITS samples in a row.
 */
/* nss-wifi registered: the watch arms the steer once its lanes have been reaping for a few
 * samples (they do once the radios are granted), with no userspace write
 */
static void ppe_dl_provider_up(void)
{
	struct qca_ppe_priv *priv = READ_ONCE(ppe_ft_priv);

	if (!priv || READ_ONCE(ppe_dl_user_off))
		return;
	mutex_lock(&priv->flow_lock);
	WRITE_ONCE(ppe_dl_want, true);
	mutex_unlock(&priv->flow_lock);
	mod_delayed_work(system_wq, &ppe_dl_watch, msecs_to_jiffies(PPE_DL_WATCH_MS));
}

static void ppe_dl_watch_fn(struct work_struct *w)
{
	struct qca_ppe_priv *priv = READ_ONCE(ppe_ft_priv);
	bool active;
	int ret;

	if (!priv || !READ_ONCE(ppe_dl_want))
		return;

	active = ppe_dl_active();
	if (READ_ONCE(ppe_dl_armed)) {
		ppe_dl_watch_hits = 0;
		if (active) {
			ppe_dl_watch_missed = 0;
		} else if (++ppe_dl_watch_missed >= PPE_DL_WATCH_MISSES) {
			ppe_dl_watch_missed = 0;
			mutex_lock(&priv->flow_lock);
			mutex_lock(&priv->vlan_lock);
			if (ppe_dl_want && ppe_dl_armed) {
				ppe_dl_disarm(priv, "the NSS downlink lane stopped reaping");
				wifi_dl = false;
				pr_warn_ratelimited("qca_ppe: wifi_dl: steer down while the lane is not reaping; re-arming when it is back\n");
			}
			mutex_unlock(&priv->vlan_lock);
			mutex_unlock(&priv->flow_lock);
		}
	} else if (!active) {
		if (ppe_dl_watch_hits > 0)
			ppe_dl_watch_hits = 0;
		else if (ppe_dl_watch_hits < 0)
			ppe_dl_watch_hits++;	/* backing off after a failed re-arm */
	} else if (++ppe_dl_watch_hits >= PPE_DL_WATCH_HITS) {
		ppe_dl_watch_hits = 0;
		ppe_dl_watch_missed = 0;
		mutex_lock(&priv->flow_lock);
		mutex_lock(&priv->vlan_lock);
		ret = 1;	/* nothing to do: the user re-armed or disarmed meanwhile */
		if (ppe_dl_want && !ppe_dl_armed) {
			ret = ppe_dl_arm(priv);
			wifi_dl = ppe_dl_armed;
		}
		mutex_unlock(&priv->vlan_lock);
		mutex_unlock(&priv->flow_lock);
		if (ret < 0) {
			ppe_dl_watch_hits = -PPE_DL_REARM_BACKOFF;
			pr_warn_ratelimited("qca_ppe: wifi_dl: automatic re-arm failed (%d), retrying in %d s\n",
					    ret, PPE_DL_REARM_BACKOFF * PPE_DL_WATCH_MS / 1000);
		} else if (!ret) {
			pr_info_ratelimited("qca_ppe: wifi_dl: the lane is reaping again - steer re-armed\n");
		}
	}
	schedule_delayed_work(&ppe_dl_watch, msecs_to_jiffies(PPE_DL_WATCH_MS));
}

static int ppe_wifi_dl_set(const char *val, const struct kernel_param *kp)
{
	struct qca_ppe_priv *priv = READ_ONCE(ppe_ft_priv);
	bool on;
	int ret;

	ret = kstrtobool(val, &on);
	if (ret)
		return ret;
	if (!priv)
		return -ENODEV;

	mutex_lock(&priv->flow_lock);
	mutex_lock(&priv->vlan_lock);
	ppe_dl_watch_missed = 0;
	ppe_dl_watch_hits = 0;
	if (on) {
		WRITE_ONCE(ppe_dl_user_off, false);
		ret = ppe_dl_arm(priv);
		/* a lane momentarily not reaping (a quiesce at the moment of the write)
		 * still refuses the write, but the watch arms it when the lane is back
		 */
		WRITE_ONCE(ppe_dl_want, !ret || ret == -EAGAIN);
	} else {
		WRITE_ONCE(ppe_dl_user_off, true);
		WRITE_ONCE(ppe_dl_want, false);	/* the user's off: nothing re-arms it */
		ppe_dl_disarm(priv, "wifi_dl=0");
		ret = 0;
	}
	wifi_dl = ppe_dl_armed;
	mutex_unlock(&priv->vlan_lock);
	mutex_unlock(&priv->flow_lock);

	if (on && READ_ONCE(ppe_dl_want))
		schedule_delayed_work(&ppe_dl_watch,
				      msecs_to_jiffies(PPE_DL_WATCH_MS));
	return ret;
}

static const struct kernel_param_ops ppe_wifi_dl_ops = {
	.set = ppe_wifi_dl_set,
	.get = param_get_bool,
};
module_param_cb(wifi_dl, &ppe_wifi_dl_ops, &wifi_dl, 0644);

/* The provider takes its lanes down (its lane watchdog's fallback, its NSS core stopping, an
 * unload): the downlink steer goes off at once rather than after the watch's three missed
 * samples -- a stalled lane holds a PPE buffer for every frame steered to it, and the pool
 * draining takes the wired side down with it. Unlike the user's wifi_dl=0 this does not latch:
 * the next provider to register wants the steer again.
 */
void qca_ppe_nss_dl_off(const char *why)
{
	struct qca_ppe_priv *priv = READ_ONCE(ppe_ft_priv);

	if (!priv)
		return;
	mutex_lock(&priv->flow_lock);
	mutex_lock(&priv->vlan_lock);
	WRITE_ONCE(ppe_dl_want, false);
	ppe_dl_disarm(priv, why ? why : "provider off");
	wifi_dl = ppe_dl_armed;
	mutex_unlock(&priv->vlan_lock);
	mutex_unlock(&priv->flow_lock);
	pr_warn("qca_ppe: downlink steer off: %s\n", why ? why : "requested");
}
EXPORT_SYMBOL_GPL(qca_ppe_nss_dl_off);

MODULE_PARM_DESC(wifi_dl, "steer WAN->WiFi flows to the NSS downlink lanes: armed by itself while nss-wifi's lanes are reaping (re-armed when they come back); 0 disarms for good, 1 wants it again. Reads back whether the steer is armed now");

static int ppe_wifi_ft_cb(struct net_device *dev, struct flow_block_offload *f)
{
	struct qca_ppe_priv *priv = READ_ONCE(ppe_ft_priv);

	/* Only while the offload is meant to take WiFi flows: without the
	 * firmware injecting them, an entry for traffic the hardware never sees
	 * is dead weight.
	 */
	if (!priv || !ppe_wifi_flows_on())
		return -EOPNOTSUPP;

	return ppe_setup_ft_block(priv, f);
}

/* Install or remove our handler in ath11k, if it is loaded. The reference
 * symbol_get() takes is held only across the call: afterwards ath11k keeps a
 * pointer into this built-in driver, which never goes away, and nothing here
 * keeps one into ath11k. Holding it for good (as this used to) left ath11k
 * unloadable for the life of the kernel, and a boot without ath11k polled for
 * it every two seconds forever.
 */
static bool ppe_ath11k_ft_set(ath11k_wifi_ft_cb_t cb)
{
	typeof(&ath11k_wifi_ft_setup_cb_register) reg;

	reg = symbol_get(ath11k_wifi_ft_setup_cb_register);
	if (!reg)
		return false;
	reg(cb);
	symbol_put(ath11k_wifi_ft_setup_cb_register);
	return true;
}

/* ath11k normally loads after the switch has probed, and may be reloaded; bind
 * each time it goes live. Its handler pointer dies with it, so there is
 * nothing to do when it goes away.
 */
static int ppe_ath11k_module_event(struct notifier_block *nb,
				   unsigned long state, void *data)
{
	struct module *mod = data;

	if (state == MODULE_STATE_LIVE && !strcmp(mod->name, "ath11k") &&
	    ppe_ath11k_ft_set(ppe_wifi_ft_cb))
		pr_info("qca_ppe: ath11k wifi-ft hook bound - WiFi flows can reach the PPE\n");

	return NOTIFY_DONE;
}

static struct notifier_block ppe_ath11k_module_nb = {
	.notifier_call = ppe_ath11k_module_event,
};

int ppe_flow_offload_init(struct qca_ppe_priv *priv)
{
	struct device *dev = priv->ds.dev;
	int ret;

	priv->eg_l3_if = devm_kcalloc(dev, PPE_EG_L3_IF_ENTRIES,
				      sizeof(*priv->eg_l3_if), GFP_KERNEL);
	priv->pub_ip = devm_kcalloc(dev, PPE_PUB_IP_ENTRIES,
				    sizeof(*priv->pub_ip), GFP_KERNEL);
	priv->nexthop = devm_kcalloc(dev, priv->data->num_nexthop_entries,
				     sizeof(*priv->nexthop), GFP_KERNEL);
	priv->host_ref = devm_kcalloc(dev, priv->data->num_host_entries,
				      sizeof(*priv->host_ref), GFP_KERNEL);
	priv->my_mac = devm_kcalloc(dev, PPE_MY_MAC_ENTRIES,
				    sizeof(*priv->my_mac), GFP_KERNEL);
	priv->flow_slot = devm_kcalloc(dev, priv->data->num_flow_entries,
				       sizeof(*priv->flow_slot), GFP_KERNEL);
	priv->ul_port = PPE_UL_UNKNOWN;
	seqlock_init(&priv->ul_seq);
	if (!priv->eg_l3_if || !priv->pub_ip || !priv->nexthop ||
	    !priv->host_ref || !priv->my_mac || !priv->flow_slot)
		return -ENOMEM;

	INIT_LIST_HEAD(&priv->flow_list);

	ret = ppe_shaper_md_alloc(priv);
	if (ret)
		return ret;

	ret = rhashtable_init(&priv->flow_table, &ppe_flow_ht_params);
	if (ret) {
		ppe_shaper_md_free(priv);
		return ret;
	}

	priv->netdev_nb.notifier_call = ppe_flow_netdev_event;
	ret = register_netdevice_notifier(&priv->netdev_nb);
	if (ret) {
		rhashtable_destroy(&priv->flow_table);
		ppe_shaper_md_free(priv);
		return ret;
	}

	INIT_DELAYED_WORK(&priv->sparse_work, ppe_sparse_work);
	schedule_delayed_work(&priv->sparse_work,
			      msecs_to_jiffies(PPE_SPARSE_PERIOD_MS));

	/* Last, once nothing below can fail: a failed init is not followed by
	 * ppe_flow_offload_exit(), and a handler left in ath11k would reach a
	 * freed priv. Notifier before the direct attempt, so an ath11k going
	 * live in between is not missed; binding twice is harmless.
	 */
	WRITE_ONCE(ppe_ft_priv, priv);
	ppe_l2_wq = alloc_ordered_workqueue("qca_ppe_l2", 0);
	if (ppe_l2_wq && register_switchdev_notifier(&ppe_l2_switchdev_nb)) {
		destroy_workqueue(ppe_l2_wq);
		ppe_l2_wq = NULL;
	}
	if (ppe_l2_wq) {
		INIT_DELAYED_WORK(&ppe_l2p_age_work, ppe_l2p_age);
		ppe_l2p_hook_on = !nf_register_net_hook(&init_net, &ppe_l2p_ops);
		schedule_delayed_work(&ppe_l2p_age_work, msecs_to_jiffies(PPE_L2P_PERIOD_MS));
	}
	register_module_notifier(&ppe_ath11k_module_nb);
	if (ppe_ath11k_ft_set(ppe_wifi_ft_cb))
		pr_info("qca_ppe: ath11k wifi-ft hook bound - WiFi flows can reach the PPE\n");

	return 0;
}

void ppe_flow_offload_exit(struct qca_ppe_priv *priv)
{
	int i;

	unregister_module_notifier(&ppe_ath11k_module_nb);
	ppe_ath11k_ft_set(NULL);	/* ath11k drains in-flight callers */

	mutex_lock(&priv->flow_lock);
	mutex_lock(&priv->vlan_lock);
	WRITE_ONCE(ppe_dl_want, false);	/* before the disarm: the watch must not re-arm behind it */
	ppe_dl_disarm(priv, "driver exit");
	mutex_unlock(&priv->vlan_lock);
	mutex_unlock(&priv->flow_lock);
	cancel_delayed_work_sync(&ppe_dl_watch);
	if (ppe_l2_wq) {
		if (ppe_l2p_hook_on)
			nf_unregister_net_hook(&init_net, &ppe_l2p_ops);
		ppe_l2p_hook_on = false;
		cancel_delayed_work_sync(&ppe_l2p_age_work);
		unregister_switchdev_notifier(&ppe_l2_switchdev_nb);
		destroy_workqueue(ppe_l2_wq);	/* drains the queued events */
		ppe_l2_wq = NULL;
	}
	mutex_lock(&priv->flow_lock);
	for (i = 0; i < PPE_L2_CLIENTS; i++)
		if (ppe_l2_clients[i].ifindex)
			ppe_l2_free(priv, &ppe_l2_clients[i]);
	for (i = 0; i < PPE_L2P_PAIRS; i++)
		if (ppe_l2_pairs[i].used)
			ppe_l2p_free(priv, &ppe_l2_pairs[i]);
	mutex_unlock(&priv->flow_lock);
	WRITE_ONCE(ppe_ft_priv, NULL);

	unregister_netdevice_notifier(&priv->netdev_nb);
	cancel_delayed_work_sync(&priv->sparse_work);
	/* The entries' callbacks are code of this module. */
	rcu_barrier();

	rhashtable_destroy(&priv->flow_table);

	for (i = 0; i < ARRAY_SIZE(priv->shaper_dev); i++) {
		struct net_device *dev = priv->shaper_dev[i];

		/* the conduit's completion looks it up (ppe_shaper_tx_wake()) */
		WRITE_ONCE(priv->shaper_dev[i], NULL);
		if (dev)
			unregister_netdev(dev);
	}

	ppe_shaper_md_free(priv);
}
