/* SPDX-License-Identifier: GPL-2.0-only OR BSD-3-Clause-Clear */
/*
 * nss_wifi_ppe.h - what the PPE driver (qca_ppe) asks of the NSS Wi-Fi service (nss-wifi).
 *
 * Under the offload the firmware reaps a WiFi client's uplink frame and injects it into the PPE
 * only when the flow is armed in its flow set; everything else it hands to the host. qca_ppe
 * decides WHEN a flow may be armed -- only once the PPE entry that catches the injected frame is
 * installed. nss-wifi owns WHAT arming means to the firmware: the table's address and geometry,
 * the session salt, the words, the hash, the 4-way set and the write order. So qca_ppe holds no
 * NSS address and no copy of the firmware contract.
 *
 * nss-wifi registers these ops with qca_ppe (qca_ppe_nss_register()) once
 * it is probed, and unregisters before its core stops. Every op may be called from process
 * context under qca_ppe's flow lock or inside rcu_read_lock(); none sleeps. With no ops
 * registered qca_ppe arms nothing and steers nothing.
 */
#ifndef NSS_WIFI_PPE_H
#define NSS_WIFI_PPE_H

#include <linux/if_ether.h>
#include <linux/in6.h>
#include <linux/types.h>

/* A flow's place in the flow set, kept by the caller per flow and handed back on every call.
 * Only `armed` is the caller's to read. */
struct nss_wifi_fp {
	u32 w[4];		/* the words this flow wrote */
	u32 slot;		/* the way it holds (the hashed slot or another way of its set) */
	u32 salt;		/* the firmware session the words were written in */
	u32 hits_seen;		/* the hit count at the last fp_hits */
	u8 mac[ETH_ALEN];	/* the client whose frames the flow carries */
	bool armed;
};

/* An uplink flow as the firmware sees it on the frame it reaps: pre-NAT, host order. */
struct nss_wifi_fp_tuple {
	bool v6;
	union {
		__be32 v4;
		struct in6_addr v6;
	} src, dst;
	__be16 sport, dport;
	u8 proto;
	u8 mac[ETH_ALEN];	/* the client's */
};

enum nss_wifi_fp_res {
	NSS_WIFI_FP_OFF,	/* no flow set to arm in (no firmware, or its fast path is off) */
	NSS_WIFI_FP_HELD,	/* a way already holds its current words: nothing written */
	NSS_WIFI_FP_ARMED,	/* written into its hashed slot */
	NSS_WIFI_FP_PARTNER,	/* written into another way of its set */
	NSS_WIFI_FP_FULL,	/* every way of its set is held by another flow: not armed */
};

struct nss_wifi_ppe_ops {
	/* every op gets the priv nss-wifi registered with */
	/* a downlink lane is armed and the radios are granted: the steer may feed it */
	bool (*dl_active)(void *priv);
	/* the lanes staged: lane n is EDMA ring 4 + n, fed by PPE queue 12 + n (the CPU port's
	 * scheduled queues above the host's three RSS bands). Pinned in three places that move
	 * together: qca_ppe's PPE_DL_RING / PPE_DL_QID (the steer), nss-wifi's lane staging
	 * (the ring it reserves with qca_edma) and the firmware's lane.h (LANE_RINGID) */
	unsigned int (*dl_lanes)(void *priv);
	/* the lane that transmits for client @mac of the AP with this ifindex (every AP of a radio
	 * shares the radio's lane), or -1 when none does; for a 4-address station's AP_VLAN, only
	 * once the firmware can address @mac, a host behind the station */
	int (*dl_lane)(void *priv, int ifindex, const u8 *mac);
	/* arm (or re-arm, after a new firmware session) an uplink flow */
	enum nss_wifi_fp_res (*fp_arm)(void *priv, struct nss_wifi_fp *fp, const struct nss_wifi_fp_tuple *t);
	/* arm a bridged pair: frames from client @src to @dst leave by PPE @port (0: back in at the
	 * CPU port, for a WiFi destination) tagged @vid (0: untagged) */
	enum nss_wifi_fp_res (*fp_arm_l2)(void *priv, struct nss_wifi_fp *fp, const u8 *src, const u8 *dst,
					  u8 port, u16 vid);
	/* clear the flow's slot if it still holds its words */
	void (*fp_disarm)(void *priv, struct nss_wifi_fp *fp);
	/* the firmware's hit counter of the flow's slot; false when there is none to read. A count
	 * that moved since the last read marks the flow's client active (its frames never reach
	 * mac80211), so the stats poll reads it for every armed flow.
	 */
	bool (*fp_hits)(void *priv, struct nss_wifi_fp *fp, u32 *hits);
};

int qca_ppe_nss_register(const struct nss_wifi_ppe_ops *ops, void *priv);
void qca_ppe_nss_unregister(const struct nss_wifi_ppe_ops *ops);
void qca_ppe_nss_dl_off(const char *why);	/* the lane watchdog's fallback */
void qca_ppe_nss_remap(void);	/* dl_lane may answer clients it refused: ask again */

#endif
