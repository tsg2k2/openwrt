/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef NSS_TABLES_H
#define NSS_TABLES_H

#include <linux/if_ether.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/soc/qcom/nss_abi.h>

struct nss_wifi;
struct nss_peer_tbl;

/*
 * 4-address (WDS) stations: ath11k publishes each one's TX context as a vdev of its own
 * (ATH11K_NSS_VDEV_TYPE_WDS), named by the station's AP_VLAN; the hosts the bridge learns on that
 * AP_VLAN are added to the device's peer table after ath11k's peers, mapped to that context.
 */
#define NSS_WDS_CTX	NSS_VDEV_MAX		/* contexts per device: the TDEV table's size */
#define NSS_WDS_HOSTS	64u			/* hosts behind all stations */

struct nss_wds_ctx {
	int ifindex;			/* the station's AP_VLAN; 0 = free */
	u8 key;				/* its TDEV vdev_id */
	u8 pdev;
};

struct nss_wds_host {
	u8 mac[ETH_ALEN];
	int ifindex;			/* the AP_VLAN the bridge learned it on; 0 = free */
	s8 slot;			/* the device whose peer table holds it now; -1 = none */
};

/* the tables ath11k's device events are written into */
struct nss_tables {
	u32 tbl_base;

	/* mapped once: peers are written under ath11k's peer lock, where memremap cannot run */
	struct nss_peer_tbl *peer_tbl[NSS_HANDOFF_DEVS];
	u32 peer_n[NSS_HANDOFF_DEVS];

	/* the buffer table, uncached: written per buffer from ath11k's RX paths */
	void __iomem *buftab;

	/* the TDEV seqlock's writer lock: two vdevs of one device coming up together must not
	 * interleave their gen increments (an odd gen left behind fails every resolve)
	 */
	struct mutex tdev_lock;

	/* the peer tables' writers: ath11k's republish (peers_begin..peers_end, peer_busy set)
	 * and the WDS hosts' tail after it; the WDS state below
	 */
	spinlock_t peer_lock;
	bool peer_busy[NSS_HANDOFF_DEVS];
	struct nss_wds_ctx wds[NSS_HANDOFF_DEVS][NSS_WDS_CTX];
	struct nss_wds_host wds_host[NSS_WDS_HOSTS];
	struct notifier_block fdb_nb;	/* the bridge's fdb, for the hosts behind stations */
};

struct seq_file;

void nss_tables_setup(struct nss_wifi *nw);
int nss_tables_init(struct nss_wifi *nw, phys_addr_t base);
void nss_tables_exit_maps(struct nss_wifi *nw);
void nss_tables_exit(struct nss_wifi *nw);
void nss_tables_publish_rings(struct nss_wifi *nw);
bool nss_tables_rx_buf_fix(struct nss_wifi *nw, int slot, int mac, u32 buf_id, u32 paddr);
bool nss_tables_wds_reachable(struct nss_wifi *nw, int slot, int ifindex, const u8 *mac);
void nss_tables_wds_show(struct nss_wifi *nw, struct seq_file *m);
void nss_tables_buftab_show(struct nss_wifi *nw, struct seq_file *m);

/* nss_wifi.c */
struct device_node;
bool nss_wifi_serves(void *priv, const struct device_node *np);

#endif
