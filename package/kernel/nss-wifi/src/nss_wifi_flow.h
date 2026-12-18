/* SPDX-License-Identifier: GPL-2.0-only */
/* the uplink flow set and the downlink-active test, handed to qca_ppe */
#ifndef NSS_WIFI_FLOW_H
#define NSS_WIFI_FLOW_H

#include <linux/types.h>

struct nss_wifi;

/* the uplink flow-set window */
struct nss_flow {
	void __iomem *fp_win;
	u32 fp_base;		/* the NSS region's base (the DT's) */
	u32 hits_reads, hits_moved, hits_stamped;	/* fp_hits: calls, counts that moved, stations stamped */
};

int nss_wifi_flow_start(struct nss_wifi *nw, phys_addr_t base);
void nss_wifi_flow_stop(struct nss_wifi *nw);

/* nss_wifi.c: the lanes, for the downlink steer */
unsigned int nss_wifi_lanes_up(struct nss_wifi *nw);
int nss_wifi_lane_of(struct nss_wifi *nw, int slot, u32 pdev);

#endif
