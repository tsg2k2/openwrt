/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef NSS_STOP_H
#define NSS_STOP_H

#include <linux/types.h>

struct nss_wifi;

bool nss_stop_manifest(struct nss_wifi *nw);
void nss_stop_reclaim(struct nss_wifi *nw);

#endif
