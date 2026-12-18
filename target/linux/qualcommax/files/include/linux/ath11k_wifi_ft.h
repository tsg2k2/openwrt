/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The one definition of the hook through which ath11k hands a WiFi vif's
 * TC_SETUP_FT flow block to the PPE driver.
 *
 * The two sides live in different trees (ath11k in backports, qca_ppe in the
 * target kernel) and are bound at runtime by symbol_get(), so nothing at link
 * time compares the signatures. Both include this header: ath11k's definition
 * is then checked against the prototype here, and qca_ppe's symbol_get() -
 * typed by typeof(&ath11k_wifi_ft_setup_cb_register) - calls through it. A
 * change on either side is a compile error instead of a wild call.
 */
#ifndef _LINUX_ATH11K_WIFI_FT_H
#define _LINUX_ATH11K_WIFI_FT_H

struct net_device;
struct flow_block_offload;

typedef int (*ath11k_wifi_ft_cb_t)(struct net_device *dev,
				   struct flow_block_offload *f);

/* Install @cb as the vif flow-block handler, or remove it with NULL. Removal
 * waits for in-flight callers, so the handler's text may be freed after it.
 * ath11k keeps the pointer until it is replaced or ath11k itself unloads.
 */
int ath11k_wifi_ft_setup_cb_register(ath11k_wifi_ft_cb_t cb);

#endif /* _LINUX_ATH11K_WIFI_FT_H */
