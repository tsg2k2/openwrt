/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef NSS_OWN_H
#define NSS_OWN_H

#include <linux/atomic.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct nss_wifi;

/* the liveness fallback's window: nss_pass AND dl_reaped frozen this long = the firmware is dead */
#define NSS_OWN_FREEZE_MS	4000

/* who reaps the rings: the ownership state machine */
struct nss_own {
	void __iomem *mb;		/* the core's mailbox (nss-wifi's mapping) */
	void __iomem *relay;		/* the per-device relay slots, uncached */
	atomic_t own_state;
	atomic_t f12_phase;		/* the liveness fallback's phase, for the REO NAPI */
	bool own_ticking;
	bool tx_staged;			/* the reserved TCL rings drained: settled once per grant */
	bool relay_seeded;		/* the relay TP words hold a position (own_grant wrote one) */
	bool stall_seen;		/* the double-own warning, once per grant */
	struct delayed_work own_tick;

	bool own_revoked;		/* the offload is revoked until the next arm */
	bool f12_dead;
	u32 f12_fastpath;		/* FASTPATH_EN saved at the engage, for the re-grant */
	bool f12_resync;
	u32 nss_own_f12_alarms;

	/* own_fw_alive(): the liveness verdict's memory (the tick's alone) */
	u32 alive_last_pass, alive_last_dl, alive_stall, alive_falls;
	unsigned long alive_frozen_j, alive_dead_j;
};

int nss_own_init(struct nss_wifi *nw, void __iomem *mailbox, phys_addr_t base);
void nss_own_exit(struct nss_wifi *nw);
void nss_own_halt(struct nss_wifi *nw);
void nss_own_start(struct nss_wifi *nw);
bool nss_own_revoke(struct nss_wifi *nw, const char *why);
void nss_own_quiesce(struct nss_wifi *nw);
int nss_own_rx_owned(void *priv, int slot, int ring);
void nss_own_device_teardown(void *priv, int slot);
void nss_own_device_down(struct nss_wifi *nw, int slot);
void nss_own_setup(struct nss_wifi *nw);

/* nss_tables.c */
void nss_tables_reset_buffers(struct nss_wifi *nw);

#endif
