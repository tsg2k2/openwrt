/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef NSS_EXC_H
#define NSS_EXC_H

#include <linux/hrtimer.h>
#include <linux/netdevice.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <linux/soc/qcom/nss_abi.h>

struct nss_wifi;

#define EXC_SLOTS		NSS_HANDOFF_DEVS

struct nss_exc_stats {
	u32 delivered, returned, ret_fail, nodeliver, wrong_take, restamped;
	u64 ns_read, ns_deliver, ns_return, batches;	/* drain stage costs (local_clock, per batch) */
	u32 pool_hit, pool_miss, pool_freed;
	u32 owed_paid;		/* replacements owed by a failed return, since given (exc_pool_fill) */
	int ret_fail_err;
};

/*
 * Replacement buffers made ahead, per device and pdev: the drain returns one into every slot it
 * consumes, and making it there (page, DMA map, idr, buffer table: ~3.5 us) was over half of the
 * drain's per-frame cost on the one CPU that drains a device. A worker on any CPU keeps these full.
 */
#define EXC_POOL_N		512
#define EXC_POOL_MACS		3
struct exc_pool_ent {
	u32 id, info0, info1;
};
struct exc_pool {
	spinlock_t lock;
	u32 head, tail;			/* free-running; head - tail made and not yet taken */
	struct exc_pool_ent e[EXC_POOL_N];
};

/* one exception NAPI per device, kicked by an hrtimer */
struct excq {
	struct nss_wifi *nw;	/* its instance (the NAPI and the timer find it here) */
	struct net_device *ndev;
	struct napi_struct napi;
	struct hrtimer timer;
	int idx;
	u32 idle;
	bool up;
};

/* the exception ring and the RX-error return ring */
struct nss_exc {
	void __iomem *win;	/* the host window (mailbox + exception and return rings) */
	u32 win_pa;

	/* all under exc_lock (bh) */
	spinlock_t exc_lock;
	u32 exc_tail[EXC_SLOTS];		/* each device's scan position */
	bool exc_busy[EXC_SLOTS];	/* an owner fast-path drain is returning buffers */
	unsigned long exc_busy_j[EXC_SLOTS];
	u32 exc_done[EXC_SLOTS];		/* completed: every own slot below has its return */
	bool exc_live[EXC_SLOTS];	/* in the exc_cons minimum */
	u32 exc_orphaned;

	/* exc head (+1) when a buf_id's replacement became reclaimable: an entry older than it that
	 * names the cookie is a wrong take (counted)
	 */
	u32 (*repl_birth)[NSS_BUFTAB_IDS];	/* [NSS_BUFTAB_PDEVS], kvcalloc'd: 256 KiB */
	struct nss_exc_stats nss_exc_stats;
	struct excq excq[EXC_SLOTS];

	struct exc_pool *pool;		/* [EXC_SLOTS * EXC_POOL_MACS], kvcalloc'd */
	unsigned long pool_want;	/* bit slot * EXC_POOL_MACS + mac: the worker keeps it full */
	unsigned long pool_kicked;	/* same bits: a top-up is queued for a pool under its mark */
	bool pool_closed;		/* flushed for the stop: nothing is made or taken */
	/* per pool bucket: consumed slots that got no replacement (the allocation failed), still to
	 * be given to the firmware through the return ring
	 */
	atomic_t owed[EXC_SLOTS * EXC_POOL_MACS];
#define EXC_POOL_WORKERS	4
	struct workqueue_struct *pool_wq;	/* unbound, high priority */
	struct exc_pool_work {
		struct work_struct w;
		struct nss_wifi *nw;
	} pool_work[EXC_POOL_WORKERS];
};

int nss_exc_setup(struct nss_wifi *nw);
void nss_exc_teardown(struct nss_wifi *nw);
int nss_exc_init(struct nss_wifi *nw, phys_addr_t base);
void nss_exc_exit(struct nss_wifi *nw);
int nss_exc_drain(void *priv, int idx, struct napi_struct *napi);
void nss_exc_service(struct nss_wifi *nw, int idx);
void nss_exc_kick_irq(struct nss_wifi *nw);	/* hard-irq safe: schedule every live exception NAPI */
void nss_exc_retire(struct nss_wifi *nw, int idx);
void nss_exc_device_down(struct nss_wifi *nw, int idx);
bool nss_exc_rx_return(void *priv, int slot, int mac, u32 buf_id, u32 info0, u32 info1);
bool nss_exc_fastpath(void *priv);
void nss_exc_rbr_reclaim(struct nss_wifi *nw, u32 *ok, u32 *bad, u32 *torn);
void nss_exc_ret_reclaim(struct nss_wifi *nw, u32 tail, u32 head, u32 *ok, u32 *bad, u32 *torn);
void nss_exc_wait_drained(struct nss_wifi *nw);
void nss_exc_pool_flush(struct nss_wifi *nw, int idx);	/* idx < 0: every device */
bool nss_exc_fw_reaps(void *priv);

#endif
