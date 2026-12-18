/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The EDMA rings the NSS firmware drives directly, and what the host EDMA
 * driver does on their behalf.
 *
 * Under the NSS WiFi offload the firmware produces into an EDMA TX ring (the
 * frames it injects into the PPE) and consumes an EDMA RX ring (the downlink
 * the PPE steers to it). The EDMA belongs to qca_edma: the NSS service sets
 * those rings up through it. Otherwise qca_edma treats every ring as its own:
 * it disables all of them when it stops, and a reconfigure (an eth0 MTU change,
 * ethtool -G) hardware-resets the whole block. A reservation tells it which
 * rings are not its to touch, and refuses the reset while any are held.
 *
 * The queue steer is the EDMA half of the downlink: QID2RID maps each PPE queue
 * to the RX ring its frames are written to, and every entry points at the host
 * ring until one is steered to a reserved ring. It is a global redirect -
 * every frame the PPE puts on that queue goes to the NSS - so it is only ever
 * done for a queue nothing else selects, and it is undone on release.
 */
#ifndef _LINUX_QCA_EDMA_NSS_H
#define _LINUX_QCA_EDMA_NSS_H

#include <linux/types.h>

/* Bitmaps of ring numbers, one bit per ring. */
struct qca_edma_nss_rings {
	u32 txdesc;
	u32 txcmpl;
	u32 rxdesc;
	u32 rxfill;
};

/* Add rings to the NSS's set: the rigs stage theirs in separate loads, and the
 * set is held until qca_edma_nss_release(), when the firmware core is parked.
 * -EINVAL if any ring does not exist or is one qca_edma uses itself, -ENODEV
 * before qca_edma has probed.
 */
int qca_edma_nss_reserve(const struct qca_edma_nss_rings *rings);

/* Drop the reservation; restores every steered queue to the host ring first. */
void qca_edma_nss_release(void);
/* Give back rings of a reservation nothing ran on yet (a staging that failed after reserving). */
void qca_edma_nss_unreserve(const struct qca_edma_nss_rings *rings);

/* Point PPE queue @qid at reserved RX ring @rxdesc_ring. */
int qca_edma_nss_steer(unsigned int qid, unsigned int rxdesc_ring);

/* Point PPE queue @qid back at the host ring. */
void qca_edma_nss_unsteer(unsigned int qid);

/* The register block's physical address: the firmware rings its rings' doorbells
 * itself. 0 before qca_edma has probed.
 */
phys_addr_t qca_edma_nss_base(void);

/* A downlink ring pair the firmware reaps: the PPE writes each frame into a
 * buffer from @rxfill and its descriptor into @rxdesc. Both rings @nent deep (a
 * power of two), @pl_off bytes before the payload. The fill ring is primed by the
 * caller up to @fill_prod, starting at its consumer (qca_edma_nss_rxfill_cons):
 * the EDMA's fetch index persists across a stop, and a prefill from slot 0 would
 * have it fetch slots written for a previous run.
 *
 * @fc_xoff/@fc_xon: the fill ring's flow control. Below @fc_xoff posted buffers
 * the EDMA holds back the PPE queues steered into @rxdesc until @fc_xon are
 * posted again, so a lane that cannot take more makes its queue drop in the PPE
 * instead of starving the EDMA's one RX engine, which waits on an empty fill ring
 * with every other ring behind it. 0/0 leaves it off (the reset state).
 */
struct qca_edma_nss_rx {
	unsigned int rxdesc;
	unsigned int rxfill;
	u32 desc_pa;
	u32 fill_pa;
	u32 nent;
	u32 fill_prod;
	u32 pl_off;
	u32 mod_timer;
	u16 fc_xoff;
	u16 fc_xon;
};

int qca_edma_nss_rxfill_cons(unsigned int rxfill, u32 *cons);
/* Event-wake experiment: the packet interrupt of an RXDESC ring the NSS holds, which this
 * driver masks at init (nobody on the host serves it). On: unmasked with the host rings'
 * moderation; off: masked again. State: the ring's INT_MASK, INT_STAT and INT_CTRL words.
 */
int qca_edma_nss_rxdesc_irq(unsigned int rxdesc, bool on);
int qca_edma_nss_rxdesc_irq_state(unsigned int rxdesc, u32 *mask, u32 *stat, u32 *ctrl);
int qca_edma_nss_rx_start(const struct qca_edma_nss_rx *rx);
void qca_edma_nss_rx_stop(unsigned int rxdesc, unsigned int rxfill);

/* An inject ring the firmware produces into, with its completion ring (same
 * number), both @nent deep. The ring starts empty at its consumer, which persists
 * across a stop; the registers the firmware drives come back in @regs.
 */
struct qca_edma_nss_tx {
	unsigned int ring;
	u32 desc_pa;
	u32 cmpl_pa;
	u32 nent;
};

struct qca_edma_nss_tx_regs {
	u32 start;		/* the first descriptor slot */
	phys_addr_t desc_prod_pa;
	phys_addr_t cmpl_prod_pa;
	phys_addr_t cmpl_cons_pa;
};

int qca_edma_nss_tx_start(const struct qca_edma_nss_tx *tx,
			  struct qca_edma_nss_tx_regs *regs);

/* A ring's registers, for the lane watchdog and diagnostics. */
enum qca_edma_nss_ring_type {
	QCA_EDMA_NSS_RXDESC,
	QCA_EDMA_NSS_RXFILL,
	QCA_EDMA_NSS_TXDESC,
	QCA_EDMA_NSS_TXCMPL,
};

struct qca_edma_nss_ring_state {
	u32 base;
	u32 prod;
	u32 cons;
	u32 en;
};

int qca_edma_nss_ring_state(enum qca_edma_nss_ring_type type, unsigned int ring,
			    struct qca_edma_nss_ring_state *st);

/* The RX ring PPE queue @qid is steered to (QID2RID), or a negative errno. */
int qca_edma_nss_queue_ring(unsigned int qid);

#endif /* _LINUX_QCA_EDMA_NSS_H */
