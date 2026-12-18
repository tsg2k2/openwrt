/* SPDX-License-Identifier: GPL-2.0 */
/*
 * nss_abi_wifi.h - the Wi-Fi datapath SERVICE half of the host<->NSS-firmware contract
 * (NSS_FWB_SVC_WIFI): the ath11k handoff tables, the EDMA and DL ring geometry, the
 * per-lane Wi-Fi counters, the lane and uplink geometry, the exception and rx-error
 * return rings, the buffer table, the flow set, and the Wi-Fi mailbox words.
 *
 * Built on nss_abi_core.h; include <nss_abi.h>, not this file. Release-2 plan, phase 1,
 * step 4 (2026-10-03).
 */
#ifndef NSS_ABI_WIFI_H
#define NSS_ABI_WIFI_H

#include "nss_abi_core.h"

/* ath11k<->NSS TX handoff tables (published by the 950-series patches). Per-device
 * slot stride in [], up to 4 devices. */
#define NSS_TXGEOM_OFF		0x251000u	/* TCL/WBM geometry   [0x100] */
#define NSS_VDEV_OFF		0x252000u	/* per-vdev TX context[0x100] */
#define NSS_PEER_OFF		0x253000u	/* dst-MAC->vdev table [0x800] */
#define NSS_PEER_SLOT		0x800u		/* must match ATH11K_NSS_PEER_SLOT */
/* The rest of the TDEV/PEER table ABI. Three parties parse these tables byte-for-byte --
 * the 950 patch WRITES them, the fw's resolve READS them per frame, and nss_peek reads
 * them at arm -- and until now each carried its own literals (the patch cannot include
 * this header; the fw's copies lived in nss_stages.c). These are the canonical values:
 * the fw cross-asserts under MBOX_ABI_CHECK and check-950-abi.sh diffs the patch copies. */
#define NSS_VDEV_SLOT		0x100u		/* per-dev TDEV slot stride; = ATH11K_NSS_VDEV_SLOT */
#define NSS_VDEV_MAX		7u		/* TDEV entries/dev (4-word hdr + 8w/entry) */
#define NSS_PEER_MAX		128u		/* PEER entries/dev (4-word hdr + 2w/entry) */
#define NSS_TXGEOM_SLOT		0x100u		/* per-dev TXGEOM slot stride */
/* ★ TXGEOM RING COUNT IS BOUNDED BY THE SLOT, and the publisher (patch 950) writes
 * exactly DP_TCL_NUM_RING_MAX of each: TCL entries at word 4+i*8, WBM entries at word
 * 28+i*8, so the last WBM word is 28+3*8-1 = 51 of the slot's 64. n_tcl/n_wbm are read
 * back out of NOMAP DDR that survives a warm reboot with no firmware loaded, and the
 * decoders indexed them with only an `>= 1` check -- the PEER and VDEV decoders next to
 * them have had NSS_PEER_MAX / NSS_VDEV_MAX from the start. */
#define NSS_TXGEOM_RINGS_MAX	3u		/* = ath11k DP_TCL_NUM_RING_MAX */
#define NSS_VDEV_MAGIC		0x56454454u	/* 'TDEV' (LE) */
#define NSS_PEER_MAGIC		0x52454550u	/* 'PEER' (LE) */
#define NSS_TXGEOM_MAGIC	0x5854534eu	/* 'NSTX' (LE) */
/* ath11k REO handoff/relay block (patch 950 publisher / patch 966 tick): per-dev
 * 'NSSW' handoff slots @0x40250000+dev*0x100; the relay slot the tick services is
 * @+0x400: fw-consumed TP words at +0x400+4*ring, the HP bridge at +0x420+4*ring.
 * nss_peek's /proc reo line reads these -- keep in lockstep with patch 966. */
#define NSS_RELAY_OFF		0x250400u	/* the per-device relay slots (struct nss_relay_slot) */
#define NSS_RELAY_TP_OFF	0x000u		/* + 4*ring: fw-consumed TP (words) */
#define NSS_RELAY_HP_OFF	0x020u		/* + 4*ring: tick's HP bridge copy */
#define NSS_RELAY_RFTP_OFF	0x030u		/* + 4*mac: tick's refill TP bridge copy */
#define NSS_RELAY_SLOT		0x40u		/* per-device relay slot stride */
#define NSS_HANDOFF_MAGIC	0x4e535357u	/* 'NSSW' (LE) */
#define NSS_HANDOFF_SLOT	0x100u		/* per-device REO handoff slot stride */
#define NSS_HANDOFF_DEVS	4u		/* slots: handoff/txgeom/tdev/peer/relay, one per ath11k device */
#define NSS_HANDOFF_REO_MAX	4u		/* = ath11k DP_REO_DST_RING_MAX */
#define NSS_HANDOFF_REFILL_MAX	4u		/* refill rings per device (mac_id < 4) */
#define NSS_TDEV_INFO0_VALID	0x1u		/* nss_tdev_entry.info0 */
#define NSS_TDEV_INFO0_DEV_SH	8u
#define NSS_TDEV_INFO0_VDEV_SH	16u
#define NSS_PEER_W1_VDEV_SH	16u		/* nss_peer_entry.hi: addr[4..5] | vdev << 16 | pdev << 24 */
#define NSS_PEER_W1_PDEV_SH	24u

/* ---- ★ THE HANDOFF TABLES AS STRUCTS (release-2 phase 1, step 3) ----
 * Four parties parse these byte for byte: ath11k publishes them (patch 952 and its
 * followers), the firmware resolves egress from TDEV/PEER per frame and reads the REO
 * handoff at arm, nss-peek reads all of them at lane stage and uplink arm, and the
 * /proc rows show them. Every one of them now goes through these structs; a word
 * moved here is a build error on each side (the asserts), not a wrong-vdev egress. */
struct nss_handoff_reo_ring {		/* nss_handoff.reo[j]: a REO2SW dest ring */
	__le32	base;			/* ring base pa */
	__le32	relay_hp_pa;		/* the relay slot's HP bridge word for this ring (NSS_RELAY_HP_OFF) */
	__le32	nent;			/* entries */
	__le32	ring_id;		/* HAL ring id */
};
struct nss_handoff_refill_ring {	/* nss_handoff.refill[mac]: a SW2RXDMA refill ring */
	__le32	base;			/* ring base pa */
	__le32	hp_pa;			/* HW HP (wrp shadow) pa */
	__le32	tp_pa;			/* the relay slot's refill-TP bridge word (NSS_RELAY_RFTP_OFF) */
	__le32	rsize;			/* ring size in words */
	__le32	ring_id;
	__le32	rbm;			/* RET_BUF_MGR */
	__le32	mac_id;
	__le32	cur_hp;			/* producer HP at publish (words) */
};
struct nss_handoff {			/* 'NSSW' slot, NSS_HANDOFF_SLOT per device at NSS_RGN_HANDOFF_OFF */
	__le32	magic;			/* NSS_HANDOFF_MAGIC when complete, 0 while written / freed */
	__le32	n_reo;
	__le32	n_refill;
	__le32	relay_pa;		/* this device's relay slot (NSS_RELAY_OFF + slot * NSS_RELAY_SLOT) */
	struct nss_handoff_reo_ring reo[NSS_HANDOFF_REO_MAX];			/* [4..19] */
	__le32	rx_desc_sz;		/* [20] hal_rx_desc size of this device's layout */
	__le32	l3pad_off, l3pad_mask;	/* [21] [22] msdu_end.info2 / L3_HDR_PADDING */
	__le32	msdulen_off, msdulen_mask;	/* [23] [24] msdu_start.info1 / MSDU_LENGTH */
	__le32	decap_off, decap_mask;	/* [25] [26] msdu_start.info2 / DECAP_FORMAT */
	__le32	_rsv27;
	struct nss_handoff_refill_ring refill[NSS_HANDOFF_REFILL_MAX];		/* [28..59] */
	__le32	reo_hw_hp_pa[NSS_HANDOFF_REO_MAX];				/* [60..63] the rdp HW HP shadow (dmaprod) */
};
struct nss_relay_slot {			/* NSS_RELAY_SLOT per device at NSS_RELAY_OFF: the tick's bridge words */
	__le32	reo_tp[NSS_HANDOFF_REO_MAX];	/* +0x00 fw-consumed REO TP (words), bit 31 = host-written */
	__le32	_rsv[4];
	__le32	reo_hp[NSS_HANDOFF_REO_MAX];	/* +0x20 HW HP bridge */
	__le32	refill_tp[NSS_HANDOFF_REFILL_MAX];	/* +0x30 refill TP bridge */
};
struct nss_txgeom_tcl {			/* nss_txgeom.tcl[i] */
	__le32	base, tp_pa, nent, esize, ring_id, rbm, hp_mmio, _rsv;
};
struct nss_txgeom_wbm {			/* nss_txgeom.wbm[i] */
	__le32	base, hp_pa, nent, esize, ring_id, tp_mmio, _rsv[2];
};
struct nss_txgeom {			/* 'NSTX' slot, NSS_TXGEOM_SLOT per device at NSS_TXGEOM_OFF */
	__le32	magic, n_tcl, n_wbm, mem_phys;
	struct nss_txgeom_tcl tcl[NSS_TXGEOM_RINGS_MAX];	/* [4..27] */
	struct nss_txgeom_wbm wbm[NSS_TXGEOM_RINGS_MAX];	/* [28..51] */
	__le32	of_phandle;		/* [52] (ABI 2.2) the device's DT node phandle: how a service's lane
				 * (qcom,radio = <&node pdev>) finds this device's slot; 0 = no node */
	__le32	_rsv[NSS_TXGEOM_SLOT / 4u - 5u - 16u * NSS_TXGEOM_RINGS_MAX];
};
struct nss_tdev_entry {			/* nss_tdev.e[k]: one vdev's TX context */
	__le32	info0;			/* VALID | dev << 8 | vdev_id << 16 */
	__le32	tcl_metadata;
	__le32	search;			/* search_type | addr_search_flags << 8 | encap << 16 */
	__le32	ast;			/* ast_hash | ast_idx << 16 */
	__le32	lmac;			/* lmac_id | pdev_idx << 8 | vdev_type << 16 */
	__le32	vdev_id;
	__le32	ifindex;		/* the AP netdev; 0 = unknown */
	__le32	_rsv;
};
struct nss_tdev {			/* 'TDEV' slot, NSS_VDEV_SLOT per device at NSS_VDEV_OFF; gen is a seqlock (odd = writing) */
	__le32	magic, gen, count, _rsv;
	struct nss_tdev_entry e[NSS_VDEV_MAX];
	__le32	_pad[NSS_VDEV_SLOT / 4u - 4u - 8u * NSS_VDEV_MAX];
};
struct nss_peer_entry {			/* nss_peer_tbl.e[n]: dst MAC -> vdev */
	__le32	lo;			/* addr[0..3] */
	__le32	hi;			/* addr[4..5] | vdev << NSS_PEER_W1_VDEV_SH | pdev << NSS_PEER_W1_PDEV_SH */
};
struct nss_peer_tbl {			/* 'PEER' slot, NSS_PEER_SLOT per device at NSS_PEER_OFF; magic cleared while rewritten, gen bumped once */
	__le32	magic, gen, count, _rsv;
	struct nss_peer_entry e[NSS_PEER_MAX];
	__le32	_pad[NSS_PEER_SLOT / 4u - 4u - 2u * NSS_PEER_MAX];
};
static_assert(sizeof(struct nss_handoff) == NSS_HANDOFF_SLOT, "the REO handoff slot is NSS_HANDOFF_SLOT");
static_assert(offsetof(struct nss_handoff, reo) == 4u * 4u && offsetof(struct nss_handoff, rx_desc_sz) == 20u * 4u &&
	      offsetof(struct nss_handoff, refill) == 28u * 4u && offsetof(struct nss_handoff, reo_hw_hp_pa) == 60u * 4u,
	      "the REO handoff words moved (patch 952 layout)");
static_assert(sizeof(struct nss_relay_slot) == NSS_RELAY_SLOT && offsetof(struct nss_relay_slot, reo_hp) == NSS_RELAY_HP_OFF &&
	      offsetof(struct nss_relay_slot, refill_tp) == NSS_RELAY_RFTP_OFF, "the relay slot words moved");
static_assert(sizeof(struct nss_txgeom) == NSS_TXGEOM_SLOT && offsetof(struct nss_txgeom, tcl) == 4u * 4u &&
	      offsetof(struct nss_txgeom, wbm) == 28u * 4u &&
	      offsetof(struct nss_txgeom, of_phandle) == 52u * 4u, "the TXGEOM words moved (patch 952 layout)");
static_assert(sizeof(struct nss_tdev) == NSS_VDEV_SLOT && offsetof(struct nss_tdev, e) == 4u * 4u && sizeof(struct nss_tdev_entry) == 32u,
	      "the TDEV words moved (patch 952 layout)");
static_assert(sizeof(struct nss_peer_tbl) == NSS_PEER_SLOT && offsetof(struct nss_peer_tbl, e) == 4u * 4u && sizeof(struct nss_peer_entry) == 8u,
	      "the PEER words moved (patch 952 layout)");

/* ---- EDMA controller register map (SRNG window @NSS_EDMA_BASE) ----------- *
 * The rig programs these and the fw derives its ring doorbells from the SAME
 * base+block offsets (region.h NSS_SRNG_* cross-asserts against them). A ring's
 * regs = BASE + <RXDESC|RXFILL|QID2RID> block + RING_STRIDE*ring. */
#define NSS_EDMA_BASE		0x3ab00000u	/* == region.h NSS_SRNG_MMIO_BASE */
#define NSS_EDMA_SPAN		0x77000u
#define NSS_EDMA_RXDESC_BLK	0x39000u	/* RXDESC ring register block */
#define NSS_EDMA_RXFILL_BLK	0x29000u	/* RXFILL ring register block */
#define NSS_EDMA_QID2RID_BLK	0x5a000u	/* queue->ring map block */
#define NSS_EDMA_RINGCFG_BLK	0x49000u	/* per-ring MOD_TIMER(+0x8)/INT_CTRL(+0xc) */
#define NSS_EDMA_RING_STRIDE	0x1000u
#define NSS_EDMA_PROD_OFF	0x04u		/* == region.h NSS_SRNG_PROD_OFF */
#define NSS_EDMA_CONS_OFF	0x08u		/* == region.h NSS_SRNG_CONS_OFF */
#define NSS_EDMA_RXEN_OFF	0x18u		/* RXDESC RX_EN bit0 */

/* ---- DL (EDMA RXDESC/RXFILL -> TCL) datapath geometry ------------------- *
 * The per-lane DDR carve: ring at base+stride*L, RXDESC descriptors from +0,
 * telemetry counters at +0x4000.., the lane's RXFILL ring at +0x6000. Both the
 * rig (which programs the EDMA SIZE regs and zeroes/prefills the rings) and the
 * fw (which wraps cons and masks the RXFILL HP) derive bounds from THESE. */
#define NSS_DL_RING_OFF		NSS_LANE_PAGE_OFF	/* the DL rings live in the lane page */
#define NSS_DL_RING_STRIDE	NSS_LANE_PAGE_STRIDE
#define NSS_DL_CTR_REAPED	0x4000u		/* per-lane N2H: frames reaped */
#define NSS_DL_CTR_RESOLVED	0x4040u		/* per-lane N2H: frames resolved->TCL */
#define NSS_DL_CTR_IDLE		0x40c0u		/* per-lane N2H: idle passes (load meter) */
#define NSS_DL_CTR_PASS		0x4100u		/* per-lane N2H: total passes */
#define NSS_DL_CTR_DBGVAL	0x4140u		/* per-lane N2H (s53i): MISSED (resolve-fail drops) */
#define NSS_DL_CTR_DBGPH	0x4180u		/* per-lane N2H (s53i): THROTTLED (in-flight-cap drops) */
#define NSS_DL_CTR_BADBUF	0x41c0u		/* per-lane N2H (s53j): buf_oob drops (skipped, not recycled) */
#define NSS_DL_CTR_LASTBAD	0x4200u		/* per-lane N2H (s53j): last buf that failed buf_oob (0=stale read) */
#define NSS_DL_CTR_CONSSEED	0x4240u		/* per-lane H2N (s53j): initial cons = live EDMA PROD at staging */
#define NSS_DL_CTR_SPLIT	0x4580u		/* per-lane N2H: frames dropped at the reap because the EDMA spread them over
						 * more than one lane buffer (RXDESC MORE) or the length exceeded the buffer:
						 * a jumbo frame aimed at the lane. The PPE steer keeps those on the host, so
						 * this stays 0 (requirement m backstop) */
/* Doorbell-address guard telemetry. The fw rings the TCL head pointer with a POSTED
 * 32-byte moveio to a raw paddr taken from this lane's geom entry. The UBI32 cannot
 * drive a PCIe BAR, so a PCIe-space value there produces a root-complex write the
 * device answers Unsupported Request -> Uncorrectable (Non-Fatal) AER -> SoC reset
 * (silicon 2026-07-29: 32B write to 0x2161d160, 0x121d160 above the QCN's BAR0,
 * requester ID 0x0000). The fw now refuses any doorbell outside the SoC WCSS window
 * and publishes what it refused here instead of taking the box down. */
/* ★ PER-LANE UPLINK counters (2026-08-05). The uplink totals were only ever published to the
 * SHARED MB->per[0..3], which EVERY lane writes in its telemetry block -- so lanes with nothing
 * to report clobber the working lane's value and `uplink reaped=` reads 0 even when the
 * datapath is healthy. That cost a wrong diagnosis. These live in the per-lane ring region
 * (RING_PA is lane-derived), so they cannot race. */
#define NSS_UL_CTR_REAPED	0x4300u		/* per-lane N2H: REO frames reaped by THIS lane */
#define NSS_UL_CTR_EXCEPTED	0x4340u		/* per-lane N2H: frames handed to the host exception ring */
#define NSS_UL_CTR_INJECTED	0x4380u		/* per-lane N2H: frames EDMA-TX'd to the WAN */
#define NSS_UL_CTR_NREO		0x43c0u		/* per-lane N2H: n_reo this lane actually owns (0 = reaps nothing) */
#define NSS_UL_CTR_RECYCLED	0x4400u		/* per-lane N2H: buffers recycled to the MAC refill ring */
#define NSS_UL_CTR_CORRECTED	0x4440u		/* per-lane N2H: recycles CORRECTED against the host's live buftab */
#define NSS_UL_CTR_REFGDUP	0x4480u		/* per-lane N2H: double-enqueues the refg guard rejected */
#define NSS_UL_CTR_FPINJ	0x44c0u		/* per-lane N2H: fast-path-B flow-set hits injected (UL-path
						 * published -- the MBOX fp_injected aggregate is DL-path-only
						 * and reads stale 0 on a UL-heavy arm) */
#define NSS_UL_CTR_FPSEED	0x4500u		/* per-lane N2H: flow-set misses seeded to the exc ring */
#define NSS_UL_CTR_SECDROP	0x4540u		/* per-lane N2H: injects refused by the MAC's RX security verdict
						 * (FCS / decrypt / TKIP-MIC error, incomplete descriptor, not
						 * decrypted on a peer with a cipher): dropped, never injected */
#define NSS_UL_CTR_DBRUNG	0x4600u		/* per-lane N2H: refill-HP doorbells rung (UL-path published) */
#define NSS_UL_CTR_RBR		0x4740u		/* per-lane N2H: rx-error buffers returned to SW2RXDMA from
						 * ath11k's rbr ring. >0 == the 963 contract is LIVE, i.e.
						 * the host is no longer freeing+reallocating fw-owned
						 * cookies (the patch-982 fallback). */
#define NSS_UL_CTR_RBRBAD	0x4780u		/* per-lane N2H: rbr slots REFUSED (wild paddr / no refill
						 * ring for that pdev) -- should stay 0 */
#define NSS_DL_CTR_BADDB	0x4280u		/* per-lane N2H: # doorbell rings refused (non-SoC-MMIO pa) */
#define NSS_DL_CTR_RESFAIL	0x47c0u		/* per-lane N2H: the per-frame resolve is gone; the slot now carries
						 * the fw's DL_CTR_GEOMREFUSED (geometry words refused at config) */
#define NSS_DL_CTR_RESDMAC	0x4800u		/* per-lane N2H: likewise, now the fw's DL_CTR_EXCCONSAHEAD (exception
						 * produces that found the host cursor ahead of the fw head) */
#define NSS_DL_CTR_TCLW1	0x4980u		/* per-lane N2H: word1 of the built TCL descriptor (buf paddr) */
#define NSS_DL_CTR_TCLW4	0x49c0u		/* per-lane N2H: word4 of the built TCL descriptor */
#define NSS_DL_CTR_FRAME0	0x4940u		/* per-lane N2H: first 4 bytes at the egress payload offset (dst MAC[0..3]) */
#define NSS_DL_CTR_TCLSEED	0x4a00u		/* per-lane N2H: TCL HP adopted at the lane's FIRST inject, read live from
						 * the HP MMIO (bit31 = live read refused, staging geom seed kept). Must
						 * equal the HW TP the host left after the ring-reservation drain; a
						 * lower value = phantom descriptors = WCSS TX pipe stall on ALL rings. */
#define NSS_DL_CTR_WBMOK	0x48c0u		/* per-lane N2H: WBM completions reporting SUCCESS */
#define NSS_DL_CTR_WBMERR	0x4900u		/* per-lane N2H: WBM completions reporting error/drop */
#define NSS_DL_CTR_COMPLETED	0x4880u		/* per-lane N2H: TX completions drained from this lane's WBM ring */
#define NSS_DL_CTR_WBMALIEN	0x4a40u		/* per-lane N2H: WBM completions REJECTED by the identity check -- each one is
						 * a pool buffer lost for the boot; the lane's real window = lanebuf - alien */
#define NSS_DL_CTR_WBMLASTALIEN	0x4a80u		/* per-lane N2H: w1 (cookie word) of the last rejected completion */
#define NSS_DL_CTR_WBMALIEN_LANE 0x4ac0u	/* per-lane N2H: rejected: cookie lane field not this lane */
#define NSS_DL_CTR_WBMALIEN_SEQ	0x4b00u		/* per-lane N2H: rejected: the buffer w0 names is in flight under a DIFFERENT seq */
#define NSS_DL_CTR_WBMALIEN_SLOT 0x4b40u	/* per-lane N2H: rejected: the buffer w0 names is not in flight (duplicate / phantom) */
#define NSS_DL_CTR_WBMALIEN_ADDR 0x4b80u	/* per-lane N2H: rejected: w0 outside this lane's pool */
#define NSS_DL_CTR_WBMLASTALIEN0 0x4bc0u	/* per-lane N2H: w0 (paddr) of the last rejected completion */
#define NSS_DL_CTR_LASTDB	0x42c0u		/* per-lane N2H: the LAST refused doorbell paddr (0 = none) */
/* per-lane N2H refusal counters (fw-side wild-write and ownership guards; read with `dumppa`).
 * Defined HERE only -- the firmware header aliases these names. */
#define NSS_DL_CTR_BUFTABMISS	0x4c00u		/* recycles that fell back to the unvalidated reaped word0 */
#define NSS_DL_CTR_BUFTABSKIP	0x4c40u		/* recycles where pd/bid was out of the buftab range */
/* 0x4c80 is free: the .bss cookie snapshot counter that lived there is gone */
#define NSS_DL_CTR_WILDPOST	0x4cc0u		/* RXFILL posts refused: address outside the lane's frame pool */
#define NSS_DL_CTR_WILDTCL	0x4d00u		/* TCL transmit addresses outside the lane's frame pool (count) */
#define NSS_DL_CTR_RFHPSEED	0x4d40u		/* refill-ring head seeds refused (range / REF_ESIZE alignment) */
#define NSS_DL_CTR_WILDSTORE	0x4d80u		/* fw DDR stores refused for targeting outside the nss_region */
#define NSS_DL_CTR_EXCBADCAP	0x4dc0u		/* exc-ring writes refused: capmask not 2^n-1 or out of range */
#define NSS_DL_CTR_HOSTOWNED	0x4e00u		/* recycles refused: buf_table says the host owns the buffer */
#define NSS_DL_CTR_BADADDRHI	0x4e40u		/* refill descriptors refused for a non-zero addr_hi */
#define NSS_DL_CTR_HOWNBID	0x4e80u		/* (pd<<16)|bid of the FIRST host-owned refusal, +1 (0 = never) */
#define NSS_DL_CTR_HOWNPA	0x4ec0u		/* reaped word0 that the refused recycle would have posted */
#define NSS_DL_CTR_EXCSTALE	0x4f00u		/* exceptions refused: the cookie is no longer bound to the reaped buffer */
#define NSS_DL_CTR_EXCRETOUT	0x4f40u		/* replacements returned under a still-outstanding cookie (count-only) */
#define NSS_DL_CTR_EXCRETOUT_BID 0x4f80u	/* (pd << 16 | bid) + 1 of the first (0 = never) */
#define NSS_DL_CTR_EXCRETOUT_PA	0x4fc0u		/* that replacement's paddr */
#define NSS_DL_CTR_EARLY16	0x5000u		/* REO reaps of a claimed id < 16 admits after its admit (double-post root) */
#define NSS_DL_CTR_EARLY128	0x5040u		/* ... < 128 admits */
#define NSS_DL_CTR_EARLY1024	0x5080u		/* ... < 1024 admits */
#define NSS_DL_CTR_EARLY_BID	0x50c0u		/* first <16: ((path << 28) | (pd << 16) | bid) + 1 (0 = never); path 1 egress 2 exc 3 rbr */
#define NSS_DL_CTR_EARLY_PA	0x5100u		/* its reaped buffer paddr */
#define NSS_DL_CTR_EARLY_AGE	0x5140u		/* its age in admits */
#define NSS_DL_CTR_REAPUNCLAIMED 0x5180u	/* REO reaps of an id with no claim (host-posted, or a second copy) */
#define NSS_DL_CTR_RBREARLY	0x51c0u		/* rbr returns < 128 admits after the id's admit */
#define NSS_DL_CTR_EXCRETOUT_EG	0x5200u		/* excretout whose outstanding buffer the egress recycle posted */
#define NSS_DL_CTR_EXCRETOUT_EXC 0x5240u	/* ... an exception return posted */
#define NSS_DL_CTR_EXCRETOUT_RBR 0x5280u	/* ... an rbr return posted */
#define NSS_DL_CTR_EXCDUP	0x52c0u		/* REO reaps of a cookie still with the host as an exception (duplicate exception) */
#define NSS_DL_CTR_EXCDUP_BID	0x5300u		/* (pd << 16 | bid) + 1 of the first (0 = never) */
#define NSS_DL_CTR_EXCDUP_PA	0x5340u		/* its reaped buffer */
#define NSS_DL_CTR_EXCDUP_REFUSED 0x5380u	/* exceptions refused: the cookie is already the host's */
#define NSS_DL_CTR_EXCOVERRUN	0x53c0u		/* exception produces that could overwrite a host return not yet reclaimed */
#define NSS_DL_CTR_EXCOVERRUN_REFUSED 0x5400u	/* ... refused (always: the reclaim-lapping fix) */
#define NSS_DL_CTR_EXCLAGMAX	0x5440u		/* largest exc_cons - fw reclaim tail seen at produce */
#define NSS_DL_CTR_TCLFULL	0x5480u		/* DL consume stops: this lane's TCL ring was full (MAC TP, lane_geom [28]) */
#define NSS_DL_CTR_CODELDROP	0x54c0u		/* DL frames CoDel dropped at the lane (RXDESC sojourn > 5 ms, codel_impl.h law) */
#define NSS_DL_CTR_AQLCAP	0x5500u		/* the lane's live in-flight cap (AQL-style: completions per 5 ms, <= its configured cap) */
/* per-frame vdev (lane_geom [30] [31]): state = multi-AP | PEER gen lo8 << 8 | TDEV gen lo8 << 16 | tables << 31;
 * fills = cache misses resolved; the last fill's TCL info0 (0 = the lane's own vdev) and dst MAC bytes 0..3 */
#define NSS_DL_CTR_VCSTATE	0x5540u
#define NSS_DL_CTR_VCFILL	0x5580u
#define NSS_DL_CTR_VCW3		0x55c0u
#define NSS_DL_CTR_VCMAC	0x5600u
/* ABI 3.5, the backlog (frames the lane took off its RXDESC ring while it waited on its radio): how
 * many it took in all, and how many it holds */
#define NSS_DL_CTR_BLIN		0x5700u
#define NSS_DL_CTR_BLN		0x5740u
#define NSS_DL_CTR_PRIOBYPASS	0x5780u		/* (ABI 3.9) priority frames (TID 4-7: sparse or DSCP) sent past the
						 * in-flight cap and the backlog while the lane waited on its radio */
#define NSS_DL_CTR_TCLSEED_GEOM	0x80000000u	/* TCLSEED flag: the seed came from the geom table */
#define NSS_DL_CTR_TCLSEED_DONE	0x40000000u	/* TCLSEED flag: the lane has adopted a seed */
/* The window the fw is allowed to ring: the ipq8074 WCSS register block that ath11k
 * reports as mem_phys. Shared with the host guard in nss_peek (wbm_tp_pa_sane). */
#define NSS_SOC_MMIO_LO		0x0c000000u
#define NSS_SOC_MMIO_HI		0x0d000000u
/* ABI 3.4: the PCIe root complex's memory window (IPQ8074 PCIe0): the 6 GHz QCN9074's BAR is in it.
 * The firmware writes a register here only where the host handed it over (db_own, REO hw_tp_pa). */
#define NSS_PCIE_MMIO_LO	0x20220000u
#define NSS_PCIE_MMIO_HI	0x30000000u
#define NSS_DL_RXFILL_OFF	0x6000u		/* lane's own RXFILL ring */

/* ★★★ IMEM DL RINGS (2026-08-20, DL_IMEM_RINGS). The per-frame cost is dominated by UNCACHED
 * ring accesses: measured 169.45 ns in DDR vs 102.92 ns in IMEM = 1.65x on the hot term
 * (IMEM-moveio is also the fastest DMA-reachable ring measured: 13.8M desc/s, 9.1x HMT
 * scaling). PROVEN ON SILICON 2026-08-20: IMEM is CPU-writable/readable at 0x38010000 (with a
 * DDR control), and the **EDMA DMA-WRITES descriptors into it** (12 real descriptors landed,
 * w0 = a DL-pool frame address) -- see nss-peek `rdimem` / `imemprobe`.
 * ONLY THE RINGS MOVE. NSS_DL_RING_BASE doubles as the per-lane COUNTER-BLOCK base
 * (NSS_DL_CTR_* at +0x4000), and the frame POOL is ~900 KB -- both stay in DDR. IMEM holds
 * just the 4 KB RXDESC + 4 KB RXFILL per lane. */
#define NSS_IMEM_PA_BASE	0x38000000u	/* NSS on-chip SRAM (gcc_nss_imem_clk, 400 MHz) */
/* The lane carves run from the IMEM base, one stride per lane: nss-wifi's lane staging and the
 * firmware's lane.h LANE_RING_IMEM_PA both place them there. */
#define NSS_IMEM_RING_STRIDE	0x4000u		/* per lane: RXDESC @+0, RXFILL @+0x2000 */
#define NSS_IMEM_RXFILL_OFF	0x2000u		/* 8 KB: NSS_DL_NENT_MAX(1024) * 8 B -- the
						 * static_assert below caught a 4 KB slot as a
						 * real overrun before it shipped. */
/* ★ DEEP LANE RINGS (ABI 3.7, NSS_CAP_DEEP_RINGS). A 10 G sender's line-rate burst (~830 kfps)
 * outruns a lane's reap (~600 kfps on the 5 GHz lane, less on 6 GHz) for as long as the burst lasts;
 * the difference piles up in the RXDESC ring, and at 1024 entries (~5 ms of excess) the EDMA stops
 * and the PPE's lane queue overflows: every such drop is a TCP retransmit, and the air idles while
 * TCP recovers (silicon 2026-10-19: q8 drops == retransmits, 0.6-1.5 k per 12 s on LAN->5G; a PPE
 * queue twice as deep changed nothing -- ~340 frames is all it can hold). An image with the bit
 * takes rings of up to 4096 entries in IMEM, one 64 KB carve per lane: the core's whole 192 KB
 * IMEM (ipq8074-nss.dtsi; the firmware runs from DDR and TCM, nothing else lives there -- the
 * "above the image" note above is from the old IMEM-resident loader). The DDR carve stays at
 * NSS_DL_NENT_MAX. A ring may only GROW across a re-arm: the EDMA's RXFILL index survives it. */
#define NSS_IMEM_SZ		0x30000u	/* core 0's IMEM (the device tree's "imem" reg) */
#define NSS_IMEM_DEEP_STRIDE	0x10000u	/* per lane: RXDESC @+0, RXFILL @+NSS_IMEM_DEEP_RXFILL_OFF */
#define NSS_IMEM_DEEP_RXFILL_OFF 0x8000u	/* NSS_DL_NENT_MAX_DEEP * 8 B */
#define NSS_DL_NENT_MAX_DEEP	4096u
#define NSS_IMEM_DEEP_LANES	3u		/* deep carves that fit: lanes 0-2 (a 4th stays in DDR) */
#define NSS_DL_NENT_MIN		64u		/* EDMA ring depth bounds (entries, pow2). */
#define NSS_DL_NENT_MAX		1024u		/* MAX is a CARVE limit: RXFILL_OFF+MAX*8 */
						/* == RING_STRIDE and MAX*8 <= CTR_REAPED. */
#define NSS_DL_BUFSZ		0x800u		/* DL frame buffer size (RXFILL word1) */
/* ★ THE FRAME POOLS (2026-10-17, ABI 3.5). A 5 GHz TCP downlink lost frames at the PPE (q8 drops
 * == the sender's retransmits) while its lane waited on the radio: the RXDESC ring and a 1023-buffer
 * pool were the router's whole buffer for the flow, where the OEM holds 24-32k TX descriptors per
 * 5 GHz radio. The firmware now takes frames off the ring into a backlog of its own while it waits
 * (NSS_RGN_LANEXT), so the pool, not the ring, bounds what a lane buffers -- and pools that deep do
 * not fit the 16 MB region (the kernel image is loaded right above it). They live in a reserved
 * region of their own, the Wi-Fi service node's memory-region (the board's DT: no-map, below 4 GB,
 * NSS_DL_POOL_RGN_SZ), cut into NSS_DL_POOL_SLICES slices that go to the region lanes in lane order
 * (a PCIe lane's pool is a dma_alloc of its own: the card cannot reach a carve). A DT without it
 * leaves the old pool area, NSS_DL_POOL_OFF in the NSS region, NSS_DL_POOL_LEGACY_SZ long. */
#define NSS_DL_POOL_SLICES	2u		/* region lanes: the SoC's two radios */
#define NSS_DL_POOL_LANE	0x1000000u	/* a slice in the pool region: 8192 buffers */
#define NSS_DL_POOL_RGN_SZ	(NSS_DL_POOL_SLICES * NSS_DL_POOL_LANE)
#define NSS_DL_POOL_OFF		0x800000u	/* the fallback pool area: core 1's half of the NSS region */
#define NSS_DL_POOL_END_OFF	0x1000000u
#define NSS_DL_POOL_LEGACY_SZ	(NSS_DL_POOL_END_OFF - NSS_DL_POOL_OFF)
#define NSS_REGION_MIN_SZ	NSS_DL_POOL_END_OFF	/* the reserved region must reach the last Wi-Fi carve */
#define NSS_DL_PCI_POOL_MAX	2048u		/* a dma_alloc pool: 4 MB, what an allocation without CMA gets */
#define NSS_DL_PREHDR_B		32u		/* EDMA RX pre-header bytes (dl_prehdr) */
#define NSS_PEND_N		8192u		/* ★ 2026-10-17: 2048 -> 8192, one slot per buffer of a pool slice.
						 * 2026-09-27: 1024 -> 2048, a pool past its 1024-entry RXFILL
						 * ring (the fw posts a returned buffer only into a slot the
						 * EDMA's CONS says is free and stashes the rest). The fw's
						 * in-flight table, stash and backlog per lane, PEND_N deep,
						 * live in NSS_RGN_LANEXT; it clamps dl_inflight_cap to
						 * PEND_N-1. MUST span NENT_MAX: the table is what bounds the
						 * in-flight window, so a table shorter than the deepest ring
						 * the carve can hold silently caps lanebuf (at 512 it clamped
						 * every lanebuf >=512 to 511, which read on silicon as "the
						 * window saturates at 640" -- see the static_assert below). */
#define NSS_MAX_RING		8u		/* REO rings the fw may reap in ONE arm: up to two devices x 4 (ABI v2,
						 * 2026-09-26). Refill rings use at most NSS_LPDEVS of the same bound. */
#define NSS_MB_GEOM_ENT_W	8u		/* words per mbox reo[]/ref[] entry */
#define NSS_REO_ESIZE_W		16u		/* REO dest entry (words) = 64 B */
#define NSS_REF_ESIZE_W		2u		/* SW2RXDMA refill entry {buf_lo, info1} */
#define NSS_EXC_ENT_SZ		32u		/* exc ring slot stride (one UBI32 line) */
#define NSS_RBR_ENT_SZ		8u		/* rx-error return ring slot: {paddr|pdev, info1} */

/* ---- exception-ring ENTRY payload ABI (canonical). The fw producer (exc_produce in
 * nss/src, via common/exc_bits.h) packs word0/word1 from these; ath11k (mac80211 patch
 * 961) mirrors them as GENMASK/BIT. Shift+width form so the freestanding BE fw can share
 * this header. The fw cross-asserts these under MBOX_ABI_CHECK; the patch's GENMASK copy
 * is diffed here by build/check-ath11k-mbf.sh. word0 = cookie | owning-dev, word1 = len |
 * EAPOL — the security-relevant idr-cookie / ownership / EAPOL-routing decode. ---- */
#define NSS_EXC_W0_COOKIE_SH	0u	/* GENMASK(20,0): rxbuf SW_COOKIE (buf_id | pdev) */
#define NSS_EXC_W0_COOKIE_W	21u
#define NSS_EXC_W0_DEV_SH	24u	/* GENMASK(25,24): owning ath11k device slot 0..3 */
#define NSS_EXC_W0_DEV_W	2u
/* ABI v2: the host writes this into a consumed exc slot that returns NO replacement buffer (slow path,
 * or a failed return). To the fw it reads as a return whose paddr is wild (skipped, tail advances);
 * to every host drain it is an entry of device slot 3 (never a live slot) and is left alone. */
#define NSS_EXC_W0_CONSUMED	0x03200000u
#define NSS_EXC_W1_EAPOL_SH	31u	/* BIT(31): fw-tagged EAPOL (keep off the 802.3 fast-rx) */
/* BIT(30): words 2..5 of the entry carry the reaped REO dest descriptor's rx_mpdu_info.meta_data
 * (peer_id), rx_msdu_info.info0 (first/last/continuation), rx_mpdu_info.info0 (seq) and info0
 * (queue = tid), so the host treats the buffer as its own REO reap would (2026-09-28: without
 * the peer_id, a non-first A-MSDU subframe found no peer and mac80211 dropped it). */
#define NSS_EXC_W1_REOINFO_SH	30u
#define NSS_EXC_W_MPDU_META	2u	/* entry word indexes (x4 = byte offset) */
#define NSS_EXC_W_MSDU_INFO0	3u
#define NSS_EXC_W_MPDU_INFO0	4u
#define NSS_EXC_W_REO_INFO0	5u
/* BIT(29): word 6 carries the reaped buffer's address (buf_addr_info lo) as the REO descriptor
 * named it, so the host takes the buffer only if its cookie still names that address -- a cookie
 * reused since the firmware reaped it names a live buffer the MAC owns. */
#define NSS_EXC_W1_BUFADDR_SH	29u
#define NSS_EXC_W_BUF_LO	6u

/* ---- TCL SW_COOKIE ownership MARK (canonical). ----
 * A fw-injected TX descriptor's SW_COOKIE comes back in the WBM completion, and ath11k's
 * ath11k_dp_tx_completion_handler() decodes THE SAME 21-bit field as its own desc_id:
 * MAC_ID = GENMASK(1,0), MSDU_ID = GENMASK(18,2), POOL_ID = GENMASK(20,19). It then does
 * idr_remove(&tx_ring->txbuf_idr, msdu_id) and completes whatever skb comes back.
 *
 * So a fw cookie that happens to decode to a LIVE host msdu_id makes ath11k free an skb
 * that is still in flight -- silicon 2026-09-04: parking the DL lane (dl_acl/wifi_dl/
 * dl_client -> 0) right after a 1.81G run resumed native TX with fw completions still
 * outstanding and panicked in kfree_skb_list_reason <- ieee80211_tx_rate_update <-
 * ath11k_dp_tx_completion_handler, x0 = 0x7f0139b1 (a freed/poisoned skb->next).
 *
 * ath11k allocates its msdu_id with idr_alloc(..., 0, DP_TX_IDR_SIZE - 1) and
 * DP_TX_IDR_SIZE is 32768, so it can never produce an msdu_id >= 32767 -- bit 16 of the
 * MSDU_ID field (desc_id bit 18) is a bit it never sets. The fw always sets it, giving a
 * one-bit "this completion is not yours" test that costs the host one AND before the idr
 * lookup (ath11k offload series) and costs the fw nothing. Keep the two in lockstep: the fw
 * mirrors this as DL_TX_COOKIE_MARK and cross-asserts it under MBOX_ABI_CHECK. */
#define NSS_DL_TX_COOKIE_MARK	0x40000u	/* desc_id bit18 == MSDU_ID bit16, never set by ath11k */
#define NSS_DL_TX_COOKIE_SEQ_SH	2u		/* seq lives in MSDU_ID bits 15:0 == desc_id 17:2 */
#define NSS_DL_TX_COOKIE_SEQ_W	16u
#define NSS_DL_TX_COOKIE_LANE_W	2u		/* lane index in MAC_ID (desc_id 1:0) -- 4 lanes, the
						 * lane_geom row count. POOL_ID stays 0. */

/* ---- GO ownership word (mbox.go @MBF_GO) VALUES: the REO double-own gate. ---- */
#define NSS_GO_REVOKE		0u	/* host owns the UL REO rings natively (fw must not reap) */
#define NSS_GO_GRANT		2u	/* host granted the fw the UL REO rings */
/* struct lane_geom, as words. Split named so NEITHER half is ever a literal: a duplicated
 * stride is invisible to the compiler, so growing the struct silently breaks any reader that
 * spells the offset out. That happened -- the WBM-TP relay kept a hardcoded 48 and, once the
 * uplink half was added, read lane 1's tcl_base as if it were an MMIO TP register. */
#define NSS_LANE_GEOM_DL_W	12u		/* DL half: tcl{base,hp,hp_pa,nent,esize,rbm} + wbm{...} */
#define NSS_LANE_GEOM_UL_W	8u		/* UL half: inj{base,capmask,cidx,hp_pa} bounce{base,capmask} cmpl{prod,cons} */
/* ★ RX half (2026-08-11): this lane's OWN RXDESC/RXFILL ring depth. It used to come from the
 * single shared MB->dl_nent, which is last-writer-wins across lanes -- so a 3-lane arm whose
 * last-staged lane is the 1023-buffer PCIe radio left EVERY lane with dl_ne=1024, including
 * lanes whose rings are 512 deep. The fw uses that value as BOTH the RXDESC consume wrap and
 * the RXFILL wrap, so the lane walks past the end of its own rings and rings the RXFILL PROD
 * doorbell with an index the ring cannot hold. Silicon 2026-08-11: li0 latched dl_ne=1024 on
 * a 512 ring and the downlink stalled after 4 frames. */
#define NSS_LANE_GEOM_RX_W	2u		/* RX half: {rxdesc_nent, rxfill_nent} */
/* ★ POOL half (2026-09-03): this lane's OWN frame-pool base and depth. The WBM_IDENTITY
 * recycle keys its in-flight table by BUFFER ((w0 - pool_base) / bufsz), not by inject seq:
 * a seq-indexed slot is overwritten PEND_N injects later, and the WCSS legitimately holds a
 * retried MPDU far longer than that (silicon: completions 9480 injects late), so every such
 * completion was refused and its buffer lost -- 322 of the 336 boot-time aliens. The
 * mailbox's dl_pool_lo/hi is the UNION window across lanes (a garbage filter), useless as a
 * per-lane base; this is the per-lane truth (pcibuf lanes: the dma_alloc handle). */
#define NSS_LANE_GEOM_POOL_W	2u		/* POOL half: {pool_base, pool_nbuf} */
/* ★ TX half (2026-09-27): this lane's OWN vdev egress ctx, in the tx_* mailbox packing:
 * {tcl_metadata, search|addr_en<<8|encap<<16|encrypt<<24, ast_hash|ast_idx<<16, lmac|tid<<16}.
 * The shared tx_* ctx is last-writer-wins across lanes, so the SoC's two lanes could only ever
 * transmit for ONE of its APs: with the 2.4 GHz AP up, its clients' steered downlink left
 * tagged for the 5 GHz radio. tcl_metadata 0 = not published -> the lane uses the shared ctx. */
#define NSS_LANE_GEOM_TX_W	4u
/* ★ TCL half (2026-09-27): the paddr of this lane's TCL ring TP as the MAC writes it (the rdp
 * shadow, DDR). The fw bounded its TCL writes only by the in-flight cap (1023), never by the
 * ring (512 on the QCN): when the target stopped pulling descriptors under an over-offered
 * downlink, the lane lapped its own TCL ring and one lap of frames (513 buffers) never
 * completed -- half the window gone for the rest of the session. 0 = not published. */
/* [29] (2026-09-28): this lane's own in-flight cap (0 = the shared MBF_DL_INFLIGHT_CAP). The shared word is
 * last-writer-wins across the lane stagings, so every lane ran with the LAST lane's cap (the QCN's 2047):
 * a 2.4 GHz lane capped at 128 kept ~1000 frames in the target and no queue formed where CoDel runs. */
/* [30] [31] (2026-09-29): this lane's device's PEER and TDEV table paddrs, so a lane on a radio with
 * several APs transmits each frame on its peer's vdev (the mailbox tx_peer_tbl/tx_vdev_tbl are shared). */
#define NSS_LANE_GEOM_TCL_W	4u
#define NSS_LANE_GEOM_W		(NSS_LANE_GEOM_DL_W + NSS_LANE_GEOM_UL_W + NSS_LANE_GEOM_RX_W + NSS_LANE_GEOM_POOL_W + NSS_LANE_GEOM_TX_W + NSS_LANE_GEOM_TCL_W)	/* 32 u32 = 128 B stride */
#define NSS_LANE_GEOM_UL_OFF	(NSS_LANE_GEOM_DL_W * 4u)	/* byte offset of the UL half in an entry */
#define NSS_LANE_GEOM_RX_OFF	((NSS_LANE_GEOM_DL_W + NSS_LANE_GEOM_UL_W) * 4u)	/* byte offset of the RX half */
#define NSS_LANE_GEOM_POOL_OFF	((NSS_LANE_GEOM_DL_W + NSS_LANE_GEOM_UL_W + NSS_LANE_GEOM_RX_W) * 4u)	/* byte offset of the POOL half */
#define NSS_LANE_GEOM_TX_OFF	((NSS_LANE_GEOM_DL_W + NSS_LANE_GEOM_UL_W + NSS_LANE_GEOM_RX_W + NSS_LANE_GEOM_POOL_W) * 4u)	/* byte offset of the TX half */
#define NSS_LANE_GEOM_TCL_OFF	((NSS_LANE_GEOM_DL_W + NSS_LANE_GEOM_UL_W + NSS_LANE_GEOM_RX_W + NSS_LANE_GEOM_POOL_W + NSS_LANE_GEOM_TX_W) * 4u)	/* byte offset of the TCL half */
/* ★ THE ENTRY AS A STRUCT (release-2 phase 1, step 3). Every reader and writer -- the lane
 * stage and the relays in nss-peek, load_lane_cfg / uplink_load_cfg in the firmware, the
 * host test -- addresses a word by NSS_LG_OFF(field) / NSS_LG_W(field), never by a literal.
 * The half widths and offsets above are kept as the asserted description of this layout. */
struct nss_lane_geom {
	/* DL half: this lane's TCL data ring and WBM completion ring */
	__le32	tcl_base;	/* [0]  ring base pa */
	__le32	tcl_hp;		/* [1]  seed HP (words) == the live HP at staging */
	__le32	tcl_hp_pa;	/* [2]  HP doorbell (MMIO; the fw rings it, or the relay for a PCIe BAR) */
	__le32	tcl_nent;	/* [3]  entries */
	__le32	tcl_esize;	/* [4]  words per entry (A11K_TCL_DESC_WORDS) */
	__le32	tcl_rbm;	/* [5]  return buffer manager */
	__le32	wbm_base;	/* [6]  0 = no WBM drain (parks 0xfe) */
	__le32	wbm_hp_pa;	/* [7]  producer shadow (DDR) or 0 */
	__le32	wbm_tp_pa;	/* [8]  TP register (WCSS MMIO or a PCIe BAR) or 0 = read HP only */
	__le32	wbm_nent;	/* [9]  entries */
	__le32	wbm_esize;	/* [10] words per entry (0 = 4) */
	__le32	wbm_desc;	/* [11] 1 = coherent-marker drain */
	/* UL half: this lane's own EDMA-TX egress */
	__le32	inj_base;	/* [12] TXDESC ring pa (0 = no uplink egress) */
	__le32	inj_capmask;	/* [13] ring entries - 1 */
	__le32	inj_cidx;	/* [14] starting producer index */
	__le32	inj_hp_pa;	/* [15] TXDESC PROD register */
	__le32	db_own;		/* [16] (ABI 3.4) NSS_LG_DB_OWN_*: the pointers the firmware writes to the
			 *      radio itself; one clear = the host relays it from the published word */
	__le32	rx_flags;	/* [17] (ABI 3.5) NSS_LG_RX_*: how the lane's EDMA rings are run */
	__le32	cmpl_prod_pa;	/* [18] TXCMPL PROD register */
	__le32	cmpl_cons_pa;	/* [19] TXCMPL CONS register */
	/* RX half: this lane's own EDMA ring depths */
	__le32	rxdesc_nent;	/* [20] */
	__le32	rxfill_nent;	/* [21] */
	/* POOL half: this lane's own frame pool (the identity recycle keys on it) */
	__le32	pool_base;	/* [22] */
	__le32	pool_nbuf;	/* [23] */
	/* TX half: this lane's own egress ctx, the tx_* mailbox packing */
	__le32	tx_tclmeta;	/* [24] 0 = use the shared ctx */
	__le32	tx_search;	/* [25] search | addr_en<<8 | encap<<16 | encrypt<<24 */
	__le32	tx_ast;		/* [26] ast_hash | ast_idx<<16 */
	__le32	tx_lmac;	/* [27] lmac (tid stays per lane) */
	/* TCL half */
	__le32	tcl_tp_pa;	/* [28] the MAC's TP shadow (DDR); 0 = unbounded by the ring */
	__le32	inflight_cap;	/* [29] 0 = the shared MBF_DL_INFLIGHT_CAP */
	__le32	peer_tbl;	/* [30] this device's PEER table pa (0 = own vdev only) */
	__le32	vdev_tbl;	/* [31] this device's TDEV table pa */
};
/*
 * db_own (ABI 3.4): who writes this lane's TCL head and WBM tail to the radio. A set bit = the
 * firmware, from the pass that moved it (a WCSS register or the PCIe device's BAR, the OEM way:
 * osif_nss_wifili hands its firmware the BAR base and every ring's register address); a clear
 * bit = the host relay, from the word the firmware publishes. Exactly one writer per register.
 */
#define NSS_LG_DB_OWN_TCL	0x1u
#define NSS_LG_DB_OWN_WBM	0x2u
/* the EDMA's RXFILL flow control is armed on this lane's fill ring: once it runs low the PPE holds
 * the lane's queue and drops there, in hardware -- so a lane whose backlog is full leaves the excess
 * to it rather than shedding frame by frame (the deep-lane keeper, which costs the shared core) */
#define NSS_LG_RX_FILL_FC	0x1u
#define NSS_LG_OFF(f)		NSS_OFF(nss_lane_geom, f)				/* byte offset in an entry */
#define NSS_LG_W(f)		(NSS_LG_OFF(f) / 4u)					/* word index in an entry */
static_assert(sizeof(struct nss_lane_geom) == NSS_LANE_GEOM_W * 4u, "lane geom entry is NSS_LANE_GEOM_W words");
static_assert(NSS_LG_OFF(inj_base) == NSS_LANE_GEOM_UL_OFF, "the UL half starts at NSS_LANE_GEOM_UL_OFF");
static_assert(NSS_LG_OFF(rxdesc_nent) == NSS_LANE_GEOM_RX_OFF, "the RX half starts at NSS_LANE_GEOM_RX_OFF");
static_assert(NSS_LG_OFF(pool_base) == NSS_LANE_GEOM_POOL_OFF, "the POOL half starts at NSS_LANE_GEOM_POOL_OFF");
static_assert(NSS_LG_OFF(tx_tclmeta) == NSS_LANE_GEOM_TX_OFF, "the TX half starts at NSS_LANE_GEOM_TX_OFF");
static_assert(NSS_LG_OFF(tcl_tp_pa) == NSS_LANE_GEOM_TCL_OFF, "the TCL half starts at NSS_LANE_GEOM_TCL_OFF");
static_assert(NSS_LG_OFF(vdev_tbl) == (NSS_LANE_GEOM_W - 1u) * 4u, "vdev_tbl is the last word");
/* ★ Per-lane uplink EDMA-TX egress carve (2026-08-01). Each worker lane owns its own
 * TXDESC ring, TXCMPL ring and bounce-pool slice, so no two lanes ever write the same
 * TX descriptor or bounce buffer. Ring index for lane li = inj_ring + li; the Linux EDMA
 * driver uses only TXDESC ring 23 and TXCMPL ring 7 (ipq8074-ess.dtsi), so 0..2 are free. */
#define NSS_INJ_LANE_STRIDE	0x1000u		/* per-lane spacing of the inject/txcmpl descriptor rings */
#define NSS_INJ_TXCMPL_OFF	0x10000u	/* txcmpl half of the inject region (0x40690000) */


/* derived carve invariants -- compile on BOTH sides (host kmods + fw check TU) */
static_assert((NSS_DL_NENT_MIN & (NSS_DL_NENT_MIN - 1)) == 0 &&
	      (NSS_DL_NENT_MAX & (NSS_DL_NENT_MAX - 1)) == 0,
	      "DL ring depth bounds must be powers of two");
static_assert(NSS_DL_RXFILL_OFF + NSS_DL_NENT_MAX * 8u <= NSS_DL_RING_STRIDE,
	      "RXFILL ring at NENT_MAX would overflow the per-lane carve");
static_assert(NSS_DL_NENT_MAX * 8u <= NSS_IMEM_RXFILL_OFF,
	      "RXDESC ring would overrun the RXFILL ring inside an IMEM lane slot");
static_assert((NSS_DL_NENT_MAX_DEEP & (NSS_DL_NENT_MAX_DEEP - 1)) == 0 &&
	      NSS_DL_NENT_MAX_DEEP >= NSS_DL_NENT_MAX, "the deep ring bound is a power of two above the DDR one");
static_assert(NSS_DL_NENT_MAX_DEEP * 8u <= NSS_IMEM_DEEP_RXFILL_OFF &&
	      NSS_IMEM_DEEP_RXFILL_OFF + NSS_DL_NENT_MAX_DEEP * 8u <= NSS_IMEM_DEEP_STRIDE,
	      "a deep lane's RXDESC and RXFILL rings fit its IMEM carve");
static_assert(NSS_IMEM_DEEP_LANES * NSS_IMEM_DEEP_STRIDE <= NSS_IMEM_SZ,
	      "every lane's deep IMEM carve fits the core's IMEM");
static_assert(NSS_PEND_N >= NSS_DL_NENT_MAX_DEEP, "the in-flight table covers a deep ring");
static_assert(NSS_DL_NENT_MAX * 8u <= NSS_DL_CTR_REAPED,
	      "RXDESC ring at NENT_MAX would overwrite the lane counters");
static_assert(NSS_DL_CTR_PASS < NSS_DL_RXFILL_OFF,
	      "lane counters must sit below the RXFILL ring");
static_assert(NSS_DL_CTR_LASTDB < NSS_DL_RXFILL_OFF,
	      "doorbell-guard counters must sit below the RXFILL ring");
static_assert(NSS_SOC_MMIO_LO < NSS_SOC_MMIO_HI,
	      "the SoC MMIO window must be below DRAM and non-empty");
static_assert((NSS_PEND_N & (NSS_PEND_N - 1)) == 0, "PEND_N must be a power of two");
/* ★ The deferred-recycle FIFO is the REAL in-flight bound: the engine clamps
 * dl_inflight_cap to PEND_N-1, and the pool/ring staging clamps lanebuf to NENT_MAX-1.
 * If the FIFO is the shorter of the two it caps the window BELOW what the operator asked
 * for, silently and with no counter to show it -- exactly what happened at PEND_N=512,
 * where lanebuf 640/896/1023 all delivered a window of 511 and the resulting flat
 * throughput was read as the window saturating. Tie them together so the FIFO can never
 * again be the thing that decides the window. */
static_assert(NSS_PEND_N >= NSS_DL_NENT_MAX,
	      "deferred-recycle FIFO shorter than the deepest ring: it, not lanebuf, caps in-flight");
/* the identity recycle indexes the same table by BUFFER: every buffer of a lane's slice needs a slot */
static_assert(NSS_PEND_N >= NSS_DL_POOL_LANE / NSS_DL_BUFSZ,
	      "identity table shorter than the per-lane pool: a buffer past it can never be recycled");
static_assert((NSS_DL_BUFSZ & (NSS_DL_BUFSZ - 1u)) == 0, "DL buffer size must be a power of two (buffer index = shift)");
/* ★ Same law as PEND_N above, applied to the frame pool: a lane's slice must hold the
 * deepest pool its ring can address, or a multi-lane arm at that depth overlaps the next
 * lane's buffers -- two lanes handing the EDMA the same addresses, which is the wild-DMA
 * class this project has hunted repeatedly. Pinning the OLD value (256) here asserted only
 * that the constant had not changed; it never checked the constant against the thing it has
 * to cover, so it passed happily while the overlap was reachable. */
static_assert(NSS_DL_POOL_LANE / NSS_DL_BUFSZ >= NSS_DL_NENT_MAX - 1u,
	      "per-lane pool slice cannot hold the deepest ring: multi-lane pools would overlap");
/* (the companion "all slices fit the region" assert lives with the other NSS_DL_LANES_MAX
 * checks below -- NSS_DL_LANES_MAX is not defined yet at this point in the header) */

/* ---- live DDR carve disjointness ---------------------------------------- *
 * The production rxtx path owns these non-overlapping regions in the NSS
 * reserved DDR. A new carve that lands on a live region (the dl_wbm-vs-rbr
 * class, but in DDR) fails HERE. Bases are absolute; sizes are the worst case
 * the rig programs. Only the fixed single-instance regions are modelled — the
 * per-lane DL rings/pools are covered by the carve-invariant asserts above. */
#define NSS_RGN_EXC_OFF		0x220000u			/* exc ring window */
#define NSS_RGN_EXC_SZ		0x8000u				/* was 0x10000; the upper half is the rbr ring
								 * (the exc ring itself uses 256*32 = 8 KB) */
/* RX-ERROR BUFFER RETURN ring (ath11k patch 963, fw rbr_reclaim). ath11k re-posts each
 * errored RX buffer's {paddr|pdev, info1} here with its idr FROZEN, instead of
 * idr_remove+free+realloc -- which diverges the cookie<->buffer map the fw recycles by,
 * and makes the host a second producer on the fw-owned refill HP. One slot per buffer the
 * host can have in flight at once; sized past the whole SW2RXDMA pool so it cannot fill.
 * Lives in the old exc window's unused upper half, so it stays inside ath11k's
 * NSS_EXC_WIN ioremap (that patch bounds base/cap against the window). */
#define NSS_RBR_SLOTS		4096u				/* power of two; capmask = SLOTS-1 */
#define NSS_RGN_RBR_OFF		(NSS_RGN_EXC_OFF + NSS_RGN_EXC_SZ)
#define NSS_RGN_RBR_SZ		(NSS_RBR_SLOTS * NSS_RBR_ENT_SZ)	/* 32 KB -> ends exactly at the buftab */
/* LIVE cookie->buffer-paddr table (host-maintained, fw-read). One u32 paddr per
 * (pdev, buf_id); the HOST is the single writer (stamps at every SW2RXDMA refill
 * idr_alloc, clears at idr_remove), so the fw always recycles the buffer paddr
 * ath11k CURRENTLY has mapped for that cookie — never a stale arm-time snapshot
 * (the snapshot rots as the host churns cookies under native reap / exc-replace,
 * and recycling the stale paddr DMAs into freed memory = SoC heap corruption). */
#define NSS_BUFTAB_PDEVS	NSS_LPDEVS	/* ABI v2: indexed by the logical pdev */
/* The table must have a slot for EVERY buf_id ath11k can put in a refill cookie.
 * ath11k sizes the SoC refill idr to DP_RXDMA_BUF_RING_SIZE buffers but allocates
 * buf_ids in [1, bufs_max*3+1] (a 3x window that spreads reuse so a just-freed
 * cookie isn't re-issued while the fw may still recycle it). So the largest buf_id
 * is 3*DP_RXDMA_BUF_RING_SIZE; a table smaller than that leaves the high cookies
 * on the unprotected reaped-word0 path -> torn/stale recycle -> wild DMA. These
 * two constants MIRROR ath11k (dp.h); the ath11k patch static_asserts the mirror
 * equals the real value, and the assert below ties the table size to it -- so a
 * ring-size or idr-window change fails the build instead of silently under-sizing. */
#define NSS_REFILL_RING_SIZE	4096u	/* == ath11k DP_RXDMA_BUF_RING_SIZE (checked in the patch) */
#define NSS_REFILL_IDR_WINDOW	3u	/* == the '*3' in idr_alloc(.., bufs_max*3 + 1) */
#define NSS_REFILL_BUFID_MAX	(NSS_REFILL_RING_SIZE * NSS_REFILL_IDR_WINDOW)	/* largest buf_id */
#define NSS_BUFTAB_IDS		16384u	/* >= NSS_REFILL_BUFID_MAX (12288), rounded to a pow2 */
static_assert(NSS_BUFTAB_IDS > NSS_REFILL_BUFID_MAX,
	      "NSS_BUFTAB_IDS too small: a refill buf_id can exceed the table -> unprotected "
	      "cookie recycle -> wild DMA. Grow it past 3*NSS_REFILL_RING_SIZE.");
#define NSS_RGN_BUFTAB_OFF	0x280000u			/* ABI v2: 4 logical pdevs = 256 KB; the old 128 KB gap
								 * (+0x230000..+0x250000) is free again */
#define NSS_RGN_BUFTAB_SZ	(NSS_BUFTAB_PDEVS * NSS_BUFTAB_IDS * 4u)	/* 256 KB */
/* ---- UPLINK GEOMETRY carve (ABI v2): the REO / refill ring tables the fw reaps, staged by nss-peek
 * uplinkarm for EVERY offloaded device (the 0x400 mailbox could hold one device's 4+4). Read by the fw
 * with uncached moveios at config, like the lane geom. Entry = 8 words (32 B):
 *   REO  [0] ring base pa  [1] rsize (words)  [2] 0 (legacy ARM relay)  [3] this slot's relay HP-bridge
 *        word pa (NSS_RELAY_PA + slot*0x40 + HP_OFF + 4*ring; the fw derives the TP word from it)
 *        [4] HW HP-shadow pa (dmaprod)  [5] dev slot | lp base << 8 | is_qcn << 16  [6] hal_rx_desc size
 *   REF  [0] ring base pa  [1] rsize (words)  [2] cur hp  [3] hp shadow pa  [4] LMAC TP shadow pa  [5] lp
 * REF entry index == the logical pdev (a device's macs land at lp base + mac). */
#define NSS_RGN_ULGEOM_OFF	0x270000u
#define NSS_RGN_ULGEOM_SZ	0x1000u

#define NSS_ULG_ENT_SZ		32u
#define NSS_ULG_REO_OFF		0x000u				/* NSS_MAX_RING entries */
#define NSS_ULG_REF_OFF		0x100u				/* NSS_LPDEVS entries */
#define NSS_ULG_W5_DEV_SH	0u
#define NSS_ULG_W5_LP_SH	8u
#define NSS_ULG_W5_QCN_SH	16u
/* The two entry kinds as structs (phase 1, step 3): nss-peek's uplinkarm writes them, the
 * firmware's uplink_load_cfg reads them, both by NSS_ULG_REO_F(field) / NSS_ULG_REF_F(field). */
struct nss_ulg_reo {
	__le32	base;		/* [0] REO2SW dest ring base pa */
	__le32	rsize;		/* [1] ring size in words (entries * 16) */
	__le32	relay_legacy;	/* [2] 0 (the old ARM HP relay) */
	__le32	relay_hp_pa;	/* [3] this slot's relay HP-bridge word pa (0 = no TP relay); the fw derives the TP word */
	__le32	hw_hp_pa;	/* [4] HW HP shadow pa (dmaprod) */
	__le32	owner;		/* [5] dev slot << DEV_SH | lp base << LP_SH | is_qcn << QCN_SH */
	__le32	rx_desc_sz;	/* [6] hal_rx_desc size */
	__le32	hw_tp_pa;	/* [7] (ABI 3.4) the ring's TP register pa: the firmware writes it itself;
			 *     0 = the host relays it from the relay TP word */
};
struct nss_ulg_ref {
	__le32	base;		/* [0] SW2RXDMA refill ring base pa */
	__le32	rsize;		/* [1] ring size in words */
	__le32	hp;		/* [2] current HP (words) */
	__le32	hp_pa;		/* [3] HW refill HP doorbell pa */
	__le32	tp_pa;		/* [4] LMAC TP shadow pa */
	__le32	lp;		/* [5] logical pdev (== the entry index) */
	__le32	_rsv[2];	/* [6] [7] */
};
#define NSS_ULG_REO_F(f)	((unsigned int)offsetof(struct nss_ulg_reo, f))
#define NSS_ULG_REF_F(f)	((unsigned int)offsetof(struct nss_ulg_ref, f))
static_assert(sizeof(struct nss_ulg_reo) == NSS_ULG_ENT_SZ && sizeof(struct nss_ulg_ref) == NSS_ULG_ENT_SZ,
	      "uplink geometry entries are NSS_ULG_ENT_SZ bytes");
static_assert(NSS_ULG_REO_OFF + NSS_MAX_RING * NSS_ULG_ENT_SZ <= NSS_ULG_REF_OFF, "REO entries fit before the REF entries");
static_assert(NSS_ULG_REF_OFF + NSS_LPDEVS * NSS_ULG_ENT_SZ <= NSS_RGN_ULGEOM_SZ, "REF entries fit the carve");
/* ---- fw-private per-lpdev tables (ABI v2): refg claims (u8[4][IDS]), refg admit seq (u16[4][IDS]) and
 * the UL_RF_POOL recycle queues, which no longer fit the image's .bss/.scratch with 4 lpdevs. The loader
 * wipes it at insmod; only the fw touches it after. */
#define NSS_RGN_REFG_OFF	0x2c0000u
#define NSS_RGN_REFG_SZ		0x50000u
#define NSS_REFG_OUT_OFF	0x00000u			/* u8  [NSS_LPDEVS][NSS_BUFTAB_IDS] =  64 KB */
#define NSS_REFG_SEQ_OFF	0x10000u			/* u16 [NSS_LPDEVS][NSS_BUFTAB_IDS] = 128 KB */
#define NSS_REFG_POOL_OFF	0x30000u			/* {lo, info1} x pool x NSS_LPDEVS, pool <= 4096 (128 KB) */
static_assert(NSS_REFG_POOL_OFF + NSS_LPDEVS * 4096u * 8u <= NSS_RGN_REFG_SZ, "REFG carve: pool queues overrun");
/* the table is reached through the ioremap'd mbox/exc window; a stamp past its end
 * would scribble outside the mapping. (NSS_EXC_WIN_* live in the ath11k patch, so
 * this window-fit assert is enforced there alongside the DP_RXDMA_BUF_RING_SIZE mirror.) */
#define NSS_RGN_HANDOFF_OFF	0x250000u			/* 'NSSW' + relay + geom/vdev/peer */
#define NSS_RGN_HANDOFF_SZ	0x5000u				/* through the last PEER slot: NSS_PEER_OFF +
								 * NSS_HANDOFF_DEVS * NSS_PEER_SLOT = 0x255000,
								 * where the lane geometry starts */
static_assert(NSS_RELAY_OFF == NSS_RGN_HANDOFF_OFF + NSS_HANDOFF_DEVS * NSS_HANDOFF_SLOT, "the relay slots follow the handoff slots");
static_assert(NSS_PEER_OFF + NSS_HANDOFF_DEVS * NSS_PEER_SLOT <= NSS_RGN_HANDOFF_OFF + NSS_RGN_HANDOFF_SZ,
	      "every PEER slot nss_tables maps is inside the handoff carve (the fw refuses a table outside it)");
/* The offload exchanges buffers with the devices the logical pdev field can name: two (the SoC
 * and the QCN9074, all this board has). The carve holds all NSS_HANDOFF_DEVS slots, which every
 * reader scans; nss-wifi refuses a lane on a device past this count. */
#define NSS_HANDOFF_DEVS_FIT	2u
static_assert(NSS_HANDOFF_DEVS_FIT <= NSS_HANDOFF_DEVS, "the devices served have slots");
#define NSS_RGN_INJECT_OFF	0x680000u			/* EDMA-TX inject ring */
#define NSS_RGN_INJECT_SZ	0x20000u			/* inject + txcmpl (0x40680000/0x40690000) */
#define NSS_DL_LANES_MAX	4u				/* rig lane arrays are [4] */
/*
 * ---- the shutdown manifest (ABI 3.1): which ath11k RX buffers the firmware holds ----
 * A stop hands the radios back first (GO=0, every lane acked: no reap, recycle or refill runs
 * from then on), then sets MBF_SHUTDOWN to a fresh nonzero sequence. Each lane writes the uplink
 * injects it still has in flight (buffers the EDMA may yet read: the host reclaims them once the
 * inject rings drained) and echoes the sequence in lane_seq[li]; lane 0 also writes the extent of
 * each refill queue (the queues stay where they are, NSS_REFG_POOL_OFF, NSS_REFG_POOL_N entries
 * per logical pdev) and echoes it in rfq_seq. The host then holds the core: every buffer named
 * here is the host's again.
 */
#define NSS_RGN_SHUTDOWN_OFF	0x272000u
#define NSS_RGN_SHUTDOWN_SZ	0x1000u
#define NSS_REFG_POOL_N		3072u		/* refill queue entries per logical pdev */
static_assert(NSS_REFG_POOL_N <= 4096u, "the REFG carve holds 4096 queue entries per logical pdev");
#define NSS_UL_INFL_N		64u		/* uplink injects in flight per lane */
struct nss_sd_buf {
	__le32	lo;		/* the buffer's address, low word (as the refill entry has it) */
	__le32	info1;		/* buffer_addr_info1: the cookie and the address's high bits */
	__le32	lp;		/* its logical pdev (device slot * 2 + mac) */
};
struct nss_shutdown {
	__le32	rfq_seq;			/* = MBF_SHUTDOWN once rfq_hd/rfq_n are written */
	__le32	rfq_hd[NSS_LPDEVS];		/* the oldest queued entry */
	__le32	rfq_n[NSS_LPDEVS];		/* queued entries, from rfq_hd, wrapping at NSS_REFG_POOL_N */
	__le32	lane_seq[NSS_DL_LANES_MAX];	/* = MBF_SHUTDOWN once lane li's infl entries are written */
	__le32	infl_n[NSS_DL_LANES_MAX];
	struct nss_sd_buf infl[NSS_DL_LANES_MAX][NSS_UL_INFL_N];
	/*
	 * (ABI 3.11, NSS_CAP_SD_EXC) The exception ring's slots in [exc_ret_tail, exc_head) may hold a
	 * replacement the host returned and the firmware has not taken into a refill queue yet -- a
	 * buffer neither side would otherwise give back (up to a ring's worth under load). exc_seq =
	 * MBF_SHUTDOWN once both are written.
	 */
	__le32	exc_seq;
	__le32	exc_ret_tail;
	__le32	exc_head;
};
#define NSS_SD_F(f)		((unsigned int)offsetof(struct nss_shutdown, f))
static_assert(sizeof(struct nss_sd_buf) == 12u, "a manifest buffer entry is three words");
static_assert(sizeof(struct nss_shutdown) <= NSS_RGN_SHUTDOWN_SZ, "the shutdown manifest fits its carve");
#define NSS_RGN_DL_OFF		NSS_DL_RING_OFF		/* per-lane DL rings (lane1..) */
/* Lane L is placed at NSS_DL_RING_BASE + L*STRIDE for L = 1..NSS_DL_LANES_MAX, so the
 * span runs to base + (LANES_MAX+1)*STRIDE -- NOT 4 strides. Modelling only 4 left
 * lane 4's ring (0x40720000..0x40728000) outside every disjointness assert below, so
 * the compile-time carve check silently under-modelled by a full stride. */
#define NSS_RGN_DL_SZ		((NSS_DL_LANES_MAX + 1u) * NSS_DL_RING_STRIDE)
/* Reserved: the uplink bounce pool the inject copied each frame into. The inject is in place
 * since ABI 3 (the firmware never touches this carve); it stays carved because the scratch
 * carve is laid out after it. */
#define NSS_RGN_BOUNCE_OFF	0x730000u
#define NSS_BOUNCE_SLOTS	64u
#define NSS_RGN_BOUNCE_SZ	(NSS_BOUNCE_SLOTS * NSS_DL_BUFSZ)	/* 0x20000 */
/* txinject's 802.3 test-frame staging. It USED to sit at NSS_RGN_BOUNCE_PA -- an
 * undeclared collision with the live bounce pool, since rig_txinject also runs on
 * the production lanes/rxtx path while the uplink arm has the bounce pool armed.
 * Neither region was in this registry, so the very class of overlap the block below
 * exists to catch could not be caught for either of them. Parked in the gap between
 * the DL lane rings and the bounce pool. */
#define NSS_RGN_TXSTAGE_OFF	(NSS_RGN_DL_OFF + NSS_RGN_DL_SZ)
#define NSS_RGN_TXSTAGE_SZ	0x1000u
/* Synthetic/legacy DL scratch: the dltest/dlcont/dllive rigs' ingress rings, the ARM
 * PROD relay word and their frame pools. Not part of the production rxtx path, but it
 * is live DDR a new carve must not land on -- and its old base (0x40740000) sat INSIDE
 * the bounce pool, which is exactly the kind of overlap this registry exists to catch.
 * Moved above the pool; the rig addresses follow. */
#define NSS_RGN_SCRATCH_OFF	(NSS_RGN_BOUNCE_OFF + NSS_RGN_BOUNCE_SZ)
#define NSS_RGN_SCRATCH_SZ	(NSS_RGN_LANEXT_OFF - NSS_RGN_SCRATCH_OFF)
#define NSS_SCRATCH_RING_OFF	0x0000u		/* synthetic EDMA-RX dest ring */
#define NSS_SCRATCH_RELAY_OFF	0x1000u		/* ARM RXDESC_PROD relay word */
#define NSS_SCRATCH_FRM_OFF	0x2000u		/* synthetic frame buffers, stride NSS_DL_BUFSZ */
#define NSS_SCRATCH_DLRD_OFF	0x10000u	/* dllive RXDESC ring */
#define NSS_SCRATCH_DLRF_OFF	0x18000u	/* dllive RXFILL ring */
/* Per-lane geometry table (struct lane_geom[]), pointed at by MBF_DL_LANE_GEOM.
 * Host-written, fw-read: it is CONFIGURATION, so a stale copy from a previous
 * session is directly dangerous -- the image zeroes it before its release (NSS_RSC_INIT). */
#define NSS_RGN_LANEGEOM_OFF	0x255000u
#define NSS_RGN_LANEGEOM_SZ	0x1000u
/*
 * ★ LIVE QUEUE TUNING (ABI 3.8, NSS_CAP_LIVE_TUNE): the bandwidth-vs-latency profile of a lane, one
 * entry per worker lane past the geometry table in the same carve. The host writes it at any time
 * (nss-wifi lane_profile); the lane reads it at the end of every airtime-limit interval (100 ms) and
 * takes each field it accepts: a target in [NSS_LANE_TUNE_MIN_US, NSS_LANE_TUNE_MAX_US], a cap
 * ceiling in [64, the lane's configured cap]. 0, or a value out of range, is the image's default
 * (the carve is zeroed at every load). Measured 2026-10-19 (dev box 2x2, own-download offloaded
 * UDP RTT): 5 GHz 1.65 G / 13.9 ms (5 ms / 2.5 ms) .. 1.45 G / 8.1 ms (2 ms / 1 ms / cap 512);
 * 6 GHz 1.74 G / 14.0 ms .. 1.51 G / 7.6 ms.
 */
struct nss_lane_tune {
	__le32	aql_us;		/* the airtime queue limit's radio sojourn target (us) */
	__le32	codel_us;	/* the RXDESC backlog's CoDel target (us) */
	__le32	cap;		/* the in-flight cap's ceiling (frames) */
	__le32	sparse_tid;	/* (ABI 3.9) the TID for a sparse flow's frames, 1-7; 0 = off */
};
/*
 * ★ SPARSE FLOWS AHEAD OF THE BULK (ABI 3.9, NSS_CAP_SPARSE_TID). Every frame of one station shares
 * one radio queue per TID, so a game's packet waited behind its own client's download -- the
 * offload has no per-flow queueing (mac80211's fq_codel never sees these frames). The PPE already
 * finds sparse flows (under 80 packets a second, qca_ppe sparse_flows) and gives their entries
 * internal priority NSS_PPE_SPARSE_PRI, which the EDMA writes into the frame's RX preheader
 * (word 2, bits 27:24; silicon 2026-10-19: 0xc for a 50 Hz UDP flow, 0 for the TCP bulk, 0 with
 * sparse_flows off). A lane with sparse_tid set reads that word for a frame of at most
 * NSS_SPARSE_LEN_MAX bytes (a bulk frame costs nothing) and raises the frame's TID to sparse_tid
 * (5 = video, 6 = voice), keeping a higher one the frame's DSCP already asks for.
 */
/*
 * ★ PRIORITY FLOWS (ABI 3.10, NSS_CAP_PRIO_FLOWS). A flow the ruleset gives a priority (nftables
 * "meta priority set" before "flow add": a device the user put first) carries it into its PPE
 * entry, both directions, and priorities NSS_PPE_PRIO_MIN to NSS_PPE_SPARSE_PRI are the PPE's top
 * band, served ahead of the bulk on a shaped port. A lane with sparse_tid set sends every frame of
 * such a flow on sparse_tid as well, whatever its length: the Wi-Fi half of the same priority.
 */
#define NSS_PPE_PRIO_MIN	8u		/* qca_ppe: priorities 8 and up are the top band */
#define NSS_PPE_SPARSE_PRI	12u		/* qca_ppe PPE_QOS_SPARSE_PRI */
#define NSS_RXPH_W2_INT_PRI_SH	24u		/* EDMA RX preheader word 2: the PPE's internal priority */
#define NSS_RXPH_W2_INT_PRI_MASK 0xfu
#define NSS_SPARSE_LEN_MAX	1024u
#define NSS_LANE_TUNE_OFF	0x800u		/* in NSS_RGN_LANEGEOM, past the geometry table */
#define NSS_LANE_TUNE_MIN_US	500u
#define NSS_LANE_TUNE_MAX_US	20000u
#define NSS_LANE_TUNE_CAP_MIN	64u
static_assert(NSS_LANE_TUNE_OFF >= NSS_DL_LANES_MAX * NSS_LANE_GEOM_W * 4u &&
	      NSS_LANE_TUNE_OFF + NSS_DL_LANES_MAX * sizeof(struct nss_lane_tune) <= NSS_RGN_LANEGEOM_SZ,
	      "the lane tuning table sits past the geometry table, inside its carve");
/* The firmware's own per-lane tables (ABI 3.5), too large for its image: per worker lane, the
 * in-flight table (u32 [NSS_PEND_N], keyed by buffer index), the stash of free buffers the RXFILL
 * ring cannot hold yet (u16 [NSS_PEND_N]) and the backlog of frames taken off the RXDESC ring while
 * the lane waits on its radio ({u16 buffer, u16 length, u32 arrival} [NSS_PEND_N]). Only the
 * firmware reads or writes them; the image zeroes the carve before its release (NSS_RSC_INIT). It
 * is where the frame pools were, below core 1's half. */
#define NSS_RGN_LANEXT_OFF	0x780000u
#define NSS_LANEXT_STRIDE	0x20000u	/* 8192 x (4 + 2 + 8) B = 112 KB, padded */
#define NSS_RGN_LANEXT_SZ	(NSS_DL_LANES_MAX * NSS_LANEXT_STRIDE)
static_assert(NSS_PEND_N * (4u + 2u + 8u) <= NSS_LANEXT_STRIDE, "a lane's firmware tables fit its stride");
static_assert(NSS_RGN_LANEXT_OFF + NSS_RGN_LANEXT_SZ <= 0x800000u, "the lane tables stay in core 0's half");
#define NSS_RGN_POOL_OFF	NSS_DL_POOL_OFF		/* per-lane DL frame pools */
#define NSS_RGN_POOL_SZ		(NSS_DL_POOL_END_OFF - NSS_DL_POOL_OFF)
NSS_RGN_DISJOINT(NSS_RGN_MBOX_OFF,   NSS_MB_SIZE,       NSS_RGN_EXC_OFF,     NSS_RGN_EXC_SZ);
NSS_RGN_DISJOINT(NSS_RGN_EXC_OFF,    NSS_RGN_EXC_SZ,    NSS_RGN_BUFTAB_OFF,  NSS_RGN_BUFTAB_SZ);
NSS_RGN_DISJOINT(NSS_RGN_EXC_OFF,    NSS_RGN_EXC_SZ,    NSS_RGN_RBR_OFF,     NSS_RGN_RBR_SZ);
NSS_RGN_DISJOINT(NSS_RGN_RBR_OFF,    NSS_RGN_RBR_SZ,    NSS_RGN_BUFTAB_OFF,  NSS_RGN_BUFTAB_SZ);
NSS_RGN_DISJOINT(NSS_RGN_MBOX_OFF,   NSS_MB_SIZE,       NSS_RGN_RBR_OFF,     NSS_RGN_RBR_SZ);
NSS_RGN_DISJOINT(NSS_RGN_BUFTAB_OFF, NSS_RGN_BUFTAB_SZ, NSS_RGN_HANDOFF_OFF, NSS_RGN_HANDOFF_SZ);
NSS_RGN_DISJOINT(NSS_RGN_EXC_OFF,    NSS_RGN_EXC_SZ,    NSS_RGN_HANDOFF_OFF, NSS_RGN_HANDOFF_SZ);
NSS_RGN_DISJOINT(NSS_RGN_HANDOFF_OFF, NSS_RGN_HANDOFF_SZ, NSS_RGN_INJECT_OFF, NSS_RGN_INJECT_SZ);
NSS_RGN_DISJOINT(NSS_RGN_INJECT_OFF, NSS_RGN_INJECT_SZ, NSS_RGN_DL_OFF,      NSS_RGN_DL_SZ);
/* fast-path B flow-set table: host-written (qca_ppe's flow offload), fw-read
 * (fp_lookup). 4-WAY SET-ASSOCIATIVE (see NSS_FP_SET_WAYS below), slot index
 * bucket = nss_fp_hash(5tuple) & NSS_FP_SET_CAPMASK,
 * NSS_FP_FLOW_SZ bytes per entry, four u32 words written with writel() (so no
 * struct or endianness question: host-writel <-> fw-u32-load is the identity
 * every mbox field relies on):
 *   w0 = pre-NAT src IP (host order)   w1 = dst IP (host order)
 *   w2 = sport | dport << 16           w3 = proto | NSS_FP_FLOW_VALID
 * The host writes w3 LAST to arm an entry and clears it to retire one.
 * THIS is the one definition of the layout and the hash: the fw aliases both,
 * and qca_ppe and nss_wifi_flow.c include it. Lives inside the host's mapped mbox
 * window. */
#define NSS_FP_SET_OFF		0x260000u	/* table base = NSS_DDR_PA + this (0x40260000) */
#define NSS_FP_SET_CAPMASK	0x3ffu		/* 1024 slots * 16B = 0x4000 (256 sets of 4 ways) */
#define NSS_FP_FLOW_SZ		16u
/* ★ THE 4-WAY CONTRACT (2026-09-30; 2-way 2026-09-29). Direct-mapped, two live flows
 * hashing to one bucket left the loser unarmed for its whole life (every frame an exception
 * seed: measured one three-radio run in four, 1.6-3.1 M seeds/min); 2-way still left a third
 * colliding flow out with ~40 uplink-direction flows. A SET is the four 16-B slots of two
 * consecutive 32-B lines (64 B, 64-B aligned): set = bucket & ~3, its ways are slots
 * set .. set|3 (slot = the index above; the hit counters below are per slot too).
 *  - fw: invalidates both lines (prefetching the second), then compares ways 0..3 in order,
 *    each word-for-word (w3 first), first hit wins; a hit counts against the slot it matched
 *    in. The table base must be NSS_FP_SET_ALIGN-aligned (the fw misses everything
 *    otherwise) and the last way is set | (capmask & 3), so a capmask that is not pow2-1
 *    never reads past the mask.
 *  - host: a flow is armed in AT MOST ONE way: the one already holding its words, else the
 *    way holding its own older words (a new salt), else a free way (no VALID) -- its hashed
 *    slot (bucket), then the line partner (bucket ^ 1), then the other line's two ways.
 *    All four held by other live flows: left unarmed (its frames take the host path) and
 *    counted; never evicts. Disarm, refresh and the hit-counter read use the slot the
 *    flow is in, never the recomputed bucket. Word 3 still goes last, and a slot
 *    holding VALID is cleared (w3 = 0) before its words are overwritten. */
#define NSS_FP_SET_WAYS		4u
#define NSS_FP_SET_ALIGN	(NSS_FP_SET_WAYS * NSS_FP_FLOW_SZ)	/* 64: one set = two lines */
#define NSS_FP_W_SRC_IP		0u
#define NSS_FP_W_DST_IP		4u
#define NSS_FP_W_PORTS		8u
#define NSS_FP_W_PROTO		12u
#define NSS_FP_DST_PORT_SHIFT	16
#define NSS_FP_FLOW_VALID	(1u << 8)	/* w3 bit 8: entry live */
/* w3 bit 9 (2026-09-28): an IPv6 flow. w0/w1 then hold nss_fp_fold6() of the source and
 * destination addresses (each 128-bit address as four host-order u32, most significant
 * first) and the bucket is nss_fp_hash() of the folds. The fold is lossy: two IPv6 flows
 * whose folds collide on the same ports would both hit, and the second one's frames go to
 * the PPE, whose own full 128-bit lookup misses and drops them -- the same outcome as a
 * frame of a flow that was never armed, confined to the colliding flow. */
#define NSS_FP_FLOW_V6		(1u << 9)
/* w3 bits 10..31 (2026-09-29): nss_fp_mactag() of the client's MAC, the frame's source
 * address. A WiFi station cannot transmit with another station's address, so an armed
 * entry only ever lets its OWN client's frames skip the host: without the tag, a station
 * on one SSID that guessed another client's live 5-tuple had its spoofed frames injected
 * into that flow -- across a guest/LAN boundary once guest bridges route in the PPE. The
 * tag is salted (MBF_FP_SALT, random per boot), so a colliding MAC cannot be searched
 * for offline; 22 bits leave an online search of ~2M associations. */
#define NSS_FP_TAG_SH		10
#define NSS_FP_TAG_MASK		(0x3fffffu << NSS_FP_TAG_SH)
/* ★ LAYER-2 (BRIDGED) ENTRIES (2026-09-30, requirement l). A WiFi client sending to a wired
 * host on its own bridge is never routed, so it never gets a 5-tuple entry. An entry whose w3
 * protocol byte is NSS_FP_L2_PROTO (never a TCP/UDP number) is a layer-2 one:
 *   w0 = destination MAC bytes 0..3, big-endian    w1 = destination MAC bytes 4..5 << 16
 *   w2 = the EGRESS, not part of the key: NSS_FP_L2_EG | port | vid << NSS_FP_L2_VID_SH
 *   w3 = NSS_FP_L2_PROTO | NSS_FP_FLOW_VALID | nss_fp_mactag() of the SOURCE client
 * bucket = nss_fp_hash(w0, w1, 0, 0, NSS_FP_L2_PROTO), same 4-way set rules. The fw probes it
 * only after the 5-tuple missed, and only a w2 with NSS_FP_L2_EG set is a hit. A hit leaves
 * the lane straight out EDMA port `port` (dst_info, bypassing the PPE), first tagged 802.1Q
 * with `vid` when it is nonzero: a cascaded switch forwards by the FDB of its bridge VID and
 * floods an untagged frame (VLAN 1) to every port. Port 0 (the CPU port, never a useful
 * directed egress) means NO directive: the frame enters the PPE pipeline at the CPU port,
 * where a per-client rule hands it to another WiFi lane (WiFi -> WiFi). The host arms a pair
 * only after its own bridge forwarded it (isolation, guest bridges and filters decided). */
#define NSS_FP_L2_PROTO		0xfeu
#define NSS_FP_L2_EG		(1u << 31)
#define NSS_FP_L2_PORT_MASK	0xffu
#define NSS_FP_L2_VID_SH	16
#define NSS_FP_L2_VID_MASK	(0xfffu << NSS_FP_L2_VID_SH)
#define NSS_RGN_FPSET_OFF	NSS_FP_SET_OFF
#define NSS_RGN_FPSET_SZ	((NSS_FP_SET_CAPMASK + 1u) * NSS_FP_FLOW_SZ)
static_assert(NSS_FP_W_PROTO + 4u == NSS_FP_FLOW_SZ, "fp_flow is four words, w3 last");
static_assert(NSS_FP_SET_WAYS == 4u && NSS_FP_SET_ALIGN == 64u, "a set is two 32-B lines of four ways");
static_assert(!(NSS_RGN_FPSET_OFF & (NSS_FP_SET_ALIGN - 1u)), "the flow-set base must be set-aligned");
static_assert((NSS_FP_SET_CAPMASK & (NSS_FP_SET_WAYS - 1u)) == NSS_FP_SET_WAYS - 1u,
	      "the slot count must be an even multiple of the ways (whole sets)");

/* 5-tuple -> bucket hash (host order). Plain C types: this header is compiled by the
 * kernel, the ubi32 fw and host tests, which do not share a u32. */
static inline unsigned int nss_fp_hash(unsigned int sip, unsigned int dip,
				       unsigned short sp, unsigned short dp,
				       unsigned char proto)
{
	unsigned int h = sip * 2654435761u + dip * 40503u +
			 (((unsigned int)sp << 16) ^ dp) + proto;

	h ^= h >> 15;
	return h;
}
/* 128-bit IPv6 address (a0 = its first four bytes as a host-order u32) -> the 32-bit word
 * an IPv6 flow-set entry and its hash carry. Every word is multiplied by its own odd
 * constant, so a change anywhere in the address changes the fold. */
static inline unsigned int nss_fp_fold6(unsigned int a0, unsigned int a1,
					unsigned int a2, unsigned int a3)
{
	unsigned int h = (a0 * 2654435761u) ^ (a1 * 2246822519u) ^
			 (a2 * 3266489917u) ^ (a3 * 668265263u);

	h ^= h >> 16;
	return h;
}
/* MAC (hi = bytes 0..3, lo = bytes 4..5, as big-endian integers) -> the w3 tag bits. */
static inline unsigned int nss_fp_mactag(unsigned int salt, unsigned int hi, unsigned int lo)
{
	unsigned int h = (hi ^ salt) * 2654435761u;

	h ^= (lo + (salt >> 7)) * 2246822519u;
	h ^= h >> 15;
	h *= 3266489917u;
	h ^= h >> 13;
	return (h << NSS_FP_TAG_SH) & NSS_FP_TAG_MASK;
}
/* Per-slot fast-path HIT COUNTERS (fw writes, host reads): one u32 per flow-set slot (way),
 * laid out immediately after the flow-set table so both sides derive the base from the
 * table geometry they already share. The fw publishes the base in MBF_FP_HITS_BASE (0 =
 * a blob that does not count hits). ppe_flowtable uses the delta as the flowtable
 * keepalive, because the HPPE's own flow counters read 0 (enable unknown). */
#define NSS_FP_HITS_OFF		(NSS_FP_SET_OFF + NSS_RGN_FPSET_SZ)	/* 0x264000 */
#define NSS_RGN_FPHITS_OFF	NSS_FP_HITS_OFF
#define NSS_RGN_FPHITS_SZ	((NSS_FP_SET_CAPMASK + 1u) * 4u)	/* 4 KB */
NSS_RGN_DISJOINT(NSS_RGN_HANDOFF_OFF, NSS_RGN_HANDOFF_SZ, NSS_RGN_LANEGEOM_OFF, NSS_RGN_LANEGEOM_SZ);
NSS_RGN_DISJOINT(NSS_RGN_LANEGEOM_OFF, NSS_RGN_LANEGEOM_SZ, NSS_RGN_FPSET_OFF, NSS_RGN_FPSET_SZ);
NSS_RGN_DISJOINT(NSS_RGN_HANDOFF_OFF, NSS_RGN_HANDOFF_SZ, NSS_RGN_FPSET_OFF, NSS_RGN_FPSET_SZ);
NSS_RGN_DISJOINT(NSS_RGN_FPSET_OFF,  NSS_RGN_FPSET_SZ,  NSS_RGN_INJECT_OFF,  NSS_RGN_INJECT_SZ);
NSS_RGN_DISJOINT(NSS_RGN_FPSET_OFF,  NSS_RGN_FPSET_SZ,  NSS_RGN_FPHITS_OFF,  NSS_RGN_FPHITS_SZ);
NSS_RGN_DISJOINT(NSS_RGN_FPHITS_OFF, NSS_RGN_FPHITS_SZ, NSS_RGN_INJECT_OFF,  NSS_RGN_INJECT_SZ);
NSS_RGN_DISJOINT(NSS_RGN_ULGEOM_OFF, NSS_RGN_ULGEOM_SZ, NSS_RGN_BUFTAB_OFF,  NSS_RGN_BUFTAB_SZ);
NSS_RGN_DISJOINT(NSS_RGN_ULGEOM_OFF, NSS_RGN_ULGEOM_SZ, NSS_RGN_INJECT_OFF,  NSS_RGN_INJECT_SZ);
NSS_RGN_DISJOINT(NSS_RGN_ULGEOM_OFF, NSS_RGN_ULGEOM_SZ, NSS_RGN_FPHITS_OFF,  NSS_RGN_FPHITS_SZ);
NSS_RGN_DISJOINT(NSS_RGN_BUFTAB_OFF, NSS_RGN_BUFTAB_SZ, NSS_RGN_REFG_OFF,    NSS_RGN_REFG_SZ);
NSS_RGN_DISJOINT(NSS_RGN_REFG_OFF,   NSS_RGN_REFG_SZ,   NSS_RGN_INJECT_OFF,  NSS_RGN_INJECT_SZ);
NSS_RGN_DISJOINT(NSS_RGN_BUFTAB_OFF, NSS_RGN_BUFTAB_SZ, NSS_RGN_INJECT_OFF,  NSS_RGN_INJECT_SZ);
NSS_RGN_DISJOINT(NSS_RGN_HANDOFF_OFF, NSS_RGN_HANDOFF_SZ, NSS_RGN_FPHITS_OFF, NSS_RGN_FPHITS_SZ);
NSS_RGN_DISJOINT(NSS_RGN_DL_OFF,     NSS_RGN_DL_SZ,     NSS_RGN_POOL_OFF,    NSS_RGN_POOL_SZ);
NSS_RGN_DISJOINT(NSS_RGN_DL_OFF,      NSS_RGN_DL_SZ,      NSS_RGN_BOUNCE_OFF,  NSS_RGN_BOUNCE_SZ);
NSS_RGN_DISJOINT(NSS_RGN_TXSTAGE_OFF, NSS_RGN_TXSTAGE_SZ, NSS_RGN_BOUNCE_OFF,  NSS_RGN_BOUNCE_SZ);
NSS_RGN_DISJOINT(NSS_RGN_BOUNCE_OFF,  NSS_RGN_BOUNCE_SZ,  NSS_RGN_SCRATCH_OFF, NSS_RGN_SCRATCH_SZ);
NSS_RGN_DISJOINT(NSS_RGN_SCRATCH_OFF, NSS_RGN_SCRATCH_SZ, NSS_RGN_POOL_OFF,    NSS_RGN_POOL_SZ);
NSS_RGN_DISJOINT(NSS_RGN_SCRATCH_OFF, NSS_RGN_SCRATCH_SZ, NSS_RGN_LANEXT_OFF,  NSS_RGN_LANEXT_SZ);
NSS_RGN_DISJOINT(NSS_RGN_LANEXT_OFF, NSS_RGN_LANEXT_SZ, NSS_RGN_POOL_OFF,    NSS_RGN_POOL_SZ);
NSS_RGN_DISJOINT(NSS_RGN_DL_OFF,      NSS_RGN_DL_SZ,      NSS_RGN_SCRATCH_OFF, NSS_RGN_SCRATCH_SZ);
#undef NSS_RGN_DISJOINT

/* ★ Per-lane uplink egress carve must FIT the regions it is cut from. Silently running
 * off the end of the inject region would put a TX descriptor ring on top of whatever
 * follows -- the exact class of undeclared overlap the registry above exists to catch. */
static_assert(NSS_DL_LANES_MAX * NSS_INJ_LANE_STRIDE <= NSS_INJ_TXCMPL_OFF,
	      "per-lane TXDESC rings overflow into the txcmpl half of the inject region");
static_assert(NSS_INJ_TXCMPL_OFF + NSS_DL_LANES_MAX * NSS_INJ_LANE_STRIDE <= NSS_RGN_INJECT_SZ,
	      "per-lane TXCMPL rings overflow the inject region");
static_assert((28u + NSS_TXGEOM_RINGS_MAX * 8u) * 4u <= NSS_TXGEOM_SLOT,
	      "TXGEOM WBM entries would run past the per-dev slot");
static_assert(NSS_RGN_POOL_SZ / NSS_DL_POOL_SLICES / NSS_DL_BUFSZ >= NSS_DL_NENT_MAX,
	      "the fallback pool area cannot give each region lane a ring-deep slice");
static_assert(NSS_DL_LANES_MAX * NSS_LANEXT_STRIDE <= NSS_RGN_LANEXT_SZ,
	      "per-lane firmware tables overflow their carve");

/* ---- struct mbox field offsets (relative to the per-core mailbox base) -- *
 * EVERY live field, host- and fw-side. Rows marked [ath11k] are owned by the
 * mac80211 ath11k patches (they carry literal copies of these values -- if you
 * change one, change the patch AND this table in the same commit). Never carve
 * a new field without adding it here: this table is the collision registry. */
#define MBF_GO			0x000u	/* [ath11k 965/971] REO OWNERSHIP word (fw READS it, un-retired
					 * 2026-07-09): 2 = host granted the UL REO rings (written ONLY by
					 * ath11k -- relay-tick grant at offload=Y, autoq re-arm); else the
					 * fw MUST NOT reap REO (native owns). F1.2/autoq/teardown write 0
					 * to revoke; fw re-seeds tp=HW HP at every 0->2 grant. dl_spsc
					 * arms geometry, GO grants ownership. Rig writes 2 only via the
					 * ulgo=1 bench override. */
#define MBF_SHUTDOWN		0x010u	/* H2N (ABI 3.1): a fresh nonzero sequence asks every lane for the
					 * shutdown manifest (NSS_RGN_SHUTDOWN_OFF); read only under GO=0.
					 * On the GO line, which every lane already reads each pass. */
#define MBF_PCIE_HOLD		0x014u	/* H2N (ABI 3.4): nonzero = the firmware writes no PCIe register
					 * (a lane's TCL head / WBM tail, a REO tail) until it clears; the
					 * pointers are still published for the host. Set before a PCIe
					 * device powers down (reboot, teardown): a BAR access after that is
					 * an SError. On the GO line, read every pass. */
#define MBF_LANE_GONE		0x018u	/* H2N (ABI 3.4): bit li = worker lane li's radio is gone (its device
					 * tore down): the lane drains its RXDESC ring and gives every buffer
					 * straight back to its RXFILL, never to the radio. Without it the
					 * buffers stranded in the dead radio drain RXFILL and the EDMA's one
					 * RX engine waits on that ring for good -- every RX ring stops, the
					 * host's included. Cleared at the arm. On the GO line. */
#define MBF_N_REO		0x004u	/* H2N: REO dest rings to reap */
#define MBF_N_REFILL		0x008u	/* H2N: SW2RXDMA refill rings */
#define MBF_REO_BLOCK		0x040u	/* H2N: reo[4][8] {base,rsize,relay,tp,hwhp,..} */
#define MBF_REF_BLOCK		0x0c0u	/* H2N: ref[4][8] {base,rsize,hp,hp_pa,tp_pa} */
#define MBF_DSCP_TID		0x140u	/* H2N (ABI 3.4): DSCP -> 802.11 TID for the downlink, the AP's QoS map
					 * resolved as cfg80211_classify8021d does: 64 x 4 bits, 8 per word
					 * (DSCP d at word d/8, bits 4*(d%8)) -- 8 words, to 0x15f */
#define MBF_DSCP_TID_MAGIC	0x160u	/* H2N: NSS_DSCP_TID_MAGIC once MBF_DSCP_TID holds a table; else the
					 * firmware keeps its built-in RFC 8325 default (no QoS map) */
#define NSS_DSCP_TID_MAGIC	0x50435344u	/* 'DSCP' */
#define NSS_DSCP_TID_WORDS	8u
#define MBF_INJ_BASE		0x164u	/* H2N: EDMA-TX inject ring base (0=off) */
#define MBF_INJ_CAPMASK		0x168u
#define MBF_INJ_HP_PA		0x170u
#define MBF_INJ_CIDX		0x178u
#define MBF_UP_DESC_SZ		0x180u
#define MBF_UP_IS_QCN		0x184u	/* ABI v2: legacy (per-ring is_qcn lives in the UL geom) */
#define MBF_UL_GEOM_PA		0x190u	/* H2N: NSS_RGN_ULGEOM_PA when staged (ABI v2); 0 = no uplink geometry */
#define MBF_CMPL_PROD_PA	0x188u
#define MBF_CMPL_CONS_PA	0x18cu
#define MBF_DONE		0x204u
#define MBF_TOTAL		0x208u
#define MBF_REO_TP		0x220u	/* N2H: reo_tp[4] */
#define MBF_REF_HP		0x230u	/* N2H: ref_hp[4] */
#define MBF_INJ_HEAD		0x24cu
#define MBF_TX_BASE		0x270u	/* H2N: shared TCL ring geometry (N=1) */
#define MBF_TX_HP		0x274u
#define MBF_TX_NENT		0x278u
#define MBF_TX_ESIZE		0x27cu
#define MBF_TX_RBM		0x280u
#define MBF_TX_HP_PA		0x284u
#define MBF_TX_TCLMETA		0x288u	/* H2N: vdev TX context */
#define MBF_TX_SEARCH		0x28cu
#define MBF_TX_AST		0x290u
#define MBF_TX_LMAC		0x294u
#define MBF_TX_PEER_TBL		0x298u	/* H2N: dst-MAC->vdev table base (was 0x2b4; moved so
					 * cache line 0x2a0 is fw-owned — see the LINE LAW below) */
#define MBF_TX_VDEV_TBL		0x29cu	/* (was 0x2b8) */
/* ★ SINGLE-OWNER CACHE-LINE LAW (s53l 2026-07-16): every 32-byte line of the mbox must be
 * written by ONE side only (host/ath11k writel OR fw cached+flush). The fw's flush is a LINE
 * writeback — flushing one fw counter wrote back the whole line and clobbered host-written
 * knobs sharing it (silicon: dl_phase's every-pass flush re-published fw-stale dl_ddr_poll
 * over the host's write -> the 3l lane0 detect/consume divergence; dl_badbuf's flush on the
 * dl_spsc line = the "03 03" config-not-seen stalls). Line 0x2a0 = fw-flushed N2H. */
#define MBF_DL_PHASE		0x2a0u	/* N2H: hot-path stage marker (was 0x338) */
#define MBF_DL_COMPLETED	0x2a4u	/* N2H (was 0x320) */
#define MBF_DL_BADBUF		0x2a8u	/* N2H (was 0x348 — the dl_spsc line!) */
#define MBF_DL_THROTTLED	0x2acu	/* N2H (was 0x308 — the H2N wbm-geometry line) */
#define MBF_DL_PREHDR		0x2d0u	/* H2N: EDMA RX pre-header bytes (=NSS_DL_PREHDR_B)
					 * ⚠ 0x2d4/0x2d8/0x2dc/0x2e0/0x2e8/0x2ec are NOT free: the legacy
					 * dlcont/dllive synthetic arm writes them (dl_hp, dl_hp_pa, ...). */
#define MBF_DL_REAPED		0x2f0u	/* N2H (legacy publish; live = lane ctr) — line 0x2e0 fw-owned */
#define MBF_DL_RESOLVED		0x2f4u
#define MBF_DL_MISSED		0x2f8u
#define MBF_DL_DONE		0x2fcu	/* [ath11k] pinned */
#define MBF_DL_RF_BUFSZ		0x300u	/* H2N: RXFILL buffer size (fw recycle word1) */
#define MBF_DL_INFLIGHT_CAP	0x304u	/* H2N: max in-flight TCL (fw clamps < NSS_PEND_N) */
#define MBF_DL_RF_HP		0x308u	/* H2N: RXFILL prefill count (rf_hp prime) (was 0x2e4,
					 * polluting the fw-owned dl_reaped line) */
#define MBF_DL_WBM_BASE		0x30cu	/* H2N: WBM completion ring (0=off) */
#define MBF_DL_WBM_HP_PA	0x310u
#define MBF_DL_WBM_NENT		0x314u
#define MBF_DL_WBM_ESIZE	0x318u
#define MBF_DL_WBM_TP_PA	0x31cu
#define MBF_UL_INFLIGHT_CAP	0x324u	/* H2N: max EDMA-TX injects per UL reap batch (0=unbounded; burst
					 * bound vs depth-8 AXI lock) (was 0x388 on the fw nss_pass line) */
#define MBF_DL_SPSC		0x340u	/* H2N: config-ready (host sets LAST) */
#define MBF_DL_NENT		0x344u	/* H2N: EDMA RXDESC/RXFILL depth; MUST match the
					 * programmed SIZE regs (the 2026-07-08 lesson) */
#define MBF_DL_LANE_GEOM	0x34cu	/* H2N: lane_geom[] table phys (0 = no lane staged: they park) */
#define MBF_DL_POOL_LO		0x354u	/* H2N: DL frame-pool lower bound (INCLUSIVE) for the fw's buf_oob
					 * garbage filter. Required because the 6 GHz QCN9074 (PCIe) cannot
					 * DMA the nss_region carve, so its DL pool is dma_alloc_coherent and
					 * lands outside the fw's old hardcoded 0x40000000..0x48000000 window
					 * -> every reaped frame was discarded as out-of-bounds (reaped>0,
					 * resolved=0, badbuf==reaped). 0 = fw falls back to the legacy window. */
#define MBF_DL_POOL_HI		0x358u	/* H2N: DL frame-pool upper bound (EXCLUSIVE) */
#define MBF_EXC_BASE		0x35cu	/* [ath11k 961] exc ring base */
#define MBF_EXC_CAPMASK		0x360u	/* [ath11k 961] */
#define MBF_EXC_HEAD		0x364u	/* [ath11k 961] N2H produce idx */
#define MBF_DL_CORRECTED	0x368u	/* N2H diag: buf_table[cookie] corrections */
#define MBF_BUFTAB_BASE		0x36cu	/* [ath11k 972] H2N: live cookie->paddr table phys
					 * (NSS_RGN_BUFTAB_PA; 0 = fw uses its arm-time .bss build) */
/* ---- fast-path B flow-set (RESTORED 2026-07-11): the production UL classify.
 * The PPE DROPS a flow-miss on ipq8074 (same-port cpu_port->cpu_port punt), and
 * the L2 dst MAC can't tell to-router from to-internet (both = bridge MAC), so
 * flow-set membership is the ONLY correct inject discriminator. The host
 * (ppe_flowtable) publishes each HW-offloaded WiFi SNAT flow's pre-NAT 5-tuple
 * into a direct-mapped DDR table; the fw injects a reaped UL frame ONLY on a
 * set HIT and excepts everything else to the host (EAPOL/mcast as before, plus
 * every set MISS = the SEED whose first packets reach conntrack and program
 * the PPE entry + this set). The rxtx8 strip's interim inject-everything
 * classify black-holed all no-flow-entry traffic under offload=Y (to-router
 * pings, every new-flow first packet -> no NAT flow could ever establish). */
#define MBF_FP_SET_BASE		0x370u	/* H2N: flow-set table base paddr (0=off) */
#define MBF_FP_SET_CAPMASK	0x374u	/* H2N: table buckets-1 (pow2-1) */
#define MBF_FP_INJECTED		0x378u	/* N2H diag: frames injected on set hit */
#define MBF_FP_SEEDED		0x37cu	/* N2H diag: unicast excepted as seed/miss */
#define MBF_FP_HITS_BASE	0x39cu	/* N2H: base paddr of the per-bucket fast-path hit counters
					 * (0 = this blob does not publish them). See NSS_RGN_FPHITS_PA. */
#define MBF_FP_MISS_WHY		0x388u	/* N2H diag: WHY the last fp_lookup missed -- fp_seeded
					 * counts a LAYOUT reject and a real table miss the
					 * same, so it cannot tell them apart on its own.
					 * [7:0] 1=etype!=0800 2=IHL!=5 3=proto!=tcp/udp
					 * 4=5-tuple absent 5=v6 version 6=IPv4 fragment
					 * 7=frame too short; [15:8]=b[12] [23:16]=b[13]
					 * (observed etype) [31:24]=b[14] (ver|IHL) */
#define MBF_REFG_DUP		0x380u	/* N2H diag: recycles rejected by refg_admit (dup-gate) */
#define MBF_REFILL_NOPD		0x384u	/* N2H diag: recycles skipped (bad pd / no rf_base) */
#define MBF_UL_THROTTLED	0x38cu	/* N2H diag: reap_pass calls that hit the UL inject cap
					 * (line 0x380 is fw-owned now: the UL H2N knobs moved to 0x324..0x32c) */
#define MBF_UL_DB_RUNG		0x398u	/* N2H diag: # refill-HP doorbells actually rung (cadence proof) */
#define MBF_EXC_CONS		0x3a0u	/* [ath11k 961] H2N consume idx */
#define MBF_EXC_DEV		0x3a4u	/* [ath11k 961] H2N owning device slot */
#define MBF_RBR_HEAD		0x3a8u	/* [ath11k 963] H2N: rx-err return produce idx */
#define MBF_RBR_BASE		0x3acu	/* [ath11k 963] H2N: rbr ring base (0=off) */
#define MBF_RBR_CAPMASK		0x3b0u	/* [ath11k 963] H2N: rbr slots-1 */
#define MBF_FASTPATH_EN		0x3b4u	/* [ath11k 950/965] H2N: fast-path B active */
#define MBF_FP_SALT		0x3b8u	/* H2N: flow-set MAC-tag salt (qca_ppe writes it once, nonzero, before
					 * arming any entry; see nss_fp_mactag). Same host-written line as
					 * fastpath_en, which the fw already reads every reap pass. */
#define MBF_RBR_RETURNED	0x3c0u	/* [ath11k 963] N2H: rbr bufs reclaimed */
#define MBF_DL_WBM_OK		0x3e0u	/* N2H DIAG: DL TX success completions.
					 * RELOCATED twice: 0x3a8->0x3c4 (2026-07-09, s14 rbr
					 * carve collision) -> 0x3e0 (s53l): the fw flush of
					 * this trio shared line 0x3c0 with the ATH11K-WRITTEN
					 * rbr_returned = single-owner violation. */
#define MBF_DL_WBM_ERR		0x3e4u	/* N2H DIAG: DL TX error/drop completions */
#define MBF_DL_WBM_LASTSTAT	0x3e8u	/* N2H DIAG: last raw release-info0 */


/* ---- names the host drivers use, DERIVED from the contract above (never literals) ----
 * Phase 1 of the release-2 plan (2026-10-02): the copies ath11k and qca_ppe carried moved
 * here. Everything below is an expression of a value defined earlier in this file. */
#define NSS_DL_DONE_SIG		0xd10e0000u	/* high half of MBF_DL_DONE while a DL lane is armed */
#define NSS_BUFTAB_HOST_OWNED	0xffffffffu	/* buftab word: the host owns this buffer */
/* the host's one mapping of the mailbox window (ath11k, qca_ppe, nss-peek): from the
 * mailbox over the exception ring, the handoff tables, the flow set and its hit counters,
 * to past the buftab. The size is the contract; the asserts say what it must cover. */
#define NSS_HOST_WIN_OFF	NSS_RGN_MBOX_OFF
#define NSS_HOST_WIN_SZ		0xe0000u
static_assert(NSS_RGN_BUFTAB_OFF + NSS_RGN_BUFTAB_SZ <= NSS_HOST_WIN_OFF + NSS_HOST_WIN_SZ,
	      "the buftab falls outside the host window");
static_assert(NSS_RGN_FPHITS_OFF + NSS_RGN_FPHITS_SZ <= NSS_HOST_WIN_OFF + NSS_HOST_WIN_SZ,
	      "the flow-set hit counters fall outside the host window");
static_assert(NSS_RGN_HANDOFF_OFF + NSS_RGN_HANDOFF_SZ <= NSS_HOST_WIN_OFF + NSS_HOST_WIN_SZ,
	      "the handoff tables fall outside the host window");
#ifdef __KERNEL__
#include <linux/bits.h>
#define NSS_EXC_W0_COOKIE	GENMASK(NSS_EXC_W0_COOKIE_SH + NSS_EXC_W0_COOKIE_W - 1u, NSS_EXC_W0_COOKIE_SH)
#define NSS_EXC_W0_DEV		GENMASK(NSS_EXC_W0_DEV_SH + NSS_EXC_W0_DEV_W - 1u, NSS_EXC_W0_DEV_SH)
#define NSS_EXC_W1_EAPOL	BIT(NSS_EXC_W1_EAPOL_SH)
#define NSS_EXC_W1_REOINFO	BIT(NSS_EXC_W1_REOINFO_SH)
#define NSS_EXC_W1_BUFADDR	BIT(NSS_EXC_W1_BUFADDR_SH)
#define NSS_EXC_WIN_OFF		NSS_HOST_WIN_OFF
#define NSS_EXC_WIN_SZ		NSS_HOST_WIN_SZ
#define NSS_BUFTAB_OFF		NSS_RGN_BUFTAB_OFF
#endif

#ifndef __KERNEL__
/* The firmware's absolute view (see nss_abi_core.h). Spelled out one per line: check-carves.sh
 * walks the NSS_RGN_*_PA names. */
#define NSS_TXGEOM_PA		(NSS_DDR_PA + NSS_TXGEOM_OFF)
#define NSS_VDEV_PA		(NSS_DDR_PA + NSS_VDEV_OFF)
#define NSS_PEER_PA		(NSS_DDR_PA + NSS_PEER_OFF)
#define NSS_RELAY_PA		(NSS_DDR_PA + NSS_RELAY_OFF)
#define NSS_DL_RING_BASE	(NSS_DDR_PA + NSS_DL_RING_OFF)
#define NSS_DL_POOL_BASE	(NSS_DDR_PA + NSS_DL_POOL_OFF)
#define NSS_DL_POOL_END		(NSS_DDR_PA + NSS_DL_POOL_END_OFF)
#define NSS_RGN_EXC_PA		(NSS_DDR_PA + NSS_RGN_EXC_OFF)
#define NSS_RGN_RBR_PA		(NSS_DDR_PA + NSS_RGN_RBR_OFF)
#define NSS_RGN_BUFTAB_PA	(NSS_DDR_PA + NSS_RGN_BUFTAB_OFF)
#define NSS_RGN_ULGEOM_PA	(NSS_DDR_PA + NSS_RGN_ULGEOM_OFF)
#define NSS_RGN_SHUTDOWN_PA	(NSS_DDR_PA + NSS_RGN_SHUTDOWN_OFF)
#define NSS_RGN_REFG_PA		(NSS_DDR_PA + NSS_RGN_REFG_OFF)
#define NSS_RGN_HANDOFF_PA	(NSS_DDR_PA + NSS_RGN_HANDOFF_OFF)
#define NSS_RGN_INJECT_PA	(NSS_DDR_PA + NSS_RGN_INJECT_OFF)
#define NSS_RGN_DL_PA		(NSS_DDR_PA + NSS_RGN_DL_OFF)
#define NSS_RGN_BOUNCE_PA	(NSS_DDR_PA + NSS_RGN_BOUNCE_OFF)
#define NSS_RGN_TXSTAGE_PA	(NSS_DDR_PA + NSS_RGN_TXSTAGE_OFF)
#define NSS_RGN_SCRATCH_PA	(NSS_DDR_PA + NSS_RGN_SCRATCH_OFF)
#define NSS_RGN_LANEGEOM_PA	(NSS_DDR_PA + NSS_RGN_LANEGEOM_OFF)
#define NSS_LANE_TUNE_PA(li)	(NSS_RGN_LANEGEOM_PA + NSS_LANE_TUNE_OFF + (li) * 16u)
#define NSS_RGN_POOL_PA		(NSS_DDR_PA + NSS_RGN_POOL_OFF)
#define NSS_RGN_LANEXT_PA	(NSS_DDR_PA + NSS_RGN_LANEXT_OFF)
#define NSS_RGN_FPSET_PA	(NSS_DDR_PA + NSS_RGN_FPSET_OFF)
#define NSS_RGN_FPHITS_PA	(NSS_DDR_PA + NSS_RGN_FPHITS_OFF)
#define NSS_HOST_WIN_PA		(NSS_DDR_PA + NSS_HOST_WIN_OFF)
#define NSS_EXC_WIN_PA		(NSS_DDR_PA + NSS_EXC_WIN_OFF)
#define NSS_BUFTAB_PA		(NSS_DDR_PA + NSS_BUFTAB_OFF)
static_assert(NSS_SOC_MMIO_HI <= NSS_DDR_PA, "the SoC MMIO window must be below DRAM");
static_assert(!(NSS_DDR_PA & (NSS_FP_SET_ALIGN - 1u)), "the region base must keep the flow set set-aligned");
#endif

#endif /* NSS_ABI_WIFI_H */
