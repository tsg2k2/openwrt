/* SPDX-License-Identifier: GPL-2.0 */
/*
 * nss_abi_core.h - the CORE-COMMON half of the host<->NSS-firmware contract: what every
 * NSS core and every service carries, whatever datapath it runs.
 *
 *   - the type stand-ins, the ABI stamp and the contract version
 *   - the reserved-DDR base, the per-core mailbox addresses, the carve-disjointness rule
 *   - the core-common mailbox words: liveness (heartbeat, nss_pass), identity (stamp,
 *     version, the build word with its service bits, the lane count), worker diagnostics,
 *     the test park
 *   - the per-lane page and its perf meter, the breadcrumb rows, the GO-ack rows
 *   - the ring-ownership map (which core owns which ring: the rule that keeps two cores
 *     from taking the SoC down)
 *   - NSS_OFF / NSS_W / NSS_WSZ, for a side that reads a contract struct by address
 *
 * A service's own words live in its header (nss_abi_wifi.h for the Wi-Fi datapath) and
 * may use any name here; nothing here may use a service's names. Include <nss_abi.h>,
 * which pulls in this file and every service header, rather than this file directly.
 * Release-2 plan, phase 1, step 4 (2026-10-03); the core independence rule in
 * nss/docs/PLAN-upstream-2026-10-02.md is what this split serves.
 */
#ifndef NSS_ABI_CORE_H
#define NSS_ABI_CORE_H

#ifdef __KERNEL__
#include <linux/types.h>	/* __le32, u8 */
#include <linux/stddef.h>	/* offsetof */
#include <linux/build_bug.h>	/* static_assert */
#else
/* fw ABI-check build (ubi32 freestanding, gen.sh -DMBOX_ABI_CHECK): minimal
 * stand-ins so the typed struct + offset asserts compile without kernel headers. */
typedef unsigned int __le32;
typedef unsigned char u8;
#ifndef offsetof
#define offsetof(t, m) __builtin_offsetof(t, m)
#endif
#ifndef static_assert
#define static_assert _Static_assert
#endif
#endif

/* Baked by the build (gen.sh / Makefile): first 8 md5 hex digits of the nss_abi*.h files.
 * 0 = unstamped build (fw built standalone with ABI_CHECK=0) -- the rigs refuse it. */
#ifndef NSS_ABI_STAMP
#define NSS_ABI_STAMP 0u
#endif

/* ★ THE CONTRACT VERSION (release-2 phase 1, 2026-10-02). The md5 stamp says "the same
 * file"; this says "compatible". MAJOR changes when a layout or a meaning changes so that
 * an older firmware or host would misread it; MINOR when words or feature bits are ADDED
 * in reserved space. The firmware publishes its baked version at MBF_ABI_VERSION; the host
 * refuses a different MAJOR, warns on a lower MINOR. The md5 is still enforced at arm (it
 * will become a build-time CI assertion once every party has stopped carrying copies). */
#define NSS_ABI_VERSION_MAJOR	3u	/* v2: two devices in one arm (2026-09-26); v3: the mode switches
					 * are gone -- role_sep, up_dmaprod, the refill doorbell batch and
					 * idle-reap cadence, exc_dup_refuse, exc_bp_reclaim and the words
					 * the firmware ignored (dl_wbm_desc, dl_ddr_poll, dl_idle_io), and
					 * the inject is in place and flow-mode only (no inj_port, bounce
					 * pool); a v2 firmware would read the host's silence as their other
					 * setting */
#define NSS_ABI_VERSION_MINOR	11u	/* 3.2: NSS_LANE_CTR_WAITT, the perf meter's waiting time;
					 * 3.3: MBF_FW_TICK, how tid0 paces the lanes;
					 * 3.4: the firmware rings its own PCIe registers (lane geom
					 * db_own, UL geom REO hw_tp_pa, MBF_PCIE_HOLD);
					 * 3.5: 8192-buffer pool slices above 16 MB, NSS_PEND_N 8192,
					 * the firmware's lane tables in NSS_RGN_LANEXT;
					 * 3.6: the image's capabilities (nss_rsc_service caps);
					 * 3.7: NSS_CAP_DEEP_RINGS, 4096-entry lane rings in IMEM;
					 * 3.8: NSS_CAP_LIVE_TUNE, the per-lane queue targets (nss_lane_tune);
					 * 3.9: NSS_CAP_SPARSE_TID, sparse flows' frames on a higher TID;
					 * 3.10: NSS_CAP_PRIO_FLOWS, priority flows' frames on it too;
					 * 3.11: NSS_CAP_SD_EXC, the shutdown manifest names the
					 * exception ring's unreclaimed host returns */
#define NSS_ABI_VERSION		((NSS_ABI_VERSION_MAJOR << 16) | NSS_ABI_VERSION_MINOR)
#define NSS_ABI_MAJOR_OF(v)	((v) >> 16)
#define NSS_ABI_MINOR_OF(v)	((v) & 0xffffu)

/* ---- NSS reserved-DDR region map (physical) ---------------------------- */
/* Every carve is an OFFSET into the NSS reserved region. The host takes the region's base from
 * the device tree (the memory-region of the core the Wi-Fi service runs on: nss_abi_region() in
 * nss_region.h) and adds the offset; a kernel build has no absolute NSS
 * address to use. The firmware, linked for its load address, gets the absolute names
 * (NSS_DDR_PA + offset) from the #ifndef __KERNEL__ block at the end of each header. */
/* The address the firmware image is linked to run at (gen.sh NSS_BASE for core 0): the base of
 * the firmware's absolute view below. No kernel code uses it -- the image's ELF segments say
 * where it loads, and the remoteproc driver checks them against the DT's region. */
#define NSS_FW_LINK_PA		0x40000000u
#define NSS_CORE1_OFF		0x800000u	/* core 1's half of the region: its image, its mailbox */
#define NSS_MB0_OFF		0x210000u	/* a core's mailbox, from its half's base */
#define NSS_MB_SIZE		0x400u		/* struct mbox control block size */
#define NSS_RGN_MBOX_OFF	NSS_MB0_OFF	/* core0 mailbox */
/* pairwise disjoint: [a,a+as) must not overlap [b,b+bs) */
#define NSS_RGN_DISJOINT(a, as, b, bs) \
	static_assert((a) + (as) <= (b) || (b) + (bs) <= (a), \
		      "NSS DDR carve overlap: " #a " region collides with " #b)

/* Addressing a contract struct's word from a raw pointer or a pa, for the sides that do
 * not dereference the struct (the firmware reads DDR by pa with moveio, nss-peek walks
 * u32 windows): byte offset, word index and word size of any struct T in this file. */
#define NSS_OFF(T, f)		((unsigned int)offsetof(struct T, f))
#define NSS_W(T, f)		(NSS_OFF(T, f) / 4u)
#define NSS_WSZ(T)		((unsigned int)sizeof(struct T) / 4u)

/* ---- LOGICAL PDEV (ABI v2, 2026-09-26): the device dimension of every per-pdev table ----
 * The SoC (handoff slot 0) has pdevs 0,1 (5 GHz, 2.4 GHz); the QCN9074 (slot 1) has pdev 0. Their
 * cookie pdev bits collide, so every table the host and fw share -- buf_table, refg claims, refill
 * rings, the rbr / exc-return word0 low bits, the spare mask -- is indexed by the LOGICAL pdev
 * lp = slot * 2 + pdev (0,1 = SoC, 2 = QCN, 3 spare). The fw learns lp from the REO ring it reaped
 * (each ring's geometry carries its lp base); the host from (ab slot, mac_id). Two bits, so the
 * word0 stash and the cookie-width arithmetic are unchanged. */
#define NSS_LPDEVS		4u
#define NSS_LPDEV(slot, mac)	((u32)(slot) * 2u + (u32)(mac))

/* ---- ★ RING-OWNERSHIP MAP (release-2 phase 1, ABI 2.1): what each NSS core owns ----
 * Every EDMA, PPE and Wi-Fi ring has exactly ONE owning core. The host publishes one
 * struct nss_ring_map per core when it arms that core's lanes, and REFUSES to arm a core
 * whose map overlaps a running core's: two cores on one ring took the SoC down on the
 * bench (no panic, the whole chip). Masks are bit = ring index; the Wi-Fi masks are
 * per logical pdev (NSS_LPDEVS). Host-written, firmware-readable (a firmware may assert
 * its own lane configuration against it). Core 1's map is the second slot. */
#define NSS_RGN_RINGMAP_OFF	0x271000u
#define NSS_RGN_RINGMAP_SZ	0x1000u
#define NSS_RINGMAP_SLOT	0x100u			/* per core */
#define NSS_RINGMAP_MAGIC	0x4d52534eu		/* 'NSRM' */
#define NSS_RINGMAP_CORES	2u
struct nss_ring_map {
	__le32	magic;			/* NSS_RINGMAP_MAGIC when published, 0 = free */
	__le32	abi_version;		/* NSS_ABI_VERSION of the publisher */
	__le32	core;			/* 0 or 1 */
	__le32	services;		/* NSS_FWB_SVC_* the core runs */
	__le32	edma_rxdesc;		/* EDMA RXDESC rings this core reaps */
	__le32	edma_rxfill;		/* EDMA RXFILL rings it refills */
	__le32	edma_txdesc;		/* EDMA TXDESC rings it injects on */
	__le32	edma_txcmpl;		/* EDMA TXCMPL rings it reaps */
	__le32	wifi_reo[NSS_LPDEVS];	/* REO2SW dest rings it reaps, per logical pdev */
	__le32	wifi_refill[NSS_LPDEVS];/* SW2RXDMA refill rings it refills */
	__le32	wifi_tcl[NSS_LPDEVS];	/* TCL data rings it transmits on */
	__le32	wifi_wbm[NSS_LPDEVS];	/* WBM2SW completion rings it reaps */
	__le32	_rsv[NSS_RINGMAP_SLOT / 4u - 8u - 4u * NSS_LPDEVS];
};
static_assert(sizeof(struct nss_ring_map) == NSS_RINGMAP_SLOT, "one ring map per NSS_RINGMAP_SLOT");
static_assert(NSS_RINGMAP_CORES * NSS_RINGMAP_SLOT <= NSS_RGN_RINGMAP_SZ, "ring maps fit their carve");
/* disjointness from every other carve: check-carves.sh (it walks every NSS_RGN_*_PA) */

/* ---- timing contract: the fw idle nss_pass publish cadence vs the host F1.2
 * freeze window. The host declares the fw dead after NSS_FB_FREEZE_MS of a frozen
 * nss_pass (ath11k patch 968); the fw must publish FAR more often than that at its
 * ~30us idle pass, or F1.2 flaps engage/recover (silicon: 1024-pass ~30ms lost to
 * a 100ms window; 64-pass ~2ms is the 50x margin). These live apart (fw engine vs
 * mac80211 patch, unassertable across repos) so the ratio is pinned HERE and the
 * patch's define references this comment. ---- */
#define NSS_PASS_IDLE_CADENCE	64u		/* publish nss_pass every 1<<6 idle passes (~2ms) */
#define NSS_FB_FREEZE_MS	100u		/* the fw's DESIGN bound for the cadence assert, not a mirror:
						 * ath11k's ATH11K_NSS_FB_FREEZE_MS is 4000
						 * (both counters frozen that long), was 100 in 963/968. The
						 * cadence clears the tighter 100 by 50x, so it clears 4000. */

/* ---- THE CORE-COMMON MAILBOX WORDS (release-2 phase 1, step 4) ----
 * Every core and every service has these, at these offsets, with these meanings: liveness
 * (heartbeat, nss_pass), identity (ABI stamp and version, build word with the service bits,
 * lane count), worker diagnostics (banked PC and trap cause, the sampling policy) and the
 * test park. Everything else in the 0x400 window belongs to the service the build word
 * names (nss_abi_wifi.h for NSS_FWB_SVC_WIFI). They still share one window with the
 * service words -- moving them into a contiguous core block is an ABI major (v3), left
 * for the phase-3 driver; until then the word ranges are assigned here, not moved. */
#define MBF_TEST_PARK		0x00cu	/* H2N, TEST ONLY (2026-10-01): bit li set = worker lane li parks: it
					 * suspends on its own wake bit forever, publishing nothing (no
					 * nss_pass, no perf clock, no GO ack) -- the fault the host's lane
					 * watchdog must catch. Cleared = the lane resumes. Shares the GO
					 * line, which every lane already reads each pass. 0 = off. */
#define MBF_HEARTBEAT		0x200u	/* N2H: fw liveness counter */
#define MBF_FW_TICK		0x20cu	/* N2H (ABI 3.3): how tid0 paces the worker lanes: [7:0] one of
					 * NSS_FW_TICK_*, [31:8] the tick period in 25 MHz MPTVAL ticks. 0 = a
					 * blob from before it */
#define NSS_FW_TICK_SPIN	1u	/* a register spin between ticks: tid0 never idles */
#define NSS_FW_TICK_HW		2u	/* tid0 suspends on the core's realtime comparator: the whole core
					 * idles between ticks when the lanes have nothing to do */
#define NSS_FW_TICK_MODE(w)	((w) & 0xffu)
#define NSS_FW_TICK_PERIOD(w)	((w) >> 8)
#define MBF_FW_INTSEEN		0x2b0u	/* N2H diag (ABI 3.3): 4 words, int_stat0..3 OR-accumulated by the fw's
					 * ticker while the idle lanes are parked: which interrupt sources (HW
					 * timers, peripherals 32..127, the H2N doorbell) ever latch on the core */
#define MBF_WCTX_MODE		0x1bcu	/* H2N (WCTX_PUB fw builds): worker-context sampling policy --
					 * 0 = frozen-gated (sample a worker's PC/trap only once its
					 * DL pass counter stalls 256 ticks), 1 = every 64 ticks, 2 = off */
#define MBF_WPC			0x210u	/* N2H: banked PC of worker HW tid 2+i (2 words; was the
					 * retired per[]). 0 = never sampled. */
#define MBF_WTRAP		0x218u	/* N2H: trap_cause of worker HW tid 2+i (2 words); bit31 =
					 * sampled while the lane's pass counter was FROZEN */
#define MBF_NSS_PASS		0x394u	/* [ath11k 965] N2H: F1.2 liveness counter. NOT a quiesce signal:
					 * every lane publishes it at the idle cadence whatever GO says, so
					 * it keeps moving after GO=0 -- wait on NSS_CRUMB_GOACK (B6) */
#define MBF_FW_BUILD		0x390u	/* N2H: build-time variant knobs baked into the blob, so a
					 * running box self-describes (filenames lie: the shipped
					 * nss-wifi-3l.bin is really the -susp build). The NSS_FWB_*
					 * bits below and [31:24] LANE_COUNT; [23:8] is free (the
					 * idle-I/O and DDR-poll knobs it carried are gone) */
#define NSS_FWB_SUSPEND		0x01u	/* UL_SUSPEND_IDLE: suspend-driven idle */
#define NSS_FWB_PERLANE_TID	0x02u	/* DL_PERLANE_TID */
#define NSS_FWB_DIAG		0x04u	/* NSS_DIAG: the DIAG crumb rows are live (nss-diag reads them).
				 * Was named IMEM_RINGS here -- a retired variant that never had
				 * this bit in the firmware; nothing checked it. */
#define NSS_FWB_SVC_WIFI	0x08u	/* (ABI 2.1) this blob carries the Wi-Fi datapath service (the
				 * service registry of the release-2 driver binds on it) */
#define NSS_FWB_TCL_RB_BATCH	0x10u	/* DL_TCL_RB_BATCH: TCL read-back once per HP publish */
#define NSS_FWB_NO_VLAN		0x20u	/* DL_NO_VLAN: no per-frame VLAN TPID read */
#define NSS_FWB_CODEL		0x40u	/* DL_CODEL: CoDel on the RXDESC backlog */
#define NSS_FWB_AQL		0x80u	/* DL_AQL: airtime-scaled in-flight cap */
/* ★ THE IMAGE'S CAPABILITIES (ABI 3.6, nss_rsc_service caps): read from the resource table before
 * the core is released, so the host can choose how to stage the lanes. A bit is a promise the image
 * keeps; the host uses a feature only when its bit is set, so an older image (caps 0) still arms with
 * the setting it understands. */
#define NSS_CAP_IMEM_RINGS	0x01u	/* each lane adopts the RXDESC and RXFILL ring bases the host gave
					 * the EDMA, its DDR block or its IMEM carve (NSS_IMEM_PA_BASE),
					 * instead of computing the DDR block itself */
#define NSS_CAP_DEEP_RINGS	0x02u	/* (ABI 3.7) the lane's IMEM carve is NSS_IMEM_DEEP_STRIDE per lane
					 * (RXFILL at NSS_IMEM_DEEP_RXFILL_OFF) and its rings may be up to
					 * NSS_DL_NENT_MAX_DEEP entries; needs NSS_CAP_IMEM_RINGS */
#define NSS_CAP_LIVE_TUNE	0x04u	/* (ABI 3.8) each lane reads its nss_lane_tune entry (queue targets
					 * and cap ceiling) once per airtime-limit interval */
#define NSS_CAP_SPARSE_TID	0x08u	/* (ABI 3.9) a lane sends a frame the PPE classified as a sparse flow's
					 * (NSS_PPE_SPARSE_PRI) on nss_lane_tune.sparse_tid */
#define NSS_CAP_PRIO_FLOWS	0x10u	/* (ABI 3.10) every frame of a flow the PPE gives a priority from
					 * NSS_PPE_PRIO_MIN up goes out on nss_lane_tune.sparse_tid too */
#define NSS_CAP_SD_EXC		0x20u	/* (ABI 3.11) the shutdown manifest carries the exception ring's
					 * reclaim cursor and head (nss_shutdown exc_*) */
#define NSS_FWB_LANES(w)	((w) >> 24)
#define MBF_ABI_STAMP		0x3f0u	/* N2H: fw's baked NSS_ABI_STAMP, published at
					 * boot; rigs refuse to arm on mismatch */
#define MBF_ABI_VERSION		0x3f8u	/* N2H: the fw's baked NSS_ABI_VERSION (0 = a blob from before it) */
#define MBF_FW_LANES		0x3f4u	/* N2H: LANE_COUNT the blob was built with. Arming a
					 * 3-lane blob with 2-lane recipes wedged the box
					 * (s17) — the rigs verify this before staging. */

/* ---- THE PER-LANE PAGE (platform): one NSS_LANE_PAGE_STRIDE window per worker lane in the
 * reserved DDR. The platform owns the perf meter words; a service lays its rings and counters
 * out in the rest (Wi-Fi: the DL RXDESC/RXFILL rings and the NSS_DL_CTR_* / NSS_UL_CTR_*). */
#define NSS_LANE_PAGE_OFF	0x700000u	/* + (lane L) * NSS_LANE_PAGE_STRIDE; rig L == fw tid-1 */
#define NSS_LANE_PAGE_STRIDE	0x8000u
#define NSS_LANE_CTR_IDLET	0x5640u		/* per-lane N2H (PERF METER): accumulated ticks this lane spent
						 * SUSPENDED (idle pass, off the bus), NSS 25 MHz mptval clock, u32,
						 * wraps every ~171 s -- sample faster than that and unwrap */
#define NSS_LANE_CTR_NOWT	0x5680u		/* per-lane N2H (PERF METER): the lane's mptval at the moment it
						 * published IDLET (same clock, same wrap). Between two samples:
						 * utilisation = 1 - dIDLET/dNOWT, and busy ticks per frame =
						 * (dNOWT - dIDLET) / d(UL reaped + DL reaped) */
#define NSS_LANE_CTR_WAITT	0x56c0u		/* per-lane N2H (PERF METER): accumulated ticks of the passes that
						 * moved nothing while work was pending (the in-flight cap or the
						 * TCL ring full, a descriptor not yet visible), same clock, same
						 * wrap, published before NOWT. busy = dNOWT - dIDLET - dWAITT */

/* Per-HW-tid breadcrumb rows, OFFSETS FROM THE CORE0 MAILBOX (mb0 = NSS_MB0_OFF): row + tid*4.
 * The firmware writes them with uncached moveio; the host reads mb0 + row + tid*4.  Only
 * BOOT, PHASE2 and WBMTP are live in a production blob (WBMTP is the WBM-TP relay's INPUT);
 * every other row is written by a DIAG build only (fw_build bit2). */
#define NSS_CRUMB_BOOT		0x400u		/* boot milestones (BC_* bits) | li<<8 | hwtid<<16 */
#define NSS_CRUMB_BC2		0x440u		/* load_lane_cfg sub-stage */
#define NSS_CRUMB_BC3		0x480u		/* reap sub-phase */
#define NSS_CRUMB_BCVAL		0x4c0u		/* reap-loop scratch value */
#define NSS_CRUMB_PRIME_A	0x500u		/* prime: slot-0 address probed */
#define NSS_CRUMB_PRIME_C	0x540u		/* prime: cached read */
#define NSS_CRUMB_PRIME_IO	0x580u		/* prime: uncached read */
#define NSS_CRUMB_PRIME_K	0x5c0u		/* latched knobs: ddr_poll | idle_io<<8 | wbm_on<<16 | cap<<24 */
#define NSS_CRUMB_PRIME_R	0x600u		/* raw RXFILL PROD reg at cfg */
#define NSS_CRUMB_PRIME_P	0x640u		/* raw RXDESC PROD reg at cfg */
#define NSS_CRUMB_LOOPK		0x680u		/* loop-top republish (first 8 passes) */
#define NSS_CRUMB_GATE		0x6c0u		/* config gate diagnosis */
#define NSS_CRUMB_CFGX		0x700u		/* load_lane_cfg sub-stage trace */
#define NSS_CRUMB_LREAP		0x740u		/* per-lane reaped (moveio) */
#define NSS_CRUMB_LRES		0x780u		/* per-lane resolved (moveio) */
#define NSS_CRUMB_WBM		0x7c0u		/* WBM ring head (moveio) */
#define NSS_CRUMB_GEOM		0x800u		/* geom-entry base the fw computed */
#define NSS_CRUMB_GEOM2		0x840u		/* raw geom words read */
#define NSS_CRUMB_PHASE2	0x880u		/* per-pass phase trace; production: the PARK code, once */
#define NSS_CRUMB_WBMTP		0x8c0u		/* PRODUCTION: the lane's drained WBM consumer index (relay input) */
#define NSS_CRUMB_CBUF		0x900u		/* consume's first buf read */
#define NSS_CRUMB_DETECT	0x940u		/* detect-side dv | cons<<16 | slot<<24 */
#define NSS_CRUMB_WBMPROD	0x980u		/* WBM producer index (moveio) */
#define NSS_CRUMB_POOL		0x9c0u		/* latched DL frame-pool bounds */
#define NSS_CRUMB_IDPOOL	0xa00u		/* latched identity-recycle pool */
#define NSS_CRUMB_TCLHP		0xa40u		/* PRODUCTION: the lane's TCL head pointer at every doorbell point (relay input
						 * for a lane whose TCL HP is a PCIe BAR register the fw does not ring) */
#define NSS_CRUMB_GOACK		0xa80u		/* PRODUCTION: the GO value this lane last ACTED ON (row + hwtid*4,
						 * moveio). A lane writes it at the top of the first pass that reads a
						 * CHANGED GO -- i.e. only after the previous pass, run under the old GO,
						 * finished everything it does (REO TP publish, refill doorbell). The
						 * host's quiesce waits for every lane's row to read 0 (or the poison,
						 * 0xffffffff = the lane never ran a pass) before it adopts the fw TP and
						 * lowers FASTPATH_EN: nss_pass is NOT a stop signal, the fw publishes it
						 * on every path at the idle cadence whatever GO says. */
#define NSS_GOACK_HWTID_FIRST	2u		/* the worker lanes' HW thread ids: the GO-ack rows */
#define NSS_GOACK_HWTID_LAST	5u
#define NSS_GOACK_NEVER		0xffffffffu	/* a lane that never ran: no ack expected */

#ifndef __KERNEL__
/* The firmware's (and the host-side test and check tools') absolute view: the base the image
 * is linked for, and every core carve at it. A kernel build has none of these. */
#define NSS_DDR_PA		NSS_FW_LINK_PA	/* core0 DDR boot base = the reserved region's base */
#define NSS_RGN_MBOX_PA		(NSS_DDR_PA + NSS_RGN_MBOX_OFF)
#define NSS_RGN_RINGMAP_PA	(NSS_DDR_PA + NSS_RGN_RINGMAP_OFF)
#define NSS_LANE_PAGE_PA	(NSS_DDR_PA + NSS_LANE_PAGE_OFF)
#endif

#endif /* NSS_ABI_CORE_H */
