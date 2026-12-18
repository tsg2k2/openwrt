/* SPDX-License-Identifier: GPL-2.0 */
/*
 * nss_abi.h - the host<->NSS-firmware ABI contract, in ONE place.
 *
 * Four files, one contract (phase 1 step 4, 2026-10-03):
 *     nss_abi_core.h   what every core and every service carries (liveness, identity,
 *                      the ring-ownership map, the lane page, the crumbs)
 *     nss_abi_wifi.h   the Wi-Fi datapath service (NSS_FWB_SVC_WIFI)
 *     nss_abi_rsc.h    the image's remoteproc resource-table entries (what it needs written
 *                      before its release, and what it is); the remoteproc driver
 *                      (qcom_nss_rproc) includes only that file
 *     nss_abi.h        this file: includes core + wifi (the mailbox window the core and the
 *                      Wi-Fi service share today is reached by its MBF_* offsets, untyped)
 *   Every other party includes THIS file. The ABI stamp is the md5 of all nss_abi*.h in this
 *   directory in byte order (LC_ALL=C), so a change to any of them changes it.
 *
 * * THIS FILE IS THE ONLY DEFINITION of the contract, included by every party:
 *     - the firmware        (nss/src/common/mbox.h includes it; struct mbox + geometry)
 *     - the Wi-Fi service   (nss_wifi.c, nss_wifi_flow.c, nss_diag.c)
 *     - the ath11k patches  (<linux/soc/qcom/nss_abi.h>; they carry no copies since
 *       2026-10-02, release-2 phase 1)
 *     - qca_ppe             (the flow set, the downlink steer words; no copies either)
 *   It lives in the kernel include tree so in-tree drivers, out-of-tree modules and the
 *   firmware build all read the same file.
 *
 * Enforcement (three layers -- do not weaken any of them):
 *   1. The fw build includes THIS header (gen.sh -DMBOX_ABI_CHECK -I <this dir>,
 *      MANDATORY: gen.sh hard-fails if it can't find this file) and static-asserts
 *      every struct-mbox field offset and every geometry constant against the
 *      MBF_* / NSS_DL_* values below. Drift on either side = fw compile error.
 *   2. nss_wifi.c uses ONLY the MBF_* names (no raw hex offsets on
 *      the live contract), so a relocation is a compile-time rename, not a
 *      silent divergence.
 *   3. Both builds bake NSS_ABI_STAMP = first 8 md5 hex of the nss_abi*.h files (gen.sh for
 *      the fw, the nss-wifi package Makefile for the kmods). The image carries it in its
 *      resource table (nss_abi_rsc.h), where nss-wifi checks it before the core is
 *      released, and publishes it at MBF_ABI_STAMP on boot (abiskip=1 overrides both).
 *      This catches the case the compile-time checks cannot see: a stale prebuilt
 *      image against a newer host tree.
 *
 * History that motivated this (2026-07-09): the fw hardcoded its DL ring depth
 * (512) while the rig programmed the EDMA rings from a module param (1024) -- a
 * full silicon-debug cycle for what should have been a build failure. The same
 * audit found dl_wbm_ok/err/laststat carved over the ath11k rbr words (silently
 * disabling the rx-err buffer return) and dl_rf_bufsz published but never read.
 */
#ifndef NSS_ABI_H
#define NSS_ABI_H

#include "nss_abi_core.h"
#include "nss_abi_wifi.h"

#ifdef __KERNEL__
#include <linux/soc/qcom/nss_region.h>	/* nss_abi_region(): host policy, outside the stamp */
#endif

#endif /* NSS_ABI_H */
