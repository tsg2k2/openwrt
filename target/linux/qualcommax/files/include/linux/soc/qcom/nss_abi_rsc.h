/* SPDX-License-Identifier: GPL-2.0 */
/*
 * nss_abi_rsc.h - the NSS firmware image's remoteproc resource table: the two vendor entries an
 * image for the IPQ807x NSS cores carries in its .resource_table section.
 *
 *   NSS_RSC_INIT     memory the core reads as configuration before anyone has written it this
 *                    boot, with the value it must hold when the core is released. The region is
 *                    no-map reserved DDR and survives a warm reboot, so without this a released
 *                    core runs on the previous session's mailbox, ring headers and relay rows.
 *                    The remoteproc driver (qcom_nss_rproc) applies it on every load, before the
 *                    release, whoever boots the core: it is the image's own statement of what it
 *                    expects, and the driver knows nothing else about the image.
 *   NSS_RSC_SERVICE  what the image is: the service it runs, the contract it was built against
 *                    and its worker-lane count. The service driver (nss-wifi) checks it before
 *                    the core is released and refuses an image built for another contract or
 *                    another lane count.
 *
 * Addresses are device addresses, which on the NSS are physical (it sees DDR 1:1). The table is
 * little-endian, like the core.
 */
#ifndef NSS_ABI_RSC_H
#define NSS_ABI_RSC_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/remoteproc.h>		/* RSC_VENDOR_START */
#define NSS_RSC_U32		__le32
#else
#define NSS_RSC_U32		unsigned int
#ifndef RSC_VENDOR_START
#define RSC_VENDOR_START	128	/* enum fw_resource_type, linux/remoteproc.h */
#endif
#endif

#define NSS_RSC_INIT		(RSC_VENDOR_START + 0)
#define NSS_RSC_SERVICE		(RSC_VENDOR_START + 1)

#define NSS_RSC_INIT_MAX	24	/* entries an NSS_RSC_INIT carries room for */

/* fill @len bytes (a multiple of 4) at @da with the 32-bit @fill */
struct nss_rsc_init_ent {
	NSS_RSC_U32	da;
	NSS_RSC_U32	len;
	NSS_RSC_U32	fill;
};

/* applied in order; @num of the NSS_RSC_INIT_MAX entries are used */
struct nss_rsc_init {
	NSS_RSC_U32	num;
	NSS_RSC_U32	reserved;
	struct nss_rsc_init_ent ent[NSS_RSC_INIT_MAX];
};

struct nss_rsc_service {
	NSS_RSC_U32	services;	/* NSS_FWB_SVC_* (nss_abi_core.h) */
	NSS_RSC_U32	abi_stamp;	/* NSS_ABI_STAMP the image was built with */
	NSS_RSC_U32	abi_version;	/* NSS_ABI_VERSION the image was built with */
	NSS_RSC_U32	workers;	/* worker lanes: one per lane of the service's DT node */
	NSS_RSC_U32	mbox_da;	/* the service's control block (struct mbox) */
	NSS_RSC_U32	mbox_len;
	NSS_RSC_U32	caps;		/* (ABI 3.6) NSS_CAP_* (nss_abi_core.h): what the image can do that
					 * the host may use; 0 in an image from before it */
	NSS_RSC_U32	reserved;
};

#endif /* NSS_ABI_RSC_H */
