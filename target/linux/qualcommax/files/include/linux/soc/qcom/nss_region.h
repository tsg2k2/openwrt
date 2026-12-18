/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-3-Clause) */
/*
 * Where the NSS region is, for the host. Not part of the host<->firmware contract (nss_abi*.h,
 * whose bytes are the ABI stamp): how the host finds the region is device-tree policy, and a
 * change to it must not change what the firmware is checked against.
 */
#ifndef NSS_REGION_H
#define NSS_REGION_H

#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/soc/qcom/nss_abi_core.h>
#include <linux/soc/qcom/nss_abi_wifi.h>	/* NSS_REGION_MIN_SZ */

/*
 * The region every *_OFF is relative to: the memory-region of the NSS core the Wi-Fi service
 * runs on (the qcom,ipq8074-nss-wifi node's parent). A host party takes the base from here once
 * and adds offsets; there is no absolute NSS address in a kernel build. Returns 0 (and leaves
 * *size alone) when the board has no enabled Wi-Fi service or its core has no region at least
 * NSS_REGION_MIN_SZ long -- the caller then publishes and arms nothing. The firmware is linked
 * for one base; its ELF segments say where, and the remoteproc driver refuses one that falls
 * outside the region the DT reserves.
 */
static inline phys_addr_t nss_abi_region(phys_addr_t *size)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "qcom,ipq8074-nss-wifi");
	struct device_node *core = np && of_device_is_available(np) ? of_get_parent(np) : NULL;
	struct device_node *rnp = core ? of_parse_phandle(core, "memory-region", 0) : NULL;
	struct reserved_mem *rmem = rnp ? of_reserved_mem_lookup(rnp) : NULL;
	phys_addr_t base = 0;

	if (rmem && rmem->base && rmem->size >= NSS_REGION_MIN_SZ &&
	    rmem->base + rmem->size <= 0x100000000ull) {	/* every contract word is 32 bits */
		base = rmem->base;
		if (size)
			*size = rmem->size;
	}
	of_node_put(rnp);
	of_node_put(core);
	of_node_put(np);
	return base;
}

#endif /* NSS_REGION_H */
