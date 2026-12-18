// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit suite for nss-wifi's pure helpers (src/nss_wifi_util.h) and the host<->firmware
 * contract's hash functions (nss_abi_wifi.h), which the firmware compiles from the same header.
 * Run on the build host, under UML: ./run-kunit.sh (see there).
 */
#include <kunit/test.h>
#include "nss_wifi_util.h"

static void nss_ring_room_test(struct kunit *test)
{
	const u32 cap = 1023;

	KUNIT_EXPECT_TRUE(test, nss_ring_has_room(0, 0, cap));
	KUNIT_EXPECT_TRUE(test, nss_ring_has_room(cap, 0, cap));
	KUNIT_EXPECT_FALSE(test, nss_ring_has_room(cap + 1, 0, cap));
	/* the cursors wrap */
	KUNIT_EXPECT_TRUE(test, nss_ring_has_room(5, 0xfffffff0u, cap));
	KUNIT_EXPECT_FALSE(test, nss_ring_has_room(0xfffffff0u + cap + 1, 0xfffffff0u, cap));
	/* the firmware's consumed count can momentarily pass the seeded head: room, not full */
	KUNIT_EXPECT_TRUE(test, nss_ring_has_room(100, 103, cap));
}

static void nss_ring_desync_test(struct kunit *test)
{
	const u32 cap = 1023;

	KUNIT_EXPECT_FALSE(test, nss_ring_desynced(0, 0, cap));
	KUNIT_EXPECT_FALSE(test, nss_ring_desynced(cap + 1, 0, cap));
	KUNIT_EXPECT_TRUE(test, nss_ring_desynced(cap + 2, 0, cap));
	KUNIT_EXPECT_FALSE(test, nss_ring_desynced(10, 0xfffffffau, cap));
}

static void nss_tcl_ring_test(struct kunit *test)
{
	/* the SoC device: three data rings, the lanes bind the last two */
	KUNIT_EXPECT_EQ(test, nss_tcl_ring(-1, 3), 2u);
	KUNIT_EXPECT_EQ(test, nss_tcl_ring(-2, 3), 1u);
	KUNIT_EXPECT_EQ(test, nss_tcl_ring(-3, 3), 0u);
	KUNIT_EXPECT_EQ(test, nss_tcl_ring(0, 3), 0u);
	KUNIT_EXPECT_EQ(test, nss_tcl_ring(2, 3), 2u);
	/* out of range either way: the last ring */
	KUNIT_EXPECT_EQ(test, nss_tcl_ring(-4, 3), 2u);
	KUNIT_EXPECT_EQ(test, nss_tcl_ring(3, 3), 2u);
	KUNIT_EXPECT_EQ(test, nss_tcl_ring(-1, 1), 0u);
	KUNIT_EXPECT_EQ(test, nss_tcl_ring(-2, 1), 0u);
}

static void nss_lane_depth_test(struct kunit *test)
{
	struct nss_lane_depth d;

	/* the CR1000A's three lanes as booted: 5 GHz, 2.4 GHz (region pools), 6 GHz (PCIe) */
	KUNIT_EXPECT_FALSE(test, nss_lane_depth_of(1023, 512, false, NSS_DL_NENT_MAX, &d));
	KUNIT_EXPECT_EQ(test, d.nbuf, 1023u);
	KUNIT_EXPECT_EQ(test, d.nent, 1024u);
	KUNIT_EXPECT_EQ(test, d.cap, 512u);
	KUNIT_EXPECT_FALSE(test, nss_lane_depth_of(1023, 128, false, NSS_DL_NENT_MAX, &d));
	KUNIT_EXPECT_EQ(test, d.cap, 128u);
	KUNIT_EXPECT_FALSE(test, nss_lane_depth_of(2047, 1023, true, NSS_DL_NENT_MAX, &d));
	KUNIT_EXPECT_EQ(test, d.nbuf, 2047u);	/* a PCIe pool may exceed its ring */
	KUNIT_EXPECT_EQ(test, d.nent, NSS_DL_NENT_MAX);
	KUNIT_EXPECT_EQ(test, d.cap, 1023u);
	/* a region pool runs past its ring too (ABI 3.5: the fw backlogs frames in it) */
	KUNIT_EXPECT_FALSE(test, nss_lane_depth_of(8191, 1791, false, NSS_DL_NENT_MAX, &d));
	KUNIT_EXPECT_EQ(test, d.nbuf, 8191u);
	KUNIT_EXPECT_EQ(test, d.nent, NSS_DL_NENT_MAX);
	KUNIT_EXPECT_EQ(test, d.cap, 1791u);
	nss_lane_depth_of(2047, 0, false, NSS_DL_NENT_MAX, &d);
	KUNIT_EXPECT_EQ(test, d.nbuf, 2047u);
	KUNIT_EXPECT_EQ(test, d.cap, d.nbuf);	/* no cap: the pool */
	/* defaults and floors */
	nss_lane_depth_of(0, 0, false, NSS_DL_NENT_MAX, &d);
	KUNIT_EXPECT_EQ(test, d.nbuf, 256u);
	KUNIT_EXPECT_EQ(test, d.nent, 512u);
	nss_lane_depth_of(10, 0, false, NSS_DL_NENT_MAX, &d);
	KUNIT_EXPECT_EQ(test, d.nent, NSS_DL_NENT_MIN);
	/* a cap above the pool is the pool */
	nss_lane_depth_of(300, 900, false, NSS_DL_NENT_MAX, &d);
	KUNIT_EXPECT_EQ(test, d.cap, 300u);
	/* the fw's in-flight table bounds a region pool, a dma_alloc's size a PCIe one, and says so */
	KUNIT_EXPECT_TRUE(test, nss_lane_depth_of(9000, 0, false, NSS_DL_NENT_MAX, &d));
	KUNIT_EXPECT_EQ(test, d.nbuf, NSS_PEND_N - 1);
	KUNIT_EXPECT_TRUE(test, nss_lane_depth_of(5000, 0, true, NSS_DL_NENT_MAX, &d));
	KUNIT_EXPECT_EQ(test, d.nbuf, NSS_DL_PCI_POOL_MAX - 1);
	/* the deep IMEM carve (ABI 3.7) holds a ring past NSS_DL_NENT_MAX; a DDR one does not */
	KUNIT_EXPECT_FALSE(test, nss_lane_depth_of(4095, 0, false, NSS_DL_NENT_MAX_DEEP, &d));
	KUNIT_EXPECT_EQ(test, d.nent, NSS_DL_NENT_MAX_DEEP);
	KUNIT_EXPECT_FALSE(test, nss_lane_depth_of(4095, 0, false, NSS_DL_NENT_MAX, &d));
	KUNIT_EXPECT_EQ(test, d.nent, NSS_DL_NENT_MAX);
	/* the ring is always a power of two strictly greater than a region pool */
	for (int b = 1; b <= 1023; b += 37) {
		nss_lane_depth_of(b, 0, false, NSS_DL_NENT_MAX, &d);
		KUNIT_EXPECT_TRUE(test, is_power_of_2(d.nent));
		KUNIT_EXPECT_GT(test, d.nent, d.nbuf);
	}
}

/*
 * Golden values: the firmware buckets and tags flows with these same functions; a change to
 * either is a contract change (a new ABI stamp), and these values say so.
 */
static void nss_fp_hash_test(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, nss_fp_hash(0xc0a80105u, 0x08080808u, 51234, 443, 6), 0x61877fe1u);
	KUNIT_EXPECT_EQ(test, nss_fp_hash(0, 0, 0, 0, 0), 0u);
	KUNIT_EXPECT_EQ(test, nss_fp_hash(0xffffffffu, 0xffffffffu, 0xffff, 0xffff, 17), 0x61c72ba7u);
	KUNIT_EXPECT_EQ(test, nss_fp_fold6(0x20010db8u, 0, 0, 1), 0x056a9a7du);
	KUNIT_EXPECT_EQ(test, nss_fp_fold6(0xfe800000u, 0, 0x02112233u, 0x44556677u), 0x0a00d6feu);
}

static void nss_fp_mactag_test(struct kunit *test)
{
	u32 t = nss_fp_mactag(0x12345679u, 0xdc567bdau, 0xfff1);

	KUNIT_EXPECT_EQ(test, t, 0xdc7ab800u);
	KUNIT_EXPECT_EQ(test, nss_fp_mactag(1, 0, 0), 0xedcfc800u);
	/* the tag stays in its field: the flow word's low bits are the protocol and the flags */
	KUNIT_EXPECT_EQ(test, t & ~NSS_FP_TAG_MASK, 0u);
	/* another salt, another tag */
	KUNIT_EXPECT_NE(test, nss_fp_mactag(0x12345677u, 0xdc567bdau, 0xfff1), t);
}

static struct kunit_case nss_wifi_cases[] = {
	KUNIT_CASE(nss_ring_room_test),
	KUNIT_CASE(nss_ring_desync_test),
	KUNIT_CASE(nss_tcl_ring_test),
	KUNIT_CASE(nss_lane_depth_test),
	KUNIT_CASE(nss_fp_hash_test),
	KUNIT_CASE(nss_fp_mactag_test),
	{}
};

static struct kunit_suite nss_wifi_suite = {
	.name = "nss-wifi",
	.test_cases = nss_wifi_cases,
};
kunit_test_suite(nss_wifi_suite);

MODULE_DESCRIPTION("KUnit tests for nss-wifi's helpers and the NSS flow-set hashes");
MODULE_LICENSE("GPL");
