// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm IPQ807x NSS (UBI32) remote processor driver
 *
 * The IPQ807x SoCs carry two Ubicom32 network cores, the NSS cores. Each device-tree node is one
 * instance of this driver: it powers the core (clocks, the NPU rail if the board names one), loads an ELF image into
 * the NSS reserved DDR region or the shared on-chip IMEM, writes the memory the image declares
 * it reads before anyone else has (its NSS_RSC_INIT resource) and releases the core from reset.
 *
 * Nothing here knows which service an image carries. A service is a child node of the core's
 * node; this driver creates its device under the core's rproc device, and the service's driver
 * (nss-wifi) takes the core with rproc_get_by_child(), boots and shuts it down with rproc_boot()
 * and rproc_shutdown() and registers a subdevice for what it must do around the core's start and
 * stop. The core runs its image from fixed addresses: the image's segments say where, and they
 * must fall inside the region the device tree reserves or the IMEM.
 *
 * The host reaches the core through the reserved region (the service's control block and
 * rings) and one doorbell, the "doorbell" mailbox channel, rung by .kick.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/elf.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mailbox_client.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/reboot.h>
#include <linux/regulator/consumer.h>
#include <linux/remoteproc.h>
#include <linux/reset.h>
#include <linux/thermal.h>
#include <linux/soc/qcom/nss_abi_rsc.h>
#include <linux/soc/qcom/nss_rproc.h>

#include "remoteproc_internal.h"

/* the core's control registers ("csr") */
#define NSS_REG_RESET_CTRL	0x0004	/* 1 = held in reset */
#define NSS_REG_CORE_BAR	0x0008
#define NSS_REG_CORE_AMC	0x000c
#define NSS_REG_CORE_BOOT_ADDR	0x0010
#define NSS_REG_INT_STAT2_TYPE	0x0040
#define NSS_REG_INT_STAT3_TYPE	0x0044
#define NSS_REG_IFETCH_RANGE	0x0048

/* the core's own view of its CSR block, written into its BAR register (never mapped here) */
#define NSS_CORE_BAR_VAL	0x3c000000
/*
 * The core rings the host through its doorbell register (core address 0x3c000400): bits
 * 11..15 raise the rproc node's interrupt lines 0..4. Line 4 (bit 15) is the services' doorbell;
 * the others are free for later services or a coredump signal.
 */
#define NSS_N2H_DOORBELL_LINE	4

/*
 * IFETCH_RANGE: the window the core may fetch instructions from. Bit 0 enables it, bits 15:8
 * are the window's base >> 24, bits 31:24 its top >> 24 (0xbf: through 0xbfffffff).
 */
#define NSS_IFETCH_RANGE(base)	(0xbf000001u | (((base) >> 24) << 8))

#define NSS_RESETS		4	/* axi, ahb, nc-axi, core-clamp */

struct qcom_nss {
	struct device *dev;
	struct rproc *rproc;

	void __iomem *regs;		/* csr */
	void __iomem *imem;		/* the core's IMEM window */
	phys_addr_t imem_pa;
	size_t imem_size;
	void __iomem *mem;		/* the reserved DDR region, write-combined */
	phys_addr_t mem_pa;
	size_t mem_size;

	struct clk_bulk_data *clks;
	int num_clks;
	struct clk *core;		/* the UBI32 core clock ("core"), scaled by its service; NULL: fixed */
	struct regulator *npu;		/* without an OPP table: enabled, at its boot level; or NULL */
	bool opp;			/* an OPP table sets the core's rate and the NPU rail's level */

	/*
	 * With an OPP table the core is also a cooling device: state n caps its rate at the
	 * table's n-th rate from the top. The service's rate is kept and applied again when
	 * the cap lifts.
	 */
	struct mutex rate_lock;		/* want_hz, cool_state, powered, the rate set */
	unsigned long want_hz;		/* the rate last asked for */
	unsigned long *rates;		/* the table's rates, fastest first */
	unsigned int num_rates;
	unsigned long cool_state;
	bool powered;			/* prepared: the rate is live and the rail is voted */
	struct reset_control *clamp;
	struct reset_control_bulk_data resets[NSS_RESETS];

	struct mbox_client mbox_cl;
	struct mbox_chan *doorbell;
	struct notifier_block reboot_nb;

	/* the core's doorbell to the host (its interrupt line NSS_N2H_DOORBELL_LINE): one subscriber */
	int n2h_irq;
	void (*n2h_fn)(void *arg);
	void *n2h_arg;

	struct mutex lock;		/* running vs the reboot notifier */
	bool running;			/* released and not held in reset since */
	bool loaded;			/* its image is in memory (IMEM included) and not stopped since */
};

/*
 * The IMEM must be scrubbed before its first use (an uninitialised ECC word faults on read, and
 * an NSS read of it hung the core) -- but never under a core that holds anything in it. The
 * device tree gives each core its own window, but the IMEM is one SRAM and the qca-nss-drv
 * bindings gave both cores the same one: scrub only while no core is loaded or running. A
 * loaded core counts from before its segments go in (a second core's load must not scrub them)
 * until it is stopped, or its start or load fails.
 */
static DEFINE_MUTEX(qcom_nss_imem_lock);
static unsigned int qcom_nss_cores_loaded;

static void qcom_nss_imem_drop(struct qcom_nss *nss)
{
	mutex_lock(&qcom_nss_imem_lock);
	if (nss->loaded) {
		nss->loaded = false;
		qcom_nss_cores_loaded--;
	}
	mutex_unlock(&qcom_nss_imem_lock);
}

static void *qcom_nss_da_to_va(struct rproc *rproc, u64 da, size_t len, bool *is_iomem)
{
	struct qcom_nss *nss = rproc->priv;
	void __iomem *va = NULL;

	if (da >= nss->mem_pa && len <= nss->mem_size &&
	    da - nss->mem_pa <= nss->mem_size - len)
		va = nss->mem + (da - nss->mem_pa);
	else if (da >= nss->imem_pa && len <= nss->imem_size &&
		 da - nss->imem_pa <= nss->imem_size - len)
		va = nss->imem + (da - nss->imem_pa);

	if (va && is_iomem)
		*is_iomem = true;
	return (void __force *)va;
}

static int qcom_nss_sanity_check(struct rproc *rproc, const struct firmware *fw)
{
	const struct elf32_hdr *ehdr = (const struct elf32_hdr *)fw->data;
	int ret;

	ret = rproc_elf_sanity_check(rproc, fw);
	if (ret)
		return ret;
	if (ehdr->e_ident[EI_CLASS] != ELFCLASS32) {
		dev_err(&rproc->dev, "%s is not an ELF32 image\n", rproc->firmware);
		return -EINVAL;
	}
	/* a coredump says what it is a dump of */
	return rproc_coredump_set_elf_info(rproc, ELFCLASS32, le16_to_cpu(ehdr->e_machine));
}

static int qcom_nss_parse_fw(struct rproc *rproc, const struct firmware *fw)
{
	struct qcom_nss *nss = rproc->priv;
	int ret;

	ret = rproc_elf_load_rsc_table(rproc, fw);
	if (ret)
		return ret;

	/* what a coredump holds: everything the core reads and writes that the host can see */
	ret = rproc_coredump_add_segment(rproc, nss->mem_pa, nss->mem_size);
	if (!ret)
		ret = rproc_coredump_add_segment(rproc, nss->imem_pa, nss->imem_size);
	return ret;
}

/*
 * Write the image's NSS_RSC_INIT ranges. The reserved region is no-map DDR that survives a warm
 * reboot, so what the image reads as configuration before its host side has written any still
 * holds the previous session's values; the image lists those words and what they must hold.
 * Run on every load -- a recovery reloads without parsing the resources again -- from the
 * table the core kept (rproc->cached_table), which nothing changes in these entries. Only that
 * copy: table_ptr is either it or, once the core runs, the copy in the no-map region.
 */
static int qcom_nss_apply_init(struct qcom_nss *nss)
{
	struct rproc *rproc = nss->rproc;
	struct resource_table *table = rproc->cached_table;
	size_t table_sz = rproc->table_sz;
	unsigned int i, done = 0;

	if (!table)
		return 0;

	for (i = 0; i < table->num; i++) {
		u32 off = table->offset[i];
		struct fw_rsc_hdr *hdr = (void *)table + off;
		const struct nss_rsc_init *init = (void *)hdr + sizeof(*hdr);
		u32 n, e;

		if (off > table_sz - sizeof(*hdr) || hdr->type != NSS_RSC_INIT)
			continue;
		if (sizeof(*init) > table_sz - off - sizeof(*hdr)) {
			dev_err(nss->dev, "truncated NSS_RSC_INIT entry\n");
			return -EINVAL;
		}
		n = le32_to_cpu(init->num);
		if (n > NSS_RSC_INIT_MAX) {
			dev_err(nss->dev, "NSS_RSC_INIT: %u ranges, at most %u\n",
				n, NSS_RSC_INIT_MAX);
			return -EINVAL;
		}
		for (e = 0; e < n; e++) {
			u32 da = le32_to_cpu(init->ent[e].da);
			u32 len = le32_to_cpu(init->ent[e].len);
			u32 fill = le32_to_cpu(init->ent[e].fill);
			bool is_iomem = false;
			void __iomem *va;
			u32 w;

			va = (void __iomem *)qcom_nss_da_to_va(rproc, da, len, &is_iomem);
			if (!va || (da | len) & 3) {
				dev_err(nss->dev, "NSS_RSC_INIT: %#x+%#x is not in the core's memory\n",
					da, len);
				return -EINVAL;
			}
			if (!fill) {
				memset_io(va, 0, len);
			} else {
				for (w = 0; w < len; w += 4)
					writel_relaxed(fill, va + w);
			}
			done += len;
		}
	}
	if (done)
		dev_dbg(nss->dev, "wrote %u bytes the image reads before its release\n", done);
	return 0;
}

/* the vendor entries an NSS image carries (nss_abi_rsc.h), at resource handling */
static int qcom_nss_handle_rsc(struct rproc *rproc, u32 rsc_type, void *rsc, int offset,
			       int avail)
{
	switch (rsc_type) {
	case NSS_RSC_INIT:
		/* written at every load (qcom_nss_apply_init): a recovery handles no resources */
		if (avail < (int)sizeof(struct nss_rsc_init))
			return -EINVAL;
		return RSC_HANDLED;
	case NSS_RSC_SERVICE:
		/* the service's: its subdevice checks it before the core is released */
		return RSC_HANDLED;
	}
	return RSC_IGNORED;
}

static int qcom_nss_load(struct rproc *rproc, const struct firmware *fw)
{
	struct qcom_nss *nss = rproc->priv;
	int ret;

	mutex_lock(&qcom_nss_imem_lock);
	if (!qcom_nss_cores_loaded)
		memset_io(nss->imem, 0, nss->imem_size);
	if (!nss->loaded) {
		nss->loaded = true;
		qcom_nss_cores_loaded++;
	}
	mutex_unlock(&qcom_nss_imem_lock);

	ret = rproc_elf_load_segments(rproc, fw);
	if (!ret)
		ret = qcom_nss_apply_init(nss);
	if (ret) {
		qcom_nss_imem_drop(nss);
		return ret;
	}
	/* the core reads all of it through its own bus once released */
	wmb();
	return 0;
}

/* the rate the core runs at: the one asked for, under the thermal cap */
static unsigned long qcom_nss_rate_target(struct qcom_nss *nss)
{
	unsigned long cap = nss->rates[min_t(unsigned long, nss->cool_state, nss->num_rates - 1)];

	return min(nss->want_hz, cap);
}

static int qcom_nss_prepare(struct rproc *rproc)
{
	struct qcom_nss *nss = rproc->priv;
	int ret;

	/* the rail first, at the level the core's rate needs */
	if (nss->opp) {
		mutex_lock(&nss->rate_lock);
		ret = dev_pm_opp_set_rate(nss->dev, qcom_nss_rate_target(nss));
		nss->powered = !ret;
		mutex_unlock(&nss->rate_lock);
		if (ret)
			return ret;
	}
	ret = clk_bulk_prepare_enable(nss->num_clks, nss->clks);
	if (ret)
		goto err_opp;
	ret = nss->npu ? regulator_enable(nss->npu) : 0;
	if (ret) {
		clk_bulk_disable_unprepare(nss->num_clks, nss->clks);
		goto err_opp;
	}
	return 0;

err_opp:
	if (nss->opp) {
		mutex_lock(&nss->rate_lock);
		nss->powered = false;
		dev_pm_opp_set_rate(nss->dev, 0);
		mutex_unlock(&nss->rate_lock);
	}
	return ret;
}

static int qcom_nss_unprepare(struct rproc *rproc)
{
	struct qcom_nss *nss = rproc->priv;

	if (nss->npu)
		regulator_disable(nss->npu);
	clk_bulk_disable_unprepare(nss->num_clks, nss->clks);
	if (nss->opp) {
		mutex_lock(&nss->rate_lock);
		nss->powered = false;
		dev_pm_opp_set_rate(nss->dev, 0);	/* drops the rail's vote */
		mutex_unlock(&nss->rate_lock);
	}
	return 0;
}

/*
 * Hold a released core in reset: it stops, and its dirty D-cache is discarded, not written
 * back. Only a released one: the registers of a core whose clocks are off are not to be touched.
 * Either way the core gives up what it holds in the IMEM: a stopped core is reloaded before it
 * runs again.
 */
static void qcom_nss_park(struct qcom_nss *nss)
{
	mutex_lock(&nss->lock);
	if (nss->running) {
		writel(1, nss->regs + NSS_REG_RESET_CTRL);
		nss->running = false;
	}
	qcom_nss_imem_drop(nss);
	mutex_unlock(&nss->lock);
}

static int qcom_nss_start(struct rproc *rproc)
{
	struct qcom_nss *nss = rproc->priv;
	u32 boot = (u32)rproc->bootaddr;
	int ret;

	/*
	 * A full reset pulse first, not only the clamp release: a core that ran before (a reload,
	 * a recovery) keeps its I-cache through a bare release and goes on executing the old
	 * image instead of fetching the one just loaded.
	 */
	ret = reset_control_assert(nss->clamp);
	if (!ret)
		ret = reset_control_bulk_assert(NSS_RESETS, nss->resets);
	if (ret)
		goto drop;
	usleep_range(100, 200);
	ret = reset_control_deassert(nss->clamp);
	usleep_range(10, 20);
	if (!ret)
		ret = reset_control_bulk_deassert(NSS_RESETS, nss->resets);
	if (ret)
		goto drop;

	writel(1, nss->regs + NSS_REG_RESET_CTRL);
	writel(1, nss->regs + NSS_REG_CORE_AMC);
	writel(NSS_CORE_BAR_VAL, nss->regs + NSS_REG_CORE_BAR);
	writel(boot, nss->regs + NSS_REG_CORE_BOOT_ADDR);
	writel(0xffff, nss->regs + NSS_REG_INT_STAT2_TYPE);
	writel(0xff, nss->regs + NSS_REG_INT_STAT3_TYPE);
	writel(NSS_IFETCH_RANGE(boot), nss->regs + NSS_REG_IFETCH_RANGE);

	mutex_lock(&nss->lock);
	nss->running = true;
	writel(0, nss->regs + NSS_REG_RESET_CTRL);	/* release */
	mutex_unlock(&nss->lock);

	dev_info(nss->dev, "%s running from %#x\n", rproc->firmware, boot);
	return 0;

drop:
	/* no stop follows a failed start: the image in the IMEM is nobody's now */
	qcom_nss_imem_drop(nss);
	return ret;
}

static int qcom_nss_stop(struct rproc *rproc)
{
	qcom_nss_park(rproc->priv);
	return 0;
}

/* the host-to-core doorbell: one write, one interrupt into the core */
static void qcom_nss_kick(struct rproc *rproc, int vqid)
{
	struct qcom_nss *nss = rproc->priv;

	if (nss->doorbell && !mbox_send_message(nss->doorbell, NULL))
		mbox_client_txdone(nss->doorbell, 0);
}

static const struct rproc_ops qcom_nss_ops = {
	.prepare		= qcom_nss_prepare,
	.unprepare		= qcom_nss_unprepare,
	.start			= qcom_nss_start,
	.stop			= qcom_nss_stop,
	.kick			= qcom_nss_kick,
	.da_to_va		= qcom_nss_da_to_va,
	.parse_fw		= qcom_nss_parse_fw,
	.handle_rsc		= qcom_nss_handle_rsc,
	.find_loaded_rsc_table	= rproc_elf_find_loaded_rsc_table,
	.load			= qcom_nss_load,
	.sanity_check		= qcom_nss_sanity_check,
	.get_boot_addr		= rproc_elf_get_boot_addr,
};

/* the core rang the host: hand it to the subscriber, in this (hard interrupt) context */
static irqreturn_t qcom_nss_n2h_irq(int irq, void *data)
{
	struct qcom_nss *nss = data;
	void (*fn)(void *arg) = READ_ONCE(nss->n2h_fn);

	if (fn)
		fn(READ_ONCE(nss->n2h_arg));
	return IRQ_HANDLED;
}

int qcom_nss_doorbell_subscribe(struct rproc *rproc, void (*fn)(void *arg), void *arg)
{
	struct qcom_nss *nss = rproc->priv;

	if (nss->n2h_irq <= 0)
		return -ENODEV;
	mutex_lock(&nss->lock);
	if (nss->n2h_fn) {
		mutex_unlock(&nss->lock);
		return -EBUSY;
	}
	WRITE_ONCE(nss->n2h_arg, arg);
	smp_wmb();	/* the argument before the pointer the handler tests */
	WRITE_ONCE(nss->n2h_fn, fn);
	mutex_unlock(&nss->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(qcom_nss_doorbell_subscribe);

void qcom_nss_doorbell_unsubscribe(struct rproc *rproc)
{
	struct qcom_nss *nss = rproc->priv;

	mutex_lock(&nss->lock);
	WRITE_ONCE(nss->n2h_fn, NULL);
	mutex_unlock(&nss->lock);
	if (nss->n2h_irq > 0)
		synchronize_irq(nss->n2h_irq);	/* a ring in flight has returned */
}
EXPORT_SYMBOL_GPL(qcom_nss_doorbell_unsubscribe);

/*
 * The core's clock. The GCC runs the UBI32 core at 748.8, 1497.6 or 1689.6 MHz (its RCG table;
 * the Huayra PLL behind it updates its rate dynamically, which is how the OEM driver scaled it
 * live). A service that knows the core's load sets the rate; the device tree's assigned rate is
 * the one it boots at. Only a rate the clock tree has exactly is accepted. With an OPP table the
 * OPP core sets the rate, raising the NPU rail before a faster clock and lowering it after a slower
 * one; the table must then list the rate.
 */
long qcom_nss_core_rate_set(struct rproc *rproc, unsigned long hz)
{
	struct qcom_nss *nss = rproc->priv;
	struct dev_pm_opp *opp;
	long rounded;
	int ret;

	if (!nss->core)
		return -ENODEV;
	rounded = clk_round_rate(nss->core, hz);
	if (rounded <= 0)
		return rounded ? rounded : -EINVAL;
	if ((unsigned long)rounded != hz)
		return -EINVAL;
	if (!nss->opp) {
		ret = clk_set_rate(nss->core, hz);
		return ret ? ret : (long)hz;
	}
	opp = dev_pm_opp_find_freq_exact(nss->dev, hz, true);
	if (IS_ERR(opp))
		return -EINVAL;			/* not in the table */
	dev_pm_opp_put(opp);
	/* a powered-down core takes the rate when it is prepared */
	mutex_lock(&nss->rate_lock);
	nss->want_hz = hz;
	ret = nss->powered ? dev_pm_opp_set_rate(nss->dev, qcom_nss_rate_target(nss)) : 0;
	mutex_unlock(&nss->rate_lock);
	return ret ? ret : (long)hz;
}
EXPORT_SYMBOL_GPL(qcom_nss_core_rate_set);

unsigned long qcom_nss_core_rate_get(struct rproc *rproc)
{
	struct qcom_nss *nss = rproc->priv;

	return nss->core ? clk_get_rate(nss->core) : 0;
}
EXPORT_SYMBOL_GPL(qcom_nss_core_rate_get);

/* core_rate_hz: the core clock in Hz, read or set by hand (an A/B against the service's governor) */
static ssize_t core_rate_hz_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct rproc *rproc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%lu\n", qcom_nss_core_rate_get(rproc));
}

static ssize_t core_rate_hz_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t len)
{
	struct rproc *rproc = dev_get_drvdata(dev);
	unsigned long hz;
	long ret;

	if (kstrtoul(buf, 0, &hz))
		return -EINVAL;
	ret = qcom_nss_core_rate_set(rproc, hz);
	return ret < 0 ? ret : len;
}
static DEVICE_ATTR_RW(core_rate_hz);

static struct attribute *qcom_nss_attrs[] = {
	&dev_attr_core_rate_hz.attr,
	NULL
};
ATTRIBUTE_GROUPS(qcom_nss);

static int qcom_nss_cool_get_max_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct qcom_nss *nss = cdev->devdata;

	*state = nss->num_rates - 1;
	return 0;
}

static int qcom_nss_cool_get_cur_state(struct thermal_cooling_device *cdev, unsigned long *state)
{
	struct qcom_nss *nss = cdev->devdata;

	mutex_lock(&nss->rate_lock);
	*state = nss->cool_state;
	mutex_unlock(&nss->rate_lock);
	return 0;
}

static int qcom_nss_cool_set_cur_state(struct thermal_cooling_device *cdev, unsigned long state)
{
	struct qcom_nss *nss = cdev->devdata;
	int ret = 0;

	if (state >= nss->num_rates)
		return -EINVAL;
	mutex_lock(&nss->rate_lock);
	if (state != nss->cool_state) {
		nss->cool_state = state;
		if (nss->powered)
			ret = dev_pm_opp_set_rate(nss->dev, qcom_nss_rate_target(nss));
		dev_info(nss->dev, "thermal: core clock capped at %lu Hz\n",
			 nss->rates[state]);
	}
	mutex_unlock(&nss->rate_lock);
	return ret;
}

static const struct thermal_cooling_device_ops qcom_nss_cool_ops = {
	.get_max_state = qcom_nss_cool_get_max_state,
	.get_cur_state = qcom_nss_cool_get_cur_state,
	.set_cur_state = qcom_nss_cool_set_cur_state,
};

/* the table's rates, fastest first; the core boots at the rate the device tree assigned */
static int qcom_nss_cool_init(struct qcom_nss *nss)
{
	struct thermal_cooling_device *cdev;
	unsigned long hz = ULONG_MAX;
	struct dev_pm_opp *opp;
	int n, i;

	n = dev_pm_opp_get_opp_count(nss->dev);
	if (n <= 0)
		return n ? n : -ENODEV;
	nss->rates = devm_kcalloc(nss->dev, n, sizeof(*nss->rates), GFP_KERNEL);
	if (!nss->rates)
		return -ENOMEM;
	for (i = 0; i < n; i++, hz--) {
		opp = dev_pm_opp_find_freq_floor(nss->dev, &hz);
		if (IS_ERR(opp))
			break;
		dev_pm_opp_put(opp);
		nss->rates[i] = hz;
	}
	nss->num_rates = i;
	if (!nss->num_rates)
		return -ENODEV;
	nss->want_hz = clk_get_rate(nss->core);

	if (!of_property_present(nss->dev->of_node, "#cooling-cells"))
		return 0;
	cdev = devm_thermal_of_cooling_device_register(nss->dev, nss->dev->of_node,
						       "nss-core", nss, &qcom_nss_cool_ops);
	return PTR_ERR_OR_ZERO(cdev);
}

/*
 * A warm reboot runs no remove: a running image would go on ringing the EDMA and WCSS registers
 * and reaping their rings while the next kernel, or this one's device_shutdown(), re-initialises
 * them. Hold the core from a reboot notifier, which runs before device_shutdown(); a service's
 * own notifier (nss-wifi's, at INT_MAX) runs before this one.
 */
static int qcom_nss_reboot(struct notifier_block *nb, unsigned long action, void *data)
{
	struct qcom_nss *nss = container_of(nb, struct qcom_nss, reboot_nb);

	if (READ_ONCE(nss->running))
		dev_info(nss->dev, "held in reset for the reboot\n");
	qcom_nss_park(nss);
	return NOTIFY_DONE;
}

static void qcom_nss_free_doorbell(void *data)
{
	mbox_free_channel(data);
}

static void qcom_nss_depopulate(void *data)
{
	struct rproc *rproc = data;

	of_platform_depopulate(&rproc->dev);
}

static int qcom_nss_probe(struct platform_device *pdev)
{
	static const char * const reset_names[NSS_RESETS] = {
		"axi", "ahb", "nc-axi", "core-clamp"
	};
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	const char *fw_name = NULL;
	struct resource *res, mem;
	struct qcom_nss *nss;
	struct rproc *rproc;
	int i, ret;

	of_property_read_string(np, "firmware-name", &fw_name);

	rproc = devm_rproc_alloc(dev, dev_name(dev), &qcom_nss_ops, fw_name, sizeof(*nss));
	if (!rproc)
		return -ENOMEM;
	nss = rproc->priv;
	nss->dev = dev;
	nss->rproc = rproc;
	mutex_init(&nss->lock);
	mutex_init(&nss->rate_lock);

	nss->regs = devm_platform_ioremap_resource_byname(pdev, "csr");
	if (IS_ERR(nss->regs))
		return PTR_ERR(nss->regs);

	/* the IMEM window: mapped, not requested (both cores may be given the same one) */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "imem");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no imem reg\n");
	nss->imem_pa = res->start;
	nss->imem_size = resource_size(res);
	nss->imem = devm_ioremap(dev, nss->imem_pa, nss->imem_size);
	if (!nss->imem)
		return -ENOMEM;

	/* no-map reserved memory, shared by both cores and their services: mapped, not requested */
	ret = of_reserved_mem_region_to_resource(np, 0, &mem);
	if (ret)
		return dev_err_probe(dev, ret, "no memory-region\n");
	nss->mem_pa = mem.start;
	nss->mem_size = resource_size(&mem);
	nss->mem = devm_ioremap_wc(dev, nss->mem_pa, nss->mem_size);
	if (!nss->mem)
		return -ENOMEM;

	nss->num_clks = devm_clk_bulk_get_all(dev, &nss->clks);
	if (nss->num_clks < 0)
		return dev_err_probe(dev, nss->num_clks, "clocks\n");
	for (i = 0; i < nss->num_clks; i++)
		if (nss->clks[i].id && !strcmp(nss->clks[i].id, "core"))
			nss->core = nss->clks[i].clk;
	if (!nss->core)
		dev_warn(dev, "no \"core\" clock: the core's rate stays where the device tree put it\n");
	/*
	 * The NPU rail feeds both cores. An OPP table pairs each core rate with the rail level it
	 * needs: a required OPP of the rail's power domain, or the level of an npu regulator.
	 * Either keeps the highest level a core asks for. Without a table the rail is only
	 * enabled and stays at its boot level.
	 */
	if (nss->core && of_property_present(np, "operating-points-v2")) {
		static const char * const supplies[] = { "npu", NULL };

		ret = devm_pm_opp_set_clkname(dev, "core");
		if (ret)
			return dev_err_probe(dev, ret, "OPP clock\n");
		if (of_property_present(np, "npu-supply")) {
			ret = devm_pm_opp_set_regulators(dev, supplies);
			if (ret)
				return dev_err_probe(dev, ret, "OPP npu supply\n");
		}
		ret = devm_pm_opp_of_add_table(dev);
		if (ret)
			return dev_err_probe(dev, ret, "OPP table\n");
		nss->opp = true;
		ret = qcom_nss_cool_init(nss);
		if (ret)
			return dev_err_probe(dev, ret, "thermal cooling\n");
	} else {
		nss->npu = devm_regulator_get_optional(dev, "npu");
		if (IS_ERR(nss->npu)) {
			if (PTR_ERR(nss->npu) != -ENODEV)
				return dev_err_probe(dev, PTR_ERR(nss->npu), "npu supply\n");
			nss->npu = NULL;
		}
	}

	nss->clamp = devm_reset_control_get_exclusive(dev, "clkrst-clamp");
	if (IS_ERR(nss->clamp))
		return dev_err_probe(dev, PTR_ERR(nss->clamp), "clkrst-clamp reset\n");
	for (i = 0; i < NSS_RESETS; i++)
		nss->resets[i].id = reset_names[i];
	ret = devm_reset_control_bulk_get_exclusive(dev, NSS_RESETS, nss->resets);
	if (ret)
		return dev_err_probe(dev, ret, "resets\n");

	nss->mbox_cl.dev = dev;
	nss->mbox_cl.knows_txdone = true;
	nss->doorbell = mbox_request_channel_byname(&nss->mbox_cl, "doorbell");
	if (IS_ERR(nss->doorbell)) {
		ret = PTR_ERR(nss->doorbell);
		nss->doorbell = NULL;
		if (ret == -EPROBE_DEFER)
			return ret;
		if (ret != -ENODEV)
			dev_warn(dev, "no doorbell (%d): kick does nothing\n", ret);
	} else {
		ret = devm_add_action_or_reset(dev, qcom_nss_free_doorbell, nss->doorbell);
		if (ret)
			return ret;
	}

	/* the core's doorbell to the host: optional, a board may not route the line */
	nss->n2h_irq = platform_get_irq_optional(pdev, NSS_N2H_DOORBELL_LINE);
	if (nss->n2h_irq > 0) {
		ret = devm_request_irq(dev, nss->n2h_irq, qcom_nss_n2h_irq, 0, "nss-n2h", nss);
		if (ret) {
			dev_warn(dev, "no doorbell from the core (%d): services poll\n", ret);
			nss->n2h_irq = 0;
		}
	}

	nss->reboot_nb.notifier_call = qcom_nss_reboot;
	nss->reboot_nb.priority = INT_MAX - 1;
	ret = devm_register_reboot_notifier(dev, &nss->reboot_nb);
	if (ret)
		return ret;

	/* the service on the core boots it, when it has a use for it */
	rproc->auto_boot = false;
	platform_set_drvdata(pdev, rproc);
	ret = devm_rproc_add(dev, rproc);
	if (ret)
		return ret;

	/*
	 * the services (child nodes), under the rproc device so that they find it with
	 * rproc_get_by_child(); removed before the rproc is (devm order)
	 */
	ret = of_platform_populate(np, NULL, NULL, &rproc->dev);
	if (ret)
		return dev_err_probe(dev, ret, "service nodes\n");
	return devm_add_action_or_reset(dev, qcom_nss_depopulate, rproc);
}

static void qcom_nss_remove(struct platform_device *pdev)
{
	struct rproc *rproc = platform_get_drvdata(pdev);

	/*
	 * The services first: one may still hold the core (its stop runs the subdevice
	 * callbacks that hand the radios back and stop the relays), and it expects the core in
	 * the state it left it. The devm action below runs it again on an empty list.
	 */
	of_platform_depopulate(&rproc->dev);
	/* rproc_del's shutdown leaves a crashed core alone: hold it and power it down here */
	if (rproc->state == RPROC_CRASHED) {
		qcom_nss_park(rproc->priv);
		qcom_nss_unprepare(rproc);
	}
}

static const struct of_device_id qcom_nss_of_match[] = {
	{ .compatible = "qcom,ipq8074-nss-rproc" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_nss_of_match);

static struct platform_driver qcom_nss_driver = {
	.probe = qcom_nss_probe,
	.remove = qcom_nss_remove,
	.driver = {
		.name = "qcom-nss-rproc",
		.of_match_table = qcom_nss_of_match,
		.dev_groups = qcom_nss_groups,
		/* a service holds the core: it cannot follow an unbind */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(qcom_nss_driver);

MODULE_DESCRIPTION("Qualcomm IPQ807x NSS (UBI32) remote processor driver");
MODULE_LICENSE("GPL");
