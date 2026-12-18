/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * What a service running on an IPQ807x NSS core (qcom,ipq8074-nss-rproc) can ask its core's
 * remoteproc driver for, beyond the remoteproc API: the core's doorbell to the host, and the
 * core's clock.
 *
 * The core raises one of its interrupt lines to the host by writing a bit of its doorbell
 * register (core address 0x3c000400: bits 11..15 ring lines 0..4 of the rproc node's
 * `interrupts`). The driver requests line 4 as the services' doorbell and hands each ring to
 * the one subscriber, in hard interrupt context.
 */
#ifndef __LINUX_SOC_QCOM_NSS_RPROC_H
#define __LINUX_SOC_QCOM_NSS_RPROC_H

struct rproc;

/* the core's doorbell to the host: fn(arg) runs in hard interrupt context on every ring;
 * -ENODEV when the core has no doorbell line, -EBUSY when another service holds it
 */
int qcom_nss_doorbell_subscribe(struct rproc *rproc, void (*fn)(void *arg), void *arg);
/* no call of fn is running or will run when this returns */
void qcom_nss_doorbell_unsubscribe(struct rproc *rproc);

/* the core's clock, for the service that knows its load: 748.8, 1497.6 or 1689.6 MHz on the
 * IPQ807x (the GCC's table; the PLL updates live). set returns the rate, -EINVAL for one the clock
 * tree does not have exactly, -ENODEV without a "core" clock; get returns 0 without one. */
long qcom_nss_core_rate_set(struct rproc *rproc, unsigned long hz);
unsigned long qcom_nss_core_rate_get(struct rproc *rproc);

#endif
