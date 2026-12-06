/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Retroid Pocket 4 Pro: the USB-C port driver (tcpci_mt6360) hands the
 * charging coordinator (drivers/power/supply/rp4pro-dualchg.c, rp4pro local)
 * a hook that limits the PD sink to 5 V (PD 9 V fallback).
 *
 * The port driver registers after its TCPM port exists and before its alert
 * interrupt is enabled, and unregisters before the port goes away.  The
 * coordinator calls the hook (with its own lock held, never from atomic
 * context) with true = sink PDOs above 5 V not used, false = all sink PDOs
 * of the DT.  rp4pro_dualchg_register_pd() calls the hook once at once with
 * the decision in force: 5 V only until the coordinator has probed and
 * allowed 9 V.  Without the coordinator the stub returns -ENODEV and the port
 * driver keeps the port at 5 V itself.
 */
#ifndef __LINUX_POWER_RP4PRO_DUALCHG_H
#define __LINUX_POWER_RP4PRO_DUALCHG_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct fwnode_handle;

typedef int (*rp4pro_dualchg_pd_fn)(void *ctx, bool only_5v);

#if IS_REACHABLE(CONFIG_CHARGER_RP4PRO_DUALCHG)
int rp4pro_dualchg_register_pd(struct fwnode_handle *port_node,
			       rp4pro_dualchg_pd_fn fn, void *ctx);
void rp4pro_dualchg_unregister_pd(void *ctx);
#else
static inline int rp4pro_dualchg_register_pd(struct fwnode_handle *port_node,
					     rp4pro_dualchg_pd_fn fn, void *ctx)
{
	return -ENODEV;
}

static inline void rp4pro_dualchg_unregister_pd(void *ctx)
{
}
#endif

#endif
