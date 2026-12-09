/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright 2019 Collabora ltd. */

#ifndef __PANFROST_DEVFREQ_H__
#define __PANFROST_DEVFREQ_H__

#include <linux/devfreq.h>
#include <linux/spinlock.h>
#include <linux/ktime.h>

struct devfreq;
struct thermal_cooling_device;

struct panfrost_device;
struct regulator;

struct panfrost_mt6893_opp {
	unsigned long hz;
	unsigned long base_uv;	/* VGPU from DT, before the user offset */
	bool turbo;		/* above the stock maximum (DT turbo-mode) */
};

struct panfrost_devfreq {
	struct devfreq *devfreq;
	struct thermal_cooling_device *cooling;
	struct devfreq_simple_ondemand_data gov_data;
	bool opp_of_table_added;
	/* MT6893: the OPP core's own regulator handles have been enabled */
	bool mt6893_regs_enabled;
	/* MT6893: the OPP table's regulators (VGPU, VSRAM), from the OPP core */
	struct regulator **mt6893_regs;
	/* MT6893 overclock (RP4-29): DT voltages, user VGPU offset, boot cap */
	struct panfrost_mt6893_opp *mt6893_opps;
	unsigned int mt6893_nr_opps;
	int mt6893_offset_uv;
	unsigned long mt6893_stock_max;

	unsigned long current_frequency;
	unsigned long fast_rate;

	ktime_t busy_time;
	ktime_t idle_time;
	ktime_t time_last_update;
	int busy_count;
	/*
	 * Protect busy_time, idle_time, time_last_update and busy_count
	 * because these can be updated concurrently between multiple jobs.
	 */
	spinlock_t lock;
};

int panfrost_devfreq_init(struct panfrost_device *pfdev);
void panfrost_devfreq_fini(struct panfrost_device *pfdev);

void panfrost_devfreq_resume(struct panfrost_device *pfdev);
void panfrost_devfreq_suspend(struct panfrost_device *pfdev);

void panfrost_devfreq_record_busy(struct panfrost_devfreq *devfreq);
void panfrost_devfreq_record_idle(struct panfrost_devfreq *devfreq);

#endif /* __PANFROST_DEVFREQ_H__ */
