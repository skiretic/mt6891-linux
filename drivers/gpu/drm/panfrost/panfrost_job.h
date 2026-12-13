/* SPDX-License-Identifier: GPL-2.0 */
/* Copyright 2019 Collabora ltd. */

#ifndef __PANFROST_JOB_H__
#define __PANFROST_JOB_H__

#include <uapi/drm/panfrost_drm.h>
#include <drm/gpu_scheduler.h>

struct panfrost_device;
struct panfrost_gem_object;
struct panfrost_file_priv;

struct panfrost_job {
	struct drm_sched_job base;

	struct kref refcount;

	struct panfrost_device *pfdev;
	struct panfrost_mmu *mmu;
	struct panfrost_jm_ctx *ctx;

	/* Fence to be signaled by IRQ handler when the job is complete. */
	struct dma_fence *done_fence;

	__u64 jc;
	__u32 requirements;
	__u32 flush_id;
	/* rp4pro (RP4-59): no JS_CONFIG_ENABLE_FLUSH_REDUCTION for this job */
	bool rp4_no_flush_reduction;

	struct panfrost_gem_mapping **mappings;
	struct drm_gem_object **bos;
	u32 bo_count;

	/* Fence to be signaled by drm-sched once its done with the job */
	struct dma_fence *render_done_fence;

	struct panfrost_engine_usage *engine_usage;
	bool is_profiled;
	/* This job holds a cycle counter reference (taken when it started). */
	bool cycle_counter_ref;
	ktime_t start_time;
	u64 start_cycles;

	/* Job latency statistics (debugfs job_latency), 0 = not sampled */
	u64 lat_run_ns;		/* run_job() entered */
	u64 lat_wake_ns;	/* last done fence before that -> run_job() */
	u64 lat_hw_ns;		/* written to the hardware */
};

struct panfrost_js_ctx {
	struct drm_sched_entity sched_entity;
	bool enabled;
};

#define NUM_JOB_SLOTS 3

/* Jobs of one slot on the hardware: the running one and JS_HEAD_NEXT. */
#define PANFROST_JOBS_PER_SLOT 2

struct panfrost_jm_ctx {
	struct kref refcnt;
	bool destroyed;
	struct drm_sched_entity slot_entity[NUM_JOB_SLOTS];
};

extern const char * const panfrost_engine_names[];

int panfrost_jm_ctx_create(struct drm_file *file,
			   struct drm_panfrost_jm_ctx_create *args);
int panfrost_jm_ctx_destroy(struct drm_file *file, u32 handle);
void panfrost_jm_ctx_put(struct panfrost_jm_ctx *jm_ctx);
struct panfrost_jm_ctx *panfrost_jm_ctx_get(struct panfrost_jm_ctx *jm_ctx);
struct panfrost_jm_ctx *panfrost_jm_ctx_from_handle(struct drm_file *file, u32 handle);

int panfrost_jm_init(struct panfrost_device *pfdev);
void panfrost_jm_fini(struct panfrost_device *pfdev);
int panfrost_jm_open(struct drm_file *file);
void panfrost_jm_close(struct drm_file *file);
void panfrost_jm_reset_interrupts(struct panfrost_device *pfdev);
void panfrost_jm_enable_interrupts(struct panfrost_device *pfdev);
void panfrost_jm_suspend_irq(struct panfrost_device *pfdev);
int panfrost_jm_is_idle(struct panfrost_device *pfdev);
u32 panfrost_job_hard_stop_as(struct panfrost_device *pfdev, int as);
int panfrost_job_get_slot(struct panfrost_job *job);
int panfrost_job_push(struct panfrost_job *job);
void panfrost_job_put(struct panfrost_job *job);

#ifdef CONFIG_DEBUG_FS
void panfrost_sched_debugfs_init(struct drm_minor *minor);
#endif
struct seq_file;
void panfrost_job_stats_show(struct panfrost_device *pfdev, struct seq_file *m);
void panfrost_job_stats_set(struct panfrost_device *pfdev, bool on);

#endif
