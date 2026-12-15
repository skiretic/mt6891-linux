// SPDX-License-Identifier: GPL-2.0
/* Copyright 2019 Linaro, Ltd, Rob Herring <robh@kernel.org> */
/* Copyright 2019 Collabora ltd. */
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/dma-resv.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_print.h>
#include <drm/gpu_scheduler.h>
#include <drm/panfrost_drm.h>

#include "panfrost_device.h"
#include "panfrost_devfreq.h"
#include "panfrost_job.h"
#include "panfrost_features.h"
#include "panfrost_issues.h"
#include "panfrost_gem.h"
#include "panfrost_regs.h"
#include "panfrost_gpu.h"
#include "panfrost_mmu.h"
#include "panfrost_dump.h"

#define MAX_JM_CTX_PER_FILE 64
#define JOB_TIMEOUT_MS 500

#define job_write(dev, reg, data) writel(data, dev->iomem + (reg))
#define job_read(dev, reg) readl(dev->iomem + (reg))

/*
 * rp4pro (RP4-19): finish jobs in the hard interrupt handler instead of the
 * IRQ thread. A done job then signals its fence (and wakes the scheduler of
 * the jobs that wait for it) without the thread wakeup in between, which
 * matters when the jobs are a few microseconds long. Can be switched at any
 * time; 0 = upstream behaviour. Default 1 on the handheld's images (RP4-49:
 * the faster job path measured on image 42, research/rp4-19-job-latency.md).
 */
static bool panfrost_job_irq_hard = true;
module_param_named(job_irq_hard, panfrost_job_irq_hard, bool, 0644);
MODULE_PARM_DESC(job_irq_hard,
		 "Finish jobs in the hard IRQ handler, not the IRQ thread (rp4pro, default 1)");

/*
 * rp4pro (RP4-19): which workqueue runs the schedulers' run_job/free_job
 * work. Read when the device is probed.
 *   0  upstream: one ordered, unbound workqueue per job slot (allocated by
 *      drm_sched). The worker runs wherever the CPU scheduler puts it.
 *   1  one per-CPU workqueue for all slots: the work runs on the CPU that
 *      queued it, i.e. for a job started by a fence the CPU that handled the
 *      job interrupt, with no second CPU to wake.
 *   2  as 0, workers at high priority (nice -20).
 *   3  as 1, workers at high priority.
 * With 1 and 3 the run_job and free_job work of a slot can run at the same
 * time on two CPUs (as with nouveau's scheduler workqueue); they share
 * nothing in this driver.
 */
static unsigned int panfrost_submit_wq;
module_param_named(submit_wq, panfrost_submit_wq, uint, 0444);
MODULE_PARM_DESC(submit_wq,
		 "Scheduler workqueue: 0 upstream, 1 per-CPU, 2 high priority, 3 per-CPU + high priority (rp4pro, default 0)");

/*
 * rp4pro (RP4-59): honour PANFROST_JD_REQ_RP4PRO_SKIP_CACHE_START/END, i.e.
 * leave out the job slot's cache clean+invalidate at the start or end of a
 * job that asks for it.  0 = flush around every job as upstream does (the
 * bits are still accepted, so userspace keeps working).  Can be switched at
 * any time; read when a job is written to the hardware.
 */
static bool panfrost_skip_cache_flush = true;
module_param_named(skip_cache_flush, panfrost_skip_cache_flush, bool, 0644);
MODULE_PARM_DESC(skip_cache_flush,
		 "Honour the SKIP_CACHE_START/END job bits (rp4pro, default 1; 0 = flush around every job)");

/* Passes over JOB_INT_RAWSTAT per hard interrupt, see panfrost_jm_irq_handler(). */
#define PANFROST_JOB_HARDIRQ_PASSES 4

const char * const panfrost_engine_names[] = {
	"fragment", "vertex-tiler", "compute-only"
};

struct panfrost_queue_state {
	struct drm_gpu_scheduler sched;
	u64 fence_context;
	u64 emit_seqno;
};

/*
 * rp4pro (RP4-19): job latency statistics, debugfs dri/<dev>/job_latency.
 * The handheld's kernel has no tracepoints, and what limits a frame made of
 * many tiny jobs is the time between the jobs: done interrupt -> fence ->
 * scheduler work -> next job on the hardware. Histograms of each step, per
 * job slot, with the CPUs that did the work. Off (no timestamps taken) until
 * 1 is written to the file; all of it is updated under job_lock.
 */
#define PANFROST_LAT_BUCKETS 16
static const u32 panfrost_lat_bound_us[PANFROST_LAT_BUCKETS - 1] = {
	1, 2, 3, 4, 6, 8, 12, 16, 24, 32, 48, 64, 128, 256, 1024
};

struct panfrost_lat_hist {
	u64 sum_ns;
	u32 n;
	u32 bucket[PANFROST_LAT_BUCKETS];
};

struct panfrost_slot_stats {
	u64 jobs;		/* jobs written to the hardware */
	u64 queued_next;	/* ... while a job of the slot was still on it */
	u64 last_irq_ns;	/* interrupt time of the slot's last done job */
	/* last done fence of any slot -> run_job() entered (scheduler wakeup) */
	struct panfrost_lat_hist wake;
	/* run_job() entered -> JS_COMMAND_NEXT written */
	struct panfrost_lat_hist submit;
	/* slot found empty: its last job seen done -> next job written */
	struct panfrost_lat_hist gap;
	/* on the hardware (after the slot's previous job) -> interrupt seen */
	struct panfrost_lat_hist hw;
	/* interrupt seen (hard handler) -> done fence signalled */
	struct panfrost_lat_hist done;
};

#define PANFROST_STAT_CPUS 16

struct panfrost_job_stats {
	bool on;
	u64 since_ns;
	u64 until_ns;		/* when stopped */
	u64 last_done_ns;	/* last done fence signalled, any slot */
	u64 irq_ns;		/* hard handler entry, taken by the next pass */
	u64 pass_irq_ns;	/* interrupt time of the pass being handled */
	u64 irqs;		/* handler runs that found work */
	u64 passes;		/* passes over JOB_INT_RAWSTAT */
	u32 done_cpu[PANFROST_STAT_CPUS];	/* per finished pass */
	u32 submit_cpu[PANFROST_STAT_CPUS];	/* per job written */
	struct panfrost_slot_stats slot[NUM_JOB_SLOTS];
};

struct panfrost_job_slot {
	struct panfrost_queue_state queue[NUM_JOB_SLOTS];
	spinlock_t job_lock;
	int irq;
	struct panfrost_job_stats stats;
	/* Our own scheduler workqueues, see panfrost_submit_wq. */
	struct workqueue_struct *submit_wq[NUM_JOB_SLOTS];
};

static struct panfrost_job *
to_panfrost_job(struct drm_sched_job *sched_job)
{
	return container_of(sched_job, struct panfrost_job, base);
}

struct panfrost_fence {
	struct dma_fence base;
	struct drm_device *dev;
	/* panfrost seqno for signaled() test */
	u64 seqno;
	int queue;
};

static inline struct panfrost_fence *
to_panfrost_fence(struct dma_fence *fence)
{
	return (struct panfrost_fence *)fence;
}

static const char *panfrost_fence_get_driver_name(struct dma_fence *fence)
{
	return "panfrost";
}

static const char *panfrost_fence_get_timeline_name(struct dma_fence *fence)
{
	struct panfrost_fence *f = to_panfrost_fence(fence);

	switch (f->queue) {
	case 0:
		return "panfrost-js-0";
	case 1:
		return "panfrost-js-1";
	case 2:
		return "panfrost-js-2";
	default:
		return NULL;
	}
}

static const struct dma_fence_ops panfrost_fence_ops = {
	.get_driver_name = panfrost_fence_get_driver_name,
	.get_timeline_name = panfrost_fence_get_timeline_name,
};

static struct dma_fence *panfrost_fence_create(struct panfrost_device *pfdev, int js_num)
{
	struct panfrost_fence *fence;
	struct panfrost_job_slot *js = pfdev->js;

	fence = kzalloc_obj(*fence);
	if (!fence)
		return ERR_PTR(-ENOMEM);

	fence->dev = &pfdev->base;
	fence->queue = js_num;
	fence->seqno = ++js->queue[js_num].emit_seqno;
	dma_fence_init(&fence->base, &panfrost_fence_ops, &js->job_lock,
		       js->queue[js_num].fence_context, fence->seqno);

	return &fence->base;
}

int panfrost_job_get_slot(struct panfrost_job *job)
{
	/* JS0: fragment jobs.
	 * JS1: vertex/tiler jobs
	 * JS2: compute jobs
	 */
	if (job->requirements & PANFROST_JD_REQ_FS)
		return 0;

/* Not exposed to userspace yet */
#if 0
	if (job->requirements & PANFROST_JD_REQ_ONLY_COMPUTE) {
		if ((job->requirements & PANFROST_JD_REQ_CORE_GRP_MASK) &&
		    (job->pfdev->features.nr_core_groups == 2))
			return 2;
		if (panfrost_has_hw_issue(job->pfdev, HW_ISSUE_8987))
			return 2;
	}
#endif
	return 1;
}

static void panfrost_job_write_affinity(struct panfrost_device *pfdev,
					u32 requirements,
					int js)
{
	u64 affinity;

	/*
	 * Use all cores for now.
	 * Eventually we may need to support tiler only jobs and h/w with
	 * multiple (2) coherent core groups
	 */
	affinity = pfdev->features.shader_present;

	job_write(pfdev, JS_AFFINITY_NEXT_LO(js), lower_32_bits(affinity));
	job_write(pfdev, JS_AFFINITY_NEXT_HI(js), upper_32_bits(affinity));
}

static u32
panfrost_get_job_chain_flag(const struct panfrost_job *job)
{
	struct panfrost_fence *f = to_panfrost_fence(job->done_fence);

	if (!panfrost_has_hw_feature(job->pfdev, HW_FEATURE_JOBCHAIN_DISAMBIGUATION))
		return 0;

	return (f->seqno & 1) ? JS_CONFIG_JOB_CHAIN_FLAG : 0;
}

/*
 * A job only holds a cycle counter reference if it was actually started:
 * panfrost_job_hw_submit() puts a job in pfdev->jobs[] even when a reset is
 * pending, but then neither starts it nor takes the reference.
 */
static void panfrost_job_put_cycle_counter(struct panfrost_job *job)
{
	if (job->cycle_counter_ref) {
		job->cycle_counter_ref = false;
		panfrost_cycle_counter_put(job->pfdev);
	}
}

static struct panfrost_job *
panfrost_dequeue_job(struct panfrost_device *pfdev, int slot)
{
	struct panfrost_job *job = pfdev->jobs[slot][0];

	WARN_ON(!job);

	if (job->is_profiled && job->engine_usage) {
		job->engine_usage->elapsed_ns[slot] +=
			ktime_to_ns(ktime_sub(ktime_get(), job->start_time));
		job->engine_usage->cycles[slot] +=
			panfrost_cycle_counter_read(pfdev) - job->start_cycles;
	}

	panfrost_job_put_cycle_counter(job);

	pfdev->jobs[slot][0] = pfdev->jobs[slot][1];
	pfdev->jobs[slot][1] = NULL;

	return job;
}

static unsigned int
panfrost_enqueue_job(struct panfrost_device *pfdev, int slot,
		     struct panfrost_job *job)
{
	if (WARN_ON(!job))
		return 0;

	if (!pfdev->jobs[slot][0]) {
		pfdev->jobs[slot][0] = job;
		return 0;
	}

	WARN_ON(pfdev->jobs[slot][1]);
	pfdev->jobs[slot][1] = job;
	WARN_ON(panfrost_get_job_chain_flag(job) ==
		panfrost_get_job_chain_flag(pfdev->jobs[slot][0]));
	return 1;
}

static void panfrost_lat_add(struct panfrost_lat_hist *h, u64 ns)
{
	u32 us = div_u64(ns, NSEC_PER_USEC);
	unsigned int i;

	for (i = 0; i < PANFROST_LAT_BUCKETS - 1; i++) {
		if (us < panfrost_lat_bound_us[i])
			break;
	}

	h->bucket[i]++;
	h->n++;
	h->sum_ns += ns;
}

static unsigned int panfrost_stat_cpu(void)
{
	return min_t(unsigned int, raw_smp_processor_id(), PANFROST_STAT_CPUS - 1);
}

/* job_lock held, the job has just been written to subslot of js. */
static void panfrost_job_stats_submit(struct panfrost_device *pfdev,
				      struct panfrost_job *job, int js,
				      unsigned int subslot)
{
	struct panfrost_job_stats *st = &pfdev->js->stats;
	struct panfrost_slot_stats *ss = &st->slot[js];
	u64 now;

	job->lat_hw_ns = 0;
	if (!st->on || !job->lat_run_ns)
		return;

	now = ktime_get_ns();
	job->lat_hw_ns = now;
	ss->jobs++;
	if (subslot)
		ss->queued_next++;
	else if (ss->last_irq_ns && now > ss->last_irq_ns)
		panfrost_lat_add(&ss->gap, now - ss->last_irq_ns);
	if (job->lat_wake_ns)
		panfrost_lat_add(&ss->wake, job->lat_wake_ns);
	panfrost_lat_add(&ss->submit, now - job->lat_run_ns);
	st->submit_cpu[panfrost_stat_cpu()]++;
}

/* job_lock held, the job's done fence has just been signalled. */
static void panfrost_job_stats_done(struct panfrost_device *pfdev,
				    struct panfrost_job *job)
{
	struct panfrost_job_stats *st = &pfdev->js->stats;
	struct panfrost_slot_stats *ss;
	u64 now, irq, start;

	if (!st->on || !job->lat_hw_ns)
		return;

	ss = &st->slot[panfrost_job_get_slot(job)];
	now = ktime_get_ns();
	irq = st->pass_irq_ns ? st->pass_irq_ns : now;
	start = max(job->lat_hw_ns, ss->last_irq_ns);
	if (irq > start)
		panfrost_lat_add(&ss->hw, irq - start);
	if (now >= irq)
		panfrost_lat_add(&ss->done, now - irq);
	ss->last_irq_ns = irq;
	WRITE_ONCE(st->last_done_ns, now);
	job->lat_hw_ns = 0;
}

void panfrost_job_stats_set(struct panfrost_device *pfdev, bool on)
{
	struct panfrost_job_stats *st = &pfdev->js->stats;
	unsigned long flags;

	spin_lock_irqsave(&pfdev->js->job_lock, flags);
	if (on) {
		memset(st, 0, sizeof(*st));
		st->since_ns = ktime_get_ns();
	} else if (st->on) {
		st->until_ns = ktime_get_ns();
	}
	WRITE_ONCE(st->on, on);
	spin_unlock_irqrestore(&pfdev->js->job_lock, flags);
}

static void panfrost_lat_show(struct seq_file *m, int js, const char *name,
			      const struct panfrost_lat_hist *h)
{
	u64 mean_ns = h->n ? div_u64(h->sum_ns, h->n) : 0;
	unsigned int i;

	seq_printf(m, "js%d %-6s n=%u mean_us=%llu.%llu |", js, name, h->n,
		   mean_ns / 1000, (mean_ns % 1000) / 100);
	for (i = 0; i < PANFROST_LAT_BUCKETS; i++)
		seq_printf(m, " %u", h->bucket[i]);
	seq_putc(m, '\n');
}

void panfrost_job_stats_show(struct panfrost_device *pfdev, struct seq_file *m)
{
	struct panfrost_job_stats *st;
	unsigned long flags;
	unsigned int i;
	u64 end;

	st = kmalloc(sizeof(*st), GFP_KERNEL);
	if (!st)
		return;

	spin_lock_irqsave(&pfdev->js->job_lock, flags);
	*st = pfdev->js->stats;
	spin_unlock_irqrestore(&pfdev->js->job_lock, flags);

	end = st->on ? ktime_get_ns() : st->until_ns;
	seq_printf(m, "job latency statistics: %s, %llu ms (write 1 = start from zero, 0 = stop)\n",
		   st->on ? "on" : "off",
		   st->since_ns ? div_u64(end - st->since_ns, NSEC_PER_MSEC) : 0);
	seq_printf(m, "job_irq_hard=%d submit_wq=%u job_irq=%d jobs_per_slot=%u\n",
		   panfrost_job_irq_hard, panfrost_submit_wq, pfdev->js->irq,
		   pfdev->js->queue[0].sched.credit_limit);
	seq_printf(m, "irqs=%llu passes=%llu\n", st->irqs, st->passes);
	seq_puts(m, "done_cpu");
	for (i = 0; i < PANFROST_STAT_CPUS; i++)
		seq_printf(m, " %u", st->done_cpu[i]);
	seq_puts(m, "\nsubmit_cpu");
	for (i = 0; i < PANFROST_STAT_CPUS; i++)
		seq_printf(m, " %u", st->submit_cpu[i]);
	seq_puts(m, "\nbuckets_us_below");
	for (i = 0; i < PANFROST_LAT_BUCKETS - 1; i++)
		seq_printf(m, " %u", panfrost_lat_bound_us[i]);
	seq_puts(m, " inf\n");

	for (i = 0; i < NUM_JOB_SLOTS; i++) {
		const struct panfrost_slot_stats *ss = &st->slot[i];

		seq_printf(m, "js%u %s: jobs=%llu queued_next=%llu\n", i,
			   panfrost_engine_names[i], ss->jobs, ss->queued_next);
		panfrost_lat_show(m, i, "wake", &ss->wake);
		panfrost_lat_show(m, i, "submit", &ss->submit);
		panfrost_lat_show(m, i, "gap", &ss->gap);
		panfrost_lat_show(m, i, "hw", &ss->hw);
		panfrost_lat_show(m, i, "done", &ss->done);
	}

	kfree(st);
}

static int panfrost_job_hw_submit(struct panfrost_job *job, int js)
{
	struct panfrost_device *pfdev = job->pfdev;
	unsigned int subslot;
	unsigned long flags;
	u32 cfg;
	u64 jc_head = job->jc;
	int ret;

	ret = pm_runtime_get_sync(pfdev->base.dev);
	if (ret < 0)
		goto err_hwsubmit;

	if (WARN_ON(job_read(pfdev, JS_COMMAND_NEXT(js)))) {
		ret = -EINVAL;
		goto err_hwsubmit;
	}

	ret = panfrost_mmu_as_get(pfdev, job->mmu);
	if (ret < 0)
		goto err_hwsubmit;

	cfg = ret;

	panfrost_devfreq_record_busy(&pfdev->pfdevfreq);

	job_write(pfdev, JS_HEAD_NEXT_LO(js), lower_32_bits(jc_head));
	job_write(pfdev, JS_HEAD_NEXT_HI(js), upper_32_bits(jc_head));

	panfrost_job_write_affinity(pfdev, job->requirements, js);

	/* start MMU, medium priority, cache clean/flush on end, clean/flush on
	 * start */
	cfg |= JS_CONFIG_THREAD_PRI(8) | panfrost_get_job_chain_flag(job);

	/* rp4pro (RP4-59): as kbase does for BASE_JD_REQ_SKIP_CACHE_START/END,
	 * no cache maintenance (START/END_FLUSH_NO_ACTION = 0) where the job
	 * asks for none.  The L2 is physically tagged and shared by all
	 * address spaces, so skipped flushes only delay the clean of the
	 * submitting file's own writes: the next job without the bit (of any
	 * file), an AS switch (FLUSH_MEM in panfrost_mmu_enable), an unmap
	 * (FLUSH_MEM while l2_dirty, see panfrost_mmu_unmap), runtime suspend
	 * and reset (panfrost_gpu_clean_caches) all clean it. */
	if (!(job->requirements & PANFROST_JD_REQ_RP4PRO_SKIP_CACHE_START) ||
	    !READ_ONCE(panfrost_skip_cache_flush))
		cfg |= JS_CONFIG_START_FLUSH_CLEAN_INVALIDATE;

	if (!(job->requirements & PANFROST_JD_REQ_RP4PRO_SKIP_CACHE_END) ||
	    !READ_ONCE(panfrost_skip_cache_flush))
		cfg |= JS_CONFIG_END_FLUSH_CLEAN_INVALIDATE;
	else
		WRITE_ONCE(pfdev->l2_dirty, true);

	if (panfrost_has_hw_feature(pfdev, HW_FEATURE_FLUSH_REDUCTION) &&
	    !job->rp4_no_flush_reduction)
		cfg |= JS_CONFIG_ENABLE_FLUSH_REDUCTION;

	if (panfrost_has_hw_issue(pfdev, HW_ISSUE_10649))
		cfg |= JS_CONFIG_START_MMU;

	job_write(pfdev, JS_CONFIG_NEXT(js), cfg);

	if (panfrost_has_hw_feature(pfdev, HW_FEATURE_FLUSH_REDUCTION))
		job_write(pfdev, JS_FLUSH_ID_NEXT(js), job->flush_id);

	/* GO ! */

	spin_lock_irqsave(&pfdev->js->job_lock, flags);
	subslot = panfrost_enqueue_job(pfdev, js, job);
	/* Don't queue the job if a reset is in progress */
	if (!atomic_read(&pfdev->reset.pending)) {
		job->is_profiled = pfdev->profile_mode;

		if (job->requirements & PANFROST_JD_REQ_CYCLE_COUNT ||
		    job->is_profiled) {
			panfrost_cycle_counter_get(pfdev);
			job->cycle_counter_ref = true;
		}

		if (job->is_profiled) {
			job->start_time = ktime_get();
			job->start_cycles = panfrost_cycle_counter_read(pfdev);
		}

		job_write(pfdev, JS_COMMAND_NEXT(js), JS_COMMAND_START);
		panfrost_job_stats_submit(pfdev, job, js, subslot);
		dev_dbg(pfdev->base.dev,
			"JS: Submitting atom %p to js[%d][%d] with head=0x%llx AS %d",
			job, js, subslot, jc_head, cfg & 0xf);
	}
	spin_unlock_irqrestore(&pfdev->js->job_lock, flags);

	return 0;

err_hwsubmit:
	pm_runtime_put_autosuspend(pfdev->base.dev);
	return ret;
}

static int panfrost_acquire_object_fences(struct drm_gem_object **bos,
					  int bo_count,
					  struct drm_sched_job *job)
{
	int i, ret;

	for (i = 0; i < bo_count; i++) {
		ret = dma_resv_reserve_fences(bos[i]->resv, 1);
		if (ret)
			return ret;

		/* panfrost always uses write mode in its current uapi */
		ret = drm_sched_job_add_implicit_dependencies(job, bos[i],
							      true);
		if (ret)
			return ret;
	}

	return 0;
}

static void panfrost_attach_object_fences(struct drm_gem_object **bos,
					  int bo_count,
					  struct dma_fence *fence)
{
	int i;

	for (i = 0; i < bo_count; i++)
		dma_resv_add_fence(bos[i]->resv, fence, DMA_RESV_USAGE_WRITE);
}

int panfrost_job_push(struct panfrost_job *job)
{
	struct panfrost_device *pfdev = job->pfdev;
	struct ww_acquire_ctx acquire_ctx;
	int ret = 0;

	ret = drm_gem_lock_reservations(job->bos, job->bo_count,
					    &acquire_ctx);
	if (ret)
		return ret;

	mutex_lock(&pfdev->sched_lock);
	drm_sched_job_arm(&job->base);

	job->render_done_fence = dma_fence_get(&job->base.s_fence->finished);

	ret = panfrost_acquire_object_fences(job->bos, job->bo_count,
					     &job->base);
	if (ret) {
		mutex_unlock(&pfdev->sched_lock);
		goto unlock;
	}

	kref_get(&job->refcount); /* put by scheduler job completion */

	drm_sched_entity_push_job(&job->base);

	mutex_unlock(&pfdev->sched_lock);

	panfrost_attach_object_fences(job->bos, job->bo_count,
				      job->render_done_fence);

unlock:
	drm_gem_unlock_reservations(job->bos, job->bo_count, &acquire_ctx);

	return ret;
}

static void panfrost_job_cleanup(struct kref *ref)
{
	struct panfrost_job *job = container_of(ref, struct panfrost_job,
						refcount);
	unsigned int i;

	dma_fence_put(job->done_fence);
	dma_fence_put(job->render_done_fence);

	if (job->mappings) {
		for (i = 0; i < job->bo_count; i++) {
			if (!job->mappings[i])
				break;

			atomic_dec(&job->mappings[i]->obj->gpu_usecount);
			panfrost_gem_mapping_put(job->mappings[i]);
		}
		kvfree(job->mappings);
	}

	if (job->bos) {
		for (i = 0; i < job->bo_count; i++)
			drm_gem_object_put(job->bos[i]);

		kvfree(job->bos);
	}

	panfrost_jm_ctx_put(job->ctx);
	kfree(job);
}

void panfrost_job_put(struct panfrost_job *job)
{
	kref_put(&job->refcount, panfrost_job_cleanup);
}

static void panfrost_job_free(struct drm_sched_job *sched_job)
{
	struct panfrost_job *job = to_panfrost_job(sched_job);

	drm_sched_job_cleanup(sched_job);

	panfrost_job_put(job);
}

static struct dma_fence *panfrost_job_run(struct drm_sched_job *sched_job)
{
	struct panfrost_job *job = to_panfrost_job(sched_job);
	struct panfrost_device *pfdev = job->pfdev;
	int slot = panfrost_job_get_slot(job);
	struct dma_fence *fence = NULL;
	int ret;

	job->lat_run_ns = 0;
	if (READ_ONCE(pfdev->js->stats.on)) {
		u64 last_done = READ_ONCE(pfdev->js->stats.last_done_ns);

		job->lat_run_ns = ktime_get_ns();
		job->lat_wake_ns = (last_done && job->lat_run_ns > last_done) ?
				   job->lat_run_ns - last_done : 0;
	}

	if (job->ctx->destroyed)
		return ERR_PTR(-ECANCELED);

	if (unlikely(READ_ONCE(pfdev->wedged)))
		return ERR_PTR(-EIO);

	if (unlikely(job->base.s_fence->finished.error))
		return NULL;

	/* Nothing to execute: can happen if the job has finished while
	 * we were resetting the GPU.
	 */
	if (!job->jc)
		return NULL;

	fence = panfrost_fence_create(pfdev, slot);
	if (IS_ERR(fence))
		return fence;

	if (job->done_fence)
		dma_fence_put(job->done_fence);
	job->done_fence = dma_fence_get(fence);

	ret = panfrost_job_hw_submit(job, slot);
	if (ret) {
		dma_fence_put(fence);
		return ERR_PTR(ret);
	}

	return fence;
}

void panfrost_jm_reset_interrupts(struct panfrost_device *pfdev)
{
	job_write(pfdev, JOB_INT_CLEAR, ALL_JS_INT_MASK);
}

void panfrost_jm_enable_interrupts(struct panfrost_device *pfdev)
{
	clear_bit(PANFROST_COMP_BIT_JOB, pfdev->is_suspended);
	job_write(pfdev, JOB_INT_MASK, ALL_JS_INT_MASK);
}

void panfrost_jm_suspend_irq(struct panfrost_device *pfdev)
{
	set_bit(PANFROST_COMP_BIT_JOB, pfdev->is_suspended);

	job_write(pfdev, JOB_INT_MASK, 0);
	synchronize_irq(pfdev->js->irq);
}

static void panfrost_job_handle_err(struct panfrost_device *pfdev,
				    struct panfrost_job *job,
				    unsigned int js)
{
	u32 js_status = job_read(pfdev, JS_STATUS(js));
	const char *exception_name = panfrost_exception_name(js_status);
	bool signal_fence = true;

	if (!panfrost_exception_is_fault(js_status)) {
		dev_dbg(pfdev->base.dev, "js event, js=%d, status=%s, head=0x%x, tail=0x%x",
			js, exception_name,
			job_read(pfdev, JS_HEAD_LO(js)),
			job_read(pfdev, JS_TAIL_LO(js)));
	} else {
		dev_err(pfdev->base.dev, "js fault, js=%d, status=%s, head=0x%x, tail=0x%x",
			js, exception_name,
			job_read(pfdev, JS_HEAD_LO(js)),
			job_read(pfdev, JS_TAIL_LO(js)));
	}

	if (js_status == DRM_PANFROST_EXCEPTION_STOPPED) {
		/* Update the job head so we can resume */
		job->jc = job_read(pfdev, JS_TAIL_LO(js)) |
			  ((u64)job_read(pfdev, JS_TAIL_HI(js)) << 32);

		/* The job will be resumed, don't signal the fence */
		signal_fence = false;
	} else if (js_status == DRM_PANFROST_EXCEPTION_TERMINATED) {
		/* Job has been hard-stopped, flag it as canceled */
		dma_fence_set_error(job->done_fence, -ECANCELED);
		job->jc = 0;
	} else if (panfrost_exception_is_fault(js_status)) {
		/* We might want to provide finer-grained error code based on
		 * the exception type, but unconditionally setting to EINVAL
		 * is good enough for now.
		 */
		dma_fence_set_error(job->done_fence, -EINVAL);
		job->jc = 0;
	}

	panfrost_mmu_as_put(pfdev, job->mmu);
	panfrost_devfreq_record_idle(&pfdev->pfdevfreq);

	if (signal_fence) {
		dma_fence_signal_locked(job->done_fence);
		panfrost_job_stats_done(pfdev, job);
	}

	pm_runtime_put_autosuspend(pfdev->base.dev);

	if (panfrost_exception_needs_reset(pfdev, js_status)) {
		atomic_set(&pfdev->reset.pending, 1);
		drm_sched_fault(&pfdev->js->queue[js].sched);
	}
}

static void panfrost_jm_handle_done(struct panfrost_device *pfdev,
				    struct panfrost_job *job)
{
	/* Set ->jc to 0 to avoid re-submitting an already finished job (can
	 * happen when we receive the DONE interrupt while doing a GPU reset).
	 */
	job->jc = 0;
	panfrost_mmu_as_put(pfdev, job->mmu);
	panfrost_devfreq_record_idle(&pfdev->pfdevfreq);

	dma_fence_signal_locked(job->done_fence);
	panfrost_job_stats_done(pfdev, job);
	pm_runtime_put_autosuspend(pfdev->base.dev);
}

static void panfrost_jm_handle_irq(struct panfrost_device *pfdev, u32 status)
{
	struct panfrost_job *done[NUM_JOB_SLOTS][2] = {};
	struct panfrost_job *failed[NUM_JOB_SLOTS] = {};
	u32 js_state = 0, js_events = 0;
	unsigned int i, j;

	/* First we collect all failed/done jobs. */
	while (status) {
		u32 js_state_mask = 0;

		for (j = 0; j < NUM_JOB_SLOTS; j++) {
			if (status & MK_JS_MASK(j))
				js_state_mask |= MK_JS_MASK(j);

			if (status & JOB_INT_MASK_DONE(j)) {
				if (done[j][0])
					done[j][1] = panfrost_dequeue_job(pfdev, j);
				else
					done[j][0] = panfrost_dequeue_job(pfdev, j);
			}

			if (status & JOB_INT_MASK_ERR(j)) {
				/* Cancel the next submission. Will be submitted
				 * after we're done handling this failure if
				 * there's no reset pending.
				 */
				job_write(pfdev, JS_COMMAND_NEXT(j), JS_COMMAND_NOP);
				failed[j] = panfrost_dequeue_job(pfdev, j);
			}
		}

		/* JS_STATE is sampled when JOB_INT_CLEAR is written.
		 * For each BIT(slot) or BIT(slot + 16) bit written to
		 * JOB_INT_CLEAR, the corresponding bits in JS_STATE
		 * (BIT(slot) and BIT(slot + 16)) are updated, but this
		 * is racy. If we only have one job done at the time we
		 * read JOB_INT_RAWSTAT but the second job fails before we
		 * clear the status, we end up with a status containing
		 * only the DONE bit and consider both jobs as DONE since
		 * JS_STATE reports both NEXT and CURRENT as inactive.
		 * To prevent that, let's repeat this clear+read steps
		 * until status is 0.
		 */
		job_write(pfdev, JOB_INT_CLEAR, status);
		js_state &= ~js_state_mask;
		js_state |= job_read(pfdev, JOB_INT_JS_STATE) & js_state_mask;
		js_events |= status;
		status = job_read(pfdev, JOB_INT_RAWSTAT);
	}

	/* Then we handle the dequeued jobs. */
	for (j = 0; j < NUM_JOB_SLOTS; j++) {
		if (!(js_events & MK_JS_MASK(j)))
			continue;

		if (failed[j]) {
			panfrost_job_handle_err(pfdev, failed[j], j);
		} else if (pfdev->jobs[j][0] && !(js_state & MK_JS_MASK(j))) {
			/* When the current job doesn't fail, the JM dequeues
			 * the next job without waiting for an ACK, this means
			 * we can have 2 jobs dequeued and only catch the
			 * interrupt when the second one is done. If both slots
			 * are inactive, but one job remains in pfdev->jobs[j],
			 * consider it done. Of course that doesn't apply if a
			 * failure happened since we cancelled execution of the
			 * job in _NEXT (see above).
			 */
			if (WARN_ON(!done[j][0]))
				done[j][0] = panfrost_dequeue_job(pfdev, j);
			else
				done[j][1] = panfrost_dequeue_job(pfdev, j);
		}

		for (i = 0; i < ARRAY_SIZE(done[0]) && done[j][i]; i++)
			panfrost_jm_handle_done(pfdev, done[j][i]);
	}

	/* And finally we requeue jobs that were waiting in the second slot
	 * and have been stopped if we detected a failure on the first slot.
	 */
	for (j = 0; j < NUM_JOB_SLOTS; j++) {
		if (!(js_events & MK_JS_MASK(j)))
			continue;

		if (!failed[j] || !pfdev->jobs[j][0])
			continue;

		if (pfdev->jobs[j][0]->jc == 0) {
			/* The job was cancelled, signal the fence now */
			struct panfrost_job *canceled = panfrost_dequeue_job(pfdev, j);

			dma_fence_set_error(canceled->done_fence, -ECANCELED);
			panfrost_jm_handle_done(pfdev, canceled);
		} else if (!atomic_read(&pfdev->reset.pending)) {
			/* Requeue the job we removed if no reset is pending */
			job_write(pfdev, JS_COMMAND_NEXT(j), JS_COMMAND_START);
		}
	}
}

/*
 * job_lock is also the lock of the job fences, which the dma_fence core takes
 * with interrupts off from any context, and this runs in the hard interrupt
 * handler when job_irq_hard is set: every user disables interrupts.
 */
static void panfrost_jm_handle_irqs(struct panfrost_device *pfdev,
				    unsigned int passes)
{
	struct panfrost_job_stats *st = &pfdev->js->stats;
	u32 status = job_read(pfdev, JOB_INT_RAWSTAT);
	bool first = true;
	unsigned long flags;

	while (status && passes--) {
		pm_runtime_mark_last_busy(pfdev->base.dev);

		spin_lock_irqsave(&pfdev->js->job_lock, flags);
		if (st->on) {
			/*
			 * First pass: what the hard handler saw. Later
			 * passes: jobs that finished meanwhile, seen now.
			 */
			st->pass_irq_ns = first ? READ_ONCE(st->irq_ns) : 0;
			if (!st->pass_irq_ns)
				st->pass_irq_ns = ktime_get_ns();
			WRITE_ONCE(st->irq_ns, 0);
			st->irqs += first;
			st->passes++;
			st->done_cpu[panfrost_stat_cpu()]++;
		}
		panfrost_jm_handle_irq(pfdev, status);
		spin_unlock_irqrestore(&pfdev->js->job_lock, flags);
		status = job_read(pfdev, JOB_INT_RAWSTAT);
		first = false;
	}
}

static u32 panfrost_active_slots(struct panfrost_device *pfdev,
				 u32 *js_state_mask, u32 js_state)
{
	u32 rawstat;

	if (!(js_state & *js_state_mask))
		return 0;

	rawstat = job_read(pfdev, JOB_INT_RAWSTAT);
	if (rawstat) {
		unsigned int i;

		for (i = 0; i < NUM_JOB_SLOTS; i++) {
			if (rawstat & MK_JS_MASK(i))
				*js_state_mask &= ~MK_JS_MASK(i);
		}
	}

	return js_state & *js_state_mask;
}

static void
panfrost_reset(struct panfrost_device *pfdev,
	       struct drm_sched_job *bad)
{
	u32 js_state, js_state_mask = 0xffffffff;
	unsigned long flags;
	unsigned int i, j;
	bool cookie;
	int ret;

	if (!atomic_read(&pfdev->reset.pending))
		return;

	/* Stop the schedulers.
	 *
	 * FIXME: We temporarily get out of the dma_fence_signalling section
	 * because the cleanup path generate lockdep splats when taking locks
	 * to release job resources. We should rework the code to follow this
	 * pattern:
	 *
	 *	try_lock
	 *	if (locked)
	 *		release
	 *	else
	 *		schedule_work_to_release_later
	 */
	for (i = 0; i < NUM_JOB_SLOTS; i++)
		drm_sched_stop(&pfdev->js->queue[i].sched, bad);

	cookie = dma_fence_begin_signalling();

	if (bad)
		drm_sched_increase_karma(bad);

	/* Mask job interrupts and synchronize to make sure we won't be
	 * interrupted during our reset.
	 */
	job_write(pfdev, JOB_INT_MASK, 0);
	synchronize_irq(pfdev->js->irq);

	for (i = 0; i < NUM_JOB_SLOTS; i++) {
		/* Cancel the next job and soft-stop the running job. */
		job_write(pfdev, JS_COMMAND_NEXT(i), JS_COMMAND_NOP);
		job_write(pfdev, JS_COMMAND(i), JS_COMMAND_SOFT_STOP);
	}

	/* Wait at most 10ms for soft-stops to complete */
	ret = readl_poll_timeout(pfdev->iomem + JOB_INT_JS_STATE, js_state,
				 !panfrost_active_slots(pfdev, &js_state_mask, js_state),
				 10, 10000);

	if (ret)
		dev_err(pfdev->base.dev, "Soft-stop failed\n");

	/* Handle the remaining interrupts before we reset. */
	panfrost_jm_handle_irqs(pfdev, UINT_MAX);

	/* Remaining interrupts have been handled, but we might still have
	 * stuck jobs. Let's make sure the PM counters stay balanced by
	 * manually calling pm_runtime_put_noidle() and
	 * panfrost_devfreq_record_idle() for each stuck job.
	 * Let's also make sure the cycle counting register's refcnt is
	 * kept balanced to prevent it from running forever
	 */
	spin_lock_irqsave(&pfdev->js->job_lock, flags);
	for (i = 0; i < NUM_JOB_SLOTS; i++) {
		for (j = 0; j < ARRAY_SIZE(pfdev->jobs[0]) && pfdev->jobs[i][j]; j++) {
			panfrost_job_put_cycle_counter(pfdev->jobs[i][j]);
			pm_runtime_put_noidle(pfdev->base.dev);
			panfrost_devfreq_record_idle(&pfdev->pfdevfreq);
		}
	}
	memset(pfdev->jobs, 0, sizeof(pfdev->jobs));
	spin_unlock_irqrestore(&pfdev->js->job_lock, flags);

	/* rp4pro (RP4-59): best effort, write back what jobs that skipped
	 * their end-of-job clean left in the L2 before the reset drops it.
	 * Short timeout: the GPU may be stuck.  Hold the reset lock like the
	 * reset itself: a perfcnt dump programs the GPU under the read side
	 * and clears CLEAN_CACHES_COMPLETED, which would hide the completion
	 * this clean polls for.  The dump's own waiter is completed by
	 * panfrost_perfcnt_reset() below. */
	if (READ_ONCE(pfdev->l2_dirty) && !READ_ONCE(pfdev->wedged)) {
		guard(rwsem_write)(&pfdev->reset.lock);

		gpu_write(pfdev, GPU_INT_MASK, 0);
		synchronize_irq(pfdev->gpu_irq);
		panfrost_gpu_clean_caches(pfdev, 5000);
		WRITE_ONCE(pfdev->l2_dirty, false);
	}

	/* Proceed with reset now. */
	panfrost_device_reset(pfdev, false);

	/* GPU has been reset, we can clear the reset pending bit. */
	atomic_set(&pfdev->reset.pending, 0);

	/* Now resubmit jobs that were previously queued but didn't have a
	 * chance to finish.
	 * FIXME: We temporarily get out of the DMA fence signalling section
	 * while resubmitting jobs because the job submission logic will
	 * allocate memory with the GFP_KERNEL flag which can trigger memory
	 * reclaim and exposes a lock ordering issue.
	 */
	dma_fence_end_signalling(cookie);
	for (i = 0; i < NUM_JOB_SLOTS; i++)
		drm_sched_resubmit_jobs(&pfdev->js->queue[i].sched);
	cookie = dma_fence_begin_signalling();

	/* Restart the schedulers */
	for (i = 0; i < NUM_JOB_SLOTS; i++)
		drm_sched_start(&pfdev->js->queue[i].sched, 0);

	/* Re-enable job interrupts now that everything has been restarted. */
	panfrost_jm_enable_interrupts(pfdev);

	dma_fence_end_signalling(cookie);
}

static enum drm_gpu_sched_stat panfrost_job_timedout(struct drm_sched_job
						     *sched_job)
{
	struct panfrost_job *job = to_panfrost_job(sched_job);
	struct panfrost_device *pfdev = job->pfdev;
	int js = panfrost_job_get_slot(job);
	u64 fault_addr;
	u32 js_state, rawstat, fault;

	/*
	 * If the GPU managed to complete this jobs fence, the timeout has
	 * fired before free-job worker. The timeout is spurious, so bail out.
	 */
	if (dma_fence_is_signaled(job->done_fence))
		return DRM_GPU_SCHED_STAT_NO_HANG;

	/*
	 * Panfrost IRQ handler may take a long time to process an interrupt
	 * if there is another IRQ handler hogging the processing.
	 * For example, the HDMI encoder driver might be stuck in the IRQ
	 * handler for a significant time in a case of bad cable connection.
	 * In order to catch such cases and not report spurious Panfrost
	 * job timeouts, synchronize the IRQ handler and re-check the fence
	 * status.
	 */
	synchronize_irq(pfdev->js->irq);

	if (dma_fence_is_signaled(job->done_fence)) {
		dev_warn(pfdev->base.dev, "unexpectedly high interrupt latency\n");
		return DRM_GPU_SCHED_STAT_NO_HANG;
	}

	js_state = job_read(pfdev, JOB_INT_JS_STATE);
	rawstat = job_read(pfdev, JOB_INT_RAWSTAT);
	fault = gpu_read(pfdev, GPU_FAULT_STATUS);
	fault_addr = gpu_read(pfdev, GPU_FAULT_ADDRESS_LO) |
		     ((u64)gpu_read(pfdev, GPU_FAULT_ADDRESS_HI) << 32);

	dev_err(pfdev->base.dev,
		"gpu sched timeout, js=%d, config=0x%x, status=0x%x, head=0x%x, tail=0x%x, js_state=0x%x, int_rawstat=0x%x, fault=0x%x addr=0x%llx, cmd=0x%x cmd_next=0x%x jc=0x%llx, sched_job=%p",
		js,
		job_read(pfdev, JS_CONFIG(js)),
		job_read(pfdev, JS_STATUS(js)),
		job_read(pfdev, JS_HEAD_LO(js)),
		job_read(pfdev, JS_TAIL_LO(js)),
		js_state, rawstat, fault, fault_addr,
		job_read(pfdev, JS_COMMAND(js)),
		job_read(pfdev, JS_COMMAND_NEXT(js)),
		job->jc, sched_job);

	/*
	 * Second line for the hang analysis: JOB_INT_JS_STATE above is only
	 * sampled at JOB_INT_CLEAR, so also print the power/MMU state as it
	 * is now (cores powered? AS faulted or still translating? clock).
	 */
	{
		int as = job->mmu ? job->mmu->as : -1;

		dev_err(pfdev->base.dev,
			"timeout state: gpu_status=0x%x gpu_rawstat=0x%x shader_ready=0x%x tiler_ready=0x%x l2_ready=0x%x shader_pwrtrans=0x%x mmu_rawstat=0x%x as=%d as_status=0x%x as_faultstatus=0x%x clk=%lu rpm_usage=%d owner=%s[%d]",
			gpu_read(pfdev, GPU_STATUS),
			gpu_read(pfdev, GPU_INT_RAWSTAT),
			gpu_read(pfdev, SHADER_READY_LO),
			gpu_read(pfdev, TILER_READY_LO),
			gpu_read(pfdev, L2_READY_LO),
			gpu_read(pfdev, SHADER_PWRTRANS_LO),
			gpu_read(pfdev, MMU_INT_RAWSTAT),
			as,
			as >= 0 ? gpu_read(pfdev, AS_STATUS(as)) : 0,
			as >= 0 ? gpu_read(pfdev, AS_FAULTSTATUS(as)) : 0,
			pfdev->clock ? clk_get_rate(pfdev->clock) : 0,
			atomic_read(&pfdev->base.dev->power.usage_count),
			job->mmu ? job->mmu->owner_comm : "?",
			job->mmu ? job->mmu->owner_tgid : -1);
	}

	panfrost_core_dump(job);

	atomic_set(&pfdev->reset.pending, 1);
	panfrost_reset(pfdev, sched_job);

	return DRM_GPU_SCHED_STAT_RESET;
}

static void panfrost_reset_work(struct work_struct *work)
{
	struct panfrost_device *pfdev;

	pfdev = container_of(work, struct panfrost_device, reset.work);
	panfrost_reset(pfdev, NULL);
}

static const struct drm_sched_backend_ops panfrost_sched_ops = {
	.run_job = panfrost_job_run,
	.timedout_job = panfrost_job_timedout,
	.free_job = panfrost_job_free
};

static irqreturn_t panfrost_jm_irq_handler_thread(int irq, void *data)
{
	struct panfrost_device *pfdev = data;

	panfrost_jm_handle_irqs(pfdev, UINT_MAX);

	/* Enable interrupts only if we're not about to get suspended */
	if (!test_bit(PANFROST_COMP_BIT_JOB, pfdev->is_suspended))
		job_write(pfdev, JOB_INT_MASK, ALL_JS_INT_MASK);

	return IRQ_HANDLED;
}

static irqreturn_t panfrost_jm_irq_handler(int irq, void *data)
{
	struct panfrost_device *pfdev = data;
	u32 status;

	if (test_bit(PANFROST_COMP_BIT_JOB, pfdev->is_suspended))
		return IRQ_NONE;

	status = job_read(pfdev, JOB_INT_STAT);
	if (!status)
		return IRQ_NONE;

	if (READ_ONCE(pfdev->js->stats.on))
		WRITE_ONCE(pfdev->js->stats.irq_ns, ktime_get_ns());

	if (READ_ONCE(panfrost_job_irq_hard)) {
		/*
		 * Everything the thread does is allowed here: register
		 * access, fence signalling, an asynchronous runtime PM put
		 * and, on a fault, a log line and the scheduler's timeout
		 * work. The interrupt stays unmasked; it is level triggered,
		 * so what is still pending after the bounded number of passes
		 * (jobs that finished while we were here) raises it again.
		 * The mask is zero while the thread runs or a reset is in
		 * progress, so this cannot run next to either.
		 */
		panfrost_jm_handle_irqs(pfdev, PANFROST_JOB_HARDIRQ_PASSES);
		return IRQ_HANDLED;
	}

	job_write(pfdev, JOB_INT_MASK, 0);
	return IRQ_WAKE_THREAD;
}

static void panfrost_jm_free_submit_wqs(struct panfrost_device *pfdev)
{
	struct panfrost_job_slot *js = pfdev->js;
	int j;

	/* The per-CPU workqueue is shared by the slots. */
	for (j = 0; j < NUM_JOB_SLOTS; j++) {
		if (js->submit_wq[j] && (!j || js->submit_wq[j] != js->submit_wq[0]))
			destroy_workqueue(js->submit_wq[j]);
	}
	memset(js->submit_wq, 0, sizeof(js->submit_wq));
}

static int panfrost_jm_alloc_submit_wqs(struct panfrost_device *pfdev)
{
	struct panfrost_job_slot *js = pfdev->js;
	unsigned int mode = panfrost_submit_wq;
	unsigned int prio = (mode & 2) ? WQ_HIGHPRI : 0;
	int j;

	if (!mode)
		return 0;

	if (mode > 3) {
		dev_warn(pfdev->base.dev, "submit_wq=%u unknown, using 0\n", mode);
		return 0;
	}

	for (j = 0; j < NUM_JOB_SLOTS; j++) {
		if (mode & 1) {
			if (!j)
				js->submit_wq[0] =
					alloc_workqueue("panfrost-submit",
							WQ_PERCPU | WQ_MEM_RECLAIM | prio, 0);
			else
				js->submit_wq[j] = js->submit_wq[0];
		} else {
			js->submit_wq[j] =
				alloc_ordered_workqueue("panfrost-%s",
							WQ_MEM_RECLAIM | prio,
							panfrost_engine_names[j]);
		}

		if (!js->submit_wq[j]) {
			panfrost_jm_free_submit_wqs(pfdev);
			return -ENOMEM;
		}
	}

	dev_info(pfdev->base.dev, "scheduler workqueue: %s%s (submit_wq=%u)\n",
		 (mode & 1) ? "per-CPU" : "ordered per slot",
		 prio ? ", high priority" : "", mode);
	return 0;
}

int panfrost_jm_init(struct panfrost_device *pfdev)
{
	struct drm_sched_init_args args = {
		.ops = &panfrost_sched_ops,
		.num_rqs = DRM_SCHED_PRIORITY_COUNT,
		.credit_limit = PANFROST_JOBS_PER_SLOT,
		.timeout = msecs_to_jiffies(JOB_TIMEOUT_MS),
		.dev = pfdev->base.dev,
	};
	struct panfrost_job_slot *js;
	int ret, j;

	BUILD_BUG_ON(ARRAY_SIZE(panfrost_engine_names) != NUM_JOB_SLOTS);

	/* All GPUs have two entries per queue, but without jobchain
	 * disambiguation stopping the right job in the close path is tricky,
	 * so let's just advertise one entry in that case.
	 */
	if (!panfrost_has_hw_feature(pfdev, HW_FEATURE_JOBCHAIN_DISAMBIGUATION))
		args.credit_limit = 1;

	js = devm_kzalloc_obj(pfdev->base.dev, *js);
	if (!js)
		return -ENOMEM;
	pfdev->js = js;

	INIT_WORK(&pfdev->reset.work, panfrost_reset_work);
	spin_lock_init(&js->job_lock);
	mutex_init(&pfdev->sched_lock);
	init_rwsem(&pfdev->reset.lock);

	js->irq = platform_get_irq_byname(to_platform_device(pfdev->base.dev), "job");
	if (js->irq < 0)
		return js->irq;

	ret = devm_request_threaded_irq(pfdev->base.dev, js->irq,
					panfrost_jm_irq_handler,
					panfrost_jm_irq_handler_thread,
					IRQF_SHARED, KBUILD_MODNAME "-job",
					pfdev);
	if (ret) {
		dev_err(pfdev->base.dev, "failed to request job irq");
		return ret;
	}

	pfdev->reset.wq = alloc_ordered_workqueue("panfrost-reset", 0);
	if (!pfdev->reset.wq)
		return -ENOMEM;
	args.timeout_wq = pfdev->reset.wq;

	ret = panfrost_jm_alloc_submit_wqs(pfdev);
	if (ret)
		goto err_wqs;

	for (j = 0; j < NUM_JOB_SLOTS; j++) {
		js->queue[j].fence_context = dma_fence_context_alloc(1);
		args.name = panfrost_engine_names[j];
		/* NULL: drm_sched allocates its own ordered workqueue */
		args.submit_wq = js->submit_wq[j];

		ret = drm_sched_init(&js->queue[j].sched, &args);
		if (ret) {
			dev_err(pfdev->base.dev, "Failed to create scheduler: %d.", ret);
			goto err_sched;
		}
	}

	panfrost_jm_reset_interrupts(pfdev);
	panfrost_jm_enable_interrupts(pfdev);

	return 0;

err_sched:
	for (j--; j >= 0; j--)
		drm_sched_fini(&js->queue[j].sched);

err_wqs:
	panfrost_jm_free_submit_wqs(pfdev);
	destroy_workqueue(pfdev->reset.wq);
	return ret;
}

void panfrost_jm_fini(struct panfrost_device *pfdev)
{
	struct panfrost_job_slot *js = pfdev->js;
	int j;

	job_write(pfdev, JOB_INT_MASK, 0);

	for (j = 0; j < NUM_JOB_SLOTS; j++) {
		drm_sched_fini(&js->queue[j].sched);
	}

	panfrost_jm_free_submit_wqs(pfdev);
	disable_work_sync(&pfdev->reset.work);
	destroy_workqueue(pfdev->reset.wq);
}

int panfrost_jm_open(struct drm_file *file)
{
	struct panfrost_file_priv *panfrost_priv = file->driver_priv;
	int ret;

	struct drm_panfrost_jm_ctx_create default_jm_ctx = {
		.priority = PANFROST_JM_CTX_PRIORITY_MEDIUM,
	};

	xa_init_flags(&panfrost_priv->jm_ctxs, XA_FLAGS_ALLOC);

	ret = panfrost_jm_ctx_create(file, &default_jm_ctx);
	if (ret)
		return ret;

	/* We expect the default context to be assigned handle 0. */
	if (WARN_ON(default_jm_ctx.handle))
		return -EINVAL;

	return 0;
}

void panfrost_jm_close(struct drm_file *file)
{
	struct panfrost_file_priv *panfrost_priv = file->driver_priv;
	struct panfrost_jm_ctx *jm_ctx;
	unsigned long i;

	xa_for_each(&panfrost_priv->jm_ctxs, i, jm_ctx)
		panfrost_jm_ctx_destroy(file, i);

	xa_destroy(&panfrost_priv->jm_ctxs);
}

/*
 * rp4pro: kbase order for an unhandled MMU fault (kbase_mmu_report_fault_and_kill):
 * hard-stop the jobs running on the faulting address space first, then
 * disable the AS.  panfrost disabled the AS (FLUSH_MEM + UPDATE) while the
 * job that faulted was still active; on image 17 that wait never finished
 * ("AS_ACTIVE bit stuck"), the soft reset then timed out and the hard reset
 * at 836 MHz was followed by a fault storm.  Only the slot's current job is
 * stopped; JS_COMMAND_NEXT is left alone.  Returns the stopped slot mask.
 *
 * job_lock keeps software from starting a job here, but the job manager
 * promotes JS_*_NEXT on its own: if the current job ends between the
 * JS_CONFIG read and the JS_COMMAND write, a plain HARD_STOP lands on the
 * job of another address space that was queued behind it.  With jobchain
 * disambiguation the two jobs of a slot carry opposite JOB_CHAIN_FLAGs
 * (panfrost_enqueue_job()), so HARD_STOP_0/1 with the flag read together
 * with the AS only acts on the job that was checked (as the context
 * destroy path and kbase do).  Without the feature a slot has no _NEXT job
 * (credit_limit 1), and the plain HARD_STOP is safe.
 */
u32 panfrost_job_hard_stop_as(struct panfrost_device *pfdev, int as)
{
	bool disamb = panfrost_has_hw_feature(pfdev, HW_FEATURE_JOBCHAIN_DISAMBIGUATION);
	unsigned long flags;
	u32 stopped = 0;
	int js;

	spin_lock_irqsave(&pfdev->js->job_lock, flags);
	for (js = 0; js < NUM_JOB_SLOTS; js++) {
		u32 status = job_read(pfdev, JS_STATUS(js));
		u32 cfg = job_read(pfdev, JS_CONFIG(js));
		u32 cmd = JS_COMMAND_HARD_STOP;

		if (status != 0x08 /* ACTIVE */ || (cfg & 0xf) != (u32)as)
			continue;
		if (disamb)
			cmd = (cfg & JS_CONFIG_JOB_CHAIN_FLAG) ?
			      JS_COMMAND_HARD_STOP_1 : JS_COMMAND_HARD_STOP_0;
		job_write(pfdev, JS_COMMAND(js), cmd);
		stopped |= BIT(js);
	}
	spin_unlock_irqrestore(&pfdev->js->job_lock, flags);

	return stopped;
}

int panfrost_jm_is_idle(struct panfrost_device *pfdev)
{
	struct panfrost_job_slot *js = pfdev->js;
	int i;

	for (i = 0; i < NUM_JOB_SLOTS; i++) {
		/* If there are any jobs in the HW queue, we're not idle */
		if (atomic_read(&js->queue[i].sched.credit_count))
			return false;
	}

	return true;
}

static void panfrost_jm_ctx_release(struct kref *kref)
{
	struct panfrost_jm_ctx *jm_ctx = container_of(kref, struct panfrost_jm_ctx, refcnt);

	WARN_ON(!jm_ctx->destroyed);

	for (u32 i = 0; i < ARRAY_SIZE(jm_ctx->slot_entity); i++)
		drm_sched_entity_destroy(&jm_ctx->slot_entity[i]);

	kfree(jm_ctx);
}

void
panfrost_jm_ctx_put(struct panfrost_jm_ctx *jm_ctx)
{
	if (jm_ctx)
		kref_put(&jm_ctx->refcnt, panfrost_jm_ctx_release);
}

struct panfrost_jm_ctx *
panfrost_jm_ctx_get(struct panfrost_jm_ctx *jm_ctx)
{
	if (jm_ctx)
		kref_get(&jm_ctx->refcnt);

	return jm_ctx;
}

struct panfrost_jm_ctx *
panfrost_jm_ctx_from_handle(struct drm_file *file, u32 handle)
{
	struct panfrost_file_priv *priv = file->driver_priv;
	struct panfrost_jm_ctx *jm_ctx;

	xa_lock(&priv->jm_ctxs);
	jm_ctx = panfrost_jm_ctx_get(xa_load(&priv->jm_ctxs, handle));
	xa_unlock(&priv->jm_ctxs);

	return jm_ctx;
}

static int jm_ctx_prio_to_drm_sched_prio(struct drm_file *file,
					 enum drm_panfrost_jm_ctx_priority in,
					 enum drm_sched_priority *out)
{
	switch (in) {
	case PANFROST_JM_CTX_PRIORITY_LOW:
		*out = DRM_SCHED_PRIORITY_LOW;
		return 0;
	case PANFROST_JM_CTX_PRIORITY_MEDIUM:
		*out = DRM_SCHED_PRIORITY_NORMAL;
		return 0;
	case PANFROST_JM_CTX_PRIORITY_HIGH:
		if (!panfrost_high_prio_allowed(file))
			return -EACCES;

		*out = DRM_SCHED_PRIORITY_HIGH;
		return 0;
	default:
		return -EINVAL;
	}
}

int panfrost_jm_ctx_create(struct drm_file *file,
			   struct drm_panfrost_jm_ctx_create *args)
{
	struct panfrost_file_priv *priv = file->driver_priv;
	struct panfrost_device *pfdev = priv->pfdev;
	enum drm_sched_priority sched_prio;
	struct panfrost_jm_ctx *jm_ctx;
	int ret;

	jm_ctx = kzalloc_obj(*jm_ctx);
	if (!jm_ctx)
		return -ENOMEM;

	kref_init(&jm_ctx->refcnt);

	ret = jm_ctx_prio_to_drm_sched_prio(file, args->priority, &sched_prio);
	if (ret)
		goto err_put_jm_ctx;

	for (u32 i = 0; i < NUM_JOB_SLOTS; i++) {
		struct drm_gpu_scheduler *sched = &pfdev->js->queue[i].sched;

		ret = drm_sched_entity_init(&jm_ctx->slot_entity[i], sched_prio,
					    &sched, 1, NULL);
		if (ret)
			goto err_put_jm_ctx;
	}

	ret = xa_alloc(&priv->jm_ctxs, &args->handle, jm_ctx,
		       XA_LIMIT(0, MAX_JM_CTX_PER_FILE), GFP_KERNEL);
	if (ret)
		goto err_put_jm_ctx;

	return 0;

err_put_jm_ctx:
	jm_ctx->destroyed = true;
	panfrost_jm_ctx_put(jm_ctx);
	return ret;
}

int panfrost_jm_ctx_destroy(struct drm_file *file, u32 handle)
{
	struct panfrost_file_priv *priv = file->driver_priv;
	struct panfrost_device *pfdev = priv->pfdev;
	struct panfrost_jm_ctx *jm_ctx;
	unsigned long flags;

	jm_ctx = xa_erase(&priv->jm_ctxs, handle);
	if (!jm_ctx)
		return -EINVAL;

	jm_ctx->destroyed = true;

	/* Kill in-flight jobs */
	spin_lock_irqsave(&pfdev->js->job_lock, flags);
	for (u32 i = 0; i < ARRAY_SIZE(jm_ctx->slot_entity); i++) {
		struct drm_sched_entity *entity = &jm_ctx->slot_entity[i];

		for (int j = ARRAY_SIZE(pfdev->jobs[0]) - 1; j >= 0; j--) {
			struct panfrost_job *job = pfdev->jobs[i][j];
			u32 cmd;

			if (!job || job->base.entity != entity)
				continue;

			if (j == 1) {
				/* Try to cancel the job before it starts */
				job_write(pfdev, JS_COMMAND_NEXT(i), JS_COMMAND_NOP);
				/* Reset the job head so it doesn't get restarted if
				 * the job in the first slot failed.
				 */
				job->jc = 0;
			}

			if (panfrost_has_hw_feature(pfdev, HW_FEATURE_JOBCHAIN_DISAMBIGUATION)) {
				cmd = panfrost_get_job_chain_flag(job) ?
				      JS_COMMAND_HARD_STOP_1 :
				      JS_COMMAND_HARD_STOP_0;
			} else {
				cmd = JS_COMMAND_HARD_STOP;
			}

			job_write(pfdev, JS_COMMAND(i), cmd);

			/* Jobs can outlive their file context */
			job->engine_usage = NULL;
		}
	}
	spin_unlock_irqrestore(&pfdev->js->job_lock, flags);

	panfrost_jm_ctx_put(jm_ctx);
	return 0;
}

#ifdef CONFIG_DEBUG_FS
static void show_panfrost_jm_ctx(struct panfrost_jm_ctx *jm_ctx, u32 handle,
				 struct seq_file *m)
{
	struct drm_device *ddev = ((struct drm_info_node *)m->private)->minor->dev;
	const char *prio = "UNKNOWN";

	static const char * const prios[] = {
		[DRM_SCHED_PRIORITY_HIGH] = "HIGH",
		[DRM_SCHED_PRIORITY_NORMAL] = "NORMAL",
		[DRM_SCHED_PRIORITY_LOW] = "LOW",
	};

	if (jm_ctx->slot_entity[0].priority !=
	    jm_ctx->slot_entity[1].priority)
		drm_warn(ddev, "Slot priorities should be the same in a single context");

	if (jm_ctx->slot_entity[0].priority < ARRAY_SIZE(prios))
		prio = prios[jm_ctx->slot_entity[0].priority];

	seq_printf(m, " JM context %u: priority %s\n", handle, prio);
}

static int show_file_jm_ctxs(struct panfrost_file_priv *pfile,
			     struct seq_file *m)
{
	struct panfrost_jm_ctx *jm_ctx;
	unsigned long i;

	xa_lock(&pfile->jm_ctxs);
	xa_for_each(&pfile->jm_ctxs, i, jm_ctx) {
		jm_ctx = panfrost_jm_ctx_get(jm_ctx);
		xa_unlock(&pfile->jm_ctxs);
		show_panfrost_jm_ctx(jm_ctx, i, m);
		panfrost_jm_ctx_put(jm_ctx);
		xa_lock(&pfile->jm_ctxs);
	}
	xa_unlock(&pfile->jm_ctxs);

	return 0;
}

static int show_each_file(struct seq_file *m, void *arg)
{
	struct drm_info_node *node = (struct drm_info_node *)m->private;
	struct drm_device *ddev = node->minor->dev;
	int (*show)(struct panfrost_file_priv *, struct seq_file *) =
		node->info_ent->data;
	struct drm_file *file;
	int ret;

	ret = mutex_lock_interruptible(&ddev->filelist_mutex);
	if (ret)
		return ret;

	list_for_each_entry(file, &ddev->filelist, lhead) {
		struct task_struct *task;
		struct panfrost_file_priv *pfile = file->driver_priv;
		struct pid *pid;

		/*
		 * Although we have a valid reference on file->pid, that does
		 * not guarantee that the task_struct who called get_pid() is
		 * still alive (e.g. get_pid(current) => fork() => exit()).
		 * Therefore, we need to protect this ->comm access using RCU.
		 */
		rcu_read_lock();
		pid = rcu_dereference(file->pid);
		task = pid_task(pid, PIDTYPE_TGID);
		seq_printf(m, "client_id %8llu pid %8d command %s:\n",
			   file->client_id, pid_nr(pid),
			   task ? task->comm : "<unknown>");
		rcu_read_unlock();

		ret = show(pfile, m);
		if (ret < 0)
			break;

		seq_puts(m, "\n");
	}

	mutex_unlock(&ddev->filelist_mutex);
	return ret;
}

static struct drm_info_list panfrost_sched_debugfs_list[] = {
	{ "sched_ctxs", show_each_file, 0, show_file_jm_ctxs },
};

/* rp4pro (RP4-19): job latency statistics */
static int panfrost_job_latency_show(struct seq_file *m, void *arg)
{
	struct drm_device *ddev = m->private;

	panfrost_job_stats_show(to_panfrost_device(ddev), m);
	return 0;
}

static ssize_t panfrost_job_latency_write(struct file *file,
					  const char __user *ubuf,
					  size_t len, loff_t *offp)
{
	struct seq_file *m = file->private_data;
	struct drm_device *ddev = m->private;
	bool on;
	int ret;

	ret = kstrtobool_from_user(ubuf, len, &on);
	if (ret)
		return ret;

	panfrost_job_stats_set(to_panfrost_device(ddev), on);
	return len;
}
DEFINE_SHOW_STORE_ATTRIBUTE(panfrost_job_latency);

void panfrost_sched_debugfs_init(struct drm_minor *minor)
{
	drm_debugfs_create_files(panfrost_sched_debugfs_list,
				 ARRAY_SIZE(panfrost_sched_debugfs_list),
				 minor->debugfs_root, minor);
	debugfs_create_file("job_latency", 0600, minor->debugfs_root,
			    minor->dev, &panfrost_job_latency_fops);
}
#endif
