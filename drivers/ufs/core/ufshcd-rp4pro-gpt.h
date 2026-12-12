/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Retroid Pocket 4 Pro bring-up (not for upstream): find the UFS write
 * guard's windows by GPT partition name.  Pure logic over a read callback,
 * so the same file builds in the kernel and in a host unit test.
 */
#ifndef _UFSHCD_RP4PRO_GPT_H
#define _UFSHCD_RP4PRO_GPT_H

#include <linux/types.h>

#define RP4_GPT_MAX_NAMES	2
#define RP4_GPT_MAX_ENTRY_BYTES	(64 * 1024)	/* stock: 128 x 128 = 16 KiB */

struct rp4_gpt_win {
	u64 first;	/* logical blocks of the LU, inclusive */
	u64 last;
};

struct rp4_gpt_io {
	/* read @count blocks at @lba into @buf; 0 or -errno */
	int (*read)(void *ctx, u64 lba, u32 count, void *buf);
	void *ctx;
	u32 block_size;		/* bytes per logical block (READ CAPACITY) */
	u64 nr_blocks;		/* logical blocks of the LU */
};

enum rp4_gpt_result {
	RP4_GPT_FOUND = 0,	/* every wanted name exactly once, GPT consistent */
	RP4_GPT_NO_GPT,		/* no "EFI PART" header at LBA 1 nor at the last LBA */
	RP4_GPT_NO_NAMES,	/* consistent GPT, none of the wanted names */
	RP4_GPT_BAD,		/* GPT inconsistent, a name missing/duplicated, overlap */
	RP4_GPT_IO,		/* a read failed */
};

/*
 * names[i] == NULL: window i not wanted.  On RP4_GPT_FOUND wins[i] holds
 * the partition's first/last LBA for every wanted name.  @why gets a short
 * reason (always NUL-terminated).
 */
enum rp4_gpt_result rp4_gpt_find(const struct rp4_gpt_io *io,
				 const char *const names[RP4_GPT_MAX_NAMES],
				 struct rp4_gpt_win wins[RP4_GPT_MAX_NAMES],
				 char *why, size_t whylen);

#endif
