// SPDX-License-Identifier: GPL-2.0
/*
 * Retroid Pocket 4 Pro bring-up (not for upstream): find the UFS write
 * guard's windows by GPT partition name on one LU.
 *
 * Reads the primary GPT (LBA 1) and the backup GPT (last LBA) through a
 * read callback and accepts the table only when both headers and both
 * entry arrays are valid and agree: signature, revision 1.0, header CRC,
 * my/alternate LBAs pointing at each other with the backup on the LU's last
 * block, the same disk GUID, usable range, entry count, entry size and
 * entry-array CRC, and byte-equal entry arrays.  Every wanted name must
 * appear exactly once (UTF-16LE, exact match); its range must lie inside the
 * LU, clear of both GPT copies, and overlap no other used entry.  Anything
 * else opens no window.  The caller locks the result once.
 */
#ifdef __KERNEL__
#include <linux/crc32.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#else
#include "rp4-gpt-host-shim.h"
#endif
#include "ufshcd-rp4pro-gpt.h"

#define GPT_SIG		"EFI PART"
#define GPT_REV_1_0	0x00010000
#define GPT_HDR_MIN	92
#define GPT_NAME_OFF	56
#define GPT_NAME_CHARS	36

struct rp4_gpt_hdr {
	u64 my, alt, first_usable, last_usable, entries_lba;
	u32 n, es, ecrc;
	u8 guid[16];
	u64 entries_blocks;
};

static u32 rp4_gpt_crc(u32 crc, const void *p, size_t len)
{
	return crc32_le(crc, p, len);
}

#define RP4_WHY(...) snprintf(why, whylen, __VA_ARGS__)

static bool rp4_gpt_has_sig(const u8 *b)
{
	return !memcmp(b, GPT_SIG, 8);
}

/* header at @lba (already read into @b) */
static enum rp4_gpt_result rp4_gpt_hdr(const struct rp4_gpt_io *io, const u8 *b,
				       u64 lba, bool primary, struct rp4_gpt_hdr *h,
				       char *why, size_t whylen)
{
	static const u8 zero4[4];
	const char *w = primary ? "primary" : "backup";
	u32 hsz, crc;
	u64 bytes;

	if (get_unaligned_le32(b + 8) != GPT_REV_1_0) {
		RP4_WHY("%s GPT revision 0x%08x", w, get_unaligned_le32(b + 8));
		return RP4_GPT_BAD;
	}
	hsz = get_unaligned_le32(b + 12);
	if (hsz < GPT_HDR_MIN || hsz > io->block_size) {
		RP4_WHY("%s GPT header size %u", w, hsz);
		return RP4_GPT_BAD;
	}
	crc = rp4_gpt_crc(~0U, b, 16);
	crc = rp4_gpt_crc(crc, zero4, 4);
	crc = rp4_gpt_crc(crc, b + 20, hsz - 20) ^ ~0U;
	if (crc != get_unaligned_le32(b + 16)) {
		RP4_WHY("%s GPT header CRC", w);
		return RP4_GPT_BAD;
	}
	h->my = get_unaligned_le64(b + 24);
	h->alt = get_unaligned_le64(b + 32);
	h->first_usable = get_unaligned_le64(b + 40);
	h->last_usable = get_unaligned_le64(b + 48);
	memcpy(h->guid, b + 56, 16);
	h->entries_lba = get_unaligned_le64(b + 72);
	h->n = get_unaligned_le32(b + 80);
	h->es = get_unaligned_le32(b + 84);
	h->ecrc = get_unaligned_le32(b + 88);

	if (h->my != lba) {
		RP4_WHY("%s GPT header says it is at LBA %llu, read at %llu", w,
			(unsigned long long)h->my, (unsigned long long)lba);
		return RP4_GPT_BAD;
	}
	if (h->first_usable > h->last_usable || h->last_usable >= io->nr_blocks) {
		RP4_WHY("%s GPT usable range %llu..%llu", w,
			(unsigned long long)h->first_usable,
			(unsigned long long)h->last_usable);
		return RP4_GPT_BAD;
	}
	if (!h->n || h->es < 128 || h->es % 8) {
		RP4_WHY("%s GPT %u entries of %u bytes", w, h->n, h->es);
		return RP4_GPT_BAD;
	}
	bytes = (u64)h->n * h->es;
	if (bytes > RP4_GPT_MAX_ENTRY_BYTES) {
		RP4_WHY("%s GPT entry array %llu bytes", w, (unsigned long long)bytes);
		return RP4_GPT_BAD;
	}
	h->entries_blocks = (bytes + io->block_size - 1) / io->block_size;
	/* primary array after its header; backup array before its header */
	if (primary ? (h->entries_lba < 2 ||
		       h->entries_lba + h->entries_blocks > io->nr_blocks - 1)
		    : (h->entries_lba < 2 ||
		       h->entries_lba + h->entries_blocks > lba)) {
		RP4_WHY("%s GPT entry array at LBA %llu (+%llu)", w,
			(unsigned long long)h->entries_lba,
			(unsigned long long)h->entries_blocks);
		return RP4_GPT_BAD;
	}
	return RP4_GPT_FOUND;
}

static enum rp4_gpt_result rp4_gpt_entries(const struct rp4_gpt_io *io,
					   const struct rp4_gpt_hdr *h, u8 **out,
					   const char *w, char *why, size_t whylen)
{
	u8 *e;
	int ret;

	e = kzalloc(h->entries_blocks * io->block_size, GFP_KERNEL);
	if (!e) {
		RP4_WHY("out of memory");
		return RP4_GPT_IO;
	}
	ret = io->read(io->ctx, h->entries_lba, h->entries_blocks, e);
	if (ret) {
		kfree(e);
		RP4_WHY("%s GPT entry array read error %d", w, ret);
		return RP4_GPT_IO;
	}
	if ((rp4_gpt_crc(~0U, e, (size_t)h->n * h->es) ^ ~0U) != h->ecrc) {
		kfree(e);
		RP4_WHY("%s GPT entry array CRC", w);
		return RP4_GPT_BAD;
	}
	*out = e;
	return RP4_GPT_FOUND;
}

static bool rp4_gpt_used(const u8 *ent)
{
	int i;

	for (i = 0; i < 16; i++)
		if (ent[i])
			return true;
	return false;
}

/* UTF-16LE name of @ent equals the ASCII @name exactly */
static bool rp4_gpt_name_is(const u8 *ent, u32 es, const char *name)
{
	u32 chars = (es - GPT_NAME_OFF) / 2, i;
	size_t len = strlen(name);

	if (chars > GPT_NAME_CHARS)
		chars = GPT_NAME_CHARS;
	if (!len || len > chars)
		return false;
	for (i = 0; i < len; i++)
		if (get_unaligned_le16(ent + GPT_NAME_OFF + 2 * i) != (u8)name[i])
			return false;
	return i == chars || !get_unaligned_le16(ent + GPT_NAME_OFF + 2 * i);
}

enum rp4_gpt_result rp4_gpt_find(const struct rp4_gpt_io *io,
				 const char *const names[RP4_GPT_MAX_NAMES],
				 struct rp4_gpt_win wins[RP4_GPT_MAX_NAMES],
				 char *why, size_t whylen)
{
	struct rp4_gpt_win found[RP4_GPT_MAX_NAMES] = {};
	struct rp4_gpt_hdr p, b;
	enum rp4_gpt_result r;
	u8 *blk, *pe = NULL, *be = NULL;
	int idx[RP4_GPT_MAX_NAMES], cnt[RP4_GPT_MAX_NAMES], wanted = 0, seen = 0;
	bool psig, bsig;
	u64 last;
	u32 i, j;
	int k, ret;

	RP4_WHY("ok");
	if (io->block_size < 512 || io->block_size > 65536 ||
	    (io->block_size & (io->block_size - 1)) || io->nr_blocks < 8) {
		RP4_WHY("LU of %llu blocks of %u bytes",
			(unsigned long long)io->nr_blocks, io->block_size);
		return RP4_GPT_BAD;
	}
	last = io->nr_blocks - 1;
	for (k = 0; k < RP4_GPT_MAX_NAMES; k++) {
		idx[k] = -1;
		cnt[k] = 0;
		if (names[k])
			wanted++;
	}
	if (!wanted) {
		RP4_WHY("no window wanted");
		return RP4_GPT_NO_NAMES;
	}

	blk = kzalloc(io->block_size, GFP_KERNEL);
	if (!blk) {
		RP4_WHY("out of memory");
		return RP4_GPT_IO;
	}

	/* both headers: a table with only one valid copy opens nothing */
	ret = io->read(io->ctx, 1, 1, blk);
	if (ret) {
		RP4_WHY("primary GPT header read error %d", ret);
		r = RP4_GPT_IO;
		goto out;
	}
	psig = rp4_gpt_has_sig(blk);
	if (psig) {
		r = rp4_gpt_hdr(io, blk, 1, true, &p, why, whylen);
		if (r)
			goto out;
	}
	ret = io->read(io->ctx, last, 1, blk);
	if (ret) {
		RP4_WHY("backup GPT header read error %d", ret);
		r = RP4_GPT_IO;
		goto out;
	}
	bsig = rp4_gpt_has_sig(blk);
	if (!psig && !bsig) {
		RP4_WHY("no GPT");
		r = RP4_GPT_NO_GPT;
		goto out;
	}
	if (!psig || !bsig) {
		RP4_WHY("%s GPT header missing", psig ? "backup" : "primary");
		r = RP4_GPT_BAD;
		goto out;
	}
	r = rp4_gpt_hdr(io, blk, last, false, &b, why, whylen);
	if (r)
		goto out;

	if (p.alt != last || b.alt != 1 || memcmp(p.guid, b.guid, 16) ||
	    p.first_usable != b.first_usable || p.last_usable != b.last_usable ||
	    p.n != b.n || p.es != b.es || p.ecrc != b.ecrc) {
		RP4_WHY("primary and backup GPT headers disagree");
		r = RP4_GPT_BAD;
		goto out;
	}
	r = rp4_gpt_entries(io, &p, &pe, "primary", why, whylen);
	if (r)
		goto out;
	r = rp4_gpt_entries(io, &b, &be, "backup", why, whylen);
	if (r)
		goto out;
	if (memcmp(pe, be, (size_t)p.n * p.es)) {
		RP4_WHY("primary and backup GPT entry arrays differ");
		r = RP4_GPT_BAD;
		goto out;
	}

	for (i = 0; i < p.n; i++) {
		const u8 *e = pe + (size_t)i * p.es;
		u64 f, l;

		if (!rp4_gpt_used(e))
			continue;
		f = get_unaligned_le64(e + 32);
		l = get_unaligned_le64(e + 40);
		if (f > l || l > last) {
			RP4_WHY("GPT entry %u range %llu..%llu", i + 1,
				(unsigned long long)f, (unsigned long long)l);
			r = RP4_GPT_BAD;
			goto out;
		}
		for (k = 0; k < RP4_GPT_MAX_NAMES; k++) {
			if (names[k] && rp4_gpt_name_is(e, p.es, names[k])) {
				cnt[k]++;
				idx[k] = i;
			}
		}
	}

	for (k = 0; k < RP4_GPT_MAX_NAMES; k++) {
		if (!names[k])
			continue;
		if (cnt[k] > 1) {
			RP4_WHY("%d GPT entries named %s", cnt[k], names[k]);
			r = RP4_GPT_BAD;
			goto out;
		}
		if (cnt[k])
			seen++;
	}
	if (!seen) {
		RP4_WHY("no GPT entry named %s%s%s", names[0] ? names[0] : "",
			names[0] && names[1] ? " or " : "", names[1] ? names[1] : "");
		r = RP4_GPT_NO_NAMES;
		goto out;
	}
	for (k = 0; k < RP4_GPT_MAX_NAMES; k++) {
		if (names[k] && !cnt[k]) {
			RP4_WHY("no GPT entry named %s", names[k]);
			r = RP4_GPT_BAD;
			goto out;
		}
	}

	/* each window: clear of both GPT copies and of every other entry */
	for (k = 0; k < RP4_GPT_MAX_NAMES; k++) {
		const u8 *e;
		u64 f, l;

		if (!names[k])
			continue;
		e = pe + (size_t)idx[k] * p.es;
		f = get_unaligned_le64(e + 32);
		l = get_unaligned_le64(e + 40);
		if (f < p.entries_lba + p.entries_blocks || l >= b.entries_lba) {
			RP4_WHY("%s %llu..%llu overlaps a GPT copy", names[k],
				(unsigned long long)f, (unsigned long long)l);
			r = RP4_GPT_BAD;
			goto out;
		}
		for (j = 0; j < p.n; j++) {
			const u8 *o = pe + (size_t)j * p.es;

			if (j == (u32)idx[k] || !rp4_gpt_used(o))
				continue;
			if (get_unaligned_le64(o + 32) <= l &&
			    f <= get_unaligned_le64(o + 40)) {
				RP4_WHY("%s %llu..%llu overlaps GPT entry %u",
					names[k], (unsigned long long)f,
					(unsigned long long)l, j + 1);
				r = RP4_GPT_BAD;
				goto out;
			}
		}
		found[k].first = f;
		found[k].last = l;
	}
	for (k = 0; k < RP4_GPT_MAX_NAMES; k++)
		wins[k] = found[k];
	RP4_WHY("ok");
	r = RP4_GPT_FOUND;
out:
	kfree(be);
	kfree(pe);
	kfree(blk);
	return r;
}
