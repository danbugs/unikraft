/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2026, Unikraft GmbH and The Unikraft Authors. */

/*
 * hostfs — a cache of what small reads fetched from the host.
 *
 * A read on a hostfs mount is a host call: a VM exit, the host's read, and
 * a copy of the bytes into the guest.  A program that reads a file in small
 * pieces, and the same ones again and again, pays that for each.  On a
 * read-only mount the host marked "cache", a small read instead has the
 * host send the whole aligned piece of the file it falls in
 * (HOSTFS_CACHE_PIECE), the piece is kept, and the reads that fall in it
 * afterwards are copies made here.  Nothing of the hypervisor is
 * involved: the pieces are the guest's own memory.
 *
 * What is kept is named by the file's identity, which the host gives with
 * what it says of a path (its device and inode numbers): a file is one in
 * the cache under each of its names, be they hard links, paths through a
 * symbolic link, or the same directory mounted twice.  A node knows which
 * file its path named when the host was last asked (hf_stamp), and reads
 * what the cache holds of that file.  Not by vnode: a vnode lasts only as
 * long as something holds its file open, and a program that opens, reads
 * and closes a file again and again is served too.
 *
 * The numbers alone do not make a file: a host gives those of a file that
 * was removed to the next one made.  So a node reads what is held of a
 * file only once it has vouched for it (hf_serial): the host said of the
 * node's path the very size and times the pieces were read under (or it
 * made the entry under what the host said).  A node that cannot (the entry
 * is of a file with other times) asks the host about its path again, and
 * what is held is dropped if they still differ.
 *
 * A piece holds the file's bytes from its start up to its len, and is
 * short of HOSTFS_CACHE_PIECE only where the file ended when it was read.
 * Nothing is ever answered from past a piece's len: where the file ends is
 * always the host's to say, so a file that something appended to reads
 * right, and what the host then has is added to the piece.
 *
 * Keeping it right:
 *
 *   nothing is written through a cached mount: it is read-only (the host
 *   refuses the writes, and a mount that is not read-only is not cached,
 *   whatever its options say).  So the cache is never told of a change,
 *   and has none to apply: whatever changes a file it holds (the host,
 *   another program there, or this guest through another, writable mount
 *   of the same directory) is a change made elsewhere, found out by asking
 *   the host;
 *
 *   every byte held of a file came from that file as the host says it was
 *   when the entry was made.  The host's calls name a path, which may have
 *   come to name another file since the node last asked, so the host says
 *   with every piece which file it read, and its size and times
 *   ("fs_read_cache"): a piece read of another file is not kept
 *   (HOSTFS_FETCH_OTHER), and one read of the file with another size or
 *   other times has all that is held of the file dropped
 *   (HOSTFS_FETCH_CHANGED).  So the pieces held of a file are all of one
 *   state of it;
 *
 *   a size and times that are the same must mean a file that is the same.
 *   That is the host's to see to: it says nothing of a file (a note of
 *   zeros, taken here as another file's) whose times are so recent that a
 *   change made now could leave them as they are, or that changed while
 *   it was read.  Such a file is not cached until it has been left alone
 *   for a moment;
 *
 *   a change is seen whenever the host is asked about the file: when it
 *   is looked up or opened (hostfs_cache_check()), and when a piece of it
 *   is fetched.  Until then reads of the pieces held return what the file
 *   had: a descriptor held open goes on reading what is held, even of a
 *   file removed or replaced since.  A read of a part that is not held
 *   is answered by the host with what the path names now.
 *
 * Fetching a piece costs about two reads of the host, and memory that
 * the guest never used costs several microseconds a page the first time it
 * is touched, which is more than the read.  So a piece takes only the
 * pages its data covers; and a piece that reads of more than
 * HOSTFS_CACHE_KEEP_MAX ask for is, the first time, read into the one
 * piece kept for that (hostfs_ahead), whose pages are used over and over:
 * the reads that follow are served from it, and nothing more is kept of a
 * file read once.  The second time such a piece is asked for
 * (hostfs_seen[]) it is kept as any other.
 *
 * A piece has to save some reads of the host.  It does for a file read
 * front to back (the reads that follow fall
 * in the piece) and for one read again and again.  It does not for reads
 * scattered over more than the cache can hold, where each piece is dropped
 * for the next before it is read again: the cache notices that the pieces
 * it drops were not read enough (hostfs_cache_admit()), and for a while
 * leaves reads that do not follow the one before to the host.
 *
 * Only mounts whose host answers at once are cached (hostfs_mnt.immediate).
 * Nothing here yields, so on a single cooperative vCPU every function runs
 * whole, with no lock; a call that parked its thread would have to keep a
 * piece from the others meanwhile.  Two things do come in between, both
 * from a fault taken here (copying to a program's buffer, taking memory),
 * and both find the cache busy (hostfs_cache_busy): a read of another file
 * to fill the page faulted on, which the host then serves, and the frame
 * allocator asking for memory back (hostfs_cache_reclaim()), which gets
 * none.
 *
 * Everything the cache has is in an area of its own, the pieces' bytes and
 * the notes kept of pieces and files alike, and nothing on the heap: all
 * of it can be given back from inside the frame allocator, where the heap
 * cannot be used, and none of it is left behind in a snapshot.  Without
 * such areas (CONFIG_LIBUKVMEM) nothing is cached.
 *
 * hostfs_cache_reset() runs at a boundary, no thread being inside a
 * function here: before the host takes a snapshot, and as a guest resumes
 * from one.
 */

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <uk/alloc.h>
#include <uk/essentials.h>
#include <uk/list.h>
#include <uk/print.h>
#include <uk/arch/limits.h>
#if CONFIG_LIBUKVMEM
#include <uk/falloc.h>
#include <uk/vmem.h>
#endif /* CONFIG_LIBUKVMEM */
#include <vfscore/uio.h>
#include <vfscore/vnode.h>

#include <hyperlight/hcall.h>

#include "hostfs.h"

#define HOSTFS_CACHE_PIECE_PAGES (HOSTFS_CACHE_PIECE >> __PAGE_SHIFT)
#define HOSTFS_CACHE_BUDGET_PAGES (HOSTFS_CACHE_BUDGET >> __PAGE_SHIFT)

/* The most pieces held.  Many more than the budget has room for whole:
 * a piece of a small file takes a page or two of it.
 */
#define HOSTFS_CACHE_PIECES	8192

/* A file some piece is held of. */
struct hostfs_cfile {
	struct uk_hlist_node link;	/* in hostfs_cfiles[] */
	struct uk_list_head pieces;
	/* Which file, and what the host said of it before its pieces were
	 * read.
	 */
	struct hostfs_stamp stamp;
	/* This entry and no other, ever: what a node that vouched for the
	 * file keeps (hostfs_node.hf_serial).
	 */
	__u64 serial;
};

struct hostfs_piece {
	struct uk_hlist_node link;	/* in hostfs_pieces[] */
	struct uk_list_head lru;	/* in hostfs_lru, latest used first */
	struct uk_list_head of_file;	/* in its file's pieces */
	struct hostfs_cfile *file;
	__u64 idx;			/* the piece's offset, in pieces */
	__u32 len;			/* bytes held, from the piece's start */
	unsigned int born;		/* hostfs_cache_window when fetched */
	__u16 slot;			/* where its bytes are: hostfs_data */
	__u16 mapped;			/* pages of the slot that have memory */
};

#define HOSTFS_CFILE_BUCKETS	1024
#define HOSTFS_PIECE_BUCKETS	4096

static struct uk_hlist_head hostfs_cfiles[HOSTFS_CFILE_BUCKETS];
static struct uk_hlist_head hostfs_pieces[HOSTFS_PIECE_BUCKETS];
static UK_LIST_HEAD(hostfs_lru);
static __sz hostfs_ncfiles;
static __sz hostfs_npages;	/* that the pieces' bytes have */
static __u64 hostfs_serial;

/* A piece taken for a read that found nothing to put in it (a read at the
 * file's end), kept for the next.
 */
static struct hostfs_piece *hostfs_spare;

/* The piece that read ahead for the last read of what was never asked for
 * before: taken again, pages and all, by the next such read.
 */
static struct hostfs_piece *hostfs_ahead;

/* What was asked for once, by reads of more than HOSTFS_CACHE_KEEP_MAX: a
 * mark for the piece, in the place its file and offset hash to.  Only a
 * hint: a piece that takes the mark of another is read ahead once more.
 */
#define HOSTFS_CACHE_KEEP_MAX	(4UL << 10)
#define HOSTFS_SEEN		8192

static __u32 hostfs_seen[HOSTFS_SEEN];
static int hostfs_seen_any;

/* Bumped when a path may have come to name another file than a node took
 * it for: see hostfs_node.hf_gen.
 */
unsigned int hostfs_cache_gen;

/* A function here is running: see the top of the file. */
int hostfs_cache_busy;

/* Whether fetching pieces for reads that do not follow one another pays,
 * once a piece has to be dropped for each one fetched.  Time is counted in
 * windows of HOSTFS_CACHE_WINDOW pieces dropped.  A piece costs about two
 * reads of the host to fetch, so over a window the reads served from the
 * pieces fetched lately (in it or the one before: what was dropped made
 * room for those) must be at least HOSTFS_CACHE_PAYS times the pieces
 * dropped.  When they are not (reads scattered over more than the cache
 * holds), the next HOSTFS_CACHE_BYPASS such reads that miss go to the
 * host, and what is cached stays; then the cache tries again, at a cost
 * of a few percent.
 */
#define HOSTFS_CACHE_WINDOW	256
#define HOSTFS_CACHE_PAYS	2
#define HOSTFS_CACHE_BYPASS	8192

static unsigned int hostfs_cache_window;
static unsigned int hostfs_cache_hits;
static unsigned int hostfs_cache_drops;
static unsigned int hostfs_cache_bypass;

static int hostfs_cache_admit(void)
{
	if (!hostfs_cache_bypass)
		return 1;
	hostfs_cache_bypass--;
	return 0;
}

static void hostfs_cache_dropped(void)
{
	if (++hostfs_cache_drops < HOSTFS_CACHE_WINDOW)
		return;
	if (hostfs_cache_hits < HOSTFS_CACHE_PAYS * HOSTFS_CACHE_WINDOW)
		hostfs_cache_bypass = HOSTFS_CACHE_BYPASS;
	hostfs_cache_hits = 0;
	hostfs_cache_drops = 0;
	hostfs_cache_window++;
}

/* Whether the piece was asked for before; it is now.  The pieces of a
 * file have places that follow one another, so that those of a file read
 * front to back do not take each other's.
 */
static int hostfs_cache_seen(const struct hostfs_stamp *st, __u64 idx)
{
	__u64 h = (st->ino ^ (st->dev << 32 | st->dev >> 32)) *
		  0x9E3779B97F4A7C15ULL;
	__u32 *at = &hostfs_seen[((h >> 40) + idx) % HOSTFS_SEEN];
	__u32 mark = ((__u32)h ^ (__u32)(idx * 0x9E3779B1U)) | 1;

	if (*at == mark)
		return 1;
	*at = mark;
	hostfs_seen_any = 1;
	return 0;
}

#if CONFIG_LIBUKVMEM
/* The area: the pieces' bytes, a slot of HOSTFS_CACHE_PIECE for each piece
 * there can be, of which a piece has only the pages its data covers; and
 * what is noted of pieces and files (hostfs_pool).  On the heap, the bytes
 * would leave frames behind in a snapshot taken after the cache was
 * dropped (the allocator keeps notes in the blocks freed to it), and the
 * notes could not be freed from where memory is asked back.
 *
 * The area starts and ends on a boundary of what one page table of the
 * last level maps, so that the tables mapping it map nothing else: frames
 * are given back from inside the paging code of another area
 * (hostfs_cache_reclaim()), which must not find a table it is working on
 * freed for being empty.  The tables above those are shared with whatever
 * is mapped nearby, and are freed too once empty; that code may be about
 * to put a table of its own in one.  So a page at each end of the area is
 * mapped for good (hostfs_cache_init()): the area is smaller than what a
 * table of the level above maps, so each such table it reaches has one of
 * the two, and is never empty.
 */
#define HOSTFS_CACHE_ALIGN UK_PAGING_PAGE_Lx_SIZE(UK_PAGING_PAGE_LEVEL + 1)
#define HOSTFS_DATA_SIZE ((__sz)HOSTFS_CACHE_PIECES * HOSTFS_CACHE_PIECE)

/* The notes of pieces, and of files: entries of one size, in pages that
 * have memory only while an entry in them is used.
 */
#define HOSTFS_POOL_PAGES	512
#define HOSTFS_POOL_SIZE \
	ALIGN_UP((__sz)HOSTFS_POOL_PAGES * __PAGE_SIZE, HOSTFS_CACHE_ALIGN)

struct hostfs_pool {
	__vaddr_t base;
	unsigned int size;		/* of an entry */
	unsigned int per_page;
	unsigned int nfree;
	__u16 free[HOSTFS_CACHE_PIECES];	/* entries not in use */
	__u8 used[HOSTFS_POOL_PAGES];	/* entries in use, by page */
	__u8 mapped[HOSTFS_POOL_PAGES];	/* whether the page has memory */
};

/* A page holds at most 255 entries, and all entries fit in the pages. */
UK_CTASSERT(sizeof(struct hostfs_piece) >= 17 &&
	    sizeof(struct hostfs_cfile) >= 17);
UK_CTASSERT(__PAGE_SIZE / sizeof(struct hostfs_piece) >=
	    HOSTFS_CACHE_PIECES / HOSTFS_POOL_PAGES);
UK_CTASSERT(__PAGE_SIZE / sizeof(struct hostfs_cfile) >=
	    HOSTFS_CACHE_PIECES / HOSTFS_POOL_PAGES);

static __vaddr_t hostfs_data;	/* 0: there is no cache */
static struct hostfs_pool hostfs_piece_pool;
static struct hostfs_pool hostfs_cfile_pool;

/* Give @pages at @va memory now, and not at the first write to each: a
 * fault there that finds no frame cannot be answered with "read from the
 * host".
 */
static int hostfs_pages_map(__vaddr_t va, unsigned int pages)
{
	struct uk_vas *vas = uk_vas_get_active();
	__sz len = (__sz)pages << __PAGE_SHIFT;

	/* The heap's count of what is left is of frames, these included. */
	if (uk_alloc_pavailmem(uk_alloc_get_default()) < (long)pages)
		return -1;
	if (uk_vma_advise(vas, va, len, UK_VMA_ADV_WILLNEED, 0)) {
		uk_vma_advise(vas, va, len, UK_VMA_ADV_DONTNEED, 0);
		return -1;
	}
	return 0;
}

static void hostfs_pages_unmap(__vaddr_t va, unsigned int pages)
{
	uk_vma_advise(uk_vas_get_active(), va, (__sz)pages << __PAGE_SHIFT,
		      UK_VMA_ADV_DONTNEED, 0);
}

static void hostfs_pool_init(struct hostfs_pool *pl, __vaddr_t base,
			     unsigned int size)
{
	pl->base = base;
	pl->size = size;
	pl->per_page = __PAGE_SIZE / size;
	/* The lowest first, so that few pages are used. */
	for (unsigned int i = 0; i < HOSTFS_CACHE_PIECES; i++)
		pl->free[i] = HOSTFS_CACHE_PIECES - 1 - i;
	pl->nfree = HOSTFS_CACHE_PIECES;
}

static void *hostfs_pool_get(struct hostfs_pool *pl, unsigned int *idx)
{
	unsigned int i, page;

	if (!pl->nfree)
		return NULL;
	i = pl->free[pl->nfree - 1];
	page = i / pl->per_page;
	if (!pl->mapped[page]) {
		if (hostfs_pages_map(pl->base + (__vaddr_t)page * __PAGE_SIZE,
				     1))
			return NULL;
		pl->mapped[page] = 1;
	}
	pl->nfree--;
	pl->used[page]++;
	if (idx)
		*idx = i;
	return (void *)(pl->base + (__vaddr_t)page * __PAGE_SIZE +
			(i % pl->per_page) * pl->size);
}

static void hostfs_pool_put(struct hostfs_pool *pl, void *entry)
{
	__sz off = (__vaddr_t)entry - pl->base;
	unsigned int page = off >> __PAGE_SHIFT;

	pl->used[page]--;
	pl->free[pl->nfree++] = page * pl->per_page +
				(off & (__PAGE_SIZE - 1)) / pl->size;
}

/* Give back the pages no entry is used in; how many. */
static unsigned long hostfs_pool_trim(struct hostfs_pool *pl)
{
	unsigned long got = 0;

	for (unsigned int page = 0; page < HOSTFS_POOL_PAGES; page++) {
		if (!pl->mapped[page] || pl->used[page])
			continue;
		hostfs_pages_unmap(pl->base + (__vaddr_t)page * __PAGE_SIZE, 1);
		pl->mapped[page] = 0;
		got++;
	}
	return got;
}

static __u8 *hostfs_piece_data(const struct hostfs_piece *p)
{
	return (__u8 *)(hostfs_data + (__vaddr_t)p->slot * HOSTFS_CACHE_PIECE);
}

/* Have the piece's first @pages pages, and no others, hold memory. */
static int hostfs_piece_size(struct hostfs_piece *p, unsigned int pages)
{
	__vaddr_t va = (__vaddr_t)hostfs_piece_data(p);

	if (pages > p->mapped) {
		if (hostfs_pages_map(va + (__vaddr_t)p->mapped * __PAGE_SIZE,
				     pages - p->mapped))
			return -1;
	} else if (pages < p->mapped) {
		hostfs_pages_unmap(va + (__vaddr_t)pages * __PAGE_SIZE,
				   p->mapped - pages);
	}
	hostfs_npages += pages;
	hostfs_npages -= p->mapped;
	p->mapped = pages;
	return 0;
}

/* A piece in no file, with no memory for its bytes yet. */
static struct hostfs_piece *hostfs_piece_new(void)
{
	unsigned int slot;
	struct hostfs_piece *p;

	if (!hostfs_data)
		return NULL;
	p = hostfs_pool_get(&hostfs_piece_pool, &slot);
	if (!p)
		return NULL;
	p->file = NULL;
	p->slot = slot;
	p->mapped = 0;
	return p;
}

/* Free a piece that is in no file. */
static void hostfs_piece_free(struct hostfs_piece *p)
{
	hostfs_piece_size(p, 0);
	hostfs_pool_put(&hostfs_piece_pool, p);
}
#else /* !CONFIG_LIBUKVMEM */
static int hostfs_piece_size(struct hostfs_piece *p __unused,
			     unsigned int pages __unused)
{
	return -1;
}

static __u8 *hostfs_piece_data(const struct hostfs_piece *p __unused)
{
	return NULL;
}

static struct hostfs_piece *hostfs_piece_new(void)
{
	return NULL;
}

static void hostfs_piece_free(struct hostfs_piece *p __unused)
{
}
#endif /* !CONFIG_LIBUKVMEM */

static struct uk_hlist_head *hostfs_cfile_bucket(__u64 dev, __u64 ino)
{
	__u64 h = (ino ^ (dev << 32 | dev >> 32)) * 0x9E3779B97F4A7C15ULL;

	return &hostfs_cfiles[(h >> 32) % HOSTFS_CFILE_BUCKETS];
}

static struct uk_hlist_head *hostfs_piece_bucket(const struct hostfs_cfile *cf,
						 __u64 idx)
{
	__u64 h = ((__uptr)cf >> 5) ^ (idx * 0x9E3779B97F4A7C15ULL >> 32);

	return &hostfs_pieces[h % HOSTFS_PIECE_BUCKETS];
}

static struct hostfs_cfile *hostfs_cfile_find(__u64 dev, __u64 ino)
{
	struct hostfs_cfile *cf;

	if (!hostfs_ncfiles)
		return NULL;
	uk_hlist_for_each_entry(cf, hostfs_cfile_bucket(dev, ino), link) {
		if (cf->stamp.dev == dev && cf->stamp.ino == ino)
			return cf;
	}
	return NULL;
}

/* Whether the host said the same of a file both times: it is one file,
 * and nothing changed it between.
 */
static int hostfs_stamp_same(const struct hostfs_stamp *a,
			     const struct hostfs_stamp *b)
{
	return a->dev == b->dev && a->ino == b->ino && a->size == b->size &&
	       a->mtime.tv_sec == b->mtime.tv_sec &&
	       a->mtime.tv_nsec == b->mtime.tv_nsec &&
	       a->ctime.tv_sec == b->ctime.tv_sec &&
	       a->ctime.tv_nsec == b->ctime.tv_nsec;
}

/* What is held of the file np's path named when the host was last asked,
 * if np can vouch for it.  *doubt is set when something is held under the
 * file's numbers that np cannot vouch for: the host must be asked.
 */
static struct hostfs_cfile *hostfs_cfile_of(struct hostfs_node *np, int *doubt)
{
	const struct hostfs_stamp *st = &np->hf_stamp;
	struct hostfs_cfile *cf;

	cf = st->ident ? hostfs_cfile_find(st->dev, st->ino) : NULL;
	if (!cf || cf->serial == np->hf_serial)
		return cf;
	if (hostfs_stamp_same(&cf->stamp, st)) {
		np->hf_serial = cf->serial;
		return cf;
	}
	if (doubt)
		*doubt = 1;
	return NULL;
}

/* An entry for the file np's path named, which np vouches for. */
static struct hostfs_cfile *hostfs_cfile_new(struct hostfs_node *np)
{
#if CONFIG_LIBUKVMEM
	const struct hostfs_stamp *st = &np->hf_stamp;
	struct hostfs_cfile *cf = hostfs_pool_get(&hostfs_cfile_pool, NULL);

	if (!cf)
		return NULL;
	UK_INIT_LIST_HEAD(&cf->pieces);
	cf->stamp = *st;
	cf->serial = ++hostfs_serial;
	np->hf_serial = cf->serial;
	uk_hlist_add_head(&cf->link, hostfs_cfile_bucket(st->dev, st->ino));
	hostfs_ncfiles++;
	return cf;
#else /* !CONFIG_LIBUKVMEM */
	(void)np;
	return NULL;
#endif /* !CONFIG_LIBUKVMEM */
}

/* Take the piece out of its file, which stays even if it was the last. */
static void hostfs_piece_unlink(struct hostfs_piece *p)
{
	uk_hlist_del(&p->link);
	uk_list_del(&p->lru);
	uk_list_del(&p->of_file);
	p->file = NULL;
	if (p == hostfs_ahead)
		hostfs_ahead = NULL;
}

static void hostfs_piece_link(struct hostfs_piece *p, struct hostfs_cfile *cf,
			      __u64 idx)
{
	p->file = cf;
	p->idx = idx;
	p->len = 0;
	p->born = hostfs_cache_window;
	uk_hlist_add_head(&p->link, hostfs_piece_bucket(cf, idx));
	uk_list_add(&p->lru, &hostfs_lru);
	uk_list_add(&p->of_file, &cf->pieces);
}

/* Forget the file if no piece of it is left. */
static void hostfs_cfile_reap(struct hostfs_cfile *cf)
{
	if (!uk_list_empty(&cf->pieces))
		return;
	uk_hlist_del(&cf->link);
	hostfs_ncfiles--;
#if CONFIG_LIBUKVMEM
	hostfs_pool_put(&hostfs_cfile_pool, cf);
#endif /* CONFIG_LIBUKVMEM */
}

/* The piece used longest ago, out of its file. */
static struct hostfs_piece *hostfs_piece_evict(void)
{
	struct hostfs_piece *p = uk_list_last_entry(&hostfs_lru,
						    struct hostfs_piece, lru);
	struct hostfs_cfile *cf = p->file;

	hostfs_piece_unlink(p);
	hostfs_cfile_reap(cf);
	return p;
}

#if CONFIG_LIBUKVMEM
/* The frame allocator is short of @frames: give it the memory of the
 * pieces used longest ago, a good many at once so as not to be asked for
 * every page, and all that was noted of them.  The memory of the guest's
 * programs comes before what the cache keeps for them, which the host
 * still has.
 *
 * Called from wherever memory is taken: inside a fault, the heap, the
 * paging code.  So the heap is not used here, and nothing is done at all
 * while a function of the cache runs, which is using the pieces.
 */
#define HOSTFS_CACHE_RECLAIM_MIN	((1UL << 20) >> __PAGE_SHIFT)

static unsigned long hostfs_cache_reclaim(struct uk_falloc *fa __unused,
					  unsigned long frames)
{
	unsigned long got = 0;
	struct hostfs_piece *p;

	if (hostfs_cache_busy)
		return 0;
	frames = MAX(frames, HOSTFS_CACHE_RECLAIM_MIN);
	if (hostfs_spare) {
		got += hostfs_spare->mapped;
		hostfs_piece_free(hostfs_spare);
		hostfs_spare = NULL;
	}
	while (got < frames && !uk_list_empty(&hostfs_lru)) {
		p = hostfs_piece_evict();
		got += p->mapped;
		hostfs_piece_free(p);
	}
	got += hostfs_pool_trim(&hostfs_piece_pool);
	got += hostfs_pool_trim(&hostfs_cfile_pool);
	return got;
}

/* The area is made when a mount is, and not by the first read that wants a
 * piece: that read may be filling a page of a file the program mapped, and
 * the address space cannot be given a new area from inside a fault on it.
 */
void hostfs_cache_init(void)
{
	/* A page that stays, the slots, the notes, a page that stays. */
	const __sz size = HOSTFS_CACHE_ALIGN + HOSTFS_DATA_SIZE +
			  2 * HOSTFS_POOL_SIZE + HOSTFS_CACHE_ALIGN;
	struct uk_vas *vas = uk_vas_get_active();
	__vaddr_t va = UK_PAGING_VADDR_ANY;
	__vaddr_t base, last;

	/* See HOSTFS_CACHE_ALIGN: two pages keep the tables above. */
	UK_CTASSERT(HOSTFS_CACHE_ALIGN + HOSTFS_DATA_SIZE +
		    2 * HOSTFS_POOL_SIZE + HOSTFS_CACHE_ALIGN <=
		    UK_PAGING_PAGE_Lx_SIZE(UK_PAGING_PAGE_LEVEL + 2));

	if (hostfs_data)
		return;
	if (uk_vma_map_anon(vas, &va, size + HOSTFS_CACHE_ALIGN,
			    UK_PAGING_PAGE_ATTR_PROT_RW,
			    UK_VMA_MAP_UNINITIALIZED | UK_VMA_MAP_SIZE_4KB,
			    "hostfs")) {
		uk_pr_warn("hostfs: no room for the read cache\n");
		return;
	}
	base = ALIGN_UP(va, HOSTFS_CACHE_ALIGN);
	last = base + size - HOSTFS_CACHE_ALIGN;
	if (hostfs_pages_map(base, 1) || hostfs_pages_map(last, 1)) {
		uk_pr_warn("hostfs: no memory for the read cache\n");
		return;
	}
	/* Whatever the frames held must not end up in a snapshot. */
	memset((void *)base, 0, __PAGE_SIZE);
	memset((void *)last, 0, __PAGE_SIZE);

	hostfs_pool_init(&hostfs_piece_pool,
			 base + HOSTFS_CACHE_ALIGN + HOSTFS_DATA_SIZE,
			 sizeof(struct hostfs_piece));
	hostfs_pool_init(&hostfs_cfile_pool,
			 hostfs_piece_pool.base + HOSTFS_POOL_SIZE,
			 sizeof(struct hostfs_cfile));
	hostfs_data = base + HOSTFS_CACHE_ALIGN;
	/* Who gives memory back is said by hostfs_cache_enter(). */
}
#else /* !CONFIG_LIBUKVMEM */
void hostfs_cache_init(void)
{
}
#endif /* !CONFIG_LIBUKVMEM */

/* Every function of the cache that others call runs between these two. */
static void hostfs_cache_enter(void)
{
	hostfs_cache_busy = 1;
#if CONFIG_LIBUKVMEM
	/* The platform makes a new frame allocator when a guest resumes from
	 * a snapshot, which knows of no one to ask for memory back.  So the
	 * cache says so again before anything it does: it holds nothing that
	 * it did not take since.
	 */
	if (hostfs_data)
		uk_vas_get_active()->pt->fa->reclaim = hostfs_cache_reclaim;
#endif /* CONFIG_LIBUKVMEM */
}

static void hostfs_cache_leave(void)
{
	hostfs_cache_busy = 0;
}

static void hostfs_cfile_drop(struct hostfs_cfile *cf)
{
	struct hostfs_piece *p, *next;

	uk_list_for_each_entry_safe(p, next, &cf->pieces, of_file) {
		hostfs_piece_unlink(p);
		hostfs_piece_free(p);
	}
	hostfs_cfile_reap(cf);
}

/* How many pages the pieces may have now: the budget, and no more than
 * the cache's share of the memory that it and nothing else has.
 */
static __sz hostfs_cache_limit(void)
{
	long avail = uk_alloc_pavailmem(uk_alloc_get_default());
	__sz pages = (hostfs_npages + (avail > 0 ? (__sz)avail : 0)) /
		     HOSTFS_CACHE_SHARE;

	return MIN(pages, HOSTFS_CACHE_BUDGET_PAGES);
}

/* A piece to read into, in no file yet, with memory for @pages pages: a
 * new one while there is room, else one used longest ago.  NULL when there
 * is no memory for any; the read is then the host's, as on a mount that is
 * not cached.  May forget files, the caller's included.
 */
static struct hostfs_piece *hostfs_piece_get(unsigned int pages)
{
	struct hostfs_piece *p = hostfs_spare;
	const __sz limit = hostfs_cache_limit();

	hostfs_spare = NULL;
	/* Room is made by the pieces used longest ago, the last of which
	 * is the one handed out: its pages have been used, and using them
	 * again costs less than taking new ones.
	 */
	while (hostfs_npages - (p ? p->mapped : 0) + pages > limit &&
	       !uk_list_empty(&hostfs_lru)) {
		if (p)
			hostfs_piece_free(p);
		p = hostfs_piece_evict();
		hostfs_cache_dropped();
	}
	if (!p)
		p = hostfs_piece_new();
	if (!p && !uk_list_empty(&hostfs_lru))
		p = hostfs_piece_evict();
	if (!p)
		return NULL;
	if (hostfs_npages - p->mapped + pages > limit ||
	    hostfs_piece_size(p, pages)) {
		hostfs_piece_free(p);
		return NULL;
	}
	return p;
}

/* Give back a piece that is in no file. */
static void hostfs_piece_put(struct hostfs_piece *p)
{
	if (hostfs_spare)
		hostfs_piece_free(p);
	else
		hostfs_spare = p;
}

/* A piece to read ahead into: the one that did last, out of its file. */
static struct hostfs_piece *hostfs_piece_ahead(unsigned int pages)
{
	struct hostfs_piece *p = hostfs_ahead;
	struct hostfs_cfile *cf;

	if (!p)
		return hostfs_piece_get(pages);
	cf = p->file;
	hostfs_piece_unlink(p);
	hostfs_cfile_reap(cf);
	if (p->mapped < pages && hostfs_piece_size(p, pages)) {
		hostfs_piece_free(p);
		return NULL;
	}
	return p;
}

static struct hostfs_piece *hostfs_piece_find(const struct hostfs_cfile *cf,
					      __u64 idx)
{
	struct hostfs_piece *p;

	uk_hlist_for_each_entry(p, hostfs_piece_bucket(cf, idx), link) {
		if (p->file == cf && p->idx == idx)
			return p;
	}
	return NULL;
}

/* The pages a piece needs for the bytes from its start to @end. */
static unsigned int hostfs_pages_to(__u64 end)
{
	return (MIN(end, HOSTFS_CACHE_PIECE) + __PAGE_SIZE - 1) >> __PAGE_SHIFT;
}

/* The pages the piece at @idx needs, of a file of @size bytes. */
static unsigned int hostfs_pages_of(__u64 size, __u64 idx)
{
	__u64 start = idx << HOSTFS_CACHE_PIECE_SHIFT;

	return size > start ? hostfs_pages_to(size - start) : 1;
}

/* hostfs_piece_fetch(): the path names another file than the node's; and
 * the file is not as it was when its pieces were read.
 */
#define HOSTFS_FETCH_OTHER	(-1)
#define HOSTFS_FETCH_CHANGED	(-2)

/* Read what the host has of the piece past what is held.  0, with *eof set
 * when the file ends inside the piece, or an errno, the piece holding what
 * was read before the error; or, the piece left as it was,
 * HOSTFS_FETCH_OTHER when the host read another file than the piece is of,
 * and HOSTFS_FETCH_CHANGED when it read that file with another size or
 * other times than its pieces were read under: every byte held of a file
 * is of the file as the host had it then.
 */
static int hostfs_piece_fetch(const struct hostfs_node *np,
			      struct hostfs_piece *p, int *eof)
{
	const struct hostfs_stamp *of = &p->file->stamp;
	const __u64 start = p->idx << HOSTFS_CACHE_PIECE_SHIFT;
	/* How long the file is, as far as is known: the piece takes memory
	 * for no more than that.
	 */
	__u64 size = np->hf_stamp.size;
	struct hl_param param[4];
	int rc = 0;

	param[0].type = HL_PV_HLINT;
	param[0].i32_val = np->hf_mount_idx;
	param[1].type = HL_PV_HLSTRING;
	param[1].str.ptr = np->hf_path;
	param[1].str.len = strlen(np->hf_path);
	param[2].type = HL_PV_HLULONG;
	param[3].type = HL_PV_HLULONG;

	/* As any call answered at once: see hostfs_call_int(). */
	hl_hcall_yield_at_exit();
	while (p->len < HOSTFS_CACHE_PIECE) {
		__sz room = ((__sz)p->mapped << __PAGE_SHIFT) - p->len;
		__u8 head[HOSTFS_CACHE_READ_HEAD];
		struct hostfs_stamp read;
		__s32 status;
		__sz want, got;

		if (!room) {
			/* The file is longer than was thought. */
			unsigned int pages = MAX(hostfs_pages_of(size, p->idx),
						 p->mapped + 1U);

			if (hostfs_piece_size(p, pages)) {
				rc = ENOMEM;
				break;
			}
			room = ((__sz)p->mapped << __PAGE_SHIFT) - p->len;
		}
		want = MIN(room, hostfs_io.chunk);
		param[2].u64_val = start + p->len;
		param[3].u64_val = want;
		/* Straight into the piece: the status and what the host says
		 * of the file ahead of the data are taken apart from it.
		 * What a call leaves past the piece's len is not held.
		 */
		if (hl_hcall_vecbytes_split("fs_read_cache", param, 4,
					    head, sizeof(head),
					    hostfs_piece_data(p) + p->len,
					    want, &got) < 0) {
			rc = EIO;
			break;
		}
		status = (__s32)(head[0] | (head[1] << 8) | (head[2] << 16) |
				 ((__u32)head[3] << 24));
		if (status < 0) {
			rc = -status;
			break;
		}
		hostfs_note_get(head + HOSTFS_STATUS_LEN, &read);
		if (!read.ident || read.dev != of->dev || read.ino != of->ino) {
			rc = HOSTFS_FETCH_OTHER;
			break;
		}
		if (!hostfs_stamp_same(of, &read)) {
			rc = HOSTFS_FETCH_CHANGED;
			break;
		}
		size = read.size;
		p->len += got;
		/* The host has no more: it gave less than asked for, or
		 * said the file ends here.
		 */
		if (got < want || start + p->len >= size) {
			*eof = 1;
			break;
		}
	}
	/* Pages taken for more than the file had. */
	if (p->mapped > hostfs_pages_to(p->len))
		hostfs_piece_size(p, hostfs_pages_to(p->len));
	return rc;
}

/* Copy @n bytes into uio's buffers, which have room for them. */
static void hostfs_uio_put(struct uio *uio, const __u8 *src, __sz n)
{
	while (n > 0 && uio->uio_iovcnt > 0) {
		struct iovec *iov = uio->uio_iov;
		__sz chunk = MIN(n, iov->iov_len);

		memcpy(iov->iov_base, src, chunk);
		src += chunk;
		n -= chunk;
		iov->iov_base = (char *)iov->iov_base + chunk;
		iov->iov_len -= chunk;
		uio->uio_resid -= chunk;
		uio->uio_offset += chunk;
		if (iov->iov_len == 0) {
			uio->uio_iov++;
			uio->uio_iovcnt--;
		}
	}
}

/* The bytes uio's buffers have room for: uio_resid may say more. */
static __sz hostfs_uio_room(const struct uio *uio)
{
	__sz room = 0;

	for (int i = 0; i < uio->uio_iovcnt; i++)
		room += uio->uio_iov[i].iov_len;
	return room;
}

static int hostfs_cache_read_locked(struct hostfs_node *np, struct uio *uio)
{
	const __u64 asked = (__u64)uio->uio_resid;
	/* Only a small read has pieces fetched: HOSTFS_CACHE_READ_MAX. */
	const int fetch = asked <= HOSTFS_CACHE_READ_MAX;
	/* A read that goes on where the node's last one ended, or starts
	 * the file: the reads after it will most likely fall in the piece.
	 */
	const int follows = (__u64)uio->uio_offset == np->hf_next;
	__sz room = hostfs_uio_room(uio);
	int eof = 0;

	if ((__sz)uio->uio_resid < room)
		room = uio->uio_resid;

	while (room > 0) {
		__u64 off = (__u64)uio->uio_offset;
		__u64 idx = off >> HOSTFS_CACHE_PIECE_SHIFT;
		__sz po = off & (HOSTFS_CACHE_PIECE - 1);
		struct hostfs_cfile *cf;
		struct hostfs_piece *p;
		int doubt = 0;
		int rc;

		cf = hostfs_cfile_of(np, &doubt);
		/* What is held under the file's numbers may be of another
		 * file, removed since, that had them: the node asks the
		 * host before its next read, and the host serves this one.
		 */
		if (doubt) {
			np->hf_gen = hostfs_cache_gen - 1;
			return 0;
		}
		p = cf ? hostfs_piece_find(cf, idx) : NULL;
		if (p && po < p->len) {
			__sz n = MIN(room, p->len - po);

			hostfs_uio_put(uio, hostfs_piece_data(p) + po, n);
			room -= n;
			if (hostfs_cache_window - p->born <= 1)
				hostfs_cache_hits++;
			uk_list_del(&p->lru);
			uk_list_add(&p->lru, &hostfs_lru);
			continue;
		}
		/* The host said, in this very read, that the file ends at
		 * the piece's len.
		 */
		if (eof)
			return 1;
		if (!fetch)
			return 0;

		if (!p) {
			unsigned int pages = hostfs_pages_of(np->hf_stamp.size,
							     idx);
			/* Whether the piece is worth memory of its own at
			 * once: see the top of the file.  One or two pages
			 * cost little.
			 */
			int keep = asked <= HOSTFS_CACHE_KEEP_MAX || pages <= 2;

			if (!follows && !hostfs_cache_admit())
				return 0;
			if (!keep)
				keep = hostfs_cache_seen(&np->hf_stamp, idx);
			/* Reading ahead serves the reads that follow: a
			 * read that follows none is the host's, this once.
			 */
			if (!keep && !follows)
				return 0;
			p = keep ? hostfs_piece_get(pages) :
				   hostfs_piece_ahead(pages);
			if (!p)
				return 0;
			/* Again: making room may have forgotten the file. */
			cf = hostfs_cfile_of(np, NULL);
			if (!cf)
				cf = hostfs_cfile_new(np);
			if (!cf) {
				hostfs_piece_put(p);
				return 0;
			}
			hostfs_piece_link(p, cf, idx);
			if (!keep)
				hostfs_ahead = p;
		}
		rc = hostfs_piece_fetch(np, p, &eof);
		/* The file changed behind what is held of it: none of that
		 * is kept, every node asks the host again, and the host
		 * serves this read.
		 */
		if (rc == HOSTFS_FETCH_CHANGED) {
			hostfs_cfile_drop(cf);
			hostfs_cache_gen++;
			return 0;
		}
		/* The node's path names another file now: the node asks which
		 * before its next read, and the host serves this one.
		 */
		if (rc == HOSTFS_FETCH_OTHER)
			np->hf_gen = hostfs_cache_gen - 1;
		if (rc || !p->len) {
			/* The host's to answer, error or end, if the piece
			 * still does not reach the offset; a piece with
			 * nothing in it is not kept.
			 */
			if (!p->len) {
				hostfs_piece_unlink(p);
				hostfs_cfile_reap(cf);
				hostfs_piece_put(p);
				if (eof)
					return 1;
			}
			if (!eof)
				return 0;
		}
	}
	return 1;
}

int hostfs_cache_read(struct hostfs_node *np, struct uio *uio)
{
	int done;

	/* A read made by a fault taken in a function here goes to the
	 * host: it must not move the pieces that function is using.
	 */
	if (hostfs_cache_busy || !np->hf_stamp.ident || uio->uio_offset < 0)
		return 0;
	hostfs_cache_enter();
	done = hostfs_cache_read_locked(np, uio);
	hostfs_cache_leave();
	return done;
}

void hostfs_cache_check(struct hostfs_node *np, const struct hostfs_stamp *st)
{
	struct hostfs_cfile *cf;

	np->hf_stamp = *st;
	np->hf_gen = hostfs_cache_gen;
	if (!st->ident)
		return;
	hostfs_cache_enter();
	cf = hostfs_cfile_find(st->dev, st->ino);
	if (!cf)
		goto out;
	/* The node vouches for what is held when the host says of the file
	 * what it said as the pieces were read.  When it says otherwise,
	 * what is held may be of the file as it was, or of another file
	 * altogether, and is dropped.
	 */
	if (hostfs_stamp_same(&cf->stamp, st)) {
		np->hf_serial = cf->serial;
	} else {
		hostfs_cfile_drop(cf);
		/* Every node asks again, so that the one that reads the
		 * file next keeps it under what the host says now, and not
		 * under what it was told long ago: the others would not
		 * vouch for that, and drop it in their turn.
		 */
		np->hf_gen = ++hostfs_cache_gen;
	}
out:
	hostfs_cache_leave();
}

void hostfs_cache_unknown(struct hostfs_node *np)
{
	np->hf_stamp.ident = 0;
	np->hf_serial = 0;
	np->hf_gen = hostfs_cache_gen;
}

void hostfs_cache_reset(void)
{
	struct hostfs_cfile *cf;
	struct uk_hlist_node *next;

	hostfs_cache_enter();
	for (int i = 0; hostfs_ncfiles && i < HOSTFS_CFILE_BUCKETS; i++) {
		uk_hlist_for_each_entry_safe(cf, next, &hostfs_cfiles[i], link)
			hostfs_cfile_drop(cf);
	}
	if (hostfs_spare) {
		hostfs_piece_free(hostfs_spare);
		hostfs_spare = NULL;
	}
#if CONFIG_LIBUKVMEM
	if (hostfs_data) {
		hostfs_pool_trim(&hostfs_piece_pool);
		hostfs_pool_trim(&hostfs_cfile_pool);
	}
#endif /* CONFIG_LIBUKVMEM */
	/* Nor is what was asked for once anything to go by after: the files
	 * may be others.  Not written when there is nothing to forget: a
	 * snapshot would hold the pages.
	 */
	if (hostfs_seen_any) {
		memset(hostfs_seen, 0, sizeof(hostfs_seen));
		hostfs_seen_any = 0;
	}
	hostfs_cache_leave();
	/* A guest that resumes may find other files under its paths. */
	hostfs_cache_gen++;
}
