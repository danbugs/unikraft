/* SPDX-License-Identifier: BSD-3-Clause */
/* Copyright (c) 2024, Unikraft GmbH and The Unikraft Authors. */

#ifndef __HOSTFS_H__
#define __HOSTFS_H__

#include <time.h>

#include <uk/arch/types.h>
#include <uk/list.h>
#include <vfscore/mount.h>
#include <vfscore/vnode.h>

/*
 * Transfer sizing, set up by the first mount (hostfs_io_init):
 *
 *   chunk       data bytes per fs_read_bytes / fs_write_bytes -- the
 *               host's preference (GetHostFsChunkSize), never more than
 *               one host call carries (hl_hcall_max_payload);
 *   result_max  what any result can be.
 *
 * Every result carries an i32 status ahead of its payload. Operations own
 * their heap buffers so another thread cannot overwrite them during a wait;
 * a released buffer is kept for the next operation (hostfs_vfsops.c).
 */
#define HOSTFS_STATUS_LEN 4

struct hostfs_io {
	size_t chunk;
	size_t result_max;
};

extern struct hostfs_io hostfs_io;

/* Size the transfers; 0 or an errno. */
int hostfs_io_init(void);

__u8 *hostfs_io_acquire(void);
void hostfs_io_release(__u8 **buf);

/* Cleanup also runs on early error returns. The thread termination hook
 * handles killed callers, which never unwind their C stack.
 */
#define HOSTFS_IO_BUFFER(name) \
	__u8 *name __attribute__((cleanup(hostfs_io_release))) = hostfs_io_acquire(); \
	if (!name) return ENOMEM

/*
 * The hostfs mounts, in mount order, as hostfs_vfsops registers them.
 * hostfs_resume() walks them after a snapshot restore to make the table
 * match what the host now serves.
 */
struct hostfs_mnt {
	struct uk_list_head list;
	struct mount *mp;
	int idx;		/* the host's index for this mount */
	int stale_rc;		/* why hostfs_resume() could not drop it */
	int dead;		/* kept past a restore that dropped it */
	int immediate;		/* the host answers its calls at once */
	int cache;		/* read-only, and its files are cached */
};

/* The mount options by which the host says so (fstab opts, mount() data). */
#define HOSTFS_OPT_IMMEDIATE "immediate"
#define HOSTFS_OPT_CACHE "cache"

/* Whether a mount's options (comma-separated, or none) hold @opt. */
int hostfs_opt(const char *opts, const char *opt);

struct hostfs_mnt *hostfs_mnt_add(struct mount *mp, int idx, const char *opts);
void hostfs_mnt_del(struct mount *mp);

/* What the host says of a file besides its kind and mode: which file it is,
 * whatever the path that led to it (@dev and @ino, when @ident: a host
 * that cannot tell says so), and what changes when the file does.
 */
struct hostfs_stamp {
	int ident;
	__u64 dev, ino;
	__u64 size;
	struct timespec mtime, ctime;
};

/*
 * hostfs stores minimal per-node metadata.  Actual data lives on the
 * host; every operation goes through an hl_hcall_* round-trip.
 *
 * The v_data field of every hostfs vnode points to a struct hostfs_node
 * whose hf_path is the host-relative path (relative to the mount root).
 */
struct hostfs_node {
	char	hf_path[1024];	/* host-relative path */
	int	hf_type;	/* VREG or VDIR */
	int	hf_mount_idx;	/* mount index for host calls */
	struct hostfs_mnt *hf_mnt;	/* the mount, for hostfs_stale() */

	/* What the host last said of the file the path names, for the read
	 * cache (hostfs_cache.c): the node reads the pieces held of that
	 * file, which are dropped when the host says the file changed.
	 */
	struct hostfs_stamp hf_stamp;
	int	hf_checked;	/* by the lookup: the open need not ask again */
	/* hostfs_cache_gen when the host was asked.  Behind it, the path may
	 * name another file, or none: the host is asked before the next read.
	 */
	unsigned int hf_gen;
	/* The entry of the cache the node vouched for, which is of the file
	 * its path named then (hostfs_cfile.serial); 0 for none.
	 */
	__u64	hf_serial;
	__u64	hf_next;	/* where the node's last read ended */
};

/*
 * The read cache of mounts made with the "cache" option (hostfs_cache.c).
 *
 * A file is cached in pieces of HOSTFS_CACHE_PIECE bytes, each read from
 * the host by the first small read that falls in it.
 */
#define HOSTFS_CACHE_PIECE_SHIFT 16
#define HOSTFS_CACHE_PIECE	(1UL << HOSTFS_CACHE_PIECE_SHIFT)

/* The largest read that has the piece it falls in fetched.  A larger one
 * is served from what the cache holds, and by the host otherwise, without
 * a second copy of data that such a reader is unlikely to come back for.
 */
#define HOSTFS_CACHE_READ_MAX	(32UL << 10)

/* The most the cache holds, and the share of the memory nothing else uses
 * that it keeps to: the guest's programs need memory too, and get the
 * cache's when they run short (hostfs_cache_reclaim()).
 */
#define HOSTFS_CACHE_BUDGET	(64UL << 20)
#define HOSTFS_CACHE_SHARE	4

/* What the host says of the file it read for the cache, a hostfs_stamp on
 * the wire: whether anything is known, the identity, the size, the
 * modification and status change times.  All zeros for a file that the
 * host cannot tell from others, or cannot promise to show every later
 * change of (see hostfs_cache.c).
 */
#define HOSTFS_NOTE_LEN		(1 + 16 + 8 + 2 * 12)

/* What is ahead of the data in the host's reply to fs_read_cache: the
 * status, and the note of the file read.
 */
#define HOSTFS_CACHE_READ_HEAD	(HOSTFS_STATUS_LEN + HOSTFS_NOTE_LEN)

static inline __u64 hostfs_le64(const __u8 *b)
{
	__u64 v = 0;

	for (int i = 7; i >= 0; i--)
		v = v << 8 | b[i];
	return v;
}

/* The times as fs_stat's are read, so that the same time is the same. */
static inline void hostfs_note_get(const __u8 *b, struct hostfs_stamp *st)
{
	st->ident = b[0];
	st->dev = hostfs_le64(b + 1);
	st->ino = hostfs_le64(b + 9);
	st->size = hostfs_le64(b + 17);
	st->mtime.tv_sec = (time_t)hostfs_le64(b + 25);
	st->mtime.tv_nsec = (long)(b[33] | b[34] << 8 | b[35] << 16 |
				   (__u32)b[36] << 24);
	st->ctime.tv_sec = (time_t)hostfs_le64(b + 37);
	st->ctime.tv_nsec = (long)(b[45] | b[46] << 8 | b[47] << 16 |
				   (__u32)b[48] << 24);
}

extern unsigned int hostfs_cache_gen;
extern int hostfs_cache_busy;

/* Whether np's reads go through the cache. */
static inline int hostfs_cached(const struct hostfs_node *np)
{
	return np->hf_mnt && np->hf_mnt->cache && np->hf_type == VREG;
}

/* Whether the host must be asked which file np's path names before np
 * reads from the cache.
 */
static inline int hostfs_cache_behind(const struct hostfs_node *np)
{
	return np->hf_gen != hostfs_cache_gen;
}

/* Note what the host says now of the file np's path names.  What the
 * cache holds under that file's identity is dropped unless it was read
 * under the very size, modification and status change time: something
 * changed the file, or it is another file that got the identity of one
 * removed.
 */
void hostfs_cache_check(struct hostfs_node *np, const struct hostfs_stamp *st);
/* The host cannot say which file np's path names (it names none): np's
 * reads are the host's.
 */
void hostfs_cache_unknown(struct hostfs_node *np);
/* Serve uio from the cache, fetching the pieces a small read misses.
 * Nonzero when the read is done: uio is full, or the host said the file
 * ends here.  0 when the host must serve what is left of uio.
 */
int hostfs_cache_read(struct hostfs_node *np, struct uio *uio);
/* Drop everything: before a snapshot is taken, so that it stores no file
 * contents, and when a guest resumes from one, whose mounts may be others.
 */
void hostfs_cache_reset(void);

/* Set the cache's memory up; before the first read on a cached mount. */
void hostfs_cache_init(void);

/*
 * A mount a restore could not drop, because a file held it, has no host
 * behind its index any more: the host serves its new mounts there.  Its
 * nodes fail with ESTALE instead of reaching another mount's directory.
 */
static inline int hostfs_stale(const struct hostfs_node *np)
{
	return np->hf_mnt && np->hf_mnt->dead;
}

/* Whether calls for np must not park: see hostfs_call_int(). A mount that
 * could not be registered is taken as any the host did not vouch for.
 */
static inline int hostfs_immediate(const struct hostfs_node *np)
{
	return np->hf_mnt && np->hf_mnt->immediate;
}

/* Make the hostfs mounts match the host's after a snapshot restore. */
void hostfs_resume(void);

#endif /* __HOSTFS_H__ */
