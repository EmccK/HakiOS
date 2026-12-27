/* Host fixture: real rw_commit, shutdown walk and APFS writer with a temporary file
 * as the block device. The Python runner inserts the kernel functions below. */
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include "apfs_format.h"
#include "apfs_lib.h"
#include "apfs_node.h"
#include "apfs_w.h"
#include "apfs_fsw.h"

/* INSERT_ENUM */
static char caller[48] = "worker 1";
static void proc_selfname(char *name, int size) { snprintf(name, size, "%s", caller); }
#define os_atomic_load(p, order) __atomic_load_n(p, __ATOMIC_RELAXED)
#define os_atomic_add(p, val, order) ((void)__atomic_fetch_add(p, val, __ATOMIC_RELAXED))
#define os_atomic_inc(p, order) os_atomic_add(p, 1, order)
#include "apfs_profile.h"
static struct rw_profile profile;
typedef int vnode_t, mount_t;
struct apfs_rwmount {
	struct apfs_rwmount *rm_next;
	mount_t rm_mp;
	struct apfs_dev rm_dev;
	struct apfs_w rm_w;
	struct apfs_wvol rm_v;
	int rm_volume;
	pthread_mutex_t rm_lock, rm_cmtx;
	bool rm_dirty, rm_broken;
	const char *rm_broken_why;
	struct rw_profile *rm_profile;
	uint64_t rm_t_dwrite, rm_n_dwrite, rm_t_strategy, rm_n_strategy;
	uint64_t rm_commits, rm_commit_us, rm_commit_us_max, rm_write_progress;
	uint64_t rm_commit_count[RW_SOURCES], rm_commit_bytes[RW_SOURCES];
};
static struct apfs_rwmount m = { .rm_mp = 1, .rm_lock = PTHREAD_MUTEX_INITIALIZER, .rm_cmtx = PTHREAD_MUTEX_INITIALIZER };
static struct apfs_rwmount *apfs_rw_mounts = &m;
static pthread_mutex_t apfs_rw_list_lock = PTHREAD_MUTEX_INITIALIZER;
static int fd, flushes, pushes, fail_at, redirty, page_errors, blocked_flush, write_on_push;
static bool skip_mount, slow_walk, user_stopped;
static int user_attempts, interrupted_user_writes;
/* Simulated time only: no device I/O timing assumptions in the normal cases. */
static uint64_t walk_ns;
static atomic_bool parked, release_io, waiting, returned;
static _Thread_local bool shutdown_thread;
static void lock(pthread_mutex_t *p)
{
	if (p == &m.rm_cmtx && shutdown_thread && parked && !release_io) {
		assert(pthread_mutex_trylock(p) == EBUSY);
		waiting = true;
	}
	assert(!pthread_mutex_lock(p));
}
#define lck_mtx_lock(p) lock(p)
#define lck_mtx_unlock(p) assert(!pthread_mutex_unlock(p))
#define lck_mtx_try_lock(p) (!pthread_mutex_trylock(p))
#define lck_rw_try_lock(p, t) lck_mtx_try_lock(p)
#define lck_rw_unlock_shared(p) lck_mtx_unlock(p)
#define rw_lock(r) lock(&(r)->rm_lock)
#define rw_unlock(r) lck_mtx_unlock(&(r)->rm_lock)
#define rw_lock_shared(r) rw_lock(r)
#define rw_unlock_shared(r) rw_unlock(r)
#define rw_lock_at(r, site) rw_lock(r)
#define rw_begin(r) ((r)->rm_v.now = 1683900000000000000ULL)
#define APFS_RW_KEEP_BLOCKS 16384
#define NSEC_PER_SEC 1000000000ULL
#define hakios_tl printf
#define absolutetime_to_nanoseconds(t, p) (*(p) = (t))
static uint64_t mach_absolute_time(void)
{
	if (slow_walk) return walk_ns;
	struct timespec ts;
	assert(!clock_gettime(CLOCK_MONOTONIC, &ts));
	return ts.tv_sec * NSEC_PER_SEC + ts.tv_nsec;
}
static void change(void)
{
	uint64_t id;
	static unsigned n;
	char name[32];
	snprintf(name, sizeof(name), "transaction-%u", ++n);
	rw_lock(&m);
	rw_begin(&m);
	assert(!apfs_fs_create(&m.rm_v, APFS_ROOT_DIR_INO_NUM, name, 0644, &id));
	assert(!apfs_fs_write(&m.rm_v, id, 0, name, strlen(name)));
	m.rm_write_progress += strlen(name);
	m.rm_dirty = true;
	rw_unlock(&m);
}
#define VNODE_RETURNED 0
#define VFS_RETURNED 0
#define UBC_PUSHDIRTY 1
#define UBC_SYNC 2
#define vnode_isreg(vp) ((vp) != 0)
#define ubc_getsize(vp) ((vp) == 1 ? 0 : 4096)
static int ubc_msync(int vp, off_t start, off_t end, void *resid, int flags)
{
	assert(vp == 2 && !start && end == 4096 && !resid && flags == 3);
	pushes++;
	/* 6000 files in 10 seconds (rounded). A simulated pass still calls
	 * the actual shutdown callback for every file. */
	if (slow_walk) walk_ns += 1666667;
	if (page_errors) {
		page_errors--;
		return EIO;
	}
	if (write_on_push) {
		write_on_push = 0;
		change();
	}
	return 0;
}
static int vnode_iterate(int mp, int flags, int (*cb)(int, void *), void *arg)
{
	assert(mp == 1 && !flags);
	assert(lck_mtx_try_lock(&apfs_rw_list_lock));
	lck_mtx_unlock(&apfs_rw_list_lock);
	for (int vp = 0; vp <= 2; vp++) {
		assert(cb(vp, arg) == VNODE_RETURNED);
	}
	if (slow_walk) {
		for (int i = 1; i < 6000; i++) assert(cb(2, arg) == VNODE_RETURNED);
	}
	return 0;
}
static int vfs_iterate(int flags, int (*cb)(int, void *), void *arg)
{
	assert(!flags && cb(2, arg) == VFS_RETURNED);
	return skip_mount ? 0 : cb(1, arg);
}
/* For this fixture only the loader's admission decision is real. Test the
 * Mach walk and UFS arbitration separately in shutdown_quiesce_test.py. */
static bool shutdown_quiesce, thermal_guard_enabled = true, hakios_shutdown_failsafe_call = true;
static int loader_stub_slot[2] = {0,1}, kernel_task = 1;
#define current_task() kernel_task
#define apfs_rw_var_mounted() true
#define hakios_var_claim_shutdown() true
#define loader_log_line(s) fputs(s, stdout)
static void hakios_tasks_suspend_for_shutdown(void) { user_stopped = true; }
/* INSERT_QUIESCE */
#ifndef __DECONST
#define __DECONST(t, v) ((t)(uintptr_t)(v))
#endif
static uint64_t rw_us(uint64_t at) { return (mach_absolute_time() - at) / 1000; }
static int rw_dev_io(void *ctx, bool write, uint64_t off, void *buf, size_t len)
{
	assert(ctx == &m && write);
	return off ? EIO : 0;
}
/* INSERT_DEVICE */
struct test_node { struct apfs_rwmount *n_mount; };
struct vnop_strategy_args { struct test_buf { int flags; uint32_t size; } *a_bp; };
static struct test_node test_node = { &m };
#define B_READ 1
#define NODE(v) (&test_node)
#define buf_flags(bp) ((bp)->flags)
#define buf_count(bp) ((bp)->size)
#define buf_strategy(dev, ap) test_strategy(ap)
static int test_strategy(struct vnop_strategy_args *ap) { ap->a_bp = NULL; return 0; }
/* INSERT_STRATEGY */
static int rw_push_cb(vnode_t, void *);
/* INSERT_COMMIT */
/* INSERT_SYNC */

static int read_dev(void *ctx, uint64_t off, void *buf, size_t len)
{
	assert(off <= m.rm_dev.size && len <= m.rm_dev.size - off);
	return pread(fd, buf, len, off) == (ssize_t)len ? 0 : EIO;
}
static int write_dev(void *ctx, uint64_t off, const void *buf, size_t len)
{
	assert(off <= m.rm_dev.size && len <= m.rm_dev.size - off);
	return pwrite(fd, buf, len, off) == (ssize_t)len ? 0 : EIO;
}
static int flush_dev(void *ctx)
{
	if (++flushes == blocked_flush) {
		parked = true;
		while (!release_io) usleep(1000);
	}
	if (flushes == fail_at) return EIO;
	if (user_attempts && (flushes & 1)) {
		user_attempts--;
		if (user_stopped) interrupted_user_writes++;
		else change(); /* a new userspace operation, not already in the kernel */
	}
	if (redirty && (flushes & 1)) {
		redirty--;
		change(); /* a writer in the next transaction while the prior one drains */
	}
	return fsync(fd) ? EIO : 0;
}
static void *background(void *arg)
{
	assert(rw_commit(&m, false, RW_FSYNC) == 0);
	return NULL;
}
static void *shutdown_run(void *arg)
{
	shutdown_thread = true;
	hakios_quiesce_writers();
	apfs_rw_sync_all();
	returned = true;
	return NULL;
}
static void profile_checks(void)
{
	struct test_buf buf = { B_READ, 8192 };
	struct vnop_strategy_args ap = { &buf };
	assert(apfs_rw_strategy(&ap) == 0 && !ap.a_bp && !profile.page_calls);
	buf.flags = 0;
	ap.a_bp = &buf;
	assert(apfs_rw_strategy(&ap) == 0 && !ap.a_bp);
	assert(profile.page_calls == 1 && profile.page_bytes == 8192);
	assert(rw_dev_write(&m, 0, NULL, 4096) == 0 && rw_dev_write(&m, 1, NULL, 4096) == EIO);
	assert(profile.dev_calls == 1 && profile.dev_bytes == 4096);
	assert(!rw_commit(&m, false, RW_FSYNC));
	assert(!rw_commit(&m, false, RW_FSYNC)); /* already clean */
	change(); assert(!rw_commit(&m, false, RW_FULL));
	change(); assert(!rw_commit(&m, false, RW_BARRIER));
	assert(profile.used == 3 && m.rm_commits == 3 && flushes == 6);
	assert(profile.bytes == m.rm_commit_bytes[RW_FSYNC] + m.rm_commit_bytes[RW_FULL] + m.rm_commit_bytes[RW_BARRIER]);
	apfs_rw_sync_all();
	struct rw_profile p = {0};
	struct rw_tick tick;
	for (unsigned i=0; i<RW_PROFILE_SLOTS+1; i++) {
		snprintf(caller, sizeof(caller), "test%u", i);
		rw_profile_commit(&p, RW_FSYNC, (uint64_t)i << 32, i, 5);
	}
	assert(p.used == RW_PROFILE_SLOTS && p.overflow[RW_FSYNC].commits == 1);
	strcpy(caller, "test0");
	rw_profile_commit(&p, RW_FSYNC, 42, 20, 7);
	assert(p.callers[0].commits == 2 && p.callers[0].wait_us == 12 && p.callers[0].bytes == 42);
	struct rw_caller top[RW_PROFILE_TOP] = {0};
	rw_profile_top(&p, top);
	for (unsigned j=0; j<RW_PROFILE_TOP; j++) assert(top[j].bytes == ((uint64_t)(RW_PROFILE_SLOTS-1-j)<<32));
	assert(rw_profile_tick(&p,&tick,0,1,1,0,false) && tick.peak == RW_PROFILE_SLOTS);
	assert(!rw_profile_tick(&p,&tick,999999,1,1,0,false));
	for (unsigned i=1; i<RW_PROFILE_TICKS; i++) assert(rw_profile_tick(&p,&tick,i*1000000,1,1,0,false));
	assert(!rw_profile_tick(&p,&tick,100000000,1,1,0,false));
	assert(rw_profile_tick(&p,&tick,100000000,1,1,0,true) && tick.peak == 0);
	puts("profile checks passed");
}
int main(int argc, char **argv)
{
	struct stat st;
	assert(argc == 2);
	fd = open("fresh.img", O_RDWR | O_NOFOLLOW);
	assert(fd >= 0 && !fstat(fd, &st) && S_ISREG(st.st_mode) && st.st_nlink == 1);
	m.rm_dev = (struct apfs_dev){ .size = st.st_size, .read = read_dev, .write = write_dev, .flush = flush_dev };
	assert(!apfs_w_open(&m.rm_w, &m.rm_dev));
	apfs_w_set_deferred(&m.rm_w, true);
	assert(!apfs_wvol_open(&m.rm_w, 0, &m.rm_v));
	int mode = atoi(argv[1]);
	if (mode == 1 || mode == 2 || mode == 3 || mode == 4 || mode == 15) m.rm_profile = &profile;
	if (mode != 0 && mode != 9) change();
	if (mode == 15) {
		profile_checks();
	} else if (mode == 1 || mode == 2) {
		pthread_t a, b;
		blocked_flush = mode;
		assert(!pthread_create(&a, NULL, background, NULL));
		while (!parked) usleep(1000);
		assert(!m.rm_dirty && !m.rm_commits);
		assert(!pthread_create(&b, NULL, shutdown_run, NULL));
		while (!waiting && !returned) usleep(1000);
		assert(waiting && !returned);
		release_io = true;
		assert(!pthread_join(a, NULL) && !pthread_join(b, NULL));
		assert(m.rm_commit_count[RW_FSYNC] == 1 && flushes == 2 && !m.rm_dirty);
	} else {
		if (mode == 3 || mode == 4) fail_at = mode - 2;
		if (mode == 5 || mode == 6) redirty = mode == 5 ? 1 : 3;
		if (mode == 7 || mode == 8) page_errors = mode == 7 ? 3 : 1;
		if (mode == 9) write_on_push = 1;
		if (mode == 10) skip_mount = true;
		if (mode >= 11 && mode <= 14) {
			slow_walk = true;
			user_attempts = mode == 11 ? 0 : 2;
			shutdown_quiesce = mode >= 13;
			if (mode == 14) redirty = 1; /* already in flight: must still reach disk */
		}
		shutdown_run(NULL);
		if (slow_walk) {
			int passes = mode == 12 ? 3 : (mode == 14 ? 2 : 1);
			assert(interrupted_user_writes == (mode >= 13 ? passes : 0));
			assert(pushes == 6000 * passes && flushes == 2 * passes && !m.rm_dirty);
			printf("simulated walk only: passes=%d files=%d ms=%llu flushes=%d\n",
			    passes, pushes, (unsigned long long)(walk_ns / 1000000), flushes);
		}
		if (fail_at) assert(m.rm_broken && !m.rm_commits && flushes == fail_at);
		if (mode == 5) assert(pushes == 2 && flushes == 4 && !m.rm_dirty);
		if (mode == 6) assert(pushes == 3 && flushes == 6 && m.rm_dirty);
		if (mode == 7) assert(pushes == 3 && !flushes && m.rm_dirty);
		if (mode == 8) assert(pushes == 2 && flushes == 2);
		if (mode == 9) assert(pushes == 1 && flushes == 2);
		if (mode == 10) assert(!pushes && !flushes);
		if (mode == 0) assert(pushes == 1 && !flushes);
		assert(m.rm_commits == m.rm_commit_count[RW_SHUTDOWN]);
	}
	apfs_wvol_close(&m.rm_v);
	apfs_w_close(&m.rm_w);
	assert(!close(fd));
	return 0;
}
