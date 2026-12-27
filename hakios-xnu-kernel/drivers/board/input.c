/*
 * /dev/hakios-touch: a queue of touch samples (see sys/board/input.h).
 *
 * The node is open to every user, as the window server reading it (inject26.c, in backboardd) is
 * not root; but what goes through it is every touch on the screen, a passcode's among them, and
 * what is written to it is taken for touches. So:
 *   - only root writes (rwtouch, from the run's jobs or a shell): any other program's samples
 *     would be taps on whatever the screen shows -- an "Allow", a purchase -- refused with EPERM;
 *   - one program reads, the first to open the node for reading (the window server, at its
 *     start): a second gets EBUSY while the first is alive. Two readers would share the queue,
 *     each taking samples from the other -- touches lost to the screen -- and a second could be
 *     any application, watching the passcode typed. Root is let through (a look with rwtouch
 *     read, knowing that it takes them).
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/board/input.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <pexpert/pexpert.h>

#include "kernel.h"

#define TOUCH_QUEUE     512             /* records; a power of two */

/*
 * Boot-arg touch_lat=1: for measuring how long a touch takes to reach the panel, a line for every
 * sample posted ("tl: p TYPE FINGER X Y at US", the time in microseconds of mach_absolute_time),
 * to be matched with the window server's lines about reading it (userland/src/inject.c), drawing
 * (eagl.c) and the display driver's about the frame (MiniIOMobileFramebuffer.cpp): see
 * tools/latency.py.
 */
static uint32_t touch_lat = 2;          /* 2: not yet looked up */

extern void loader_log_line(const char *line);

/*
 * A "tl:" line, for the kernel's drivers: into the loader's log as it is written -- the kernel's own
 * log keeps only the last of a run, and a live look at the loader's (BENCH_FOLLOW) then misses nothing.
 *
 * Boot-arg tl_console=1: into the kernel's console as well. In QEMU the loader's log is read only when the kernel
 * returns to it, and the shell's runs do not: the profiler's lines (hakios_prof=, "dprof:") are then on the serial port
 * as they come. Not for a phone, whose console is slow.
 */
void hakios_tl(const char *format, ...) __printflike(1, 2);

static uint32_t tl_console = 2;         /* 2: not yet looked up */

void
hakios_tl(const char *format, ...)
{
	char line[192];
	va_list list;

	va_start(list, format);
	vsnprintf(line, sizeof(line), format, list);
	va_end(list);
	loader_log_line(line);
	if (tl_console == 2) {
		uint32_t on = 0;

		tl_console = PE_parse_boot_argn("tl_console", &on, sizeof(on)) && on != 0;
	}
	if (tl_console) {
		printf("%s", line);
	}
}

static bool
latency_lines(void)
{
	if (touch_lat == 2) {
		uint32_t on = 0;

		touch_lat = PE_parse_boot_argn("touch_lat", &on, sizeof(on)) && on != 0;
	}
	return touch_lat != 0;
}

static LCK_GRP_DECLARE(touch_lck_grp, "hakios-touch");
static LCK_MTX_DECLARE(touch_lock, &touch_lck_grp);

/*
 * the application processor's RPMh command slots (DRV2, TCS0): the touch driver's, the Wi-Fi's, the memory vote's -- and the
 * modem's rails (mpss.c), which take the SoC's lock for the same slots: one lock for all of them, soc.c's (two locks let
 * the modem and the others write one slot at once)
 */
extern lck_mtx_t hakios_rsc_lock;
void hakios_rpmh_lock(void) { lck_mtx_lock(&hakios_rsc_lock); }
void hakios_rpmh_unlock(void) { lck_mtx_unlock(&hakios_rsc_lock); }
static struct hakios_touch touch_queue[TOUCH_QUEUE];
static uint32_t touch_head, touch_tail;        /* read from head, add at tail */

/*
 * The way out when nothing else is at hand: five fingers held on the screen for a second and a
 * half end the run -- control goes back to the loader, as when loader_return_after expires.
 * Only a driver's fingers count, not samples a program writes to the device.
 */
#define EXIT_FINGERS    5
#define EXIT_HOLD_MS    1500

static thread_call_t exit_call;
static uint32_t fingers_down;           /* one bit for each finger a driver says is down */

static void
exit_hold_elapsed(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	printf("\n--- %d fingers held on the screen for %d ms: back to the loader ---\n", EXIT_FINGERS, EXIT_HOLD_MS);
	hakios_adreno_stop();
	loader_return();
}

/*
 * And when there is no loader to go back to -- its USB gone while the kernel runs on, which a modem run on
 * seven cores once did --: sysctl kern.hakios.restart_phone=1 (root) restarts the whole phone through
 * PSCI SYSTEM_RESET, into Android, where `reboot` would hand control to a loader that no longer answers.
 * The modem is shut down first, as at the end of a run.
 */
extern void psci_system_reset(void);
extern void hakios_mpss_stop(void);

static int
sysctl_restart_phone SYSCTL_HANDLER_ARGS
{
	int value = 0, error;

#pragma unused(oidp, arg1, arg2)
	error = sysctl_handle_int(oidp, &value, 0, req);
	if (error != 0 || req->newptr == USER_ADDR_NULL || value != 1) {
		return error;
	}
	printf("\n--- kern.hakios.restart_phone: the whole phone restarts (PSCI SYSTEM_RESET), into Android ---\n");
	hakios_mpss_stop();
	hakios_adreno_stop();
	psci_system_reset();
	return EIO;
}

SYSCTL_DECL(_kern_hakios);
SYSCTL_PROC(_kern_hakios, OID_AUTO, restart_phone, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
    sysctl_restart_phone, "I", "1: restart the whole phone (PSCI SYSTEM_RESET), into Android");

/* With touch_lock held. */
static void
count_fingers(uint32_t type, uint32_t finger)
{
	int before = __builtin_popcount(fingers_down), now;
	uint64_t deadline;

	if (finger >= 32 || exit_call == NULL || (type != HAKIOS_TOUCH_DOWN && type != HAKIOS_TOUCH_UP)) {
		return;
	}
	if (type == HAKIOS_TOUCH_DOWN) {
		fingers_down |= 1u << finger;
	} else {
		fingers_down &= ~(1u << finger);
	}
	now = __builtin_popcount(fingers_down);
	if (now >= EXIT_FINGERS && before < EXIT_FINGERS) {
		clock_interval_to_deadline(EXIT_HOLD_MS, NSEC_PER_MSEC, &deadline);
		thread_call_enter_delayed(exit_call, deadline);
	} else if (now < EXIT_FINGERS && before >= EXIT_FINGERS) {
		thread_call_cancel(exit_call);
	}
}

extern void hakios_cpufreq_hint(void);         /* board/cpufreq.c */

static void
touch_post(uint32_t type, uint32_t finger, uint32_t x, uint32_t y, bool from_driver)
{
	struct hakios_touch *t;

	hakios_cpufreq_hint();          /* (the interface is about to move: board/cpufreq.c GOV_HINT_MS) */

	lck_mtx_lock(&touch_lock);
	if (touch_tail - touch_head == TOUCH_QUEUE) {
		touch_head++;                   /* nobody reads: drop the oldest */
	}
	t = &touch_queue[touch_tail++ % TOUCH_QUEUE];
	t->time = mach_absolute_time();
	if (latency_lines()) {
		uint64_t ns;

		absolutetime_to_nanoseconds(t->time, &ns);
		hakios_tl("tl: p %u %u %u %u at %llu\n", type, finger, x, y, ns / 1000);
	}
	t->type = type;
	t->finger = finger;
	t->x = x > 65535 ? 65535 : x;
	t->y = y > 65535 ? 65535 : y;
	if (from_driver) {
		count_fingers(type, finger);
	}
	lck_mtx_unlock(&touch_lock);
	wakeup(&touch_queue);
}

/* when a finger last touched the screen, in absolute time */
uint64_t hakios_touch_last;

void
hakios_touch_post(uint32_t type, uint32_t finger, uint32_t x, uint32_t y)
{
	hakios_touch_last = mach_absolute_time();
	touch_post(type, finger, x, y, true);
}

/* the program reading the queue (its process ID), 0: none yet; with touch_lock held */
static int touch_reader;

static bool
touch_root(void)
{
	return suser(kauth_cred_get(), NULL) == 0;
}

static int
touch_open(__unused dev_t dev, int flags, __unused int devtype, __unused struct proc *p)
{
	int me = proc_selfpid(), held = 0, error = 0;

	if ((flags & FWRITE) != 0 && !touch_root()) {
		return EPERM;
	}
	if ((flags & FREAD) == 0 || touch_root()) {
		return 0;
	}
	lck_mtx_lock(&touch_lock);
	if (touch_reader != 0 && touch_reader != me) {
		proc_t reader = proc_find(touch_reader);

		if (reader != NULL) {
			proc_rele(reader);
			held = touch_reader;
			error = EBUSY;
		}
	}
	if (error == 0) {
		touch_reader = me;      /* (the one before gone: its process ended without the node's last close) */
	}
	lck_mtx_unlock(&touch_lock);
	if (error != 0) {
		printf("hakios-touch: pid %d may not read the touches: pid %d does\n", me, held);
	}
	return error;
}

/* (the node's last close: nobody has it open any more) */
static int
touch_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
	lck_mtx_lock(&touch_lock);
	touch_reader = 0;
	lck_mtx_unlock(&touch_lock);
	return 0;
}

static int
touch_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	struct hakios_touch t;
	int error = 0, moved = 0;

	if (uio_resid(uio) < (user_ssize_t)sizeof(t)) {
		/* (room for no record: refused at once, not slept on until a touch and then answered as the end of the file) */
		return EINVAL;
	}
	lck_mtx_lock(&touch_lock);
	while (touch_head == touch_tail) {
		error = msleep(&touch_queue, &touch_lock, PZERO | PCATCH, "hakios-touch", NULL);
		if (error) {
			lck_mtx_unlock(&touch_lock);
			return error;
		}
	}
	while (touch_head != touch_tail && uio_resid(uio) >= (user_ssize_t)sizeof(t)) {
		t = touch_queue[touch_head++ % TOUCH_QUEUE];
		lck_mtx_unlock(&touch_lock);
		error = uiomove((caddr_t)&t, sizeof(t), uio);
		lck_mtx_lock(&touch_lock);
		if (error) {
			break;
		}
		moved++;
	}
	lck_mtx_unlock(&touch_lock);
	return moved ? 0 : error;
}

static int
touch_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	struct hakios_touch t;
	int error = 0;

	if (!touch_root()) {
		return EPERM;           /* (also for a descriptor root opened and handed on) */
	}
	while (uio_resid(uio) >= (user_ssize_t)sizeof(t)) {
		error = uiomove((caddr_t)&t, sizeof(t), uio);
		if (error) {
			break;
		}
		if (t.type < HAKIOS_TOUCH_DOWN || t.type > HAKIOS_BUTTON_UP) {
			return EINVAL;
		}
		touch_post(t.type, t.finger, t.x, t.y, false);
	}
	return error;
}

static const struct cdevsw touch_cdevsw = {
	.d_open = touch_open, .d_close = touch_close, .d_read = touch_read, .d_write = touch_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

/*
 * Boot-arg host_input=1: touches and keys from the computer, through the loader that watches from another core ("oem tap X Y
 * [MS]", "oem swipe X1 Y1 X2 Y2 [MS]", "oem button N [MS]"; struct loader_live in osfmk/arm64/loader_return.c), posted as
 * a finger of their own -- a test run that nobody has to hold. Looked for every 10 ms; one gesture at a time. "oem snap": the
 * frame on the panel copied for the loader's next "oem screenshot" (MiniIOMobileFramebuffer.cpp, fb_snap=1). Each, when done,
 * is told to the loader (loader_host_done), which waits for a snapshot before it reads the screen.
 */
#define HOST_TAP        1
#define HOST_SWIPE      2
#define HOST_BUTTON     3
#define HOST_SNAP       4
#define HOST_FINGER     9               /* (inject26.c takes ten; the panel's come from 0) */
#define HOST_STEP_MS    8               /* a swipe moves once a panel report would: FTS polls every 8 ms */
#define HOST_MOST_MS    5000

extern bool loader_host_input(uint64_t *seen, uint64_t out[3]);
extern void loader_host_done(uint64_t seq);
extern bool hakios_display_snapshot(void);

static char host_sleep_event;

static void
host_sleep_ms(uint32_t ms)
{
	assert_wait_timeout((event_t)&host_sleep_event, THREAD_UNINT, ms, NSEC_PER_MSEC);
	thread_block(THREAD_CONTINUE_NULL);
}

static void
host_gesture(const uint64_t word[3])
{
	const uint32_t kind = word[0] & 0xffff, ms = (uint32_t)(word[0] >> 16) & 0xffff;
	const uint32_t x0 = word[1] & 0xffffffff, y0 = word[1] >> 32, x1 = word[2] & 0xffffffff, y1 = word[2] >> 32;

	if (ms > HOST_MOST_MS || x0 > 65535 || y0 > 65535 || x1 > 65535 || y1 > 65535) {
		hakios_tl("input: host: refused kind %u, %u ms, %u,%u -> %u,%u\n", kind, ms, x0, y0, x1, y1);
		return;
	}
	if (kind == HOST_TAP) {
		hakios_tl("input: host: tap at %u,%u for %u ms\n", x0, y0, ms);
		hakios_touch_post(HAKIOS_TOUCH_DOWN, HOST_FINGER, x0, y0);
		host_sleep_ms(ms != 0 ? ms : 1);
		hakios_touch_post(HAKIOS_TOUCH_UP, HOST_FINGER, x0, y0);
	} else if (kind == HOST_SWIPE) {
		const uint32_t steps = ms / HOST_STEP_MS != 0 ? ms / HOST_STEP_MS : 1;

		hakios_tl("input: host: swipe %u,%u -> %u,%u in %u ms\n", x0, y0, x1, y1, ms);
		hakios_touch_post(HAKIOS_TOUCH_DOWN, HOST_FINGER, x0, y0);
		for (uint32_t i = 1; i <= steps; i++) {
			host_sleep_ms(HOST_STEP_MS);
			hakios_touch_post(HAKIOS_TOUCH_MOVE, HOST_FINGER, (uint32_t)((int64_t)x0 + ((int64_t)x1 - x0) * i / steps),
			    (uint32_t)((int64_t)y0 + ((int64_t)y1 - y0) * i / steps));
		}
		hakios_touch_post(HAKIOS_TOUCH_UP, HOST_FINGER, x1, y1);
	} else if (kind == HOST_SNAP) {
		hakios_display_snapshot();
	} else if (kind == HOST_BUTTON && x0 >= HAKIOS_BUTTON_LOCK && x0 <= HAKIOS_BUTTON_HOME) {
		hakios_tl("input: host: button %u for %u ms\n", x0, ms);
		hakios_touch_post(HAKIOS_BUTTON_DOWN, x0, 0, 0);
		host_sleep_ms(ms != 0 ? ms : 1);
		hakios_touch_post(HAKIOS_BUTTON_UP, x0, 0, 0);
	} else {
		hakios_tl("input: host: refused kind %u (button %u)\n", kind, x0);
	}
}

static void
host_input_thread(__unused void *parameter, __unused wait_result_t result)
{
	uint64_t seen = 0, word[3];

	for (;;) {
		if (loader_host_input(&seen, word)) {
			host_gesture(word);
			loader_host_done(seen);
		}
		host_sleep_ms(10);
	}
}

void
hakios_input_init(void)
{
	int major = cdevsw_add(-1, &touch_cdevsw);
	uint32_t host = 0;
	thread_t thread;

	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-touch") == NULL) {
		printf("hakios-touch: cannot create the device\n");
	}
	exit_call = thread_call_allocate(exit_hold_elapsed, NULL);
	if (PE_parse_boot_argn("host_input", &host, sizeof(host)) && host != 0) {
		if (kernel_thread_start(host_input_thread, NULL, &thread) == KERN_SUCCESS) {
			thread_deallocate(thread);
			hakios_tl("input: host: taking touches from the loader\n");
		} else {
			printf("hakios-touch: cannot start the host input thread\n");
		}
	}
}
