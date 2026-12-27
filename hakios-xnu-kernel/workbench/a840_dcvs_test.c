/* No hardware or firmware required: the A840 frequency-by-load rules (board/a840_dcvs.h) on made-up windows. */
#include <assert.h>
#include <stdio.h>
#include "board/a840_dcvs.h"

/* a8_gpu_opps of board/adreno840.c, in MHz */
static const uint32_t mhz[18] = { 160, 191, 222, 282, 342, 382, 422, 461, 500, 578, 646, 726, 826, 902, 1000, 1050, 1100, 1200 };
#define MS 1000000ull
#define W (16u * MS)

static uint32_t
run(struct a8_dcvs *d, uint64_t busy, uint64_t longest, bool pending)
{
	uint32_t want = a8_dcvs_window(d, mhz, W, busy, longest, pending);
	if (want != d->cur) {
		a8_dcvs_moved(d, want);
	}
	return d->cur;
}

int
main(void)
{
	struct a8_dcvs d = { .cur = 3, .top = 18, .floor = A8_DCVS_FLOOR_OPP, .rest = A8_DCVS_REST_OPP };

	/* at rest nothing moves; the first window with work goes straight to the floor */
	assert(run(&d, 0, 0, false) == 3);
	assert(run(&d, 0, 0, true) == 10);
	/* light frames (as v98 at 578: 14 % busy, 1.9 ms): the floor holds, never below it */
	for (int i = 0; i < 40; i++) {
		assert(run(&d, 2 * MS, 2 * MS, false) == 10);
	}
	/* a submission of 6 ms at 578 still fits a frame: nothing; one of 14 ms: the clock that runs it in a frame,
	 * plus 10 % (1067 MHz): 1100 */
	assert(run(&d, 6 * MS, 6 * MS, false) == 10);
	for (int i = 0; i < 4; i++) {
		assert(run(&d, 2 * MS, 2 * MS, false) == 10);
	}
	assert(run(&d, 6 * MS, 14 * MS, false) == 17);
	/* light again: one step down after 5 windows (4, one more after a step up), then after every 4 */
	for (int i = 0; i < 4; i++) {
		assert(run(&d, 2 * MS, 2 * MS, false) == 17);
	}
	assert(run(&d, 2 * MS, 2 * MS, false) == 16);
	for (int i = 0; i < 3; i++) {
		assert(run(&d, 2 * MS, 2 * MS, false) == 16);
	}
	assert(run(&d, 2 * MS, 2 * MS, false) == 15);
	/* a window that wants the current OPP breaks the run of windows that want less */
	for (int i = 0; i < 3; i++) {
		assert(run(&d, 2 * MS, 2 * MS, false) == 15);
	}
	assert(run(&d, 2 * MS, 7 * MS, false) == 15);  /* (7 ms at 1000 needs 840 MHz: 924 with the margin, 1000) */
	for (int i = 0; i < 3; i++) {
		assert(run(&d, 2 * MS, 2 * MS, false) == 15);
	}
	assert(run(&d, 2 * MS, 2 * MS, false) == 14);
	/* over 85 % busy: the top at once */
	assert(run(&d, 14 * MS, 1 * MS, false) == 18);
	assert(d.ups_full == 1 && d.ups_frame == 1);
	/* half the window busy at 500: the clock that keeps it half busy is 500 itself, plus 10 %: 578 */
	d = (struct a8_dcvs){ .cur = 9, .top = 18, .floor = 1, .rest = 3 };
	assert(run(&d, 8 * MS, 1 * MS, false) == 10);
	assert(d.ups_busy == 1);
	/* busy without a break: the top once it has lasted 50 ms (four windows of 16 ms make 64) */
	d = (struct a8_dcvs){ .cur = 10, .top = 18, .floor = 10, .rest = 3 };
	assert(run(&d, 16 * MS, 0, true) == 18);        /* (one window over 85 % is enough by itself) */
	/* without work for 80 ms: rest; the floor is not kept then */
	d = (struct a8_dcvs){ .cur = 12, .top = 18, .floor = 10, .rest = 3 };
	for (int i = 0; i < 4; i++) {
		assert(run(&d, 0, 0, false) == 12);
	}
	assert(run(&d, 0, 0, false) == 3 && d.rests == 1);
	/* below rest it stays where it is */
	d = (struct a8_dcvs){ .cur = 2, .top = 18, .floor = 10, .rest = 3 };
	for (int i = 0; i < 8; i++) {
		assert(run(&d, 0, 0, false) == 2);
	}
	/* a top under the floor: the top is the floor */
	d = (struct a8_dcvs){ .cur = 3, .top = 5, .floor = 10, .rest = 3 };
	assert(run(&d, 1 * MS, 1 * MS, false) == 5);
	assert(run(&d, 15 * MS, 30 * MS, false) == 5);
	/* nothing measured: nothing changes; busy over the window counts as the window */
	d = (struct a8_dcvs){ .cur = 10, .top = 18, .floor = 10, .rest = 3 };
	assert(a8_dcvs_window(&d, mhz, 0, 5 * MS, 5 * MS, true) == 10);
	assert(a8_dcvs_window(&d, mhz, W, 40 * MS, 1 * MS, false) == 18);
	/* a level for every clock up to the top, and the top past it */
	assert(a8_dcvs_level_for(mhz, 18, 0) == 1 && a8_dcvs_level_for(mhz, 18, 578000) == 10);
	assert(a8_dcvs_level_for(mhz, 18, 578001) == 11 && a8_dcvs_level_for(mhz, 12, 5000000) == 12);
	/* woken in the middle of a window by work after a gap: up to the floor, nothing else */
	d = (struct a8_dcvs){ .cur = 3, .top = 18, .floor = 10, .rest = 3, .idle_ns = 200 * MS };
	assert(a8_dcvs_woken(&d) == 10 && d.idle_ns == 0);
	d.cur = 12;
	assert(a8_dcvs_woken(&d) == 12);
	d = (struct a8_dcvs){ .cur = 3, .top = 5, .floor = 10, .rest = 3 };
	assert(a8_dcvs_woken(&d) == 5);
	puts("a840_dcvs: floor while frames come, frame and busy rules, slow way down, rest, top and wake OK");
	return 0;
}
