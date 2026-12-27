/*
 * Adreno 840 frequency by load (gpu_dcvs=1, with gpu_thermal=1): which OPP the GPU should run at, every
 * A8_DCVS_TICK_MS, from what it did in that window. No hardware here; board/adreno840.c measures and votes.
 *
 * The shape is iOS's: while frames come (a submission without a gap of A8_DCVS_IDLE_NS), the GPU runs at no less
 * than a floor that keeps the UI smooth (gpu_dcvs_floor, default 578 MHz: v98 at 578 had less than half the long
 * frames of 342); with nothing to draw it rests low. Above the floor the rules are Android's devfreq/KGSL ones
 * (data-a-live 0198 on this phone):
 *   - the clock that would have kept the window half busy, or would have run its longest submission in
 *     A8_DCVS_FRAME_NS (a 120 Hz frame) -- whichever is higher -- is reached at once, with 10 % more. (v99 first
 *     tried half a frame: 80 to 160 such steps up every 10 s, the GPU sensors at 65-69 C and the chip 3-5 C
 *     hotter than at a fixed 578 MHz, and twice the long frames -- the clock went up after the slow submission);
 *   - a window over 85 % busy, or busy without a break for A8_DCVS_SATURATED_NS: the top;
 *   - down one OPP only after A8_DCVS_DOWN_WINDOWS active windows in a row (one more right after a step up)
 *     that each needed at most 0.8 x the next lower OPP; never below the floor while frames come;
 *   - A8_DCVS_IDLE_NS without work: the rest OPP.
 * The thermal cap (a840_thermal.h) is applied over all of it by the caller.
 * OPPs are one-based, as in a8_gpu_opps; `mhz[i]` is OPP i + 1's clock.
 */
#ifndef HAKIOS_A840_DCVS_H
#define HAKIOS_A840_DCVS_H

#include <stdbool.h>
#include <stdint.h>

#define A8_DCVS_TICK_MS         16u
#define A8_DCVS_REST_OPP        3u              /* 222 MHz: the DT's qcom,initial-pwrlevel */
#define A8_DCVS_FLOOR_OPP       10u             /* 578 MHz while frames come (gpu_dcvs_floor) */
#define A8_DCVS_TOP_OPP         18u             /* 1200 MHz: the highest gpu_max takes with gpu_dcvs=1 */
#define A8_DCVS_IDLE_NS         80000000ull     /* KGSL's idle timeout */
#define A8_DCVS_SATURATED_NS    50000000ull     /* KGSL's busy ceiling */
#define A8_DCVS_FRAME_NS        8333333ull      /* a submission should take no longer than a 120 Hz frame */
#define A8_DCVS_DOWN_WINDOWS    4u

struct a8_dcvs {
	uint32_t cur, top, floor, rest;         /* the OPP voted now, the highest, the one while frames come, at rest */
	uint32_t down, hold;                    /* windows in a row that wanted less; one more after a step up */
	uint64_t run_ns, idle_ns;               /* busy without a break; without work */
	uint32_t ups_busy, ups_frame, ups_full, rests;  /* why it went up (or to rest), for the log */
};

/* The lowest OPP up to `top` whose clock is at least `khz` (`top` when none is). */
static inline uint32_t
a8_dcvs_level_for(const uint32_t *mhz, uint32_t top, uint64_t khz)
{
	uint32_t l = 1;

	while (l < top && (uint64_t)mhz[l - 1u] * 1000u < khz) {
		l++;
	}
	return l;
}

/*
 * One window of `ns`: `busy_ns` of it the GPU worked (the submissions that finished in it), the longest of them
 * `longest_ns`, `pending` whether one is still running. Returns the OPP wanted (cur: no change); the caller
 * votes it and calls a8_dcvs_moved() once the firmware has taken it.
 */
static inline uint32_t
a8_dcvs_window(struct a8_dcvs *d, const uint32_t *mhz, uint64_t ns, uint64_t busy_ns, uint64_t longest_ns, bool pending)
{
	if (!ns || !d->cur || d->cur > d->top) {
		return d->cur;
	}
	if (busy_ns > ns) {
		busy_ns = ns;                   /* (a long submission that finished in this window) */
	}
	const bool active = busy_ns || longest_ns || pending;
	const uint32_t floor = d->floor < d->top ? d->floor : d->top;
	const uint64_t khz = (uint64_t)mhz[d->cur - 1u] * 1000u;
	uint32_t want = d->cur;

	d->run_ns = busy_ns * 100u >= ns * 95u ? d->run_ns + ns : 0;
	if (!active) {
		d->idle_ns += ns;
		d->down = 0;
		if (d->idle_ns >= A8_DCVS_IDLE_NS && d->cur > d->rest) {
			d->rests++;
			want = d->rest;
		}
		return want;
	}
	d->idle_ns = 0;
	const uint64_t need_busy = busy_ns * khz * 2u / ns;
	const uint64_t need_frame = longest_ns * khz / A8_DCVS_FRAME_NS;
	const uint64_t need = need_busy > need_frame ? need_busy : need_frame;
	const uint32_t up = a8_dcvs_level_for(mhz, d->top, need * 11u / 10u);

	if (busy_ns * 100u > ns * 85u || d->run_ns >= A8_DCVS_SATURATED_NS || longest_ns >= A8_DCVS_SATURATED_NS) {
		want = d->top;
		d->ups_full += want > d->cur;
	} else if (up > d->cur) {
		want = up;
		if (need_frame > need_busy) {
			d->ups_frame++;
		} else {
			d->ups_busy++;
		}
	} else if (d->cur > floor && need * 10u <= (uint64_t)mhz[d->cur - 2u] * 1000u * 8u) {
		if (++d->down >= A8_DCVS_DOWN_WINDOWS + d->hold) {
			want = d->cur - 1u;
		}
	} else {
		d->down = 0;
	}
	if (want < floor) {
		want = floor;                   /* frames come: never below the floor (from rest: straight to it) */
	}
	return want;
}

/* The firmware took `opp`. */
static inline void
a8_dcvs_moved(struct a8_dcvs *d, uint32_t opp)
{
	d->hold = opp > d->cur ? 1u : 0u;
	d->down = 0;
	d->cur = opp;
}

/*
 * Woken by work after a gap, in the middle of a window: up to the floor at once, nothing else -- a window that
 * short says nothing about the load (one submission that ends in it would read as all of it busy).
 */
static inline uint32_t
a8_dcvs_woken(struct a8_dcvs *d)
{
	const uint32_t floor = d->floor < d->top ? d->floor : d->top;

	d->idle_ns = 0;
	return d->cur < floor ? floor : d->cur;
}

#endif
