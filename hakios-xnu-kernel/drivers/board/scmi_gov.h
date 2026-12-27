/*
 * CPU frequency by load for SCMI performance domains (scmi_gov=1, with scmi_perf=2 thermal=2): which level a domain
 * should run at, every look of board/cpufreq.c's park thread (PARK_MS), from how busy its busiest core was. No
 * hardware here; board/scmi_perf.c measures nothing itself, it takes the looks and sets the levels.
 *
 * The rules are Linux schedutil's and walt's, as data-a-live 0201-0204 ran them on this phone, and as board/cpufreq.c's
 * EPSS governor runs them:
 *   - the level that gives 1.25 x what the busiest core used at the level it had (schedutil: next = 1.25 x busy x
 *     current); a core busy SCMI_GOV_HISPEED_PCT of the look or more: at least twice the clock (walt's hispeed jump);
 *   - up at once; down only after SCMI_GOV_DOWN_LOOKS looks in a row wanted less, to the most any of them wanted;
 *   - while the interface moves (a touch or a frame shown in the last GOV_HINT_MS: board/cpufreq.c) never below
 *     `hint`, the level the boot loader left the domain at (1.67 / 1.75 GHz on Pandora: the thermal floor every
 *     scroll test from v97 to v99 ran at after its first 25 s, at 105-110 frames a second); otherwise down to `low`;
 *   - never above `cap`, the thermal row (board/thermal.c); over it: down at once.
 * Levels are the firmware's indices; `khz[i]` is level i's clock.
 */
#ifndef HAKIOS_SCMI_GOV_H
#define HAKIOS_SCMI_GOV_H

#include <stdbool.h>
#include <stdint.h>

#define SCMI_GOV_LEVELS         32u
#define SCMI_GOV_HEADROOM_PCT   125u
#define SCMI_GOV_HISPEED_PCT    90u
#define SCMI_GOV_DOWN_LOOKS     4u

struct scmi_gov {
	uint32_t khz[SCMI_GOV_LEVELS];
	uint32_t low, hint, top;                /* the lowest it asks for, the lowest while the interface moves, the highest */
	uint32_t level;                         /* asked for now */
	uint32_t down_looks, down_most;         /* looks in a row that wanted less, and the most of them */
	uint32_t ups, downs, held;              /* for the log: changes, and looks the cap kept it lower than wanted */
};

/*
 * One look: `busy` the busiest core's share of it in percent, `moving` whether the interface moved, `cap` the thermal
 * row. Returns the level to ask for (`level`: no change) and takes it as asked; the caller sets it.
 */
static inline uint32_t
scmi_gov_look(struct scmi_gov *g, uint32_t busy, bool moving, uint32_t cap)
{
	uint64_t need = (uint64_t)g->khz[g->level] * (busy > 100u ? 100u : busy) * SCMI_GOV_HEADROOM_PCT / 10000u;
	uint32_t floor, want, free_want;

	cap = cap > g->top ? g->top : cap < g->low ? g->low : cap;
	floor = moving ? g->hint : g->low;
	floor = floor > cap ? cap : floor < g->low ? g->low : floor;
	if (busy >= SCMI_GOV_HISPEED_PCT && need < 2ull * g->khz[g->level]) {
		need = 2ull * g->khz[g->level];
	}
	for (free_want = floor; free_want < g->top && g->khz[free_want] < need; free_want++) {
	}
	want = free_want > cap ? cap : free_want;
	g->held += free_want > cap;
	if (g->level > cap || want > g->level) {
		/* (over the cap, or wanting more: at once) */
	} else if (want < g->level) {
		g->down_most = g->down_looks == 0 || want > g->down_most ? want : g->down_most;
		if (++g->down_looks < SCMI_GOV_DOWN_LOOKS) {
			return g->level;
		}
		want = g->down_most;
	} else {
		g->down_looks = 0;
		return g->level;
	}
	g->down_looks = 0;
	g->ups += want > g->level;
	g->downs += want < g->level;
	g->level = want;
	return want;
}

#endif /* HAKIOS_SCMI_GOV_H */
