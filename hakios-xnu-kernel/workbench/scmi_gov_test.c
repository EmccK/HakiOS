/* No hardware or firmware required: the SCMI CPU frequency-by-load rules (board/scmi_gov.h) on made-up looks. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "board/scmi_gov.h"

/* Pandora's domain 0 (cores 0-5), as its firmware describes it (data-a-live pandora_cpu.c), in kHz */
static const uint32_t khz0[28] = { 384000, 537600, 691200, 787200, 883200, 998400, 1113600, 1228800, 1324800, 1440000,
	1555200, 1670400, 1785600, 1900800, 1996800, 2112000, 2227200, 2361600, 2496000, 2611200, 2745600, 2899200, 3033600,
	3187200, 3302400, 3398400, 3513600, 3628800 };

static void
domain0(struct scmi_gov *g, uint32_t level)
{
	memset(g, 0, sizeof(*g));
	memcpy(g->khz, khz0, sizeof(khz0));
	g->low = 0;
	g->hint = 11;
	g->top = 27;
	g->level = level;
}

int
main(void)
{
	struct scmi_gov g;

	/* idle and nothing on the screen moving: down to the lowest, but only at the fourth look */
	domain0(&g, 27);
	assert(scmi_gov_look(&g, 0, false, 27) == 27);
	assert(scmi_gov_look(&g, 0, false, 27) == 27);
	assert(scmi_gov_look(&g, 0, false, 27) == 27);
	assert(scmi_gov_look(&g, 0, false, 27) == 0);
	assert(g.downs == 1 && g.ups == 0);
	/* a touch: at once to the level the loader left (1.67 GHz), however idle */
	assert(scmi_gov_look(&g, 0, true, 27) == 11);
	/* frames at half the look, or 80 %, at 1.67 GHz: 1.25 x of it fits 1.67: no change */
	assert(scmi_gov_look(&g, 50, true, 27) == 11);
	assert(scmi_gov_look(&g, 80, true, 27) == 11);
	/* 85 %: 1.25 x 0.85 x 1670.4 = 1774.8 MHz: the next level, at once */
	assert(scmi_gov_look(&g, 85, true, 27) == 12);
	/* nearly always busy: at least twice the clock (3571.2 MHz): level 27 */
	assert(scmi_gov_look(&g, 95, true, 27) == 27);
	/* the thermal cap at 11: down at once, and the looks that wanted more are counted */
	assert(scmi_gov_look(&g, 95, true, 11) == 11);
	assert(g.held == 1);
	assert(scmi_gov_look(&g, 100, true, 11) == 11);
	assert(g.held == 2);
	/* the cap lifted: up again at once (twice 1670.4: 3398.4 MHz) */
	assert(scmi_gov_look(&g, 100, true, 27) == 25);
	/* down to the most of four looks that wanted less (12, 14, 13, 11 -> 14) */
	domain0(&g, 25);
	assert(scmi_gov_look(&g, 40, true, 27) == 25);   /* 0.5 x 3398.4 = 1699 MHz: 12 */
	assert(scmi_gov_look(&g, 46, true, 27) == 25);   /* 1954 MHz: 14 */
	assert(scmi_gov_look(&g, 44, true, 27) == 25);   /* 1869 MHz: 13 */
	assert(scmi_gov_look(&g, 10, true, 27) == 14);   /* the floor: 11; the most of the four: 14 */
	/* a look that wants the same level in between starts the count again */
	domain0(&g, 25);
	assert(scmi_gov_look(&g, 10, false, 27) == 25);
	assert(scmi_gov_look(&g, 10, false, 27) == 25);
	assert(scmi_gov_look(&g, 78, false, 27) == 25);  /* 0.78 x 1.25 x 3398.4 = 3313 MHz: 25 */
	assert(scmi_gov_look(&g, 10, false, 27) == 25);
	assert(scmi_gov_look(&g, 10, false, 27) == 25);
	assert(scmi_gov_look(&g, 10, false, 27) == 25);
	assert(scmi_gov_look(&g, 10, false, 27) == 1);   /* 1.25 x 0.1 x 3398.4 = 425 MHz: 537.6, level 1 */
	/* a cap under the interface's floor: the cap wins */
	domain0(&g, 27);
	assert(scmi_gov_look(&g, 0, true, 6) == 6);
	/* busy over 100 % (a look shorter than the idle time read): taken as 100 */
	domain0(&g, 0);
	assert(scmi_gov_look(&g, 250, false, 27) == 3);  /* twice 384 MHz: 787.2, level 3 */
	printf("scmi_gov_test: passed\n");
	return 0;
}
