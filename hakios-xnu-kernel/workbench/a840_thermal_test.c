/* No hardware or firmware required: use the same state machine as the A840 driver. */
#include <assert.h>
#include <stdio.h>
#include "board/a840_thermal.h"
#include "board/thermal_guard.h"

static void
ack_headers(void)
{
	const uint32_t vote = (7u << 20) | (4u << 8) | 30u;
	const uint32_t ack = (1u << 16) | (3u << 8);
	assert(a8_vote_ack_matches(ack, vote, vote));
	assert(a8_vote_ack_matches(ack, vote | (1u << 19), vote));
	assert(!a8_vote_ack_matches(ack, vote ^ (1u << 20), vote));
	assert(!a8_vote_ack_matches(ack, vote ^ 1u, vote));
	assert(!a8_vote_ack_matches(ack, vote ^ (1u << 8), vote));
	assert(!a8_vote_ack_matches(ack - (1u << 8), vote, vote));
	assert(!a8_vote_ack_matches(ack ^ (1u << 16), vote, vote));
}

static void
guard_checks(void)
{
	struct th_guard g = { 0 };
	assert(!th_guard_check(&g, TH_GUARD_START_US - 1));
	assert(th_guard_check(&g, TH_GUARD_START_US));
	uint64_t t = TH_GUARD_START_US;
	th_guard_sample(&g, t, 1008, true, true);
	assert(th_guard_check(&g, t)); /* no gauge */
	th_guard_gauge(&g, t, TH_GUARD_BATTERY - 10);
	assert(!th_guard_check(&g, t));
	th_guard_sample(&g, t += 250000, 713, true, true);
	th_guard_sample(&g, t += 250000, TH_GUARD_HOT, true, true);
	th_guard_sample(&g, t += 250000, TH_GUARD_HOT + 1, true, true);
	assert(!th_guard_check(&g, t));
	th_guard_sample(&g, t += 250000, TH_GUARD_HOT - 1, true, true);
	assert(!th_guard_check(&g, t)); /* (below the line: the count starts again) */
	th_guard_sample(&g, t += 250000, TH_GUARD_HOT, true, true);
	th_guard_sample(&g, t += 250000, TH_GUARD_HOT, true, true);
	th_guard_sample(&g, t += 250000, TH_GUARD_HOT, true, true);
	th_guard_sample(&g, t += 250000, 530, true, true);
	assert(th_guard_check(&g, t)); /* alarm survives cooling before the next loader poll */
	g = (struct th_guard){ 0 };
	th_guard_gauge(&g, t, 3200);
	th_guard_sample(&g, t, 550, true, true);
	th_guard_sample(&g, t + 250000, 510, false, true);
	assert(!th_guard_check(&g, t + TH_GUARD_STALE_US - 1));
	assert(th_guard_check(&g, t + TH_GUARD_STALE_US));
	th_guard_sample(&g, t + TH_GUARD_STALE_US, 550, true, true);
	assert(th_guard_check(&g, t + TH_GUARD_STALE_US));
	g = (struct th_guard){ 0 };
	th_guard_gauge(&g, t, 3200);
	th_guard_sample(&g, t, -2730, false, true);
	assert(th_guard_check(&g, t + TH_GUARD_STALE_US));
	g = (struct th_guard){ 0 };
	th_guard_gauge(&g, t, 3200);
	th_guard_sample(&g, t, 600, true, false);
	assert(th_guard_check(&g, t));
	g = (struct th_guard){ 0 };
	th_guard_gauge(&g, t, 3200);
	t += TH_GUARD_GAUGE_US;
	th_guard_sample(&g, t, 600, true, true);
	assert(!th_guard_check(&g, t - 1));
	assert(th_guard_check(&g, t));
	th_guard_gauge(&g, t, 3200);
	assert(th_guard_check(&g, t));
	g = (struct th_guard){ 0 };
	th_guard_sample(&g, t, 600, true, true);
	th_guard_gauge(&g, t, TH_GUARD_BATTERY);
	th_guard_gauge(&g, t + 1, TH_GUARD_BATTERY - 100);
	assert(th_guard_check(&g, t + 1));
}

int
main(void)
{
	const uint32_t expected[] = { 5, 4,4,4,4,4,4, 3,3,3,3,3,3, 2,2,2,2,2, 1 };
	for (uint32_t i = 0; i <= 18; i++) {
		assert(a8_thermal_cap(i, 18, A8_THERMAL_MAX_OPP) == expected[i]);
	}
	assert(a8_thermal_cap(0, 0, A8_THERMAL_MAX_OPP) == 1);
	assert(a8_thermal_cap(19, 18, A8_THERMAL_MAX_OPP) == 1);
	/* gpu_max=10 (578 MHz): every step of the 18 lower than the one before or the same, none above 9, none at 0 */
	const uint32_t expected10[] = { 10, 9,9,9, 8,8, 7,7, 6,6, 5,5,5, 4,4, 3,3, 2, 1 };
	for (uint32_t i = 0; i <= 18; i++) {
		assert(a8_thermal_cap(i, 18, A8_THERMAL_TOP_OPP) == expected10[i]);
	}
	{
		struct a8_thermal s = { .ceiling = 10, .confirmed = 10 };
		for (uint32_t i = 0; i <= 18; i++) {
			uint32_t target = a8_thermal_request(&s, i, 18, true, false, i * 250000u);
			if (target) {
				assert(target < s.confirmed);
				a8_thermal_result(&s, target, true, i * 250000u);
			}
			assert(s.confirmed == expected10[i]);
		}
	}
	for (uint32_t ceiling = 1; ceiling <= 5; ceiling++) {
		struct a8_thermal s = { .ceiling = ceiling, .confirmed = ceiling };
		for (uint32_t i = 0; i <= 18; i++) {
			uint32_t target = a8_thermal_request(&s, i, 18, true, false, i * 250000u);
			if (target) {
				assert(target < s.confirmed && target <= ceiling);
				a8_thermal_result(&s, target, true, i * 250000u);
			}
			assert(s.confirmed == (expected[i] < ceiling ? expected[i] : ceiling));
		}
	}
	struct a8_thermal s = { .ceiling = 3, .confirmed = 3 };
	assert(a8_thermal_request(&s, 18, 18, true, false, 0) == 1);
	assert(a8_thermal_request(&s, 0, 18, false, false, 0) == 1);
	a8_thermal_result(&s, 1, true, 0);
	assert(!a8_thermal_request(&s, 0, 18, true, true, 0));
	assert(!a8_thermal_request(&s, 0, 18, false, false, 1900000));
	assert(!a8_thermal_request(&s, 0, 18, true, true, 2000000));
	assert(!a8_thermal_request(&s, 0, 18, true, true, 3999999));
	assert(a8_thermal_request(&s, 0, 18, true, true, 4000000) == 2);
	a8_thermal_result(&s, 2, true, 4000000);
	assert(!a8_thermal_request(&s, 0, 18, true, true, 4100000));
	assert(a8_thermal_request(&s, 0, 18, true, true, 6100000) == 3);
	a8_thermal_result(&s, 3, true, 6100000);
	assert(!a8_thermal_request(&s, 0, 18, true, true, 9000000));

	/* A lost ACK, even on recovery, never counts as a successful change. */
	s = (struct a8_thermal){ .ceiling = 5, .confirmed = 1 };
	a8_thermal_result(&s, 2, false, 0);
	assert(!s.confirmed && !a8_thermal_request(&s, 0, 18, true, true, 999999));
	assert(a8_thermal_request(&s, 0, 18, true, true, 1000000) == 1);
	struct a8_thermal recovered = s;
	a8_thermal_result(&recovered, 1, true, 1000000);
	assert(!a8_thermal_request(&recovered, 0, 18, true, true, 2000000));
	assert(!a8_thermal_request(&recovered, 0, 18, true, true, 5000000));
	a8_thermal_result(&s, 1, false, 1000000);
	assert(a8_thermal_request(&s, 18, 18, true, false, 2000000) == 1);
	a8_thermal_result(&s, 1, false, 2000000);
	assert(!s.confirmed && !a8_thermal_request(&s, 18, 18, true, false, 9000000));
	ack_headers();
	guard_checks();
	puts("a840_thermal: caps, hysteresis, missing sensors, ACKs and exit guard OK");
	return 0;
}
