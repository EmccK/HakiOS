/* Adreno 840 thermal policy. OPPs are one-based; zero means no new vote. */
#ifndef HAKIOS_A840_THERMAL_H
#define HAKIOS_A840_THERMAL_H

#include <stdbool.h>
#include <stdint.h>

#define A8_THERMAL_MAX_OPP 5u           /* 342 MHz: the default ceiling (gpu_max) */
#define A8_THERMAL_TOP_OPP 10u          /* 578 MHz: the highest gpu_max takes (this phone ran there before v65) */
#define A8_THERMAL_COOL_US 2000000u
#define A8_THERMAL_RETRY_US 1000000u
#define A8_THERMAL_FAILURES 3u

/* A Gen8 ACK echoes the whole command header (the firmware may set bit 19). */
static inline bool
a8_vote_ack_matches(uint32_t header, uint32_t echoed, uint32_t sent)
{
	return ((header >> 16) & 0xfu) == 1u && ((header >> 8) & 0xffu) >= 3u &&
	       (echoed & ~(1u << 19)) == sent;
}

struct a8_thermal {
	uint32_t ceiling, confirmed;    /* confirmed == 0: the last request may have timed out */
	uint32_t failures;
	uint64_t recover_at, retry_at;
};

/*
 * The OPP a thermal step allows, from `top` (step 0) down to 1 (step `most`). With top 5, on pandora:
 * steps 0 / 1..6 / 7..12 / 13..17 / 18 give 5 / 4 / 3 / 2 / 1. A higher top spreads the same way over
 * more OPPs (top 10: step 1 gives 9, step 8 gives 6). No usable scale: stay low.
 */
static inline uint32_t
a8_thermal_cap(uint32_t step, uint32_t most, uint32_t top)
{
	if (!most || step >= most || top <= 1u) {
		return 1;
	}
	if (!step) {
		return top;
	}
	return top - 1u - (uint32_t)((uint64_t)(top - 2u) * (step - 1u) / most);
}

static inline uint32_t
a8_thermal_request(struct a8_thermal *s, uint32_t step, uint32_t most, bool valid, bool cool, uint64_t now)
{
	if (!s->ceiling || s->failures >= A8_THERMAL_FAILURES || now < s->retry_at) {
		return 0;
	}
	/* Even a lost ACK on an up-vote leaves the hardware state unknown. Retry only OPP 1,
	 * and never resume boosting in this boot after a failed transaction. A ceiling of 5 or
	 * less keeps the 342 MHz scale (clamped to it); a higher one spreads the steps from itself. */
	uint32_t top = s->ceiling > A8_THERMAL_MAX_OPP ? s->ceiling : A8_THERMAL_MAX_OPP;
	uint32_t target = valid && !s->failures ? a8_thermal_cap(step, most, top) : 1u;
	if (target > s->ceiling) {
		target = s->ceiling;
	}
	if (!s->confirmed || target <= s->confirmed || !cool) {
		s->recover_at = 0;
		return !s->confirmed || target < s->confirmed ? target : 0;
	}
	/* Recover at most one OPP per continuous cool interval, independent of the poll rate. */
	if (!s->recover_at) {
		s->recover_at = now + A8_THERMAL_COOL_US;
	}
	return now >= s->recover_at ? s->confirmed + 1u : 0;
}

static inline void
a8_thermal_result(struct a8_thermal *s, uint32_t requested, bool ack, uint64_t now)
{
	s->recover_at = 0;
	s->confirmed = ack ? requested : 0;
	if (!ack) {
		s->failures++;
		s->retry_at = now + A8_THERMAL_RETRY_US;
	}
}

#endif
