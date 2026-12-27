/* Guard for short, supervised Pandora tests. One thermal writer and one gauge writer;
 * the loader polls independently of either and of user space. */
#ifndef HAKIOS_THERMAL_GUARD_H
#define HAKIOS_THERMAL_GUARD_H

#include <stdbool.h>
#include <stdint.h>

#define TH_GUARD_START_US 45000000ull
#define TH_GUARD_STALE_US 3000000ull
#define TH_GUARD_GAUGE_US 15000000ull   /* three nominal BQ27z561 polling intervals */
/* the run ends at the levels Android on this phone takes for severe (dumpsys thermalservice, HAL thresholds): CPU/GPU 105 C;
 * the battery at 45 C, where the charger stops charging (JEITA) and before Android's skin limit (48 C) -- the skin itself is
 * not seen here (12-24, the user: Android's own limits; the run has its time limit besides) */
#define TH_GUARD_HOT 1050              /* tenths of a degree, three samples in a row */
#define TH_GUARD_BATTERY 4500          /* hundredths */

struct th_guard {
	uint64_t last_good_us, gauge_us;
	const char *alarm, *gauge_alarm;
	unsigned hot;
};

static inline void
th_guard_sample(struct th_guard *g, uint64_t now, int32_t hottest, bool valid, bool gpu_ok)
{
	uint64_t last = __atomic_load_n(&g->last_good_us, __ATOMIC_RELAXED);
	if (__atomic_load_n(&g->alarm, __ATOMIC_RELAXED)) {
		return;
	}
	if (hottest >= TH_GUARD_HOT) {
		g->hot++;
	} else if (valid) {
		g->hot = 0;
	}
	const char *reason = 0;
	if (g->hot >= 3) {
		reason = "thermal guard: sustained TSENS >= 105 C\n";
	} else if (!gpu_ok) {
		reason = "thermal guard: GPU unavailable or votes failed\n";
	} else if (last && now >= last && now - last >= TH_GUARD_STALE_US) {
		reason = "thermal guard: prolonged sensor or polling gap\n";
	} else if (valid || !last) {
		/* The first look starts the silence timer even if no sensor ever answers. */
		__atomic_store_n(&g->last_good_us, now, __ATOMIC_RELEASE);
	}
	if (reason) {
		__atomic_store_n(&g->alarm, reason, __ATOMIC_RELEASE);
	}
}

/* Raw gauge only: a loader cache or another power source cannot refresh this heartbeat. */
static inline void
th_guard_gauge(struct th_guard *g, uint64_t now, int32_t hundredths)
{
	uint64_t last = __atomic_load_n(&g->gauge_us, __ATOMIC_RELAXED);
	if (hundredths >= TH_GUARD_BATTERY || hundredths < -4000) {
		__atomic_store_n(&g->gauge_alarm, "thermal guard: battery >= 45 C or invalid\n", __ATOMIC_RELEASE);
	} else if (last && now >= last && now - last >= TH_GUARD_GAUGE_US) {
		__atomic_store_n(&g->gauge_alarm, "thermal guard: delayed battery report\n", __ATOMIC_RELEASE);
	} else {
		__atomic_store_n(&g->gauge_us, now, __ATOMIC_RELEASE);
	}
}

static inline const char *
th_guard_check(const struct th_guard *g, uint64_t now)
{
	const char *reason = __atomic_load_n(&g->alarm, __ATOMIC_ACQUIRE);
	uint64_t last = __atomic_load_n(&g->last_good_us, __ATOMIC_ACQUIRE);
	if (reason) {
		return reason;
	}
	reason = __atomic_load_n(&g->gauge_alarm, __ATOMIC_ACQUIRE);
	uint64_t gauge = __atomic_load_n(&g->gauge_us, __ATOMIC_ACQUIRE);
	if (reason) {
		return reason;
	}
	if (gauge && now >= gauge && now - gauge >= TH_GUARD_GAUGE_US) {
		return "thermal guard: stale battery report\n";
	}
	if (last && now >= last && now - last >= TH_GUARD_STALE_US) {
		return "thermal guard: no recent complete sensor poll\n";
	}
	if (now >= TH_GUARD_START_US && (!last || !gauge)) {
		return "thermal guard: no active limiter or battery report\n";
	}
	return 0;
}

#endif
