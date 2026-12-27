/*
 * SM8845 CPU performance over SCMI.
 * Transport adapted from hakios-sm8845 (805567b), macan power driver.
 * The firmware owns the clocks and its own (LMh) limits; it clamps every level asked for to them.
 *
 *   scmi_perf=1   the levels and limits are logged, nothing changed (thermal=2 is given no domain)
 *   scmi_perf=2   each domain is also asked for its highest level (the UI is drawn by the CPUs);
 *                 the level it was found at stays the floor that thermal=2 holds it back to
 *
 *   scmi_boot_cap=1   Pandora only: start eight indexed levels below each top, bounded by its floor.
 *                     Experimental CPU-only hold for supervised thermal=2 gpu_thermal=1 boots.
 *
 *   scmi_gov=1        Pandora only, with scmi_perf and thermal both at 2: each domain's level by its load (board/scmi_gov.h),
 *                     looked at with every look of board/cpufreq.c's park thread; the thermal row is only its ceiling.
 *                     Each domain's levels are read from the firmware (PERFORMANCE_DESCRIBE_LEVELS, 4.0: the
 *                     indicative frequency); a domain whose table does not end at its sustained frequency, or that
 *                     has no fast channel, is left as before. A domain is MPIDR's cluster (Aff2): on Pandora 0 is
 *                     cores 0-5 (the loader's core 0 too), 1 cores 6-7. Every 10 s a line "scmi-gov: domain N: ...".
 *
 * Each domain's attributes (PERFORMANCE_DOMAIN_ATTRIBUTES) are logged: whether this agent may set its
 * level and its limits, whether it has fast channels, its sustained frequency.
 *
 * board/thermal.c uses hakios_scmi_perf_domain() and hakios_scmi_perf_set() when the SoC has no EPSS.
 */
#include <kern/clock.h>
#include <kern/locks.h>
#include <libkern/libkern.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>

#include "kernel.h"
#include "cache.h"
#include "board.h"
#include "log.h"
#include "thermal_core.h"
#include "scmi_gov.h"
#include <sys/systm.h>

#define SCMI_SHMEM_SIZE 0x80UL
#define SCMI_MAILBOX_SIZE 0x1000UL
#define SCMI_WORDS        ((SCMI_SHMEM_SIZE - 0x1c) / 4)
#define SCMI_PERF               0x13
#define SCMI_VERSION            0x0
#define SCMI_ATTRIBUTES         0x1
#define SCMI_PERF_DOMAIN_ATTRIBUTES 0x3
#define SCMI_PERF_DESCRIBE_LEVELS   0x4
#define SCMI_PERF_LIMITS_GET    0x6
#define SCMI_PERF_LEVEL_SET     0x7
#define SCMI_PERF_LEVEL_GET     0x8
#define SCMI_PERF_DESCRIBE_FASTCHANNEL 0xb
#define SCMI_DOMAINS_MAX  4
#define SCMI_FC_PA_LIMIT  0x800000000ULL

static vm_offset_t scmi_shmem, scmi_mailbox;
static vm_offset_t scmi_fc[SCMI_DOMAINS_MAX], scmi_fc_db[SCMI_DOMAINS_MAX];
static uint32_t scmi_fc_db_set[SCMI_DOMAINS_MAX], scmi_fc_db_keep[SCMI_DOMAINS_MAX];
static uint32_t scmi_token, scmi_doorbell;
static unsigned scmi_domains;                   /* domains with their level, limits and level indexing known */
static unsigned scmi_handed;                    /* of those, the ones thermal=2 may set: scmi_perf=2's, once raised */
static int scmi_boot; /* handed to thermal after init: 0 off, positive CPU hold, -1 unconfirmed */
static uint32_t scmi_found[SCMI_DOMAINS_MAX], scmi_top[SCMI_DOMAINS_MAX], scmi_now[SCMI_DOMAINS_MAX];
static uint32_t scmi_floor[SCMI_DOMAINS_MAX];   /* the level found, or the firmware's lowest if that is higher */
static uint32_t scmi_low[SCMI_DOMAINS_MAX];     /* the firmware's lowest (scmi_gov=1 goes down to it) */
static uint32_t scmi_sustained_khz[SCMI_DOMAINS_MAX];
static LCK_GRP_DECLARE(scmi_lock_group, "hakios-scmi-perf");
static LCK_MTX_DECLARE(scmi_lock, &scmi_lock_group);   /* one message on the channel at a time */

static volatile uint32_t *
scmi_word(unsigned offset)
{
	return (volatile uint32_t *)(scmi_shmem + offset);
}

static void
scmi_ring(void)
{
	hakios_barrier();
	/* (SM8850 qcom,cpucp-v2 expects token | 1; bit 0 set is also valid for SM8845) */
	*(volatile uint32_t *)(scmi_mailbox + scmi_doorbell) = (scmi_token & 0x3ffu) | 1u;
	hakios_barrier();
}

static void
scmi_fc_write(unsigned domain, uint32_t level)
{
	*(volatile uint32_t *)scmi_fc[domain] = level;
	hakios_barrier();
	if (scmi_fc_db[domain] != 0) {
		uint32_t keep = *(volatile uint32_t *)scmi_fc_db[domain] & scmi_fc_db_keep[domain];
		*(volatile uint32_t *)scmi_fc_db[domain] = keep | scmi_fc_db_set[domain];
		hakios_barrier();
	}
}

/*
 * One SCMI message of the performance protocol. Returns the SCMI status (0: success), or -100 and
 * below when the channel did not answer; `out` gets the answer's words after the status. -100: nothing
 * was sent (the channel was not free); -101 and below: sent, and the answer not there or not readable.
 */
static int
scmi_query(uint32_t message, const uint32_t *in, unsigned nin, uint32_t *out, unsigned nout, unsigned *nanswer)
{
	uint32_t header, length;
	unsigned i, words;

	for (i = 0; i < 1000 && !(*scmi_word(0x4) & 1); i++) {
		delay_for_interval(10, NSEC_PER_USEC);
	}
	if (nin > SCMI_WORDS || !(*scmi_word(0x4) & 1)) {
		return -100;
	}
	header = ((++scmi_token & 0x3ff) << 18) | (SCMI_PERF << 10) | message;
	*scmi_word(0x4) = 0;
	*scmi_word(0x10) = 0;
	*scmi_word(0x14) = 4 + 4 * nin;
	*scmi_word(0x18) = header;
	for (i = 0; i < nin; i++) {
		*scmi_word(0x1c + 4 * i) = in[i];
	}
	scmi_ring();
	for (i = 0; i < 5000 && !(*scmi_word(0x4) & 1); i++) {
		delay_for_interval(10, NSEC_PER_USEC);
	}
	if (!(*scmi_word(0x4) & 1)) {
		return -101;
	}
	if (*scmi_word(0x4) & 2) {
		return -102;
	}
	if (((*scmi_word(0x18) >> 18) & 0x3ffu) != (scmi_token & 0x3ffu)) {
		return -103;
	}
	length = *scmi_word(0x14);
	if (length < 8 || length > SCMI_SHMEM_SIZE - 0x18 || (length & 3)) {
		return -104;
	}
	words = (length - 8) / 4;
	for (i = 0; i < nout && i < words; i++) {
		out[i] = *scmi_word(0x20 + 4 * i);
	}
	if (nanswer != NULL) {
		*nanswer = words;
	}
	return (int)*scmi_word(0x1c);
}

void hakios_scmi_perf_init(void);
int hakios_scmi_perf_boot(void);
int hakios_scmi_perf_domain(unsigned domain, uint32_t *found, uint32_t *top);
int hakios_scmi_perf_set(unsigned domain, uint32_t level);
static int scmi_set(unsigned domain, uint32_t level);
static int scmi_set_locked(unsigned domain, uint32_t level);
static void scmi_gov_start(void);

/* ---- scmi_gov=1: the level by the load (board/scmi_gov.h) ---- */
static struct scmi_gov gov_dom[SCMI_DOMAINS_MAX];
static uint32_t gov_cpus[SCMI_DOMAINS_MAX];     /* the kernel's cores of a governed domain, by cpu number; 0: not governed */
static uint32_t gov_cap[SCMI_DOMAINS_MAX];      /* thermal=2's row: the ceiling */
static bool gov_running;
static bool gov_wanted;                         /* scmi_gov=1: its levels are read */
static uint64_t gov_said, gov_ten;              /* (the log every 10 s) */
static uint32_t gov_looks, gov_moved;
static uint64_t gov_busy_sum[SCMI_DOMAINS_MAX];
static uint32_t gov_at[SCMI_DOMAINS_MAX][SCMI_GOV_LEVELS];

/*
 * A domain's levels' clocks, from PERFORMANCE_DESCRIBE_LEVELS (from 4.0 each level is five words: value, power cost,
 * attributes, indicative frequency in kHz, index); true when levels 0 to `top` were all described, each faster than
 * the one before, `top` at the domain's sustained frequency.
 */
static bool
scmi_gov_levels(uint32_t domain, uint32_t version, uint32_t top, uint32_t *khz)
{
	uint32_t index = 0;

	if ((version >> 16) < 4 || top >= SCMI_GOV_LEVELS) {
		return false;
	}
	for (unsigned asks = 0; asks < SCMI_GOV_LEVELS && index <= top; asks++) {
		uint32_t in[2] = { domain, index }, out[SCMI_WORDS];
		unsigned words = 0;

		if (scmi_query(SCMI_PERF_DESCRIBE_LEVELS, in, 2, out, SCMI_WORDS, &words) != 0 || words < 6) {
			return false;
		}
		uint32_t got = out[0] & 0xfffu, left = out[0] >> 16;

		for (uint32_t i = 0; i < got && 1 + (i + 1) * 5 <= words && index < SCMI_GOV_LEVELS; i++, index++) {
			khz[index] = out[1 + i * 5 + 3];
		}
		if (got == 0 || left == 0) {
			break;
		}
	}
	if (index <= top) {
		return false;
	}
	for (uint32_t l = 1; l <= top; l++) {
		if (khz[l] <= khz[l - 1]) {
			return false;
		}
	}
	return khz[0] != 0 && (scmi_sustained_khz[domain] == 0 || khz[top] == scmi_sustained_khz[domain]);
}

static void
scmi_probe_fastchannel(uint32_t domain)
{
	uint32_t in[2] = { domain, SCMI_PERF_LEVEL_SET };
	uint32_t fc[12];
	unsigned words = 0;

	if (scmi_query(SCMI_PERF_DESCRIBE_FASTCHANNEL, in, 2, fc, 12, &words) != 0 || words < 5) {
		return;
	}
	uint64_t chan = ((uint64_t)fc[3] << 32) | fc[2];
	uint64_t db = words >= 7 ? (((uint64_t)fc[6] << 32) | fc[5]) : 0;
	if (chan != 0 && chan < SCMI_FC_PA_LIMIT && fc[4] >= 4) {
		vm_offset_t page = ml_io_map((vm_offset_t)(chan & ~0xfffULL), 0x1000);
		scmi_fc[domain] = page ? page + (chan & 0xfffu) : 0;
	}
	if ((fc[0] & 1u) && db != 0 && db < SCMI_FC_PA_LIMIT) {
		vm_offset_t page = ml_io_map((vm_offset_t)(db & ~0xfffULL), 0x1000);
		scmi_fc_db[domain] = page ? page + (db & 0xfffu) : 0;
		scmi_fc_db_set[domain] = words >= 8 ? fc[7] : 1u;
		scmi_fc_db_keep[domain] = words >= 10 ? fc[9] : 0u;
	}
	hakios_say("scmi-perf: domain %u fast channel %#llx (mapped %u), doorbell %#llx (mapped %u)\n",
	    domain, (unsigned long long)chan, scmi_fc[domain] != 0,
	    (unsigned long long)db, scmi_fc_db[domain] != 0);
}

void
hakios_scmi_perf_init(void)
{
	const struct hakios_board *board = hakios_board();
	uint32_t version, attributes, enabled = 0, cap = 0;
	unsigned words = 0;

	if (!hakios_board_has(HAKIOS_HAS_CPUFREQ_SCMI) ||
	    !PE_parse_boot_argn("scmi_perf", &enabled, sizeof(enabled)) || enabled < 1 || enabled > 2) {
		return;
	}
	if (enabled == 2 && board->name && strcmp(board->name, "pandora") == 0 &&
	    PE_parse_boot_argn("scmi_boot_cap", &cap, sizeof(cap)) && cap == 1) {
		scmi_boot = -1; /* until both indexed domains have confirmed the first request */
	}
	if (enabled == 2 && !scmi_boot && board->name && strcmp(board->name, "pandora") == 0) {
		uint32_t gov = 0;

		gov_wanted = PE_parse_boot_argn("scmi_gov", &gov, sizeof(gov)) && gov == 1;
	}
	scmi_doorbell = board->scmi_perf.doorbell;
	if (!board->scmi_perf.shmem || !board->scmi_perf.mailbox ||
	    scmi_doorbell > SCMI_MAILBOX_SIZE - sizeof(uint32_t) || (scmi_doorbell & 3)) {
		hakios_say("scmi-perf: invalid channel description\n");
		return;
	}
	{
		vm_offset_t sh_page = ml_io_map((vm_offset_t)(board->scmi_perf.shmem & ~0xfffu), 0x1000);
		scmi_shmem = sh_page ? sh_page + (board->scmi_perf.shmem & 0xfffu) : 0;
	}
	scmi_mailbox = ml_io_map(board->scmi_perf.mailbox, SCMI_MAILBOX_SIZE);
	if (!scmi_shmem || !scmi_mailbox) {
		hakios_say("scmi-perf: cannot map SCMI channel\n");
		return;
	}
	{
		uint32_t st0 = *scmi_word(0x4), len0 = *scmi_word(0x14), hdr0 = *scmi_word(0x18);
		if ((st0 & 1u) == 0) {
			hakios_say("scmi-perf: channel left busy by firmware (st=%#x len=%#x hdr=%#x), recovering to free\n",
			    st0, len0, hdr0);
			*scmi_word(0x4) = 1u;
			hakios_barrier();
		}
		int r1 = scmi_query(SCMI_VERSION, NULL, 0, &version, 1, &words);
		unsigned w1 = words;
		int r2 = (r1 == 0 && w1 >= 1) ? scmi_query(SCMI_ATTRIBUTES, NULL, 0, &attributes, 1, &words) : -999;

		if (r1 != 0 || w1 < 1 || r2 != 0 || words < 1) {
			hakios_say("scmi-perf: SCMI performance protocol unavailable (init st=%#x len=%#x hdr=%#x; "
			    "ver rc=%d w=%u, attr rc=%d w=%u; now st=%#x len=%#x hdr=%#x w0=%#x)\n",
			    st0, len0, hdr0, r1, w1, r2, words,
			    *scmi_word(0x4), *scmi_word(0x14), *scmi_word(0x18), *scmi_word(0x1c));
			return;
		}
	}

	uint32_t domains = MIN(attributes & 0xffff, SCMI_DOMAINS_MAX);
	hakios_say("scmi-perf: SCMI performance %u.%u, %u domains\n",
	    version >> 16, version & 0xffff, domains);
	for (uint32_t domain = 0; domain < domains; domain++) {
		uint32_t level = 0, limits[2] = { 0, 0 }, attr[4] = { 0, 0, 0, 0 };
		uint32_t sustained = 0, top;
		bool have_level, have_limits, indexed = false;

		/* what this agent may do with the domain, as the firmware says (PERFORMANCE_DOMAIN_ATTRIBUTES) */
		if (scmi_query(SCMI_PERF_DOMAIN_ATTRIBUTES, &domain, 1, attr, 4, &words) == 0 && words >= 1) {
			sustained = words >= 4 ? attr[3] : 0;
			scmi_sustained_khz[domain] = words >= 4 ? attr[2] : 0;
			hakios_say("scmi-perf: domain %u attributes %#x: set limits %u, set level %u, fast channels %u, "
			    "level indexing %u, sustained %u kHz at level %u\n", domain, attr[0], attr[0] >> 31, (attr[0] >> 30) & 1,
			    (attr[0] >> 27) & 1, (attr[0] >> 25) & 1, words >= 4 ? attr[2] : 0, sustained);
			indexed = (attr[0] >> 25) & 1;
		}
		scmi_probe_fastchannel(domain);

		have_level = scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &level, 1, &words) == 0 && words >= 1;
		if (have_level) {
			hakios_say("scmi-perf: domain %u current level %u\n", domain, level);
		}
		have_limits = scmi_query(SCMI_PERF_LIMITS_GET, &domain, 1, limits, 2, &words) == 0 && words >= 2;
		if (have_limits) {
			hakios_say("scmi-perf: domain %u limits %u..%u\n", domain, limits[1], limits[0]);
		}
		/* only a prefix of domains that answered both is handed on: a gap would shift the numbering */
		if (!have_level || !have_limits || domain != scmi_domains || limits[0] < level) {
			continue;
		}
		/*
		 * SM8850 (cpucp-v2) may omit bit 25 even though its levels are dense 0..N-1 indices: check
		 * PERFORMANCE_DESCRIBE_LEVELS if bit 25 is clear and sustained/limits look like small step indices.
		 */
		if (!indexed && limits[0] <= 64 && sustained > 0 && sustained <= 64) {
			uint32_t dl_in[2] = { domain, 0 }, dl_out[16];
			unsigned dl_words = 0;

			if (scmi_query(SCMI_PERF_DESCRIBE_LEVELS, dl_in, 2, dl_out, 16, &dl_words) == 0 && dl_words >= 4) {
				uint32_t nret = dl_out[0] & 0xfffu;
				uint32_t nrem = dl_out[0] >> 16;
				uint32_t ntot = nret + nrem;

				if (ntot >= 2 && ntot <= 64 && dl_out[1] == 0) {
					indexed = true;
					hakios_say("scmi-perf: domain %u: inferred indexed levels (0..%u from %u levels)\n",
					    domain, ntot - 1, ntot);
				}
			}
		}
		if (!indexed) {
			hakios_say("scmi-perf: domain %u: its levels are not known to be steps (no level indexing): left as found, "
			    "and not held back by thermal\n", domain);
			continue;
		}
		top = (sustained > 0 && sustained < limits[0]) ? sustained : limits[0];
		if (top < level) {
			top = level;
		}
		scmi_found[domain] = scmi_now[domain] = level;
		scmi_top[domain] = top;
		/* If UEFI already left a domain at its top level, allow thermal=2 to step down to limits[1]. */
		scmi_floor[domain] = level >= top ? limits[1] : MAX(level, limits[1]);
		scmi_low[domain] = limits[1];
		if (gov_wanted && scmi_fc[domain] != 0 && scmi_gov_levels(domain, version, top, gov_dom[domain].khz)) {
			gov_cpus[domain] = UINT32_MAX;  /* (its cores: scmi_gov_start()) */
		} else if (gov_wanted) {
			hakios_say("scmi-perf: domain %u: no fast channel (%u), or its levels not described up to its sustained %u kHz "
			    "(read %u .. %u kHz): not by its load\n", domain, scmi_fc[domain] != 0, scmi_sustained_khz[domain],
			    gov_dom[domain].khz[0], gov_dom[domain].khz[MIN(top, SCMI_GOV_LEVELS - 1)]);
		}
		scmi_domains++;
	}
	if (enabled >= 2) {
		uint32_t hold = scmi_boot ? TH_SCMI_BOOT_STEPS : 0;
		bool confirmed = true;

		if (hold && (scmi_domains != 2 || (attributes & 0xffff) != 2)) {
			hakios_say("scmi-perf: startup cap: incomplete domains, no raise\n");
			return;
		}
		for (unsigned domain = 0; domain < scmi_domains; domain++) {
			uint32_t target = th_row(scmi_top[domain], scmi_floor[domain], hold);
			int status = scmi_set(domain, target);
			uint32_t level = 0;

			if (scmi_fc[domain] != 0) {
				delay_for_interval(20, NSEC_PER_MSEC);
			}
			lck_mtx_lock(&scmi_lock);
			if (scmi_query(SCMI_PERF_LEVEL_GET, &domain, 1, &level, 1, &words) != 0 || words < 1) {
				level = UINT32_MAX;
			}
			lck_mtx_unlock(&scmi_lock);
			hakios_say("scmi-perf: domain %u asked for level %u%s: status %d, now %d\n", domain,
			    target, scmi_fc[domain] != 0 ? " (fastchan)" : "", status, (int)level);
			if (status != 0 || level != target) {
				confirmed = false;
				gov_cpus[domain] = 0;   /* (scmi_gov=1: not a domain that follows what it is asked) */
			}
			if (status != 0) {
				scmi_top[domain] = scmi_found[domain];
			}
			if (hold && !confirmed) {
				/* Do not boost another domain. Thermal will request the floors. */
				break;
			}
		}
		if (hold && confirmed) {
			scmi_boot = (int)hold;
		}
		scmi_handed = scmi_domains;
		if (gov_wanted) {
			scmi_gov_start();
		}
	}
}

/* scmi_gov=1: each governed domain's cores, its bounds and where it is; then the park thread's looks set it */
static void
scmi_gov_start(void)
{
	const ml_topology_info_t *topology = ml_get_topology_info();
	uint32_t thermal = 0, cores[SCMI_DOMAINS_MAX] = { 0 };
	bool any = false;

	PE_parse_boot_argn("thermal", &thermal, sizeof(thermal));
	if (thermal < 2 || topology == NULL) {
		hakios_say("scmi-gov: needs thermal=2 (the ceiling when hot): not by load\n");
		return;
	}
	for (unsigned i = 0; i < topology->num_cpus && i < 32; i++) {
		uint32_t cluster = (topology->cpus[i].phys_id >> 16) & 0xffu;

		if (cluster < SCMI_DOMAINS_MAX) {
			cores[cluster] |= 1u << i;
		}
	}
	for (unsigned d = 0; d < SCMI_DOMAINS_MAX; d++) {
		struct scmi_gov *g = &gov_dom[d];

		if (d >= scmi_handed || gov_cpus[d] == 0 || cores[d] == 0 || scmi_now[d] > scmi_top[d]) {
			gov_cpus[d] = 0;
			continue;
		}
		gov_cpus[d] = cores[d];
		g->low = scmi_low[d];
		g->hint = scmi_floor[d];
		g->top = gov_cap[d] = scmi_top[d];
		g->level = scmi_now[d];
		hakios_say("scmi-gov: domain %u (cpus %#x) by its load: levels %u..%u, %u to %u MHz; %u MHz at least while the "
		    "interface moves; now %u MHz\n", d, cores[d], g->low, g->top, g->khz[g->low] / 1000, g->khz[g->top] / 1000,
		    g->khz[g->hint] / 1000, g->khz[g->level] / 1000);
		any = true;
	}
	nanoseconds_to_absolutetime(10 * NSEC_PER_SEC, &gov_ten);
	gov_said = mach_absolute_time();
	__atomic_store_n(&gov_running, any, __ATOMIC_RELEASE);
}

/* whether the park thread should look for us (board/cpufreq.c) */
bool hakios_scmi_gov_on(void);
bool
hakios_scmi_gov_on(void)
{
	return __atomic_load_n(&gov_running, __ATOMIC_ACQUIRE);
}

/*
 * thermal=2's row for a domain (board/thermal.c, every look): with scmi_gov=1 it is the ceiling, and a level over it is
 * taken down at once. False: the domain is not governed, thermal sets the level itself as before.
 */
bool hakios_scmi_gov_cap(unsigned domain, uint32_t level);
bool
hakios_scmi_gov_cap(unsigned domain, uint32_t level)
{
	struct scmi_gov *g;

	if (!hakios_scmi_gov_on() || domain >= SCMI_DOMAINS_MAX || gov_cpus[domain] == 0) {
		return false;
	}
	g = &gov_dom[domain];
	level = MIN(MAX(level, g->low), g->top);
	lck_mtx_lock(&scmi_lock);
	gov_cap[domain] = level;
	if (g->level > level) {
		g->level = level;
		g->downs++;
		(void)scmi_set_locked(domain, level);
	}
	lck_mtx_unlock(&scmi_lock);
	return true;
}

/*
 * A look of the park thread (board/cpufreq.c, every PARK_MS): `busy` each core's share of it in percent, by cpu number,
 * `moving` whether the interface moved (a touch or a frame in the last GOV_HINT_MS).
 */
void hakios_scmi_gov_look(const uint32_t *busy, unsigned cpus, bool moving);
void
hakios_scmi_gov_look(const uint32_t *busy, unsigned cpus, bool moving)
{
	uint64_t now = mach_absolute_time();

	if (!hakios_scmi_gov_on()) {
		return;
	}
	lck_mtx_lock(&scmi_lock);
	for (unsigned d = 0; d < SCMI_DOMAINS_MAX; d++) {
		struct scmi_gov *g = &gov_dom[d];
		uint32_t most = 0, was = g->level;

		if (gov_cpus[d] == 0) {
			continue;
		}
		for (unsigned i = 0; i < cpus && i < 32; i++) {
			if ((gov_cpus[d] >> i) & 1) {
				most = MAX(most, busy[i]);
			}
		}
		if (scmi_gov_look(g, most, moving, gov_cap[d]) != was) {
			(void)scmi_set_locked(d, g->level);
		}
		gov_busy_sum[d] += most;
		gov_at[d][g->level]++;
	}
	gov_looks++;
	gov_moved += moving;
	if (now - gov_said >= gov_ten && gov_looks != 0) {
		for (unsigned d = 0; d < SCMI_DOMAINS_MAX; d++) {
			struct scmi_gov *g = &gov_dom[d];
			char at[320] = "";
			size_t n = 0;
			uint32_t level = UINT32_MAX;
			unsigned words = 0;

			if (gov_cpus[d] == 0) {
				continue;
			}
			for (uint32_t l = 0; l <= g->top && n < sizeof(at) - 16; l++) {
				uint32_t pct = (uint32_t)((uint64_t)gov_at[d][l] * 100 / gov_looks);

				if (pct != 0) {
					n += (size_t)snprintf(at + n, sizeof(at) - n, " %u:%u%%", g->khz[l] / 1000, pct);
				}
			}
			if (scmi_query(SCMI_PERF_LEVEL_GET, &d, 1, &level, 1, &words) != 0 || words < 1) {
				level = UINT32_MAX;
			}
			printf("scmi-gov: domain %u: busy %llu%%, MHz:time%s; %u up, %u down, %u looks held by the thermal cap "
			    "(%u MHz), the interface moved %u%%; the firmware at level %d, asked %u\n", d,
			    (unsigned long long)(gov_busy_sum[d] / gov_looks), at, g->ups, g->downs, g->held, g->khz[gov_cap[d]] / 1000,
			    gov_moved * 100 / gov_looks, (int)level, g->level);
			g->ups = g->downs = g->held = 0;
			gov_busy_sum[d] = 0;
			memset(gov_at[d], 0, sizeof(gov_at[d]));
		}
		gov_looks = gov_moved = 0;
		gov_said = now;
	}
	lck_mtx_unlock(&scmi_lock);
}

int
hakios_scmi_perf_boot(void)
{
	return scmi_boot;
}

/*
 * At the run's end (osfmk/arm64/loader_return.c; the other processors stopped, interrupts off): each domain asked back to
 * the level it was found at. The loader runs a next kernel without a reset: one left at the top finds it there, takes it for
 * where the firmware left it, and thermal=2 has nothing to hold back from it. No lock is taken -- nobody else runs -- and the
 * channel's waits are bounded (scmi_query()).
 */
void
hakios_scmi_perf_quiesce(void)
{
	unsigned domain, i;

	for (domain = 0; domain < scmi_domains && scmi_now[domain] == scmi_found[domain]; domain++) {
	}
	if (domain == scmi_domains) {
		return;
	}
	/*
	 * A core stopped in scmi_query() after the channel's free bit was cleared and before the doorbell was rung leaves a
	 * message the firmware was never told of, and the channel busy for good: every level below would be given up on.
	 * The lock held by nobody who will run again says a message is under way; once the firmware has had as long as it
	 * is given to answer one, the doorbell is rung for it, once, and the answer waited for as long again.
	 */
	if (!(*scmi_word(0x4) & 1)) {
		bool held = !lck_mtx_try_lock(&scmi_lock);

		if (!held) {
			lck_mtx_unlock(&scmi_lock);
		}
		for (i = 0; held && i < 5000 && !(*scmi_word(0x4) & 1); i++) {
			delay_for_interval(10, NSEC_PER_USEC);
		}
		if (held && !(*scmi_word(0x4) & 1)) {
			hakios_say("scmi-perf: at the run's end: the channel busy with a message never rung for: rung\n");
			scmi_ring();
			for (i = 0; i < 5000 && !(*scmi_word(0x4) & 1); i++) {
				delay_for_interval(10, NSEC_PER_USEC);
			}
		}
	}
	for (domain = 0; domain < scmi_domains; domain++) {
		uint32_t in[2] = { domain, scmi_found[domain] };
		unsigned words;
		int status;

		if (scmi_now[domain] == scmi_found[domain]) {
			continue;
		}
		if (scmi_fc[domain] != 0) {
			scmi_fc_write(domain, scmi_found[domain]);
			scmi_now[domain] = scmi_found[domain];
			status = 0;
		} else {
			status = scmi_query(SCMI_PERF_LEVEL_SET, in, 2, NULL, 0, &words);
			if (status == 0) {
				scmi_now[domain] = scmi_found[domain];
			}
		}
		hakios_say("scmi-perf: at the run's end: domain %u back at level %u: status %d\n", domain, scmi_found[domain], status);
	}
}

/* A domain's levels for the thermal limiter: 0 when there is no such domain, or none it may set (scmi_perf=1). */
int
hakios_scmi_perf_domain(unsigned domain, uint32_t *found, uint32_t *top)
{
	if (domain >= scmi_handed) {
		return 0;
	}
	*found = scmi_floor[domain];
	*top = scmi_top[domain];
	return 1;
}

/* Ask for a level of a domain handed on to thermal (clamped to its floor and its top); the SCMI status, 0: done. */
int
hakios_scmi_perf_set(unsigned domain, uint32_t level)
{
	if (domain >= scmi_handed) {
		return -1;
	}
	return scmi_set(domain, level);
}

static int
scmi_set(unsigned domain, uint32_t level)
{
	int status;

	/* (the top wins over a floor above it: a domain not raised has the level found for its top) */
	level = MIN(MAX(level, scmi_floor[domain]), scmi_top[domain]);
	lck_mtx_lock(&scmi_lock);
	status = scmi_set_locked(domain, level);
	lck_mtx_unlock(&scmi_lock);
	return status;
}

/* (scmi_lock held; the level already within the domain's bounds) */
static int
scmi_set_locked(unsigned domain, uint32_t level)
{
	uint32_t in[2], was;
	unsigned words;
	int status;

	if (scmi_fc[domain] != 0) {
		scmi_fc_write(domain, level);
		scmi_now[domain] = level;
		return 0;
	}
	in[0] = domain;
	in[1] = level;
	was = scmi_now[domain];
	/*
	 * (not known from before the doorbell is rung until the answer is read: a core stopped in between -- the way back to
	 * the loader -- leaves the quiesce to put the domain back whatever it is, not take it for the level it was)
	 */
	scmi_now[domain] = UINT32_MAX;
	status = scmi_query(SCMI_PERF_LEVEL_SET, in, 2, NULL, 0, &words);
	if (status == 0) {
		scmi_now[domain] = level;
	} else if (status >= -100) {
		/* (nothing sent, or refused by the firmware: where it was) */
		scmi_now[domain] = was;
	}
	/* (-101 and below: the doorbell was rung and no answer can be read: the firmware may have taken the level, unknown) */
	return status;
}
