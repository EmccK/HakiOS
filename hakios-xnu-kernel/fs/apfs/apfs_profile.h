/* Optional, mount-local APFS write attribution. Include after rw_commit_source.
 * A caller triggers a shared transaction; it does not own all its bytes.
 * Caller names are short process labels, never file or directory names. */
#pragma once

#define RW_PROFILE_SLOTS 192
#define RW_PROFILE_TOP 8
#define RW_PROFILE_TICKS 90

struct rw_caller {
	char name[17];
	enum rw_commit_source source;
	uint64_t commits, bytes, service_us, wait_us, max_us;
};

struct rw_profile {
	/* The device and clustered paths run without rm_lock. */
	uint64_t dev_bytes, dev_calls, page_bytes, page_calls;
	/* Everything below is protected by rm_lock. */
	uint64_t last_us, bytes, peak_us;
	unsigned ticks, used;
	struct rw_caller callers[RW_PROFILE_SLOTS];
	struct rw_caller overflow[RW_SOURCES];
};

struct rw_tick {
	uint64_t at, commits, fsyncs, bytes, peak, progress, pages, device;
};

static inline void
rw_profile_io(struct rw_profile *p, bool pages, uint64_t bytes)
{
	if (!p) return;
	if (pages) {
		os_atomic_add(&p->page_bytes, bytes, relaxed);
		os_atomic_inc(&p->page_calls, relaxed);
	} else {
		os_atomic_add(&p->dev_bytes, bytes, relaxed);
		os_atomic_inc(&p->dev_calls, relaxed);
	}
}

/* Update only after successful, dirty commits. Do not allocate, log or take
 * extra locks here. Entries are never evicted. Retain overflow by source. */
static inline void
rw_profile_commit(struct rw_profile *p, enum rw_commit_source source, uint64_t bytes,
    uint64_t service_us, uint64_t wait_us)
{
	p->bytes += bytes;
	if (service_us > p->peak_us) p->peak_us = service_us;
	if (source != RW_FSYNC && source != RW_FULL && source != RW_BARRIER) return;
	char name[17] = { 0 };
	proc_selfname(name, sizeof(name));
	name[sizeof(name) - 1] = 0;
	if (!name[0]) name[0] = '_';
	for (unsigned i = 0; name[i]; i++) {
		char c = name[i];
		if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
		    (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.')) name[i] = '_';
	}
	unsigned i = 0;
	while (i < p->used && (p->callers[i].source != source || strcmp(p->callers[i].name, name))) i++;
	struct rw_caller *c;
	if (i == RW_PROFILE_SLOTS) {
		c = &p->overflow[source];
	} else {
		c = &p->callers[i];
		if (i == p->used) {
			p->used++;
			memcpy(c->name, name, sizeof(name));
			c->source = source;
		}
	}
	c->commits++;
	c->bytes += bytes;
	c->service_us += service_us;
	c->wait_us += wait_us;
	if (service_us > c->max_us) c->max_us = service_us;
}

/* Cumulative snapshots at commit completion, not fixed timer samples. Raw
 * microseconds use the same monotonic origin as tl: h and framebuffer fps.
 * No resets except peak service time since the previous emitted sample. */
static inline bool
rw_profile_tick(struct rw_profile *p, struct rw_tick *t, uint64_t now_us,
    uint64_t commits, uint64_t fsyncs, uint64_t progress, bool final)
{
	if (!final && (p->ticks >= RW_PROFILE_TICKS || (p->ticks && now_us - p->last_us < 1000000))) return false;
	*t = (struct rw_tick){ now_us, commits, fsyncs, p->bytes, p->peak_us, progress,
	    os_atomic_load(&p->page_bytes, relaxed), os_atomic_load(&p->dev_bytes, relaxed) };
	if (!final) {
		p->last_us = now_us;
		p->ticks++;
		p->peak_us = 0;
	}
	return true;
}

/* Copy only the largest triggers. Never dereference the table after unlock. */
static inline void
rw_profile_top(const struct rw_profile *p, struct rw_caller top[RW_PROFILE_TOP])
{
	for (unsigned i = 0; i < p->used; i++) {
		const struct rw_caller *c = &p->callers[i];
		for (unsigned j = 0; j < RW_PROFILE_TOP; j++) {
			if (top[j].commits && top[j].bytes >= c->bytes) continue;
			for (unsigned k = RW_PROFILE_TOP - 1; k > j; k--) top[k] = top[k - 1];
			top[j] = *c;
			break;
		}
	}
}
