#!/usr/bin/env python3
"""Host test of the Metal pipeline claim code without an Apple SDK or GPU."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

METAL = Path(__file__).resolve().parents[1] / 'components/metal-a840'
cache = (METAL / 'annibalemetal_pipecache.inc').read_text()
replay = (METAL / 'annibalemetal_prewarm.inc').read_text()

# Only C code; supply the device, cache lookup, allocator and clock ourselves.
source = r'''
#include <assert.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#define CC_SHA256_DIGEST_LENGTH 32
struct rwa_device { int id; };
static bool oom, cached, finish_during_sleep;
static unsigned commit_in_flight;
static uint64_t ticks;
static uint64_t mach_absolute_time(void) { return ticks; }
static void mock_sleep(unsigned us) {
    assert(us == 2000);
    ticks += us + 100;
    if (finish_during_sleep) {
        cached = true;
        commit_in_flight = 0;
    }
}
static bool rw_pipe_present(struct rwa_device *d, const unsigned char *k) {
    (void)d; (void)k;
    return cached;
}
#define usleep mock_sleep
#define calloc(n, s) (oom ? NULL : calloc(n, s))
'''
source += cache[cache.index('struct rw_pipe_inflight {'):cache.index('/* A pipeline just built,')]
source += replay[replay.index('enum rw_replay_action {'):replay.index('static void *\nrw_prewarm_thread')]
source += r'''
int main(void) {
    struct rwa_device a = {1}, b = {2};
    unsigned char key[32] = {1}, other[32] = {2};
    uint64_t wait = 0;
    unsigned sleeps = 0;
    assert(rw_pipe_inflight_try_enter(&a, key));
    assert(rw_replay_claim(&a, key, &wait, &sleeps) == RW_REPLAY_SKIP);
    assert(!rw_pipe_inflight_try_enter(&a, key)); /* replay did not release someone else's claim */
    assert(rw_replay_claim(&b, key, &wait, &sleeps) == RW_REPLAY_BUILD);
    assert(rw_replay_claim(&a, other, &wait, &sleeps) == RW_REPLAY_BUILD);
    rw_pipe_inflight_leave(&b, key);
    rw_pipe_inflight_leave(&a, other);
    rw_pipe_inflight_leave(&a, key);
    assert(!rw_inflights && !sleeps && !wait);
    oom = true;
    assert(rw_replay_claim(&a, key, &wait, &sleeps) == RW_REPLAY_SKIP);
    assert(!rw_inflights);
    oom = false;
    commit_in_flight = 1;
    assert(rw_replay_claim(&a, key, &wait, &sleeps) == RW_REPLAY_BUILD);
    assert(sleeps == 4 && wait == 8400 && rw_inflights);
    rw_pipe_inflight_leave(&a, key);
    finish_during_sleep = true;
    assert(rw_replay_claim(&a, key, &wait, &sleeps) == RW_REPLAY_CACHED);
    assert(!rw_inflights && sleeps == 5 && wait == 10500);
    commit_in_flight = 1;
    assert(rw_replay_claim(&a, key, &wait, &sleeps) == RW_REPLAY_CACHED);
    assert(!rw_inflights && sleeps == 5 && wait == 10500);
    return 0;
}
'''
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / 'prewarm'
    subprocess.run(shlex.split(os.getenv('CC', 'cc')) + [
        '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', '-pthread', '-x', 'c', '-', '-o', exe,
    ], input=source, text=True, check=True)
    subprocess.run([exe], check=True, timeout=5)
print('Metal prewarm: busy, device/key isolation, allocation failure, bounded yield, cache recheck OK')
