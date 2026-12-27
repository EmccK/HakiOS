#!/usr/bin/env python3
"""Drive the real presenter interval accounting with a synthetic monotonic clock."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

src = (Path(__file__).resolve().parents[1] / 'drivers/iokit/MiniIOMobileFramebuffer.cpp').read_text()


def extract(first, end):
    start = src.index(first)
    return src[start:src.index(end, start)]


code = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <cstdarg>
#define NSEC_PER_MSEC 1000000ull
#define FRAME_PAUSE 90
#define FRAME_TIMES 90
#define IOLog(...) ((void)0)
static uint64_t micros(uint64_t a) { return a / 1000; }
static uint64_t usToAbs(uint64_t a) { return a * 1000; }
static void absolutetime_to_nanoseconds(uint64_t a, uint64_t *n) { *n = a; }
static unsigned emitted;
static char line[192];
static void hakios_tl(const char *fmt, ...) {
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(line, sizeof(line),fmt,args);
    va_end(args);
    assert(n>0 && unsigned(n)<sizeof(line) && line[n-1]=='\n');
    emitted++;
}
''' + extract('struct FramePhaseStats {', 'static inline uint32_t\nrefreshHz(') + r'''
struct Presenter {
    unsigned gFps=1, gCopyStats=1;
    uint64_t fLastFrame=0;
    uint32_t fFrameTimes[FRAME_TIMES+1]={},fFramePauses=0,fFrameLongest=0;
''' + extract('uint64_t        fSecStart,', 'fPhaseReports;') + r'''fPhaseReports;
    void show(uint64_t us, bool stale=false, bool expired=false, unsigned marker=0, unsigned fence=0, unsigned beat=0) {
        uint64_t shown=usToAbs(us),began=shown,ready=shown-usToAbs(beat),checked=ready-usToAbs(fence);
        uint64_t entered=checked-usToAbs(marker),nanos=0,drawn=shown+usToAbs(6000);
        const bool phases=gCopyStats==1 && gFps;
        FramePhaseStats phaseReport={};
        uint64_t phaseStart=0;
        uint32_t phaseMoving=0,phaseSlow=0;
''' + extract('if (gFps && (fSecStart', 'report = fSwapsShown') + r'''
        if (phases) fPhaseDone = drawn;
        if (phaseMoving) phaseReport.log(phaseStart, phaseMoving, phaseSlow);
    }
};
int main() {
    Presenter p{};
    p.show(1000000);
    p.show(1046000,true,true,33000,2000,1000);
    p.show(1081000,false,false,0,25000,2000);
    p.show(1115999,true,false,500,2000);
    p.show(1205999,true,true,33000); // >=90 ms: pause, excluded
    p.show(1221999,false,false);
    p.show(2000000);
    assert(emitted==1 && !strcmp(line,"fb-phase: ms=1000 n=4 slow=2 wait=2 expired=1 both=1 prev=12000 gap=6000 mark=33000 fence=27000 beat=3000\n"));
    // New slow interval belongs to the new window even when the preceding draw was in the old one.
    p.show(2965000);
    p.show(3000000,true,true,29000);
    p.show(3016000);
    p.show(4000000);
    assert(emitted==2 && !strcmp(line,"fb-phase: ms=3000 n=2 slow=1 wait=1 expired=1 both=1 prev=6000 gap=0 mark=29000 fence=0 beat=0\n"));
    for(unsigned i=4;i<90;i++) {
        p.show(i*1000000ull+16000); p.show(i*1000000ull+32000); p.show((i+1)*1000000ull);
    }
    assert(emitted==60);
    for (unsigned i=0;i<2;i++) {
        Presenter off{};
        if (!i) off.gCopyStats=0; else off.gFps=0;
        off.show(1000000); off.show(1046000,true,true,33000); off.show(1062000); off.show(2000000);
        assert(!off.fPhaseDone && !off.fSecPhase.expired && emitted==60);
    }
}
'''
with tempfile.TemporaryDirectory() as tmp:
    cmd = shlex.split(os.getenv('CXX', 'c++')) + shlex.split(os.getenv('CXXFLAGS', ''))
    subprocess.run(cmd + ['-std=c++14', '-Wall', '-Wextra', '-Werror', '-Wno-unused-variable', '-x', 'c++', '-', '-o', 'phase'],
                   input=code, cwd=tmp, text=True, check=True)
    subprocess.run(['./phase'], cwd=tmp, check=True)
print('PASS fb-phase: slow/timeout intersection, time split, 35/90 ms, rollover, budget, disabled')
