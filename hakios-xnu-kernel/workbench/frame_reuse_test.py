#!/usr/bin/env python3
"""Exercise the real marker poll and reuse accounting, never a GPU or pixels."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

src = (Path(__file__).resolve().parents[1]/'drivers/iokit/MiniIOMobileFramebuffer.cpp').read_text()

def part(first, stop):
    i = src.index(first)
    return src[i:src.index(stop, i)]

code = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <cstdarg>
#define SHOWN_SLOTS 8
#define SWAP_LAYERS 4
#define SWAP_NEW_MS 33
#define SWAP_SURFACE(i) (i)
#define NSEC_PER_USEC 1000
static char lines[5][192];
static int written;
static void hakios_tl(const char *fmt, ...) {
    va_list ap;
    va_start(ap,fmt);
    int n=vsnprintf(lines[written++],192,fmt,ap);
    va_end(ap);
    assert(n>0 && n<192);
}
''' + part('struct ReuseWindow {','/* One sample per moving frame interval') + r'''
struct MiniIOSurface {
    uint32_t sid,drawn,seed;
    MiniIOSurface *shared() { return this; }
};
static uint64_t micros(uint64_t t) { return t; }
struct Sim {
    FrameReuseProbe fReuse;
    struct {uint32_t sid,drawn;} fShown[SHOWN_SLOTS];
    unsigned fShowFresh=1, fShownNext=0, fStatStale=0, fStatStaleShown=0;
    unsigned polls=0, step=200, arrived=0;
    uint64_t mach_absolute_time() { return step*polls; }
    uint32_t swapWord(const uint32_t *s,unsigned i) {return s[i];}
    MiniIOSurface surface{1,7,1};
    void delay_for_interval(unsigned n, unsigned unit) {
        assert(n==200 && unit==1000);
        if (++polls==arrived) ++surface.drawn;
    }
    void frame(unsigned newAt=0,unsigned change=0,bool multi=false,bool phases=true,bool pause=false) {
        unsigned pausesBefore=0, fFramePauses=pause;
        MiniIOSurface *surfaces[]={&surface,nullptr,nullptr,nullptr};
        uint32_t swap[]={1,multi?2u:0u,0,0};
        polls=0; arrived=newAt;
        uint64_t entered=0;
        bool stale=false,expired=false;
''' + part('const bool probe = phases', 'uint32_t layers = 0;') + part('for (unsigned layer = 0; layer < SWAP_LAYERS; layer++) {\n\t\tMiniIOSurface * s = surfaces[layer];\n\t\tunsigned slot;', 'if (fFlipCount != 0 && fGraphics) {\n\t\tpollFlipSettle();') + r'''
        unsigned layer=0;
        if(change==1) surface.drawn++;
        unsigned atCopy=surface.drawn;
        if(change==2) surface.drawn++;
        unsigned after=surface.drawn;
''' + part('if (single && layer == 0) {','\n\t\t\t}\n\t\t\tOSDecrementAtomic') + part('if (probe) {\n\t\t/* Do not carry', 'if (recorded != NULL)') + r'''
        (void)reportReuse;
    }
};
int main() {
    Sim p{};
    p.frame(); assert(!p.polls);
    p.step=240; // the simulated 200 us sleeps actually last 240 us
    for(int i=0;i<3;i++){p.frame();assert(p.polls==165);}
    p.frame(150);assert(p.polls==150);
    const auto &a=p.fReuse.window.group[0];
    assert(a.waits==4 && a.expired==3 && a.followed==3 && a.newer==0);
    assert(a.trials==2 && a.late8==1 && a.late33==1 && a.timedOut==1 && a.over8==59600);
    p.fReuse.window.log(12345);
    assert(written==3 && strstr(lines[0],"kind=same wait=4 expired=3") && strstr(lines[1],"over8_us=59600"));
    assert(strstr(lines[2],"kind=rotate wait=0"));
    p.frame(); p.frame(); p.surface.seed++; p.frame();
    p.frame(); assert(a.trials==2 && a.seedChanged==1);
    p.surface.drawn++; p.frame(); assert(a.newer==1 && !p.polls);
    // A mark changing before/during the copy is newer than fShown, so
    // the immediately following swap does NOT poll that surface again.
    p.frame(0,1); p.frame(); assert(!p.polls);
    p.frame(0,2); p.frame(); assert(!p.polls && a.before==1 && a.during==1);
    p.frame(0,0,true); p.frame(); assert(p.fReuse.window.unknown==1);
    p.fShowFresh=0;p.frame(); assert(!p.polls && !p.fReuse.previous);
    Sim r{};
    for(int i=0;i<8;i++){r.surface.sid=1+i%2;r.frame();}
    const auto &b=r.fReuse.window.group[1];
    assert(b.waits==6 && b.expired==6 && b.trials==2 && b.followed==4);
    assert(!r.fReuse.window.group[0].waits);
    r.fReuse.window={};r.surface.sid=1;r.frame(40); // 8 ms exactly, not over 8
    assert(b.trials==1 && !b.late8 && !b.over8 && b.followed==1);
    r.surface.sid=2;r.surface.drawn=7; // only surface 1 received the previous submission
    r.frame(165); // success at last poll, 33 ms exactly
    assert(b.trials==2 && b.late8==1 && !b.late33 && !b.timedOut);
    r.fReuse.reports=12;r.frame();assert(r.polls==165 && b.waits==2);
    Sim off{};off.frame(0,0,false,false);off.frame(0,0,false,false);
    assert(off.polls==165 && !off.fReuse.previous && !off.fReuse.window.unknown);
    Sim idle{}; idle.frame(); idle.frame(); idle.frame(); idle.frame(0,0,false,true,true);
    assert(idle.fReuse.window.unknown==1 && idle.fReuse.window.group[0].trials==0);
    Sim z{};z.surface.drawn=0; z.frame();z.frame();assert(!z.polls);
    FrameReuseProbe table{};
    for(unsigned i=1;i<=9;i++) table.sample(i,7,1,false,false,7,7,0);
    table.sample(1,7,1,true,true,7,7,33000);
    assert(table.window.unknown==1 && !table.window.group[1].trials);
}
'''
with tempfile.TemporaryDirectory() as tmp:
    cc=shlex.split(os.getenv('CXX','c++'))+shlex.split(os.getenv('CXXFLAGS',''))
    subprocess.run(cc+['-std=c++14','-Wall','-Wextra','-Werror','-x','c++','-','-o','probe'],input=code,text=True,cwd=tmp,check=True)
    subprocess.run(['./probe'],cwd=tmp,check=True)
print('PASS real poll: same/rotate, seed, late 8/33 ms, before/during/next, history reset/eviction, disabled and capped')
