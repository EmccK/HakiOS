#!/usr/bin/env python3
"""Exercise the read-only APFS tone tracer with fake vnodes, not the phone."""
from pathlib import Path
import os
import shlex
import subprocess
import tempfile

fs = Path(__file__).resolve().parents[1] / 'fs/apfs'
s = (fs / 'apfs_vnops.c').read_text()
helper = s[s.index('enum tone_op {'):s.index('/* ---', s.index('enum tone_op {'))]
opened = s[s.index('static int\napfs_vnop_open('):s.index('static int\napfs_vnop_close(')]
mapped = s[s.index('static int\napfs_vnop_mmap('):].split('\n}', 1)[0] + '\n}\n'
fixture = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <errno.h>
#include <string.h>
#include <stdarg.h>
struct apfs_mount { uint64_t am_tone_dir[3]; };
struct apfs_node { struct apfs_mount *an_mount; uint64_t an_parent, an_id; int reg; };
typedef struct apfs_node *vnode_t;
struct vnop_open_args { vnode_t a_vp; int a_mode; };
struct vnop_mmap_args { vnode_t a_vp; };
#define FWRITE 2
#define O_TRUNC 4
#define O_CREAT 8
#define APFS_VP(v) (v)
#define vnode_isreg(v) ((v)->reg)
#define proc_selfname(s,n) snprintf(s,n,"test")
#define os_atomic_inc(p,order) __atomic_add_fetch(p,1,__ATOMIC_RELAXED)
static unsigned logs;
static char last[192];
static void capture(const char *fmt, ...) {
    va_list ap;
    va_start(ap,fmt);
    int n = vsnprintf(last,sizeof(last),fmt,ap);
    va_end(ap);
    assert(n > 0 && n < (int)sizeof(last));
    ++logs;
}
#define hakios_tl capture
#define mach_absolute_time() UINT64_C(42001234999)
#define absolutetime_to_nanoseconds(t,p) (*(p)=(t))
''' + helper + opened + mapped + r'''
int main(void) {
    struct apfs_mount mount = {0}, other = {0};
    struct apfs_node file = {&mount,11,45,1};
    struct vnop_open_args open = {&file,1};
    struct vnop_mmap_args map = {&file};
    assert(apfs_vnop_open(&open)==0 && !logs);
    mount.am_tone_dir[0]=11; mount.am_tone_dir[1]=12; mount.am_tone_dir[2]=13;
    file.an_mount=&other;
    assert(!apfs_vnop_open(&open) && !logs);
    file.an_mount=&mount; file.an_parent=14;
    assert(!apfs_vnop_open(&open) && !logs);
    file.an_parent=11; file.reg=0;
    assert(!apfs_vnop_open(&open) && !logs);
    file.reg=1;
    assert(!apfs_vnop_open(&open) && logs==1 && strstr(last,"ringtone open #1 proc=test id=45 bytes=0 err=0"));
    assert(strstr(last,"[42.001234]: tone-io:")==last);
    for (int mode=2; mode<=8; mode*=2) {
        open.a_mode=mode; assert(apfs_vnop_open(&open)==EROFS);
    }
    assert(logs==4);
    for(int i=0;i<256;i++) apfs_tone_io(&file,TONE_READ,4096,7,0);
    assert(logs==102 && strstr(last,"read #256"));
    apfs_tone_io(&file,TONE_READ,UINT64_C(4294967300),3,EIO);
    assert(logs==103 && strstr(last,"read #1") && strstr(last,"bytes=3") && strstr(last,"off=4294967300"));
    file.an_parent=12;
    assert(!apfs_vnop_mmap(&map) && strstr(last,"alert map #1"));
    file.an_parent=13;
    apfs_tone_io(&file,TONE_PAGE,32768,16384,0);
    assert(logs==105 && strstr(last,"ui page #1") && strstr(last,"off=32768"));
}
'''
with tempfile.TemporaryDirectory() as td:
    exe = Path(td) / 'tone_io'
    subprocess.run(shlex.split(os.environ.get('CC','cc')) + ['-std=c11', '-O2', '-Wall', '-Wextra', '-Werror',
                   *shlex.split(os.environ.get('CFLAGS','')), '-x', 'c', '-', '-o', exe], input=fixture, text=True, check=True)
    subprocess.run([exe], check=True)
print('tone I/O: disabled, mount isolation, direct parent, read-only errors, map, page and budgets OK')
