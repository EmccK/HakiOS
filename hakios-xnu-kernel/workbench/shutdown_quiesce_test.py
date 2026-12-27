#!/usr/bin/env python3
"""Host-only tests for the final loader quiesce gate and archive arbitration.
Set QUIESCE_XNU to a patched tree to also run XNU's task walk with mock tasks.
"""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
loader = (root/'arch/arm64/kernel/loader_return.c').read_text()
ufs = (root/'drivers/board/ufs.c').read_text()
apfs = (root/'fs/apfs/apfs_rw.c').read_text()


def section(text, start, end):
    at = text.index(start)
    return text[at:text.index(end, at)]


body = section(loader, 'void\nhakios_graceful_shutdown(void)', 'static void\nloader_stop_poll(')
sequence = ['os_atomic_xchg(', 'thread_call_enter_delayed(', 'hakios_a840_block_submissions();',
            'hakios_quiesce_writers();', 'hakios_var_save_on_return();', 'hakios_adreno_stop();',
            'hakios_wifi_stop();', 'hakios_adsp_stop();', 'hakios_mpss_stop();', 'loader_return();']
assert [body.index(k) for k in sequence] == sorted(body.index(k) for k in sequence)
assert '#define HAKIOS_SHUTDOWN_TIMEOUT_SECS 25\n' in loader
assert 'shutdown_quiesce = quiesce == 1;' in loader

common = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <pthread.h>
#define lck_mtx_lock(p) assert(pthread_mutex_lock(p)==0)
#define lck_mtx_unlock(p) assert(pthread_mutex_unlock(p)==0)
#ifndef __unused
#define __unused __attribute__((unused))
#endif
static int kernel_task=1, self=1;
#define current_task() self
'''
fixture = common + r'''
static bool thermal_guard_enabled, shutdown_quiesce, hakios_shutdown_failsafe_call;
static int loader_stub_slot[2];
static bool ufs_ready, ufs_dead, ufs_closing, ufs_var_terminal;
static int ufs_write_part, ufs_var_busy_pid, ufs_var_save;
static pthread_mutex_t ufs_write_mtx=PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t apfs_rw_list_lock=PTHREAD_MUTEX_INITIALIZER;
struct vfsstatfs { const char *f_mntfromname, *f_mntonname; };
struct apfs_rwmount { struct apfs_rwmount *rm_next; struct vfsstatfs *rm_mp; };
static struct apfs_rwmount *apfs_rw_mounts;
#define vfs_statfs(mp) (mp)
struct sysctl_oid;
struct sysctl_req { int *newptr; };
static int number(struct sysctl_req *r, int *v) { if (r->newptr) *v=*r->newptr; return 0; }
#define sysctl_io_number(r,x,n,v,old) number(r,v)
#define proc_selfpid() 7
typedef void *proc_t;
#define proc_find(pid) ((void*)1)
#define proc_rele(p) ((void)0)
static int walks;
static void hakios_tasks_suspend_for_shutdown(void) {
    assert(!pthread_mutex_trylock(&ufs_write_mtx));
    assert(!pthread_mutex_trylock(&apfs_rw_list_lock));
    lck_mtx_unlock(&apfs_rw_list_lock);
    lck_mtx_unlock(&ufs_write_mtx);
    assert(ufs_var_terminal);
    walks++;
}
#define loader_log_line(s) ((void)0)
'''
fixture += section(ufs, '#define VAR_SAVE_NONE', 'static volatile int ufs_var_save')
fixture += section(ufs, 'bool\nhakios_var_claim_shutdown(', 'SYSCTL_PROC(_kern_hakios, OID_AUTO, var_save')
fixture += section(ufs, 'static int\nufs_sysctl_var_busy(', 'SYSCTL_PROC(_kern_hakios, OID_AUTO, var_busy')
fixture += section(apfs, 'bool\napfs_rw_var_mounted(', 'static void\nrw_report_io(')
fixture += section(loader, 'static void\nhakios_quiesce_writers(', 'void\nhakios_graceful_shutdown(')
fixture += r'''
static int registration(int value, int claim) {
    struct sysctl_req req={&value};
    return (claim ? ufs_sysctl_var_busy : ufs_sysctl_var_save)(NULL,NULL,0,&req);
}
static void skip(void) {
    hakios_quiesce_writers();
    assert(!walks && !ufs_var_terminal);
}
static int request, result;
static void *register_late(void *arg) {
    (void)arg;
    result=registration(1,request);
    return NULL;
}
int main(void) {
    struct vfsstatfs fs={"/dev/ufs_darwin_var,rw","/private/var"};
    struct apfs_rwmount rm={NULL,&fs};
    apfs_rw_mounts=&rm;
    ufs_ready=thermal_guard_enabled=hakios_shutdown_failsafe_call=true;
    loader_stub_slot[1]=1;
    skip(); shutdown_quiesce=true;
    thermal_guard_enabled=false; skip(); thermal_guard_enabled=true;
    hakios_shutdown_failsafe_call=false; skip(); hakios_shutdown_failsafe_call=true;
    loader_stub_slot[1]=0; skip(); loader_stub_slot[1]=1;
    self=2; skip(); self=1;
    apfs_rw_mounts=NULL; skip(); apfs_rw_mounts=&rm;
    fs.f_mntonname="/other"; skip(); fs.f_mntonname="/private/var";
    fs.f_mntfromname="/dev/other,rw"; skip(); fs.f_mntfromname="/dev/ufs_darwin_var,rw";
    ufs_ready=false; skip(); ufs_ready=true;
    ufs_dead=true; skip(); ufs_dead=false;
    ufs_closing=true; skip(); ufs_closing=false;
    ufs_write_part=-1; skip(); ufs_write_part=0;
    assert(registration(VAR_SAVE_DONE,0)==EINVAL);
    assert(!registration(VAR_SAVE_IDLE,0)); skip();
    ufs_var_save=VAR_SAVE_WANTED; skip();
    assert(!registration(VAR_SAVE_DONE,0)); skip();
    assert(!registration(VAR_SAVE_NONE,0));
    assert(!registration(1,1)); skip(); assert(!registration(0,1));
    hakios_quiesce_writers(); hakios_quiesce_writers();
    assert(walks==1 && registration(VAR_SAVE_IDLE,0)==EBUSY && registration(1,1)==EBUSY);
    for (int i=0;i<100;i++) {
        /* Each iteration models a fresh boot. Either legacy enrollment
         * wins or the terminal reservation wins, never both. */
        walks=ufs_var_busy_pid=ufs_var_save=0; ufs_var_terminal=false;
        request=i%2;
        pthread_t writer;
        assert(!pthread_create(&writer,NULL,register_late,NULL));
        hakios_quiesce_writers();
        assert(!pthread_join(writer,NULL));
        assert((walks==1 && result==EBUSY) || (!walks && result==0));
    }
    puts("quiesce: gates, lock release, legacy saver and 100 registration races OK");
}
'''


def check(work, code, modes):
    exe = work/'test'
    flags = shlex.split(os.getenv('CC', 'cc')) + shlex.split(os.getenv('CFLAGS', ''))
    subprocess.run(flags + ['-std=c11','-O1','-Wall','-Wextra','-Werror','-pthread','-x','c','-', '-o',exe],
                   input=code, text=True, check=True)
    for args in modes:
        subprocess.run([exe,*args],check=True,timeout=10)


with tempfile.TemporaryDirectory() as d:
    check(Path(d),fixture,[[]])
    if 'QUIESCE_XNU' in os.environ:
        task = (Path(os.environ['QUIESCE_XNU'])/'osfmk/kern/task.c').read_text()
        creation = section(task, 'queue_enter(&tasks, new_task, task_t, tasks);', 'lck_mtx_unlock(&tasks_threads_lock);')
        assert 'if (tasks_suspend_state)' in creation and 'task_suspend_internal(new_task);' in creation
        walk = common + r'''
#define KDBG(x) ((void)0)
#define TRUE 1
typedef int task_t, boolean_t;
static int holds[6];
static boolean_t tasks_suspend_state;
static pthread_mutex_t tasks_threads_lock=PTHREAD_MUTEX_INITIALIZER;
#define queue_iterate(q,t,type,member) for ((t)=1;(t)<6;(t)++)
#define task_is_driver(t) ((t)==2)
static int task_suspend_internal(task_t t) { assert(holds[t]==0); return ++holds[t]; }
static int task_resume_internal(task_t t) { assert(holds[t]==1); return --holds[t]; }
'''
        walk += section(task, 'static void\ntasks_system_suspend_common(', '/*\n * task_start_halt:')
        walk += r'''
int main(int argc, char **argv) {
    (void)argv;
    tasks_system_suspend(true); tasks_system_suspend(false);
    for (int i=1;i<6;i++) assert(holds[i]==0);
    if (argc>1) tasks_system_suspend(true);
    hakios_tasks_suspend_for_shutdown();
    tasks_system_suspend(false); tasks_system_suspend(true);
    hakios_tasks_suspend_for_shutdown();
    assert(tasks_suspend_state && !holds[1] && !holds[2]);
    for (int i=3;i<6;i++) assert(holds[i]==1);
    puts("quiesce: XNU walk, kernel/driver exclusions and terminal PM state OK");
}
'''
        check(Path(d),walk,[[],['suspended']])
    else:
        print('Mach walk not tested (set QUIESCE_XNU to a patched XNU tree)')
