#!/usr/bin/env python3
"""Run the shutdown path against fresh, disposable APFS images on the host."""
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
TOOLS = HERE.parent / 'tools/apfs'
SRC = HERE.parent / 'fs/apfs'
sys.path.insert(0, str(TOOLS))
import apfs
import mkapfs


def build(work):
    src = (SRC / 'apfs_rw.c').read_text()
    fixture = (HERE / 'apfs_shutdown_fixture.c').read_text()
    loader = (HERE.parent / 'arch/arm64/kernel/loader_return.c').read_text()
    start = loader.index('static void\nhakios_quiesce_writers(')
    fixture = fixture.replace('/* INSERT_QUIESCE */', loader[start:loader.index('void\nhakios_graceful_shutdown(', start)])
    for marker, start, stop in [
            ('ENUM', 'enum rw_commit_source {', '/* The console tail'),
            ('DEVICE', 'static int\nrw_dev_write(', 'static int\nrw_dev_flush('),
            ('STRATEGY', 'static int\napfs_rw_strategy(', 'static int\napfs_rw_pagein('),
            ('COMMIT', 'static void\nrw_tick_log(', 'static void\nrw_committer('),
            ('SYNC', 'static void\nrw_report_io(', 'int\napfs_rw_vfs_getattr(')]:
        at = src.index(start)
        fixture = fixture.replace('/* INSERT_' + marker + ' */', src[at:src.index(stop, at)])
    (work / 'fixture.c').write_text(fixture)
    cc = shlex.split(os.getenv('CC', 'cc'))
    subprocess.run(cc + ['-std=c11', '-O2', '-w', '-I', TOOLS / 'host-shim', '-c', SRC / 'apfs_deflate.c',
                         '-o', 'deflate.o'], cwd=work, check=True)
    libs = shlex.split(os.getenv('TOOL_CFLAGS', ''))
    if sys.platform == 'darwin' and not libs:
        prefix = Path('/opt/homebrew/opt/openssl@3')
        if prefix.exists():
            libs = ['-I' + str(prefix / 'include'), '-L' + str(prefix / 'lib')]
    parts = [SRC / ('apfs_' + name + '.c') for name in ('node', 'w', 'bt', 'fsw', 'lib', 'zbitmap')]
    subprocess.run(cc + ['-std=c11', '-D_DEFAULT_SOURCE', '-O1', '-g', '-I', SRC, '-I', TOOLS,
                         '-Wall', '-Wextra', '-Wno-unused-parameter', '-Wno-format', *libs,
                         'fixture.c', *parts, 'deflate.o', '-lz', '-lcrypto', '-pthread', '-o', 'run'],
                   cwd=work, check=True)


def run(work, mode, name, count, incomplete):
    image = work / 'fresh.img'
    vol = mkapfs.Volume(0, 'Data', mkapfs.read_tree(str(work / 'empty')), False, 1683900000000000000, None, [])
    c = mkapfs.Container([vol], 256, 'var-apfs', fixed_blocks=65536)
    c.layout()
    c.write(str(image))
    proc = subprocess.run([work / 'run', str(mode)], cwd=work, timeout=12, text=True, stdout=subprocess.PIPE)
    if proc.returncode or os.getenv('APFS_TRACE'):
        print(proc.stdout)
    proc.check_returncode()
    status = 'INCOMPLETE' if incomplete else 'returned'
    assert 'shutdown sync ' + status + ' ' in proc.stdout, proc.stdout
    if mode in (1, 2):
        assert proc.stdout.count('apfs-rw: trigger fsync worker_1 n=1 ') == 1
    if mode in (3, 4):
        assert 'apfs-rw: tick ' not in proc.stdout and 'apfs-rw: trigger ' not in proc.stdout
    if mode == 15:
        assert 'apfs-rw: trigger fsync worker_1 n=1 ' in proc.stdout
        assert 'apfs-rw: trigger barrier worker_1 n=1 ' in proc.stdout
        assert 'apfs-rw: trigger full worker_1 n=1 ' in proc.stdout
        assert 'apfs-rw: final ' in proc.stdout and 'overflow=0/0' in proc.stdout
        assert 'profile checks passed' in proc.stdout
    if mode in (11, 12, 13, 14):
        summary = next(line for line in proc.stdout.splitlines() if line.startswith('simulated walk only:'))
        print(summary)
        passes = {11: 1, 12: 3, 13: 1, 14: 2}[mode]
        assert f'ms={passes * 10000} ' in summary
        assert proc.stdout.count('dirty again after commit') == passes - 1
        assert proc.stdout.count('walk_ms=10000') == passes
    c = apfs.Container(str(image))
    try:
        vol = apfs.pick_volume(c, None)
        found = 0
        for i in range(1, 6):
            path = f'transaction-{i}'
            hit = vol.lookup(path)
            if hit:
                found += 1
                assert i == found and vol.inode(hit[0]).contents() == path.encode()
        # Failure of the last flush gives no durability guarantee, even when
        # pread sees the published checkpoint in the host's page cache.
        assert count is None or count == found, (name, found, count)
    finally:
        c.close()
    image.unlink()
    print(f'{mode:2} {name}: {status}, {found} visible files')


def main():
    cases = [('clean', 0, False), ('pending pre-super flush', 1, False), ('pending final flush', 1, False),
             ('first flush failure', 0, True), ('final flush failure', None, True), ('concurrent change', 2, False),
             ('continuous changes', 3, True), ('page error', 0, True), ('one page error followed by success', 1, True),
             ('clean mount with pending pages', 1, False), ('unmount skipped by VFS', 0, True),
             ('slow walk without concurrent writes', 1, False),
             ('slow walk with two intervening transactions', 3, False),
             ('quiesce before slow walk', 1, False), ('quiesce with in-flight write', 2, False),
             ('write profile: successful triggers, pages, bounds and timing', 3, False)]
    with tempfile.TemporaryDirectory(prefix='apfs-shutdown-') as temp:
        work = Path(temp)
        (work / 'empty').mkdir()
        build(work)
        for mode, case in enumerate(cases):
            run(work, mode, *case)
    print(f'APFS shutdown: {len(cases)} cases passed')


if __name__ == '__main__':
    main()
