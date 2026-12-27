#!/usr/bin/env python3
"""mkvarapfs.py OUT [BLOCKS] [MKAPFS]: the empty data volume of iOS, as the blocks init writes the first time.

An APFS container of BLOCKS blocks of 4096 (default 2097147: darwin from block 3145728 to its end, what the kernel gives
out as /dev/rufs_darwin_var -- board/ufs.c, UFS_VAR_FIRST) with one volume, "Data", case-sensitive as iOS's
are, made by apfsprogs' mkapfs in a sparse file; what mkapfs wrote of it (the file's data, not its holes: 79 blocks for
8 GiB) goes into OUT:

    "HKVAPFS1"  u32 version 1, u32 block size, u64 container blocks, u32 runs, u32 0, u64 FNV-1a of what follows
    runs:       u64 first block, u64 blocks; then every run's bytes, in order

init/init.c (var_apfs=1) writes them into /dev/rufs_darwin_var when its block 0 is no container yet.
"""
import os
import struct
import subprocess
import sys
import tempfile

BS = 4096


def fnv(data, h=0xcbf29ce484222325):
    for b in data:
        h = ((h ^ b) * 0x100000001b3) & 0xffffffffffffffff
    return h


def main():
    out = sys.argv[1]
    blocks = int(sys.argv[2]) if len(sys.argv) > 2 else 2097147
    mkapfs = sys.argv[3] if len(sys.argv) > 3 else os.path.expanduser('~/hakios/apfsprogs/mkapfs/mkapfs')
    with tempfile.TemporaryDirectory() as tmp:
        img = os.path.join(tmp, 'data.img')
        if mkapfs and os.path.isfile(mkapfs) and os.access(mkapfs, os.X_OK):
            with open(img, 'wb') as f:
                f.truncate(blocks * BS)
            subprocess.run([mkapfs, '-s', '-L', 'Data', img], check=True, stdout=subprocess.DEVNULL)
            fd = os.open(img, os.O_RDONLY)
            runs, at, size = [], 0, blocks * BS
            while at < size:
                try:
                    d = os.lseek(fd, at, os.SEEK_DATA)
                except OSError:
                    break
                h = os.lseek(fd, d, os.SEEK_HOLE)
                d0, h0 = d // BS * BS, (h + BS - 1) // BS * BS
                runs.append((d0 // BS, (h0 - d0) // BS))
                at = h0
            body = b''.join(struct.pack('<QQ', s, n) for s, n in runs)
            for s, n in runs:
                body += os.pread(fd, n * BS, s * BS)
            os.close(fd)
        else:
            # Pure-Python fallback via tools/apfs/mkapfs.py (exact blocks written + zeroed descriptor ring)
            sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
            import mkapfs as mkapfs_mod
            empty = os.path.join(tmp, 'empty')
            os.mkdir(empty)
            vol = mkapfs_mod.Volume(0, 'Data', mkapfs_mod.read_tree(empty), False, 1683900000 * 1000000000, None, [])
            c = mkapfs_mod.Container([vol], 256, 'var-apfs', fixed_blocks=blocks)
            c.layout()
            c.write(img)
            # Collect exact metadata blocks (including zeroed desc ring + ip_bmap so dirty flash is clean)
            wanted = set()
            wanted.add(0)
            wanted.update(range(c.desc_base, c.desc_base + c.desc_blocks))
            wanted.update(range(c.reaper_bno, c.reaper_bno + c.eph_blocks))
            wanted.update((c.nx_omap_bno, c.nx_omap_root))
            for v in c.vols:
                wanted.update((v.sb_bno, v.omap_bno, v.snap_bno))
                wanted.update(v.omap_addrs)
                wanted.update(v.fs_addrs)
                wanted.update(v.er_addrs)
            wanted.update(range(c.ip_bm_base, c.ip_bm_base + c.ip_bmap_blocks))
            used_chunks = mkapfs_mod.div_up(c.used_end, BS * 8)
            wanted.update(range(c.ip_base, c.ip_base + used_chunks + c.cibs + c.cabs))
            runs = []
            for bno in sorted(wanted):
                if runs and bno == runs[-1][0] + runs[-1][1]:
                    runs[-1] = (runs[-1][0], runs[-1][1] + 1)
                else:
                    runs.append((bno, 1))
            fd = os.open(img, os.O_RDONLY)
            body = b''.join(struct.pack('<QQ', s, n) for s, n in runs)
            for s, n in runs:
                body += os.pread(fd, n * BS, s * BS)
            os.close(fd)
    if not runs or runs[0][0] != 0:
        sys.exit('mkvarapfs: mkapfs wrote no superblock at block 0')
    head = b'HKVAPFS1' + struct.pack('<IIQIIQ', 1, BS, blocks, len(runs), 0, fnv(body))
    with open(out, 'wb') as f:
        f.write(head + body)
    print('mkvarapfs: %s: %d blocks, %d runs, %d blocks written (%d bytes)' % (out, blocks, len(runs),
          sum(n for _, n in runs), len(head) + len(body)))


main()
