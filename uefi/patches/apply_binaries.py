#!/usr/bin/env python3
"""给 Mu-Silicium 的 Binaries（Device-Binaries）打 pandora 需要的字节补丁。

    python3 apply_binaries.py MU_SILICIUM_DIR [--pmic 自己手机 uefi_b 里解出的 PmicDxe.efi]

只改 device-binaries.json 里列出的文件。每个文件改前、改后都核对 SHA-256，对不上就停，不会写出半成品。
"""
import argparse, hashlib, json, sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument('mu', type=Path, help='Mu-Silicium 源码目录')
ap.add_argument('--pmic', type=Path, help='pandora 原厂 PmicDxe.efi（从 uefi_b 解出）')
args = ap.parse_args()
spec = json.loads((Path(__file__).with_name('device-binaries.json')).read_text())
binaries = args.mu / 'Binaries'


def sha(b):
    return hashlib.sha256(b).hexdigest()


def patch(data, runs):
    data = bytearray(data)
    for r in runs:
        off, old, new = int(r['offset'], 16), bytes.fromhex(r['old']), bytes.fromhex(r['new'])
        if data[off:off + len(old)] != old:
            sys.exit(f'  偏移 {r["offset"]} 的原字节对不上')
        data[off:off + len(new)] = new
    return bytes(data)


for e in spec['binaries']:
    out = binaries / e['file']
    if 'source_name' in e:
        if args.pmic is None:
            print(f'跳过 {e["file"]}：要用 --pmic 给出自己手机 uefi_b 里的 PmicDxe.efi')
            continue
        src = args.pmic.read_bytes()
        (binaries / e['source_name']).write_bytes(src)
    else:
        src = out.read_bytes()
    if sha(src) == e['sha256_after']:
        print(f'已打过：{e["file"]}')
        continue
    if sha(src) != e['sha256_before']:
        sys.exit(f'{e["file"]}：SHA-256 是 {sha(src)}，不是预期的 {e["sha256_before"]}（Binaries 版本不对？）')
    res = patch(src, e['patches'])
    if sha(res) != e['sha256_after']:
        sys.exit(f'{e["file"]}：打完的 SHA-256 不对')
    out.write_bytes(res)
    print(f'已打补丁：{e["file"]}（{len(e["patches"])} 处）')
