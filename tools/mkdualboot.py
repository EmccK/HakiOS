#!/usr/bin/env python3
"""做「切换 iOS」用的双启镜像：一个 Android boot 镜像（header v4），kernel 部分是
BootShim + UEFI FD + XNUP（loader.efi，以及 autoboot=darwin）。

    tools/mkdualboot.py BootShim.bin SILICIUM_UEFI.fd loader.efi -o pandora-dualboot.img

loader 读到 autoboot=darwin 后，会从 darwin 分区的 2,010,000 块读启动包，并把原厂 boot_b 写回去。
镜像要不大于 795 块（3,256,320 字节）：切换 App 只备份、只写 boot_b 的前 795 块。
"""
import argparse, hashlib, struct, sys
from pathlib import Path

PAGE = 4096
SHIM_SIZE = 0xb0                  # BootShim.bin 补齐到这里，FD 紧跟其后
FD_SIZE = 0x300000                # pandora.toml / BootShim 的 FD_SIZE
MAX_BLOCKS = 795


def entry(name, data):
    return struct.pack('<16sII', name.encode(), len(data), 0) + data + b'\0' * (-len(data) % 16)


ap = argparse.ArgumentParser()
ap.add_argument('shim', type=Path)
ap.add_argument('fd', type=Path)
ap.add_argument('loader', type=Path)
ap.add_argument('-o', '--output', type=Path, required=True)
args = ap.parse_args()

shim, fd, loader = args.shim.read_bytes(), args.fd.read_bytes(), args.loader.read_bytes()
if len(shim) > SHIM_SIZE or len(fd) != FD_SIZE or fd[0x28:0x2c] != b'_FVH':
    sys.exit(f'BootShim {len(shim)} B（最多 {SHIM_SIZE}）/ FD {len(fd)} B（要 {FD_SIZE}，且是 FV）不对')
body = entry('loader.efi', loader) + entry('autoboot', b'darwin\0')
kernel = shim + b'\0' * (SHIM_SIZE - len(shim)) + fd + struct.pack('<4sI', b'XNUP', len(body)) + body

header = bytearray(PAGE)
struct.pack_into('<8sIIII', header, 0, b'ANDROID!', len(kernel), 0, 0, 1584)    # 没有 ramdisk
struct.pack_into('<I', header, 40, 4)                                         # header v4
image = bytes(header) + kernel + b'\0' * (-len(kernel) % PAGE)
if len(image) > MAX_BLOCKS * PAGE:
    sys.exit(f'镜像 {len(image)} 字节，超过 {MAX_BLOCKS} 块')
args.output.write_bytes(image)
print(args.output, len(image), hashlib.sha256(image).hexdigest())
