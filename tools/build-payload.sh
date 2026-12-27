#!/bin/bash
# 把内核、两个小镜像、identity 和启动参数打成一个 XNUP 启动包（payload），补齐到整 4096 字节块，
# 之后用 hakios-xnu-kernel/darwin/tools/darwin-write.py 写到 darwin 分区的 2,010,000 块。
#
#   tools/build-payload.sh OUT KERNEL FLASHBOOT RAMDISK IDENTITY [运行秒数]
#
#   KERNEL     XNU 内核（kernel 编译出的 mach.development.bcm2837）
#   FLASHBOOT  flashboot.apfs（root26-darwin.sh 生成，内存里的 md0）
#   RAMDISK    root26-darwin.apfs（root26-darwin.sh 生成，/hakios 小系统盘）
#   IDENTITY   identity-v53.bin（arch/arm64/boot/mkidentity.py 从自己 IPSW 的设备树生成）
#   运行秒数   到时间自动正常关机回 Android；0 = 不限时。默认 300
set -euo pipefail
[ $# -ge 5 ] || { sed -n 2,13p "$0"; exit 1; }
OUT=$1 KERNEL=$2 FLASHBOOT=$3 RAMDISK=$4 IDENTITY=$5 SECS=${6:-300}
HERE=$(cd "$(dirname "$0")/.." && pwd)
[ ! -e "$OUT" ] || { echo "$OUT 已存在"; exit 1; }

# 和真机上部署的 v107 一样的参数（只有 epoch 和运行秒数可变）
ARGS="loader_return_after=$SECS epoch=$(date +%s) root_apfs=ufs_darwin ufs=2 ufs_write=1 var_apfs=1 bootcpu=7 -v cpus=7"
ARGS+=" arcturus_hud=0 touchscreen=1 buttons=1 backlight=2 scmi_perf=2"
ARGS+=" thermal=2 th_period_ms=250 th_trip=650 th_clear=580 th_critical=850 battery=1"
# GPU 开机 578 MHz（档 10），之后按负载在 160～1200 MHz 之间调（gpu_dcvs），温控只压上限
ARGS+=" gpu=1 gpu_speed=10 gpu_max=18 gpu_dcvs=1 gpu_thermal=1 metal=1 wifi=1"
ARGS+=" pandora_adsp=2 pandora_adsp_delay=15 pandora_slot=b pandora_spk=3 pandora_spk_live=1 pandora_amp=3"
ARGS+=" cpufreq=0 ddr=0 adsp=0 sound=0 cam=0 haptic=0 sensors=0 launchd_unsecure_cache=1"
ARGS+=" shutdown_quiesce=1 fb_dpu_probe=1 fb_new_ms=0 fb_dpu13=1 fb_hz=120"
# 存储读写都走内核自己的 UFS 驱动，不经过 loader
ARGS+=" ufs_native=1 ufs_var_native=1"
# CPU 两组按负载调频（scmi_gov），温控那一档只当上限
ARGS+=" scmi_gov=1"

python3 "$HERE/hakios-xnu-kernel/arch/arm64/boot/mkpayload.py" -o "$OUT" \
  kernel="$KERNEL" resident="$FLASHBOOT" ramdisk="$RAMDISK" identity="$IDENTITY" --cmdline "$ARGS"
python3 -c "import os,sys;p=sys.argv[1];n=os.path.getsize(p);open(p,'ab').write(b'\0'*(-n%4096))" "$OUT"
blocks=$(( $(stat -f %z "$OUT" 2>/dev/null || stat -c %s "$OUT") / 4096 ))
# 2,020,000 块起是原厂 boot_b 的备份，启动包不能超过 10,000 块
[ "$blocks" -le 10000 ] || { echo "启动包 $blocks 块，超过 10,000 块，会压到 boot_b 备份"; exit 1; }
echo "$OUT: $blocks 块"
shasum -a 256 "$OUT"
