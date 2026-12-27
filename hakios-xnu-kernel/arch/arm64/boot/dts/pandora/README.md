# Xiaomi 17 Pro (`pandora`)

| | |
| --- | --- |
| Device | Xiaomi 17 Pro (`25098PN5AC`, slot `_b`, HyperOS 4.0.8.0.XBLCNXM) |
| SoC | Snapdragon 8 Elite Gen 5 (`SM8850` / `canoe`, Adreno 840v2 `0x44050a31`); `soc.dtsi` |
| State | Boots Darwin 27.2 (`24B119`, iPhone18,1 userland) to the GPU-accelerated Home Screen with 7 cores, touch, buttons, RTC, DCS backlight, real battery, SCMI 4.0 CPUFreq/TSENS thermal, Adreno 840v2 Metal GPU, and 52 GiB `/private/var` APFS persistence (verified on hardware 2026-12-21, v58). |

## State

All items below marked "Working" were verified directly on Xiaomi 17 Pro hardware running Darwin 27.2 (`24B119`, iPhone18,1 userland, 2026-12-21, v58).

| What | Feature / boot argument | State |
| --- | --- | --- |
| Boot to the home screen | `root_apfs=ufs_darwin ufs=2 bootcpu=7 cpus=7` | Working (v45–v58; 7 cores online including 2× 4.40 GHz Prime + 5× 3.63 GHz Performance) |
| Persistent `/private/var` | `ufs_write=1 var_apfs=1` | Working (v53–v58; 52.00 GiB APFS volume on `darwin` blocks `3,145,728..16,777,210`) |
| Touch | `touch-s3910p` / `touchscreen=1` | Working (v49–v58; Synaptics S3910P TouchComm v1 over GPIO bitbang SPI, 0 errors) |
| Buttons & RTC | `buttons-pmic` / `buttons=1` | Working (v50–v58; PMK8850 PON power/vol-down via SPMI v8, TLMM GPIO 101 vol-up, PMK8850 RTC) |
| Brightness | `backlight { }` / `backlight=2` | Working (v51–v58; DSI0 DCS `0x51` `7..5460`, both Settings and Control Center sliders) |
| Battery fuel gauge | `battery-bq27z561` / `battery=1` | Working (v52–v58; BQ27z561 over QUP1 SE5 GPI DMA + SMMU, real SOC in status bar) |
| CPU frequency & thermal | `scmi_perf=2 thermal=2 th_trip=800 th_clear=740` | Working (v54–v58; SCMI 4.0 dual-domain Fast Channels up to 3.63/4.40 GHz + 7-zone TSENS closed-loop throttling) |
| GPU (Adreno 840v2 + Metal) | `gpu-a840` / `gpu=1 metal=1` | Working (v55–v58; 578 MHz GMU HFI, PAS 13 ZAP, SMMU v2 dual-bank, Mesa 26.2.5 `libannibaleair` + `HakiosMetal.bundle`, 3,340+ `backboardd` commits with 0 hangs/errors; optional v59 read-only `hostBuffer` zero-copy optimization pending to lift ~15 fps to 60–120 fps) |
| Wi-Fi (WCN7860) | `wifi=0` | Not yet ported (Batch 3) |
| Audio (ADSP), camera, haptics, sensors | `adsp=0 sound=0 cam=0 haptic=0 sensors=0` | Not yet ported (Batch 3+) |

`tools/boards.py status pandora` lists feature status.

## Where the values come from

- Live Android device tree extracted read-only from the phone (`out/pandora-fdt.dtb` / `out/pandora.dts`) and `/proc/iomem` (`out/pandora-iomem.txt`).
- Xiaomi official SM8850 open-source kernel (`Xiaomi_Kernel_OpenSource`, `popsicle-w-oss` branch) for display/GCC/GPUCC clock offsets.
- On-device UEFI/XBL slot `_b` firmware binaries and Adreno 840v2 firmware (`gen80200_gmu.bin`, `gen80200_sqe.fw`, `gen80200_zap.mbn`).

## What a boot needs besides this package

- Mu-Silicium SM8850 UEFI build adapted for pandora (`port/mu-silicium-build`, `out/pandora-v53-usb-storage-debug.img`) booted via `fastboot boot` (unlocked bootloader, slot `_b`).
- iOS 27.2 (`24B119`, iPhone18,1) IPSW unpacked with `darwin/tools/unpack.sh`, pacstripped + FIPS-patched, built into `--metal` system volume (`system27-v53-metal.apfs`) on the `darwin` partition, plus `flashboot.apfs`, `root26-darwin.apfs`, and `identity-v53.bin`.

## Notes

- Keep the device on slot `_b`; the UEFI binary patches match slot `_b` XBL firmware.
- `board.dts` `storage {}` write boundary (`write-first = 2042368`) protects the read-only system volume (`0..1,974,095`) while permitting writes to the 52 GiB `/private/var` APFS data volume (`3,145,728..16,777,210`).
- `iPhone18,1` (`24B119`) requires `inject_secure_indicator.m` in `libhakios-sb.dylib` to guard `CASecureIndicatorLayerInvalidName`, and `gpu_draws()` in `inject_sb.c` checks `metal=1` + `HakiosGPU` to keep Liquid Glass vibrancy enabled.
