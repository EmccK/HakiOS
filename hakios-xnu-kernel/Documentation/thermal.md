# Thermal limiter

The phone heats up: before graphics were removed, a GPU sensor read 69.1 °C (`darwin26-boot.md`, item 14), and
`cpufreq=1` runs every core group at its top row with nothing holding it back. The kernel side is
`drivers/board/thermal.c` (the arithmetic is in
`board/thermal_core.h`). It is device-independent: the sensor and frequency controller addresses come
from the board's files.

## What it does

Once a second (`th_period_ms`), it reads every sensor of both TSENS controllers that has a reading. It never
writes to them, and it ignores implausible readings (below −40 °C or above 150 °C). Then, from the hottest reading:

| Hottest | Processors (each EPSS group's frequency row) | Panel |
| --- | --- | --- |
| ≥ `th_trip` (70.0 °C) | one row lower each second, down to the group's floor (1.0 GHz for the small cores, 1.1 GHz for the big ones) | capped, linearly down to 60 % |
| between `th_clear` and `th_trip` | stays where it is (hysteresis) | stays |
| ≤ `th_clear` (62.0 °C) | one row back each second | the cap rises with it |
| ≥ `th_critical` (95.0 °C) | the floor at once | 60 % |
| no reading at all | stays where it is: not knowing how hot it is is no reason to give rows back to a phone held back because it was hot | stays |
| a sensor that had readings silent, the others cool | nothing given back (held further if another is hot) until it answers again: the silent one may be the hot one | stays |

The limiter never raises a group above the row it found at start: without `cpufreq=1` the groups stay at their
300 MHz and it never writes. At the end of the run the rows are restored, so the loader is not left slow.

The panel's cap goes to `hakios_backlight_set_cap()` (`Documentation/backlight.md`, `hw.backlight.cap`): an AMOLED
at full white is heat as well, and an iPhone dims when hot. By default the GPU keeps the boot vote.

## Pandora: experimental Adreno 840 limiter

`gpu_thermal=1` opts into **supervised, time-limited testing only**. It needs `gpu=1`, `battery=1`,
`scmi_perf=2`, `thermal=2` and a short polling interval (250 ms for Pandora). With 18 CPU steps, steps
0 / 1–6 / 7–12 / 13–17 / 18 request 342 / 282 / 222 / 191 / 160 MHz respectively, never above the
boot ceiling. The GMU gets an OPP and its bandwidth vote together. No complete reading requests the
lowest OPP. Recovery requires two seconds of cool readings per OPP. `gpu` on a thermal trace is the
acknowledged OPP in MHz, not a frequency measurement; 0 means unavailable or unknown.

A runtime vote has a 2 ms polling budget. An unconfirmed vote disables upward changes for this boot;
only minimum votes are retried, at least one second apart. Three failures, loss of the GPU, three hot
samples (≥90 °C), three seconds without a complete TSENS poll, or a raw BQ27z561 temperature ≥40 °C
or implausibly low request a guarded shutdown. A missing first limiter or gauge update by 45 s, or 15 s
without a subsequent gauge update, also requests shutdown. The thresholds are conservative test policy,
not manufacturer limits. TSENS and the battery gauge do not measure the case temperature.

The kernel checks the guard from the loader stop poll (~1 s), not from user space. Guard, USB stop and
expiry share `hakios_graceful_shutdown()` with admission closed before the data sync. The timer is capped
at 300 s even if absent or set to zero. Shutdown itself takes additional time. This needs a functioning
kernel scheduler and a working return path; it is not a hardware cutoff. Returning to the USB loader does
not reboot Android. Two 90 s USB RAM tests on Pandora confirmed all four down-vote ACKs and
timed return, including one run with the persistent data volume, Wi-Fi and speaker DSP. Neither
exercised up-votes, fault-triggered shutdown, or long-term operation.

## Pandora: experimental SCMI startup ceiling

`scmi_boot_cap=1` is off by default. Use only for supervised Pandora boots with `scmi_perf=2`,
`thermal=2`, `gpu_thermal=1`, battery monitoring and a working timed loader return. This option
changes the **first** SCMI requests, before the thermal thread runs. Do not combine it with
unmonitored operation: the thermal thread handles release, and only the guarded loader polls alarms.
On the observed two-domain tables (tops 27/26, floors 11/8), the first targets are 19/18.
They are indices, not MHz. Both first requests require successful status and matching LEVEL_GET;
a fast-channel store alone does not prove a clock rate. Incomplete discovery skips both raises.
An unconfirmed first request stops further raises; thermal requests the floors of available domains
and reports an alarm to the guarded loader. The original firmware levels are still restored on exit.

During the first four seconds of thermal polling the CPU uses the more restrictive of eight steps
and the normal thermal step. Afterwards, on a complete sample, an equally strict normal step can
take over immediately; otherwise only a complete sample at or below `th_clear` releases one row.
No catch-up jumps after refused up-votes. The normal step, GPU and backlight mapping, critical
clamp, missing-sensor rules and stop thresholds are unchanged. `hw.thermal.step` is the normal
step, not the extra CPU hold. Logged rows are requests; runtime fast-channel writes have no
individual readback. This candidate has host tests, not a measured power or temperature benefit.

## Guarded loader return: opt-in user task suspension

`shutdown_quiesce=1` is a terminal experiment, not system sleep. Default off. It requires the
`gpu_thermal=1` guarded shutdown, a kernel task caller, a loader return stub and the 25 s failsafe,
and a writable `/dev/ufs_darwin_var` mounted at `/private/var`. The UFS handoff must have no legacy
archive saver or owner. Reservation blocks new legacy registration/claims, not APFS or device I/O.
If the prerequisites fail, `user suspension skipped` is logged on the opted-in guarded path and the
original sync still runs. Do not use this option for an archive-backed RAM data volume.

After arming the failsafe and closing GPU submission, the kernel takes XNU's system suspend path
under the task-list lock. Existing kernel and driver tasks are excluded by XNU. New tasks inherit
the suspended state. No PM wake may reverse this final hold. No storage lock is held across the walk.
`userspace suspend walk returned` does **not** imply a clean volume: in-flight kernel writes, dirty
pages and deferred transactions must still drain. Check `walk_ms`, `dirty again after commit`,
`shutdown sync returned` with all mounts and zero errors, and the actual loader return separately.
This is not a userspace app-save mechanism or a bound on the duration of in-kernel work. The time to
suspend is included in the 25 s budget. Two Pandora USB RAM trials with planned host stops
completed a single APFS walk each (6218 and 4926 ms), reported a successful sync and returned
to the loader about 9 and 7 s after stop. These do not validate every in-flight write, a device
failure, a thermal trip or the timer path; retain the failsafe and check the sync result separately.

## Boot arguments and sysctl

| Boot argument | Default (`boot26.py`) | |
| --- | --- | --- |
| `thermal=0/1/2` | 0 (1) | off; read and log the hottest sensor every 10 s; hold back |
| `th_trip=`, `th_clear=`, `th_critical=` | 700, 620, 950 | tenths of a degree; must satisfy clear < trip < critical, otherwise the defaults are used |
| `th_period_ms=` | 1000 | 100 to 10000 |

`sysctl hw.thermal`: `hottest` (tenths of a degree), `step`, `most`, and `trip`/`clear`/`critical`, which root can
change while running, for tuning without a new kernel.

## Device data

The driver reads the board's row (`hakios_board()`): `thermal { }` and `cpufreq { }` of the SoC's file, and
`thermal { }` of the board's. For the SM7350 and SM7325 phones so far, whose board files are their
packages on the `devices` branch:
- TSENS `tsens_tm_physical` at 0x0c263000 and 0x0c265000;
- EPSS at 0x18591000, three groups of 0x1000;
- floors 1000/1100/1100 MHz.

`tools/boards.py new --dts` reads the first two from a device tree. A board without `thermal { }` is
told so and nothing is read. Without `cpufreq { }` in its SoC file the limiter only looks.

## Testing

`workbench/run.sh` runs:
- `a840_thermal_test.c`: OPP ceilings, recovery, ACK header matching, lost votes and guard deadlines.
- `thermal_test.c`: the arithmetic (sensor word, hottest reading, steps, hysteresis, rows, panel cap).
- `thermal_driver_test.c`: the driver itself, unchanged, against a model of two TSENS controllers and three EPSS
  groups. Scenarios:
  - off by default
  - looking only
  - heating then cooling, row by row, with the panel cap
  - hysteresis
  - critical, with restore at the run's end
  - never raising when `cpufreq` is off
  - silent sensors (all of them, or the hot one alone): nothing given back
  - tuning at run time
  - an unknown board
  - a contradictory policy

The tests run on the host and under qemu-aarch64.

On the phone:
1. `boot26.py` (`thermal=1`): the log gets `thermal: hottest sensor NN.N C` every ten seconds. These are the first
   numbers to compare with Android's readings for the same sensors.
2. `--boot-arg thermal=2`: under load (`cpuload=1000`), `thermal: ... held back N of M` should appear around
   70 °C, and the temperature should level off.
