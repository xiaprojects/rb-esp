---
name: firmware-build
description: Build one RB-Avionics firmware variant with ESP-IDF, selecting it through main/RB/BuildMachine.h. Use when asked to build, compile, or flash the firmware, to check that a change compiles on real hardware targets, or to produce a .bin. Encodes the backup/restore procedure that keeps the maintainer's working BuildMachine.h intact.
---

# Build a firmware variant

`main/RB/BuildMachine.h` selects the product line, display and feature set. It is **tracked
and generated**: the build scripts overwrite it from one of 60 templates. It is also
**currently modified in the working tree**, which makes the obvious cleanup step dangerous.

## The one rule

**Never restore `BuildMachine.h` with git.** `git checkout main/RB/BuildMachine.h`,
`git restore`, and `git stash` all discard the maintainer's working configuration. Back it
up to a scratch file and restore from that copy.

## Procedure

Use `BuildMachine-2.0.sh` (the script CI runs), in a scratch copy of the tree so the
maintainer's `BuildMachine.h`, `sdkconfig` and `build/` are never touched:

```sh
# 0. Find the toolchain. EIM installs ESP-IDF under ~/.espressif but NOT on PATH.
ls ~/.espressif/tools/activate_idf_*.sh   # use v5.5.5: matches sdkconfig and CI

# 1. Copy the working tree (uncommitted work included) to scratch
SRC=$SCRATCH/rb-build/src
mkdir -p "$SRC"
rsync -a --delete --exclude build --exclude 'build*/' --exclude .git ./ "$SRC/"

# 2. Build one or more variants, by "<prefix><template>" glob
cd "$SRC"
source ~/.espressif/tools/activate_idf_v5.5.5.sh >/dev/null
PIXEL_CLOCKS=20 ./BuildMachine-2.0.sh "RB-02-TOUCH-30hz-GPS-2.8" "RB-05-*TRAFFIC-2.8"
# -> $SRC/build/RB-<version>/pixelclock-20/<prefix><version>-<template>.bin
```

The script appends the two defines no template has — `RB_VERSION` (a string literal;
`RB02.c` concatenates it) and `EXAMPLE_LCD_PIXEL_CLOCK_MHZ` (the ST7701S 2.1/2.8/4.0
drivers fail with it undeclared) — passes `-DJOINED_DISCORD=1`, merges bootloader +
partition table + app, and restores `BuildMachine.h` on exit. Only variants listed in the
script can be selected; `LIST_ONLY=1 ./BuildMachine-2.0.sh` prints them. Without `.git`
the version falls back to the date — fine for a compile check. The first build is about
3 minutes; later ones in the same copy are incremental. Errors: `grep -n 'error:'` in the log.

If you must build a template the script does not list, do it by hand in the scratch copy:
copy the template over `main/RB/BuildMachine.h`, append both defines, and run
`idf.py -DJOINED_DISCORD=1 app`.

## Choosing templates

List them with `ls main/RB/BuildMachine-Template-*.h`. Names read
`RB-<line>-<TOUCH|NONTOUCH>-30hz-<features>-<display>`.

Feature flags gate almost every module, so one build proves little. Pick templates that
actually compile the code you changed:

| Changed | Build at least |
|---|---|
| GPS / NMEA parsing in `RB02.c` | a `GPS` template |
| traffic: `RB05_*`, radar, traffic list | a `TRAFFIC` template (BLE) **and** a `USB` one (`RB_ENABLE_USB_FLARM`) |
| engine monitoring `RB04_*` | an `EMS` template |
| `RB02_NavCore.c` | a template defining `RB_ENABLE_NavCore` |
| moving map | a `MAP` template |
| display / touch drivers | one 2.1 and one 2.8 template |

Confirm a flag's coverage before assuming:

```sh
grep -l RB_ENABLE_TRK main/RB/BuildMachine-Template-*.h
```

## Flashing

The script's output is already a merged image for offset 0x0. Flashing to a device is the
user's call: ask first, naming the image and the port, and never guess a port. Check what is
connected first. A bench unit may be a different product line than the image you built.

```sh
esptool.py --chip esp32s3 -p /dev/ttyACM0 write_flash 0x0 <merged>.bin
```

## Expected failure

Firmware builds hit the deliberate `#error` in `main/RB/RB02.h` unless `JOINED_DISCORD` is
defined: pass `idf.py -DJOINED_DISCORD=1 app` (`main/CMakeLists.txt` turns it into the C
define; the `BuildMachine*` scripts and CI already do). That is upstream policy, not
a bug to fix. If the build stops there, report it and ask — do not edit the guard.

## When ESP-IDF is absent

Only after step 0 found no `activate_idf_*.sh` and `idf.py` is not on PATH. Say plainly that the firmware was not compiled, run the
host tests instead (`test/host/README.md`), and if the change is confined to one
translation unit consider extracting the edited functions into a scratch file with stub
dispatchers and compiling that with `gcc -std=gnu17 -Wall -Wextra` — it catches real syntax
and type errors in exactly the code you touched. Never report a build as passing when it did
not run.
