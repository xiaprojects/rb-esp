# rbsim: headless simulator

`rbsim` runs the RB-Avionics firmware on a Linux (or macOS) host, without a
device and without a window, and writes PNG screenshots of the display.

It compiles the real application (`main/RB/*.c`, the same files the firmware
builds) and the real LVGL 8.4 from `managed_components/`, with the firmware's own
LVGL configuration from `sdkconfig`. Only the layer below is faked: ESP-IDF,
FreeRTOS and the hardware drivers (IMU, barometer, panel, touch, SD card, UART,
Bluetooth). So a screenshot is what the firmware draws, pixel for pixel, on the
panel size the template selects.

Uses:

* screenshots for documentation, the wiki and videos, the same every run;
* trying a screen on a display that has no driver yet (`RB_SIM_WIDTH/HEIGHT`);
* checking a layout change on every product line and display size without
  flashing 60 images;
* replaying recorded sentences (GPS, FLARM, `$RBATT`, `$RBEMS`) into the screens.

## Build

No ESP-IDF needed: CMake ≥ 3.16 and a C compiler. zlib is optional (smaller PNGs).
`managed_components/lvgl__lvgl` must exist, which any `idf.py` build fetches.

```sh
cmake -S simulator -B build/sim/gps28 -DRB_SIM_TEMPLATE=RB-02-TOUCH-30hz-GPS-2.8
cmake --build build/sim/gps28 -j8
./build/sim/gps28/rbsim --info
```

One build directory per template: `RB_SIM_TEMPLATE` is the template file's name
between `BuildMachine-Template-` and `.h`. Configure lists them when the name
is wrong.

**The maintainer's tree is not touched.** The template decides what compiles
(`RB02_Defines.h` includes `BuildMachine.h` by quoted path, which no include path
can shadow), so CMake copies `main/` into the build directory with the template
as its `BuildMachine.h`. `main/RB/BuildMachine.h` is never read or written.
Editing a source under `main/` re-copies it on the next build.

Options:

| CMake option | |
|---|---|
| `RB_SIM_TEMPLATE` | the template to simulate (default `RB-02-TOUCH-30hz-GPS-2.8`) |
| `RB_SIM_WIDTH`, `RB_SIM_HEIGHT` | a panel size of your own, for a display with no template yet |
| `RB_SIM_VERSION` | the `RB_VERSION` string the screens show (default `sim`) |
| `RB_SANITIZE=ON` | AddressSanitizer + UBSan |

## Run

```sh
rbsim [options] [script ...]
rbsim -e "gps 45.5 9.2 3000 110 90" -e "tab SPD" -e "shot spd.png"
rbsim -o shots simulator/examples/rb02-gps-tour.rbsim
```

| Option | |
|---|---|
| `-e CMD` | one script command; mixed in order with script files |
| `-o DIR` | where relative screenshot paths go |
| `--sdcard DIR` | `DIR` is the SD card: `/sdcard/...` opens `DIR/...` (map tiles, `check.txt`, licence). Without it there is no card |
| `--nvs FILE`, `--save-nvs FILE` | load the settings before power-on / write them at exit |
| `--tabs`, `--info` | the build's screens; its panel and features |

stdout is the device's USB console: what the firmware prints (`$RBDSP`, the NMEA
output). The simulator's own messages go to stderr. `RBSIM_LOG=I` (or `E W D V`)
shows the firmware's `ESP_LOGx`.

A run takes milliseconds: time is simulated, so the 10 s boot workflow is not
waited for, and the same script gives the same pixels every time.

### Scripts

One command per line; `#` starts a comment. `rbsim -e help` lists them all.

```
# Before power-on: the world the sensors see
date 2026-12-16 14:30:00          # RTC, UTC
altitude 2500                      # pressure altitude, ISA; the firmware applies QNH
attitude 5 20 045                  # pitch, roll, heading (aviation order)
turn 3                             # deg/s, positive right; the heading follows it
gps -34.45 -58.59 2500 105 045     # lat lon ft kt track: RMC + GGA every second

wait 6s                            # the first wait/tab/shot/touch powers on
tab AAT                            # a screen by name (--tabs lists them)
shot aat.png 2                     # screenshot, 2x
touch 400 240                      # tap; press / release / swipe X1 Y1 X2 Y2
feed recording.nmea auto 50        # a file, line by line, 50 ms apart
```

Commands before the first one that needs the firmware running (`wait`, `tab`,
`shot`, `touch`, `feed`, `usb`, `ble`, ...) take effect before power-on: that is
where `date`, `nvs` and the initial sensor values belong. `boot` powers on
explicitly.

Inputs reach the same entry points as on the device:

| Command | Goes to |
|---|---|
| `uart LINE` | the GPS UART, read by `RB02.c`'s own `uart_read_bytes()` poll |
| `usb LINE` | the parsers `RB_Usb.c` calls for one console line, under the same `#if`s |
| `ble LINE` | `RB05_FlarmParser_FeedStream()` in 20-byte pieces, as the GATT notify handler |
| `nmea BODY` | `$BODY*checksum` to the build's NMEA input (UART, else USB) |
| `gps ...` | the same, generated once per simulated second |

An input the build does not have is an error, not a silent drop.

`examples/` has one script per product line; their `feed` paths point at
the host test fixtures (`test/host/fixtures/`), relative to the script.

### Settings (NVS)

The fake NVS starts empty, as a device never configured. `--nvs FILE` loads a text
file, `--save-nvs FILE` writes one, and `nvs [NS/]KEY TYPE VALUE` sets one entry
(namespace `storage` when omitted):

```
# namespace  key          type value
storage      speedGreen   u16  60
storage      speedYellow  u16  140
storage      gmeter_max   i8   4
```

Types: `u8 i8 u16 i16 u32 i32 u64 i64 str blob` (blob in hex). A run with
`--save-nvs` after changing settings on the SET screen shows the keys the
firmware uses.

## The screenshot library

`screenshots.py` shoots every screen of every template into
`screenshots/<version>/<display>/<RB model>/<feature>/`, with a gallery and a
manifest, and compares two such trees pixel by pixel (`check VERSION` is the UI
regression test). `screenshots/README.md` describes the layout, the flight every
build gets and the commands. It reads `rbsim --info`, whose `inputs` line says what
a build can be fed (`gps traffic ems remote usb ble`).

## A new display

```sh
cmake -S simulator -B build/sim/new-368x448 \
      -DRB_SIM_TEMPLATE=RB-02-TOUCH-30hz-GPS-2.8 -DRB_SIM_WIDTH=368 -DRB_SIM_HEIGHT=448
```

`RB_SCREEN_WIDTH` / `RB_SCREEN_HEIGHT` (`main/RB/RB02_Screen.h`) take the
given size; a template can set them the same way for a real new panel. Screens
laid out from `RB_SCREEN_*` follow; those drawn from the 480×480 image assets
(`RB_SCREEN_ASSET_SIZE`) do not, which is what this shows.

Screenshots of a round panel have transparent corners, where the glass ends.
A panel that is not square, or a template with `RB_02_DISPLAY_IS_SQUARE`, is
rectangular; `shape round|square` overrides it.

## What is simulated, and what is not

| Part | In the simulator |
|---|---|
| Application, screens, parsers, LVGL | the real code |
| IMU (QMI8658) | not compiled. `QMI8658_Loop()` sets the attitude, turn rate and load the script gives; calibration is accepted at once. The Madgwick filter is not run: its tests are in `test/host` |
| Barometer (BMP280) | not compiled. The script's pressure goes through the firmware's ISA altitude and variometer (`RB02_BarometerAltitude()`) |
| RTC (PCF85063) | counts from `date`; the firmware's writes move it |
| GPS UART, USB console, BLE | the inputs above. The firmware's tasks are not started: the simulator calls their per-line dispatch itself |
| Magnetometer | no chip answers: "no magnetometer found" |
| SD card | `--sdcard DIR`, or absent |
| Panel, backlight, buzzer, battery | framebuffer; values only |

On the ESP32 `int32_t` is `long`, so the firmware prints it with `%ld`; on
x86-64 `long` is 64 bits and a negative value would print as 4294967290. The
link wraps `printf`, `sprintf` and `snprintf` and drops a single `l` length
modifier (`hal/printf_esp32.c`), so the screens show what the device shows.
Simulator code that prints 64-bit values uses `fprintf` with `<inttypes.h>`.

The simulator is single-threaded: the device's tasks run interleaved on the
simulated clock (`sim_run_ms()` in `src/sim_main.c`: the LVGL timers, then
`main.c`'s `Driver_Loop()` every `10 + DriverLoopMilliseconds` ms). Races between
the device's tasks cannot show up here.

**Kept in step by hand** (a change there needs one here):

* `sim_feed_usb_line()` mirrors `RB_Usb.c`'s per-line dispatch;
* `sim_run_ms()` mirrors `main.c`'s `Driver_Loop()`;
* `getGFactor()` and `unwrapAngle()` in `hal/driver_fakes.c` are copies from
  `QMI8658.c`; `Get_BMP280()` is the part of `BMP280.c` after the I2C read.

The screen name table in `src/sim_main.c` follows `RB02_Navigator.h`'s
conditional enum and is compile-checked against it; at run time rbsim warns if
the firmware created a different number of tabs.

Not covered: the panel drivers and touch controllers themselves (colour order,
tearing, rotation), timing on the device, and the commercial licence. A
commercial-licence template shows MISSING LICENSE as the device does unless the
`--sdcard` folder holds a `license.txt` valid for the simulator's serial,
`02524253494D` (the ID the settings screen shows). Keep that file in
`simulator/sdcard/`, which is git-ignored, and pass `--sdcard simulator/sdcard`;
like the key generator, it never goes into the repository.

## Layout

```
simulator/
  CMakeLists.txt     copies main/ with the template, builds LVGL and rbsim
  src/               simulator core: run loop, display, PNG, script
  hal/               ESP-IDF / FreeRTOS / driver fakes; hal/include shadows the IDF headers
  examples/          one script per product line
  screenshots.py     the screenshot library: generate, compare, check
  data/sdcard/       the simulated card's files (check.txt)
  sdcard/            git-ignored: license.txt for the commercial builds
```

`hal/` is separate from `test/host/stubs/`: the host tests replace LVGL with a
recording fake, the simulator needs the real one.
