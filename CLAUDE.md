# RB-Avionics firmware (rb-esp)

Open-source aviation instrument firmware for ESP32-S3 displays: attitude, altimeter,
variometer, GPS, engine monitoring and FLARM/ADS-B traffic. ESP-IDF (>= 4.4) + LVGL 8.4,
pure C. Public repo with a worldwide builder community; see `README.md` for the product
lines (RB-01..RB-09) and the wiki links.

---

## Read this before touching anything

**1. Everything under `main/` is CRLF** — except `main/QMI8658/QMI8658.c/.h`, which are LF.
Preserve whichever a file has. A tool that rewrites a file with the other ending
produces a whole-file diff and destroys `git blame`. When scripting an edit, read and
write in binary and put the file's own line ending in the replacement text:

```python
s = open(path, "rb").read()
s = s.replace(old.replace("\n", "\r\n").encode(), new.replace("\n", "\r\n").encode())
open(path, "wb").write(s)
```

Check afterwards with `file main/RB/<file>` — it must still say `CRLF line terminators`.

**2. The working tree carries the maintainer's uncommitted work.** Dozens of tracked
files are modified and whole directories that `main/CMakeLists.txt` references are
untracked. **Never `git add -A` or `git add .`** and never `git checkout --` a file you
did not modify. Stage only paths you created or deliberately changed, by name.

**3. `main/RB/RB02.h` ends with a deliberate `#error`**, guarded by `#ifndef JOINED_DISCORD`
(and `RB02.c` has a matching trap):

```c
#ifndef JOINED_DISCORD
 #error You shall not compile yourself, please use the official releases and join the discord community
#endif
```

This is upstream policy — casual cloners are meant to use the official binaries. Builds opt
in with `idf.py -DJOINED_DISCORD=1 ...`: `main/CMakeLists.txt` turns that CMake option into
the C define, and every `BuildMachine*` script (hence CI) passes it. The host test harness
defines `JOINED_DISCORD` directly. Do not remove the guard, and do not edit it out in CI.

**4. The traffic sources are closed.** `RB05_FlarmParser.c`, `RB05_Traffic.c`, `RB05_Radar.c`,
`RB05_ESP_Bluetooth.c` and `RB_LicenseKeygen.c` are **stubs** here; the real ones are in the private
`rb-esp-commercial`. `main/RBCommercial.cmake` picks them for the firmware, the host tests and the
simulator: `-DRB_COMMERCIAL_DIR=`, then the environment variable, then `../rb-esp-commercial`; `OFF`
forces the stubs. Edit the closed code only there, never copy it here, and when public code needs a new
function of it, add the declaration to the header and an empty one to the stub. The headers are public.

---

## Build (firmware)

There is no single build. `main/RB/BuildMachine.h` selects the product, display and feature
set, and 81 templates in `main/RB/BuildMachine-Template-*.h` are the supported combinations.
The Windows `BuildMachine*.bat` scripts loop over them; on Linux use `BuildMachine-2.0.sh`
(what CI runs), which takes glob patterns to build a subset:

```sh
source ~/.espressif/tools/activate_idf_v5.5.5.sh          # ESP-IDF v5.5.5, as sdkconfig and CI
PIXEL_CLOCKS=20 ./BuildMachine-2.0.sh "RB-02-TOUCH-30hz-GPS-2.8"
# -> build/RB-<version>/pixelclock-20/RB-02-<version>-TOUCH-30hz-GPS-2.8.bin (merged, flashable)
```

Without the closed sources the images go into `build/RB-<version>-public/`: stub traffic, zero licence
mask, not for release.

The script backs up and restores `main/RB/BuildMachine.h`, passes `-DJOINED_DISCORD=1`, and
appends the two defines the templates leave out — both **required**:

- `RB_VERSION` — `RB02.c` uses it in string concatenation (`"Version " RB_VERSION`), so it
  must be a string literal.
- `EXAMPLE_LCD_PIXEL_CLOCK_MHZ` (18 / 19 / 20; CI uses 20) — the ST7701S RGB panel drivers
  (2.1 / 2.8 / 4.0) fail with it undeclared. The 1.7 AMOLED (QSPI) and the 3.5 LCD (SPI) are built
  without it.

A bare `idf.py app` on a template misses both. The script still rewrites `BuildMachine.h`,
`sdkconfig` and `build/` in place; to leave the maintainer's tree untouched, rsync it
(without `build/` and `.git`) to a scratch directory and run the script there.

Template names read `BuildMachine-Template-RB-<line>-<TOUCH|NONTOUCH>-30hz-<features>-<display>.h`,
e.g. `RB-02-TOUCH-30hz-GPS-2.8`. Display is 1.7 / 1.8 / 2.1 / 2.8 / 3.5 / 4.0. Feature tokens include
`GPS`, `MAP`, `EMS`, `TRAFFIC`, `USB`, `BT`, `AAT`, `SPD`, `TRK`, `TRN`, `ALD`, `GMT`,
`LIGHT`, `MAG` (standalone compass, no GPS), and `*DIAG` / `DEBUG` for diagnostic builds.

The `RB-<line>` of a template is its `RB_PRODUCT_LINE`; the 12 `RB-02-*TRAFFIC*` templates are product 5, a known
exception. A new variant goes into both `BuildMachine-2.0.sh` and `.bat`, under the same name. A release tag is `N.N.N` with
one digit in each part (after `1.7.9` comes `1.8.0`): RB-01 compares `1.7.4` as 174, and the scripts refuse `1.7.10`.
`test_variant_names` checks all of this.

Pick a representative set when verifying a change, not just one — the `#ifdef` paths differ
a lot. A change touching GPS parsing needs a `GPS` template; one touching the radar needs a
`TRAFFIC` template. ESP-IDF is often installed by Espressif's EIM installer under
`~/.espressif` but **not on PATH**: check `ls ~/.espressif/tools/activate_idf_*.sh` before
concluding there is no toolchain. If there really is none, say so rather than claiming a
build passed.

## Build and run (host tests)

Native unit/integration tests for logic that does not need an ESP32. No ESP-IDF required.

```sh
cmake -S test/host -B build/host-tests
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

Sanitizers (some defects only show here):

```sh
cmake -S test/host -B build/host-asan -DRB_SANITIZE=ON
cmake --build build/host-asan
ASAN_OPTIONS=detect_leaks=0 ./build/host-asan/test_traffic
```

**`test/host/README.md` is the reference** for the stub layer, the fixtures, the transport
simulator, the dump1090 → `$PFLAA` converter, and how to add a suite. Read it before
extending the tests; do not re-derive it.

Current state: 22 suites (23 with `test_traffic`) and no ignored test. Keep it that way — a new failure or a new ignore should be deliberate and
mentioned.

**`test_gps` compiles a slice of `RB02.c`**, cut out at configure time from the
`#ifdef RB_ENABLE_GPS` before `nmea_GGA_UpdatedValueFor()` to the `#endif` after
`NMEA_ParseBuffer()`. Editing `RB02.c` re-runs the cut. If you restructure that region,
configure fails naming the marker it lost: update the markers in `test/host/CMakeLists.txt`.

**The suites inherit their feature flags from `main/RB/BuildMachine.h`.** `RB02_Defines.h`
includes it by quoted path, so the host build cannot shadow it, and whichever config happens
to be in the tree decides what compiles. The committed version has `RB_ENABLE_TRK` on and no
Bluetooth, which compiles the traffic module out entirely — so `test_traffic` is **skipped**
on it. `test/host/CMakeLists.txt` detects this and prints why, rather than failing to link:

```
-- BuildMachine.h: traffic=FALSE RB_ENABLE_TRK=TRUE
-- Skipping test_traffic: ... the traffic module is compiled out.
```

`test_traffic` is also skipped without `rb-esp-commercial`, so CI never runs it: run it here before a
release. CI pins a known config (safe there — the checkout is throwaway) and fails if any other suite
was skipped.

## Screenshots (headless simulator)

`simulator/` builds the real application and LVGL 8.4 for the host, one build dir per
template, with ESP-IDF and the drivers faked, and writes PNGs. No ESP-IDF needed;
`simulator/README.md` is the reference.

```sh
cmake -S simulator -B build/sim/gps28 -DRB_SIM_TEMPLATE=RB-02-TOUCH-30hz-GPS-2.8
cmake --build build/sim/gps28 -j8
./build/sim/gps28/rbsim -o shots simulator/examples/rb02-gps-tour.rbsim
```

It copies `main/` into the build dir with the template as `BuildMachine.h`, so the
maintainer's `main/RB/BuildMachine.h` is untouched. `-DRB_SIM_WIDTH/HEIGHT` lays a
build out on a panel that has no template yet. Its `sim_feed_usb_line()` and
`sim_run_ms()` mirror `RB_Usb.c` and `main.c`'s `Driver_Loop()` by hand: change
them together.

`screenshots/<version>/` holds every screen of every template, made by
`python3 simulator/screenshots.py generate`. After a UI change,
`python3 simulator/screenshots.py check <version>` shows which screens changed
(`screenshots/README.md`).

---

## Architecture

**One ESP-IDF component.** Everything is in `main/`, registered by `main/CMakeLists.txt`.
`main.c` brings up the drivers and calls `RB02_Main()`; `main/RB/RB02.c` (5600 lines) is the
application: screen construction, the LVGL tick dispatch, and the input parsers.

**Only 42 of the 152 `.c` files are compilation units.** The rest are `#include`d as source
text from another file — LVGL image data (`main/RB/images/*.c`), per-display LCD drivers
(`ST7701S_28.c` from `ST7701S.c`), touch controllers, and some logic
(`RB04_NMEA_Parser.c` from `RB04_EMS.c`, `RB_Usb.c` from `main.c`). Consequences:

- Adding a file to `main/CMakeLists.txt` that is already `#include`d gives duplicate symbols.
- `static` helpers in those files are not linkable from elsewhere (e.g.
  `parse_int_token()` in `RB04_NMEA_Parser.c`, the only correct numeric parser in the tree).
- A host test for such a file must compile it together with its includer.

**`RB_02_DISPLAY_40` (Waveshare ESP32-S3-Touch-LCD-4)** has no TCA9554: a CH32V003 at 0x24
(`main/EXIO/CH32V003.c`, built from `TCA9554PWR.c`) owns the power rail, LCD/touch resets, buzzer,
backlight PWM and battery ADC. Never call `Set_EXIO()` on it. GPIO43/44 are RS485 there, so its
templates have no `RB_ENABLE_UART`. It has **no QMI8658** (footprint only): `QMI8658.c` detects that at
init and skips the IMU, and its backlight PWM is active low.

**The `*-USBHOST` images turn the USB port round** (`RB_ENABLE_USB_HOST`, RBP-015): the unit is the host of a
knob (RB-11, RB-12) plugged into it. There is then no console, hello or `$RBCMD` on USB, `RB_ENABLE_CMD` is off, and
only the BOOT button gets the unit back into flashing. `BuildMachine-2.0.*` builds them in `build/usbhost` with
`-DRB_USB_HOST=1`, which adds `sdkconfig.defaults.usbhost` and the component `usbhost/` (Espressif's CDC driver); no
other image has either. **Never set DTR or RTS on the knob**: they reset it. The driver is built without its
`ESP_ERROR_CHECK()`, which would restart the unit when a knob is pulled out while it is being opened.

**`RB_02_DISPLAY_35` (Waveshare ESP32-S3-Touch-LCD-3.5)** is a 320x480 SPI panel (ST7796), but the
application still draws a 480x480 canvas (`RB_SCREEN_*` stay 480): `LVGL_Driver.c` reduces each stripe 3:2
in the flush and centres it, and `FT6336.c` maps the touch back (`LVGL_Driver/RB_PanelScale.c`,
`test_panelscale`). Areas are rounded to whole 3x3 blocks, so `LVGL_PORT_BUFFER_HEIGHT` must stay a
multiple of 3. I2C SDA is GPIO8, the battery is on the AXP2101, EXIO8 is the speaker amplifier (no buzzer).
The IMU is mounted turned by 180 degrees: `RB_IMU_ROTATED_180` (`RB02_Defines.h`) negates its X and Y, and
`RB_35_PANEL_ROTATE_180` turns panel, touch and IMU together for a USB connector at the top.

**`RB_02_DISPLAY_146` (Waveshare ESP32-S3-Touch-LCD-1.46)** is a 412x412 round QSPI panel (SPD2010, display
and touch). The application draws a 476x476 canvas, reduced 7:6 to 408x408 in the flush
(`LVGL_Driver/RB_PanelScale76.c`, `test_panelscale76`), and `SPD2010_Touch.c` maps the touch back. The SPD2010
only takes windows whose first column and width are multiples of 4, so areas are rounded to 14 columns and
7 rows, and `LVGL_PORT_BUFFER_HEIGHT` must stay a multiple of 7. Both resets and SD D3 are on the TCA9554
(EXIO1 touch, EXIO2 LCD, EXIO3 D3); EXIO4 and EXIO5 are driven by the QMI8658, so never make them outputs. No
buzzer. The battery is on GPIO8. `PWR_Key/PWR_Key.c` keeps the
board on from it (GPIO7 high) and turns it off when the PWR button (GPIO6) is held for 2 s.

**Data between tasks is copied as one set** (1.7.5, #160). `AttitudePitch`, `AccelFiltered` and the
others are the driver task's working state: only that task reads them one by one (the compass service
runs in it). Everything else takes `RB02_Attitude_Get()`, except the closed radar, which
reads a single value, `AttitudeYaw`. The USB parsers change `lastEmsData`,
`slaveData` and `remoteCompass` under a short lock, and readers copy them under the same one
(`RB04_EMS_TakeForDisplay()`, `RB09_Slave_Loop()`, `RB09_Remote_CompassHeading()`). No I2C, print, parsing
or drawing under a lock. `NMEA_DATA`, the barometer values and the traffic store are still plain globals.

**Feature flags are the architecture.** `main/RB/BuildMachine.h` sets a handful of flags;
`main/RB/RB02_Defines.h` derives dozens more from them (`#include "BuildMachine.h"` at the
top), and nearly every module is wrapped in `#ifdef`. Before concluding code is dead or
reachable, check which templates define the flag:

```sh
grep -l RB_ENABLE_TRK main/RB/BuildMachine-Template-*.h
```

A trap worth knowing: the screen enum in `main/RB/RB02_Navigator.h` is itself
`#ifdef`-conditional, so `RB02_TAB_*` **values shift between build variants**. Never persist
or hardcode a tab index.

**Global mutable state.** `singletonConfig()` (`main/RB/RB02_Config.c`) returns the one
`RB02_Status`, holding settings, `NMEA_DATA`, per-screen UI handles and the EMS snapshot.
Traffic lives in a separate global, `flarmStatus` in `main/RB/RB05_FlarmParser.c`. Logic and
rendering are interleaved — parsers call `lv_label_set_text()` directly — so extracting a
pure seam is usually the first step in making something testable.

**Dead directories, not in `main/CMakeLists.txt`:** `main/RB/removed/`, `main/2832/`,
`main/Wireless/`, `main/WirelessOLD/`, `main/LVGL_Driver/Fixed/`. Code there is stale and
sometimes carries copies of bugs already fixed in the live tree — do not use it as a
reference, and do not copy from it.

### Module map (`main/RB/`)

| File | Role |
|---|---|
| `RB02.c` | app core: screens, LVGL tick dispatch, GPS `$GPRMC`/`$GPGGA` parsers |
| `RB02_Navigator.c/.h` | tab model and navigation; the conditional `RB02_TAB_*` enum |
| `RB02_Config.c/.h` | `singletonConfig()`, `RB02_Status`, NVS-backed settings |
| `RB02_Defines.h` | derives every feature flag from `BuildMachine.h` |
| `RB02_GUIHelpers.c/.h` | shared pure helpers: `nmea_to_decimal`, `nmeaChecksum`, `RB02_SuggestedQNH` |
| `RB02_Setup.c` | settings screens |
| `RB02_AAttitude.c`, `RB02_Altimeter.c`, `RB02_Gyro.c` | instrument screens |
| `RB02_GPSMap.c`, `RB02_GPSDiag.c` | moving map, GPS diagnostics |
| `RB02_Console.c`, `RB02_RBDia.c/.h` | console screen (`RB_ENABLE_CONSOLE`): the device's log and the nodes' `$RBDIA` in one list. `RB02_Console_AppendLog()` only stores, so any task may call it; `RB02_RBDia.c` is the parser and store (`test_rbdia`) |
| `RB02_NavCore.c/.h` | RB02-NavCore board: SC16IS76x UART/GPIO expander, EC11 encoder state machine |
| `RB04_EMS.c`, `RB04_NMEA_Parser.c` | engine monitoring, `$RBEMS`/`$RBCYL` parser |
| `RB_Cmd.c/.h`, `RB04_EmsBand.c/.h` | RBP-008: the `$RBCMD` parser and the limits of the engine colours. Pure, in every build. The engine bars use the colours |
| `RB_CmdApply.c/.h`, `RB_CmdGroups.c` | `$RBCMD` obeyed, in every build (`RB_ENABLE_CMD`): the USB task parses, confirms and queues, `rb_increase_lvgl_tick()` applies. Never apply one in the USB task. `RB_Cmd_Groups()` is field 16 of the hello |
| `RB_Nav.c/.h`, `RB02_Knob.c/.h` | RBP-015: a remote knob (`$RBCMD,NAV`), in every build but the RB-09 (`RB_ENABLE_NAV`). `RB_Nav.c` turns a USB line or the bytes of the GPS port into a key, never from Bluetooth; `RB02_Knob_Tick()` does it as the tap would, and answers the question on the screen. The GPS port is read once per tick for every page, never by a page (#178) |
| `RB_UsbHost.c/.h` | RBP-015: finds, opens and closes the knob on the USB port of a `*-USBHOST` image, gives its bytes to `RB_Nav_Feed()`, never sends. Drops the first second, reopens after an error or 30 s of silence (`test_usbhost`) |
| `RB02_SharedSettings.c/.h` | settings that a button and a command share. A new speed dial (`ARC`) waits here for the next power-on: the needle uses `degreeStart` ... `speedRed` at once, but the dial is drawn once |
| `RB05_FlarmParser.c/.h` | `$PFLAA`/`$PFLAU` parser, traffic store, stream reassembly |
| `RB05_Traffic.c`, `RB05_Radar.c` | traffic list and radar screens |
| `RB09_Slave.c/.h` | RB-09 remote display: `$RBATT`/`$RBAIR` from USB in place of the local IMU and barometer; a master without GPS sends no `$RBATT` (#177); `RB09_Slave_FormatAir()`, the master's `$RBAIR`, is in every build. `RB09_Remote_ParseCompass()` reads the master's compass (`$RBATT` 13-16) on every `RB_ENABLE_REMOTE_MAG` build (RB-09, and TRK + USB NMEA): the TRK screen's MAG when no local chip answers |
| `madgwick.c/.h` | IMU attitude filter |
| `RB02_AttitudeSnapshot.c/.h` | the attitude as one consistent set between tasks |
| `RB02_AttitudeMath.c/.h` | pure attitude math around it: aviation Euler angles, output smoothing, GPS compensation, accelerometer trust against load, gyro calibration windows; the driver loop is in `QMI8658.c` |
| `RB_License.c` | licence tier gating |

---

## Conventions and gotchas

**Hand-rolled NMEA field scanners.** Four near-identical scanners
(`nmea_RMC_mini_parser` / `nmea_GGA_mini_parser` in `RB02.c`,
`ParsePFLAU` / `ParsePFLAA` in `RB05_FlarmParser.c`) walk bytes and dispatch each field to
an `Update*ValueFor(csvCounter, finalNumber, decimalCounter)` callback, where the value is an
integer and `decimalCounter` says where the decimal point was. They share a shape:

- a `sign` flag applied when the field is delivered,
- `inChecksum` set at `'*'` so the checksum never reaches the accumulator,
- `sawEnd` set on `\0` / `\n` / `\r`, which gates delivery of the final field so a
  truncated stream read never yields a partial value,
- the return value spans the whole sentence, because `NMEA_ParseBuffer()` uses it for the
  `settingsEnableNMEAOutput` passthrough — do not make the scanner stop early at `'*'`.

**The `RB02.c` scanners deliberately feed non-digits to the accumulator.** The hemisphere
cases recover the `N`/`S`/`E`/`W` letter with `finalNumber + '0'`, which only works while a
lone letter round-trips through that branch. Adding digit validation there silently breaks
latitude and longitude signs. The FLARM scanners have no such dependency and do validate.

**Traffic units.** In `FlarmObstacle`: `x` = relative **east** metres, `y` = relative
**north** metres, `z` = relative vertical **metres** (the source comment saying feet is
wrong). Screens display `RB05_Traffic_RelativeFL(z)` (`RB05_FlarmParser.h`), i.e. a
flight-level difference in hundreds of feet, rounded — multiply before dividing: the former
`z / (100) * 3.28084` was an integer division in 100 m steps. All four are `int16_t`,
so large values wrap. Age comparisons must use `RB05_Traffic_Age()`
(`RB05_FlarmParser.h`), which survives the seconds-of-day rollover at midnight.

**LVGL conventions.** `lv_img_set_angle()` takes 0.1-degree units and rotates
**clockwise**; the aircraft icons (`images/TrafficAircraft*.c`) point **north (up)** at angle
0, so `track * 10` is correct on a north-up display. Screen `+y` is **down**, so a compass
bearing maps to `(sin b, -cos b)` — which is what `(east, -north)` in `RB05_Radar.c` and
`(cos(d-90), sin(d-90))` in `RB05_Radar_MoveRadar()` both compute. The radar face is
north-up; `COG = 0` with a `// TODO Rotate the whole Radar` is intentional, unlike the Gyro
screen which rotates its card.

**Attitude angles are aviation order** (1.7.4): heading, then pitch, then roll, as the G5.
`AttitudePitch` is in [-90, 90] and `AttitudeRoll` in (-180, 180], so inverted flight is
`|roll| > 90`. Until 1.7.3 they came out heading-roll-pitch: roll stopped at 90 and inverted
was pitch beyond 90. The screens and `$RBATT` carry the new order; an RB-09 or RB-01 on the
old firmware reads it the same way in normal flight. Gyro calibration (boot, CAGE, settings)
is one averaged software path, `QMI8658_GyroCalibrationStart()`; the sensor's hardware
offset is no longer written.

**An IMU that stops is INOP within 1 s** (1.7.5, #158). `QMI8658_Loop()` uses a sample only when both
reads succeeded and publishes the time of the last good one; `rb_update_attitude_inop()` judges its age in
the display task, at each tick, because a blocked driver task cannot report itself. After a gap the
attitude comes back only once it has agreed with gravity for 3 s. The IMU reads wait 20 ms at most, the other
`I2C_Read()` callers still up to 1 s.

**No absolute heading on most builds.** The QMI8658 is a 6-axis IMU, so `-AttitudeYaw` is
Madgwick yaw with an arbitrary origin at boot plus drift. `AttitudeYawCorrection` anchors it
to true GPS track, but it only exists `#ifdef RB_ENABLE_TRK` — and the traffic templates
define neither that nor `RB_ENABLE_GPS`. Code needing true heading must handle its absence.

**No stdlib parsing anywhere.** There is no `strtol`, `atoi`, `atof` or `sscanf` in `main/`.
That is deliberate for code size; match it rather than introducing them.

---

## Working practice

- **Prefer a host test over reasoning.** The suite catches real defects fast, and
  `test/host/sim/traffic_replay.c` can replay a recorded session through the real parser.
  Several bugs in this tree were only visible under `-DRB_SANITIZE=ON`.
- **Pin a defect you are not fixing** as a `test_known_issue_*` test that `TEST_IGNORE`s
  itself while the defect is present and becomes a live assertion once fixed. It never
  blocks CI but stays visible in every run.
- **Say what you did not verify.** Host tests passing is not the same as the firmware
  compiling, and one template compiling is not the same as all of them. Flashing a device
  is the user's call: ask, naming the image and the port.
- **Issue-driven commits.** The history is `<Description> #<issue>` — e.g.
  `GPS Realiability #128`, `INOP screen on Radar in USB Mode #129` — with bare version
  bumps (`1.7.1`) for releases. Match that. Commit only when asked.
