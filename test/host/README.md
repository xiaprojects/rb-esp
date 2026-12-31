# Host unit tests

Native (Linux/macOS) unit tests for firmware logic that does not need an ESP32:
selected sources from `main/` are compiled with the host compiler, ESP-IDF /
FreeRTOS / LVGL are replaced by the fakes in `stubs/`, and the suites run under
[Unity](https://github.com/ThrowTheSwitch/Unity) via CTest.

No ESP-IDF installation is required.

## Run

```sh
cmake -S test/host -B build/host-tests
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

Individual suites are plain executables: `./build/host-tests/test_ec11`.

Requirements: CMake ≥ 3.16, Python 3 and a C compiler with GNU extensions (`-std=gnu17`,
the same dialect ESP-IDF uses).

## What is covered

| Suite | Firmware source | Subject |
|---|---|---|
| `test_variant_names` | `BuildMachine-2.0.sh`, `.bat`, the templates | Python 3, no C: both scripts build the same images, each name once, every template exists and carries its `RB_PRODUCT_LINE`; a release `N.N.N` with a part above 9 is refused. The known wrong names are listed in it |
| `test_madgwick`   | `RB/madgwick.c`          | IMU attitude filter: convergence, gyro integration, invariants |
| `test_attitude`   | `RB/RB02_AttitudeMath.c`, `QMI8658/QMI8658.c`, `RB/madgwick.c` | Euler angles, output smoothing, GPS compensation, accelerometer trust, gyro calibration; the QMI8658 driver on a fake sensor, also one that fails, freezes, loses its power and recovers (#158); replays of the 2026-12-12 flight against the G5 |
| `test_bmp280`     | `BMP280/BMP280.c`        | A barometer that stops answering, or that nobody reads any more, gives the INOP, not an altitude |
| `test_guihelpers` | `RB/RB02_GUIHelpers.c`   | NMEA coordinate/checksum helpers, QNH suggestion, model string |
| `test_ems_parser` | `RB/RB04_NMEA_Parser.c`  | `$RBEMS` / `$RBCYL` engine-monitor sentence parser |
| `test_slave`      | `RB/RB09_Slave.c`        | RB-09 remote display: `$RBATT` / `$RBAIR` parser, the loop that feeds the instruments and raises the INOP when the link goes stale, the RB-02 `$RBAIR` sender round-tripped through both, and the master's compass (`$RBATT` fields 13-16, `RB09_Remote_ParseCompass()`) against RB-01's goldens |
| `test_snapshot`   | `RB/RB02_AttitudeSnapshot.c`, `RB/RB04_NMEA_Parser.c`, `RB/RB09_Slave.c` | the data that passes between tasks: a writer and a reader thread, and no set may mix two writes. See [Sanitizers](#sanitizers) |
| `test_cmd`        | `RB/RB_Cmd.c`, `RB/RB04_EmsBand.c` | the `$RBCMD` parser of RBP-008: every P1 command at its limits, damaged lines, and the `$RBDIA` that confirms or refuses |
| `test_cmd_apply`  | `RB/RB_CmdApply.c`, `RB/RB_CmdGroups.c`, `RB/RB02_SharedSettings.c`, `RB/RB02_Gyro.c`, `RB/RB02_CompassService.c`, `QMI8658/QMI8658.c` | a `$RBCMD` line from USB to the function of the button: what each one changes and stores, the refusals, the queue, the speed dial that waits for the next power-on, how a compass calibration ended (simulated turns, from a command and from the screen), and the groups in the hello. `RB_CmdGroups.c` is compiled for eight real templates |
| `test_nav`        | `RB/RB_Nav.c`, `RB/RB02_Knob.c` | the remote knob: each `$RBCMD,NAV` line, good, bad and cut at every byte, the GPS port in reads cut anywhere, the queue, 40 lines a second, what each key does, a question on the screen, the start screen stored 5 s after the last step. Keys between GPS sentences: `test_gps` |
| `test_usbhost`    | `RB/RB_UsbHost.c`, `RB/RB_Nav.c` | the knob on the USB port, with Espressif's driver faked: plugged in at any moment, pulled out 20 times while turning, an error, a knob that went silent, old presses dropped. The bus and the power need a bench |
| `test_ems_band`   | `RB/RB04_EmsBand.c`      | the limits and the colours of the RB-04 engine screen; a bar that was never set has the colours it had when they were fixed |
| `test_ems_screen` | `RB/RB04_EMS.c`, `RB/RB04_EMS_Setup.c` | the engine bars on the LVGL fake: heights, scale numbers, maximum line, a new scale in one step, °C / °F, a lost probe, white bars when the data stops, and the stored scales; the colours of the numbers, the gauges chosen with N and S, and their stored limits |
| `test_ec11`       | `RB/RB02_NavCore.c`      | EC11 rotary encoder state machine and EC11→touch mapping |
| `test_traffic`    | `RB/RB05_FlarmParser.c`, `RB/RB05_Traffic.c`, `RB/RB05_Radar.c` | FLARM / ADS-B traffic: sentence → store → traffic list and radar screens |
| `test_gps`        | `RB/RB02.c` (GPS section only), `RB/RB02_GUIHelpers.c` | `$GPRMC` / `$GPGGA` → `NMEA_DATA`, auto-QNH, attitude compensation, replayed receiver session |
| `test_gps_limit`  | `QMI8658/QMI8658.c`, `RB/madgwick.c`, `RB/RB02.c` (GPS section only) | analysis for #186: the bank error when the GPS stops, and the false INOP, for each time limit. The figures of `certification/gps-attitude-limit.md` |
| `test_compass`    | `RB/RB02_Compass.c`, `RB/RB02_HeadingSource.c`, `RB/RB02_CompassStore.c`, `Magnetometer/*.c` | RB-02 magnetic compass: heading against RB-01's golden values, in-flight calibration fit, sample gate on a recorded I2C fault, the TRK screen's MAG / TRK / GYR choice (with the master's `$RBATT` compass as MAG, and MAG by default once it can show a heading), NVS, the MMC5883MA / QMC5883P / QMC5883L / HMC5883L drivers on a scripted bus |

Tests named `test_known_issue_*` document firmware defects found while writing
the suite. They `TEST_IGNORE` themselves while the defect is present and become
ordinary assertions as soon as it is fixed, so they never block CI but are
visible in every run. None remains: the last one, in `test_madgwick`, was fixed with #159. The two found with the
RB Simulator recordings were fixed in 1.7.3 and are live assertions now (see
[RB Simulator recordings](#rb-simulator-recordings)).

`test_traffic`'s **Regressions** section holds the assertions that used to be
`test_known_issue_*` markers and are now live. The comment on each records the
defect it pins, so a fix is not quietly undone:

| Pinned behaviour | Was |
|---|---|
| negative coordinates round-trip at every digit width | `'-'` seeded the accumulator with `-1`, so `-14025` read as `-85975` and wrapped to `-20439` |
| icon heading matches apparent motion | nose drawn at 136 deg while the blip slid at 43.9 deg |
| BLE fragments are reassembled | 20-byte notifications yielded no traffic at all |
| no phantom rows at any time of day | ten `+0FL 0NM` rows between 09:06 and 18:12 UTC |
| icons hidden outside the vertical filter | a climbing target kept its icon for ever |
| range label matches the drawn scale | zoom-out advertised 2.5x the real range |
| slots recycle across midnight | seconds-of-day stamps blocked recycling for an hour |
| 11th target dropped without reading past the array | `obstacles[10]` of a 10-element array |
| checksum does not corrupt the accumulator | `'*'` fed the accumulator until signed overflow |

## Attitude

`test_attitude_rotated` is the same suite built with `RB_IMU_ROTATED_180` (the 3.5" board) and the
fake sensor turned to match: every result must be the same.

`test_attitude` runs `QMI8658.c` unchanged: `sim/fake_qmi8658.c` implements
`I2C_Read()` / `I2C_Write()` against a register file, acknowledges CTRL9
commands and counts them, and returns the raw counts a test sets. With the
driver filters at 0 and no panel alignment, `AccelFiltered` / `GyroFiltered`
are exactly the values fed, so a recorded `$RBATT` stream can be replayed
through the real `getAttitude()`. `stubs/include/nvs.h` is an empty NVS, so the
driver keeps its compiled-in defaults.

Fixtures, cut from the RB-01 dump of the 2026-12-12 flight with
`tools/extract_rbatt.py` (rows are counted over the dump's `$RBATT` sentences
and recorded in each header):

| File | What it is |
|---|---|
| `fixtures/attitude_20261212_slow_roll.nmea` | 14:04:57Z, a slow roll at -75 deg/s and 0.4 g. 1.7.3 sent it as pitch up to 145; the RB-01 rejected 22 sentences. |
| `fixtures/attitude_20261212_wingover.nmea` | 14:52Z, a wingover flown with the bad boot calibration (8 deg/s on the yaw axis). |
| `fixtures/attitude_20261212_wingover_g5.csv` | The G5 attitude for the wingover from the RB-01 flight log, keyed to fixture rows; the header explains the time anchor. |
| `fixtures/attitude_20261212_engine_ground.nmea` | 30 s on the ground with the engine running: the gyro noise the calibration has to accept. |

The logged gyro is filtered and aligned already, and still carries the
-3.7 deg/s yaw offset the 1.7.3 boot calibration wrote into the sensor; the
wingover replay takes that off and says why.

## Compass

`test_compass` tests the RB-02 compass without a chip. The procedure it checks is in
`docs/compass-calibration.md`, and the plan in `docs/tech-debt/rb02-compass-port.md`.

Fixtures: three RB-01 flights of the test aircraft, from roastbeef
(`docs/tech-debt/rb02-compass-port/fixtures/`). Each row is one second: a QMC5883P reading in
the chip frame (about mG, the output of a 20 Hz 7/8 EWMA), the RB-01 pitch and roll, GPS
track and speed, and `ref_heading_deg`, the heading roastbeef's `common.HeadingFromMagQ`
computes for that row with the test aircraft's calibration.

| File | Rows | What it is |
|---|---|---|
| `fixtures/mag_20261114_leg1.csv` | 980 | 10:40-10:56Z, E/SE, turns; 10:49:23 rolls -77, -154, +57 in 3 s |
| `fixtures/mag_20261114_leg2.csv` | 663 | 12:08-12:19Z, NW cruise |
| `fixtures/mag_20261128_flight.csv` | 1806 | 11:51-12:21Z. I2C corruption 12:10-12:13:25 (heading jumps of 15-43 deg), then the bus hangs: from 12:13:25.68Z to the end every value repeats |

What the suite checks:

* **Golden:** the core gives `ref_heading_deg` on all 3449 rows (worst 0.005 deg, the test
  allows 0.1). Synthetic fields: N/E/S/W read 0/90/180/270 (the atan2 sign), tilt
  compensation in bank and pitch, the 24 mountings are distinct rotations.
* **Calibration:** a simulated procedure (360 deg left and right at 30 deg of bank, on the
  test aircraft field) is fitted back to within 1 uT on X/Y and 3 uT on Z. A fit on real leg 1
  keeps leg 2's level cruise within 2 deg of the test aircraft's own calibration against the GPS
  track. Straight cruise, ground samples, one turn only, and noise are refused.
* **Gate:** frozen vector (40 reads), stuck axis (60), spike hold and time-out, the heading
  jump check. The 28 Nov flight is rebuilt at 20 Hz with the corrupted raw samples put back
  (a row off its neighbours by D was one raw sample off by 8 D). The card moves 22.5 deg
  without the gate and under 1 deg with it, and the bus hang makes MAG invalid within 2 s.
  The two clean legs replay at 20 Hz with no drop.
* **TRK screen:** the centre tap cycle, `---` and the reason for each source, entering GYR
  with no jump, N/S in GYR only, the choice round-tripped through NVS.
* **Drivers** on `sim/fake_mag_bus.c` (a register file per address, a write log, transfer
  counts, a fail switch): probe by ID without writes, init sequences, byte order, sign, uT
  scaling, the MMC5883MA SET pulse every 600 samples, the HMC5883L's X-Z-Y register order and
  -4096 overflow, the QMC5883L's second ID register (0xFF alone is refused). Each GY-85
  revision (gyro at 0x68 and accelerometer at 0x53 on the bus) is found, and only the
  magnetometer is written to. In the registry, a dead chip costs one
  transfer per loop until it is given up, then none until the 5 s re-probe.

The suite is pure C and builds on every `BuildMachine.h`. `RB_TEST_VERBOSE=1` prints the
figures behind each check.

## The closed traffic sources

`test_traffic` needs the real `RB05_*` files, which are in a private repository: `main/RBCommercial.cmake`
finds them, and without them the suite is skipped, as in CI. `-DRB_COMMERCIAL_DIR=OFF` tests the public
stubs.

## Simulating traffic input

`test_traffic` is an integration test: it replays recorded sentences through
`RB05_FlarmParser_ParseData()` — the same entry point the BLE and USB paths
call — and then asserts on what the traffic list and radar screens would draw.

### Fixtures

| File | What it is |
|---|---|
| `fixtures/flarm_session.nmea` | A verbatim Stratux capture (the one quoted in `RB05_FlarmParser.c`) followed by a synthetic continuation: aircraft move, one goes silent, one appears 67 s later, one triggers a proximity alarm. |
| `fixtures/dump1090_sbs.txt` | A dump1090 SBS-1 ("BaseStation", port 30003) capture: callsign, position and velocity arrive as separate records that must be merged per hex ident. |
| `fixtures/dump1090_traffic.nmea` | The above converted to `$PFLAA`, generated by `tools/sbs_to_pflaa.py`. |

The fixture's `$GPRMC` timestamps drive `datetime`, so traffic ages exactly as
it would on the device. Comment lines (`#`) are stripped on load.

### Transports

The two firmware entry points frame data differently, and the difference is
itself a source of bugs, so `sim/traffic_replay.c` can replay any fixture as:

* `REPLAY_LINE` — one whole sentence per call, as `RB_Usb.c` does after
  buffering the console to `\n`.
* `REPLAY_BULK` — one stream read carrying the whole buffer.
* `REPLAY_BLE` — MTU-sized fragments through `RB05_FlarmParser_FeedStream()`,
  which is what `RB05_ESP_Bluetooth.c` now does with each
  `ESP_GATTC_NOTIFY_EVT` payload.
* `REPLAY_BLE_NO_REASSEMBLY` — the same fragments handed straight to the
  parser, i.e. the old BLE path. Kept so the regression stays pinned.

`replay_set_clock()` lets a test age traffic out without feeding more data.
The parser logs a line per sentence; replay swallows that so output stays
readable — set `RB_TEST_VERBOSE=1` to see it.

### dump1090 / ADS-B

There is **no dump1090 parser in the firmware**: `RB05_GDL90Parser.c` is a stub,
`RB05_GDL90` is never defined, and the file is not in `main/CMakeLists.txt`.
ADS-B also carries absolute positions while `$PFLAA` carries positions relative
to ownship.

`tools/sbs_to_pflaa.py` does that conversion on the host, which lets dump1090
traffic drive the FLARM path the firmware already implements:

```sh
# Regenerate the fixture from a capture
tools/sbs_to_pflaa.py --in fixtures/dump1090_sbs.txt \
                      --out fixtures/dump1090_traffic.nmea

# Replay a live dump1090 into a device, in real time
tools/sbs_to_pflaa.py --host 127.0.0.1 --port 30003 --follow > /dev/ttyUSB0
```

Ownship defaults to the position used by the fixtures; override with
`--lat/--lon/--alt`. The script is also a working specification for the
firmware-side adapter, if ADS-B input is ever wanted on the device.

## GPS input

`test_gps` covers the GPS path in `RB02.c`: the `$GPRMC` / `$GPGGA` field
scanners, `NMEA_ParseBuffer()` (GP/GN talkers, the NMEA passthrough, the
"DATA RECEIVED" status, the Bluetooth-GPS gate), auto-QNH, and the
accelerations handed to the attitude filter.

`RB02.c` is the application core and does not compile on the host as a whole.
CMake cuts the GPS section out of it at configure time, from the
`#ifdef RB_ENABLE_GPS` before `nmea_GGA_UpdatedValueFor()` to the `#endif`
after `NMEA_ParseBuffer()`, into `gen/rb02_gps_slice.inc` in the build tree.
The test `#include`s it after defining the globals the rest of `RB02.c`
provides, and a `#line` directive keeps errors and sanitizer reports pointing
at `RB02.c`. Editing `RB02.c` re-runs the cut; configure fails with a message
if the markers move. The suite forces `RB_ENABLE_GPS` and builds on every
`BuildMachine-Template-*.h`.

`fixtures/gps_session.nmea` is a synthetic 45 s u-blox M8 session at 1 Hz in
the receiver's default message set and order, at San Fernando (SADF), Buenos
Aires: south and west, so a lost hemisphere letter shows up as a sign flip.
Ground speed rises every second, which lets the replay tell which fixes
arrived whole. Expected values are read from the fixture text with an
independent parser rather than hard-coded. It is replayed as:

* USB lines, as `RB_Usb.c` delivers them;
* UART reads that each carry one whole second of output;
* UART reads of every size from 80 to 256 bytes. That is what
  `uart_fetch_data()` really gets: whatever arrived since the last 100 ms
  tick, with nothing aligning reads to sentences, on both the UART driver and
  the NavCore stream-buffer paths. `NMEA_ParseBuffer()` keeps the
  unterminated tail of a UART read (`nmeaCarry`, one sentence) and parses it
  with the next read; the tests reset it in `setUp()`.

`host_stub_set_time_autoadvance_us()` lets the fake clock move while the
parser runs, so two sentences in one read are parsed microseconds apart, as
on the device.

No GPS defect is pinned any more. The time-decimals, split-sentence and
back-to-back-fix defects that were pinned here are fixed, and their tests now
assert the fixed behaviour. The attitude compensation takes its time step from
the fixes' UTC times (`GPSLastFixMsOfDay`, reset in `setUp()`), not from when
they were parsed.

## RB Simulator recordings

The [RB Simulator](https://github.com/xiaprojects/rbsimulator) drives RB devices
over USB serial from a flight simulator, or from its own synthetic flight.
`fixtures/rbsim/` holds what its serial outputs write for three device
profiles, so the parsers are tested against the sentences the simulator really
sends:

| Fixture | Profile | Sentences | Replayed by |
|---|---|---|---|
| `rbsim/rb04.nmea` | `rb04` | `$RBEMS` 5 Hz, `$RBCYL` 0.5 Hz, in RB-01's field order (nine fields: no battery voltage, which RB-01 appends since #139) | `test_ems_parser` |
| `rbsim/rb05.nmea` | `rb05` | `$GPRMC`, the `$PFLAA` lines and `$PFLAU`, 1 Hz | `test_traffic` |
| `rbsim/rb09.nmea` | `rb09` | `$RBATT` 20 Hz, `$RBAIR` 10 Hz, `$GPRMC` + `$GPGGA` 5 Hz | `test_slave`, `test_gps` |

The synthetic flight is a steady banked circle with no wind, with one traffic
target circling 3 km out. Lines reach the parsers as `RB_Usb.c` delivers them:
one per call, CR/LF stripped, to every parser the product's build enables.
`sim/fixture_lines.{h,c}` reads a fixture that way and splits fields
independently of the firmware. Expectations come from the fixture text, and
from physics: in a coordinated level turn the turn rate is g tan(bank) / v and
the GPS sees a lateral g tan(bank), with the bank from the recorded `$RBATT`.

The replays check that:

* RB-04: every line parses, and the fields the EMS screen draws equal the
  sentence's.
* RB-05: line, bulk and BLE framing give the same single target, which is on
  the list and on the radar at its position and track, and gone 60 s after the
  simulator stops.
* RB-09: every `$RBATT` and `$RBAIR` is used, every instrument shows what the
  sentence carries with no INOP while the stream runs, the turn needle turns
  the way the aircraft banks at the coordinated rate, and the INOPs come up
  1 s and 3 s after the stream stops.
* RB-09 GPS: every fix arrives, the interleaved `$RBATT` / `$RBAIR` leave the
  GPS alone, and the lateral acceleration handed to the attitude filter at
  5 Hz is g tan(bank).

The `rb09` recording has no receive times. Each `$RBATT` moves the clock 50 ms,
and `RB09_Slave_Loop()` runs after it, as `Driver_Loop()` does at its default
20 Hz. The GPS replay sets the clock from each `$GPRMC`'s own time.

To re-record, for example after the simulator's sentences change:

```sh
PATH=$HOME/.dotnet:$PATH tools/record_rbsim.sh [path/to/rbsimulator]
```

It needs the .NET SDK and an rbsimulator checkout (by default, next to
rb-esp), and takes 70 s because the simulator paces its output in real time.
Every recording has new timestamps, which no test depends on. The header of
each fixture names the simulator revision that wrote it.

Defects found there, both fixed in 1.7.3:

| Now | Was |
|---|---|
| `test_rbsim_rb09_altimeter_follows_isa` (`test_slave`) | a straight 30 ft/hPa in `Get_BMP280()` and `RB09_Slave_Loop()`: the recording's 908 hPa at QNH 1017 showed 3270 ft, ISA 3102 ft. Both use `RB02_BarometerAltitude()` |
| `test_relative_altitude_is_the_nearest_fl_at_every_height` (`test_traffic`) | `z / (100) * 3.28084` divided integers first: the FL moved in 328 ft steps, the simulator's target 132 m above showed +3FL, not +4FL. Both screens use `RB05_Traffic_RelativeFL()` |

`test_rbsim_rb09_gps_from_usb_is_not_echoed_back` pins, without judging it,
that the NMEA output does not pass on GPS that came in on USB.

## Sanitizers

Some defects are only visible with instrumentation:

```sh
cmake -S test/host -B build/host-asan -DRB_SANITIZE=ON
cmake --build build/host-asan
ASAN_OPTIONS=detect_leaks=0 ./build/host-asan/test_traffic
```

Both the signed-integer overflow and the out-of-bounds read this used to find
in `RB05_FlarmParser.c` are fixed; the suite is expected to be clean. Two of the
regression tests above can only be fully verified this way, since the defects
they pin were undefined behaviour rather than wrong output.

`test_snapshot` runs two threads. The thread sanitizer needs a build of its own, and
`-DRB_TEST_NO_LOCK=ON` turns the critical sections off, to show that the suite then fails:

```sh
cmake -S test/host -B build/host-tsan -DRB_SANITIZE_THREAD=ON
cmake --build build/host-tsan --target test_snapshot && ./build/host-tsan/test_snapshot
```

## How it works

* `main/RB/RB02.h` ends with a deliberate `#error` so casual cloners use the
  official binaries, unless `JOINED_DISCORD` is defined. The harness defines it
  (as the firmware build scripts do), plus `RB_HOST_TEST` to mark a host build.
* `stubs/include/` shadows the ESP-IDF, FreeRTOS, driver and LVGL headers. It is
  placed first on the include path. Real project headers (`sc16is750.h`,
  `RB02_Config.h`, …) are used as-is; only the thin HAL underneath is faked.
* `stubs/esp_stubs.c` / `stubs/lvgl_stubs.c` hold the fake implementations. NVS is
  empty by default (`nvs_open()` fails, as on a device never configured).
  `host_stub_nvs_reset(1)` turns it into an in-memory store, for a test that needs a
  setting to survive a "reboot".
  `stubs/host_stubs.h` is the test-facing control API (fake clock for
  `esp_timer_get_time()`, last `lv_label_set_text()` string, …).
* `main/RB/BuildMachine.h` is included by the firmware headers and must exist;
  copy any `BuildMachine-Template-*.h` there if it is missing. Feature flags a
  suite needs beyond that (`RB_ENABLE_NavCore`, `RB_ENABLE_EMS`,
  `RB_ENABLE_SLAVE_DEVICE`) are set per target in `CMakeLists.txt`.
* **That file decides which suites can build.** `RB02_Defines.h` includes it by
  quoted path, so a quoted include always resolves next to `RB02_Defines.h` and
  no `-I` ordering can shadow it. `test_traffic` needs `RB02_ESP_BLUETOOTH` or
  `RB_ENABLE_USB_FLARM` (that is what defines `RB05_Flarm_SERIAL`) and needs
  `RB_ENABLE_TRK` **off**, because `RB_ENABLE_TRK` makes `RB05_Radar.c` reach
  for `singletonConfig()->ui.Gyro` and drag the NVS stack into a screen test.
  `CMakeLists.txt` parses the header and prints what it found:

  ```
  -- BuildMachine.h: traffic=TRUE RB_ENABLE_TRK=FALSE
  ```

  A suite it cannot support is skipped with the reason, so `ctest` reporting 4
  tests instead of 5 is expected on a non-traffic config, not a failure. The
  version committed to git is one of those: it enables `RB_ENABLE_TRK` and no
  Bluetooth. CI pins a traffic-capable config instead and fails if a suite was
  skipped (`.github/workflows/host-tests.yml`).

## Adding a suite

1. Create `test/host/test_<name>.c` with `setUp`, `tearDown` and a `main` that
   calls `UNITY_BEGIN()` / `RUN_TEST()` / `UNITY_END()`.
2. Add `rb_add_test(test_<name> "${RB_MAIN}/RB/<source>.c" ...)` to
   `CMakeLists.txt`, plus any `target_compile_definitions` the source needs.
3. Build. If the compiler asks for a header or the linker for a symbol that is
   not in `stubs/`, add the smallest possible fake there; do not vendor ESP-IDF.

Files that are `#include`d as `.c` from another translation unit (for example
`RB04_EMS_Setup.c` from `RB02_Setup.c`) can only be tested together with their
includer. Code inside a file too large to compile on the host can be cut out
at configure time instead; `test_gps` does that for `RB02.c`.

A test that needs a fixture should build its path from `RB_TEST_DIR`, which
CMake defines as this directory, so the binary runs from anywhere.
