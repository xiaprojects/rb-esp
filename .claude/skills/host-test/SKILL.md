---
name: host-test
description: Add or extend native host tests for RB-Avionics firmware logic under test/host (CMake + CTest + Unity, with ESP-IDF/FreeRTOS/LVGL replaced by fakes). Use when asked to test or cover a firmware module, to reproduce a bug without hardware, to replay a recorded FLARM/ADS-B or NMEA session, or when a change needs verification and no ESP32 is available.
---

# Add host test coverage

`test/host/README.md` is the reference for the harness: the stub layer, the fixtures, the
transport simulator, the dump1090 converter, and the mechanics of adding a suite. **Read it
first** rather than re-deriving any of that. This skill is the decision procedure around it.

## Run what exists first

```sh
cmake -S test/host -B build/host-tests
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

Baseline is 7 suites, ~235 tests, 0 failures, 8 `TEST_IGNORE` (1 in `test_madgwick`, 4 in `test_gps`, 1 each in `test_ems_parser`, `test_slave`, `test_traffic`). If that is not what you see,
investigate before adding anything.

## Pick the layer

Test at the narrowest layer that can show the defect:

| Layer | How | Good for |
|---|---|---|
| pure function | call it directly | `madgwick.c`, `RB02_GUIHelpers.c`, `RB04_NMEA_Parser.c`, the EC11 state machine |
| parser → store | feed sentences to the real entry point, assert on the store | `RB05_FlarmParser.c`, the `RB02.c` NMEA scanners |
| store → screen | inject into the store directly, tick, assert recorded LVGL state | `RB05_Traffic.c`, `RB05_Radar.c` |
| end to end | replay a fixture, tick, assert | regressions that span the whole path |

Keep the layers separate. Screen tests should **inject into the store, not go through the
parser** — otherwise a parser defect invalidates them, and fixing the parser churns every
screen assertion. That separation is why the traffic screen tests survived the sign-bug fix.

## Writing it

1. `test/host/test_<name>.c` with `setUp`, `tearDown` and a `main` calling
   `UNITY_BEGIN()` / `RUN_TEST()` / `UNITY_END()`.
2. Register it in `test/host/CMakeLists.txt`:
   ```cmake
   rb_add_test(test_<name> "${RB_MAIN}/RB/<source>.c" ...)
   target_compile_definitions(test_<name> PRIVATE RB_ENABLE_<FLAG>=1)
   ```
   Feature flags the source needs beyond `BuildMachine.h` go here — that is how
   `test_ems_parser` gets `RB_ENABLE_EMS` and `test_ec11` gets `RB_ENABLE_NavCore`.
3. Fixture paths build from `RB_TEST_DIR`, which CMake defines, so the binary runs from
   anywhere. Do not use relative paths.
4. If the compiler wants a header or the linker a symbol that is not in `test/host/stubs/`,
   add the **smallest** fake there. Never vendor ESP-IDF or real LVGL. The LVGL fake is a
   *recorder* — objects keep `x/y/w/h/angle/flags/text/src` so you assert what the UI would
   draw; `lv_trigo_sin/cos` and `lv_sqrt` are faithful because the radar geometry needs them.
5. Firmware globals the module declares `extern` (`datetime`, `AttitudeYaw`, …) are defined
   by the test file, which is also how you drive them.

A file that is `#include`d as `.c` from another translation unit can only be compiled
together with its includer — check before adding it to a target.

## Replaying a recorded session

`test/host/sim/traffic_replay.{h,c}` feeds a fixture through the real parser entry point in
four framings — `REPLAY_LINE`, `REPLAY_BULK`, `REPLAY_BLE`, `REPLAY_BLE_NO_REASSEMBLY` —
and drives `datetime` from the fixture's `$GPRMC` timestamps so traffic ages as on-device.
Transport framing has been a real source of bugs here, so test more than one.

For ADS-B, `test/host/tools/sbs_to_pflaa.py` converts a dump1090 SBS-1 capture to `$PFLAA`
(there is no dump1090 parser in the firmware). It also replays a live feed into a device.

For the RB Simulator, `test/host/tools/record_rbsim.sh` records its synthetic flight per device
profile into `fixtures/rbsim/`, and `sim/fixture_lines.{h,c}` reads a fixture as the lines
`RB_Usb.c` delivers. Re-record when the simulator's sentences change; derive expectations
from the fixture text, never from its timestamps.

## Deterministic time

`host_stub_set_time_us()` / `host_stub_advance_ms()` drive `esp_timer_get_time()`;
`replay_set_clock()` drives `datetime`. Never let a test depend on wall-clock time. Several
defects here were time-dependent — phantom traffic rows appeared only between 09:06 and
18:12 UTC — so sweep the interesting range rather than testing one instant.

## Sanitizers

Some defects are invisible otherwise — this harness found a signed-integer overflow and an
out-of-bounds read that produced no wrong output at all:

```sh
cmake -S test/host -B build/host-asan -DRB_SANITIZE=ON
cmake --build build/host-asan
for t in build/host-asan/test_*; do ASAN_OPTIONS=detect_leaks=0 "$t"; done
```

Run this whenever you touch a parser or anything indexing an array.

## Pinning a defect you are not fixing

Write it as `test_known_issue_<what>`: assert the correct behaviour, but
`TEST_IGNORE_MESSAGE(...)` first if the defect is still present. It stays visible in every
run without blocking CI, and becomes a live assertion the moment the fix lands. Include in
the comment what the defect is, where, and what the fix would be.

When you *do* fix one, rename it to a plain assertion, drop the `TEST_IGNORE`, and keep the
comment describing the old behaviour so the fix is not quietly undone — the **Regressions**
section of `test_traffic.c` is the pattern.

## Keep the parser quiet

The traffic parser `printf`s per sentence. The replay harness swallows that so output stays
readable; `RB_TEST_VERBOSE=1` lets it through when debugging.
