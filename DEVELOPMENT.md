# rb-esp: RB-02, RB-04, RB-05, RB-07 and RB-09 round instruments

One firmware for ESP32-S3 displays, in C with ESP-IDF and LVGL 8.4, built in many variants. Guides: `CLAUDE.md`,
`test/host/README.md`.

This repository owns this page: update it in the same pull request as the change that makes it wrong. The steps and rules
common to all projects are in the [RB-Avionics tutorial](https://github.com/xiaprojects/rb-platform/blob/main/docs/tutorial/README.md).

## Development box

**Needs:** a C compiler, CMake and Python 3 for the tests. ESP-IDF 5.5.5 for the firmware.

**Host tests**, without ESP-IDF. Run them with sanitizers too: some faults show only there.

```bash
cmake -S test/host -B build/host-tests && cmake --build build/host-tests -j4
ctest --test-dir build/host-tests --output-on-failure

cmake -S test/host -B build/host-asan -DRB_SANITIZE=ON && cmake --build build/host-asan -j4
ASAN_OPTIONS=detect_leaks=0 ctest --test-dir build/host-asan --output-on-failure
```

The variant in `main/RB/BuildMachine.h` decides which suites exist. If CMake says "Skipping test_traffic", the traffic code was
not tested: GitHub uses a variant that has it. Do not commit a changed `BuildMachine.h`.

**Firmware.** Pick variants that contain your code: `GPS` for the parser, `TRAFFIC` for the radar, `EMS` for the engine. One of each
display size if you changed a screen.

```bash
LIST_ONLY=1 ./BuildMachine-2.0.sh "*EMS*"                         # names only, no ESP-IDF needed
source ~/.espressif/tools/activate_idf_v5.5.5.sh                  # or export.sh of your installation
PIXEL_CLOCKS=20 ./BuildMachine-2.0.sh "RB-02-TOUCH-30hz-GPS-2.8"  # image in build/RB-<version>/pixelclock-20/
```

The script also writes `RB_IMAGE_NAME`, the file name without the version and with the pixel clock. The device sends it in `$RBDSP`
field 18, and an update is found by it: never rename a released variant. Without the closed sources it ends in `-public`; built
by hand it is empty.

A `*-USBHOST` image is for a knob plugged into the USB port. It has no console and nothing appears on a computer; to flash
the display again hold BOOT while you connect it.

**Screens.** `CLAUDE.md` describes a simulator that draws the screens on a computer. On 2026-12-25 only its README is
published, so check a changed screen on the display.

## Bench

**Needs:** the display your variant is for, USB, and a GPS or a second instrument if the change uses one.

1. Write down the settings of the instrument: a full erase loses them.
2. Get the image: your own build, or run the Firmware workflow by hand, which keeps the images (a pull request only compiles them).
   For a fork, run it in the fork.
3. Flash the merged image at `0x0`:

   ```bash
   esptool --chip esp32s3 -p /dev/ttyACM0 write_flash --flash_mode dio --flash_size 16MB 0x0 <image>.bin
   ```

   If the display flickers, build with `PIXEL_CLOCKS=19` or `18`.
4. The version on the setup screen is yours. Go through every screen, by touch and with the knob if it has one.
5. Attitude: level, 30° and 60° of bank to each side, nose up and down, compared with a level. Signs first.
6. Feed it data: `test/device/rb09_slave.py` for an RB-09 (set "Enable NMEA Output" on), or `rbsimulator` over USB.
7. Pull the GPS, the sensor or the USB source: the screen shows INOP or dashes in the time the requirement gives.
8. After a change to drawing or parsing: `test/device/rb_perf.py` before and after. Then an hour without a restart.

## Flight

Needed for attitude, turn rate, vertical speed, compass and traffic.

1. The aircraft's own attitude and altitude instruments work and are the ones used.
2. Straight and level for two minutes, standard turns to both sides for a full circle, 45° of bank, climb and descent. After each,
   level: how long until it shows level, and with what error.
3. Look at it in direct sun.
4. Record the sentences or a video with the reference instrument in the picture. Remove registration and voices before
   you share it.

## Watch out

- Files in `main/` are CRLF, with exceptions. Check with `git ls-files --eol`, and again after the edit.
- Only some of the `.c` files are compiled on their own; others are included as text. Read "Architecture" in `CLAUDE.md` before
  you add a file.
- The `#error` in `RB02.h` is on purpose. The build scripts pass the option; do not remove it.
- The NMEA field order is shared with RB-01: see the [contracts](https://github.com/xiaprojects/rb-platform/blob/main/docs/contracts.md).
