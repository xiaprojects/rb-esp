# Plan: Waveshare ESP32-P4-86-Panel-ETH-2RO (RB_02_DISPLAY_40P4)

Updated 2026-12-19. Replaces `plan-esp32-p4-touch-lcd-7b.md`: the bench board turned out to be
this one, not the 7B. Its display half is the ESP32-P4-WIFI6-Touch-LCD-4B, whose files we use.

## Warning: relays

GPIO32 (relay 1) and GPIO46 (relay 2) switch the relays, active high. The firmware must never
use them. **Never flash 7B firmware on this board**: the 7B backlight is on GPIO32.

## State on 2026-12-19

In the working tree, **uncommitted**. Work is paused here by the maintainer.

| Item | State |
|---|---|
| Display, 480x480 enlarged to 720x720 | Works: fills the glass, upright, colours right (checked by the maintainer) |
| Touch | Works (checked by the maintainer) |
| Sideways scrolling of the Speed and Clock screens | Fixed in `RB02.c`, for every display. Checked in the simulator, not yet by eye on the board |
| Build script | `BuildMachine-2.0.sh` builds all six `4.0P4` templates, tested. `BuildMachine-2.0.bat` has the same change, **not tested** |
| ESP32-S3 | 2.8, 4.0, 3.5 and 1.7 RB-02 builds passed with the display code; 4.0 again with the final tree. Host tests: 11 of 11, `test_traffic` skipped |
| VK-162 GPS | **Postponed**, no code in the tree |
| Panels with a JD9365DA, chip revision 3.x | Not tested / not built |

## Build and flash

```sh
source ~/.espressif/tools/activate_idf_v5.5.5.sh
./BuildMachine-2.0.sh "*4.0P4"
# -> build/RB-<version>/RB-02-<version>-TOUCH-30hz-USB-4.0P4.bin
esptool --chip esp32p4 -p /dev/ttyACM0 write_flash 0x0 <that file>
```

- A template name ending in `P4` selects the ESP32-P4: built in `build/esp32p4`, with its own
  `sdkconfig` and `dependencies.lock`. The ESP32-S3 build and `sdkconfig` are not touched.
- The merged image has the bootloader at 0x2000 (S3: 0x0) and is for 32 MB flash. It still goes to
  address 0x0, and it erases the saved settings, as the S3 images do.
- CI takes its list from this script, so it will build these six variants without a workflow change
  (not run yet).

## Variants

| Template | State |
|---|---|
| DIAG, RB-02 USB | Run on the board |
| RB-04 EMS USB, RB-05 TRAFFIC WIRED USB, RB-07 USB, RB-09 USB | Build; not run on the board |
| RB-07 BT, TRAFFIC, TRAFFICDIAG | Not added: they need Bluetooth, which the ESP32-P4 does not have. The ESP32-C6 on the board has it, but our Bluetooth code drives an on-chip radio and needs a port |
| GPS, GPSDIAG, LIGHT | Not added: they read a UART GPS on GPIO43/44, the SD card here. They need free pins on the header, or the VK-162 |

**To test: data over the console port.** All USB variants read it through a UART at 115200 here
(the ESP32-S3 boards may differ), polled every 10 ms. Check that no sentence is lost.

## Board facts

Source: Waveshare component `waveshare_boards` 0.3.9, board `esp32_p4_wifi6_touch_lcd_4b`.

| Function | Value |
|---|---|
| Chip | ESP32-P4 v1.3, 32 MB flash, 32 MB PSRAM. Images for 1.x do not run on 3.x, nor the reverse |
| Panel | 4", 720x720, MIPI-DSI, 2 lanes at 480 Mbit/s, LDO channel 3 at 2500 mV, reset GPIO27 |
| Controller | ST7703 (ours) or JD9365DA in another batch; `LCD_Init()` reads the ID. JD9365DA is untested |
| Backlight | GPIO26, PWM 5 kHz, inverted |
| Touch | GT911 at 0x5D, SDA 7, SCL 8, polled. It misses a read now and then |
| microSD | CLK 43, CMD 44, D0 39, LDO channel 4, GPIO45 low = powered. Times out; unknown if a card was in |
| RS485 | TX 47, RX 48 |
| USB | Type-C "USB OTG 2.0 High Speed" = host port for the VK-162; Type-C "USB TO UART" = console |
| Not found | IMU, clock chip (0x51), MS4525DO |

## How it works

- LVGL keeps drawing 480x480. The pixel accelerator (PPA) enlarges each stripe 1.5 times into the
  720x720 frame buffer (`LCD_FlushEnlarged()` in `main/LCD_Driver/DSI720_40P4.c`). Touch x 2/3.
- `main/LCD_Driver/Waveshare_4B/` holds Waveshare's panel probe and JD9365 table (Apache-2.0).

## Next, when work resumes

1. **VK-162 GPS** (postponed). The panel must be the USB host. Start from
   `plan-esp32-p4-probe.c` with `espressif/usb_host_cdc_acm` 2.4.1, behind a new flag.
   - Collect whole lines before `NMEA_ParseBuffer(..., RB01_GPS_PROTOCOL_USB)`: USB delivers pieces.
   - First check that the "USB OTG 2.0 High Speed" port gives 5 V: does the receiver's LED light?
     If not, a powered hub is needed.
   - Done when the GPS screens show a fix and recover after unplugging the receiver.
2. Run RB-04, RB-05, RB-07 and RB-09 on the board with data over the console port.
3. microSD: test with a card that is known to work.
4. `README.md` (supported displays, flasher settings for the P4) and `CLAUDE.md`.
5. `simulator/`: it finds templates by name, so it will also see the six P4 ones. Not tried.

The unproven 7B driver is kept in `docs/p4-7b-unproven/`.
