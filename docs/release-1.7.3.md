# RB Unified 1.7.3

The RB is the Open-source Aviation instruments suite, the models are divided by CPU/Features. RB-02, RB-04, RB-05, RB-07 and RB-09 run on ESP32-S3.
- RB-01 -> Display with Synthetic vision, Autopilot and ADSB
- RB-02 -> Display with SixPack (this repo)
- RB-03 -> Display with Autopilot, ADSB, Radio, Flight Computer
- RB-04 -> Display with EMS: Engine monitoring system (this repo)
- RB-05 -> Display with Stratux BLE Traffic (this repo)
- RB-06 -> Display with Android
- RB-07 -> Traffic Box (RB-05 + RB-03) (this repo)
- RB-08 -> Voice Recognition Box with LLM and Natural speaking and Voice Recorder
- RB-09 -> Remote display SLAVE: attitude and air data from RB-Sim (PC) or RB-01 over USB (this repo) **NEW**
- RB-Cloud -> Cloud services for RB devices, including flight data recording, flight data analysis, flight sharing and more
- Android App -> https://play.google.com/store/apps/details?id=com.xiaprojects.rb

Official website: https://www.rbavionics.com

> 1.7.2 was never published as a release. Everything below covers the changes from 1.7.1 to 1.7.3.

### Compatibility
* ESP32-S3-Touch-LCD-2.8C
* ESP32-S3-Touch-LCD-2.1C
* ESP32-S3-LCD-2.8C (non-touch)

| Advanced Attitude | Altimeter | Vertical Speed | GPS Speed |
|:---:|:---:|:---:|:---:|
| ![Advanced Attitude](https://raw.githubusercontent.com/xiaprojects/rb-esp/main/docs/screens/rb02-advanced.png) | ![Altimeter](https://raw.githubusercontent.com/xiaprojects/rb-esp/main/docs/screens/rb02-altimeter.png) | ![Variometer](https://raw.githubusercontent.com/xiaprojects/rb-esp/main/docs/screens/rb02-variometer.png) | ![GPS Speed with INOP](https://raw.githubusercontent.com/xiaprojects/rb-esp/main/docs/screens/rb02-speed-inop.png) |
| **Digital Altimeter** | **Turn Coordinator** | **Gyro / Track** | **G-Meter** |
| ![Digital Altimeter](https://raw.githubusercontent.com/xiaprojects/rb-esp/main/docs/screens/rb02-altimeter-digital.png) | ![Turn Coordinator](https://raw.githubusercontent.com/xiaprojects/rb-esp/main/docs/screens/rb02-turn-slip.png) | ![Gyro with INOP](https://raw.githubusercontent.com/xiaprojects/rb-esp/main/docs/screens/rb02-track-gyro-inop.png) | ![G-Meter](https://raw.githubusercontent.com/xiaprojects/rb-esp/main/docs/screens/rb02-gmeter.png) |

_Real screenshots from an RB-02 2.8" unit, taken on the bench (no GPS fix, which is why the INOP banner is lit on GPS Speed and Gyro)._

### Bugfix
1. **Vertical speed was wrong on the Digital Altimeter and on the Advanced Attitude** (#134). The number labelled "feet/min" was actually in 0.01 ft/s, so it read about 1.7 times too high. Both screens now show true feet per minute, and the Advanced Attitude climb/descent arcs (100 ft/min each) follow the corrected value.
2. **Advanced Attitude: climb arcs stayed lit during a descent** (#134). They now clear when the aircraft starts descending.
3. **Variometer needle wrapped around past 2000 ft/min** (#134). It now stops at the end of the scale instead of going round the dial and showing a false reading.
4. **INOP now appears on every screen that uses GPS** (#135). If the GPS stops sending for 5 seconds, GPS Speed, Map, Gyro/Track and Attitude all show INOP, and the last position is no longer shown as if it were current.
5. **INOP on Radar and Traffic in USB mode** (#129). It was never shown before. It now appears when no FLARM data arrives, and comes back if the FLARM link stays silent for 5 seconds (previously the targets just aged out with no warning).
6. **Barometer INOP above 12,000 ft.** A working sensor raised INOP once the altitude went over 12,000 ft. The check now looks at whether the pressure reading makes sense, not at a fixed ceiling.
7. **Checklist larger than 4 KB could crash the device.** A long `check.txt` overran memory; it is now cut at 4 KB. Keep your checklist short and tailored.
8. **RB-04 EMS: CHT above 255 °C was wrong**, and GPS sentences on the same USB line made stale engine data look current. Both fixed: only real EMS sentences now count as fresh engine data.
9. **CST820 touch controller** (2.1"): applied the Waveshare driver fix for touch data not being cleared after each read.

### Known Bug
1. GPS: with some GPS modules and UART read sizes, a sentence split across two reads can flip the hemisphere (N/S, E/W) or drop speed and track for that fix.
2. GPS: UTC time is read wrongly from GPS modules that send three decimals (`hhmmss.sss`) or none (`hhmmss`).
3. Altimeter: altitude is a linear approximation of pressure, so it reads high as altitude increases (about 170 ft high at 3,000 ft). Cross-check with the GPS altitude.
4. RB-04 connected to RB-01: the RB-01's `$RBEMS` field order differs, so fuel level and battery voltage show other values.

### Changes
1. **RB-09 Slave Display, new** (#133): a remote display showing attitude and air data received over USB (`$RBATT` / `$RBAIR`) from RB-Simulator on a PC or from an RB-01. Available for 2.1" and 2.8" touch displays.
2. **RB-04 EMS: Fahrenheit scale** option in the Setup screen, saved across power cycles.
3. **RB-04 EMS: USB input**: engine data can now arrive on the USB port as well.
4. **Display pixel clock**: every binary is built for 20, 19 and 18 MHz pixel clocks. Start with `20-UseThis`; if your display flickers or shows noise, try `19-Alternative1`, then `18-Alternative2`.
5. **Faster firmware**: built with performance optimisation enabled.
6. **For builders who compile themselves** (#61): Linux build script `BuildMachine-2.0.sh` next to the Windows one, and the missing third-party drivers (battery, buzzer, IO expander, RTC, SD card) are now in the repository, so a clean checkout compiles.
7. **Automated checks** (#131, #132): every change is now compile-checked on GitHub for all variants, and runs about 235 automated tests of the GPS, FLARM, EMS, RB-09, attitude-filter and encoder logic on a PC, with no hardware needed.
8. **Licence clarified**: AGPL-3.0-only community edition, plus a commercial licence from XIAPROJECTS SRL. See the README.

### RB-02 Features
Warning: since the version 1.1.19 a SDCard is recommended due to resources loaded externally.
1. Customisable splash screen (image that can be displayed when ever you want)
2. GPS Speed, with KMH or KT configuration and colored arcs
3. Attitude indicator GPS Assisted
4. Advanced Attitude Indicator with vertical speed arcs
5. Altimeter with QNH settings and Auto QNH
6. Altimeter digital with GPS Altimeter comparation
7. Slip & Turn with degree indicator
8. Gyro based on Gyroscope assisted with GPS Track
9. GPS Map based on BMP Tiles MapBox, you can load your map in the SDCard
10. Variometer
11. G-Meter with Max-Negative stored
12. Timers: up to 3 timers with GPS UTC Clock
13. Checklist loaded from SDCard
14. INOP warning on GPS, barometer and attitude loss

### RB-04 Features
![RB-04 EMS in Fahrenheit](https://raw.githubusercontent.com/xiaprojects/rb-esp/main/docs/screens/rb04-ems-fahrenheit.png)

_RB-04 EMS with the new Fahrenheit scale: oil and air gauges, 4-cylinder CHT and EGT bars, hottest CHT highlighted._

1. Remote display with RB-01 or RB-03, over serial or USB
2. OIL Temperature
3. MAP
4. Green-Yellow-Red bars
5. Up to 4 Cylinders CHT and EGT
6. RPM
7. Max-Min
8. Celsius or Fahrenheit

### RB-05 Features
<img src="https://raw.githubusercontent.com/xiaprojects/rb-esp/main/docs/screens/rb05-radar.png" width="320" alt="RB-05 Traffic Radar">

_RB-05 traffic radar, north-up: own aircraft in the centre with its flight level, surrounding traffic by type and track, the closest threats in red and orange._

1. Radar
2. Traffic list
3. Compatible with Stratux BLE device or USB
4. INOP warning when the traffic source is lost

### RB-09 Features
1. Attitude and air data from RB-Simulator or RB-01 over USB, in place of the local IMU and barometer
2. 2.1" and 2.8" touch displays

### Requirements
- Supported Display Devices are 2.8 and 2.1:
- https://www.waveshare.com/wiki/ESP32-S3-Touch-LCD-2.8C
- https://www.waveshare.com/wiki/ESP32-S3-Touch-LCD-2.1
- Barometer Device: BMP280 or similar
- GPS: any TTL NMEA GPS with $GPRMC such as uBlox NEO M6N and up
- Micro SD Card up to 32Gb

### Flasher setup
- chip esp32s3
- flash_mode dio
- flash_size 16MB
- 0x0 Application Binary

If you have problems check Youtube guides and try a "full clear" during flash.
