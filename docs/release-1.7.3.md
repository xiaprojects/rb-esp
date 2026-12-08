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
10. **GPS: hemisphere flip or missing speed/track** (#137). With some GPS modules and UART read sizes, a sentence split across two reads could flip the hemisphere (N/S, E/W) or drop speed and track for that fix. Split sentences are now reassembled before parsing.
11. **GPS: wrong UTC time** (#136) from modules that send three decimals (`hhmmss.sss`) or none (`hhmmss`). Every format is now read correctly, so the clock and timers show the right time.
12. **Attitude jumps from GPS compensation** (#140). When two GPS fixes arrived in the same read, the time between them looked like microseconds and the speed change was taken as a huge acceleration, tilting the horizon. The time step now comes from the GPS fix time itself, and compensation is skipped after a GPS gap of more than 3 seconds.
13. **RB-04 connected to RB-01: fuel and battery showed other values** (#139). The RB-04 now reads `$RBEMS` in the RB-01's field order (fuel pressure, fuel 1, fuel 2) and the battery voltage with one decimal (e.g. 12.6 V). Older RB-01s that do not send the battery voltage still work.
14. **Altimeter read wrong at altitude.** Altitude was a straight 30 ft per hPa below QNH: about 150 ft high below 6,000 ft, then **low** above it, 500 ft low at 10,000 ft and 1,750 ft low at 15,000 ft. It now uses the standard atmosphere (ISA) formula, as a real altimeter does, so it reads the same as your panel altimeter at the same QNH. The variometer, calculated from the altitude, is corrected with it (it was about 10% high near the ground and 20% low at 10,000 ft).
15. **Auto QNH was off at higher airfields.** The QNH suggested from the GPS altitude used a rough table: about 2 hPa (55 ft) off at a 1,000 m airfield, 5 hPa at 1,500 m and 9 hPa at 2,000 m. It now uses the same formula as the altimeter, so after pressing QNH the altimeter matches the GPS altitude.
16. **RB-09 altimeter went INOP above 12,000 ft.** The RB-09 still had the old 12,000 ft ceiling that bugfix 6 removed from the RB-02; it now uses the same check as its master.
17. **RB-05 / RB-07 traffic: wrong relative flight level.** The FL difference of a target moved in steps of about 330 ft and could read up to 3 FL low (a target 132 m above showed +3FL instead of +4FL). Radar and traffic list now show it to the nearest 100 ft, and the vertical filter uses the same value.

### Known Bug
None known at the time of release. Please report anything you find on GitHub or Discord.

### Changes
1. **RB-02 as backup attitude for RB-01, new** (#141): connect an RB-02 to the RB-01 over USB with NMEA output enabled and it streams its attitude (`$RBATT`), now including the turn rate, so the RB-01 can use it as a backup attitude source. An RB-09 slave uses the same turn rate for its Turn & Slip; with RB-Simulator or an older RB-01 that does not send it, the RB-09 still works it out from the yaw.
2. **Turn & Slip calibrated to standard rate** (#141): the airplane's wing now sits on the "2 MIN." mark at 3°/s, as on a real turn coordinator, and stops at twice standard rate. The symbol also pivots on the dial's centre, so the wings rest exactly on the level marks.
3. **RB-09 Slave Display, new** (#133): a remote display showing attitude and air data received over USB (`$RBATT` / `$RBAIR`) from RB-Simulator on a PC or from an RB-01. Available for 2.1" and 2.8" touch displays.
4. **RB-04 EMS: Fahrenheit scale** option in the Setup screen, saved across power cycles.
5. **RB-04 EMS: USB input**: engine data can now arrive on the USB port as well.
6. **Display pixel clock**: every binary is built for 20, 19 and 18 MHz pixel clocks. Start with `20-UseThis`; if your display flickers or shows noise, try `19-Alternative1`, then `18-Alternative2`.
7. **Faster firmware**: built with performance optimisation enabled.
8. **For builders who compile themselves** (#61): Linux build script `BuildMachine-2.0.sh` next to the Windows one, and the missing third-party drivers (battery, buzzer, IO expander, RTC, SD card) are now in the repository, so a clean checkout compiles.
9. **Automated checks** (#131, #132): every change is now compile-checked on GitHub for all variants, and runs about 265 automated tests of the GPS, FLARM, EMS, RB-09, attitude-filter and encoder logic on a PC, with no hardware needed.
10. **Licence clarified**: AGPL-3.0-only community edition, plus a commercial licence from XIAPROJECTS SRL. See the README.

### RB-02 Features
Warning: since the version 1.1.19 a SDCard is recommended due to resources loaded externally.
1. Customisable splash screen (image that can be displayed when ever you want)
2. GPS Speed, with KMH or KT configuration and colored arcs
3. Attitude indicator GPS Assisted
4. Advanced Attitude Indicator with vertical speed arcs
5. Altimeter with QNH settings and Auto QNH, standard atmosphere (ISA) like a panel altimeter
6. Altimeter digital with GPS Altimeter comparation
7. Slip & Turn with standard-rate (2 MIN.) turn indicator
8. Gyro based on Gyroscope assisted with GPS Track
9. GPS Map based on BMP Tiles MapBox, you can load your map in the SDCard
10. Variometer
11. G-Meter with Max-Negative stored
12. Timers: up to 3 timers with GPS UTC Clock
13. Checklist loaded from SDCard
14. INOP warning on GPS, barometer and attitude loss
15. Backup attitude source for RB-01 over USB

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
