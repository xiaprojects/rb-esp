# Preliminary functional hazard assessment: RB-02 2.8" with GPS

Status: **draft, 2026-12-30, not reviewed.** Written by developers from the code of `main` at 27a4ee8, not the opinion
of a DER or CVE. RB-02 is not certified and must not be described as certified or approved. The form and the classes are those of the RB-01
assessment (roastbeef, `docs/certification/fha.md`).

## 1. Scope

One image: `RB-02-TOUCH-30hz-GPS-2.8`. Pages: speed, attitude (AAT), analogue and digital altimeter, turn and slip, heading (TRK), map,
variometer, G-meter, clock, checklist, settings, vibration. No traffic, engine page, Bluetooth function or USB host. A pitot sensor
(MS4525DO) and a magnetometer are optional: the image looks for them at power-on.

**Not covered in detail:** remote commands, remote knob and firmware update (a separate assessment; one row here, RB02-FHA-SET-1), hardware, supply,
temperature, EMC, and the other templates.

## 2. Assumptions

| # | Assumption |
|---|---|
| A1 | RB-02 is **secondary and not required**. The required instruments stay installed and are the primary reference |
| A2 | Day or night VFR. RB-02 is no reference for flight in cloud |
| A3 | Class I aeroplane (typically one engine, 6,000 lb or less), microlight or experimental, one pilot |
| A4 | Nothing that RB-02 sends controls the aircraft |
| A5 | The pilot knows from the manual that speed is GPS ground speed when no pitot sensor is fitted |

If one is not true, the severities are not valid. Severity as in AC 23.1309-1E: no safety effect, minor, major, hazardous, catastrophic.
Target: software level **D, prepared for C**. All severities are proposals.

**Types:** *loss* = no value, or INOP; *misleading* = wrong value without INOP; *frozen* = old value without INOP.

## 3. How sure each statement is

| Mark | Meaning |
|---|---|
| **T** | A host test in this repository shows it; its name is given |
| **S** | Tried on a computer for this document, with the real source files and simulated sensors. The trial programs are not in the repository |
| **C** | Read in the code, not tried |
| **F** | From a recorded flight |
| **A** | Assumed |

Nothing here was tried on a device for this document.

## 4. Hazard table

| ID | Failure condition | Effect on the pilot | Severity | What is there | What is missing | Mark |
|---|---|---|---|---|---|---|
| RB02-FHA-ATT-1 | Attitude lost | Uses the required instruments or the horizon outside | Minor | INOP within 1 s when the sensor stops, repeats its data or its task is blocked; back only after 3 s of agreement with gravity | The horizon stays drawn above the INOP banner and can still be followed | T `test_imu_inop_within_1s_with_the_sensor_task_blocked`, `test_imu_repeated_data_is_a_failure`; S |
| RB02-FHA-ATT-2 | GPS stops in a turn, then the aircraft rolls out | Wrong bank for up to 5 s: **20 degrees** at worst | Major | INOP 5 s after the last `RMC`; the correction then goes to zero | A shorter limit: about 12 degrees with 2.5 s (`gps-attitude-limit.md`). Issue #186 | S; T `test_the_turn_goes_when_the_gps_stops` |
| RB02-FHA-ATT-3 | GPS with one position a second, long turn | Error up to **4.6 degrees** in a 180 degree turn in one minute at 156 kt. With two or more a second: under 1 | Minor to major | Nothing: the page does not know the rate | A minimum GPS rate in the manual, or #176 | S |
| RB02-FHA-ATT-4 | No GPS | A coordinated turn is shown as level: 23 degrees wrong | Minor, because INOP is shown | INOP on the attitude page | See ATT-1: the horizon stays drawn | S |
| RB02-FHA-ATT-5 | GPS position data wrong but accepted | Wrong bank or pitch | Major | Correction limited to 1.5 g along and 2 g across the track | The checksum and the "void" status of a sentence are not checked | C; S for the checksum |
| RB02-FHA-ATT-11 | GPS that sends 10 sentences a second with a new position only once a second | The turn of a second taken as the turn of 0.1 s: correction of **2.0 g instead of 0.55 g** for one sentence, then none for nine (6 deg/s at 100 kt, host test) | Major | Since #176 only a sentence with a new position and a new speed or track counts, with the time since the last such one. A repeated one keeps the correction, for 1.5 s at most (`RB02_GpsRate`) | A receiver that changes speed or track without measuring them cannot be recognised. Never tried with a real receiver at 10 Hz | C, S |
| RB02-FHA-ATT-6 | Power returns in flight, or start while moving | The gyro offset is not measured until a still moment. **An offset of 5 deg/s left in gives an attitude over 60 degrees wrong, without INOP**; 2 deg/s gives 0.2 | Major | The chip's own calibration at start; a window with a changing rate is refused | INOP, or a message, until a calibration is accepted. How large the offset is after the chip's own calibration was not measured. **Decided 2026-12-30:** manual only, no code now; kept as technical debt | S, C |
| RB02-FHA-ATT-7 | Calibration (start or CAGE) accepted in a steady turn | In a trial at 3 deg/s: attitude right within 0.4 degrees, but **turn rate wrong by 2 to 3 deg/s** (see TRN-2) | Major | Limits on rate and noise | A steady turn below 15 deg/s cannot be told from an offset | S; `docs/gyro-calibration.md` |
| RB02-FHA-ATT-8 | Aerobatics | Wrong attitude for seconds. On 2026-12-12 pitch was up to 100 degrees from the reference EFIS, with about 35 s of disagreement | Major | Corrected afterwards (#145) and replayed | A recorded flight with the corrected version | F; T `test_replay_wingover_follows_the_g5` |
| RB02-FHA-ATT-9 | Wrong panel alignment | Constant error in pitch and bank | Major | Shown in the settings | A limit smaller than 64 degrees; a check before flight | C |
| RB02-FHA-ATT-10 | The pitch ladder does not turn with the horizon | In a bank the ladder reads too little pitch: 10 degrees shows as about **7 at 45 degrees of bank and 5 at 60**. The coloured horizon is right | Major | The ladder turns with the horizon since #180 | A look at a real display | S; T `test_ladder_reads_the_pitch_at_every_bank` |
| RB02-FHA-SPD-1 | Speed lost | Uses the required airspeed indicator | Minor | INOP without pitot and GPS, 5 s after the last `RMC` | RB-01 asks for 2 s | S |
| RB02-FHA-SPD-2 | Ground speed read as airspeed | Too slow on approach with a tailwind: stall | Major | The speed page says GPS SPEED or AIR SPEED | The coloured arcs stay on a GPS speed. **The attitude page always shows GPS speed, also with a pitot, and says only KT or KMH** | S, C |
| RB02-FHA-SPD-3 | Speed above the end of the dial | **The needle goes round: at 230 kt on a 200 kt dial it points near 5** | Major | The digits are right | A stop at the end of the dial. **Decided 2026-12-30:** no change. The maintainer accepts it as a feature: the needle goes round, as on a physical instrument. Manual only | S |
| RB02-FHA-SPD-4 | Pitot blocked, iced or badly zeroed | Wrong airspeed, trusted because it says AIR SPEED | Major | A sensor that stops for 1 s falls back to GPS speed, with the other title; zero above 150 Pa refused | A comparison with GPS speed | T `test_present_sensor_reads_after_its_zero_and_goes_stale`, `test_rezero_in_moving_air_keeps_the_offset`; C |
| RB02-FHA-ALT-1 | Altitude lost | Uses the required altimeter | Minor | INOP when the barometer does not answer or is out of range | - | T `test_bmp280_that_stops_is_inop_and_the_altitude_stays` |
| RB02-FHA-ALT-2 | The barometer chip alone loses its power for a moment | **A wrong, constant altitude without INOP until the next power-on**: 5,723 ft with the calibration of the data sheet, 1,657 to 9,275 ft with others | Major | Nothing: the chip answers and the pressure is in range | Detection of the reset value, and a new set-up, as the IMU has. **Decided 2026-12-30:** no code now; kept as technical debt, issue #184 | S, with the reset value of the data sheet (A) |
| RB02-FHA-ALT-3 | Barometer answers with a constant value, or its task stops | Frozen altitude, vertical speed near zero | Major | Task stopped: INOP 4 s after the last good reading (#187) | Constant value: a limit, after a measurement of what a still barometer gives (#187, part B) | T `test_bmp280_altitude_has_an_age`; S; C for the constant value |
| RB02-FHA-ALT-4 | Wrong QNH | About 27 ft for each hPa | Major | QNH and GPS altitude are on the altimeter pages | The pages do not say if QNH is AUTO or set by the pilot | S, C |
| RB02-FHA-ALT-5 | AUTO QNH when the real QNH is 10 hPa or more from 1013 | **AUTO never corrects it.** At QNH 1030 the altimeter showed -125 ft with 340 ft from the GPS | Major | The pilot can compare the two altitudes | A first QNH without this limit, or a warning | S; T `test_auto_qnh_leaves_qnh_alone` |
| RB02-FHA-ALT-6 | Power returns in flight | QNH goes back to 1013 | Major | QNH is shown | QNH is not stored | C |
| RB02-FHA-ALT-7 | GPS lost, altimeter page open | The GPS altitude beside the needles is frozen, without INOP: the comparison of ALT-4 is false | Minor | - | Dashes instead of the old number | S |
| RB02-FHA-VSI-1 | Vertical speed lost or wrong | Uses the required one, or the altitude trend | Minor | INOP with the barometer; the needle stops at the end of the dial | As ALT-2 and ALT-3 | T `test_vario_needle_pegs_instead_of_wrapping` |
| RB02-FHA-TRN-1 | Turn and slip lost | Uses the required one | Minor | INOP as for ATT-1 | - | S |
| RB02-FHA-TRN-2 | Turn rate wrong | A turn not seen, or shown in level flight | Minor (major without A2) | - | As ATT-6 and ATT-7 | S |
| RB02-FHA-HDG-1 | Heading lost | Uses the required compass | Minor | Dashes and the reason; INOP without fix, chip or calibration | - | T `test_heading_source_inop` |
| RB02-FHA-HDG-2 | GYRO shown while the sensor has stopped | Was a frozen heading without INOP | Major | Dashes and INOP while the attitude is INOP, then dashes until the pilot aligns the heading (#185) | One touch ends the dashes, also when the heading is still wrong: the pilot has to set it | T `test_gyro_heading_is_lost_with_the_attitude`; S |
| RB02-FHA-HDG-3 | GYRO used for long | Heading drifts slowly | Major | The page says GYRO | A time limit: RB-01 proposes a flag after 60 s | C |
| RB02-FHA-HDG-4 | Track read as heading | Wrong by the drift angle | Major | The heading page says GPS TRACK, and shows dashes when slow | On the attitude page the number has no name | S |
| RB02-FHA-HDG-5 | Magnetometer wrong (calibration, mounting, iron near it) | Wrong heading | Major | Spikes, a frozen or a dead chip are refused | A comparison with the GPS track | T `test_gate_frozen_vector_goes_invalid_after_40_reads` |
| RB02-FHA-MAP-1 | Own position lost | Uses the chart | Minor | INOP | - | S |
| RB02-FHA-MAP-2 | Own position wrong, or wrong map file | Airspace or terrain misjudged | Major (as proposed for RB-01) | - | As ATT-5; a check of the map files | C |
| RB02-FHA-G-1 | G-meter lost or wrong | A limit passed without notice | Minor | INOP as for ATT-1 | - | C |
| RB02-FHA-CLK-1 | Clock wrong | Fuel time misjudged | Minor | - | After GPS loss the UTC stays frozen; a timer across midnight is wrong; **the INOP of the page before stays on the clock and checklist** | S; C for midnight |
| RB02-FHA-CHK-1 | Checklist lost or cut | Uses the paper one | No safety effect | - | A text over 4,095 characters is cut without a sign | C |
| RB02-FHA-SET-1 | A setting is changed by a command, a knob or a touch, or lost | As the row of the value concerned | Major | Checksum, ranges, confirmation on USB | No refusal in flight, no message on the screen | C |
| RB02-FHA-SYS-1 | Whole unit lost or restarts | All pages lost for at least 10 s | Minor | The required instruments | See ATT-6 and ALT-6 for what follows | C |
| RB02-FHA-SYS-2 | The display task stops | **The whole picture freezes, without INOP**: INOP is drawn by the same task | Major | With the default settings of ESP-IDF, the watchdog only prints a message; it does not see a task that waits | A watchdog on the display task that restarts the unit. **Decided 2026-12-30:** manual only, no code now; kept as technical debt. Later a running time on the screen, so that the pilot sees that the picture is alive | C |
| RB02-FHA-SYS-3 | Interference with other equipment | Radio or navigation disturbed | Major | - | EMC test | A |

## 5. One cause, several values

| Cause | What it takes with it |
|---|---|
| GPS | Attitude in turns, speed, track, map, UTC, AUTO QNH. **AUTO QNH makes the altimeter follow the GPS altitude, so comparing them proves little** |
| Sensor bus (I2C) | Attitude, altitude, vertical speed, turn, compass, pitot. An optional sensor that blocks it takes all: then INOP on the pages of attitude and altitude |
| Supply, processor, display task | Everything |
| Stored settings | Alignment, dial, units, calibration of the compass |
| One software image | The checklist runs beside the attitude with no wall between: all of it needs the level of the highest row |
| Shared with RB-11 | The attitude filter. RB-11 is no independent check of an RB-02 |

## 6. Result

- With A1 to A4 no row is above **major**: level D is enough, as targeted.
- The aim that every wrong or frozen value becomes a loss with INOP is **not met**. The clearest gaps: ATT-2, ATT-6, ALT-2, ALT-3 (constant value), SPD-3, SYS-2.
- **No failure rate is known** for the board, the display or the sensors. The limit for a major condition in Class I is 10⁻⁴ per hour (AC 23.1309-1E):
  it cannot be shown today.
- These gaps are findings, not corrected here.

**Decisions of the maintainer, 2026-12-30.** The severities stay proposals.

| Gap | Decision |
|---|---|
| ALT-2 | No code now, technical debt: issue #184 has a plan. The gap stays open |
| ATT-6 | Manual only for now, technical debt. The gap stays open |
| SPD-3 | Accepted as a feature, as on a physical instrument. Manual only |
| SYS-2 | Manual only for now, technical debt. Later a running time on the screen. The gap stays open |
| HDG-2 | Issue #185, plan approved and done |
| ATT-2 | Issue #186: analysis done, `gps-attitude-limit.md` recommends 2.5 s. The change waits for a decision |
| ALT-3 | Issue #187, plan approved. Stopped task: corrected. Constant value: waits for the measurement |

## 7. Questions for the maintainer

1. Is **major** right for wrong attitude, altitude, speed and heading under A1 and A2? "Hazardous" would point to level C as soon as A1 or A2 falls.
2. Is INOP over a horizon that stays drawn enough, or must the horizon go away?
3. Is 5 s without GPS acceptable for the attitude, with up to 20 degrees of error, or should it be shorter? Issue #186 proposes 2.5 s.
4. Answered for now (ATT-6): no code. Open for later: must the attitude be INOP until a gyro calibration is accepted? After a restart in rough air it
   could then stay INOP for long.
5. Do the pitot and the magnetometer belong to the assessed configuration, or are they left out of the first one?
6. AUTO QNH: keep it on at each start, and what should it do beyond 10 hPa?
7. Is a wrong position on the map minor or major?
8. Which GPS receiver, and how many positions a second, is the assessed one?
9. Is aerobatic flight inside the assessment, or a limitation in the manual?
