# RB-02 magnetic compass

Source text for the RB-02 manual (pilot and installation chapters). It describes the
firmware as implemented in `main/RB/RB02_Compass.c`, `RB02_HeadingSource.c`,
`RB02_CompassService.c` and `RB02_CompassSetup.c`. Nothing here has been flown or run on
hardware yet: see "Not verified" at the end.

## What it is

An external I2C magnetometer gives the RB-02 a **magnetic heading**. The heading is
tilt-compensated with the RB-02's own pitch and roll. It is shown on the TRK screen. It is not
fed into the attitude filter.

Supported chips, detected automatically at power-on by their chip ID:

| Chip | I2C address | Notes |
|---|---|---|
| MEMSIC **MMC5883MA** | 0x30 | First choice. SET/RESET coils cancel offset and temperature drift. |
| QST **QMC5883P** (newer GY-271 and GY-85 boards) | 0x2C | The chip flown on RB-01 (the test aircraft): ±3-4° once calibrated in flight. |
| QST **QMC5883L** (most GY-271 and GY-85 clones) | 0x0D | Often sold as "HMC5883L". |
| Honeywell **HMC5883L** (original GY-271 and GY-85) | 0x1E | Out of production. Older boards only. |
| AKM **AK8963** inside an InvenSense **MPU-9250 / MPU-9255** (GY-91, GY-9250) | 0x0C, behind the MPU at 0x68/0x69 | The RB-02 switches the MPU to bypass to reach it, and turns the MPU's own accelerometer and gyro off. |

**GY-91 boards** carry an MPU-9250 and a BMP280. Many are sold with an **MPU-6500**
instead, which looks the same and has **no magnetometer**: **SELF TEST** then says
`MPU-6500: has no magnetometer`. The GY-91's BMP280 sits at 0x76 or 0x77: if the RB-02
already has a barometer at the same address, the two collide; remove one or move one
with its SDO pin.

**GY-85 boards** work as they are. A GY-85 carries a magnetometer (one of the last three
chips, depending on the revision), an ITG-3205 gyro (0x68) and an ADXL345 accelerometer
(0x53). The RB-02 uses only the magnetometer. Its attitude still comes from its own sensor.
The gyro and the accelerometer are never written to. Settings → Compass → `Chip:` shows which
magnetometer was found. The axes printed on a GY-85 belong to the accelerometer, and the
magnetometer chip may be turned relative to them. Set **MOUNTING** from the magnetometer
chip's own axes. Then check `Raw uT` with the nose pointing north: X should be the largest
positive value.

Firmware: the `RB-02-TOUCH-30hz-GPS-2.8`, `RB-02-NONTOUCH-30hz-GPS-2.8` and
`RB-02-NONTOUCH-30hz-GPS-2.8-TRK` builds (`RB_ENABLE_MAG`), and the standalone compass
`RB-02-TOUCH-30hz-MAG-2.8` and `RB-02-NONTOUCH-30hz-MAG-2.8`: the TRK screen alone, with no
GPS.

## Installation

- Put the chip on its own small breakout, on a short cable (tens of cm). Keep it away from
  the display backlight, steel panel parts, speakers and avionics wiring.
- It shares the RB-02's I2C bus with the attitude sensor. If the magnetometer stops
  answering, the RB-02 gives up on it after 5 failed reads and tries again every 5 s. The
  attitude keeps working. A long, unshielded I2C cable is still the most likely cause of
  trouble.
- Mount the breakout square to the aircraft axes, on a bracket that cannot move.
- **Settings → Compass → MOUNTING** selects how the board is oriented. Each tap steps
  through the 24 right-angle orientations, shown as `X <dir> Z <dir>`: where the chip's X
  axis and Z axis point (FWD, AFT, RIGHT, LEFT, UP, DOWN), as printed on the breakout.
  Default: `X FWD Z DOWN`. A small residual misalignment is taken out by the heading
  offset.
- After the 24 rotations come their 24 mirror images, shown as `X <dir> Y <dir> Z <dir>`.
  They are for a chip or breakout with one axis reversed (some clones, or a chip on the
  underside of a board): there MAG turns the wrong way (heading goes down in a right
  turn) and no rotation fixes it. Pick the one whose X, Y and Z match where the axes
  really point. Firmware older than this does not know them: going back to it resets the
  compass settings.

## TRK screen: MAG, GPS TRACK, GYRO

A tap in the **centre** of the TRK screen selects the heading source, in turn:

**MAG → GPS TRACK → GYRO → MAG**

On NONTOUCH units with the knob, the knob press does the same. The choice is kept across
power cycles. If you have never chosen, the RB-02 starts on MAG when a calibrated
magnetometer is fitted, and on GPS TRACK otherwise.

The standalone `MAG` builds have no GPS: the tap goes **MAG → GYRO → MAG**, and they start on
MAG even before the calibration (`MAG NOT CAL`). Calibrate them with **CALIBRATE ON GROUND**.

| Label | Shows |
|---|---|
| `MAG` | Magnetic heading from the compass |
| `GPS TRACK` | GPS track (true), when the GPS has a fix and the ground speed is above 5 km/h |
| `GYRO` | Directional gyro. It drifts: set it with N / S (±10°) |

When the chosen source has no valid heading, the number shows `---`, the card stays where it
was, and the label says why:

| Label | Meaning |
|---|---|
| `MAG NO CHIP` | No magnetometer answers |
| `MAG NOT CAL` | Not calibrated yet (see below) |
| `MAG INVALID` | The readings are unusable right now: the chip stopped measuring, an axis is stuck, or a second of disturbed readings |
| `GPS TRACK NO FIX` | No GPS fix |
| `GPS TRACK SLOW` | Ground speed at or below 5 km/h: the track is meaningless |

The RB-02 never switches source by itself.

**GYRO** starts from the value that was on the card when you selected it. The card does not
jump. Then it turns with the gyro. N and S move it by 10° and work in GYRO only.

**MAG is magnetic and GPS TRACK is true.** They differ by the local magnetic variation
(about 4° east in northern Italy) and by the wind correction angle. The RB-02 has no
variation model.

The attitude reset dialog (QNH / CAGE) no longer opens from the TRK screen. Open it with a
centre tap on the attitude or altimeter screens.

## Calibration: in flight is the reference

On the ground, with the aircraft on its wheels: see **Aircraft on the ground** below. It gives
a compass to fly with; the in-flight calibration then confirms or replaces it.

The magnetometer reads the earth's field plus the aircraft's own fields from steel parts,
magnets and currents. Calibration measures and removes the aircraft's part. RB-01 taught
three lessons on the test aircraft, and the RB-02 procedure follows them:

1. **Recording the minimum and maximum of each axis does not work in flight.** Normal turns
   never reach the extremes at a 59° dip, so the centres came out 50-70 mG wrong and the
   heading 23-35° wrong. The RB-02 fits an ellipsoid to all the readings instead (least
   squares, an offset and a scale per axis).
2. **A calibration on the ground does not work.** A field present only when parked, about
   20 µT toward the right wing on the test aircraft, put a ground calibration 24 ± 11° off in flight.
   The RB-02 refuses calibration readings below 55 km/h GPS ground speed.
3. **The least-squares fit on in-flight readings works:** within ±3-5° on every heading.

### Procedure

1. Fly in smooth air, in VMC, with the autopilot off. Leave the radios, transponder and
   electrical load as they are in normal cruise.
2. **Settings → Compass → CALIBRATE.** The status line shows
   `CAL: coverage nn%  samples nnn`. `CAL: NEED GPS > 55 KM/H` means no GPS or too slow.
   Without a GPS, use the ground calibration below.
3. Fly a full **360° turn to the left at about 30° of bank**, then a full **360° turn to the
   right at 30° of bank**. Add gentle pitch changes (about ±10°) during the turns. They make
   the calibration of the vertical axis more accurate.
4. Coverage counts 30° heading sectors flown at more than 15° of bank, in each direction.
   At **80 %** the RB-02 fits the calibration by itself and shows the result:
   - `FIT OK residual r%  n nnn`, with an **ACCEPT CALIBRATION** button. Accept stores the
     calibration. **REJECT** keeps the old one.
   - `FIT REJECTED: <reason>`. The old calibration stays. **CLOSE**, then try again.
     The Offset and Scale lines show the rejected fit's values (`Fit offset`, `Fit
     scale`) until CLOSE, and the readings go to the USB console as `MAGCAL,...` lines
     when a computer is connected: send them with a support request.
     Reasons:
     - `RESIDUAL HIGH`: the readings do not lie on one ellipsoid (more than 4 %). Turbulence,
       a changing electrical load, or a field source moving during the turns.
     - `IMPLAUSIBLE`: a scale below 10 µT or above 120 µT, or one axis more than 1.6 times
       another. Look for a magnet near the chip, or a wrong chip.
     - `NO FIT`: the turns did not cover enough directions.
     - `LOW COVERAGE`: the reading buffer (600) filled before the turns were complete.
     - `X/Y/Z AXIS NOT MOVING`: one chip axis barely changed while the others swung
       (spread under 5 % of the widest axis). The chip's axis is dead, or the chip is not
       fixed to the unit and did not turn with it. A calibration cannot fix either: replace
       or fix the chip. On 2026-12-16 a bench HMC5883L read Z = 5.7 µT whatever the
       attitude; before this check it showed `IMPLAUSIBLE 19.9%`.
   **CANCEL CALIBRATION** stops at any time and keeps the old calibration.
5. **Heading offset.** In straight and level flight, in calm air:
   - Set the local variation once: **Variation −0.5 / +0.5** (east positive).
   - Press **ALIGN TO GPS**. The RB-02 sets the offset so that MAG = GPS track − variation.
     It refuses (`ALIGN REFUSED: level, GPS, MAG valid`) unless the bank is under 5°, the
     ground speed is over 55 km/h and MAG is valid. A crosswind puts its drift angle into
     the offset, so prefer calm air or average out-and-back legs.
   - Or set it by hand against a known runway heading with **Heading offset −1 / +1**.
6. **RESET CALIBRATION** clears the calibration. MAG then shows `MAG NOT CAL`.

Recalibrate after changing the installation, adding equipment near the chip, or changing
MOUNTING.

### Level calibration (RB-01 style, finds the mounting)

**LEVEL CALIBRATION** is the RB-01 flat turn, fitted instead of min/max. It needs no GPS
and no working vertical axis (the bench HMC5883L of 2026-12-16 read Z = 5.7 µT whatever
the attitude), and it sets **MOUNTING** by itself.

1. Set **Dip** to the local magnetic dip (Italy 57-60°, central Europe 63-67°; NOAA's
   magnetic field calculator gives it). It replaces the vertical axis in a bank: 5° wrong
   costs up to 12° of heading at 30° of bank, nothing when level.
2. **Settings → Compass → LEVEL CALIBRATION.** Turn the unit one full circle **flat on a
   table**, slowly: `LEVEL: turn nn%  n nnn`. Samples tilted more than 5° are skipped
   (`KEEP LEVEL`). A table that is not quite level is fine; a hand that wobbles is not.
3. Then `ROCK nose & wings n/30`: tilt the nose up and down and the wings left and right,
   10-45°, for about 10 s. This tells which chip axis points at the nose.
4. `LEVEL OK r% <mounting>` and **ACCEPT CALIBRATION**: it stores the calibration, the
   mounting it found, and a heading offset of 0. Rejections:
   - `NOT FLAT`: no chip axis stayed still in the turn: tilted, or the chip is not square
     to the unit.
   - `TURN UNCLEAR`: the field did not follow the gyro's turn.
   - `TILT UNCLEAR`: the rocking did not single out one forward axis: rock more, and check
     the Dip.
   - `RESIDUAL HIGH`, `IMPLAUSIBLE` as above.
5. Fine-tune with **Heading offset** (-10 / -1 / +1 / +10) against a known heading.

The level calibration only fits the two horizontal axes and never reads the vertical
one. Simulated on all 48 mountings with a dead vertical axis: within 1.5° level and 3° at
30° of bank, with the right Dip.

### Compass swing: the mounting and the offset, without the gyro

After a 3D calibration (CALIBRATE or CALIBRATE ON GROUND, then ACCEPT), COMPASS
SWING finds how the chip is mounted and the heading offset from four directions:

1. Know where magnetic North is (phone compass set to magnetic, runway, hangar line).
   Away from steel and electronics.
2. COMPASS SWING. Hold the unit level (under 10 degrees of bank, 10 nose down to 20
   nose up, so an aircraft on its tailwheel is fine) pointing magnetic North and
   press MARK NORTH; hold it still for 2 s (HOLD STILL n/40).
3. Turn right a quarter turn to East, MARK EAST; then South and West the same way.
   After two points FINISH is available; four give the deviation at each.
4. The result: the mounting with the angle the chip is turned by (`X AFT Z DOWN -35`),
   how far the horizontal centre moved, `Dev N E S W` (each point's error) and the dip
   it measured. ACCEPT SWING stores the mounting, the turn and the corrected centre,
   and sets the heading offset to 0.

The swing reads only the magnetometer: every mounting turns the points into
headings, the right one reads them a quarter turn apart, the right way round, with
the same dip at each. What North leaves is the chip turned on the airframe (a
breakout fitted at an angle): it goes into the mounting (`MOUNTING: ... +n`, within
50 degrees), so the tilt compensation in a bank uses the chip's real axes. Pointing
North a few degrees off therefore reads as the chip turned a few degrees: harmless
level, a degree or two in a bank. With three or four points the horizontal centre is
measured as well (the circle the level field traces: the classic swing's B and C);
the vertical axis's centre stays the 3D calibration's. The gyro is used
only to check that each turn was to the right (a turn left would make the mirrored
mounting look right). Refusals: `NEED 2 POINTS 90 APART`, `NOT FLAT`,
`TURN RIGHT: N E S W`, `MOUNTING UNCLEAR` (two different mountings read the points),
`POINTS DISAGREE` (no mounting reads all points within 15 degrees, or the dip
differs by 10 degrees between them: a disturbed place, or a poor calibration).
`DISTURBED?` next to the dip: it is more than 10 degrees from the Dip setting.
The Dip setting's sign (positive: northern hemisphere) tells the chip from the
chip upside down. MOUNTING (the button) clears the turn. Console:
`MAGSWING,<k>,x,y,z,pitch,roll,gyro` and `MAGSWING,RESULT,...`.

### Aircraft on the ground: nosewheel and tailwheel

An aircraft on its wheels cannot be banked 15°, so CALIBRATE ON GROUND cannot finish, and
a tailwheel stands 10-15° nose up, which LEVEL CALIBRATION refuses. **AIRCRAFT TURN** needs
only one full turn in place, at whatever attitude the aircraft stands in.

**1. Before the installation, in your hands.** CALIBRATE ON GROUND, then ACCEPT. Do it with
the unit and the magnetometer held together, away from steel. It measures the chip itself
(the scale of each axis, and that all three work). AIRCRAFT TURN refuses without it:
`TURN: CALIBRATE FIRST (3D)`. If the chip is mounted in its final position relative to the
unit, do the COMPASS SWING now too: for a chip with a reversed axis this is **required**,
because one turn cannot tell it from a normal one.

**2. Install, then level the attitude.** Put the aircraft in its **level flight attitude**
by its levelling points: a tailwheel with the **tail on a stand**. Set **Panel Roll** and
**Panel Pitch** in Settings until the horizon is level. Do not do this with the tail on the
ground: the horizon would then read 10-15° wrong in flight, and the compass uses it.
If every Panel value is below 1° the firmware applies none of them.

**3. Set the Dip** (Settings → Compass → ADVANCED): the local magnetic dip, to 1° (Italy
57-60°, central Europe 63-67°). On a nosewheel an error shows only in a bank. On a tailwheel
it shows in level flight: in simulation, a Dip 4° wrong gave 3° of heading error.

**4. AIRCRAFT TURN.**

- Choose a place at least 30 m from hangars, vehicles, fences and reinforced concrete: a
  compass rose if there is one. Canopy closed, flaps and controls as in flight, tools and
  phones out of the cockpit, avionics on. **Engine off, magnetos off**: the aircraft is
  pushed by hand.
- Tailwheel: turn it with the tail on the ground, or on a wooden or aluminium dolly, but the
  same way all round. Lifting the tail during the turn discards the readings (`TILTED`).
- Press AIRCRAFT TURN, then turn the aircraft **one full circle**, left or right, pivoting on
  the spot. Pauses are fine. `AIRCRAFT: turn nn%  n nnn`. If it stays at 100 %, keep
  turning: it wants 60 readings.
- `TURN OK r%  Dip used nn`: **ACCEPT CALIBRATION**. The mounting is kept. Rejections:
  - `RESIDUAL HIGH`: the readings are not on a circle (more than 5 %). Steel nearby, or an
    electrical load that changed.
  - `DIP OR PLACE`: the field strength does not match step 1. Wrong Dip, or a disturbed place.
  - `TURN UNCLEAR`: the field did not follow the gyro.
  - `IMPLAUSIBLE`: the aircraft's own field is more than 1.5 times the earth's. Move the
    chip away from the steel or magnet.

**5. COMPASS SWING** in the same place: point the **nose** at magnetic North, East, South and
West, turning right, with MARK at each. It accepts up to 20° nose up and 10° of bank, so a
tailwheel stays on its tail. It sets the mounting as installed and shows the deviation at
each point. ACCEPT SWING.

**6. Check with the engine running**, brakes on and a pilot at the controls: the heading
must not move by more than a degree or two between engine off and on, and with each
electrical load switched on (alternator, strobes, landing light, radio transmitting).

**7. Check in flight** against the GPS track, on reciprocal legs in calm air. Lesson 2 above
still applies: on the test aircraft a field present only when parked put a ground calibration
24 ± 11° off. Where that happens, replace it with the in-flight CALIBRATE.

How it works: at a constant attitude the field traces a circle around the true vertical,
whatever way the chip is turned. The circle's centre gives the hard iron across the vertical,
its radius the horizontal field, and the Dip separates the rest of the hard iron from the
earth's vertical field. Simulated on all 48 mountings with 0.5 µT of noise and a 1° apron
slope, with the right Dip: within 2° level and 3° at 30° of bank, from 0, 8 and 14° nose up.
Soft iron (steel that bends the field) beyond the chip's own is not modelled: it shows as
residual and as deviation in the swing.

### Ground calibration by hand (no GPS)

**CALIBRATE ON GROUND** runs the same collection, ellipsoid fit and checks (80 % coverage,
4 % residual, plausible scales) without the 55 km/h GPS check. Use it on the bench, on an
installation with no GPS, or to get a first calibration before the flight one. Lesson 2 above
still applies: in an aircraft, a ground calibration can be well off in flight. Replace it with
an in-flight **CALIBRATE** when a GPS is available.

1. Away from steel, magnets and running motors (a desk lamp, a PC case and a phone all
   count). In the aircraft: engine and avionics as in flight, if that is safe.
2. **Settings → Compass → CALIBRATE ON GROUND.** The status line shows
   `GND CAL: coverage nn%  samples nnn`. The button is hidden while a calibration runs.
3. Hold the unit **tilted about 30° to the left** and turn it slowly through a full circle
   around the vertical, then **tilted 30° to the right** for another full circle. Tilt the
   nose up and down a little as you go. Coverage counts the same 30° sectors as in flight,
   measured by the gyro, so move slowly: under a turn in 3 s.
4. At 80 % the fit runs by itself: `GND FIT OK residual r%  n nnn` and **ACCEPT
   CALIBRATION**, or `FIT REJECTED: <reason>` as above.
5. Without GPS, **ALIGN TO GPS** is refused: set **Heading offset −1 / +1** against a known
   heading (a compass rose, a runway, a reference compass).

The stored calibration does not record whether it was made on the ground.

## Settings → Compass: diagnostics

The values refresh about three times a second.

| Line | Content |
|---|---|
| `Chip:` | Chip name and address (`QMC5883P @0x2C`), `LOST` if it stopped answering, read errors since power-on. `NO CHIP` if none was found. |
| `Raw uT x y z |B| b` | The field in the chip's axes, in microtesla, and its magnitude. **About 46 µT in Italy.** A value far from the local field means a nearby magnet or a faulty chip. |
| `Offset` / `Scale` | The stored calibration, in µT per chip axis, or `NOT CALIBRATED` |
| `Residual r% n nnn yyyy-mm-dd` | Fit quality, number of readings and date of the stored calibration |
| `MAG hhh P p R r` | Magnetic heading now, with the pitch and roll used for tilt compensation |
| `VALID` / `INVALID`, `drops n`, reason | Readings rejected since power-on and the last verdict: `OK`, `SPIKE` (field magnitude outside 0.5-1.5× its 30 s mean), `JUMP` (one reading more than 20° from the heading), `FROZEN`, `STUCK AXIS` |

## How readings are checked

- A reading whose field magnitude is outside 0.5-1.5× its recent mean is dropped and the
  heading holds. After 10 s out of band the mean restarts: the field has changed for good.
- A reading more than 20° from the current heading is held, because no aircraft turns 20°
  in 50 ms. If the new heading persists for 0.5 s, it is accepted.
- More than 1 s of dropped readings makes MAG invalid.
- The same reading 40 times in a row (2 s): the chip stopped measuring, so MAG is invalid.
  One axis unchanged for 60 readings (3 s) while the others move: that axis is dead, so MAG
  is invalid.

On the RB-01 flight of 2026-11-28 a corrupted I2C bus produced heading jumps of 15-43° for
three minutes. Replayed through these checks, the card moved less than 1°. When the bus then
hung, MAG went invalid within 2 s and stayed invalid.

## Not verified

- No RB-02 build with `RB_ENABLE_MAG` has been compiled. The development container has no
  ESP-IDF.
- No chip has been connected. The register sequences come from the roastbeef drivers. The
  QMC5883P one has flown on RB-01. The MMC5883MA, QMC5883L and HMC5883L ones have never
  run on hardware, and no GY-85 has been tried on an RB-02.
- Read rate (20 Hz from the attitude loop), bus timing and the 20 ms I2C timeout are
  untested on the bench.
- AIRCRAFT TURN has run only in host simulations: no aircraft has been turned with it.
- The procedure and thresholds (80 % coverage, 4 % residual, 55 km/h) come from host
  simulations and RB-01 recordings, not from an RB-02 flight.
