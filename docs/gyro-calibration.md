# Gyro calibration and the CAGE button

Source text for the manual (pilot and installation chapters). It describes the attitude
calibration as implemented in firmware 1.7.4: `QMI8658_GyroCalibrationStart()` in
`main/QMI8658/QMI8658.c`, the acceptance test `RB02_GyroCal_*` in
`main/RB/RB02_AttitudeMath.c`, and the boot sequence, CAGE prompt and settings button in
`main/RB/RB02.c`. The magnetic compass has its own procedure: see
[compass-calibration.md](compass-calibration.md).

## What is calibrated

The attitude comes from the QMI8658, a 6-axis IMU: a 3-axis gyroscope and a 3-axis
accelerometer, fused by a Madgwick filter. Every gyroscope reads a small rate when it is not
turning at all: the **zero-rate offset**, or bias. On the QMI8658 units in the field it is up
to 15 °/s per axis, and it changes from unit to unit and with temperature. If it is not
removed, the filter integrates it as a real rotation: the horizon slowly rolls or pitches away
and the gyro heading drifts.

Calibration measures that offset while the aircraft is still and subtracts it from every
sample afterwards (`GyroBias`). Nothing else is calibrated: the accelerometer is used as
it is, and the horizon is not "levelled" to the panel (see Limitations).

## How a calibration works

There is one calibration procedure, used at power-on, by CAGE and by the settings button:

1. The gyro is sampled for a **5 second window** (125 samples at the default 40 ms sensor
   loop).
2. At the end of the window the firmware computes, for each axis, the mean, the standard
   deviation and the difference between the mean of the first and second half.
3. The window is **accepted** only if every axis passes all three checks:

   | Check | Limit (per axis) | Rejected as | What it catches |
   |---|---|---|---|
   | standard deviation | ≤ 0.30 °/s | `not still` | vibration or manoeuvring: someone moving the aircraft, a rough idle |
   | mean | ≤ 15 °/s | `turning` | a rate larger than any sensor offset: a turn |
   | first half − second half | ≤ 0.20 °/s | `rate changing` | a turn being entered or left |

4. If accepted, the window's mean becomes the new bias and the calibration ends.
5. If rejected, the previous bias stays in use and a new 5 s window starts immediately.

With the engine running the gyro noise is about 0.1 °/s, so a calibration normally succeeds
with the engine on, provided the aircraft is not moving.

## At power-on

About 7 seconds after power-on, during the loading screen, the boot calibration starts. It
has **no time limit**: it keeps trying 5 s windows until one is accepted. If the aircraft is
being taxied, it waits out the turns and is accepted at the first still moment (holding
short, run-up).

Before 1.7.4 the boot calibration took three single samples half a second apart, with no
check that the aircraft was still. Powered on while taxiing, it could store a turn rate as
bias: an 8 °/s yaw bias came from exactly that on the 2026-12-12 flight.

**Procedure for the pilot:** power on the instrument with the aircraft stationary, and keep
it still (engine running is fine) for at least 15 seconds after the loading screen ends.

The RB-09 remote display performs no calibration: it has no sensor of its own and shows the
already calibrated attitude sent by the master (RB-01 / RB-02).

## The CAGE button

On touch displays, tapping the **centre of the attitude screen** (also the ALT, AAT, VBR and
TRN screens, where built) opens the *Attitude* box: "Would you like to cage sensors?",
with the buttons **QNH** (GPS builds only), **CAGE** and **CANCEL**.

**CAGE re-measures the gyro bias**, using the procedure above, without restarting the
instrument. Use it when the horizon or the gyro heading is drifting with the aircraft still,
for example after power-on in a moving aircraft or after a large temperature change.

- It is a **manual** calibration: it tries **6 windows, 30 seconds at most**. If none is
  accepted in that time it gives up and **keeps the previous bias**: a CAGE done while
  turning or taxiing changes nothing rather than storing a wrong bias.
- Keep the aircraft still for at least 5 seconds after pressing it, longer if it might be
  rocking.
- CAGE only replaces the bias. It **does not reset the horizon** and does not set the
  current attitude as "level": an attitude already wrong recovers gradually as the
  accelerometer pulls the filter back to gravity once the drift has stopped.
- It also re-runs the sensor health check (attitude INOP if the gyro reads exactly zero on
  any axis).

**QNH** in the same box (GPS builds) sets QNH from the GPS altitude and the barometric
pressure and turns Auto QNH on; it is unrelated to the gyro.

**Settings → GYRO CALIBRATE** does the same as CAGE: same procedure, same 30 s limit.

## Limitations

- **A steady slow turn is taken as bias.** The 15 °/s mean limit is the largest sensor
  offset, not a turn detector: a perfectly steady rotation below 15 °/s cannot be told
  apart from an offset. Only a turn starting or ending inside the window (half difference)
  or an uneven one (standard deviation) is rejected. Never calibrate in flight or while
  taxiing in a constant turn.
- **No on-screen progress or result.** The display does not show that a calibration is
  running, was accepted or gave up. The outcome is only written to the console log, on
  builds that have it: `CAL: x,y,z` (the accepted bias, °/s), `CAL retry: <reason>` or
  `CAL gave up: <reason>`.
- **The attitude is shown before the boot calibration is accepted.** The attitude stops
  being INOP at the end of the loading screen whether or not a window has been accepted
  yet. Until then the bias is zero, so the horizon can drift by up to the full sensor
  offset; that is why the aircraft must be kept still at power-on.
- **Boot retries forever.** If the aircraft never stays still for 5 seconds (strong
  vibration above 0.30 °/s at idle, a vehicle-mounted test bench), the boot calibration never
  completes and the bias stays at zero. Use CAGE once the aircraft is still.
- **The bias is not stored.** It is measured again at every power-on and lost at power-off.
  The sensor's own hardware offset registers are cleared at boot and no longer written.
- **Temperature drift is not tracked.** The bias is measured once. If the instrument warms
  up a lot after power-on (sun on the panel, cabin heat), the offset changes and a CAGE
  may be needed.
- **Shorter windows at very fast sensor loops.** A window is capped at 1000 samples: below
  a 5 ms sensor loop (Settings, sensor rate) it lasts less than 5 seconds and the test is
  less strict.
- **No absolute heading.** Calibration removes the drift rate, not the origin: on builds
  without a magnetometer or GPS track, the gyro heading starts at an arbitrary value at boot
  and still drifts slowly with the residual bias.
- **CAGE needs a touch display.** On non-touch builds only the boot calibration runs, unless
  the settings button is reachable.

## Not verified

The acceptance thresholds are covered by host tests (`test/host/test_attitude.c`: a still
aircraft with engine vibration, a large sensor offset, a rate beyond the offset limit, a turn
starting in the window, heavy vibration or manoeuvring, the ground with the engine running).
The behaviour described for the display (CAGE box, settings button, timing of the loading
screen) is read from the source; it has not been checked against a non-touch build on
hardware.
