/**
 * This file is part of RB.
 *
 * Copyright (C) 2026 XIAPROJECTS SRL
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as published
 * by the Free Software Foundation, version 3.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU Affero General Public License for more details.
 *
 * You should have received a copy of the GNU Affero General Public License
 * along with this program. If not, see <https://www.gnu.org/licenses/>.
 *
 * RB02_CompassService.c
 * The compass on the device. See RB02_CompassService.h. The maths is in
 * RB02_Compass.c and the chips in main/Magnetometer/; this file only wires
 * them to the bus, the attitude, the GPS, the clock and NVS.
 */
#include "RB02_CompassService.h"
#ifdef RB_ENABLE_MAG
#include "RB02_Config.h"
#include "RB02_GUIHelpers.h"
#include "RB_Mag.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#ifndef RB_HOST_SIM
#include "driver/usb_serial_jtag.h"
#endif

extern const rb_mag_bus_t RB_MagBus_ESP;
extern float AttitudePitch;
extern float AttitudeRoll;
extern float AttitudeYaw;
extern uint8_t Operative_GPS;
extern datetime_t datetime;

static rb_mag_registry_t magRegistry;
static RB02_Compass compass;
static RB02_CompassSettings settings;
static RB02_CompassCollector collector;
static float collectorBuffer[RB02_COMPASS_CAL_MAX_SAMPLES][3];
/* The attitude when each sample was stored: for the MAGCAL dump */
static float headingBuffer[RB02_COMPASS_CAL_MAX_SAMPLES]; /* gyro heading */
static float pitchBuffer[RB02_COMPASS_CAL_MAX_SAMPLES];
static float rollBuffer[RB02_COMPASS_CAL_MAX_SAMPLES];
/* Compass swing */
static bool calSwing = false;
static RB02_CompassSwingPoint swingPoints[RB02_COMPASS_SWING_POINTS];
static uint8_t swingNext = 0;
static bool swingHolding = false;
static uint16_t swingHeld = 0;
static double swingSum[5]; /* raw x y z, pitch, roll */
static double swingGyroSum = 0.0; /* gyro heading - swingGyro0 */
static float swingGyro0 = 0.0f;
static RB02_CompassSwingHold swingHold = RB02_COMPASS_SWING_HOLD_NONE;
static RB02_CompassSwingResult swingResult;
static bool swingRefused = false;

static RB02_CompassSnapshot snapshot;
static portMUX_TYPE snapshotMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t pendingCommands = 0;
static volatile uint32_t pendingFilter = 0; /* level + 1; 0: none pending */
static volatile uint32_t pendingMounting = 0; /* mounting + 1; 0: none pending */

static RB02_CompassCalState calState = RB02_COMPASS_CAL_IDLE;
static bool calGround = false; /* no GPS speed check for this calibration */
static bool calLevel = false;  /* a level calibration */
static bool calTurn = false;   /* an aircraft turn */
static bool turnRefused = false;
static float turnPitch, turnRoll; /* the attitude the turn started in */
static uint32_t calTilted = 0;
static uint8_t fitMounting = 0;
/* Level calibration, second step: rocking the unit to find which way is forward */
#define RB02_COMPASS_ROCK_DECIMATE 4 /* 5 samples a second at 20 Hz */
static bool levelRocking = false;
static uint16_t rockCount = 0;
static uint32_t rockTick = 0;
static float rockRaw[RB02_COMPASS_LEVEL_TILT_SAMPLES][3];
static float rockPitch[RB02_COMPASS_LEVEL_TILT_SAMPLES];
static float rockRoll[RB02_COMPASS_LEVEL_TILT_SAMPLES];
static float rockGyro[RB02_COMPASS_LEVEL_TILT_SAMPLES];
static RB02_CompassFitResult fitResult = RB02_COMPASS_FIT_OK;
static float fitResidual = NAN;
static RB02_CompassCal fitCal;
static bool alignRefused = false;
static RB02_CompassSelfTestState selfTestState = RB02_COMPASS_SELFTEST_NONE;
static rb_mag_self_test_t selfTest;
static uint8_t chipsAnswering = 0;
static uint8_t mpuWhoAmI = 0;

static void publish(const float raw[3], bool haveRaw);

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static bool gps_speed_over(float kmh)
{
#ifdef RB_ENABLE_GPS
    return Operative_GPS && singletonConfig()->NMEA_DATA.speed > kmh;
#else
    (void)kmh;
    return false;
#endif
}

static float gps_track(void)
{
#ifdef RB_ENABLE_GPS
    return singletonConfig()->NMEA_DATA.cog;
#else
    return 0.0f;
#endif
}

/* The collected samples on the USB console when a fit completes, for support:
 * MAGCAL,BEGIN,<ground>,<count>,<result>,<residual>,<offset x y z>,<scale x y z>,<LEVEL|TURN|3D>,<mounting found: level>
 * MAGCAL,<i>,<x>,<y>,<z>,<gyro heading>,<pitch>,<roll>   (raw uT, chip frame)
 * MAGCAL,END
 * Only with a host on the port: without one each write waits for its timeout. */
static void dump_samples(void)
{
#ifndef RB_HOST_SIM
    if (!usb_serial_jtag_is_connected())
        return;
#endif
    printf("MAGCAL,BEGIN,%d,%u,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%s\n", calGround ? 1 : 0,
           collector.count, RB02_Compass_FitName(fitResult), fitResidual, fitCal.offset[0], fitCal.offset[1],
           fitCal.offset[2], fitCal.scale[0], fitCal.scale[1], fitCal.scale[2], calLevel ? "LEVEL" : calTurn ? "TURN" : "3D",
           calLevel ? RB02_Compass_MountName(fitMounting) : "");
    for (uint16_t i = 0; i < collector.count; i++)
        printf("MAGCAL,%u,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f\n", i, collectorBuffer[i][0], collectorBuffer[i][1],
               collectorBuffer[i][2], headingBuffer[i], pitchBuffer[i], rollBuffer[i]);
    printf("MAGCAL,END\n");
}

/* The compass swing on the USB console, for support:
 * MAGSWING,<k>,<x>,<y>,<z>,<pitch>,<roll>,<gyro>   (each point taken: raw uT, chip frame; 0 N, 1 E, 2 S, 3 W)
 * MAGSWING,RESULT,<result>,<mounting>,<skew>,<centre moved uT>,<dip>,<largest error>,<deviation N E S W>,
 *   <new offset x y z> */
static void swing_finish(void)
{
    swingHolding = false;
    fitResult = RB02_Compass_Swing(&settings.cal, swingPoints, settings.dipDeg, &swingResult);
    fitMounting = swingResult.mounting;
    calState = fitResult == RB02_COMPASS_FIT_OK ? RB02_COMPASS_CAL_FIT_READY : RB02_COMPASS_CAL_FIT_REJECTED;
#ifndef RB_HOST_SIM
    if (!usb_serial_jtag_is_connected())
        return;
#endif
    for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
        if (swingPoints[k].taken)
            printf("MAGSWING,%d,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f\n", k, swingPoints[k].raw[0], swingPoints[k].raw[1],
                   swingPoints[k].raw[2], swingPoints[k].pitch, swingPoints[k].roll, swingPoints[k].gyro);
    printf("MAGSWING,RESULT,%s,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f\n",
           RB02_Compass_FitName(fitResult), RB02_Compass_MountName(swingResult.mounting), swingResult.skewDeg,
           swingResult.centreUt, swingResult.dipDeg, swingResult.errDeg, swingResult.deviation[0],
           swingResult.deviation[1], swingResult.deviation[2], swingResult.deviation[3], swingResult.cal.offset[0],
           swingResult.cal.offset[1], swingResult.cal.offset[2]);
}

/* One sample while a swing point is held: refused if tilted or turning */
static void swing_sample(const float raw[3])
{
    float gyro = -AttitudeYaw;
    if (!RB02_Compass_GroundAttitudeOk(AttitudePitch, AttitudeRoll))
        swingHold = RB02_COMPASS_SWING_HOLD_TILTED;
    else if (fabsf(RB02_Compass_DiffDeg(gyro, swingGyro0)) > RB02_COMPASS_SWING_MAX_TURN_DEG)
        swingHold = RB02_COMPASS_SWING_HOLD_MOVED;
    if (swingHold != RB02_COMPASS_SWING_HOLD_NONE)
    {
        swingHolding = false; /* MARK again */
        return;
    }
    for (int k = 0; k < 3; k++)
        swingSum[k] += raw[k];
    swingSum[3] += AttitudePitch;
    swingSum[4] += AttitudeRoll;
    swingGyroSum += RB02_Compass_DiffDeg(gyro, swingGyro0);
    if (++swingHeld < RB02_COMPASS_SWING_SAMPLES)
        return;
    RB02_CompassSwingPoint *p = &swingPoints[swingNext];
    for (int k = 0; k < 3; k++)
        p->raw[k] = (float)(swingSum[k] / swingHeld);
    p->pitch = (float)(swingSum[3] / swingHeld);
    p->roll = (float)(swingSum[4] / swingHeld);
    p->gyro = RB02_Compass_NormalizeDeg(swingGyro0 + (float)(swingGyroSum / swingHeld));
    p->taken = true;
    swingHolding = false;
    swingNext++;
    if (swingNext >= RB02_COMPASS_SWING_POINTS)
        swing_finish();
}

/* SELF TEST: every chip the registry knows is probed (ID reads only), the one in
 * use runs its self test, and all of it goes to the USB console as MAGDIAG lines:
 * MAGDIAG,PROBE,<name>,0x<addr>,<0|1>
 * MAGDIAG,REGS,<name>,<registers 0x00..0x0C in hex>
 * MAGDIAG,MPU,0x<addr>,0x<WHO_AM_I>   (0x71 MPU-9250, 0x73 MPU-9255, 0x70 MPU-6500: no magnetometer)
 * MAGDIAG,SELFTEST,<name>,<x>,<y>,<z>,<PASS|FAIL>,lo,<x>,<y>,<z>,hi,<x>,<y>,<z>,pos,<x>,<y>,<z>,neg,<x>,<y>,<z>
 *   (raw counts, chip frame)
 * Blocks the driver loop a few hundred ms: a ground test. */
static void self_test(void)
{
    chipsAnswering = 0;
    /* An MPU-9250 hides its AK8963; an MPU-6500 (on many GY-91) has none */
    static const uint8_t mpuAddr[2] = {0x68, 0x69};
    mpuWhoAmI = 0;
    for (unsigned i = 0; i < 2; i++)
    {
        uint8_t who = 0;
        if (RB_MagBus_ESP.read(RB_MagBus_ESP.ctx, mpuAddr[i], 0x75, &who, 1) == RB_MAG_OK)
        {
            printf("MAGDIAG,MPU,0x%02X,0x%02X\n", mpuAddr[i], who);
            if (mpuWhoAmI == 0)
                mpuWhoAmI = who;
        }
    }
    uint8_t n = 0;
    const rb_mag_driver_t *const *list = RB_MagRegistry_Drivers(&n);
    for (uint8_t i = 0; i < n; i++)
    {
        bool found = list[i]->probe(&RB_MagBus_ESP);
        if (found)
            chipsAnswering++;
        printf("MAGDIAG,PROBE,%s,0x%02X,%d\n", list[i]->name, list[i]->addr, found ? 1 : 0);
    }
    if (!magRegistry.online || magRegistry.driver == NULL)
    {
        selfTestState = RB02_COMPASS_SELFTEST_NO_CHIP;
        return;
    }
    const rb_mag_driver_t *d = magRegistry.driver;
    uint8_t regs[13] = {0};
    if (RB_MagBus_ESP.read(RB_MagBus_ESP.ctx, d->addr, 0x00, regs, sizeof(regs)) == RB_MAG_OK)
    {
        printf("MAGDIAG,REGS,%s", d->name);
        for (unsigned i = 0; i < sizeof(regs); i++)
            printf(",%02X", regs[i]);
        printf("\n");
    }
    if (d->self_test == NULL)
    {
        selfTestState = RB02_COMPASS_SELFTEST_UNSUPPORTED;
        return;
    }
    int r = d->self_test(&RB_MagBus_ESP, &magRegistry.st, &selfTest);
    selfTestState = r == RB_MAG_OK ? RB02_COMPASS_SELFTEST_DONE : RB02_COMPASS_SELFTEST_ERROR;
    printf("MAGDIAG,SELFTEST,%s,%d,%d,%d,%s,lo,%d,%d,%d,hi,%d,%d,%d,pos,%d,%d,%d,neg,%d,%d,%d\n", d->name,
           selfTest.counts[0], selfTest.counts[1], selfTest.counts[2],
           r != RB_MAG_OK ? "ERROR" : (selfTest.pass ? "PASS" : "FAIL"), selfTest.lo[0], selfTest.lo[1],
           selfTest.lo[2], selfTest.hi[0], selfTest.hi[1], selfTest.hi[2], selfTest.pos[0], selfTest.pos[1],
           selfTest.pos[2], selfTest.neg[0], selfTest.neg[1], selfTest.neg[2]);
    /* The biased samples never reached the compass, but the gate's mean must not
     * judge the next real sample against the time spent here */
    RB02_Compass_Invalidate(&compass);
}

static void apply_settings(void)
{
    RB02_Compass_SetCalibration(&compass, &settings.cal);
    RB02_Compass_SetMountingSkew(&compass, settings.mounting, settings.mountSkewDeg);
    compass.headingOffset = settings.headingOffset;
    RB02_Compass_SetLevel(&compass, settings.calLevel != 0, settings.dipDeg);
    compass.smoothAlpha = RB02_Compass_FilterAlpha(RB02_CompassStore_Filter(&settings));
}

void RB02_CompassService_Init(void)
{
    RB_MagRegistry_Init(&magRegistry);
    RB02_Compass_Init(&compass);
    RB02_CompassStore_Load(&settings);
    apply_settings();
    RB_MagRegistry_Probe(&magRegistry, &RB_MagBus_ESP, now_ms());
    if (magRegistry.online)
        printf("Compass: %s at 0x%02X\n", magRegistry.driver->name, magRegistry.driver->addr);
    else
        printf("Compass: no magnetometer found\n");
    /* The screens are built before the driver loop first runs: they need the boot result now */
    publish(NULL, false);
}

static void set_mounting(uint8_t mounting)
{
    settings.mounting = mounting;
    settings.mountSkewDeg = 0.0f; /* the skew belonged to the other */
    RB02_Compass_SetMountingSkew(&compass, settings.mounting, settings.mountSkewDeg);
}

static void execute_commands(void)
{
    uint32_t mounting = __atomic_exchange_n(&pendingMounting, 0, __ATOMIC_ACQ_REL);
    if (mounting != 0 && mounting <= RB02_COMPASS_MOUNTINGS &&
        (mounting - 1 != settings.mounting || settings.mountSkewDeg != 0.0f))
    {
        set_mounting((uint8_t)(mounting - 1));
        RB02_CompassStore_Save(&settings);
    }
    uint32_t filter = __atomic_exchange_n(&pendingFilter, 0, __ATOMIC_ACQ_REL);
    if (filter != 0 && filter - 1 <= RB02_COMPASS_FILTER_MAX && (uint8_t)filter != settings.filterPlus1)
    {
        settings.filterPlus1 = (uint8_t)filter;
        compass.smoothAlpha = RB02_Compass_FilterAlpha((uint8_t)(filter - 1));
        RB02_CompassStore_Save(&settings);
    }
    uint32_t cmds = __atomic_exchange_n(&pendingCommands, 0, __ATOMIC_ACQ_REL);
    if (cmds == 0)
        return;
    bool save = false;

    if (cmds & RB02_COMPASS_CMD_CAL_START_TURN)
    {
        /* The shape comes from a 3D calibration: one turn cannot give it */
        swingRefused = false;
        turnRefused = !settings.cal.valid || settings.calLevel;
        if (turnRefused || calState != RB02_COMPASS_CAL_IDLE)
            cmds &= ~(uint32_t)RB02_COMPASS_CMD_CAL_START_TURN;
    }
    if (cmds & (RB02_COMPASS_CMD_CAL_START | RB02_COMPASS_CMD_CAL_START_GROUND | RB02_COMPASS_CMD_CAL_START_LEVEL |
                RB02_COMPASS_CMD_CAL_START_TURN))
    {
        swingRefused = false;
        turnRefused = false;
        calLevel = (cmds & RB02_COMPASS_CMD_CAL_START_LEVEL) != 0;
        levelRocking = false;
        rockCount = 0;
        calTurn = !calLevel && (cmds & RB02_COMPASS_CMD_CAL_START_TURN) != 0;
        turnPitch = AttitudePitch;
        turnRoll = AttitudeRoll;
        calGround = calLevel || calTurn || (cmds & RB02_COMPASS_CMD_CAL_START_GROUND) != 0;
        calTilted = 0;
        calSwing = false;
        if (calLevel || calTurn)
            RB02_CompassCollector_StartLevel(&collector, collectorBuffer, RB02_COMPASS_CAL_MAX_SAMPLES);
        else
            RB02_CompassCollector_Start(&collector, collectorBuffer, RB02_COMPASS_CAL_MAX_SAMPLES);
        compass.collecting = true;
        calState = RB02_COMPASS_CAL_COLLECTING;
        fitResidual = NAN;
        fitCal = (RB02_CompassCal){0};
    }
    if ((cmds & RB02_COMPASS_CMD_SWING_START) && calState == RB02_COMPASS_CAL_IDLE)
    {
        /* The points are read through the calibration: a 3D one, the vertical axis included */
        swingRefused = !settings.cal.valid || settings.calLevel;
        turnRefused = false;
        if (!swingRefused)
        {
            calSwing = true;
            calLevel = false;
            calTurn = false;
            calGround = true;
            memset(swingPoints, 0, sizeof(swingPoints));
            swingNext = 0;
            swingHolding = false;
            swingHold = RB02_COMPASS_SWING_HOLD_NONE;
            calState = RB02_COMPASS_CAL_SWING;
        }
    }
    if ((cmds & RB02_COMPASS_CMD_SWING_MARK) && calState == RB02_COMPASS_CAL_SWING && !swingHolding &&
        swingNext < RB02_COMPASS_SWING_POINTS)
    {
        swingHolding = true;
        swingHeld = 0;
        memset(swingSum, 0, sizeof(swingSum));
        swingGyroSum = 0.0;
        swingGyro0 = -AttitudeYaw;
        swingHold = RB02_COMPASS_SWING_HOLD_NONE;
    }
    if ((cmds & RB02_COMPASS_CMD_CAL_ACCEPT) && calState == RB02_COMPASS_CAL_SWING && !swingHolding &&
        swingNext >= 2)
    {
        /* Finish with the points taken */
        swing_finish();
        cmds &= ~(uint32_t)RB02_COMPASS_CMD_CAL_ACCEPT;
    }
    if ((cmds & RB02_COMPASS_CMD_CAL_ACCEPT) && calState == RB02_COMPASS_CAL_FIT_READY && calSwing)
    {
        /* The mounting with its skew, and the centre the points measured. North went into the
         * skew: no heading offset is left */
        settings.mounting = swingResult.mounting;
        settings.mountSkewDeg = swingResult.skewDeg;
        settings.headingOffset = 0.0f;
        settings.cal = swingResult.cal;
        apply_settings();
        compass.haveHeading = false; /* no slow swing to the new value */
        calState = RB02_COMPASS_CAL_IDLE;
        calSwing = false;
        save = true;
        cmds &= ~(uint32_t)RB02_COMPASS_CMD_CAL_ACCEPT;
    }
    if (cmds & RB02_COMPASS_CMD_CAL_CANCEL)
    {
        calSwing = false;
        swingHolding = false;
        levelRocking = false;
        RB02_CompassCollector_Stop(&collector);
        compass.collecting = false;
        calState = RB02_COMPASS_CAL_IDLE;
    }
    if ((cmds & RB02_COMPASS_CMD_CAL_ACCEPT) && calState == RB02_COMPASS_CAL_FIT_READY)
    {
        settings.cal = fitCal;
        settings.calResidualPct = fitResidual;
        settings.calSamples = collector.count;
        settings.calDate = (uint32_t)datetime.year * 10000u + (uint32_t)datetime.month * 100u + datetime.day;
        if (datetime.year < 2000)
            settings.calDate = 0;
        settings.calLevel = calLevel ? 1 : 0;
        if (calLevel)
        {
            /* The mounting it found; forward was a guess, so the old offset means nothing */
            settings.mounting = fitMounting;
            settings.mountSkewDeg = 0.0f;
            settings.headingOffset = 0.0f;
        }
        apply_settings();
        calState = RB02_COMPASS_CAL_IDLE;
        save = true;
    }
    if (cmds & RB02_COMPASS_CMD_CAL_RESET)
    {
        settings.cal = (RB02_CompassCal){0};
        settings.calResidualPct = NAN;
        settings.calSamples = 0;
        settings.calDate = 0;
        settings.calLevel = 0;
        apply_settings();
        save = true;
    }
    if (cmds & RB02_COMPASS_CMD_MOUNT_NEXT)
    {
        set_mounting((uint8_t)((settings.mounting + 1) % RB02_COMPASS_MOUNTINGS));
        save = true;
    }
    if (cmds & (RB02_COMPASS_CMD_OFFSET_PLUS | RB02_COMPASS_CMD_OFFSET_MINUS | RB02_COMPASS_CMD_OFFSET_PLUS10 |
                RB02_COMPASS_CMD_OFFSET_MINUS10))
    {
        if (cmds & RB02_COMPASS_CMD_OFFSET_PLUS)
            settings.headingOffset += 1.0f;
        if (cmds & RB02_COMPASS_CMD_OFFSET_MINUS)
            settings.headingOffset -= 1.0f;
        if (cmds & RB02_COMPASS_CMD_OFFSET_PLUS10)
            settings.headingOffset += 10.0f;
        if (cmds & RB02_COMPASS_CMD_OFFSET_MINUS10)
            settings.headingOffset -= 10.0f;
        settings.headingOffset = RB02_Compass_DiffDeg(settings.headingOffset, 0.0f);
        compass.headingOffset = settings.headingOffset;
        save = true;
    }
    if (cmds & (RB02_COMPASS_CMD_VAR_PLUS | RB02_COMPASS_CMD_VAR_MINUS))
    {
        if (cmds & RB02_COMPASS_CMD_VAR_PLUS)
            settings.variationEast += 0.5f;
        if (cmds & RB02_COMPASS_CMD_VAR_MINUS)
            settings.variationEast -= 0.5f;
        if (settings.variationEast > 90.0f)
            settings.variationEast = 90.0f;
        if (settings.variationEast < -90.0f)
            settings.variationEast = -90.0f;
        save = true;
    }
    if (cmds & (RB02_COMPASS_CMD_DIP_PLUS | RB02_COMPASS_CMD_DIP_MINUS))
    {
        if (cmds & RB02_COMPASS_CMD_DIP_PLUS)
            settings.dipDeg += 1.0f;
        if (cmds & RB02_COMPASS_CMD_DIP_MINUS)
            settings.dipDeg -= 1.0f;
        if (settings.dipDeg > 85.0f)
            settings.dipDeg = 85.0f;
        if (settings.dipDeg < -85.0f)
            settings.dipDeg = -85.0f;
        RB02_Compass_SetLevel(&compass, settings.calLevel != 0, settings.dipDeg);
        save = true;
    }
    if (cmds & RB02_COMPASS_CMD_ALIGN_GPS)
    {
        alignRefused = !(compass.valid && gps_speed_over(RB02_COMPASS_ALIGN_MIN_SPEED_KMH) &&
                         fabsf(AttitudeRoll) < RB02_COMPASS_ALIGN_MAX_ROLL_DEG);
        if (!alignRefused)
        {
            settings.headingOffset = RB02_Compass_AlignOffset(settings.headingOffset, compass.heading,
                                                              gps_track(), settings.variationEast);
            compass.headingOffset = settings.headingOffset;
            compass.haveHeading = false; /* no slow swing to the new value */
            save = true;
        }
    }
    if (cmds & RB02_COMPASS_CMD_SELF_TEST)
        self_test();
    if (save)
        RB02_CompassStore_Save(&settings);
}

static void publish(const float raw[3], bool haveRaw)
{
    portENTER_CRITICAL(&snapshotMux);
    snapshot.chipPresent = magRegistry.online;
    snapshot.chipDetectedAtBoot = magRegistry.detectedAtBoot;
    snapshot.chipName = magRegistry.driver ? magRegistry.driver->name : NULL;
    snapshot.chipAddr = magRegistry.driver ? magRegistry.driver->addr : 0;
    snapshot.readErrors = magRegistry.readErrors;
    snapshot.lostCount = magRegistry.lostCount;
    if (haveRaw)
    {
        snapshot.haveRaw = true;
        memcpy(snapshot.raw, raw, sizeof(snapshot.raw));
        snapshot.rawNorm = sqrtf(raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2]);
    }
    snapshot.settings = settings;
    snapshot.valid = compass.valid;
    snapshot.heading = compass.heading;
    memcpy(snapshot.body, compass.body, sizeof(snapshot.body));
    snapshot.pitch = AttitudePitch;
    snapshot.roll = AttitudeRoll;
    snapshot.gateDrops = compass.gateDrops;
    snapshot.lastGate = compass.lastGate;
    snapshot.calState = calState;
    snapshot.calGround = calGround;
    snapshot.calLevel = calLevel;
    snapshot.calTurn = calTurn;
    snapshot.turnRefused = turnRefused;
    snapshot.calTilted = calTilted;
    snapshot.fitMounting = fitMounting;
    snapshot.calRocking = levelRocking;
    snapshot.rockCount = rockCount;
    snapshot.calCoverage = RB02_CompassCollector_CoveragePct(&collector);
    snapshot.calSamples = collector.count;
    snapshot.calOnGround = collector.onGround;
    snapshot.fitResult = fitResult;
    snapshot.fitResidual = fitResidual;
    snapshot.fitCal = fitCal;
    snapshot.calSwing = calSwing;
    snapshot.swingNext = swingNext;
    snapshot.swingHolding = swingHolding;
    snapshot.swingHeld = swingHeld;
    snapshot.swingHold = swingHold;
    snapshot.swingResult = swingResult;
    snapshot.swingRefused = swingRefused;
    snapshot.alignRefused = alignRefused;
    snapshot.selfTestState = selfTestState;
    snapshot.selfTest = selfTest;
    snapshot.chipsAnswering = chipsAnswering;
    snapshot.mpuWhoAmI = mpuWhoAmI;
    portEXIT_CRITICAL(&snapshotMux);
}

/* RBP-021-20: how a calibration or a swing ended, once, whoever started it. After publish(): an
 * ACCEPT sent as the answer finds the result */
static void tell_result(void)
{
    static RB02_CompassCalState told = RB02_COMPASS_CAL_IDLE;
    if (calState == told || (pendingCommands & RB02_COMPASS_CMD_CAL_CANCEL) != 0)
        return;
    told = calState;
    bool ready = calState == RB02_COMPASS_CAL_FIT_READY;
    if (!ready && calState != RB02_COMPASS_CAL_FIT_REJECTED)
        return;
#ifndef RB_HOST_SIM
    if (!usb_serial_jtag_is_connected()) /* as dump_samples() */
        return;
#endif
    char buf[96];
    snprintf(buf, sizeof(buf), "$RBDIA,%d,MAG,%s %s%s", ready ? 0 : 1,
             calSwing ? "swing" : calLevel ? "level calibration" : calTurn ? "aircraft turn" : "calibration",
             ready ? "OK; ACCEPT to keep it" : "failed: ", ready ? "" : RB02_Compass_FitName(fitResult));
    printf("%s*%02X\n", buf, nmeaChecksum(buf));
}

static void run_loop(void)
{
    execute_commands();

    float raw[3];
    int r = RB_MagRegistry_Poll(&magRegistry, &RB_MagBus_ESP, now_ms(), raw);
    if (r != RB_MAG_OK)
    {
        if (!magRegistry.online)
            RB02_Compass_Invalidate(&compass);
        publish(raw, false);
        return;
    }

    RB02_Compass_Update(&compass, raw, AttitudePitch, AttitudeRoll);

    if (calState == RB02_COMPASS_CAL_SWING && swingHolding)
    {
        if (compass.lastGate == RB02_COMPASS_GATE_OK)
            swing_sample(raw);
    }
    else if (calState == RB02_COMPASS_CAL_COLLECTING && calLevel && levelRocking)
    {
        /* Level calibration, second step: tilted samples, a few a second */
        float tilt = fmaxf(fabsf(AttitudePitch), fabsf(AttitudeRoll));
        if (compass.lastGate == RB02_COMPASS_GATE_OK && (++rockTick % RB02_COMPASS_ROCK_DECIMATE) == 0 &&
            tilt >= RB02_COMPASS_LEVEL_TILT_MIN_DEG && tilt < RB02_COMPASS_LEVEL_TILT_MAX_DEG &&
            rockCount < RB02_COMPASS_LEVEL_TILT_SAMPLES)
        {
            memcpy(rockRaw[rockCount], raw, sizeof(rockRaw[0]));
            rockPitch[rockCount] = AttitudePitch;
            rockRoll[rockCount] = AttitudeRoll;
            rockGyro[rockCount] = -AttitudeYaw;
            rockCount++;
        }
        if (rockCount >= RB02_COMPASS_LEVEL_TILT_SAMPLES)
        {
            levelRocking = false;
            compass.collecting = false;
            uint8_t forward = fitMounting;
            float spread;
            fitResult = RB02_Compass_LevelForward(&fitCal, fitMounting, (const float(*)[3])rockRaw, rockPitch,
                                                  rockRoll, rockGyro, rockCount, tanf(settings.dipDeg * 0.0174533f),
                                                  &forward, &spread);
            fitMounting = forward;
            calState = fitResult == RB02_COMPASS_FIT_OK ? RB02_COMPASS_CAL_FIT_READY : RB02_COMPASS_CAL_FIT_REJECTED;
            printf("MAGCAL,ROCK,%s,%.1f,%s\n", RB02_Compass_FitName(fitResult), spread,
                   RB02_Compass_MountName(fitMounting));
            for (uint16_t i = 0; i < rockCount; i++)
                printf("MAGCAL,ROCK,%u,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f\n", i, rockRaw[i][0], rockRaw[i][1], rockRaw[i][2],
                       rockPitch[i], rockRoll[i], rockGyro[i]);
            printf("MAGCAL,END\n");
        }
    }
    else if (calState == RB02_COMPASS_CAL_COLLECTING)
    {
        /* Only samples the gate let through: a spike is not part of the field */
        if (compass.lastGate == RB02_COMPASS_GATE_OK)
        {
            bool stored = false;
            if (calTurn)
            {
                /* Any attitude the aircraft stands in, but the same all the way round */
                if (!RB02_Compass_GroundAttitudeOk(AttitudePitch, AttitudeRoll) ||
                    fabsf(AttitudePitch - turnPitch) > RB02_COMPASS_TURN_ATTITUDE_TOL_DEG ||
                    fabsf(AttitudeRoll - turnRoll) > RB02_COMPASS_TURN_ATTITUDE_TOL_DEG)
                    calTilted++;
                else
                    stored = RB02_CompassCollector_Add(&collector, raw, -AttitudeYaw, AttitudeRoll, true);
            }
            else if (!calLevel)
                stored = RB02_CompassCollector_Add(&collector, raw, -AttitudeYaw, AttitudeRoll,
                                                   calGround || gps_speed_over(RB02_COMPASS_CAL_MIN_SPEED_KMH));
            else if (fabsf(AttitudeRoll) >= RB02_COMPASS_LEVEL_MAX_TILT_DEG ||
                     fabsf(AttitudePitch) >= RB02_COMPASS_LEVEL_MAX_TILT_DEG)
                calTilted++;
            else
                stored = RB02_CompassCollector_Add(&collector, raw, -AttitudeYaw, AttitudeRoll, true);
            if (stored)
            {
                headingBuffer[collector.count - 1] = -AttitudeYaw;
                pitchBuffer[collector.count - 1] = AttitudePitch;
                rollBuffer[collector.count - 1] = AttitudeRoll;
            }
        }
        if (RB02_CompassCollector_Ready(&collector) || collector.count >= collector.capacity)
        {
            RB02_CompassCollector_Stop(&collector);
            compass.collecting = false;
            if (calLevel)
                fitResult = RB02_CompassCollector_FitLevel(&collector, headingBuffer, &fitCal, &fitMounting,
                                                           &fitResidual);
            else if (calTurn)
                fitResult = RB02_CompassCollector_FitTurn(&collector, &settings.cal, headingBuffer, settings.dipDeg,
                                                          settings.mounting >= RB02_COMPASS_ROTATIONS, &fitCal,
                                                          &fitResidual);
            else
                fitResult = RB02_CompassCollector_Fit(&collector, &fitCal, &fitResidual);
            calState = fitResult == RB02_COMPASS_FIT_OK ? RB02_COMPASS_CAL_FIT_READY : RB02_COMPASS_CAL_FIT_REJECTED;
            dump_samples();
            if (calLevel && fitResult == RB02_COMPASS_FIT_OK)
            {
                /* The turn is good: now the rocking, to find forward */
                calState = RB02_COMPASS_CAL_COLLECTING;
                compass.collecting = true;
                levelRocking = true;
                rockCount = 0;
                rockTick = 0;
            }
        }
    }
    publish(raw, true);
}

void RB02_CompassService_Loop(void)
{
    run_loop();
    tell_result();
}

void RB02_CompassService_Snapshot(RB02_CompassSnapshot *out)
{
    portENTER_CRITICAL(&snapshotMux);
    *out = snapshot;
    portEXIT_CRITICAL(&snapshotMux);
}

bool RB02_CompassService_Field(float fieldUt[3], float *heading)
{
    portENTER_CRITICAL(&snapshotMux);
    bool valid = snapshot.chipPresent && snapshot.settings.cal.valid && snapshot.valid;
    if (valid)
    {
        for (int k = 0; k < 3; k++)
            fieldUt[k] = snapshot.body[k] * RB02_COMPASS_NOMINAL_FIELD_UT;
        *heading = snapshot.heading;
    }
    portEXIT_CRITICAL(&snapshotMux);
    return valid;
}

void RB02_CompassService_Command(RB02_CompassCommand cmd)
{
    __atomic_or_fetch(&pendingCommands, (uint32_t)cmd, __ATOMIC_ACQ_REL);
}

void RB02_CompassService_SetFilter(uint8_t level)
{
    __atomic_store_n(&pendingFilter, (uint32_t)level + 1u, __ATOMIC_RELEASE);
}

void RB02_CompassService_SetMounting(uint8_t mounting)
{
    __atomic_store_n(&pendingMounting, (uint32_t)mounting + 1u, __ATOMIC_RELEASE);
}
#endif
