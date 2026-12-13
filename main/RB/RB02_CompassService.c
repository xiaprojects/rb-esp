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
#include "RB_Mag.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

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

static RB02_CompassSnapshot snapshot;
static portMUX_TYPE snapshotMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t pendingCommands = 0;

static RB02_CompassCalState calState = RB02_COMPASS_CAL_IDLE;
static RB02_CompassFitResult fitResult = RB02_COMPASS_FIT_OK;
static float fitResidual = NAN;
static RB02_CompassCal fitCal;
static bool alignRefused = false;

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

static void apply_settings(void)
{
    RB02_Compass_SetCalibration(&compass, &settings.cal);
    RB02_Compass_SetMounting(&compass, settings.mounting);
    compass.headingOffset = settings.headingOffset;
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

static void execute_commands(void)
{
    uint32_t cmds = __atomic_exchange_n(&pendingCommands, 0, __ATOMIC_ACQ_REL);
    if (cmds == 0)
        return;
    bool save = false;

    if (cmds & RB02_COMPASS_CMD_CAL_START)
    {
        RB02_CompassCollector_Start(&collector, collectorBuffer, RB02_COMPASS_CAL_MAX_SAMPLES);
        compass.collecting = true;
        calState = RB02_COMPASS_CAL_COLLECTING;
        fitResidual = NAN;
    }
    if (cmds & RB02_COMPASS_CMD_CAL_CANCEL)
    {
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
        RB02_Compass_SetCalibration(&compass, &settings.cal);
        calState = RB02_COMPASS_CAL_IDLE;
        save = true;
    }
    if (cmds & RB02_COMPASS_CMD_CAL_RESET)
    {
        settings.cal = (RB02_CompassCal){0};
        settings.calResidualPct = NAN;
        settings.calSamples = 0;
        settings.calDate = 0;
        RB02_Compass_SetCalibration(&compass, &settings.cal);
        save = true;
    }
    if (cmds & RB02_COMPASS_CMD_MOUNT_NEXT)
    {
        settings.mounting = (uint8_t)((settings.mounting + 1) % RB02_COMPASS_MOUNTINGS);
        RB02_Compass_SetMounting(&compass, settings.mounting);
        save = true;
    }
    if (cmds & (RB02_COMPASS_CMD_OFFSET_PLUS | RB02_COMPASS_CMD_OFFSET_MINUS))
    {
        if (cmds & RB02_COMPASS_CMD_OFFSET_PLUS)
            settings.headingOffset += 1.0f;
        if (cmds & RB02_COMPASS_CMD_OFFSET_MINUS)
            settings.headingOffset -= 1.0f;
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
    snapshot.pitch = AttitudePitch;
    snapshot.roll = AttitudeRoll;
    snapshot.gateDrops = compass.gateDrops;
    snapshot.lastGate = compass.lastGate;
    snapshot.calState = calState;
    snapshot.calCoverage = RB02_CompassCollector_CoveragePct(&collector);
    snapshot.calSamples = collector.count;
    snapshot.calOnGround = collector.onGround;
    snapshot.fitResult = fitResult;
    snapshot.fitResidual = fitResidual;
    snapshot.fitCal = fitCal;
    snapshot.alignRefused = alignRefused;
    portEXIT_CRITICAL(&snapshotMux);
}

void RB02_CompassService_Loop(void)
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

    if (calState == RB02_COMPASS_CAL_COLLECTING)
    {
        /* Only samples the gate let through: a spike is not part of the field */
        if (compass.lastGate == RB02_COMPASS_GATE_OK)
            RB02_CompassCollector_Add(&collector, raw, -AttitudeYaw, AttitudeRoll,
                                      gps_speed_over(RB02_COMPASS_CAL_MIN_SPEED_KMH));
        if (RB02_CompassCollector_Ready(&collector) || collector.count >= collector.capacity)
        {
            RB02_CompassCollector_Stop(&collector);
            compass.collecting = false;
            fitResult = RB02_CompassCollector_Fit(&collector, &fitCal, &fitResidual);
            calState = fitResult == RB02_COMPASS_FIT_OK ? RB02_COMPASS_CAL_FIT_READY : RB02_COMPASS_CAL_FIT_REJECTED;
        }
    }
    publish(raw, true);
}

void RB02_CompassService_Snapshot(RB02_CompassSnapshot *out)
{
    portENTER_CRITICAL(&snapshotMux);
    *out = snapshot;
    portEXIT_CRITICAL(&snapshotMux);
}

void RB02_CompassService_Command(RB02_CompassCommand cmd)
{
    __atomic_or_fetch(&pendingCommands, (uint32_t)cmd, __ATOMIC_ACQ_REL);
}
#endif
