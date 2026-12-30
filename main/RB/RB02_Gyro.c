/**
 * This file is part of RB.
 *
 * Copyright (C) 2024 XIAPROJECTS SRL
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

 * This source is part of the project RB:
 * 01 -> Display with Synthetic vision, Autopilot and ADSB
 * 02 -> Display with SixPack
 * 03 -> Display with Autopilot, ADSB, Radio, Flight Computer
 * 04 -> Display with EMS: Engine monitoring system
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
*/
#include "RB02_Gyro.h"
#ifdef RB_ENABLE_TRK

#include "RB02_GUIHelpers.h"
#include "RB02_HeadingSource.h"
#include "RB02_AttitudeSnapshot.h"
#include "RB02_CompassStore.h"
#ifdef RB_ENABLE_MAG
#include "RB02_CompassService.h"
#endif
#ifdef RB_ENABLE_REMOTE_MAG
#include "RB09_Slave.h"
#include "esp_timer.h"
#endif
#include <stdio.h>
// Gyro
#include "RoundGyro.c"
#include "images/Bearing_0.c"
#include "images/Bearing_3.c"
#include "images/Bearing_6.c"
#include "images/Bearing_9.c"
#include "images/Bearing_12.c"
#include "images/Bearing_15.c"
#include "images/Bearing_18.c"
#include "images/Bearing_21.c"
#include "images/Bearing_24.c"
#include "images/Bearing_27.c"
#include "images/Bearing_30.c"
#include "images/Bearing_33.c"

lv_obj_t *RB02_Gyro_CreateScreen(lv_obj_t *parent)
{
    RB02_GUIHelpers_CreateBase(parent, &RoundGyro);

    singletonConfig()->ui.Gyro.Numbers[0] = RB02_GUIHelpers_CreateBase(parent, &Bearing_0);
    singletonConfig()->ui.Gyro.Numbers[1] = RB02_GUIHelpers_CreateBase(parent, &Bearing_3);
    singletonConfig()->ui.Gyro.Numbers[2] = RB02_GUIHelpers_CreateBase(parent, &Bearing_6);
    singletonConfig()->ui.Gyro.Numbers[3] = RB02_GUIHelpers_CreateBase(parent, &Bearing_9);
    singletonConfig()->ui.Gyro.Numbers[4] = RB02_GUIHelpers_CreateBase(parent, &Bearing_12);
    singletonConfig()->ui.Gyro.Numbers[5] = RB02_GUIHelpers_CreateBase(parent, &Bearing_15);
    singletonConfig()->ui.Gyro.Numbers[6] = RB02_GUIHelpers_CreateBase(parent, &Bearing_18);
    singletonConfig()->ui.Gyro.Numbers[7] = RB02_GUIHelpers_CreateBase(parent, &Bearing_21);
    singletonConfig()->ui.Gyro.Numbers[8] = RB02_GUIHelpers_CreateBase(parent, &Bearing_24);
    singletonConfig()->ui.Gyro.Numbers[9] = RB02_GUIHelpers_CreateBase(parent, &Bearing_27);
    singletonConfig()->ui.Gyro.Numbers[10] = RB02_GUIHelpers_CreateBase(parent, &Bearing_30);
    singletonConfig()->ui.Gyro.Numbers[11] = RB02_GUIHelpers_CreateBase(parent, &Bearing_33);

    // 1.1.1 Branding RB-02 on every screen
    if (true)
    {
        lv_obj_t *label = lv_label_create(parent);
        lv_obj_set_size(label, 96, 40);
        lv_obj_align(label, LV_ALIGN_CENTER, 0, -200);
        lv_obj_set_style_text_font(label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_color(label, lv_color_white(), 0);
        lv_label_set_text(label, RB_PRODUCT_TITLE);
    }

    if (true)
    {
        lv_obj_t *label = lv_label_create(parent);
        lv_obj_set_size(label, 300, 40);
        lv_obj_align(label, LV_ALIGN_CENTER, 0, -25);
        lv_obj_set_style_text_font(label, &lv_font_montserrat_16, 0);
        lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
#ifdef RB_ENABLE_GPS
        lv_label_set_text(label, "GPS TRACK");
#else
        lv_label_set_text(label, "GYRO");
#endif
        lv_obj_set_style_text_color(label, lv_color_white(), 0);
        singletonConfig()->ui.Gyro.Screen_Track_TrackSource = label;
    }

    // The pilot's last choice of MAG / GPS TRACK / GYRO. The drivers were probed before the screens are built.
    {
        bool magBuilt = false;
        bool magAtBoot = false;
#ifdef RB_ENABLE_MAG
        RB02_CompassSnapshot compass;
        RB02_CompassService_Snapshot(&compass);
        magBuilt = true;
        // MAG by default only if it can show a heading: a NONTOUCH build without the knob cannot
        // change the source nor reach Settings to calibrate
        magAtBoot = compass.chipDetectedAtBoot && compass.settings.cal.valid;
#endif
#ifdef RB_ENABLE_REMOTE_MAG
        // MAG from the master's $RBATT. It is not there yet at boot: RB02_HeadingSource_Update()
        // moves to MAG when it arrives, unless the pilot has chosen
        magBuilt = true;
#endif
        RB02_HeadingSource_Init(&singletonConfig()->ui.Gyro.headingSource, magBuilt,
                                RB02_CompassStore_LoadHeadingSource(), magAtBoot);
#ifndef RB_ENABLE_GPS
        RB02_HeadingSource_WithoutGps(&singletonConfig()->ui.Gyro.headingSource);
#endif
        singletonConfig()->ui.Gyro.headingSource.gyroCorrection = singletonConfig()->ui.Gyro.AttitudeYawCorrection;
    }

    if (true)
    {
        lv_obj_t *label = lv_label_create(parent);
        lv_obj_set_size(label, 128, 48);
        lv_obj_align(label, LV_ALIGN_CENTER, 8, -8); // Displacement to center the "°"
        lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_style_text_font(label, &lv_font_montserrat_48, 0);
        lv_obj_set_style_text_color(label, lv_color_white(), 0);
        lv_obj_set_style_bg_color(label, lv_color_black(), 0);
        lv_obj_set_style_radius(label, LV_RADIUS_CIRCLE, 0);
        char buf[4];
        snprintf(buf, sizeof(buf), "%d°", 0);
        lv_label_set_text(label, buf);

        singletonConfig()->ui.Gyro.Screen_Track_TrackText = label;
    }

    return NULL;
}

void RB02_Gyro_MoveNumber(lv_obj_t *item, int16_t degree, uint8_t distance)
{
  int16_t sin = lv_trigo_sin(degree - 90) / 327;
  int16_t cos = lv_trigo_cos(degree - 90) / 327;

  int16_t x = (cos * distance) / 100;
  int16_t y = (sin * distance) / 100;

  lv_obj_align(item, LV_ALIGN_CENTER, x, y);
  lv_img_set_angle(item, degree * 10.0);
}

extern uint8_t Operative_GPS;
extern uint8_t Operative_Attitude;

static void RB02_Gyro_Inputs(RB02_HeadingInputs *in)
{
    *in = (RB02_HeadingInputs){0};
#ifdef RB_ENABLE_MAG
    RB02_CompassSnapshot compass;
    RB02_CompassService_Snapshot(&compass);
    in->magChipPresent = compass.chipPresent;
    in->magCalibrated = compass.settings.cal.valid;
    in->magValid = compass.valid;
    in->magHeading = compass.heading;
#endif
#ifdef RB_ENABLE_REMOTE_MAG
    in->magRemoteBuilt = true;
    in->magRemoteValid = RB09_Remote_CompassHeading(&singletonConfig()->remoteCompass, esp_timer_get_time(),
                                                    &in->magRemoteHeading);
#endif
#ifdef RB_ENABLE_GPS
    in->gpsValid = Operative_GPS != 0;
    in->gpsSpeedKmh = singletonConfig()->NMEA_DATA.speed;
    in->gpsTrack = singletonConfig()->NMEA_DATA.cog;
#endif
    RB02_AttitudeSnapshot att;
    RB02_Attitude_Get(&att);
    in->gyroYaw = -att.yaw;
    in->gyroValid = Operative_Attitude != 0;
}

bool RB02_Gyro_Tick(RB02_Gyro *gyroStatus)
{
    static int16_t lastCOG = -2; // -1: showing "---"
    static const char *lastLabel = NULL;
    RB02_HeadingInputs in;
    RB02_Gyro_Inputs(&in);
    RB02_HeadingDisplay d = RB02_HeadingSource_Update(&gyroStatus->headingSource, &in);
    // The radar reads the gyro correction from here
    gyroStatus->AttitudeYawCorrection = gyroStatus->headingSource.gyroCorrection;

    if (d.label != lastLabel)
    {
        lastLabel = d.label;
        lv_label_set_text(gyroStatus->Screen_Track_TrackSource, d.label);
    }
    if (!d.valid)
    {
        // No heading from the chosen source: "---", and the card stays where it is
        if (lastCOG != -1)
        {
            lastCOG = -1;
            lv_label_set_text(gyroStatus->Screen_Track_TrackText, "---");
        }
        return RB02_HeadingSource_Inop(d.reason);
    }
    int16_t COG = d.heading;
    if (COG != lastCOG)
    {
        lastCOG = COG;
        for (uint8_t n = 0; n < 12; n++)
        {
            RB02_Gyro_MoveNumber(gyroStatus->Numbers[n], -COG + (360 / 12) * n, 180);
        }

        char buf[15];
        snprintf(buf, sizeof(buf), "%d°", COG);
        lv_label_set_text(gyroStatus->Screen_Track_TrackText, buf);
    }
    return false;
}

void RB02_Gyro_Touch_Center(RB02_Gyro *gyroStatus)
{
    RB02_HeadingInputs in;
    RB02_Gyro_Inputs(&in);
    // Records what is on the card now, so GYRO continues from it
    RB02_HeadingSource_Update(&gyroStatus->headingSource, &in);
    RB02_HeadingSourceMode mode = RB02_HeadingSource_Cycle(&gyroStatus->headingSource, &in);
    gyroStatus->AttitudeYawCorrection = gyroStatus->headingSource.gyroCorrection;
    RB02_CompassStore_SaveHeadingSource((uint8_t)mode);
}

bool RB02_Gyro_SetSource(RB02_Gyro *gyroStatus, RB02_HeadingSourceMode mode)
{
    RB02_HeadingSource *source = &gyroStatus->headingSource;
    RB02_HeadingInputs in;
    RB02_Gyro_Inputs(&in);
    // As the tap: records what is on the card now, so GYRO continues from it
    RB02_HeadingSource_Update(source, &in);
    if (!RB02_HeadingSource_Set(source, &in, mode))
        return false;
    gyroStatus->AttitudeYawCorrection = source->gyroCorrection;
    // Not the mode in use: the move to MAG by itself is not stored
    if (RB02_CompassStore_LoadHeadingSource() != (uint8_t)mode)
        RB02_CompassStore_SaveHeadingSource((uint8_t)mode);
    return true;
}

void RB02_Gyro_Touch_N(RB02_Gyro *gyroStatus)
{
    if (RB02_HeadingSource_Nudge(&gyroStatus->headingSource, RB02_HDG_GYR_STEP))
        gyroStatus->AttitudeYawCorrection = gyroStatus->headingSource.gyroCorrection;
}

void RB02_Gyro_Touch_S(RB02_Gyro *gyroStatus)
{
    if (RB02_HeadingSource_Nudge(&gyroStatus->headingSource, -RB02_HDG_GYR_STEP))
        gyroStatus->AttitudeYawCorrection = gyroStatus->headingSource.gyroCorrection;
}

#endif