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
 * RB02_CompassSetup.c
 * Settings -> Compass (RB_ENABLE_MAG): diagnostics and the calibration,
 * alignment, mounting and offset buttons. The buttons send commands to the
 * compass service; the labels show its snapshot, refreshed a few times a
 * second while the settings page is open. The procedure is in
 * docs/compass-calibration.md.
 */
#include "RB02_CompassSetup.h"
#ifdef RB_ENABLE_MAG
#include "RB02_CompassService.h"
#include <math.h>
#include <stdio.h>

#define RB02_COMPASS_SETUP_REFRESH_US 300000

static lv_obj_t *labelChip;
static lv_obj_t *labelRaw;
static lv_obj_t *labelCalOffset;
static lv_obj_t *labelCalScale;
static lv_obj_t *labelCalInfo;
static lv_obj_t *labelHeading;
static lv_obj_t *labelGate;
static lv_obj_t *labelCalStatus;
static lv_obj_t *labelCalButton;
static lv_obj_t *buttonAccept;
static lv_obj_t *buttonGround;
static lv_obj_t *buttonTurn;
static lv_obj_t *labelMounting;
static lv_obj_t *labelOffset;
static lv_obj_t *labelVariation;
static lv_obj_t *labelFilter;
static lv_obj_t *labelSelfTest;
static lv_obj_t *buttonLevel;
static lv_obj_t *labelDip;
static lv_obj_t *buttonSwing;
static lv_obj_t *buttonMark;
static lv_obj_t *labelMark;
static lv_obj_t *labelAccept;
/* Rarely needed: hidden until ADVANCED */
#define RB02_COMPASS_SETUP_ADVANCED_MAX 16
static lv_obj_t *advanced[RB02_COMPASS_SETUP_ADVANCED_MAX];
static int advancedCount = 0;
static bool advancedShown = false;
static lv_obj_t *labelAdvanced;
/* The settings below the compass are laid out where the hidden group starts: ADVANCED
 * moves them down by its height, so a closed group leaves no gap on the page */
static lv_obj_t *advancedParent;
static uint32_t advancedLastChild;
static int advancedHeight;
static const char *const swingPointName[RB02_COMPASS_SWING_POINTS] = {"NORTH", "EAST", "SOUTH", "WEST"};
static int64_t lastRefresh = 0;

static void command_clicked(lv_event_t *e)
{
    RB02_CompassService_Command((RB02_CompassCommand)(uintptr_t)lv_event_get_user_data(e));
}

static void calibrate_clicked(lv_event_t *e)
{
    (void)e;
    RB02_CompassSnapshot s;
    RB02_CompassService_Snapshot(&s);
    /* One button: start, or cancel/reject whatever is in progress */
    if (s.calState == RB02_COMPASS_CAL_IDLE)
        RB02_CompassService_Command(RB02_COMPASS_CMD_CAL_START);
    else
        RB02_CompassService_Command(RB02_COMPASS_CMD_CAL_CANCEL);
}

static lv_obj_t *advanced_add(lv_obj_t *obj)
{
    if (advancedCount < RB02_COMPASS_SETUP_ADVANCED_MAX)
        advanced[advancedCount++] = obj;
    lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
    return obj;
}

static void advanced_clicked(lv_event_t *e)
{
    (void)e;
    advancedShown = !advancedShown;
    for (int i = 0; i < advancedCount; i++)
    {
        if (advancedShown)
            lv_obj_clear_flag(advanced[i], LV_OBJ_FLAG_HIDDEN);
        else
            lv_obj_add_flag(advanced[i], LV_OBJ_FLAG_HIDDEN);
    }
    uint32_t children = lv_obj_get_child_cnt(advancedParent);
    for (uint32_t i = advancedLastChild + 1; i < children; i++)
    {
        lv_obj_t *child = lv_obj_get_child(advancedParent, i);
        lv_obj_set_y(child, lv_obj_get_y_aligned(child) + (advancedShown ? advancedHeight : -advancedHeight));
    }
    lv_label_set_text(labelAdvanced, advancedShown ? "HIDE ADVANCED" : "ADVANCED");
    lastRefresh = 0; /* LEVEL CALIBRATION follows the calibration state at once */
    RB02_CompassSetup_Tick();
}

static void filter_changed(lv_event_t *e)
{
    uint8_t level = (uint8_t)lv_slider_get_value(lv_event_get_target(e));
    RB02_CompassService_SetFilter(level);
    char buf[32];
    snprintf(buf, sizeof(buf), "Compass filtering: %u", level);
    lv_label_set_text(labelFilter, buf);
}

static lv_obj_t *info_label(lv_obj_t *parent, int *lineY)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_obj_set_size(label, 320, 20);
    lv_obj_align(label, LV_ALIGN_CENTER, 0, *lineY);
    lv_obj_set_style_text_align(label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(label, lv_color_white(), 0);
    lv_label_set_text(label, "");
    *lineY += 24;
    return label;
}

static lv_obj_t *button(lv_obj_t *parent, int x, int lineY, const char *text, lv_event_cb_t cb, uintptr_t cmd,
                        lv_obj_t **labelOut)
{
    lv_obj_t *btn = lv_btn_create(parent);
    lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, (void *)cmd);
    lv_obj_align(btn, LV_ALIGN_CENTER, x, lineY);
    lv_obj_t *label = lv_label_create(btn);
    lv_label_set_text(label, text);
    lv_obj_center(label);
    if (labelOut)
        *labelOut = label;
    return btn;
}

void RB02_CompassSetup_Create(lv_obj_t *parent, int *lineY)
{
    lv_obj_t *title = info_label(parent, lineY);
    lv_label_set_text(title, "COMPASS");
    *lineY += 8;

    labelChip = info_label(parent, lineY);
    labelRaw = info_label(parent, lineY);
    labelCalOffset = info_label(parent, lineY);
    labelCalScale = info_label(parent, lineY);
    labelCalInfo = info_label(parent, lineY);
    labelHeading = info_label(parent, lineY);
    labelGate = info_label(parent, lineY);
    labelCalStatus = info_label(parent, lineY);
    *lineY += 20;

    button(parent, 0, *lineY, "CALIBRATE", calibrate_clicked, 0, &labelCalButton);
    *lineY += 60;
    /* Without GPS (bench, no GPS fitted): turn the unit by hand. Hidden while a calibration runs */
    buttonGround = button(parent, 0, *lineY, "CALIBRATE ON GROUND", command_clicked,
                          RB02_COMPASS_CMD_CAL_START_GROUND, NULL);
    *lineY += 60;
    /* Installed: the aircraft turned once on its wheels, nosewheel or tailwheel. Needs the 3D one above */
    buttonTurn = button(parent, 0, *lineY, "AIRCRAFT TURN", command_clicked, RB02_COMPASS_CMD_CAL_START_TURN, NULL);
    *lineY += 60;
    /* After a calibration: the mounting and the offset from pointing N, E, S, W */
    buttonSwing = button(parent, 0, *lineY, "COMPASS SWING", command_clicked, RB02_COMPASS_CMD_SWING_START, NULL);
    *lineY += 60;
    buttonMark = button(parent, 0, *lineY, "MARK NORTH", command_clicked, RB02_COMPASS_CMD_SWING_MARK, &labelMark);
    lv_obj_add_flag(buttonMark, LV_OBJ_FLAG_HIDDEN);
    *lineY += 60;
    buttonAccept = button(parent, 0, *lineY, "ACCEPT CALIBRATION", command_clicked, RB02_COMPASS_CMD_CAL_ACCEPT,
                          &labelAccept);
    lv_obj_add_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
    *lineY += 60;
    button(parent, 0, *lineY, "RESET CALIBRATION", command_clicked, RB02_COMPASS_CMD_CAL_RESET, NULL);
    *lineY += 60;

    labelVariation = info_label(parent, lineY);
    *lineY += 16;
    button(parent, -60, *lineY, "-0.5", command_clicked, RB02_COMPASS_CMD_VAR_MINUS, NULL);
    button(parent, 60, *lineY, "+0.5", command_clicked, RB02_COMPASS_CMD_VAR_PLUS, NULL);
    *lineY += 60;

    /* As Acc filtering: 0 none, N a heavier low pass on the heading */
    {
        RB02_CompassSnapshot s;
        RB02_CompassService_Snapshot(&s);
        uint8_t level = RB02_CompassStore_Filter(&s.settings);
        labelFilter = info_label(parent, lineY);
        char buf[32];
        snprintf(buf, sizeof(buf), "Compass filtering: %u", level);
        lv_label_set_text(labelFilter, buf);
        *lineY += 6;
        lv_obj_t *slider = lv_slider_create(parent);
        lv_obj_add_flag(slider, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_size(slider, 300, 35);
        lv_obj_set_style_radius(slider, 3, LV_PART_KNOB);
        lv_obj_set_style_bg_opa(slider, LV_OPA_TRANSP, LV_PART_KNOB);
        lv_obj_set_style_bg_color(slider, lv_color_hex(0xAAAAAA), LV_PART_KNOB);
        lv_obj_set_style_bg_color(slider, lv_color_hex(0xFFFFFF), LV_PART_INDICATOR);
        lv_obj_set_style_outline_width(slider, 2, LV_PART_INDICATOR);
        lv_obj_set_style_outline_color(slider, lv_color_hex(0xD3D3D3), LV_PART_INDICATOR);
        lv_slider_set_range(slider, 0, RB02_COMPASS_FILTER_MAX);
        lv_slider_set_value(slider, level, LV_ANIM_OFF);
        lv_obj_add_event_cb(slider, filter_changed, LV_EVENT_VALUE_CHANGED, NULL);
        lv_obj_align(slider, LV_ALIGN_CENTER, 0, *lineY);
        *lineY += 60;
    }

    /* Rarely needed: the swing finds the mounting, the dip and the offset these set by hand */
    advancedCount = 0;
    advancedShown = false;
    advancedParent = parent;
    button(parent, 0, *lineY, "ADVANCED", advanced_clicked, 0, &labelAdvanced);
    *lineY += 60;
    int advancedTop = *lineY;
    /* One turn held level: as RB-01, finds the mounting, needs no working vertical axis */
    buttonLevel = advanced_add(button(parent, 0, *lineY, "LEVEL CALIBRATION", command_clicked,
                                      RB02_COMPASS_CMD_CAL_START_LEVEL, NULL));
    *lineY += 60;
    advanced_add(button(parent, 0, *lineY, "ALIGN TO GPS", command_clicked, RB02_COMPASS_CMD_ALIGN_GPS, NULL));
    *lineY += 60;
    advanced_add(button(parent, 0, *lineY, "SELF TEST", command_clicked, RB02_COMPASS_CMD_SELF_TEST, NULL));
    *lineY += 44;
    labelSelfTest = advanced_add(info_label(parent, lineY));
    *lineY += 16;
    advanced_add(button(parent, 0, *lineY, "MOUNTING", command_clicked, RB02_COMPASS_CMD_MOUNT_NEXT, &labelMounting));
    *lineY += 60;

    labelOffset = advanced_add(info_label(parent, lineY));
    *lineY += 16;
    advanced_add(button(parent, -120, *lineY, "-10", command_clicked, RB02_COMPASS_CMD_OFFSET_MINUS10, NULL));
    advanced_add(button(parent, -40, *lineY, "-1", command_clicked, RB02_COMPASS_CMD_OFFSET_MINUS, NULL));
    advanced_add(button(parent, 40, *lineY, "+1", command_clicked, RB02_COMPASS_CMD_OFFSET_PLUS, NULL));
    advanced_add(button(parent, 120, *lineY, "+10", command_clicked, RB02_COMPASS_CMD_OFFSET_PLUS10, NULL));
    *lineY += 60;

    labelDip = advanced_add(info_label(parent, lineY));
    *lineY += 16;
    advanced_add(button(parent, -60, *lineY, "-1", command_clicked, RB02_COMPASS_CMD_DIP_MINUS, NULL));
    advanced_add(button(parent, 60, *lineY, "+1", command_clicked, RB02_COMPASS_CMD_DIP_PLUS, NULL));
    *lineY += 60;
    advancedHeight = *lineY - advancedTop;
    advancedLastChild = lv_obj_get_child_cnt(parent) - 1;
    *lineY = advancedTop;

    lastRefresh = 0;
    RB02_CompassSetup_Tick();
}

void RB02_CompassSetup_Tick(void)
{
    if (labelChip == NULL)
        return;
    int64_t now = esp_timer_get_time();
    if (lastRefresh != 0 && now - lastRefresh < RB02_COMPASS_SETUP_REFRESH_US)
        return;
    lastRefresh = now;

    RB02_CompassSnapshot s;
    RB02_CompassService_Snapshot(&s);
    char buf[64];
    static char markText[24];

    if (s.chipName == NULL)
        snprintf(buf, sizeof(buf), "Chip: NO CHIP");
    else
        snprintf(buf, sizeof(buf), "Chip: %s @0x%02X %s err %lu", s.chipName, s.chipAddr,
                 s.chipPresent ? "" : "LOST", (unsigned long)s.readErrors);
    lv_label_set_text(labelChip, buf);

    if (s.haveRaw)
        snprintf(buf, sizeof(buf), "Raw uT %.1f %.1f %.1f |B| %.1f", s.raw[0], s.raw[1], s.raw[2], s.rawNorm);
    else
        snprintf(buf, sizeof(buf), "Raw uT ---");
    lv_label_set_text(labelRaw, buf);

    const RB02_CompassSettings *st = &s.settings;
    /* A swing's result: the deviation at each point, the dip it measured */
    if (s.calSwing && (s.calState == RB02_COMPASS_CAL_FIT_READY || s.calState == RB02_COMPASS_CAL_FIT_REJECTED))
    {
        char dev[RB02_COMPASS_SWING_POINTS][8];
        for (int k = 0; k < RB02_COMPASS_SWING_POINTS; k++)
        {
            if (isnan(s.swingResult.deviation[k]))
                snprintf(dev[k], sizeof(dev[k]), "-");
            else
                snprintf(dev[k], sizeof(dev[k]), "%+.0f", s.swingResult.deviation[k]);
        }
        snprintf(buf, sizeof(buf), "Dev N %s E %s S %s W %s", dev[0], dev[1], dev[2], dev[3]);
        lv_label_set_text(labelCalOffset, buf);
        if (isnan(s.swingResult.dipDeg))
            buf[0] = '\0';
        else
            snprintf(buf, sizeof(buf), "Dip %.0f (set %.0f)%s", s.swingResult.dipDeg, st->dipDeg,
                     fabsf(s.swingResult.dipDeg - st->dipDeg) > 10.0f ? " DISTURBED?" : "");
        lv_label_set_text(labelCalScale, buf);
        if (isnan(s.swingResult.skewDeg))
            buf[0] = '\0';
        else
            snprintf(buf, sizeof(buf), "%s %+.0f  centre %.1f uT", RB02_Compass_MountName(s.swingResult.mounting),
                     s.swingResult.skewDeg, s.swingResult.centreUt);
        lv_label_set_text(labelCalInfo, buf);
    }
    /* A fit waiting for ACCEPT, or rejected: its values, to see which limit failed */
    else if ((s.calState == RB02_COMPASS_CAL_FIT_READY || s.calState == RB02_COMPASS_CAL_FIT_REJECTED) && s.fitCal.valid)
    {
        snprintf(buf, sizeof(buf), "Fit offset %.1f %.1f %.1f", s.fitCal.offset[0], s.fitCal.offset[1],
                 s.fitCal.offset[2]);
        lv_label_set_text(labelCalOffset, buf);
        snprintf(buf, sizeof(buf), "Fit scale %.1f %.1f %.1f", s.fitCal.scale[0], s.fitCal.scale[1],
                 s.fitCal.scale[2]);
        lv_label_set_text(labelCalScale, buf);
        lv_label_set_text(labelCalInfo, "");
    }
    else if (st->cal.valid)
    {
        snprintf(buf, sizeof(buf), "Offset %.1f %.1f %.1f", st->cal.offset[0], st->cal.offset[1], st->cal.offset[2]);
        lv_label_set_text(labelCalOffset, buf);
        snprintf(buf, sizeof(buf), "Scale %.1f %.1f %.1f", st->cal.scale[0], st->cal.scale[1], st->cal.scale[2]);
        lv_label_set_text(labelCalScale, buf);
        if (st->calLevel)
            snprintf(buf, sizeof(buf), "LEVEL residual %.1f%% n %u", st->calResidualPct, st->calSamples);
        else if (st->calDate != 0)
            snprintf(buf, sizeof(buf), "Residual %.1f%% n %u %04lu-%02lu-%02lu", st->calResidualPct, st->calSamples,
                     (unsigned long)(st->calDate / 10000), (unsigned long)(st->calDate / 100 % 100),
                     (unsigned long)(st->calDate % 100));
        else
            snprintf(buf, sizeof(buf), "Residual %.1f%% n %u", st->calResidualPct, st->calSamples);
        lv_label_set_text(labelCalInfo, buf);
    }
    else
    {
        lv_label_set_text(labelCalOffset, "NOT CALIBRATED");
        lv_label_set_text(labelCalScale, "");
        lv_label_set_text(labelCalInfo, "");
    }

    if (s.valid)
        snprintf(buf, sizeof(buf), "MAG %03.0f  P %.0f R %.0f", s.heading, s.pitch, s.roll);
    else
        snprintf(buf, sizeof(buf), "MAG ---  P %.0f R %.0f", s.pitch, s.roll);
    lv_label_set_text(labelHeading, buf);
    snprintf(buf, sizeof(buf), "%s  drops %lu  %s", s.valid ? "VALID" : "INVALID", (unsigned long)s.gateDrops,
             RB02_Compass_GateName(s.lastGate));
    lv_label_set_text(labelGate, buf);

    lv_label_set_text(labelAccept, s.calState == RB02_COMPASS_CAL_SWING ? "FINISH"
                                   : s.calSwing                         ? "ACCEPT SWING"
                                                                        : "ACCEPT CALIBRATION");
    switch (s.calState)
    {
    case RB02_COMPASS_CAL_SWING:
    {
        const char *next = s.swingNext < RB02_COMPASS_SWING_POINTS ? swingPointName[s.swingNext] : "";
        if (s.swingHolding)
            snprintf(buf, sizeof(buf), "HOLD STILL, LEVEL %u/%u", s.swingHeld, RB02_COMPASS_SWING_SAMPLES);
        else if (s.swingHold == RB02_COMPASS_SWING_HOLD_TILTED)
            snprintf(buf, sizeof(buf), "TILTED: level it, MARK %s", next);
        else if (s.swingHold == RB02_COMPASS_SWING_HOLD_MOVED)
            snprintf(buf, sizeof(buf), "MOVED: hold still, MARK %s", next);
        else
            snprintf(buf, sizeof(buf), "Point MAG %s level, MARK", next);
        snprintf(markText, sizeof(markText), "MARK %s", next);
        lv_label_set_text(labelMark, markText);
        lv_label_set_text(labelCalButton, "CANCEL SWING");
        lv_obj_clear_flag(buttonMark, LV_OBJ_FLAG_HIDDEN);
        /* Two points a quarter turn apart are enough: FINISH */
        if (s.swingNext >= 2 && !s.swingHolding)
            lv_obj_clear_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
        else
            lv_obj_add_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
        break;
    }
    case RB02_COMPASS_CAL_COLLECTING:
        if (s.calLevel && s.calRocking)
            snprintf(buf, sizeof(buf), "ROCK nose & wings %u/%u", s.rockCount, RB02_COMPASS_LEVEL_TILT_SAMPLES);
        else if (s.calLevel)
            snprintf(buf, sizeof(buf), "LEVEL: turn %u%%  n %u%s", s.calCoverage, s.calSamples,
                     s.calTilted > 0 ? "  KEEP LEVEL" : "");
        else if (s.calTurn)
            snprintf(buf, sizeof(buf), "AIRCRAFT: turn %u%%  n %u%s", s.calCoverage, s.calSamples,
                     s.calTilted > 0 ? "  TILTED" : "");
        else if (s.calSamples == 0 && s.calOnGround > 0)
            snprintf(buf, sizeof(buf), "CAL: NEED GPS > %.0f KM/H", RB02_COMPASS_CAL_MIN_SPEED_KMH);
        else
            snprintf(buf, sizeof(buf), "%s: coverage %u%%  samples %u", s.calGround ? "GND CAL" : "CAL",
                     s.calCoverage, s.calSamples);
        lv_label_set_text(labelCalButton, "CANCEL CALIBRATION");
        lv_obj_add_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
        break;
    case RB02_COMPASS_CAL_FIT_READY:
        if (s.calSwing)
            snprintf(buf, sizeof(buf), "SWING OK: largest error %.0f", s.swingResult.errDeg);
        else if (s.calLevel)
            snprintf(buf, sizeof(buf), "LEVEL OK %.1f%% %s", s.fitResidual, RB02_Compass_MountName(s.fitMounting));
        else if (s.calTurn)
            snprintf(buf, sizeof(buf), "TURN OK %.1f%%  Dip used %.0f", s.fitResidual, st->dipDeg);
        else
            snprintf(buf, sizeof(buf), "%sFIT OK residual %.1f%%  n %u", s.calGround ? "GND " : "", s.fitResidual,
                     s.calSamples);
        lv_label_set_text(labelCalButton, "REJECT");
        lv_obj_clear_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
        break;
    case RB02_COMPASS_CAL_FIT_REJECTED:
        if (s.calSwing)
            snprintf(buf, sizeof(buf), "SWING: %s", RB02_Compass_FitName(s.fitResult));
        else if (isnan(s.fitResidual))
            snprintf(buf, sizeof(buf), "FIT REJECTED: %s", RB02_Compass_FitName(s.fitResult));
        else
            snprintf(buf, sizeof(buf), "FIT REJECTED: %s %.1f%%", RB02_Compass_FitName(s.fitResult), s.fitResidual);
        lv_label_set_text(labelCalButton, "CLOSE");
        lv_obj_add_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
        break;
    case RB02_COMPASS_CAL_IDLE:
    default:
        snprintf(buf, sizeof(buf), "%s",
                 s.swingRefused  ? "SWING: CALIBRATE FIRST (3D)"
                 : s.turnRefused ? "TURN: CALIBRATE FIRST (3D)"
                 : s.alignRefused ? "ALIGN REFUSED: level, GPS, MAG valid"
                                  : "");
        lv_label_set_text(labelCalButton, "CALIBRATE");
        lv_obj_add_flag(buttonAccept, LV_OBJ_FLAG_HIDDEN);
        break;
    }
    lv_label_set_text(labelCalStatus, buf);
    if (s.calState != RB02_COMPASS_CAL_SWING)
        lv_obj_add_flag(buttonMark, LV_OBJ_FLAG_HIDDEN);
    if (s.calState == RB02_COMPASS_CAL_IDLE)
    {
        lv_obj_clear_flag(buttonGround, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(buttonTurn, LV_OBJ_FLAG_HIDDEN);
        if (advancedShown)
            lv_obj_clear_flag(buttonLevel, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(buttonSwing, LV_OBJ_FLAG_HIDDEN);
    }
    else
    {
        lv_obj_add_flag(buttonGround, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(buttonTurn, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(buttonLevel, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(buttonSwing, LV_OBJ_FLAG_HIDDEN);
    }

    switch (s.selfTestState)
    {
    case RB02_COMPASS_SELFTEST_DONE:
        snprintf(buf, sizeof(buf), "%s %d %d %d", s.selfTest.pass ? "PASS" : "FAIL", s.selfTest.counts[0],
                 s.selfTest.counts[1], s.selfTest.counts[2]);
        break;
    case RB02_COMPASS_SELFTEST_UNSUPPORTED:
        snprintf(buf, sizeof(buf), "No self test on this chip");
        break;
    case RB02_COMPASS_SELFTEST_NO_CHIP:
        if (s.mpuWhoAmI == 0x70)
            snprintf(buf, sizeof(buf), "MPU-6500: has no magnetometer");
        else if (s.mpuWhoAmI != 0)
            snprintf(buf, sizeof(buf), "NO CHIP (MPU id 0x%02X)", s.mpuWhoAmI);
        else
            snprintf(buf, sizeof(buf), "Self test: NO CHIP");
        break;
    case RB02_COMPASS_SELFTEST_ERROR:
        snprintf(buf, sizeof(buf), "Self test: BUS ERROR");
        break;
    default:
        buf[0] = '\0';
        break;
    }
    lv_label_set_text(labelSelfTest, buf);

    if (fabsf(st->mountSkewDeg) >= 0.5f)
        snprintf(buf, sizeof(buf), "MOUNTING: %s %+.0f", RB02_Compass_MountName(st->mounting), st->mountSkewDeg);
    else
        snprintf(buf, sizeof(buf), "MOUNTING: %s", RB02_Compass_MountName(st->mounting));
    lv_label_set_text(labelMounting, buf);
    snprintf(buf, sizeof(buf), "Heading offset %+.0f", st->headingOffset);
    lv_label_set_text(labelOffset, buf);
    snprintf(buf, sizeof(buf), "Variation %.1f %s", fabsf(st->variationEast), st->variationEast < 0 ? "W" : "E");
    lv_label_set_text(labelVariation, buf);
    snprintf(buf, sizeof(buf), "Dip %.0f%s", st->dipDeg, st->calLevel ? "" : " (for AIRCRAFT TURN)");
    lv_label_set_text(labelDip, buf);
}
#endif
