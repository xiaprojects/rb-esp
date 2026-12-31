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
 * RB_CmdApply.c
 * See RB_CmdApply.h. Host tested (test/host/test_cmd_apply.c).
 */
#include "RB_CmdApply.h"
#include "RB02_Defines.h"
#ifdef RB_ENABLE_CMD
#include "RB02_Config.h"
#include "RB02_GUIHelpers.h"
#include "RB02_SharedSettings.h"
#include "freertos/FreeRTOS.h"
#include <stdio.h>
#ifdef RB_ENABLE_TRK
#include "RB02_Gyro.h"
#endif
#ifdef RB_ENABLE_MAG
#include "RB02_CompassService.h"
#endif
#ifdef RB_ENABLE_EMS
#include "RB04_EmsBand.h"
#endif

#define REPLY_SIZE 96

static portMUX_TYPE queueMux = portMUX_INITIALIZER_UNLOCKED;
static RB_Cmd queue[RB_CMD_QUEUE_SIZE];
static uint8_t queueFirst = 0;
static uint8_t queueCount = 0;
static bool cageAsked = false;

static void refuse(const char *component, const char *reason)
{
    char buf[REPLY_SIZE];
    if (RB_Cmd_Refuse(buf, sizeof(buf), component, reason) > 0)
        printf("%s\n", buf);
}

/* Level 0. Fixed texts only: nothing here is cleaned */
static void inform(const char *component, const char *text)
{
    char buf[REPLY_SIZE];
    snprintf(buf, sizeof(buf), "$RBDIA,0,%s,%s", component, text);
    printf("%s*%02X\n", buf, nmeaChecksum(buf));
}

/* ---- USB task ---- */

void RB_Cmd_Receive(const uint8_t *line, uint16_t len)
{
    RB_Cmd cmd;
    if (!RB_Cmd_Parse(line, len, &cmd) || !RB_Cmd_Obeys(cmd.id))
        return;
    /* This task alone adds to the queue: the room stays until the command is in */
    portENTER_CRITICAL(&queueMux);
    bool room = queueCount < RB_CMD_QUEUE_SIZE;
    portEXIT_CRITICAL(&queueMux);
    if (!room)
    {
        refuse("SYS", "busy");
        return;
    }
    char buf[REPLY_SIZE];
    if (RB_Cmd_Confirm(buf, sizeof(buf), line, len) == 0)
        return;
    /* Before the queue: the other way round a refusal could come first */
    printf("%s\n", buf);
    portENTER_CRITICAL(&queueMux);
    queue[(queueFirst + queueCount) % RB_CMD_QUEUE_SIZE] = cmd;
    queueCount++;
    portEXIT_CRITICAL(&queueMux);
}

/* ---- LVGL task ---- */

static bool take(RB_Cmd *cmd)
{
    portENTER_CRITICAL(&queueMux);
    bool some = queueCount > 0;
    if (some)
    {
        *cmd = queue[queueFirst];
        queueFirst = (queueFirst + 1) % RB_CMD_QUEUE_SIZE;
        queueCount--;
    }
    portEXIT_CRITICAL(&queueMux);
    return some;
}

void RB_Cmd_Process(void)
{
    RB_Cmd cmd;
    while (take(&cmd))
    {
        RB_Cmd_Apply(&cmd);
        /* The compass service takes all the commands of one loop together, in its own order: CANCEL before
         * ACCEPT. One for each tick keeps them in the order they were sent */
        if (RB_Cmd_Group(cmd.id) == RB_CMD_GROUP_COMPASS)
            return;
    }
}

#ifdef RB_ENABLE_MAG
static void magcal(RB02_CompassCommand command)
{
    static RB02_CompassSnapshot s; /* static: too big for the stack */
    RB02_CompassService_Snapshot(&s);
    /* A chip lost during a calibration: CANCEL must still end it */
    bool cancel = command == RB02_COMPASS_CMD_CAL_CANCEL && s.calState != RB02_COMPASS_CAL_IDLE;
    if (!s.chipPresent && !cancel)
        refuse("MAG", "no compass chip");
    else if (command == RB02_COMPASS_CMD_CAL_ACCEPT && s.calState != RB02_COMPASS_CAL_FIT_READY)
        refuse("MAG", "no calibration to accept");
    else
        RB02_CompassService_Command(command);
}
#endif

void RB_Cmd_Apply(const RB_Cmd *cmd)
{
    switch (cmd->id)
    {
    case RB_CMD_SCR:
        if (!RB02_ShowScreen(cmd->code))
            refuse("SYS", "no screen");
        break;
    case RB_CMD_LIGHT:
        RB02_SetBacklight((uint8_t)cmd->i[0]);
        break;
    case RB_CMD_UNITSPD:
        RB02_Shared_SetSpeedUnit((uint8_t)cmd->i[0]);
        RB02_ShowSettings();
        break;
    case RB_CMD_UNITQNH:
        RB02_Shared_SetQNHUnit((uint8_t)cmd->i[0]);
        RB02_QNHUnitChanged();
        RB02_ShowSettings();
        break;
    case RB_CMD_QNH:
        RB02_SetQNH(cmd->f);
        RB02_ShowSettings();
        break;
    case RB_CMD_QNHAUTO:
        RB02_Shared_SetAutoQNH((uint8_t)cmd->i[0]);
        RB02_ShowSettings();
        break;
    case RB_CMD_ARC:
        RB02_SpeedDial_SetNext(cmd->i);
        RB02_ShowSettings();
        inform("SPD", "dial changes at the next power-on");
        break;
#ifdef RB_ENABLE_TRK
    case RB_CMD_HDG:
        if (!RB02_Gyro_SetSource(&singletonConfig()->ui.Gyro, (RB02_HeadingSourceMode)cmd->i[0]))
            refuse("TRK", "no such heading source");
        break;
#endif
#ifdef RB_ENABLE_QMI8658
    case RB_CMD_CAGE:
        cageAsked = true;
        RB02_CageStart();
        break;
#endif
    case RB_CMD_PANEL:
        RB02_Shared_SetPanelAlignment(cmd->v[0], cmd->v[1], cmd->v[2]);
        RB02_ShowSettings();
        break;
#ifdef RB_ENABLE_MAG
    case RB_CMD_MAGCAL_START:
        magcal(RB02_COMPASS_CMD_CAL_START);
        break;
    case RB_CMD_MAGCAL_GROUND:
        magcal(RB02_COMPASS_CMD_CAL_START_GROUND);
        break;
    case RB_CMD_MAGCAL_LEVEL:
        magcal(RB02_COMPASS_CMD_CAL_START_LEVEL);
        break;
    case RB_CMD_MAGCAL_ACCEPT:
        magcal(RB02_COMPASS_CMD_CAL_ACCEPT);
        break;
    case RB_CMD_MAGCAL_CANCEL:
        magcal(RB02_COMPASS_CMD_CAL_CANCEL);
        break;
    case RB_CMD_MAGMOUNT:
        RB02_CompassService_SetMounting((uint8_t)cmd->i[0]);
        break;
#endif
    case RB_CMD_NMEAOUT:
        RB02_Shared_SetNMEAOutput((uint8_t)cmd->i[0]);
        RB02_ShowSettings();
        break;
#ifdef RB_ENABLE_EMS
    case RB_CMD_EMSBAR:
    {
        RB04_EmsBarKind kind = (RB04_EmsBarKind)cmd->i[0];
        RB04_EmsScale scale = {cmd->i[1], cmd->i[2], cmd->i[3], cmd->i[4], cmd->i[5]};
        if (!RB04_EMS_SetScale(kind, &scale))
            refuse(kind == RB04_EMS_CHT ? "CHT" : "EGT", "not stored");
        break;
    }
    case RB_CMD_EMSNUM:
    {
        static const char *const NAMES[RB04_GAUGES] = {
            [RB04_OILT] = "OILT", [RB04_OILP] = "OILP", [RB04_RPM] = "RPM", [RB04_MAP] = "MAP", [RB04_VOLT] = "VOLT"};
        RB04_EmsLimits limits = {cmd->i[1], cmd->i[2], cmd->i[3], cmd->i[4]};
        RB04_SetResult result = RB04_EMS_SetLimits((RB04_EmsGauge)cmd->i[0], &limits);
        if (result != RB04_SET_OK)
            refuse(NAMES[cmd->i[0]], result == RB04_SET_NOT_SHOWN ? "not shown" : "not stored");
        break;
    }
#endif
    default: /* RB_Cmd_Obeys() let none of these through */
        break;
    }
}

void RB_Cmd_CageEnded(bool accepted, const char *reason)
{
    if (!cageAsked)
        return;
    cageAsked = false;
    if (accepted)
        inform("ATT", "gyro calibrated");
    else
        refuse("ATT", reason);
}
#endif
