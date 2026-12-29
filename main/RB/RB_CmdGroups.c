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
 * RB_CmdGroups.c
 * RBP-008: which commands this variant obeys, and the groups it announces for them in the hello (field 16).
 * The rule of rb-platform docs/remote-commands.md: a group is announced only if every P1 command that the table
 * lists for this product in that group works in this variant.
 */
#include "RB_CmdApply.h"
#include "RB02_Defines.h"

#if RB_PRODUCT_LINE == 2 || RB_PRODUCT_LINE == 7
#define IS_02 true
#else
#define IS_02 false
#endif
#define IS_04 (RB_PRODUCT_LINE == 4)
#define IS_09 (RB_PRODUCT_LINE == 9)

/* The column "Devices" of the table */
static bool listed(RB_CmdId id)
{
    switch (id)
    {
    case RB_CMD_SCR:
    case RB_CMD_LIGHT:
        return true;
    case RB_CMD_UNITSPD:
    case RB_CMD_UNITQNH:
    case RB_CMD_ARC:
    case RB_CMD_HDG:
    case RB_CMD_NMEAOUT:
        return IS_02 || IS_09;
    case RB_CMD_QNH:
    case RB_CMD_QNHAUTO:
    case RB_CMD_CAGE:
    case RB_CMD_PANEL:
    case RB_CMD_MAGCAL_START:
    case RB_CMD_MAGCAL_GROUND:
    case RB_CMD_MAGCAL_LEVEL:
    case RB_CMD_MAGCAL_ACCEPT:
    case RB_CMD_MAGCAL_CANCEL:
    case RB_CMD_MAGMOUNT:
        return IS_02;
    case RB_CMD_EMSBAR:
    case RB_CMD_EMSNUM:
        return IS_04;
    case RB_CMD_NONE:
        break;
    }
    return false;
}

#ifdef RB_ENABLE_CMD
/* What is compiled in, on this board */
static bool works(RB_CmdId id)
{
    switch (id)
    {
    case RB_CMD_SCR:
    case RB_CMD_LIGHT:
    case RB_CMD_UNITSPD: /* stored on every variant, also where no screen shows a speed or a QNH */
    case RB_CMD_UNITQNH:
    case RB_CMD_NMEAOUT:
        return true;
#if defined(RB_ENABLE_ALT) || defined(RB_ENABLE_ALD) || defined(RB_ENABLE_AAT)
    case RB_CMD_QNH:
        return true;
#ifdef RB_ENABLE_GPS
    case RB_CMD_QNHAUTO:
        return true;
#endif
#endif
#if defined(RB_ENABLE_SPD) || defined(RB_ENABLE_AAT)
    case RB_CMD_ARC:
        return true;
#endif
#ifdef RB_ENABLE_TRK
    case RB_CMD_HDG:
        return true;
#endif
/* The two 4 inch boards have no QMI8658 */
#if defined(RB_ENABLE_QMI8658) && RB_02_DISPLAY_SIZE != RB_02_DISPLAY_40 && RB_02_DISPLAY_SIZE != RB_02_DISPLAY_40P4
    case RB_CMD_CAGE:
    case RB_CMD_PANEL:
        return true;
#endif
#ifdef RB_ENABLE_MAG /* also without a chip: it can be plugged in later, and until then MAGCAL says why not */
    case RB_CMD_MAGCAL_START:
    case RB_CMD_MAGCAL_GROUND:
    case RB_CMD_MAGCAL_LEVEL:
    case RB_CMD_MAGCAL_ACCEPT:
    case RB_CMD_MAGCAL_CANCEL:
    case RB_CMD_MAGMOUNT:
        return true;
#endif
#ifdef RB_ENABLE_EMS
    case RB_CMD_EMSBAR:
        return true;
#endif
    default: /* also RB_CMD_EMSNUM: the numbers have no colours yet */
        return false;
    }
}
#endif

bool RB_Cmd_Obeys(RB_CmdId id)
{
#ifdef RB_ENABLE_CMD
    return listed(id) && works(id);
#else
    (void)id;
    return false;
#endif
}

uint16_t RB_Cmd_Groups(void)
{
    uint16_t some = 0, missing = 0;
    for (int id = RB_CMD_NONE + 1; id <= RB_CMD_EMSNUM; id++)
    {
        if (!listed((RB_CmdId)id))
            continue;
        if (RB_Cmd_Obeys((RB_CmdId)id))
            some |= RB_Cmd_Group((RB_CmdId)id);
        else
            missing |= RB_Cmd_Group((RB_CmdId)id);
    }
    return some & (uint16_t)~missing;
}
