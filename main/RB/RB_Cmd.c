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
 * RB_Cmd.c - see RB_Cmd.h
 * After rs_cmd.c of rb-remote-sensor, which reads the commands of RB-11. Strict on purpose:
 * the USB line may carry anything. A line that is not exactly a known command, with a good
 * checksum and every value in range, is dropped whole.
 */
#include "RB_Cmd.h"
#include "RB02_GUIHelpers.h"
#include "RB02_HeadingSource.h"
#include "RB04_EmsBand.h"
#include <stdio.h>
#include <string.h>

#define LINE_MAX_CHARS 80   /* from the '$', 82 with CR LF */
#define NUMBER_MAX_CHARS 12 /* as RB-11 */
#define VALUES_MAX 8
#define TEXT_MAX_CHARS 62   /* of a $RBDIA, as RB-11 */
#define COUNT(a) ((int)(sizeof(a) / sizeof((a)[0])))

static bool is(const char *a, const char *b)
{
    return strcmp(a, b) == 0;
}

/* [-]digits[.digits], the whole text. The number is *digits / 10^*decimals. */
static bool number(const char *s, int64_t *digits, int *decimals)
{
    if (strlen(s) > NUMBER_MAX_CHARS)
        return false;
    bool negative = *s == '-';
    if (negative)
        s++;
    int64_t value = 0;
    int before = 0;
    int after = -1; /* no point yet */
    for (; *s != '\0'; s++)
    {
        if (*s == '.' && after < 0)
        {
            after = 0;
            continue;
        }
        if (*s < '0' || *s > '9')
            return false;
        value = value * 10 + (*s - '0');
        if (after < 0)
            before++;
        else
            after++;
    }
    if (before == 0 || after == 0)
        return false;
    *digits = negative ? -value : value;
    *decimals = after < 0 ? 0 : after;
    return true;
}

/* Compared before it is rounded to a float: 1100.00001 is above 1100 */
static bool decimal(const char *s, int min, int max, float *out)
{
    int64_t digits;
    int decimals;
    if (!number(s, &digits, &decimals))
        return false;
    int64_t scale = 1;
    while (decimals-- > 0)
        scale *= 10;
    if (digits < min * scale || digits > max * scale)
        return false;
    *out = (float)((double)digits / (double)scale);
    return true;
}

static bool integer(const char *s, int min, int max, int16_t *out)
{
    int64_t digits;
    int decimals;
    if (!number(s, &digits, &decimals) || decimals != 0 || digits < min || digits > max)
        return false;
    *out = (int16_t)digits;
    return true;
}

/* One decimal, always written: "12.0" is 120 */
static bool tenths(const char *s, int16_t *out)
{
    int64_t digits;
    int decimals;
    if (!number(s, &digits, &decimals) || decimals != 1 || digits < INT16_MIN || digits > INT16_MAX)
        return false;
    *out = (int16_t)digits;
    return true;
}

/* The place of a word in a list */
static bool word(const char *s, const char *const *words, int count, int16_t *out)
{
    for (int k = 0; k < count; k++)
    {
        if (is(s, words[k]))
        {
            *out = (int16_t)k;
            return true;
        }
    }
    return false;
}

static bool screen(const char *s, char code[4])
{
    if (strlen(s) != 3)
        return false;
    for (int k = 0; k < 3; k++)
        if (s[k] < 'A' || s[k] > 'Z')
            return false;
    memcpy(code, s, 4);
    return true;
}

/* A dial that breaks these could stop the display at every start: remote-commands.md */
static bool arc(char **v, int16_t *i)
{
    for (int k = 0; k < 8; k++)
        if (!integer(v[k], 0, k == 2 || k == 3 ? 400 : 360, &i[k]))
            return false;
    return i[1] - i[0] >= 30 && i[3] - i[2] >= 20 && i[4] <= i[5] && i[5] <= i[6] && i[6] <= i[7] && i[5] >= 15;
}

static bool ems_bar(char **v, int16_t *i)
{
    static const char *const KINDS[] = {[RB04_EMS_CHT] = "CHT", [RB04_EMS_EGT] = "EGT"};
    if (!word(v[0], KINDS, COUNT(KINDS), &i[0]))
        return false;
    for (int k = 1; k < 6; k++)
        if (!integer(v[k], 0, 1000, &i[k]))
            return false;
    RB04_EmsScale scale = {.bottom = i[1], .top = i[2], .green = i[3], .yellow = i[4], .red = i[5]};
    return RB04_EmsScale_Valid((RB04_EmsBarKind)i[0], &scale);
}

static bool ems_num(char **v, int16_t *i)
{
    static const char *const GAUGES[RB04_GAUGES] = {
        [RB04_OILT] = "OILT", [RB04_OILP] = "OILP", [RB04_RPM] = "RPM", [RB04_MAP] = "MAP", [RB04_VOLT] = "VOLT"};
    if (!word(v[0], GAUGES, RB04_GAUGES, &i[0]))
        return false;
    for (int k = 1; k < 5; k++)
        if (!(i[0] == RB04_VOLT ? tenths(v[k], &i[k]) : integer(v[k], INT16_MIN, INT16_MAX, &i[k])))
            return false;
    RB04_EmsLimits limits = {.lowRed = i[1], .lowYellow = i[2], .highYellow = i[3], .highRed = i[4]};
    return RB04_EmsLimits_Valid((RB04_EmsGauge)i[0], &limits);
}

static RB_CmdId decode(const char *name, char **v, int n, RB_Cmd *cmd)
{
    static const char *const SPEED[] = {"KT", "KMH"};
    static const char *const PRESSURE[] = {"HPA", "INHG"};
    static const char *const HEADING[] = {
        [RB02_HDG_SRC_MAG] = "MAG", [RB02_HDG_SRC_TRK] = "TRK", [RB02_HDG_SRC_GYR] = "GYR"};
    static const char *const MAGCAL[] = {"START", "GROUND", "LEVEL", "ACCEPT", "CANCEL"}; /* as in RB_CmdId */
    int16_t *i = cmd->i;
    if (n == 0)
        return is(name, "CAGE") ? RB_CMD_CAGE : RB_CMD_NONE;
    if (n == 1)
    {
        if (is(name, "SCR") && screen(v[0], cmd->code))
            return RB_CMD_SCR;
        if (is(name, "LIGHT") && integer(v[0], 0, 100, &i[0]))
            return RB_CMD_LIGHT;
        if (is(name, "UNITSPD") && word(v[0], SPEED, COUNT(SPEED), &i[0]))
            return RB_CMD_UNITSPD;
        if (is(name, "UNITQNH") && word(v[0], PRESSURE, COUNT(PRESSURE), &i[0]))
            return RB_CMD_UNITQNH;
        if (is(name, "QNH") && decimal(v[0], 850, 1100, &cmd->f))
            return RB_CMD_QNH;
        if (is(name, "QNHAUTO") && integer(v[0], 0, 1, &i[0]))
            return RB_CMD_QNHAUTO;
        if (is(name, "HDG") && word(v[0], HEADING, COUNT(HEADING), &i[0]))
            return RB_CMD_HDG;
        if (is(name, "MAGMOUNT") && integer(v[0], 0, 47, &i[0]))
            return RB_CMD_MAGMOUNT;
        if (is(name, "NMEAOUT") && integer(v[0], 0, 1, &i[0]))
            return RB_CMD_NMEAOUT;
        int16_t action;
        if (is(name, "MAGCAL") && word(v[0], MAGCAL, COUNT(MAGCAL), &action))
            return (RB_CmdId)(RB_CMD_MAGCAL_START + action);
    }
    if (n == 3 && is(name, "PANEL") && decimal(v[0], -64, 64, &cmd->v[0]) && decimal(v[1], -64, 64, &cmd->v[1]) &&
        decimal(v[2], -64, 64, &cmd->v[2]))
        return RB_CMD_PANEL;
    if (n == 5 && is(name, "EMSNUM") && ems_num(v, i))
        return RB_CMD_EMSNUM;
    if (n == 6 && is(name, "EMSBAR") && ems_bar(v, i))
        return RB_CMD_EMSBAR;
    if (n == 8 && is(name, "ARC") && arc(v, i))
        return RB_CMD_ARC;
    return RB_CMD_NONE;
}

static int hex(uint8_t c)
{
    return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

/* A log line can run into the command: the sentence starts at the last '$' */
static const uint8_t *sentence(const uint8_t *line, uint16_t *len)
{
    for (uint16_t k = *len; k > 0; k--)
    {
        if (line[k - 1] == '$')
        {
            *len -= k - 1;
            return &line[k - 1];
        }
    }
    return line;
}

/* The text between "$RBCMD," and "*hh" of a good sentence into buf, NUL terminated */
static bool body(const uint8_t *s, uint16_t len, char buf[LINE_MAX_CHARS + 1])
{
    static const char HEAD[] = "$RBCMD,";
    const uint16_t head = sizeof(HEAD) - 1;
    if (len > LINE_MAX_CHARS || len < head + 3 || memcmp(s, HEAD, head) != 0 || s[len - 3] != '*')
        return false;
    int high = hex(s[len - 2]);
    int low = hex(s[len - 1]);
    uint8_t sum = 0;
    for (uint16_t k = 1; k < len - 3; k++)
    {
        if (s[k] < 0x20 || s[k] > 0x7E || s[k] == '*')
            return false;
        sum ^= s[k];
    }
    if (high < 0 || low < 0 || sum != (high << 4 | low))
        return false;
    memcpy(buf, s + head, len - 3 - head);
    buf[len - 3 - head] = '\0';
    return true;
}

bool RB_Cmd_Parse(const uint8_t *line, uint16_t len, RB_Cmd *cmd)
{
    if (cmd == NULL)
        return false;
    memset(cmd, 0, sizeof(*cmd));
    char buf[LINE_MAX_CHARS + 1];
    if (line == NULL)
        return false;
    line = sentence(line, &len);
    if (!body(line, len, buf))
        return false;

    char *field[1 + VALUES_MAX];
    int n = 0;
    for (char *p = buf; p != NULL; n++)
    {
        if (n == COUNT(field))
            return false;
        field[n] = p;
        p = strchr(p, ',');
        if (p != NULL)
            *p++ = '\0';
    }
    RB_CmdId id = decode(field[0], &field[1], n - 1, cmd);
    if (id == RB_CMD_NONE)
        memset(cmd, 0, sizeof(*cmd)); /* no half of a refused command */
    cmd->id = id;
    return id != RB_CMD_NONE;
}

uint16_t RB_Cmd_Group(RB_CmdId id)
{
    switch (id)
    {
    case RB_CMD_SCR:
    case RB_CMD_LIGHT:
    case RB_CMD_UNITSPD:
    case RB_CMD_UNITQNH:
        return RB_CMD_GROUP_DISPLAY;
    case RB_CMD_QNH:
    case RB_CMD_QNHAUTO:
        return RB_CMD_GROUP_ALTIMETER;
    case RB_CMD_ARC:
        return RB_CMD_GROUP_INSTRUMENT;
    case RB_CMD_HDG:
        return RB_CMD_GROUP_HEADING;
    case RB_CMD_CAGE:
    case RB_CMD_PANEL:
        return RB_CMD_GROUP_ATTITUDE;
    case RB_CMD_MAGCAL_START:
    case RB_CMD_MAGCAL_GROUND:
    case RB_CMD_MAGCAL_LEVEL:
    case RB_CMD_MAGCAL_ACCEPT:
    case RB_CMD_MAGCAL_CANCEL:
    case RB_CMD_MAGMOUNT:
        return RB_CMD_GROUP_COMPASS;
    case RB_CMD_NMEAOUT:
        return RB_CMD_GROUP_LINK;
    case RB_CMD_EMSBAR:
        return RB_CMD_GROUP_ENGINE;
    case RB_CMD_EMSNUM:
        return RB_CMD_GROUP_GAUGES;
    case RB_CMD_NONE:
        break;
    }
    return 0;
}

/* RB-01 cleans the line it sent the same way, and compares */
static void clean(char out[TEXT_MAX_CHARS + 1], const uint8_t *text, size_t len)
{
    if (len > TEXT_MAX_CHARS)
        len = TEXT_MAX_CHARS;
    for (size_t k = 0; k < len; k++)
    {
        uint8_t c = text[k];
        out[k] = c == ',' ? ';' : c < 0x20 || c > 0x7E || strchr("$*!\\^~", c) != NULL ? ' ' : (char)c;
    }
    out[len] = '\0';
}

static int diagnostic(char *buf, size_t size, int level, const char *component, const char *text)
{
    int len = snprintf(buf, size, "$RBDIA,%d,%s,%s", level, component, text);
    if (len < 0 || (size_t)len + 3 >= size)
    {
        if (size > 0)
            buf[0] = '\0'; /* never a cut sentence */
        return 0;
    }
    return len + snprintf(buf + len, size - len, "*%02X", nmeaChecksum(buf));
}

int RB_Cmd_Confirm(char *buf, size_t size, const uint8_t *line, uint16_t len)
{
    char text[TEXT_MAX_CHARS + 1];
    line = sentence(line, &len);
    clean(text, line, len);
    return diagnostic(buf, size, 0, "SYS", text);
}

int RB_Cmd_Refuse(char *buf, size_t size, const char *component, const char *reason)
{
    char name[TEXT_MAX_CHARS + 1];
    char text[TEXT_MAX_CHARS + 1];
    clean(name, (const uint8_t *)component, strlen(component));
    clean(text, (const uint8_t *)reason, strlen(reason));
    return diagnostic(buf, size, 1, name, text);
}
