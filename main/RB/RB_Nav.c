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
 * RB_Nav.c
 * See RB_Nav.h. Host tested (test/host/test_nav.c).
 */
#include "RB_Nav.h"
#include "freertos/FreeRTOS.h"
#include <stdbool.h>
#include <string.h>

#define LINE_MAX_CHARS 80 /* from the '$', as RB_Cmd.c */

static portMUX_TYPE queueMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t queue[RB_NAV_QUEUE_SIZE];
static uint8_t queueFirst = 0;
static uint8_t queueCount = 0;

static int hex(uint8_t c)
{
    return c >= '0' && c <= '9' ? c - '0' : c >= 'A' && c <= 'F' ? c - 'A' + 10 : c >= 'a' && c <= 'f' ? c - 'a' + 10 : -1;
}

RB_NavKey RB_Nav_Parse(const uint8_t *line, uint16_t len)
{
    static const char HEAD[] = "$RBCMD,NAV,,"; /* the empty name included: a name is another unit */
    static const struct
    {
        char text[5];
        uint8_t key;
    } KEYS[] = {{"UP", RB_NAV_UP}, {"DOWN", RB_NAV_DOWN}, {"PUSH", RB_NAV_PUSH}, {"A", RB_NAV_A},
                {"B", RB_NAV_B},   {"C", RB_NAV_C},       {"D", RB_NAV_D}};
    const uint16_t head = sizeof(HEAD) - 1;

    if (line == NULL)
        return RB_NAV_NONE;
    /* A log line can run into it */
    for (uint16_t k = len; k > 0; k--)
    {
        if (line[k - 1] == '$')
        {
            line += k - 1;
            len -= k - 1;
            break;
        }
    }
    if (len > LINE_MAX_CHARS || len < head + 4 || memcmp(line, HEAD, head) != 0 || line[len - 3] != '*')
        return RB_NAV_NONE;
    int high = hex(line[len - 2]);
    int low = hex(line[len - 1]);
    uint8_t sum = 0;
    for (uint16_t k = 1; k < len - 3; k++)
        sum ^= line[k];
    if (high < 0 || low < 0 || sum != (high << 4 | low))
        return RB_NAV_NONE;
    const uint16_t keyLen = len - 3 - head;
    for (unsigned k = 0; k < sizeof(KEYS) / sizeof(KEYS[0]); k++)
    {
        if (strlen(KEYS[k].text) == keyLen && memcmp(line + head, KEYS[k].text, keyLen) == 0)
            return (RB_NavKey)KEYS[k].key;
    }
    return RB_NAV_NONE;
}

void RB_Nav_Receive(RB_NavPort port, const uint8_t *line, uint16_t len, int64_t nowUs)
{
    /* Each port is read by one task alone: these need no lock */
    static int64_t secondStart[RB_NAV_PORTS];
    static uint16_t inSecond[RB_NAV_PORTS];

    RB_NavKey key = RB_Nav_Parse(line, len);
    if (key == RB_NAV_NONE)
        return;
    if (nowUs - secondStart[port] >= 1000000 || nowUs < secondStart[port])
    {
        secondStart[port] = nowUs;
        inSecond[port] = 0;
    }
    if (inSecond[port] >= RB_NAV_LINES_PER_SECOND)
        return;
    inSecond[port]++;
    portENTER_CRITICAL(&queueMux);
    if (queueCount < RB_NAV_QUEUE_SIZE)
    {
        queue[(queueFirst + queueCount) % RB_NAV_QUEUE_SIZE] = (uint8_t)key;
        queueCount++;
    }
    portEXIT_CRITICAL(&queueMux);
}

void RB_Nav_Feed(RB_NavPort port, const uint8_t *data, int len, int64_t nowUs)
{
    static uint8_t lines[RB_NAV_PORTS][LINE_MAX_CHARS];
    static uint8_t lengths[RB_NAV_PORTS]; /* 0: no '$' yet */
    uint8_t *const line = lines[port];
    uint8_t lineLen = lengths[port];

    for (int k = 0; k < len; k++)
    {
        const uint8_t c = data[k];
        if (c == '\r' || c == '\n')
        {
            if (lineLen > 0)
                RB_Nav_Receive(port, line, lineLen, nowUs);
            lineLen = 0;
        }
        else if (c == '$')
        {
            line[0] = c;
            lineLen = 1;
        }
        else if (lineLen > 0)
        {
            if (lineLen < LINE_MAX_CHARS)
                line[lineLen++] = c;
            else
                lineLen = 0;
        }
    }
    lengths[port] = lineLen;
}

RB_NavKey RB_Nav_Take(void)
{
    RB_NavKey key = RB_NAV_NONE;
    portENTER_CRITICAL(&queueMux);
    if (queueCount > 0)
    {
        key = (RB_NavKey)queue[queueFirst];
        queueFirst = (queueFirst + 1) % RB_NAV_QUEUE_SIZE;
        queueCount--;
    }
    portEXIT_CRITICAL(&queueMux);
    return key;
}
