/**
 * This file is part of RB.
 *
 * Copyright (C) 2025 XIAPROJECTS SRL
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
 * 06 -> Display with Android 6.25" 7" 8" 10" 10.2"
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
*/
#include "RB_PanelScale76.h"
#include <string.h>

#define BLOCK_IN    7
#define BLOCK_OUT   6

// RGB565 spread over 32 bits as G........R....B, so the three channels are summed at once. The weights of
// one direction add up to 7, and 7 * 63 and 7 * 31 fit between the channels.
#define SPREAD_MASK 0x07E0F81FU
#define CHANNEL_MASK 0x3FFU

static inline uint32_t spread(uint16_t p)
{
    return (p | ((uint32_t)p << 16)) & SPREAD_MASK;
}

static inline uint16_t swapBytes(uint16_t p)
{
    return (uint16_t)((p >> 8) | (p << 8));
}

// Two rows already weighted in X, weighted in Y: the weights now add up to 49
static inline uint32_t mix(uint32_t a, uint32_t b, uint32_t weightA, uint32_t weightB, unsigned shift)
{
    return (((a >> shift) & CHANNEL_MASK) * weightA + ((b >> shift) & CHANNEL_MASK) * weightB + 24U) / 49U;
}

static bool isFlat(const uint16_t *block, uint32_t stride)
{
    const uint16_t p = block[0];
    for (uint32_t y = 0; y < BLOCK_IN; y++, block += stride)
        for (uint32_t x = 0; x < BLOCK_IN; x++)
            if (block[x] != p)
                return false;
    return true;
}

// Output pixel i covers 7/6 of an input pixel: (6 - i) parts of input i and (i + 1) parts of input i + 1
static void shrinkBlock(const uint16_t *block, uint32_t stride, uint16_t *out, uint32_t outStride)
{
    uint32_t rows[BLOCK_IN][BLOCK_OUT];
    for (uint32_t y = 0; y < BLOCK_IN; y++, block += stride)
        for (uint32_t i = 0; i < BLOCK_OUT; i++)
            rows[y][i] = spread(block[i]) * (BLOCK_OUT - i) + spread(block[i + 1]) * (i + 1);

    for (uint32_t j = 0; j < BLOCK_OUT; j++, out += outStride)
        for (uint32_t i = 0; i < BLOCK_OUT; i++)
        {
            const uint32_t a = rows[j][i], b = rows[j + 1][i];
            const uint32_t blue = mix(a, b, BLOCK_OUT - j, j + 1, 0);
            const uint32_t red = mix(a, b, BLOCK_OUT - j, j + 1, 11);
            const uint32_t green = mix(a, b, BLOCK_OUT - j, j + 1, 21);
            out[i] = swapBytes((uint16_t)((red << 11) | (green << 5) | blue));
        }
}

static void roundRange(int16_t *first, int16_t *last, int16_t step)
{
    *first = (int16_t)(*first - *first % step);
    *last = (int16_t)(*last + step - 1 - *last % step);
}

void RB_PanelScale76_RoundColumns(int16_t *first, int16_t *last)
{
    roundRange(first, last, 2 * BLOCK_IN);
}

void RB_PanelScale76_RoundRows(int16_t *first, int16_t *last)
{
    roundRange(first, last, BLOCK_IN);
}

void RB_PanelScale76_Shrink(uint16_t *pixels, uint32_t width, uint32_t height)
{
    // The output rows of a block row overlap its input rows: build them aside. They end before the next
    // block row starts, so the buffer can be reused.
    static uint16_t rows[BLOCK_OUT][RB_PANELSCALE76_IMAGE];
    const uint32_t outWidth = width / BLOCK_IN * BLOCK_OUT;
    uint16_t *out = pixels;

    if (width > RB_PANELSCALE76_CANVAS)
        return;

    for (uint32_t y = 0; y + BLOCK_IN <= height; y += BLOCK_IN)
    {
        const uint16_t *block = pixels + y * width;
        for (uint32_t o = 0; o < outWidth; o += BLOCK_OUT, block += BLOCK_IN)
        {
            if (!isFlat(block, width))
            {
                shrinkBlock(block, width, &rows[0][o], RB_PANELSCALE76_IMAGE);
                continue;
            }
            const uint16_t p = swapBytes(block[0]);
            for (uint32_t j = 0; j < BLOCK_OUT; j++)
                for (uint32_t i = 0; i < BLOCK_OUT; i++)
                    rows[j][o + i] = p;
        }
        for (uint32_t j = 0; j < BLOCK_OUT; j++, out += outWidth)
            memcpy(out, rows[j], outWidth * sizeof(uint16_t));
    }
}

bool RB_PanelScale76_PanelToCanvas(uint16_t panelX, uint16_t panelY, uint16_t *canvasX, uint16_t *canvasY)
{
    const int32_t x = (int32_t)panelX - RB_PANELSCALE76_OFFSET_X;
    const int32_t y = (int32_t)panelY - RB_PANELSCALE76_OFFSET_Y;
    if (x < 0 || x >= RB_PANELSCALE76_IMAGE || y < 0 || y >= RB_PANELSCALE76_IMAGE)
        return false;
    *canvasX = (uint16_t)(x * BLOCK_IN / BLOCK_OUT);
    *canvasY = (uint16_t)(y * BLOCK_IN / BLOCK_OUT);
    return true;
}
