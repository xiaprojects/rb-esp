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
#include "RB_PanelScale.h"
#include <string.h>

// RGB565 spread over 32 bits as G........R....B, so the three channels are summed at once: the weights of
// an output pixel add up to 9, and 9 * 63 and 9 * 31 fit between the channels
#define SPREAD_MASK 0x07E0F81FU

static inline uint32_t spread(uint16_t p)
{
    return (p | ((uint32_t)p << 16)) & SPREAD_MASK;
}

// v / 9 rounded, exact for v = 9 * c: a flat colour is not altered
static inline uint32_t div9(uint32_t v)
{
    return (v * 7282U + 32768U) >> 16;
}

static inline uint16_t swapBytes(uint16_t p)
{
    return (uint16_t)((p >> 8) | (p << 8));
}

static inline uint16_t pack(uint32_t sum)
{
    const uint32_t b = div9(sum & 0x3FFU);
    const uint32_t r = div9((sum >> 11) & 0x3FFU);
    const uint32_t g = div9(sum >> 21);
    return swapBytes((uint16_t)((r << 11) | (g << 5) | b));
}

void RB_PanelScale_RoundRange(int16_t *first, int16_t *last)
{
    *first = (int16_t)(*first - *first % 3);
    *last = (int16_t)(*last + 2 - *last % 3);
}

void RB_PanelScale_Shrink(uint16_t *pixels, uint32_t width, uint32_t height)
{
    // The two output rows of a block row overlap its input rows: build them aside. From there on they end
    // before the next block row starts, so the buffer can be reused.
    static uint16_t rows[2][RB_PANELSCALE_IMAGE];
    const uint32_t outWidth = width / 3 * 2;
    uint16_t *out = pixels;

    if (width > RB_PANELSCALE_CANVAS)
        return;

    for (uint32_t y = 0; y + 3 <= height; y += 3)
    {
        const uint16_t *r0 = pixels + y * width;
        const uint16_t *r1 = r0 + width;
        const uint16_t *r2 = r1 + width;
        for (uint32_t o = 0; o < outWidth; o += 2, r0 += 3, r1 += 3, r2 += 3)
        {
            const uint16_t p = r0[0];
            if (p == r0[1] && p == r0[2] && p == r1[0] && p == r1[1] && p == r1[2] &&
                p == r2[0] && p == r2[1] && p == r2[2])
            {
                // Most of a screen is flat
                rows[0][o] = rows[0][o + 1] = rows[1][o] = rows[1][o + 1] = swapBytes(p);
                continue;
            }
            // Each output pixel covers 1.5 x 1.5 input pixels: corner 4/9, edges 2/9, centre 1/9
            const uint32_t top = 2 * spread(r0[1]);
            const uint32_t left = 2 * spread(r1[0]);
            const uint32_t centre = spread(r1[1]);
            const uint32_t right = 2 * spread(r1[2]);
            const uint32_t bottom = 2 * spread(r2[1]);
            rows[0][o] = pack(4 * spread(p) + top + left + centre);
            rows[0][o + 1] = pack(4 * spread(r0[2]) + top + right + centre);
            rows[1][o] = pack(4 * spread(r2[0]) + bottom + left + centre);
            rows[1][o + 1] = pack(4 * spread(r2[2]) + bottom + right + centre);
        }
        memcpy(out, rows[0], outWidth * sizeof(uint16_t));
        memcpy(out + outWidth, rows[1], outWidth * sizeof(uint16_t));
        out += 2 * outWidth;
    }
}

bool RB_PanelScale_PanelToCanvas(uint16_t panelX, uint16_t panelY, uint16_t *canvasX, uint16_t *canvasY)
{
    const int32_t x = (int32_t)panelX - RB_PANELSCALE_OFFSET_X;
    const int32_t y = (int32_t)panelY - RB_PANELSCALE_OFFSET_Y;
    if (x < 0 || x >= RB_PANELSCALE_IMAGE || y < 0 || y >= RB_PANELSCALE_IMAGE)
        return false;
    *canvasX = (uint16_t)(x * 3 / 2);
    *canvasY = (uint16_t)(y * 3 / 2);
    return true;
}
