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
 * RB02_CompassStore.c
 * NVS persistence of the compass settings and of the TRK heading source.
 */
#include "RB02_CompassStore.h"
#include "RB02_HeadingSource.h"
#include "nvs.h"
#include <math.h>
#include <string.h>

#define RB02_COMPASS_NVS_NAMESPACE "storage"

void RB02_CompassStore_Defaults(RB02_CompassSettings *s)
{
    memset(s, 0, sizeof(*s));
    s->version = RB02_COMPASS_STORE_VERSION;
    s->mounting = RB02_COMPASS_MOUNTING_DEFAULT;
    s->calResidualPct = NAN;
}

static bool settings_sane(const RB02_CompassSettings *s)
{
    if (s->version != RB02_COMPASS_STORE_VERSION || s->mounting >= RB02_COMPASS_MOUNTINGS)
        return false;
    if (isnan(s->headingOffset) || fabsf(s->headingOffset) > 360.0f)
        return false;
    if (isnan(s->variationEast) || fabsf(s->variationEast) > 180.0f)
        return false;
    if (s->cal.valid)
    {
        for (int i = 0; i < 3; i++)
        {
            if (isnan(s->cal.offset[i]) || isnan(s->cal.scale[i]) || !(s->cal.scale[i] > 0.0f))
                return false;
        }
    }
    return true;
}

bool RB02_CompassStore_Load(RB02_CompassSettings *s)
{
    RB02_CompassStore_Defaults(s);
    nvs_handle_t h;
    if (nvs_open(RB02_COMPASS_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK)
        return false;
    RB02_CompassSettings stored;
    size_t len = sizeof(stored);
    esp_err_t err = nvs_get_blob(h, RB02_COMPASS_NVS_KEY, &stored, &len);
    nvs_close(h);
    if (err != ESP_OK || len != sizeof(stored) || !settings_sane(&stored))
        return false;
    *s = stored;
    return true;
}

bool RB02_CompassStore_Save(const RB02_CompassSettings *s)
{
    nvs_handle_t h;
    if (nvs_open(RB02_COMPASS_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK)
        return false;
    RB02_CompassSettings out = *s;
    out.version = RB02_COMPASS_STORE_VERSION;
    esp_err_t err = nvs_set_blob(h, RB02_COMPASS_NVS_KEY, &out, sizeof(out));
    if (err == ESP_OK)
        err = nvs_commit(h);
    nvs_close(h);
    return err == ESP_OK;
}

uint8_t RB02_CompassStore_LoadHeadingSource(void)
{
    uint8_t v = RB02_HDG_SRC_UNSET;
    nvs_handle_t h;
    if (nvs_open(RB02_COMPASS_NVS_NAMESPACE, NVS_READONLY, &h) != ESP_OK)
        return RB02_HDG_SRC_UNSET;
    if (nvs_get_u8(h, RB02_HDG_SRC_NVS_KEY, &v) != ESP_OK)
        v = RB02_HDG_SRC_UNSET;
    nvs_close(h);
    return v;
}

bool RB02_CompassStore_SaveHeadingSource(uint8_t mode)
{
    nvs_handle_t h;
    if (nvs_open(RB02_COMPASS_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK)
        return false;
    esp_err_t err = nvs_set_u8(h, RB02_HDG_SRC_NVS_KEY, mode);
    if (err == ESP_OK)
        err = nvs_commit(h);
    nvs_close(h);
    return err == ESP_OK;
}
