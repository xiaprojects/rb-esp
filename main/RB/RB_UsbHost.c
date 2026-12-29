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
 * RB_UsbHost.c
 * See RB_UsbHost.h. In the *-USBHOST images only. Host tested with a fake driver (test/host/test_usbhost.c).
 *
 * Three tasks: "usb_lib" and Espressif's CDC driver run the bus, "usb_knob" looks for the knob, opens it
 * and closes it. The bytes only go to RB_Nav.c, which puts a key in a queue: LVGL is not touched here.
 *
 * Nothing is ever sent to the knob. DTR and RTS above all: on the USB of an ESP32-C3 / -S3 they reset it
 * or start its boot loader.
 */
#include "RB02_Defines.h"
#ifdef RB_ENABLE_USB_HOST
#include "RB_UsbHost.h"
#include "RB_Nav.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "usb/cdc_acm_host.h"
#include "usb/usb_host.h"
#include <stdbool.h>
#include <stddef.h>

#ifdef CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
#error The console and the USB host share one connection in the chip: build with sdkconfig.defaults.usbhost
#endif

#define KNOB_VID 0x303A /* the USB Serial/JTAG of Espressif's chips: RB-11 and RB-12 */
#define KNOB_PID 0x1001

#define STEP_MS 100
#define OPEN_MS 1000            /* one search for the knob; then the next one */
#define SETTLE_US 1000000LL     /* the knob can hold old presses: what comes in the first second is dropped */
#define UNPLUG_US 300000LL      /* an error is often the start of an unplugging: give that time to be reported */
#define SILENT_US 30000000LL    /* it says hello every 10 s: after three, open it again */

/* The knob's callbacks run in the driver's task, the rest in "usb_knob" */
static volatile bool listening = false;
static volatile bool gone = false;
static volatile bool failed = false;
static volatile bool heard = false;

static bool on_data(const uint8_t *data, size_t len, void *arg)
{
    (void)arg;
    heard = true;
    if (listening)
        RB_Nav_Feed(RB_NAV_PORT_USB, data, (int)len, esp_timer_get_time());
    return true;
}

static void on_event(const cdc_acm_host_dev_event_data_t *event, void *arg)
{
    (void)arg;
    if (event->type == CDC_ACM_HOST_DEVICE_DISCONNECTED)
    {
        listening = false;
        cdc_acm_host_close(event->data.cdc_hdl);
        gone = true;
    }
    else if (event->type == CDC_ACM_HOST_ERROR)
    {
        /* The driver reads no more after an error. Not closed here: it still uses the transfer */
        failed = true;
    }
}

/* What "usb_knob" does every STEP_MS */
static void knob_step(void)
{
    static cdc_acm_dev_hdl_t knob = NULL;
    static int64_t openedAt, heardAt, failedAt;
    const cdc_acm_host_device_config_t config = {
        .connection_timeout_ms = OPEN_MS,
        .out_buffer_size = 0, /* read only */
        .in_buffer_size = 512,
        .event_cb = on_event,
        .data_cb = on_data,
    };

    if (knob == NULL)
    {
        listening = gone = failed = heard = false;
        /* Forget a line that the unplugging cut */
        RB_Nav_Feed(RB_NAV_PORT_USB, (const uint8_t *)"\n", 1, esp_timer_get_time());
        if (cdc_acm_host_open(KNOB_VID, KNOB_PID, 0, &config, &knob) != ESP_OK)
            knob = NULL;
        openedAt = heardAt = esp_timer_get_time();
        failedAt = 0;
        return;
    }
    const int64_t now = esp_timer_get_time();
    if (gone)
    {
        knob = NULL; /* closed in on_event() */
        return;
    }
    if (heard)
    {
        heard = false;
        heardAt = now;
    }
    if (failed && failedAt == 0)
        failedAt = now;
    if ((failed && now - failedAt >= UNPLUG_US) || now - heardAt >= SILENT_US)
    {
        listening = false;
        cdc_acm_host_close(knob);
        knob = NULL;
        return;
    }
    listening = now - openedAt >= SETTLE_US;
}

static void usb_lib_task(void *arg)
{
    (void)arg;
    while (1)
    {
        uint32_t flags;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
    }
}

static void usb_knob_task(void *arg)
{
    (void)arg;
    /* Installed from here: the USB interrupt is then on core 1, away from the one that feeds the panel */
    const usb_host_config_t host = {.intr_flags = ESP_INTR_FLAG_LEVEL1};
    const cdc_acm_host_driver_config_t driver = {.driver_task_stack_size = 4096, .driver_task_priority = 5, .xCoreID = 1};

    if (usb_host_install(&host) == ESP_OK &&
        xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, NULL, 6, NULL, 1) == pdPASS &&
        cdc_acm_host_install(&driver) == ESP_OK)
    {
        while (1)
        {
            knob_step();
            vTaskDelay(pdMS_TO_TICKS(STEP_MS));
        }
    }
    vTaskDelete(NULL);
}

void RB_UsbHost_Start(void)
{
    xTaskCreatePinnedToCore(usb_knob_task, "usb_knob", 4096, NULL, 4, NULL, 1);
}
#endif
