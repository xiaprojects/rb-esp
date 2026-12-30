/* Host-test stub: ESP-IDF's USB host library, only what RB_UsbHost.c uses. Fakes: test_usbhost.c */
#pragma once
#include <stdint.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#define ESP_INTR_FLAG_LEVEL1 (1 << 1)
typedef struct
{
    int intr_flags;
} usb_host_config_t;
esp_err_t usb_host_install(const usb_host_config_t *config);
esp_err_t usb_host_lib_handle_events(TickType_t wait, uint32_t *flags);
