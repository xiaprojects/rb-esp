/* Host-test stub: an empty NVS. nvs_open() fails, so the firmware keeps its
 * compiled-in defaults, as on a device that was never configured. */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
typedef uint32_t nvs_handle_t;
typedef enum { NVS_READONLY, NVS_READWRITE } nvs_open_mode_t;
#define ESP_ERR_NVS_NOT_FOUND 0x1102
esp_err_t nvs_open(const char *name, nvs_open_mode_t mode, nvs_handle_t *handle);
esp_err_t nvs_get_u8(nvs_handle_t handle, const char *key, uint8_t *out);
void nvs_close(nvs_handle_t handle);
const char *esp_err_to_name(esp_err_t code);
