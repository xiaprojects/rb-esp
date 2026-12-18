#pragma once
/* Host-test stub: only what a driver under test calls; the test supplies the body */
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
typedef int i2c_port_t;
esp_err_t i2c_master_read_from_device(i2c_port_t i2c_num, uint8_t device_address,
                                      uint8_t *read_buffer, size_t read_size, TickType_t ticks_to_wait);
