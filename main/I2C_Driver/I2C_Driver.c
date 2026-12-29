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
 * 05 -> Display with Stratux BLE Traffic
 * 06 -> Display with Android 6.25" 7" 8" 10" 10.2"
 * 07 -> Display with Stratux BLE Traffic composed by RB-05 + RB-03 in the same box
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
 */
#include "I2C_Driver.h"
#include <stdio.h>
#include "esp_rom_sys.h"


#define I2C_TRANS_BUF_MINIMUM_SIZE     (sizeof(i2c_cmd_desc_t) + \
                                        sizeof(i2c_cmd_link_t) * 8) /* It is required to have allocate one i2c_cmd_desc_t per command:
                                                                     * start + write (device address) + write buffer +
                                                                     * start + write (device address) + read buffer + read buffer for NACK +
                                                                     * stop */
static const char *I2C_TAG = "I2C";

/* The idle line levels i2c_bus_recover() found, for I2C_BusReport() */
static int s_sdaIdle = 1;
static int s_sclIdle = 1;
static int s_recoveryPulses = 0;

/**
 * 1.7.4 Before the driver takes the pins. A slave left mid-read by a reset (a
 * soft reboot does not power-cycle an external sensor) holds SDA low, and no
 * transfer can start until it is clocked out: up to 9 SCL pulses let it finish
 * its byte, then a STOP. ESP-IDF only does this after a transfer has failed.
 */
static void i2c_bus_recover(void)
{
    const int sda = I2C_Extern_SDA_IO;
    const int scl = I2C_Extern_SCL_IO;
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << sda) | (1ULL << scl),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(sda, 1);
    gpio_set_level(scl, 1);
    esp_rom_delay_us(20);
    s_sclIdle = gpio_get_level(scl);
    s_sdaIdle = gpio_get_level(sda);
    if (s_sclIdle == 0 || s_sdaIdle != 0)
        return; /* SCL low: nothing a master can do; SDA high: the bus is free */

    while (gpio_get_level(sda) == 0 && s_recoveryPulses < 9)
    {
        gpio_set_level(scl, 0);
        esp_rom_delay_us(5);
        gpio_set_level(scl, 1);
        esp_rom_delay_us(5);
        s_recoveryPulses++;
    }
    /* STOP: SDA low to high while SCL is high */
    gpio_set_level(scl, 0);
    esp_rom_delay_us(5);
    gpio_set_level(sda, 0);
    esp_rom_delay_us(5);
    gpio_set_level(scl, 1);
    esp_rom_delay_us(5);
    gpio_set_level(sda, 1);
    esp_rom_delay_us(5);
}

/**
 * 1.7.4 One line at boot: the idle line levels and every address that answers.
 * An external sensor that stops the board booting shows here: a line held low,
 * or the onboard chips (QMI8658 0x6B, PCF85063 0x51, ...) missing from the list.
 */
static void I2C_BusReport(void)
{
    const int sda = gpio_get_level(I2C_Extern_SDA_IO);
    const int scl = gpio_get_level(I2C_Extern_SCL_IO);
    if (s_recoveryPulses > 0)
        ESP_LOGW(I2C_TAG, "SDA was held low at boot: %d clock pulses, SDA now %s", s_recoveryPulses, sda ? "free" : "STILL LOW");
    if (sda == 0 || scl == 0)
    {
        ESP_LOGE(I2C_TAG, "bus %s held low (SDA GPIO%d=%d, SCL GPIO%d=%d): a device on it is shorted, unpowered or wired wrong",
                 scl == 0 ? "SCL" : "SDA", I2C_Extern_SDA_IO, sda, I2C_Extern_SCL_IO, scl);
        return;
    }

    char line[200];
    int len = snprintf(line, sizeof(line), "devices:");
    int found = 0;
    char jammed[40];
    int jlen = 0;
    int timeouts = 0;
    jammed[0] = '\0';
    for (uint8_t addr = 0x08; addr < 0x78; addr++)
    {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t ret = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(10) > 0 ? pdMS_TO_TICKS(10) : 1);
        i2c_cmd_link_delete(cmd);
        if (ret == ESP_OK)
        {
            found++;
            if (len < (int)sizeof(line) - 6)
                len += snprintf(line + len, sizeof(line) - len, " 0x%02X", addr);
        }
        else if (ret == ESP_ERR_TIMEOUT)
        {
            // The driver resets and clears the bus after a timeout: go on, unless it keeps jamming
            if (jlen < (int)sizeof(jammed) - 6)
                jlen += snprintf(jammed + jlen, sizeof(jammed) - jlen, " 0x%02X", addr);
            if (++timeouts >= 3)
                break;
        }
    }
    if (timeouts > 0)
        ESP_LOGE(I2C_TAG, "bus held at%s%s: a device on it upsets the bus (wiring, levels or power)",
                 jammed, timeouts >= 3 ? ", scan stopped" : "");
    if (found == 0)
        ESP_LOGE(I2C_TAG, "no device answers: check SDA GPIO%d / SCL GPIO%d, pull-ups and the power of external sensors",
                 I2C_Extern_SDA_IO, I2C_Extern_SCL_IO);
    else
        ESP_LOGI(I2C_TAG, "%s", line);
}
/**
 * @brief i2c master initialization
 */
static esp_err_t i2c_master_init(void)
{
    int i2c_master_port = I2C_MASTER_NUM;

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_Extern_SDA_IO,
        .scl_io_num = I2C_Extern_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };

    i2c_bus_recover();
    i2c_param_config(i2c_master_port, &conf);

    return i2c_driver_install(i2c_master_port, conf.mode, I2C_MASTER_RX_BUF_DISABLE, I2C_MASTER_TX_BUF_DISABLE, 0);
}
void I2C_Init(void)
{
    /********************* I2C *********************/
    ESP_ERROR_CHECK(i2c_master_init());
    ESP_LOGI(I2C_TAG, "I2C initialized successfully");  
    I2C_BusReport();
}


// At least one tick, also when CONFIG_FREERTOS_HZ < 1000
static TickType_t i2c_timeout_ticks(uint32_t TimeoutMs)
{
    TickType_t ticks = pdMS_TO_TICKS(TimeoutMs);
    return ticks > 0 ? ticks : 1;
}

// Reg addr is 8 bit
esp_err_t I2C_Write(uint8_t Driver_addr, uint8_t Reg_addr, const uint8_t *Reg_data, uint32_t Length)
{
    return I2C_WriteTimeout(Driver_addr, Reg_addr, Reg_data, Length, I2C_MASTER_TIMEOUT_MS);
}

esp_err_t I2C_WriteTimeout(uint8_t Driver_addr, uint8_t Reg_addr, const uint8_t *Reg_data, uint32_t Length, uint32_t TimeoutMs)
{
    uint8_t buf[Length+1];
    
    buf[0] = Reg_addr;
    // Copy Reg_data to buf starting at buf[1]
    memcpy(&buf[1], Reg_data, Length);
    return i2c_master_write_to_device(I2C_MASTER_NUM, Driver_addr, buf, Length+1, i2c_timeout_ticks(TimeoutMs));
}



esp_err_t I2C_Read(uint8_t Driver_addr, uint8_t Reg_addr, uint8_t *Reg_data, uint32_t Length)
{
    return I2C_ReadTimeout(Driver_addr, Reg_addr, Reg_data, Length, I2C_MASTER_TIMEOUT_MS);
}

esp_err_t I2C_ReadTimeout(uint8_t Driver_addr, uint8_t Reg_addr, uint8_t *Reg_data, uint32_t Length, uint32_t TimeoutMs)
{
    return i2c_master_write_read_device(I2C_MASTER_NUM, Driver_addr, &Reg_addr, 1, Reg_data, Length, i2c_timeout_ticks(TimeoutMs));
}