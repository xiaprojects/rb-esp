
#pragma once

#include <string.h>
#include <sys/unistd.h>
#include <sys/stat.h>
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"

#include "esp_flash.h"

#include "EXIO/TCA9554PWR.h"        

#if RB_02_DISPLAY_SIZE == RB_02_DISPLAY_17
// AMOLED-1.75: SDMMC 1-bit. GPIO42 is audio MCLK on this board. D3/CS is GPIO41 (direct), unused in 1-bit mode.
#define CONFIG_EXAMPLE_PIN_CLK  2
#define CONFIG_EXAMPLE_PIN_CMD  1
#define CONFIG_EXAMPLE_PIN_D0   3
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_146
// ESP32-S3-Touch-LCD-1.46: SDMMC 1-bit, D3 on the TCA9554
#define CONFIG_EXAMPLE_PIN_CLK  14
#define CONFIG_EXAMPLE_PIN_CMD  17
#define CONFIG_EXAMPLE_PIN_D0   16
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40
// ESP32-S3-Touch-LCD-4: 1-bit SDMMC; CLK/CMD are shared with the panel init SPI, released after LCD_Init()
#define CONFIG_EXAMPLE_PIN_CLK  2
#define CONFIG_EXAMPLE_PIN_CMD  1
#define CONFIG_EXAMPLE_PIN_D0   4
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_35
// ESP32-S3-Touch-LCD-3.5: SDMMC 1-bit; GPIO1 is the panel MOSI
#define CONFIG_EXAMPLE_PIN_CLK  11
#define CONFIG_EXAMPLE_PIN_CMD  10
#define CONFIG_EXAMPLE_PIN_D0   9
#elif RB_02_DISPLAY_SIZE == RB_02_DISPLAY_40P4
// ESP32-P4-WIFI6-Touch-LCD-4B: SDMMC slot 0, pins powered by the internal LDO channel 4
#define CONFIG_EXAMPLE_PIN_CLK  43
#define CONFIG_EXAMPLE_PIN_CMD  44
#define CONFIG_EXAMPLE_PIN_D0   39
#define SD_PIN_POWER            45  // low = card powered
#else
#define CONFIG_EXAMPLE_PIN_CLK  2
#define CONFIG_EXAMPLE_PIN_CMD  1
#define CONFIG_EXAMPLE_PIN_D0   42
#endif
#define CONFIG_EXAMPLE_PIN_D1   -1
#define CONFIG_EXAMPLE_PIN_D2   -1
#define CONFIG_EXAMPLE_PIN_D3   -1  // Using EXIO


esp_err_t SD_Card_CS_EN(void);
esp_err_t SD_Card_CS_Dis(void);

esp_err_t s_example_write_file(const char *path, char *data);
esp_err_t s_example_read_file(const char *path);

extern uint32_t SDCard_Size;
extern uint32_t Flash_Size;
void SD_Init(void);
// 1.7.4 Free space on the mounted card in MiB, 0 if no card is mounted ($RBDSP)
uint32_t SD_FreeSpaceMiB(void);
void Flash_Searching(void);