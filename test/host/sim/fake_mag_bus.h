/*
 * A scripted I2C bus for the magnetometer drivers (main/Magnetometer/): an
 * rb_mag_bus_t whose devices are 256-byte register files.
 *
 * - a device answers only at an address added with fake_mag_bus_add();
 * - reads return the register file (auto-incrementing), writes store into it
 *   and are logged, so a test can check the sequence a driver sent;
 * - fake_mag_bus_fail() makes every transfer to an address fail, as a chip
 *   that stopped answering (or a hung bus) does;
 * - every transfer is counted, to check that a dead chip costs a bounded
 *   number of transfers per loop.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "RB_Mag.h"

#define FAKE_MAG_LOG 64

typedef struct
{
    uint8_t addr;
    uint8_t reg;
    uint8_t value;
} fake_mag_write_t;

extern const rb_mag_bus_t fake_mag_bus;

void fake_mag_bus_reset(void);
/* A device at addr, its registers all 0 */
void fake_mag_bus_add(uint8_t addr);
void fake_mag_bus_remove(uint8_t addr);
void fake_mag_bus_set_reg(uint8_t addr, uint8_t reg, uint8_t value);
uint8_t fake_mag_bus_reg(uint8_t addr, uint8_t reg);
void fake_mag_bus_fail(uint8_t addr, bool fail);
/* Transfers (reads + writes) on the bus, to any address, since the reset */
int fake_mag_bus_transfers(void);
int fake_mag_bus_write_count(void);
const fake_mag_write_t *fake_mag_bus_write_log(int i);
uint32_t fake_mag_bus_delay_total_ms(void);
/* Called after each register write is stored: a test can make a device react,
 * e.g. start a measurement. NULL (the default after a reset) for none. */
typedef void (*fake_mag_write_hook_t)(uint8_t addr, uint8_t reg, uint8_t value);
void fake_mag_bus_on_write(fake_mag_write_hook_t hook);
