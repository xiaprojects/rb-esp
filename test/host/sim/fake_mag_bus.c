/*
 * A scripted I2C bus for the magnetometer drivers. See fake_mag_bus.h.
 */
#include "fake_mag_bus.h"
#include <string.h>

#define FAKE_MAG_DEVICES 4

static struct
{
    bool present;
    bool fail;
    uint8_t addr;
    uint8_t regs[256];
} dev[FAKE_MAG_DEVICES];
static int transfers;
static fake_mag_write_t writeLog[FAKE_MAG_LOG];
static int writes;
static uint32_t delayTotal;
static fake_mag_write_hook_t writeHook;

static int find(uint8_t addr)
{
    for (int i = 0; i < FAKE_MAG_DEVICES; i++)
        if (dev[i].present && dev[i].addr == addr)
            return i;
    return -1;
}

void fake_mag_bus_reset(void)
{
    memset(dev, 0, sizeof(dev));
    transfers = 0;
    writes = 0;
    delayTotal = 0;
    writeHook = NULL;
}

void fake_mag_bus_on_write(fake_mag_write_hook_t hook)
{
    writeHook = hook;
}

void fake_mag_bus_add(uint8_t addr)
{
    if (find(addr) >= 0)
        return;
    for (int i = 0; i < FAKE_MAG_DEVICES; i++)
        if (!dev[i].present)
        {
            memset(&dev[i], 0, sizeof(dev[i]));
            dev[i].present = true;
            dev[i].addr = addr;
            return;
        }
}

void fake_mag_bus_remove(uint8_t addr)
{
    int i = find(addr);
    if (i >= 0)
        dev[i].present = false;
}

void fake_mag_bus_set_reg(uint8_t addr, uint8_t reg, uint8_t value)
{
    int i = find(addr);
    if (i >= 0)
        dev[i].regs[reg] = value;
}

uint8_t fake_mag_bus_reg(uint8_t addr, uint8_t reg)
{
    int i = find(addr);
    return i >= 0 ? dev[i].regs[reg] : 0;
}

void fake_mag_bus_fail(uint8_t addr, bool fail)
{
    int i = find(addr);
    if (i >= 0)
        dev[i].fail = fail;
}

int fake_mag_bus_transfers(void)
{
    return transfers;
}

int fake_mag_bus_write_count(void)
{
    return writes;
}

const fake_mag_write_t *fake_mag_bus_write_log(int i)
{
    if (i < 0 || i >= writes || i >= FAKE_MAG_LOG)
        return NULL;
    return &writeLog[i];
}

uint32_t fake_mag_bus_delay_total_ms(void)
{
    return delayTotal;
}

static int bus_read(void *ctx, uint8_t addr, uint8_t reg, uint8_t *data, uint32_t len)
{
    (void)ctx;
    transfers++;
    int i = find(addr);
    if (i < 0 || dev[i].fail)
        return RB_MAG_ERR_BUS; /* no ACK */
    for (uint32_t k = 0; k < len; k++)
        data[k] = dev[i].regs[(uint8_t)(reg + k)];
    return RB_MAG_OK;
}

static int bus_write(void *ctx, uint8_t addr, uint8_t reg, const uint8_t *data, uint32_t len)
{
    (void)ctx;
    transfers++;
    int i = find(addr);
    if (i < 0 || dev[i].fail)
        return RB_MAG_ERR_BUS;
    for (uint32_t k = 0; k < len; k++)
    {
        dev[i].regs[(uint8_t)(reg + k)] = data[k];
        if (writes < FAKE_MAG_LOG)
            writeLog[writes] = (fake_mag_write_t){addr, (uint8_t)(reg + k), data[k]};
        writes++;
        if (writeHook)
            writeHook(addr, (uint8_t)(reg + k), data[k]);
    }
    return RB_MAG_OK;
}

static void bus_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    delayTotal += ms;
}

const rb_mag_bus_t fake_mag_bus = {
    .read = bus_read,
    .write = bus_write,
    .delay_ms = bus_delay,
    .ctx = NULL,
};
