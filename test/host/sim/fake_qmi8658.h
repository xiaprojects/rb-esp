/*
 * A QMI8658 on the fake I2C bus: I2C_Read() / I2C_Write() of
 * main/I2C_Driver/I2C_Driver.h against a 256-byte register file, so that
 * main/QMI8658/QMI8658.c runs unchanged on the host.
 *
 * - every register write is stored, and reads return what was written;
 * - STATUSINT always reads 0x80, so CTRL9 commands are acknowledged at once;
 * - the accelerometer and gyro output registers return the raw counts set with
 *   fake_qmi8658_set_raw();
 * - CTRL9 commands are counted, to check what the driver asked the sensor to do.
 */
#pragma once
#include <stdint.h>

void fake_qmi8658_reset(void);
/* Raw 16-bit sensor counts, in the sensor's own axes */
void fake_qmi8658_set_raw(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz);
uint8_t fake_qmi8658_reg(uint8_t reg);
/* How many times a CTRL9 command was written since the last reset */
int fake_qmi8658_ctrl9_count(uint8_t command);
