/*
 * A QMI8658 on the fake I2C bus: I2C_Read() / I2C_Write() of
 * main/I2C_Driver/I2C_Driver.h against a 256-byte register file, so that
 * main/QMI8658/QMI8658.c runs unchanged on the host.
 *
 * - every register write is stored, and reads return what was written;
 * - STATUSINT always reads 0x80, so CTRL9 commands are acknowledged at once;
 * - the accelerometer and gyro output registers return the raw counts set with
 *   fake_qmi8658_set_raw();
 * - CTRL9 commands are counted, to check what the driver asked the sensor to do;
 * - it can fail: transactions that time out, a loss of power, and, by setting the
 *   same raw counts again, data that stands still.
 */
#pragma once
#include <stdint.h>

void fake_qmi8658_reset(void);
/* Raw 16-bit sensor counts, in the sensor's own axes */
void fake_qmi8658_set_raw(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz);
uint8_t fake_qmi8658_reg(uint8_t reg);
/* How many times a CTRL9 command was written since the last reset */
int fake_qmi8658_ctrl9_count(uint8_t command);
/* What fails from now on. A failed read leaves garbage in the buffer and costs its whole timeout */
#define FAKE_QMI8658_FAIL_NONE 0
#define FAKE_QMI8658_FAIL_ACCEL 1
#define FAKE_QMI8658_FAIL_GYRO 2
#define FAKE_QMI8658_FAIL_ALL 4
void fake_qmi8658_fail(int what);
/* Power lost and back: registers at their defaults, sensors off, outputs at 0 until CTRL7 is written */
void fake_qmi8658_power_cycle(void);
/* Milliseconds the driver waited for failed transactions since the last call */
uint32_t fake_qmi8658_waited_ms(void);
