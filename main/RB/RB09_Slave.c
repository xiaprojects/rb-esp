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

 * This source is part of the project RB:
 * 01 -> Display with Synthetic vision, Autopilot and ADSB
 * 02 -> Display with SixPack
 * 03 -> Display with Autopilot, ADSB, Radio, Flight Computer
 * 04 -> Display with EMS: Engine monitoring system
 * 05 -> Display with Stratux BLE Traffic
 * 06 -> Display with Android 6.25" 7" 8" 10" 10.2"
 * 07 -> Display with Stratux BLE Traffic composed by RB-05 + RB-03 in the same box
 * 08 -> Voice Recognition Box with LLM and Natural speaking and Voice Recorder
 * 09 -> Remote display SLAVE: attitude and air data from RB-Sim or RB-01 over USB
 * Cloud -> Cloud services for RB devices, including flight data recording, flight data analysis, flight sharing and more
 *
 * Community edition will be free for all builders and personal use as defined by the licensing model
 * Dual licensing for commercial agreement is available
 *
 * More about in https://www.rbavionics.com and Discord community
 *
 */

#include "RB09_Slave.h"
#include <stdio.h>

/**
 * The $RBATT body rb_increase_lvgl_tick() sends. As RB-01, a field with no
 * source is empty and never 0.00, which a reader takes for a measure: a 0.00
 * compass is north. Field 12, the GPS acceleration Z, never has one; fields
 * 13-16 only with a calibrated magnetometer that reads well.
 */
int RB09_Slave_FormatAttitude(char *buf, size_t size, const RB09_MasterAttitude *att)
{
    char compass[64] = ",,,";
    if (att->compassPresent)
    {
        // [0, 360) once rounded to the 2 decimals too
        float heading = att->compass >= 359.995f ? 0 : att->compass;
        snprintf(compass, sizeof(compass), "%.2f,%.2f,%.2f,%.2f", att->mag[0], att->mag[1], att->mag[2], heading);
    }
    return snprintf(buf, size, "$RBATT,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,,%s,%.2f,%.2f",
                    att->roll, att->pitch, att->yaw,
                    att->accel[0], att->accel[1], att->accel[2],
                    att->gyro[0], att->gyro[1], att->gyro[2],
                    att->gpsAccel[0], att->gpsAccel[1],
                    compass,
                    att->beta,
                    // 1.7.3 Turn rate for the RB-09 Turn & Slip, appended so older slaves ignore it
                    att->turnRate);
}

/**
 * The $RBAIR body rb_increase_lvgl_tick() sends, from the firmware units: Pa,
 * hPa and 0.01 feet/second. Outside the #ifdef so every master compiles it, and
 * the host test checks this sender against the parser below.
 * Temperature and wind stay empty: the BMP280 sits inside the case, and no
 * template has a wind source.
 * 1.7.4 Air speed in km/h, from km/h * 10, when an MS4525DO pitot is live; a
 * negative iasKmh10 leaves the field empty, so the slave shows GPS speed.
 * QNH carries 5 decimals: RB09_Slave_Loop() snaps it to 0.001 hPa, and with 4 a
 * 1015 hPa setting arrives as 1014.997, which the QNH labels truncate to 1014.
 */
int RB09_Slave_FormatAir(char *buf, size_t size, int32_t pressurePa, float qnhHpa, int32_t variometer, int iasKmh10)
{
    if (iasKmh10 < 0)
        return snprintf(buf, size, "$RBAIR,%.4f,%.5f,,%.0f,,,",
                        pressurePa / 3386.39,
                        qnhHpa / 33.8639,
                        variometer * 60.0 / 100.0);
    return snprintf(buf, size, "$RBAIR,%.4f,%.5f,,%.0f,%.1f,,",
                    pressurePa / 3386.39,
                    qnhHpa / 33.8639,
                    variometer * 60.0 / 100.0,
                    iasKmh10 / 10.0);
}

/**
 * 1.7.4 $RBATT only while the attitude is operative: an RB-02 with no IMU (the
 * ESP32-S3-Touch-LCD-4 has only the footprint) or before its boot calibration
 * sent roll 0 and pitch 0, which RB-01 took for a healthy level attitude. $RBAIR
 * was already gated on the barometer. $RBAIR drops from 10 Hz to 2 Hz: RB-01
 * keeps its barometer source for 2 s without one, an RB-09 for 3 s.
 */
uint8_t RB09_Master_GpsOperative(uint8_t fix, int64_t sentenceUs, int64_t bytesUs, int64_t nowUs)
{
    int64_t heardUs = bytesUs > sentenceUs ? bytesUs : sentenceUs;
    return fix > 0 && nowUs - heardUs <= RB09_MASTER_GPS_TIMEOUT_US;
}

uint8_t RB09_Master_SentencesFor(uint32_t tick, uint8_t attitudeOperative, uint8_t gpsOperative, uint8_t barometerOperative)
{
    uint8_t send = 0;
    if (attitudeOperative && gpsOperative)
        send |= RB09_MASTER_SEND_RBATT;
    if (barometerOperative && tick % RB09_MASTER_RBAIR_DIVIDER == 0)
        send |= RB09_MASTER_SEND_RBAIR;
    return send;
}

#ifdef RB_ENABLE_REMOTE_MAG
#include <string.h>
#include "esp_timer.h"
#include "RB02_GUIHelpers.h"
#include "freertos/FreeRTOS.h"

// 1.7.5 #160 The USB task writes RB09_SlaveData and RB09_RemoteCompass, the driver
// and display tasks read them. Held to copy the fields, never to parse or print.
static portMUX_TYPE receivedMux = portMUX_INITIALIZER_UNLOCKED;

#define RB09_RBATT_FIELDS 18
#define RB09_RBATT_MAG_X 12
#define RB09_RBATT_MAG_Y 13
#define RB09_RBATT_MAG_Z 14
#define RB09_RBATT_COMPASS 15
#define RB09_RBATT_TURN_RATE 17
#define RB09_PRESENT(mask, field) (((mask) >> (field)) & 1)

typedef struct
{
    float min;
    float max;
} RB09_Range;

// Values beyond these come from a broken master, not from an aircraft
static const RB09_Range RB09_RBATT_RANGE[RB09_RBATT_FIELDS] = {
    {-360, 360}, {-360, 360}, {-360, 360},       // Roll, Pitch, Yaw: degrees
    {-16, 16}, {-16, 16}, {-16, 16},             // Acceleration: g, the QMI8658 full scale
    {-2048, 2048}, {-2048, 2048}, {-2048, 2048}, // Gyro: degrees/second, the QMI8658 full scale
    {-16, 16}, {-16, 16}, {-16, 16},             // GPS acceleration: g
    // Magnetometer: uT, the masters send the field scaled to 50 uT or so; any
    // number parse_float_token() reads
    {-9999999, 9999999}, {-9999999, 9999999}, {-9999999, 9999999},
    {-360, 360},                                 // Compass: degrees
    {0, 1},                                      // Attitude filter beta
    {-2048, 2048},                               // Turn rate: degrees/second, as the gyro
};

/*
RB-09 reads no sensor of its own. RB-Sim on a PC, or an RB-01 USB with the NMEA
output enabled, streams these over the USB serial port:

$RBATT,-12.50,3.25,87.10,0.98,-0.21,0.05,0.10,-1.20,4.80,0.00,0.00,,21.50,-1.25,40.75,268.40,0.04,-3.00*hh

Where, as rb_increase_lvgl_tick() in RB02.c sends it:
- -12.50, 3.25, 87.10 = Roll, Pitch, Yaw in degrees (AttitudeRoll, AttitudePitch, AttitudeYaw)
- 0.98, -0.21, 0.05   = Acceleration X Y Z in g, already filtered and panel aligned (AccelFiltered)
- 0.10, -1.20, 4.80   = Gyro X Y Z in degrees/second (GyroFiltered)
- 0.00, 0.00, empty   = GPS acceleration X Y Z in g fed to the attitude filter
- 21.50, -1.25, 40.75 = Magnetometer X Y Z in uT, body FRD (X nose, Y right wing,
                        Z down), the calibrated direction scaled to the local
                        field. Empty when the master has none
- 268.40              = Compass in degrees magnetic, [0, 360), tilt compensated.
                        Empty when the master has none. Fields 13-16 since
                        RB-01 2026-12 and RB-02 2026-12-18; before, the RB-02
                        sent a literal 0.00 in each: see store_compass()
- 0.04                = Attitude filter beta (AttitudeBalanceAlphaAerobatics)
- -3.00               = Turn rate in degrees/second (AttitudeYawDegreePerSecond),
                        since 1.7.3. A master that does not send it (RB-Sim, an
                        older RB-01): the slave works it out from the yaw
- *hh = Checksum

$RBAIR,29.921,29.92,15.0,500,120,20,270*hh

Where:
- 29.921 = Static pressure in inHg: send 3 decimals, 0.01 inHg is about 10 feet
- 29.92  = QNH in inHg: 2 decimals for a setting made in inHg, 5 for one made in
           hPa, see RB09_Slave_FormatAir()
- 15.0   = Outside temperature in Celsius
- 500    = Variometer in feet/minute
- 120    = Indicated air speed in km/h
- 20     = Wind speed in km/h
- 270    = Wind direction in degrees
- *hh = Checksum

Unlike $RBEMS the checksum is mandatory, so a corrupted line never reaches an
attitude indicator. Every field has a valid range, RB09_RBATT_RANGE and
RB09_RBAIR_RANGE below, and reads 0 when it is empty or blank, not a number,
out of that range, or missing because the sentence ends before it. A field may
be padded with blanks, as a fixed width printf writes it. A sentence is used
when at least one of its fields is valid, and dropped when none is.
*/

#ifdef RB_ENABLE_SLAVE_DEVICE
#include "RB02_DriverFactory.h"
#include "RB02_AttitudeSnapshot.h"

#define RB09_RBAIR_FIELDS 7

static const RB09_Range RB09_RBAIR_RANGE[RB09_RBAIR_FIELDS] = {
    // inHg: the BMP280 range of 300 to 1100 hPa
    [RB09_RBAIR_PRESSURE] = {300 / 33.8639, 1100 / 33.8639},
    // inHg: the QNH bounds of RB09_Slave_Loop(), 850 to 1100 hPa
    [RB09_RBAIR_QNH] = {850 / 33.8639, 1100 / 33.8639},
    [RB09_RBAIR_OAT] = {-100, 100},              // Celsius
    [RB09_RBAIR_VARIOMETER] = {-20000, 20000},   // feet/minute
    [RB09_RBAIR_IAS] = {0, 1000},                // km/h
    [RB09_RBAIR_WIND] = {0, 500},                // km/h
    [RB09_RBAIR_WIND_DIRECTION] = {0, 360},      // degrees
};

// As YAW_RATE_SMOOTHING_ALPHA in QMI8658.c, so the turn rate matches the master
#define RB09_YAW_RATE_SMOOTHING_ALPHA 0.01
float unwrapAngle(float prev, float current);

extern float QNH;
extern int32_t bmp280Pressure;
extern int32_t bmp280Temperature;
extern int32_t Altimeter;
extern int32_t Variometer;
extern uint8_t Operative_Attitude;
extern uint8_t Operative_BMP280;
#endif

/**
 * One numeric field: [-+]digits[.digits], blanks around it allowed. Anything
 * else returns 0, an empty or all blank field too, so a damaged field reads as
 * missing instead of as some other number.
 * At most 7 integer digits: no instrument value needs more, and it keeps every
 * conversion into the int32 instrument variables in range.
 */
static uint8_t parse_float_token(const char *s, const char *end, float *value)
{
    while (s < end && (*s == ' ' || *s == '\t'))
        s++;
    while (end > s && (end[-1] == ' ' || end[-1] == '\t'))
        end--;
    float sign = 1;
    if (s < end && (*s == '-' || *s == '+'))
    {
        if (*s == '-')
            sign = -1;
        s++;
    }
    int32_t integer = 0;
    int32_t fraction = 0;
    int32_t scale = 1;
    uint8_t integerDigits = 0;
    uint8_t sawDigit = 0;
    uint8_t sawDot = 0;
    for (; s < end; s++)
    {
        if (*s == '.' && sawDot == 0)
        {
            sawDot = 1;
            continue;
        }
        if (*s < '0' || *s > '9')
            return 0;
        sawDigit = 1;
        if (sawDot == 0)
        {
            if (++integerDigits > 7)
                return 0;
            integer = integer * 10 + (*s - '0');
        }
        else if (scale < 1000000)
        {
            // A float holds no more decimals than this anyway
            fraction = fraction * 10 + (*s - '0');
            scale *= 10;
        }
    }
    if (sawDigit == 0)
        return 0;
    *value = sign * (integer + (float)fraction / scale);
    return 1;
}

static int8_t hex_digit(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    return -1;
}

/**
 * Reads the fields of the sentence at sentence[0] == '$' into values, one per
 * entry of ranges: a field that is not a number in its range reads 0. Fields
 * past the ranges are ignored, so a master may append new ones. Returns a bit
 * per valid field, so 0 when none is, or the sentence is cut or fails its
 * checksum.
 */
static uint32_t parse_sentence(const char *sentence, const RB09_Range *ranges, uint8_t fields, float *values)
{
    // The sentence must reach its '*': a line end, another '$' or the end of
    // the buffer first means it was cut
    const char *end = sentence + 1;
    while (*end != '\0' && *end != '*' && *end != '\r' && *end != '\n' && *end != '$')
        end++;
    if (*end != '*')
        return 0;
    int8_t high = hex_digit(end[1]);
    int8_t low = (high < 0) ? -1 : hex_digit(end[2]);
    if (low < 0 || nmeaChecksum(sentence) != (uint8_t)((high << 4) | low))
        return 0;

    uint32_t valid = 0;
    const char *field = sentence + 7; /* after "$RBxxx," */
    for (uint8_t n = 0; n < fields; n++)
    {
        const char *comma = field;
        while (comma < end && *comma != ',')
            comma++;
        float value;
        if (parse_float_token(field, comma, &value) && value >= ranges[n].min && value <= ranges[n].max)
        {
            values[n] = value;
            valid |= 1u << n;
        }
        else
        {
            values[n] = 0;
        }
        // Past the last comma every field is empty
        field = (comma < end) ? comma + 1 : end;
    }
    return valid;
}

static uint8_t is_fresh(int64_t tick, int64_t now, int64_t timeout)
{
    return tick != 0 && now - tick < timeout;
}

/**
 * Fields 13-16 of a valid $RBATT. The vector counts only with all three axes,
 * the compass on its own: RB-01 sends either without the other.
 * Before 2026-12-18 the RB-02 wrote a literal 0.00 in each. A field vector of exactly 0 is no real field,
 * so it is not present, and with it a compass of exactly 0.00, which would
 * otherwise read as a steady magnetic north. A real compass of 0.00 comes with
 * a real vector or with empty vector fields, and is kept.
 */
static void store_compass(const float *values, uint32_t valid, RB09_RemoteCompass *compass)
{
    uint8_t present = 0;
    if (RB09_PRESENT(valid, RB09_RBATT_MAG_X) && RB09_PRESENT(valid, RB09_RBATT_MAG_Y) &&
        RB09_PRESENT(valid, RB09_RBATT_MAG_Z))
        present |= RB09_REMOTE_MAG_VECTOR;
    if (RB09_PRESENT(valid, RB09_RBATT_COMPASS))
        present |= RB09_REMOTE_MAG_HEADING;
    if ((present & RB09_REMOTE_MAG_VECTOR) && values[RB09_RBATT_MAG_X] == 0 &&
        values[RB09_RBATT_MAG_Y] == 0 && values[RB09_RBATT_MAG_Z] == 0)
    {
        present &= ~RB09_REMOTE_MAG_VECTOR;
        if (values[RB09_RBATT_COMPASS] == 0)
            present &= ~RB09_REMOTE_MAG_HEADING;
    }
    // In range [-360, 360], so one turn either way brings it to [0, 360)
    float heading = 0;
    if (present & RB09_REMOTE_MAG_HEADING)
    {
        heading = values[RB09_RBATT_COMPASS];
        if (heading < 0)
            heading += 360;
        if (heading >= 360)
            heading -= 360;
    }
    RB09_RemoteCompass next = {.heading = heading, .present = present, .tick = esp_timer_get_time()};
    if (present & RB09_REMOTE_MAG_VECTOR)
    {
        next.mag.x = values[RB09_RBATT_MAG_X];
        next.mag.y = values[RB09_RBATT_MAG_Y];
        next.mag.z = values[RB09_RBATT_MAG_Z];
    }
    portENTER_CRITICAL(&receivedMux);
    *compass = next;
    portEXIT_CRITICAL(&receivedMux);
}

/**
 * The master's compass, from each valid $RBATT in the line, on every build that
 * reads $RBATT (RB_ENABLE_REMOTE_MAG). Only fields 13-16 are used: an RB-02
 * keeps its own attitude, and on RB-09 RB09_Slave_ParseData() takes the rest.
 * A valid $RBATT without them clears the compass, so the master saying it has
 * none takes effect at once rather than after the timeout.
 * Returns the number of $RBATT used.
 */
uint8_t RB09_Remote_ParseCompass(const uint8_t *data, uint16_t len, RB09_RemoteCompass *compass)
{
    if (data == NULL || len == 0 || compass == NULL)
        return 0;

    char buf[256];
    size_t copyLen = (len < (sizeof(buf) - 1)) ? len : (sizeof(buf) - 1);
    memcpy(buf, data, copyLen);
    buf[copyLen] = '\0';

    uint8_t parsed = 0;
    float values[RB09_RBATT_FIELDS];
    const char *p = buf;
    while ((p = strchr(p, '$')) != NULL)
    {
        if (strncmp(p + 1, "RBATT,", 6) == 0)
        {
            uint32_t valid = parse_sentence(p, RB09_RBATT_RANGE, RB09_RBATT_FIELDS, values);
            if (valid != 0)
            {
                store_compass(values, valid, compass);
                parsed++;
            }
        }
        p++;
    }
    return parsed;
}

uint8_t RB09_Remote_CompassHeading(const RB09_RemoteCompass *compass, int64_t now, float *heading)
{
    portENTER_CRITICAL(&receivedMux);
    RB09_RemoteCompass last = *compass;
    portEXIT_CRITICAL(&receivedMux);
    if ((last.present & RB09_REMOTE_MAG_HEADING) == 0 ||
        is_fresh(last.tick, now, RB09_REMOTE_COMPASS_TIMEOUT_US) == 0)
        return 0;
    if (heading != NULL)
        *heading = last.heading;
    return 1;
}

#ifdef RB_ENABLE_SLAVE_DEVICE
/**
 * Called by RB_Usb.c with each console line. Only stores what the master sent:
 * RB09_Slave_Loop() hands it to the instruments.
 */
uint8_t RB09_Slave_ParseData(const uint8_t *data, uint16_t len, RB09_SlaveData *slave)
{
    if (data == NULL || len == 0 || slave == NULL)
        return 0;

    /* Copy input into a local nul-terminated buffer for safe string ops */
    char buf[256];
    size_t copyLen = (len < (sizeof(buf) - 1)) ? len : (sizeof(buf) - 1);
    memcpy(buf, data, copyLen);
    buf[copyLen] = '\0';

    uint8_t parsed = 0;
    float values[RB09_RBATT_FIELDS];
    const char *p = buf;
    while ((p = strchr(p, '$')) != NULL)
    {
        /* Parse $RBATT sentence */
        if (strncmp(p + 1, "RBATT,", 6) == 0)
        {
            uint32_t valid = parse_sentence(p, RB09_RBATT_RANGE, RB09_RBATT_FIELDS, values);
            if (valid != 0)
            {
                int64_t receivedTick = esp_timer_get_time();
                portENTER_CRITICAL(&receivedMux);
                slave->roll = values[0];
                slave->pitch = values[1];
                slave->yaw = values[2];
                slave->accel.x = values[3];
                slave->accel.y = values[4];
                slave->accel.z = values[5];
                slave->gyro.x = values[6];
                slave->gyro.y = values[7];
                slave->gyro.z = values[8];
                slave->gpsAcceleration.x = values[9];
                slave->gpsAcceleration.y = values[10];
                slave->gpsAcceleration.z = values[11];
                slave->mag.x = values[12];
                slave->mag.y = values[13];
                slave->mag.z = values[14];
                slave->compass = values[15];
                slave->beta = values[16];
                slave->turnRate = values[RB09_RBATT_TURN_RATE];
                slave->turnRatePresent = RB09_PRESENT(valid, RB09_RBATT_TURN_RATE);
                // Without both roll and pitch the master has no attitude: an
                // RB-11 sends them empty while it settles or without a GNSS
                // fix, and 0, 0 would show a healthy level attitude. INOP at
                // once, not after the timeout. The rest goes with it: the
                // loop takes nothing from a stale attitude.
                if (RB09_PRESENT(valid, 0) && RB09_PRESENT(valid, 1))
                    slave->attitudeTick = receivedTick;
                else
                    slave->attitudeTick = 0;
                portEXIT_CRITICAL(&receivedMux);
                parsed++;
            }
            else
            {
                slave->rejected++;
            }
        }
        /* Parse $RBAIR sentence */
        else if (strncmp(p + 1, "RBAIR,", 6) == 0)
        {
            uint32_t valid = parse_sentence(p, RB09_RBAIR_RANGE, RB09_RBAIR_FIELDS, values);
            if (valid != 0)
            {
                int64_t receivedTick = esp_timer_get_time();
                portENTER_CRITICAL(&receivedMux);
                slave->pressureInHg = values[RB09_RBAIR_PRESSURE];
                slave->qnhInHg = values[RB09_RBAIR_QNH];
                slave->outsideTemperature = values[RB09_RBAIR_OAT];
                slave->variometerFeetMin = values[RB09_RBAIR_VARIOMETER];
                slave->indicatedAirSpeedKmh = values[RB09_RBAIR_IAS];
                slave->windKmh = values[RB09_RBAIR_WIND];
                slave->windDirection = values[RB09_RBAIR_WIND_DIRECTION];
                // A 0 that was sent and a 0 that was not: airPresent tells them apart
                slave->airPresent = valid;
                slave->airTick = receivedTick;
                portEXIT_CRITICAL(&receivedMux);
                parsed++;
            }
            else
            {
                slave->rejected++;
            }
        }
        p++;
    }
    return parsed;
}

/**
 * Driver loop of RB-09, in place of QMI8658_Loop() and Get_BMP280(): writes the
 * master's data into the same variables the local sensors would, and raises
 * the INOP when it goes stale.
 */
void RB09_Slave_Loop(RB02_Status *status)
{
    // The received fields come from this copy. slave-> is only for the loop's own:
    // lastYaw, lastYawTick and qnhChanged
    RB09_SlaveData *slave = &status->slaveData;
    portENTER_CRITICAL(&receivedMux);
    RB09_SlaveData in = *slave;
    portEXIT_CRITICAL(&receivedMux);
    int64_t now = esp_timer_get_time();

    if (is_fresh(in.attitudeTick, now, RB09_SLAVE_ATTITUDE_TIMEOUT_US))
    {
        AttitudeRoll = in.roll;
        AttitudePitch = in.pitch;
        AttitudeYaw = in.yaw;
        // Filtered and panel aligned by the master; they also stand in for the
        // raw readings, which the turn coordinator ball uses
        AccelFiltered = in.accel;
        Accel = in.accel;
        GyroFiltered = in.gyro;
        Gyro = in.gyro;
        // The master's G-meter logic, on the master's acceleration
        getGFactor();
        // The master's own turn rate when it sends one. Otherwise as
        // getAttitude() in QMI8658.c and at the same loop rate, so the turn
        // rate is smoothed over the same time as on the master
        if (in.turnRatePresent)
        {
            AttitudeYawDegreePerSecond = in.turnRate;
        }
        else if (slave->lastYawTick != 0 && now > slave->lastYawTick)
        {
            float elapsed = (now - slave->lastYawTick) / 1000000.0;
            float yaw_rate_dps = unwrapAngle(slave->lastYaw, AttitudeYaw) / elapsed;
            AttitudeYawDegreePerSecond = RB09_YAW_RATE_SMOOTHING_ALPHA * yaw_rate_dps + (1.0f - RB09_YAW_RATE_SMOOTHING_ALPHA) * AttitudeYawDegreePerSecond;
        }
        slave->lastYaw = AttitudeYaw;
        slave->lastYawTick = now;
        // Before Operative_Attitude: a display that finds it set gets this attitude
        RB02_Attitude_Publish((uint32_t)(in.attitudeTick / 1000), 1);
        Operative_Attitude = 1;
    }
    else
    {
        // A frozen attitude must not look live. On reconnection the turn rate
        // restarts rather than differentiating across the gap.
        slave->lastYawTick = 0;
        Operative_Attitude = 0;
        RB02_Attitude_Publish((uint32_t)(in.attitudeTick / 1000), 0);
    }

    // No altitude without both pressure and QNH
    if (is_fresh(in.airTick, now, RB09_SLAVE_AIR_TIMEOUT_US) == 0 ||
        RB09_PRESENT(in.airPresent, RB09_RBAIR_PRESSURE) == 0 ||
        RB09_PRESENT(in.airPresent, RB09_RBAIR_QNH) == 0)
    {
        Operative_BMP280 = 0;
        return;
    }
    float qnh = in.qnhInHg * 33.8639;
    float pressure = in.pressureInHg * 3386.39;
    // Same as Get_BMP280(): Altimeter is *100 feet, ISA pressure altitude, and
    // the same plausibility, checked before anything is converted to int.
    // 1.7.3 No 12,000 ft ceiling any more, which Get_BMP280() dropped in 1.1.6.
    // The QNH bounds are the recorded sea level extremes with margin.
    int32_t AltimeterNew = 0;
    if (qnh < 850 || qnh > 1100 || RB02_BarometerAltitude(pressure, qnh, &AltimeterNew) == 0)
    {
        Operative_BMP280 = 0;
        return;
    }
    // An hPa setting crossed the wire in inHg: snap it back to 0.001 hPa so 1015
    // does not arrive as 1014.9999, which the QNH labels truncate to 1014.
    // In range by now, so the cast is safe.
    qnh = (int32_t)(qnh * 1000 + 0.5f) / 1000.0f;
    if (qnh != QNH)
    {
        // The master owns QNH: a local or automatic setting would only fight it
        QNH = qnh;
        status->settingsAutoQNH = 0;
        slave->qnhChanged = 1;
    }
    // Rounded, as the inHg on the wire is a fraction of a Pa off and truncating
    // would read 102966 as 102965. Positive after the range check.
    bmp280Pressure = pressure + 0.5f;
    Altimeter = AltimeterNew;
    // Variometer is 0.01 Feet/Second
    Variometer = in.variometerFeetMin * 100.0 / 60.0;
    if (RB09_PRESENT(in.airPresent, RB09_RBAIR_OAT))
    {
        bmp280Temperature = in.outsideTemperature * 100;
    }
    Operative_BMP280 = 1;
}

/**
 * The master's indicated air speed in km/h * 10, as the speed tick wants it.
 * Returns 0 when the master sends none or it is stale; kmh10 may be NULL.
 */
uint8_t RB09_Slave_AirspeedKmh10(const RB09_SlaveData *slave, int *kmh10)
{
    portENTER_CRITICAL(&receivedMux);
    float speed = slave->indicatedAirSpeedKmh;
    uint8_t present = slave->airPresent;
    int64_t tick = slave->airTick;
    portEXIT_CRITICAL(&receivedMux);
    if (RB09_PRESENT(present, RB09_RBAIR_IAS) == 0 ||
        is_fresh(tick, esp_timer_get_time(), RB09_SLAVE_AIR_TIMEOUT_US) == 0)
        return 0;
    if (kmh10 != NULL)
        *kmh10 = speed * 10;
    return 1;
}
#endif
#endif
