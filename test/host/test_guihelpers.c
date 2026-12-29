/*
 * Unit tests for the pure helpers in main/RB/RB02_GUIHelpers.c:
 * NMEA coordinate conversion, NMEA checksum, QNH suggestion, model string,
 * ISA pressure altitude, the $RBDSP device status sentence.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <stdint.h>
#include "unity.h"
#include "RB02_GUIHelpers.h"
#include "RB02_Navigator.h"

/* Not exported by any header; RB02.c declares it locally the same way. */
const char *RB_Generate_ModelString(char *buffer, size_t bufferSize);

void setUp(void) {}
void tearDown(void) {}

/* ---- nmea_to_decimal ---------------------------------------------------- */

void test_nmea_to_decimal_latitude(void)
{
    /* 4311.11936 = 43 deg 11.11936 min */
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 43.185323f, nmea_to_decimal(4311.11936f));
}

void test_nmea_to_decimal_longitude_with_leading_zero(void)
{
    /* 01207.5 = 12 deg 7.5 min (leading zero is meaningless once numeric) */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 12.125f, nmea_to_decimal(1207.5f));
}

void test_nmea_to_decimal_zero(void)
{
    TEST_ASSERT_EQUAL_FLOAT(0.0f, nmea_to_decimal(0.0f));
}

void test_nmea_to_decimal_whole_degrees(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 45.0f, nmea_to_decimal(4500.0f));
}

/* ---- nmeaChecksum ------------------------------------------------------- */

void test_checksum_classic_gga_example(void)
{
    TEST_ASSERT_EQUAL_HEX8(0x47,
        nmeaChecksum("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47"));
}

void test_checksum_classic_rmc_example(void)
{
    TEST_ASSERT_EQUAL_HEX8(0x6A,
        nmeaChecksum("$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A"));
}

void test_checksum_leading_dollar_is_optional(void)
{
    TEST_ASSERT_EQUAL_HEX8(nmeaChecksum("$GPGGA,1,2"), nmeaChecksum("GPGGA,1,2"));
}

void test_checksum_stops_at_star(void)
{
    /* Bytes after '*' (the transmitted checksum) must not be folded in */
    TEST_ASSERT_EQUAL_HEX8(nmeaChecksum("GPGGA,1,2"), nmeaChecksum("GPGGA,1,2*FF"));
}

void test_checksum_stops_at_line_ending(void)
{
    TEST_ASSERT_EQUAL_HEX8(nmeaChecksum("GPGGA,1,2"), nmeaChecksum("GPGGA,1,2\r\n"));
    TEST_ASSERT_EQUAL_HEX8(nmeaChecksum("GPGGA,1,2"), nmeaChecksum("GPGGA,1,2\n"));
}

void test_checksum_null_and_empty(void)
{
    TEST_ASSERT_EQUAL_HEX8(0, nmeaChecksum(NULL));
    TEST_ASSERT_EQUAL_HEX8(0, nmeaChecksum(""));
    TEST_ASSERT_EQUAL_HEX8(0, nmeaChecksum("$"));
}

/* ---- RB02_SuggestedQNH -------------------------------------------------- */

void test_qnh_zero_gps_altitude_returns_standard(void)
{
    /* No GPS altitude -> no basis for a suggestion -> ISA standard */
    TEST_ASSERT_EQUAL_UINT16(1013, RB02_SuggestedQNH(0.0f, 95000));
    TEST_ASSERT_EQUAL_UINT16(1013, RB02_SuggestedQNH(0.0005f, 95000));
    TEST_ASSERT_EQUAL_UINT16(1013, RB02_SuggestedQNH(-0.0005f, 95000));
}

void test_qnh_standard_atmosphere_near_sea_level(void)
{
    /* ~300 m in ISA: 97.8 kPa static pressure -> QNH ~1013 */
    TEST_ASSERT_UINT16_WITHIN(2, 1013, RB02_SuggestedQNH(300.0f, 97800));
}

void test_qnh_standard_atmosphere_at_1000m(void)
{
    /* ISA at 1000 m: 89.9 kPa. The inverse ISA law is exact: no tolerance */
    TEST_ASSERT_EQUAL_UINT16(1013, RB02_SuggestedQNH(1000.0f, 89875));
}

void test_qnh_standard_atmosphere_at_altitude(void)
{
    /* 3,000 m and 5,000 m on a standard day, where the former linear table was
     * several hPa off */
    TEST_ASSERT_EQUAL_UINT16(1013, RB02_SuggestedQNH(3000.0f, 70097));
    TEST_ASSERT_EQUAL_UINT16(1013, RB02_SuggestedQNH(5000.0f, 54005));
}

/* With the suggested QNH set, the altimeter reads the GPS altitude: the
 * suggestion is whole hPa, so within half an hPa, about 15 ft low down */
void test_qnh_suggestion_makes_the_altimeter_read_gps(void)
{
    static const float qnhs[] = {980.0f, 1013.25f, 1040.0f};
    for (unsigned q = 0; q < sizeof(qnhs) / sizeof(qnhs[0]); q++)
        for (float meters = 100; meters <= 4000; meters += 300)
        {
            float feet = meters * 3.28084f;
            int32_t pressure = (int32_t)(qnhs[q] * 100 * pow(1 - feet / 145366.45, 1 / 0.190284));
            uint16_t qnh = RB02_SuggestedQNH(meters, pressure);
            int32_t altimeter = 0;
            TEST_ASSERT_EQUAL_UINT8(1, RB02_BarometerAltitude(pressure, qnh, &altimeter));
            TEST_ASSERT_INT32_WITHIN(2000, (int32_t)(feet * 100), altimeter); /* 20 ft */
        }
}

void test_qnh_impossible_inputs_return_standard(void)
{
    TEST_ASSERT_EQUAL_UINT16(1013, RB02_SuggestedQNH(50000.0f, 95000)); /* above the ISA model */
    TEST_ASSERT_EQUAL_UINT16(1013, RB02_SuggestedQNH(300.0f, 0));
    TEST_ASSERT_EQUAL_UINT16(1013, RB02_SuggestedQNH(300.0f, -5));
    TEST_ASSERT_EQUAL_UINT16(1013, RB02_SuggestedQNH(NAN, 95000));
}

void test_qnh_increases_with_static_pressure(void)
{
    uint16_t low  = RB02_SuggestedQNH(500.0f, 94000);
    uint16_t high = RB02_SuggestedQNH(500.0f, 96000);
    TEST_ASSERT_GREATER_THAN_UINT16(low, high);
}

void test_qnh_increases_with_altitude_at_same_pressure(void)
{
    uint16_t low  = RB02_SuggestedQNH(200.0f, 95000);
    uint16_t high = RB02_SuggestedQNH(800.0f, 95000);
    TEST_ASSERT_GREATER_THAN_UINT16(low, high);
}

/* ---- RB02_CheckfileExists ----------------------------------------------- */

void test_checkfile_missing_returns_zero(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, RB02_CheckfileExists("/nonexistent/rb-host-test/file.txt"));
}

void test_checkfile_existing_returns_one(void)
{
    char path[] = "/tmp/rb02_checkfile_XXXXXX";
    int fd = mkstemp(path);
    TEST_ASSERT_TRUE_MESSAGE(fd >= 0, "mkstemp failed");
    close(fd);

    TEST_ASSERT_EQUAL_UINT8(1, RB02_CheckfileExists(path));

    unlink(path);
    TEST_ASSERT_EQUAL_UINT8(0, RB02_CheckfileExists(path));
}

/* ---- RB_Generate_ModelString -------------------------------------------- */

void test_model_string_is_terminated_and_fits(void)
{
    char buf[32];
    memset(buf, 'X', sizeof(buf));
    const char *r = RB_Generate_ModelString(buf, sizeof(buf));

    TEST_ASSERT_EQUAL_PTR(buf, r);
    TEST_ASSERT_LESS_THAN_size_t(sizeof(buf), strlen(buf));
}

void test_model_string_uses_only_known_feature_letters(void)
{
    char buf[32];
    RB_Generate_ModelString(buf, sizeof(buf));
    for (const char *p = buf; *p; p++)
        TEST_ASSERT_NOT_NULL_MESSAGE(strchr("TMVIAEGUFBD", *p), "unexpected feature letter");
}

void test_model_string_has_no_duplicate_letters(void)
{
    char buf[32];
    RB_Generate_ModelString(buf, sizeof(buf));
    for (const char *p = buf; *p; p++)
        TEST_ASSERT_NULL_MESSAGE(strchr(p + 1, *p), "duplicate feature letter");
}

void test_model_string_reflects_active_build_flags(void)
{
    /* Checked against whatever main/RB/BuildMachine.h currently selects. */
    char buf[32];
    RB_Generate_ModelString(buf, sizeof(buf));
#ifdef RB_02_DISPLAY_TOUCH
    TEST_ASSERT_NOT_NULL(strchr(buf, 'T'));
#else
    TEST_ASSERT_NULL(strchr(buf, 'T'));
#endif
#ifdef RB02_ESP_BLUETOOTH
    TEST_ASSERT_NOT_NULL(strchr(buf, 'B'));
#else
    TEST_ASSERT_NULL(strchr(buf, 'B'));
#endif
#ifdef RB_ENABLE_GPS
    TEST_ASSERT_NOT_NULL(strchr(buf, 'G'));
#else
    TEST_ASSERT_NULL(strchr(buf, 'G'));
#endif
}

void test_model_string_is_deterministic(void)
{
    char a[32], b[32];
    RB_Generate_ModelString(a, sizeof(a));
    RB_Generate_ModelString(b, sizeof(b));
    TEST_ASSERT_EQUAL_STRING(a, b);
}

/* ---- Variometer units (0.01 ft/s -> ft/min) and needle clamp ---- */
void test_vario_feet_min_converts_hundredths_of_ft_per_s(void)
{
    TEST_ASSERT_EQUAL_INT32(0, RB02_VariometerFeetMin(0));
    TEST_ASSERT_EQUAL_INT32(600, RB02_VariometerFeetMin(1000));   /* 10 ft/s */
    TEST_ASSERT_EQUAL_INT32(-600, RB02_VariometerFeetMin(-1000));
    TEST_ASSERT_EQUAL_INT32(500, RB02_VariometerFeetMin(833));    /* RB09: 500 fpm * 100/60 */
}

void test_vario_needle_matches_face_inside_range(void)
{
    /* face: 1000 ft/min = 90 deg = 900 tenths */
    TEST_ASSERT_EQUAL_INT16(900, RB02_VariometerNeedleAngle(1000 * 100 / 60 + 1));
    TEST_ASSERT_EQUAL_INT16(-900, RB02_VariometerNeedleAngle(-(1000 * 100 / 60 + 1)));
    TEST_ASSERT_EQUAL_INT16(0, RB02_VariometerNeedleAngle(0));
}

void test_vario_needle_pegs_instead_of_wrapping(void)
{
    /* 3000 ft/min would be 270 deg, i.e. pointing at the sink side */
    TEST_ASSERT_EQUAL_INT16(RB02_VARIO_NEEDLE_PEG, RB02_VariometerNeedleAngle(3000 * 100 / 60));
    TEST_ASSERT_EQUAL_INT16(-RB02_VARIO_NEEDLE_PEG, RB02_VariometerNeedleAngle(-3000 * 100 / 60));
    TEST_ASSERT_EQUAL_INT16(RB02_VARIO_NEEDLE_PEG, RB02_VariometerNeedleAngle(INT32_MAX));
    TEST_ASSERT_EQUAL_INT16(-RB02_VARIO_NEEDLE_PEG, RB02_VariometerNeedleAngle(INT32_MIN));
}

/* ---- Turn coordinator ---- */
void test_turn_standard_rate_on_the_2_min_mark(void)
{
    /* $RBATT field 18 is positive turning left: left wing down, counterclockwise */
    TEST_ASSERT_EQUAL_INT16(-RB02_TURN_STANDARD_RATE_ANGLE, RB02_TurnCoordinatorAngle(3.0f));
    TEST_ASSERT_EQUAL_INT16(RB02_TURN_STANDARD_RATE_ANGLE, RB02_TurnCoordinatorAngle(-3.0f));
    TEST_ASSERT_EQUAL_INT16(0, RB02_TurnCoordinatorAngle(0.0f));
    /* half standard rate, linear */
    TEST_ASSERT_EQUAL_INT16(-94, RB02_TurnCoordinatorAngle(1.5f));
    TEST_ASSERT_EQUAL_INT16(94, RB02_TurnCoordinatorAngle(-1.5f));
}

void test_turn_pegs_at_twice_standard_rate(void)
{
    TEST_ASSERT_EQUAL_INT16(-2 * RB02_TURN_STANDARD_RATE_ANGLE, RB02_TurnCoordinatorAngle(6.0f));
    TEST_ASSERT_EQUAL_INT16(-2 * RB02_TURN_STANDARD_RATE_ANGLE, RB02_TurnCoordinatorAngle(2048.0f));
    TEST_ASSERT_EQUAL_INT16(2 * RB02_TURN_STANDARD_RATE_ANGLE, RB02_TurnCoordinatorAngle(-2048.0f));
    TEST_ASSERT_EQUAL_INT16(-2 * RB02_TURN_STANDARD_RATE_ANGLE, RB02_TurnCoordinatorAngle(INFINITY));
    TEST_ASSERT_EQUAL_INT16(2 * RB02_TURN_STANDARD_RATE_ANGLE, RB02_TurnCoordinatorAngle(-INFINITY));
}

void test_turn_unknown_rate_is_wings_level(void)
{
    TEST_ASSERT_EQUAL_INT16(0, RB02_TurnCoordinatorAngle(NAN));
}

/* ---- Barometer plausibility ---- */
void test_baro_plausible_above_12000_ft(void)
{
    /* ~15,000 ft: 572 hPa; ~25,000 ft: 376 hPa */
    TEST_ASSERT_EQUAL_UINT8(1, RB02_BarometerPlausible(57200, 1500000));
    TEST_ASSERT_EQUAL_UINT8(1, RB02_BarometerPlausible(37600, 2500000));
}

void test_baro_implausible_outside_sensor_range(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, RB02_BarometerPlausible(0, 3039750));
    TEST_ASSERT_EQUAL_UINT8(0, RB02_BarometerPlausible(29999, 2139000));
    TEST_ASSERT_EQUAL_UINT8(0, RB02_BarometerPlausible(110001, 0));
}

void test_baro_keeps_minus_1000_ft_floor(void)
{
    TEST_ASSERT_EQUAL_UINT8(1, RB02_BarometerPlausible(104600, -99000));
    TEST_ASSERT_EQUAL_UINT8(0, RB02_BarometerPlausible(104700, -100030));
}

/* ---- ISA pressure altitude ------------------------------------------------ */

/* Pressure in Pa at each altitude, 145366.45 ft * (1 - (P / QNH)^0.190284)
 * solved for P: the table every altimeter is built to */
static const struct { float qnh; int32_t feet; int32_t pressure; } ISA[] = {
    {1013.25f, 0, 101325},    {1013.25f, 1000, 97715},  {1013.25f, 3000, 90808},
    {1013.25f, 5000, 84301},  {1013.25f, 10000, 69670}, {1013.25f, 15000, 57168},
    {1013.25f, 20000, 46547}, {980.0f, 0, 98000},       {980.0f, 3000, 87828},
    {980.0f, 10000, 67384},   {980.0f, 20000, 45019},   {1040.0f, 0, 104000},
    {1040.0f, 3000, 93205},   {1040.0f, 10000, 71510},  {1040.0f, 20000, 47776},
};

void test_pressure_altitude_follows_the_isa_table(void)
{
    for (unsigned i = 0; i < sizeof(ISA) / sizeof(ISA[0]); i++)
    {
        char msg[48];
        snprintf(msg, sizeof(msg), "%ld ft at QNH %.2f", (long)ISA[i].feet, ISA[i].qnh);
        /* within 1 ft: the table's pressure is rounded to 1 Pa, under 1 ft */
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(100, ISA[i].feet * 100.0f,
                                         RB02_PressureAltitude(ISA[i].pressure, ISA[i].qnh), msg);
        int32_t altimeter = 0;
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(1, RB02_BarometerAltitude(ISA[i].pressure, ISA[i].qnh, &altimeter), msg);
        TEST_ASSERT_INT32_WITHIN_MESSAGE(100, ISA[i].feet * 100, altimeter, msg);
    }
}

/* The former straight 30 ft/hPa: 155 ft high at 3,000 ft, 504 ft low at
 * 10,000 ft. Kept apart so a return to it names itself. */
void test_pressure_altitude_is_not_30_ft_per_hpa(void)
{
    int32_t altimeter = 0;
    RB02_BarometerAltitude(90808, 1013.25f, &altimeter);
    TEST_ASSERT_INT32_WITHIN(100, 300000, altimeter);
    RB02_BarometerAltitude(69670, 1013.25f, &altimeter);
    TEST_ASSERT_INT32_WITHIN(100, 1000000, altimeter);
}

void test_pressure_altitude_rejects_non_positive_inputs(void)
{
    TEST_ASSERT_TRUE(isnan(RB02_PressureAltitude(0, 1013)));
    TEST_ASSERT_TRUE(isnan(RB02_PressureAltitude(-1, 1013)));
    TEST_ASSERT_TRUE(isnan(RB02_PressureAltitude(101325, 0)));
    TEST_ASSERT_TRUE(isnan(RB02_PressureAltitude(NAN, 1013)));
    TEST_ASSERT_TRUE(isnan(RB02_PressureAltitude(101325, NAN)));
}

/* Rejected samples leave the altimeter alone; no float reaches an int out of
 * range (UBSan) */
void test_barometer_altitude_rejects_implausible_samples(void)
{
    static const float cases[][2] = {
        {29999, 1013},  {110001, 1013}, {0, 1013},       {NAN, 1013}, {INFINITY, 1013},
        {3.4e10f, 1013}, {-3.4e10f, 1013}, {101325, 0},  {101325, -1013}, {101325, NAN},
        {105100, 1013}, /* -1,000 ft floor */
        {101325, 1e-30f}, /* altitude far past int32 */
    };
    for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        int32_t altimeter = 4242;
        TEST_ASSERT_EQUAL_UINT8(0, RB02_BarometerAltitude(cases[i][0], cases[i][1], &altimeter));
        TEST_ASSERT_EQUAL_INT32(4242, altimeter);
    }
}

/* No ceiling: the BMP280's own 300 hPa floor is about 30,000 ft */
void test_barometer_altitude_has_no_12000_ft_ceiling(void)
{
    int32_t altimeter = 0;
    TEST_ASSERT_EQUAL_UINT8(1, RB02_BarometerAltitude(57168, 1013.25f, &altimeter));
    TEST_ASSERT_INT32_WITHIN(100, 1500000, altimeter);
    TEST_ASSERT_EQUAL_UINT8(1, RB02_BarometerAltitude(30000, 1013.25f, &altimeter));
    TEST_ASSERT_INT32_WITHIN(1000, 3005274, altimeter);
}

void test_ch32_battery_volts_scale(void)
{
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.0f, RB02_CH32BatteryVolts(0));
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 9.9f, RB02_CH32BatteryVolts(1023));
    // A 3.7 V cell reads 3.7 / 3 = 1.233 V at the ADC, raw 382
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 3.70f, RB02_CH32BatteryVolts(382));
}

void test_ch32_battery_volts_clamps_out_of_range_raw(void)
{
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 9.9f, RB02_CH32BatteryVolts(0xFFFF));
}

/* ---- $RBDSP device status ----------------------------------------------- */

static RB02_DeviceStatus example_status(void)
{
    RB02_DeviceStatus s = {
        .productLine = 2, .displaySize = 28, .version = "1.7.4", .model = "TMI",
        .macId = 0xF412FA9C1E20ULL, .licenseType = 0, .licenseStatus = 0,
        .uptimeSeconds = 3600, .resetReason = 1, .supplyVolts = 12.31f,
        .screen = "ATT", .operative = 0x07, .minFreeHeap = 183420, .sdFreeMiB = 29812,
        .protocolVersion = RB02_DEVICE_PROTOCOL_VERSION, .commandGroups = 0,
        .chip = "esp32s3", .image = "RB-02-TOUCH-30hz-GPS-2.8-20MHz",
    };
    return s;
}

static int count_fields(const char *s)
{
    int n = 1;
    for (; *s; s++)
        if (*s == ',')
            n++;
    return n;
}

void test_device_status_matches_documented_example(void)
{
    char buf[RB02_DEVICE_STATUS_SIZE];
    RB02_DeviceStatus s = example_status();
    int n = RB02_FormatDeviceStatus(buf, sizeof(buf), &s);
    TEST_ASSERT_EQUAL_STRING("$RBDSP,2,28,1.7.4,TMI,F412FA9C1E20,0,0,3600,1,12.31,ATT,7,183420,29812,1,0,esp32s3,"
                             "RB-02-TOUCH-30hz-GPS-2.8-20MHz", buf);
    TEST_ASSERT_EQUAL_INT((int)strlen(buf), n);
}

/* Covers: RBP-008-10. The lines of rb-platform docs/rbp-008/interfaces.md, A */
static void assert_wire(const char *expected, const RB02_DeviceStatus *s)
{
    char buf[RB02_DEVICE_STATUS_SIZE];
    char line[RB02_DEVICE_STATUS_SIZE + 4];
    RB02_FormatDeviceStatus(buf, sizeof(buf), s);
    snprintf(line, sizeof(line), "%s*%02X", buf, nmeaChecksum(buf));
    TEST_ASSERT_EQUAL_STRING(expected, line);
}

void test_device_status_matches_the_shared_interface_lines(void)
{
    RB02_DeviceStatus s = example_status();
    s.version = "1.7.5";
    s.model = "TMIAGU";
    s.image = "RB-02-TOUCH-30hz-USB-2.8-20MHz";
    assert_wire("$RBDSP,2,28,1.7.5,TMIAGU,F412FA9C1E20,0,0,3600,1,12.31,ATT,7,183420,29812,"
                "1,0,esp32s3,RB-02-TOUCH-30hz-USB-2.8-20MHz*09", &s);
    s.commandGroups = 0x21F;
    assert_wire("$RBDSP,2,28,1.7.5,TMIAGU,F412FA9C1E20,0,0,3600,1,12.31,ATT,7,183420,29812,"
                "1,21F,esp32s3,RB-02-TOUCH-30hz-USB-2.8-20MHz*7C", &s);
}

/* Covers: RBP-008-10. A host of 1.7.4 reads fields 1 to 14 as before */
void test_device_status_keeps_the_174_sentence_first(void)
{
    static const char v174[] = "$RBDSP,2,28,1.7.4,TMI,F412FA9C1E20,0,0,3600,1,12.31,ATT,7,183420,29812";
    char buf[RB02_DEVICE_STATUS_SIZE];
    RB02_DeviceStatus s = example_status();
    RB02_FormatDeviceStatus(buf, sizeof(buf), &s);
    TEST_ASSERT_EQUAL_STRING_LEN(v174, buf, sizeof(v174) - 1);
    TEST_ASSERT_EQUAL_CHAR(',', buf[sizeof(v174) - 1]);
}

/* RB02.c drops a sentence whose length says it was cut */
void test_device_status_too_small_buffer_is_reported_not_overrun(void)
{
    char buf[80];
    memset(buf, 'Z', sizeof(buf));
    RB02_DeviceStatus s = example_status();
    int n = RB02_FormatDeviceStatus(buf, 64, &s);
    TEST_ASSERT_GREATER_OR_EQUAL_INT(64, n);
    TEST_ASSERT_EQUAL_CHAR(0, buf[63]);
    for (int i = 64; i < 80; i++)
        TEST_ASSERT_EQUAL_CHAR('Z', buf[i]);
}

void test_device_status_keeps_the_hello_fields_first(void)
{
    /* The former $RB hello: line, display, version, model, MAC, licence type
       and status, in that order; status fields only ever come after them. */
    char buf[RB02_DEVICE_STATUS_SIZE];
    RB02_DeviceStatus s = example_status();
    RB02_FormatDeviceStatus(buf, sizeof(buf), &s);
    TEST_ASSERT_EQUAL_STRING_LEN("$RBDSP,2,28,1.7.4,TMI,F412FA9C1E20,0,0,", buf, 39);
    TEST_ASSERT_EQUAL_INT(19, count_fields(buf)); /* the name and 18 fields */
}

void test_device_status_missing_strings_leave_empty_fields(void)
{
    char buf[RB02_DEVICE_STATUS_SIZE];
    RB02_DeviceStatus s = example_status();
    s.version = NULL;
    s.model = NULL;
    s.screen = NULL;
    s.chip = NULL;
    s.image = NULL;
    s.supplyVolts = 0;
    s.sdFreeMiB = 0;
    RB02_FormatDeviceStatus(buf, sizeof(buf), &s);
    TEST_ASSERT_EQUAL_STRING("$RBDSP,2,28,,,F412FA9C1E20,0,0,3600,1,0.00,,7,183420,0,1,0,,", buf);
    TEST_ASSERT_EQUAL_INT(19, count_fields(buf));
}

void test_device_status_worst_case_fits_the_firmware_buffer(void)
{
    /* RB02.c formats into RB02_DEVICE_STATUS_SIZE bytes: a long git describe version, every
       feature letter and every number at its widest must still fit. */
    char model[50];
    memset(model, 'X', sizeof(model) - 1);
    model[sizeof(model) - 1] = 0;
    RB02_DeviceStatus s = {
        .productLine = 9, .displaySize = 40, .version = "1.7.4-123-gabcdef0-dirty", .model = model,
        .macId = 0xFFFFFFFFFFFFULL, .licenseType = 2, .licenseStatus = 2,
        .uptimeSeconds = 0xFFFFFFFFu, .resetReason = 15, .supplyVolts = 99.99f,
        .screen = "UNK", .operative = 0x0F, .minFreeHeap = 0xFFFFFFFFu, .sdFreeMiB = 0xFFFFFFFFu,
        .protocolVersion = 99, .commandGroups = 0xFFFFFFFFu, .chip = "esp32s3",
        .image = "RB-05-TOUCH-30hz-TRAFFIC-WIRED-USB-2.8-20MHz-public",
    };
    char buf[RB02_DEVICE_STATUS_SIZE];
    int n = RB02_FormatDeviceStatus(buf, sizeof(buf), &s);
    TEST_ASSERT_TRUE(n > 0 && n < (int)sizeof(buf) - 5); /* room for "*hh" */
}

void test_device_status_checksum_is_standard_nmea(void)
{
    char buf[RB02_DEVICE_STATUS_SIZE];
    RB02_DeviceStatus s = example_status();
    RB02_FormatDeviceStatus(buf, sizeof(buf), &s);
    uint8_t x = 0;
    for (const char *p = buf + 1; *p; p++)
        x ^= (uint8_t)*p;
    TEST_ASSERT_EQUAL_HEX8(x, nmeaChecksum(buf));
}

void test_device_status_due_first_then_every_10_s(void)
{
    int64_t last = 0;
    TEST_ASSERT_EQUAL_UINT8(1, RB02_DeviceStatusDue(2500000, &last)); /* the boot hello */
    TEST_ASSERT_EQUAL_UINT8(0, RB02_DeviceStatusDue(2600000, &last));
    TEST_ASSERT_EQUAL_UINT8(0, RB02_DeviceStatusDue(12499999, &last));
    TEST_ASSERT_EQUAL_UINT8(1, RB02_DeviceStatusDue(12500000, &last));
    TEST_ASSERT_EQUAL_INT64(12500000, last);
    /* A late tick does not make the next one early */
    TEST_ASSERT_EQUAL_UINT8(1, RB02_DeviceStatusDue(23000000, &last));
    TEST_ASSERT_EQUAL_UINT8(0, RB02_DeviceStatusDue(32999999, &last));
}

void test_device_status_due_at_time_zero_is_not_lost(void)
{
    int64_t last = 0;
    TEST_ASSERT_EQUAL_UINT8(1, RB02_DeviceStatusDue(0, &last));
    TEST_ASSERT_EQUAL_UINT8(0, RB02_DeviceStatusDue(100000, &last));
}

static void screen_codes_clear(void)
{
    for (int tab = 0; tab < RB02_SCREEN_CODES_MAX; tab++)
        RB02_ScreenCodeRegister((uint16_t)tab, NULL);
}

void test_screen_code_follows_the_registered_tab_not_the_enum(void)
{
    /* $RBDSP,2,17,...,TMVIAEGUF,...,ALT on the Advanced attitude screen:
       RB02.c sees ENABLE_VENDOR (Vendor.h) and adds the splash tab first,
       RB02_GUIHelpers.c did not, so its enum was one short. The codes are
       now registered in the order RB02.c creates the tabs. */
    static const char *const order[] = {"SPL", "EMS", "SPD", "AAT", "ALT", "ALD", "TRN", "TRK", "MAP",
                                        "VAR", "GMT", "CLK", "CHK", "SET", "VBR"};
    screen_codes_clear();
    for (int tab = 0; tab < (int)(sizeof(order) / sizeof(order[0])); tab++)
        RB02_ScreenCodeRegister((uint16_t)tab, order[tab]);
    TEST_ASSERT_EQUAL_STRING("AAT", RB02_ScreenCode(3));
    TEST_ASSERT_EQUAL_STRING("SPL", RB02_ScreenCode(0));
    TEST_ASSERT_EQUAL_STRING("VBR", RB02_ScreenCode(14));
    TEST_ASSERT_EQUAL_STRING("UNK", RB02_ScreenCode(15));
    screen_codes_clear();
}

void test_screen_code_unregistered_or_out_of_range_is_unk(void)
{
    screen_codes_clear();
    TEST_ASSERT_EQUAL_STRING("UNK", RB02_ScreenCode(0));
    /* Past the table: neither stored nor read */
    RB02_ScreenCodeRegister(RB02_SCREEN_CODES_MAX, "BAD");
    TEST_ASSERT_EQUAL_STRING("UNK", RB02_ScreenCode(RB02_SCREEN_CODES_MAX));
    TEST_ASSERT_EQUAL_STRING("UNK", RB02_ScreenCode(0xFFFF));
    RB02_ScreenCodeRegister(RB02_SCREEN_CODES_MAX - 1, "LST");
    TEST_ASSERT_EQUAL_STRING("LST", RB02_ScreenCode(RB02_SCREEN_CODES_MAX - 1));
    RB02_ScreenCodeRegister(RB02_SCREEN_CODES_MAX - 1, NULL);
    TEST_ASSERT_EQUAL_STRING("UNK", RB02_ScreenCode(RB02_SCREEN_CODES_MAX - 1));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_nmea_to_decimal_latitude);
    RUN_TEST(test_nmea_to_decimal_longitude_with_leading_zero);
    RUN_TEST(test_nmea_to_decimal_zero);
    RUN_TEST(test_nmea_to_decimal_whole_degrees);
    RUN_TEST(test_checksum_classic_gga_example);
    RUN_TEST(test_checksum_classic_rmc_example);
    RUN_TEST(test_checksum_leading_dollar_is_optional);
    RUN_TEST(test_checksum_stops_at_star);
    RUN_TEST(test_checksum_stops_at_line_ending);
    RUN_TEST(test_checksum_null_and_empty);
    RUN_TEST(test_qnh_zero_gps_altitude_returns_standard);
    RUN_TEST(test_qnh_standard_atmosphere_near_sea_level);
    RUN_TEST(test_qnh_standard_atmosphere_at_1000m);
    RUN_TEST(test_qnh_standard_atmosphere_at_altitude);
    RUN_TEST(test_qnh_suggestion_makes_the_altimeter_read_gps);
    RUN_TEST(test_qnh_impossible_inputs_return_standard);
    RUN_TEST(test_qnh_increases_with_static_pressure);
    RUN_TEST(test_qnh_increases_with_altitude_at_same_pressure);
    RUN_TEST(test_checkfile_missing_returns_zero);
    RUN_TEST(test_checkfile_existing_returns_one);
    RUN_TEST(test_model_string_is_terminated_and_fits);
    RUN_TEST(test_model_string_uses_only_known_feature_letters);
    RUN_TEST(test_model_string_has_no_duplicate_letters);
    RUN_TEST(test_model_string_reflects_active_build_flags);
    RUN_TEST(test_model_string_is_deterministic);
    RUN_TEST(test_vario_feet_min_converts_hundredths_of_ft_per_s);
    RUN_TEST(test_vario_needle_matches_face_inside_range);
    RUN_TEST(test_vario_needle_pegs_instead_of_wrapping);
    RUN_TEST(test_turn_standard_rate_on_the_2_min_mark);
    RUN_TEST(test_turn_pegs_at_twice_standard_rate);
    RUN_TEST(test_turn_unknown_rate_is_wings_level);
    RUN_TEST(test_baro_plausible_above_12000_ft);
    RUN_TEST(test_baro_implausible_outside_sensor_range);
    RUN_TEST(test_baro_keeps_minus_1000_ft_floor);
    RUN_TEST(test_pressure_altitude_follows_the_isa_table);
    RUN_TEST(test_pressure_altitude_is_not_30_ft_per_hpa);
    RUN_TEST(test_pressure_altitude_rejects_non_positive_inputs);
    RUN_TEST(test_barometer_altitude_rejects_implausible_samples);
    RUN_TEST(test_barometer_altitude_has_no_12000_ft_ceiling);
    RUN_TEST(test_ch32_battery_volts_scale);
    RUN_TEST(test_ch32_battery_volts_clamps_out_of_range_raw);
    RUN_TEST(test_device_status_matches_documented_example);
    RUN_TEST(test_device_status_matches_the_shared_interface_lines);
    RUN_TEST(test_device_status_keeps_the_174_sentence_first);
    RUN_TEST(test_device_status_too_small_buffer_is_reported_not_overrun);
    RUN_TEST(test_device_status_keeps_the_hello_fields_first);
    RUN_TEST(test_device_status_missing_strings_leave_empty_fields);
    RUN_TEST(test_device_status_worst_case_fits_the_firmware_buffer);
    RUN_TEST(test_device_status_checksum_is_standard_nmea);
    RUN_TEST(test_device_status_due_first_then_every_10_s);
    RUN_TEST(test_device_status_due_at_time_zero_is_not_lost);
    RUN_TEST(test_screen_code_follows_the_registered_tab_not_the_enum);
    RUN_TEST(test_screen_code_unregistered_or_out_of_range_is_unk);
    return UNITY_END();
}
