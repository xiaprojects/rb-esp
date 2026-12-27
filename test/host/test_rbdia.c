/*
 * Unit tests for the $RBDIA parser and store, main/RB/RB02_RBDia.c.
 *
 *   $RBDIA,<level>,<component>,<text>*hh   (rb-remote-sensor docs/protocol.md)
 *
 * level 0 info / 1 warning / 2 error, component 1 to 5 of [A-Z0-9], text up
 * to 62 characters, checksum mandatory. One row per component, last changed first,
 * RB02_RBDIA_COMPONENTS rows at most.
 */
#include <stdio.h>
#include <string.h>
#include "unity.h"
#include "RB02_RBDia.h"

static RB02_RBDiaLog dia;
static RB02_RBDiaEntry rows[RB02_RBDIA_COMPONENTS];

/* body is "$RBDIA,..." without checksum: appends a correct one */
static const char *sealed(const char *body)
{
    static char buf[256];
    uint8_t cs = 0;
    for (const char *p = body + 1; *p; p++)
        cs ^= (uint8_t)*p;
    snprintf(buf, sizeof(buf), "%s*%02X", body, cs);
    return buf;
}

static uint8_t parse_at(const char *s, int64_t now)
{
    return RB02_RBDia_Parse(&dia, (const uint8_t *)s, strlen(s), now);
}

static uint8_t parse(const char *s)
{
    return parse_at(s, 1000);
}

static int snapshot(void)
{
    return RB02_RBDia_Snapshot(&dia, rows, RB02_RBDIA_COMPONENTS, NULL);
}

void setUp(void)
{
    memset(&dia, 0, sizeof(dia));
    memset(rows, 0, sizeof(rows));
}

void tearDown(void) {}

void test_protocol_examples_are_stored(void)
{
    /* rb-remote-sensor docs/protocol.md, checksums computed independently */
    TEST_ASSERT_EQUAL_UINT8(1, parse("$RBDIA,2,ACC,not found*20"));
    TEST_ASSERT_EQUAL_UINT8(1, parse("$RBDIA,0,I2C,0x68 MPU-6500 (no compass)*08\r\n"));
    TEST_ASSERT_EQUAL_UINT8(1, parse("$RBDIA,1,ATT,none; settling; accelerometer 1.11 g*13"));
    TEST_ASSERT_EQUAL_INT(3, snapshot());
    TEST_ASSERT_EQUAL_STRING("ATT", rows[0].component);
    TEST_ASSERT_EQUAL_UINT8(RB02_RBDIA_WARNING, rows[0].level);
    TEST_ASSERT_EQUAL_STRING("none; settling; accelerometer 1.11 g", rows[0].text);
    TEST_ASSERT_EQUAL_STRING("I2C", rows[1].component);
    TEST_ASSERT_EQUAL_UINT8(RB02_RBDIA_INFO, rows[1].level);
    TEST_ASSERT_EQUAL_STRING("0x68 MPU-6500 (no compass)", rows[1].text);
    TEST_ASSERT_EQUAL_STRING("ACC", rows[2].component);
    TEST_ASSERT_EQUAL_UINT8(RB02_RBDIA_ERROR, rows[2].level);
    TEST_ASSERT_EQUAL_STRING("not found", rows[2].text);
}

void test_lowercase_checksum_digits(void)
{
    TEST_ASSERT_EQUAL_UINT8(1, parse("$RBDIA,1,EGT1,open*32"));
    TEST_ASSERT_EQUAL_UINT8(1, parse("$RBDIA,0,EGT1,reads again*06"));
    char s[64];
    strcpy(s, sealed("$RBDIA,1,MAG,axes very unequal"));
    for (char *p = strchr(s, '*'); *p; p++)
        if (*p >= 'A' && *p <= 'F')
            *p = (char)(*p - 'A' + 'a');
    TEST_ASSERT_EQUAL_UINT8(1, parse(s));
}

void test_a_component_keeps_its_latest_line_only(void)
{
    parse("$RBDIA,1,EGT1,open*32");
    parse(sealed("$RBDIA,0,SYS,started"));
    parse_at("$RBDIA,0,EGT1,reads again*06", 5000);
    TEST_ASSERT_EQUAL_INT(2, snapshot());
    TEST_ASSERT_EQUAL_STRING("EGT1", rows[0].component);
    TEST_ASSERT_EQUAL_STRING("reads again", rows[0].text);
    TEST_ASSERT_EQUAL_UINT8(RB02_RBDIA_INFO, rows[0].level);
    TEST_ASSERT_EQUAL_INT64(5000, rows[0].tickUs);
    TEST_ASSERT_EQUAL_STRING("SYS", rows[1].component);
}

void test_a_component_is_matched_whole(void)
{
    parse(sealed("$RBDIA,0,EGT1,a"));
    parse(sealed("$RBDIA,0,EGT,b"));
    parse(sealed("$RBDIA,0,EGT12,c"));
    TEST_ASSERT_EQUAL_INT(3, snapshot());
}

void test_memory_is_bounded_and_the_oldest_makes_way(void)
{
    char body[64];
    for (int i = 0; i < RB02_RBDIA_COMPONENTS + 3; i++)
    {
        snprintf(body, sizeof(body), "$RBDIA,0,C%d,line %d", i, i);
        TEST_ASSERT_EQUAL_UINT8(1, parse(sealed(body)));
    }
    TEST_ASSERT_EQUAL_INT(RB02_RBDIA_COMPONENTS, snapshot());
    /* Newest first: C10 down to C3; C0, C1, C2 made way */
    for (int i = 0; i < RB02_RBDIA_COMPONENTS; i++)
    {
        snprintf(body, sizeof(body), "C%d", RB02_RBDIA_COMPONENTS + 2 - i);
        TEST_ASSERT_EQUAL_STRING(body, rows[i].component);
    }
}

void test_a_refreshed_component_is_not_the_oldest(void)
{
    char body[64];
    for (int i = 0; i < RB02_RBDIA_COMPONENTS; i++)
    {
        snprintf(body, sizeof(body), "$RBDIA,0,C%d,x", i);
        parse(sealed(body));
    }
    parse(sealed("$RBDIA,2,C0,again")); /* C0 is newest now, C1 the oldest */
    parse(sealed("$RBDIA,0,NEW,y"));
    TEST_ASSERT_EQUAL_INT(RB02_RBDIA_COMPONENTS, snapshot());
    TEST_ASSERT_EQUAL_STRING("NEW", rows[0].component);
    TEST_ASSERT_EQUAL_STRING("C0", rows[1].component);
    for (int i = 0; i < RB02_RBDIA_COMPONENTS; i++)
        TEST_ASSERT_TRUE(strcmp(rows[i].component, "C1") != 0);
}

void test_bad_sentences_are_dropped(void)
{
    static const char *bad[] = {
        "$RBDIA,2,ACC,not found*21",        /* wrong checksum */
        "$RBDIA,2,ACC,not found",           /* no checksum */
        "$RBDIA,2,ACC,not found*",          /* checksum cut */
        "$RBDIA,2,ACC,not found*2",
        "$RBDIA,2,ACC,not found*G0",
        "$RBDIA,2,ACC,not fou",             /* line cut */
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, parse(bad[i]), bad[i]);
    /* Correct checksums, bad fields */
    static const char *badFields[] = {
        "$RBDIA,3,ACC,level 3",
        "$RBDIA,-1,ACC,negative level",
        "$RBDIA,,ACC,no level",
        "$RBDIA,01,ACC,two digit level",
        "$RBDIA,a,ACC,letter level",
        "$RBDIA,1,,no component",
        "$RBDIA,1,acc,lower case",
        "$RBDIA,1,ACCEL1,six characters",
        "$RBDIA,1,AC-C,dash",
        "$RBDIA,1,A C,blank",
        "$RBDIA,1,ACC,",                    /* empty text */
        "$RBDIA,1,ACC,   ",                 /* blank text */
        "$RBDIA,1,ACC",                     /* no text field */
        "$RBDIA,1",
        "$RBDIA,",
    };
    for (size_t i = 0; i < sizeof(badFields) / sizeof(badFields[0]); i++)
        TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, parse(sealed(badFields[i])), badFields[i]);
    TEST_ASSERT_EQUAL_INT(0, snapshot());
    TEST_ASSERT_EQUAL_UINT32(0, dia.version);
}

void test_long_text_is_cut_to_62(void)
{
    char body[160];
    strcpy(body, "$RBDIA,0,SYS,");
    size_t n = strlen(body);
    for (int i = 0; i < 80; i++)
        body[n + i] = (char)('a' + i % 26);
    body[n + 80] = '\0';
    TEST_ASSERT_EQUAL_UINT8(1, parse(sealed(body)));
    TEST_ASSERT_EQUAL_INT(1, snapshot());
    TEST_ASSERT_EQUAL_size_t(RB02_RBDIA_TEXT_MAX, strlen(rows[0].text));
    TEST_ASSERT_EQUAL_MEMORY(body + n, rows[0].text, RB02_RBDIA_TEXT_MAX);
}

void test_text_keeps_a_comma_and_drops_surrounding_blanks(void)
{
    TEST_ASSERT_EQUAL_UINT8(1, parse(sealed("$RBDIA,0,SYS,  loop 218 ms, max  ")));
    snapshot();
    TEST_ASSERT_EQUAL_STRING("loop 218 ms, max", rows[0].text);
}

void test_unprintable_bytes_are_replaced(void)
{
    TEST_ASSERT_EQUAL_UINT8(1, parse(sealed("$RBDIA,0,SYS,a\x01" "b\xC3\xA9")));
    snapshot();
    TEST_ASSERT_EQUAL_STRING("a?b??", rows[0].text);
}

void test_several_sentences_and_other_nmea_in_one_buffer(void)
{
    char buf[256];
    snprintf(buf, sizeof(buf), "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n"
                               "$RBDIA,2,ACC,not found*20\r\n$RBCYL,145,,138,140,612,,640,655*48\r\n"
                               "$RBDIA,9,ACC,bad level*00\r\n$RBDIA,1,EGT1,open*32\r\n");
    TEST_ASSERT_EQUAL_UINT8(2, parse(buf));
    TEST_ASSERT_EQUAL_INT(2, snapshot());
    TEST_ASSERT_EQUAL_STRING("EGT1", rows[0].component);
}

void test_input_is_bounded_by_len_not_nul(void)
{
    const char *s = "$RBDIA,2,ACC,not found*20";
    /* One byte short of the checksum: not a whole sentence */
    TEST_ASSERT_EQUAL_UINT8(0, RB02_RBDia_Parse(&dia, (const uint8_t *)s, strlen(s) - 1, 0));
    TEST_ASSERT_EQUAL_UINT8(0, RB02_RBDia_Parse(&dia, (const uint8_t *)s, 6, 0));
    TEST_ASSERT_EQUAL_UINT8(0, RB02_RBDia_Parse(&dia, (const uint8_t *)s, 0, 0));
    TEST_ASSERT_EQUAL_UINT8(1, RB02_RBDia_Parse(&dia, (const uint8_t *)s, strlen(s), 0));
}

void test_null_input(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, RB02_RBDia_Parse(NULL, (const uint8_t *)"$RBDIA", 6, 0));
    TEST_ASSERT_EQUAL_UINT8(0, RB02_RBDia_Parse(&dia, NULL, 6, 0));
}

void test_similar_names_are_not_matched(void)
{
    TEST_ASSERT_EQUAL_UINT8(0, parse(sealed("$RBDIAX,0,SYS,x")));
    TEST_ASSERT_EQUAL_UINT8(0, parse(sealed("$RBDI,0,SYS,x")));
}

void test_snapshot_reports_a_store_in_progress(void)
{
    parse(sealed("$RBDIA,0,SYS,x"));
    uint32_t version = 0;
    TEST_ASSERT_EQUAL_INT(1, RB02_RBDia_Snapshot(&dia, rows, RB02_RBDIA_COMPONENTS, &version));
    TEST_ASSERT_EQUAL_UINT32(2, version);
    dia.version++; /* as while RB02_RBDia_Parse() writes on another task */
    TEST_ASSERT_EQUAL_INT(-1, RB02_RBDia_Snapshot(&dia, rows, RB02_RBDIA_COMPONENTS, NULL));
}

void test_snapshot_into_fewer_rows_keeps_the_newest(void)
{
    parse(sealed("$RBDIA,0,A,1"));
    parse(sealed("$RBDIA,0,B,2"));
    parse(sealed("$RBDIA,0,C,3"));
    TEST_ASSERT_EQUAL_INT(2, RB02_RBDia_Snapshot(&dia, rows, 2, NULL));
    TEST_ASSERT_EQUAL_STRING("C", rows[0].component);
    TEST_ASSERT_EQUAL_STRING("B", rows[1].component);
}

void test_a_repeated_line_renews_its_age_not_its_place(void)
{
    /* A node repeats its report every 10 s */
    parse_at(sealed("$RBDIA,0,SYS,started"), 1000);
    parse_at("$RBDIA,1,EGT1,open*32", 2000);
    parse_at(sealed("$RBDIA,0,SYS,started"), 9000);
    TEST_ASSERT_EQUAL_INT(2, snapshot());
    TEST_ASSERT_EQUAL_STRING("EGT1", rows[0].component);
    TEST_ASSERT_EQUAL_STRING("SYS", rows[1].component);
    TEST_ASSERT_EQUAL_INT64(9000, rows[1].tickUs);
    TEST_ASSERT_EQUAL_INT64(1000, rows[1].changedUs);
    /* The same text at another level is a change */
    parse_at(sealed("$RBDIA,2,SYS,started"), 9500);
    snapshot();
    TEST_ASSERT_EQUAL_STRING("SYS", rows[0].component);
    TEST_ASSERT_EQUAL_INT64(9500, rows[0].changedUs);
}

void test_a_repeating_component_does_not_make_way(void)
{
    char body[64];
    for (int i = 0; i < RB02_RBDIA_COMPONENTS; i++)
    {
        snprintf(body, sizeof(body), "$RBDIA,0,C%d,x", i);
        parse(sealed(body));
    }
    parse(sealed("$RBDIA,0,C0,x")); /* still heard: C1 is the silent one */
    parse(sealed("$RBDIA,0,NEW,y"));
    TEST_ASSERT_EQUAL_INT(RB02_RBDIA_COMPONENTS, snapshot());
    int c0 = 0;
    for (int i = 0; i < RB02_RBDIA_COMPONENTS; i++)
    {
        c0 += strcmp(rows[i].component, "C0") == 0;
        TEST_ASSERT_TRUE(strcmp(rows[i].component, "C1") != 0);
    }
    TEST_ASSERT_EQUAL_INT(1, c0);
}

void test_append_keeps_the_last_lines_of_one_component(void)
{
    char text[32];
    for (int i = 0; i < RB02_RBDIA_COMPONENTS + 3; i++)
    {
        snprintf(text, sizeof(text), "line %d", i);
        RB02_RBDia_Append(&dia, RB02_RBDIA_INFO, "MAIN", text, i);
    }
    TEST_ASSERT_EQUAL_INT(RB02_RBDIA_COMPONENTS, snapshot());
    for (int i = 0; i < RB02_RBDIA_COMPONENTS; i++)
    {
        snprintf(text, sizeof(text), "line %d", RB02_RBDIA_COMPONENTS + 2 - i);
        TEST_ASSERT_EQUAL_STRING(text, rows[i].text);
    }
}

void test_append_joins_only_consecutive_repeats(void)
{
    RB02_RBDia_Append(&dia, RB02_RBDIA_WARNING, "BLE", "failed", 1);
    RB02_RBDia_Append(&dia, RB02_RBDIA_WARNING, "BLE", "failed", 2);
    TEST_ASSERT_EQUAL_INT(1, snapshot());
    TEST_ASSERT_EQUAL_INT64(2, rows[0].tickUs);
    RB02_RBDia_Append(&dia, RB02_RBDIA_INFO, "BLE", "found", 3);
    RB02_RBDia_Append(&dia, RB02_RBDIA_WARNING, "BLE", "failed", 4);
    TEST_ASSERT_EQUAL_INT(3, snapshot());
}

void test_append_bounds_its_input(void)
{
    char text[200];
    memset(text, 'a', sizeof(text) - 1);
    text[sizeof(text) - 1] = '\0';
    RB02_RBDia_Append(&dia, 9, "TOOLONG", text, 0);
    RB02_RBDia_Append(&dia, 0, "MAIN", "a\x01\xC3", 1);
    RB02_RBDia_Append(NULL, 0, "MAIN", "x", 0);
    RB02_RBDia_Append(&dia, 0, NULL, "x", 0);
    RB02_RBDia_Append(&dia, 0, "MAIN", NULL, 0);
    TEST_ASSERT_EQUAL_INT(2, snapshot());
    TEST_ASSERT_EQUAL_STRING("a??", rows[0].text);
    TEST_ASSERT_EQUAL_STRING("TOOLO", rows[1].component);
    TEST_ASSERT_EQUAL_size_t(RB02_RBDIA_TEXT_MAX, strlen(rows[1].text));
    TEST_ASSERT_EQUAL_UINT8(RB02_RBDIA_ERROR, rows[1].level);
}

void test_both_logs_in_one_list_by_time_of_change(void)
{
    static RB02_RBDiaLog device;
    static RB02_RBDiaEntry both[2 * RB02_RBDIA_COMPONENTS];
    char text[64];
    memset(&device, 0, sizeof(device));
    TEST_ASSERT_EQUAL_INT(0, RB02_RBDia_SnapshotBoth(&dia, &device, both));
    for (int i = 0; i < RB02_RBDIA_COMPONENTS; i++)
    {
        snprintf(text, sizeof(text), "%d", 2 * i);
        RB02_RBDia_Append(&device, 0, "MAIN", text, 2 * i);
        snprintf(text, sizeof(text), "$RBDIA,0,C%d,%d", i, 2 * i + 1);
        parse_at(sealed(text), 2 * i + 1);
    }
    parse_at(sealed("$RBDIA,0,C0,1"), 100); /* a repeat: stays in its place */
    TEST_ASSERT_EQUAL_INT(2 * RB02_RBDIA_COMPONENTS, RB02_RBDia_SnapshotBoth(&dia, &device, both));
    for (int i = 0; i < 2 * RB02_RBDIA_COMPONENTS; i++)
    {
        snprintf(text, sizeof(text), "%d", 2 * RB02_RBDIA_COMPONENTS - 1 - i);
        TEST_ASSERT_EQUAL_STRING(text, both[i].text);
    }
    device.version++; /* a line being stored */
    TEST_ASSERT_EQUAL_INT(-1, RB02_RBDia_SnapshotBoth(&dia, &device, both));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_protocol_examples_are_stored);
    RUN_TEST(test_lowercase_checksum_digits);
    RUN_TEST(test_a_component_keeps_its_latest_line_only);
    RUN_TEST(test_a_component_is_matched_whole);
    RUN_TEST(test_memory_is_bounded_and_the_oldest_makes_way);
    RUN_TEST(test_a_refreshed_component_is_not_the_oldest);
    RUN_TEST(test_bad_sentences_are_dropped);
    RUN_TEST(test_long_text_is_cut_to_62);
    RUN_TEST(test_text_keeps_a_comma_and_drops_surrounding_blanks);
    RUN_TEST(test_unprintable_bytes_are_replaced);
    RUN_TEST(test_several_sentences_and_other_nmea_in_one_buffer);
    RUN_TEST(test_input_is_bounded_by_len_not_nul);
    RUN_TEST(test_null_input);
    RUN_TEST(test_similar_names_are_not_matched);
    RUN_TEST(test_snapshot_reports_a_store_in_progress);
    RUN_TEST(test_snapshot_into_fewer_rows_keeps_the_newest);
    RUN_TEST(test_a_repeated_line_renews_its_age_not_its_place);
    RUN_TEST(test_a_repeating_component_does_not_make_way);
    RUN_TEST(test_append_keeps_the_last_lines_of_one_component);
    RUN_TEST(test_append_joins_only_consecutive_repeats);
    RUN_TEST(test_append_bounds_its_input);
    RUN_TEST(test_both_logs_in_one_list_by_time_of_change);
    return UNITY_END();
}
