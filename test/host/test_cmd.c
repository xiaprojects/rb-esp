/*
 * RBP-008: the $RBCMD parser, main/RB/RB_Cmd.c. Specified in rb-platform
 * docs/remote-commands.md; the lines with a fixed checksum are copied from there
 * and from docs/rbp-008/interfaces.md.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "unity.h"
#include "RB_Cmd.h"
#include "RB04_EmsBand.h"

static RB_Cmd cmd;

void setUp(void) {}
void tearDown(void) {}

/* A heap copy of the exact length: the address sanitizer sees a read past the end */
static bool parse_bytes(const void *line, size_t len)
{
    uint8_t *copy = malloc(len + (len == 0));
    memcpy(copy, line, len);
    memset(&cmd, 0x5A, sizeof(cmd));
    bool ok = RB_Cmd_Parse(copy, (uint16_t)len, &cmd);
    free(copy);
    TEST_ASSERT_EQUAL_MESSAGE(ok, cmd.id != RB_CMD_NONE, "the id says something else than the result");
    return ok;
}

static bool parse(const char *line)
{
    return parse_bytes(line, strlen(line));
}

/* The checksum on its own, not with nmeaChecksum() */
static const char *seal(const char *text)
{
    static char line[300];
    uint8_t sum = 0;
    for (const char *p = text; *p; p++)
        sum ^= (uint8_t)*p;
    snprintf(line, sizeof(line), "$%s*%02X", text, sum);
    return line;
}

static bool send(const char *command)
{
    char text[256];
    snprintf(text, sizeof(text), "RBCMD,%s", command);
    return parse(seal(text));
}

#define ACCEPTED(command) TEST_ASSERT_TRUE_MESSAGE(send(command), command)
#define DROPPED(command) TEST_ASSERT_FALSE_MESSAGE(send(command), command)

/* ---- the lines of the specification --------------------------------------- */

/* Covers: RBP-008-32 */
void test_lines_of_interfaces_md(void)
{
    TEST_ASSERT_TRUE(parse("$RBCMD,LIGHT,60*02"));
    TEST_ASSERT_EQUAL(RB_CMD_LIGHT, cmd.id);
    TEST_ASSERT_EQUAL_INT16(60, cmd.i[0]);
    TEST_ASSERT_TRUE(parse("$RBCMD,MAGCAL,GROUND*5A"));
    TEST_ASSERT_EQUAL(RB_CMD_MAGCAL_GROUND, cmd.id);
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,101*34"));
    TEST_ASSERT_TRUE(parse("$RBCMD,EMSBAR,CHT,40,280,65,224,260*1E"));
    TEST_ASSERT_EQUAL(RB_CMD_EMSBAR, cmd.id);
    const int16_t bar[] = {RB04_EMS_CHT, 40, 280, 65, 224, 260};
    TEST_ASSERT_EQUAL_INT16_ARRAY(bar, cmd.i, 6);
    TEST_ASSERT_FALSE(parse("$RBCMD,EMSBAR,CHT,40,170,40,150,135*16")); /* yellow above red */
    TEST_ASSERT_TRUE(parse("$RBCMD,EMSNUM,OILP,25,55,95,95*4A"));
    TEST_ASSERT_EQUAL(RB_CMD_EMSNUM, cmd.id);
    const int16_t oil[] = {RB04_OILP, 25, 55, 95, 95};
    TEST_ASSERT_EQUAL_INT16_ARRAY(oil, cmd.i, 5);
    TEST_ASSERT_TRUE(parse("$RBCMD,EMSNUM,VOLT,12.0,13.0,14.8,15.5*5B"));
    const int16_t volt[] = {RB04_VOLT, 120, 130, 148, 155};
    TEST_ASSERT_EQUAL_INT16_ARRAY(volt, cmd.i, 5);
    /* Other sentences are not commands */
    TEST_ASSERT_FALSE(parse("$RBDSP,1,,v2.4.3,,,,,5400,,,,,,,1,0,,*25"));
    TEST_ASSERT_FALSE(parse("$RBDIA,1,MAG,no compass chip*69"));
}

/* Covers: RBP-008-32, RBP-008-39 */
void test_engine_lines_of_remote_commands_md(void)
{
    static const char *const LINES[] = {
        "$RBCMD,EMSBAR,CHT,40,170,40,135,150*16", "$RBCMD,EMSBAR,CHT,40,150,40,120,135*13",
        "$RBCMD,EMSBAR,CHT,40,140,40,105,120*11", "$RBCMD,EMSBAR,EGT,400,950,400,850,880*1B",
        "$RBCMD,EMSBAR,CHT,40,280,65,224,260*1E", "$RBCMD,EMSBAR,EGT,400,900,400,900,900*13",
        "$RBCMD,EMSNUM,OILT,50,90,110,140*40",    "$RBCMD,EMSNUM,OILT,50,90,110,130*47",
        "$RBCMD,EMSNUM,OILP,12,29,73,102*72",     "$RBCMD,EMSNUM,RPM,0,1400,5500,5800*20",
        "$RBCMD,EMSNUM,OILT,-50,60,118,118*67",   "$RBCMD,EMSNUM,OILP,25,55,95,95*4A",
        "$RBCMD,EMSNUM,RPM,0,0,2700,2700*18",     "$RBCMD,EMSNUM,VOLT,12.0,13.0,14.8,15.5*5B",
        "$RBCMD,EMSNUM,MAP,0,0,255,255*0B",
    };
    for (size_t k = 0; k < sizeof(LINES) / sizeof(LINES[0]); k++)
        TEST_ASSERT_TRUE_MESSAGE(parse(LINES[k]), LINES[k]);
}

/* ---- every P1 command, at its limits -------------------------------------- */

static void whole_number(const char *name, RB_CmdId id, int min, int max)
{
    char line[64];
    for (int end = 0; end < 2; end++)
    {
        int good = end ? max : min, bad = end ? max + 1 : min - 1;
        snprintf(line, sizeof(line), "%s,%d", name, good);
        ACCEPTED(line);
        TEST_ASSERT_EQUAL(id, cmd.id);
        TEST_ASSERT_EQUAL_INT16(good, cmd.i[0]);
        snprintf(line, sizeof(line), "%s,%d", name, bad);
        DROPPED(line);
        snprintf(line, sizeof(line), "%s,%d.0", name, good); /* whole numbers only */
        DROPPED(line);
    }
}

/* Covers: RBP-008-32 */
void test_whole_numbers(void)
{
    whole_number("LIGHT", RB_CMD_LIGHT, 0, 100);
    whole_number("QNHAUTO", RB_CMD_QNHAUTO, 0, 1);
    whole_number("MAGMOUNT", RB_CMD_MAGMOUNT, 0, 47);
    whole_number("NMEAOUT", RB_CMD_NMEAOUT, 0, 1);
}

/* Covers: RBP-008-32 */
void test_words(void)
{
    static const struct { const char *line; RB_CmdId id; int value; } WORDS[] = {
        {"UNITSPD,KT", RB_CMD_UNITSPD, 0}, {"UNITSPD,KMH", RB_CMD_UNITSPD, 1},
        {"UNITQNH,HPA", RB_CMD_UNITQNH, 0}, {"UNITQNH,INHG", RB_CMD_UNITQNH, 1},
        {"HDG,MAG", RB_CMD_HDG, 0}, {"HDG,TRK", RB_CMD_HDG, 1}, {"HDG,GYR", RB_CMD_HDG, 2},
        {"CAGE", RB_CMD_CAGE, 0},
        {"MAGCAL,START", RB_CMD_MAGCAL_START, 0}, {"MAGCAL,GROUND", RB_CMD_MAGCAL_GROUND, 0},
        {"MAGCAL,LEVEL", RB_CMD_MAGCAL_LEVEL, 0}, {"MAGCAL,ACCEPT", RB_CMD_MAGCAL_ACCEPT, 0},
        {"MAGCAL,CANCEL", RB_CMD_MAGCAL_CANCEL, 0},
    };
    for (size_t k = 0; k < sizeof(WORDS) / sizeof(WORDS[0]); k++)
    {
        ACCEPTED(WORDS[k].line);
        TEST_ASSERT_EQUAL_MESSAGE(WORDS[k].id, cmd.id, WORDS[k].line);
        TEST_ASSERT_EQUAL_INT16_MESSAGE(WORDS[k].value, cmd.i[0], WORDS[k].line);
    }
    DROPPED("UNITSPD,MPH");
    DROPPED("UNITSPD,0");
    DROPPED("UNITQNH,PA");
    DROPPED("HDG,NAV");
    DROPPED("CAGE,1");
    DROPPED("CAGE,");
}

/* Covers: RBP-008-32 */
void test_screen_code(void)
{
    ACCEPTED("SCR,ATT");
    TEST_ASSERT_EQUAL(RB_CMD_SCR, cmd.id);
    TEST_ASSERT_EQUAL_STRING("ATT", cmd.code);
    DROPPED("SCR,AT");
    DROPPED("SCR,ATTI");
    DROPPED("SCR,att");
    DROPPED("SCR,AT1");
    DROPPED("SCR,A T");
    DROPPED("SCR,");
}

/* Covers: RBP-008-32 */
void test_decimals(void)
{
    ACCEPTED("QNH,850");
    TEST_ASSERT_EQUAL_FLOAT(850.0f, cmd.f);
    ACCEPTED("QNH,1100.0");
    TEST_ASSERT_EQUAL_FLOAT(1100.0f, cmd.f);
    ACCEPTED("QNH,1013.25");
    TEST_ASSERT_EQUAL(RB_CMD_QNH, cmd.id);
    TEST_ASSERT_EQUAL_FLOAT(1013.25f, cmd.f);
    DROPPED("QNH,849.9");
    DROPPED("QNH,1100.1");
    DROPPED("QNH,1100.00001"); /* 1100 once it is a float */
    DROPPED("QNH,849");
    DROPPED("QNH,1101");
    DROPPED("QNH,-1013");

    ACCEPTED("PANEL,-64,64,-0.5");
    TEST_ASSERT_EQUAL(RB_CMD_PANEL, cmd.id);
    TEST_ASSERT_EQUAL_FLOAT(-64.0f, cmd.v[0]);
    TEST_ASSERT_EQUAL_FLOAT(64.0f, cmd.v[1]);
    TEST_ASSERT_EQUAL_FLOAT(-0.5f, cmd.v[2]);
    DROPPED("PANEL,-65,0,0");
    DROPPED("PANEL,65,0,0");
    DROPPED("PANEL,0,-65,0");
    DROPPED("PANEL,0,64.1,0");
    DROPPED("PANEL,0,0,-64.1");
    DROPPED("PANEL,0,0,65");
}

/* Covers: RBP-008-32 */
void test_speed_dial(void)
{
    ACCEPTED("ARC,0,320,0,200,60,105,225,315"); /* the default dial */
    const int16_t dial[] = {0, 320, 0, 200, 60, 105, 225, 315};
    TEST_ASSERT_EQUAL(RB_CMD_ARC, cmd.id);
    TEST_ASSERT_EQUAL_INT16_ARRAY(dial, cmd.i, 8);
    /* the end at least 30 degrees after the start */
    ACCEPTED("ARC,100,130,0,200,60,105,225,315");
    DROPPED("ARC,100,129,0,200,60,105,225,315");
    DROPPED("ARC,100,100,0,200,60,105,225,315");
    DROPPED("ARC,320,0,0,200,60,105,225,315");
    ACCEPTED("ARC,0,360,0,200,60,105,225,315");
    DROPPED("ARC,0,361,0,200,60,105,225,315");
    DROPPED("ARC,-1,320,0,200,60,105,225,315");
    /* the end at least 20 above the start */
    ACCEPTED("ARC,0,320,40,60,60,105,225,315");
    DROPPED("ARC,0,320,40,59,60,105,225,315");
    ACCEPTED("ARC,0,320,0,400,60,105,225,315");
    DROPPED("ARC,0,320,0,401,60,105,225,315");
    DROPPED("ARC,0,320,-1,200,60,105,225,315");
    /* the colours in order, 0 to 360, green at least 15 */
    ACCEPTED("ARC,0,320,0,200,0,15,15,15");
    DROPPED("ARC,0,320,0,200,0,14,15,15");
    DROPPED("ARC,0,320,0,200,-1,15,15,15");
    ACCEPTED("ARC,0,320,0,200,360,360,360,360");
    DROPPED("ARC,0,320,0,200,60,105,225,361");
    ACCEPTED("ARC,0,320,0,200,105,105,105,105");
    DROPPED("ARC,0,320,0,200,106,105,225,315");
    DROPPED("ARC,0,320,0,200,60,226,225,315");
    DROPPED("ARC,0,320,0,200,60,105,316,315");
}

/* The limits themselves: test_ems_band. Covers: RBP-008-32, RBP-008-39 */
void test_engine_bars(void)
{
    ACCEPTED("EMSBAR,CHT,0,400,0,200,400");
    TEST_ASSERT_EQUAL_INT16(RB04_EMS_CHT, cmd.i[0]);
    DROPPED("EMSBAR,CHT,0,401,0,200,400");
    DROPPED("EMSBAR,CHT,-1,400,0,200,400");
    ACCEPTED("EMSBAR,EGT,0,1000,0,200,1000");
    TEST_ASSERT_EQUAL_INT16(RB04_EMS_EGT, cmd.i[0]);
    DROPPED("EMSBAR,EGT,0,1001,0,200,1000");
    DROPPED("EMSBAR,EGT,0,65636,0,50,60"); /* 100 in 16 bits */
    DROPPED("EMSBAR,CHT,100,139,100,120,139");
    DROPPED("EMSBAR,OIL,0,400,0,200,400");
    DROPPED("EMSBAR,CHT,0,400,0,200.0,400");
}

/* Covers: RBP-008-32 */
void test_engine_numbers(void)
{
    static const struct { const char *name; RB04_EmsGauge gauge; int min, max; } GAUGES[] = {
        {"OILT", RB04_OILT, -50, 200}, {"OILP", RB04_OILP, 0, 255}, {"RPM", RB04_RPM, 0, 9999}, {"MAP", RB04_MAP, 0, 255}};
    char line[96];
    for (int k = 0; k < 4; k++)
    {
        int lo = GAUGES[k].min, hi = GAUGES[k].max;
        snprintf(line, sizeof(line), "EMSNUM,%s,%d,%d,%d,%d", GAUGES[k].name, lo, lo, hi, hi);
        ACCEPTED(line); /* clears the gauge */
        const int16_t want[] = {GAUGES[k].gauge, lo, lo, hi, hi};
        TEST_ASSERT_EQUAL_INT16_ARRAY(want, cmd.i, 5);
        snprintf(line, sizeof(line), "EMSNUM,%s,%d,%d,%d,%d", GAUGES[k].name, lo - 1, lo, hi, hi);
        DROPPED(line);
        snprintf(line, sizeof(line), "EMSNUM,%s,%d,%d,%d,%d", GAUGES[k].name, lo, lo, hi, hi + 1);
        DROPPED(line);
        snprintf(line, sizeof(line), "EMSNUM,%s,51,50,60,70", GAUGES[k].name);
        DROPPED(line);
        snprintf(line, sizeof(line), "EMSNUM,%s,40,61,60,70", GAUGES[k].name);
        DROPPED(line);
        snprintf(line, sizeof(line), "EMSNUM,%s,40,50,71,70", GAUGES[k].name);
        DROPPED(line);
        snprintf(line, sizeof(line), "EMSNUM,%s,40.0,50.0,60.0,70.0", GAUGES[k].name);
        DROPPED(line);
    }
    ACCEPTED("EMSNUM,VOLT,0.0,0.0,40.0,40.0");
    DROPPED("EMSNUM,VOLT,-0.1,0.0,40.0,40.0");
    DROPPED("EMSNUM,VOLT,0.0,0.0,40.0,40.1");
    DROPPED("EMSNUM,VOLT,13.1,13.0,14.8,15.5");
    static const char *const FIRST[] = {"12", "12.", "12.05", ".5", "", "-", "6565.6"};
    for (size_t k = 0; k < sizeof(FIRST) / sizeof(FIRST[0]); k++)
    {
        snprintf(line, sizeof(line), "EMSNUM,VOLT,%s,13.0,14.8,15.5", FIRST[k]);
        DROPPED(line);
    }
    DROPPED("EMSNUM,FUEL,0,0,100,100");
}

/* ---- lines that are not a command ----------------------------------------- */

/* Covers: RBP-008-32 */
void test_names(void)
{
    DROPPED("light,60");
    DROPPED("Light,60");
    DROPPED("UNITSPD,kt");
    DROPPED("UNITTEMP,C"); /* P2 */
    DROPPED("MAGCAL,RESET"); /* P2 */
    DROPPED("GRESET"); /* P2 */
    DROPPED("CLOCK,20261229,120000"); /* P3 */
    DROPPED("NOTHING,1");
    DROPPED("LIGHTS,60");
    DROPPED("LIGH,60");
    DROPPED("");
    DROPPED(",");
    TEST_ASSERT_FALSE(parse(seal("RBCMDS,LIGHT,60")));
    TEST_ASSERT_FALSE(parse(seal("rbcmd,LIGHT,60")));
    TEST_ASSERT_FALSE(parse(seal("RBCMD")));
}

/* Covers: RBP-008-32 */
void test_number_of_values(void)
{
    static const char *const LINES[] = {
        "SCR", "SCR,ATT,1", "LIGHT", "LIGHT,60,1", "LIGHT,60,", "LIGHT,,60", "UNITSPD", "UNITQNH,HPA,0", "QNH", "QNH,1013,1",
        "QNHAUTO", "HDG", "HDG,MAG,1", "PANEL,1,2", "PANEL,1,2,3,4", "MAGCAL", "MAGCAL,START,1", "MAGMOUNT", "NMEAOUT",
        "ARC,0,320,0,200,60,105,225", "ARC,0,320,0,200,60,105,225,315,1", "ARC,0,320,0,200,60,105,225,315,1,2,3,4,5",
        "EMSBAR,CHT,40,170,40,135", "EMSBAR,CHT,40,170,40,135,150,1", "EMSNUM,RPM,0,0,2700", "EMSNUM,RPM,0,0,2700,2700,1"};
    for (size_t k = 0; k < sizeof(LINES) / sizeof(LINES[0]); k++)
        DROPPED(LINES[k]);
}

/* Covers: RBP-008-32 */
void test_what_is_not_a_number(void)
{
    static const char *const BAD[] = {"", " ", " 60", "60 ", "+5", "5x", "1e3", "nan", "inf", "0x10", "-", ".", "-.", "6-0", "--5",
                                      "6.0.0", "60.", ".5", "111111111111111111111111111111", "000000000000000000000000000060"};
    char line[96];
    for (size_t k = 0; k < sizeof(BAD) / sizeof(BAD[0]); k++)
    {
        snprintf(line, sizeof(line), "LIGHT,%s", BAD[k]);
        DROPPED(line);
        snprintf(line, sizeof(line), "PANEL,0,0,%s", BAD[k]);
        DROPPED(line);
    }
}

/* Covers: RBP-008-32 */
void test_checksum(void)
{
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60"));
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60*"));
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60*0"));
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60*03"));
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60*2"));
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60*02 "));
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60*022"));
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60*02*02"));
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60*02\r"));
    TEST_ASSERT_FALSE(parse("RBCMD,LIGHT,60*02"));
    TEST_ASSERT_TRUE(parse("$RBCMD,MAGCAL,GROUND*5a"));
    TEST_ASSERT_FALSE(parse(""));
    TEST_ASSERT_FALSE(parse("$"));
    TEST_ASSERT_FALSE(parse("*02"));
    TEST_ASSERT_FALSE(RB_Cmd_Parse(NULL, 0, &cmd));
    TEST_ASSERT_FALSE(RB_Cmd_Parse((const uint8_t *)"$RBCMD,LIGHT,60*02", 18, NULL));
}

/* Covers: RBP-008-32 */
void test_text_in_front(void)
{
    TEST_ASSERT_TRUE(parse("I (123) GPS: fix$RBCMD,LIGHT,60*02"));
    TEST_ASSERT_TRUE(parse("$GPRMC,1234$RBCMD,LIGHT,60*02"));
    TEST_ASSERT_TRUE(parse("$RBCMD,LIGHT,10*05$RBCMD,LIGHT,60*02"));
    TEST_ASSERT_EQUAL_INT16(60, cmd.i[0]);
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60*02$"));
    TEST_ASSERT_FALSE(parse("$RBCMD,LIGHT,60*02$GPRMC"));
    char line[200];
    memset(line, 'x', 100);
    strcpy(line + 100, "$RBCMD,LIGHT,60*02");
    TEST_ASSERT_TRUE(parse(line)); /* the 80 characters count from the '$' */
}

/* Numbers have leading zeros here, only to fill the line. Covers: RBP-008-32 */
void test_line_length(void)
{
    char text[128] = "RBCMD,ARC,000000000,000000320,000000000,000000200,0000060,0000105,0225,0315";
    const char *line = seal(text);
    TEST_ASSERT_EQUAL_size_t(79, strlen(line));
    TEST_ASSERT_TRUE(parse(line));
    line = seal("RBCMD,ARC,000000000,000000320,000000000,000000200,0000060,0000105,00225,0315");
    TEST_ASSERT_EQUAL_size_t(80, strlen(line));
    TEST_ASSERT_TRUE(parse(line));
    line = seal("RBCMD,ARC,000000000,000000320,000000000,000000200,0000060,0000105,00225,00315");
    TEST_ASSERT_EQUAL_size_t(81, strlen(line));
    TEST_ASSERT_FALSE(parse(line));
}

static const char *const GOOD[] = {"$RBCMD,LIGHT,60*02", "$RBCMD,MAGCAL,GROUND*5A", "$RBCMD,EMSBAR,CHT,40,280,65,224,260*1E",
                                   "$RBCMD,EMSNUM,VOLT,12.0,13.0,14.8,15.5*5B"};
#define GOODS (sizeof(GOOD) / sizeof(GOOD[0]))

/* Covers: RBP-008-32 */
void test_line_cut_at_every_byte(void)
{
    for (size_t k = 0; k < GOODS; k++)
    {
        size_t len = strlen(GOOD[k]);
        TEST_ASSERT_TRUE(parse_bytes(GOOD[k], len));
        for (size_t cut = 0; cut < len; cut++)
        {
            TEST_ASSERT_FALSE(parse_bytes(GOOD[k], cut));
            if (cut > 0)
                TEST_ASSERT_FALSE(parse_bytes(GOOD[k] + cut, len - cut));
        }
    }
}

/* One byte changed always breaks the checksum, except a letter of it in the other
 * case. Covers: RBP-008-32 */
void test_every_byte_at_every_place(void)
{
    char line[100];
    for (size_t k = 0; k < GOODS; k++)
    {
        size_t len = strlen(GOOD[k]);
        for (size_t at = 0; at < len; at++)
            for (int byte = 0; byte < 256; byte++)
            {
                memcpy(line, GOOD[k], len);
                line[at] = (char)byte;
                char was = GOOD[k][at];
                bool same = line[at] == was || (at >= len - 2 && was >= 'A' && was <= 'F' && line[at] == was + 32);
                TEST_ASSERT_EQUAL_MESSAGE(same, parse_bytes(line, len), GOOD[k]);
            }
    }
}

/* The same with a checksum that fits: what is accepted is in range. Covers: RBP-008-32 */
void test_every_byte_with_a_good_checksum(void)
{
    char line[100];
    int accepted = 0;
    for (size_t k = 0; k < GOODS; k++)
    {
        size_t len = strlen(GOOD[k]);
        for (size_t at = 1; at < len - 3; at++)
            for (int byte = 0; byte < 256; byte++)
            {
                memcpy(line, GOOD[k], len + 1);
                line[at] = (char)byte;
                uint8_t sum = 0;
                for (size_t p = 1; p < len - 3; p++)
                    sum ^= (uint8_t)line[p];
                snprintf(line + len - 2, 3, "%02X", sum);
                if (!parse_bytes(line, len))
                    continue;
                accepted++;
                TEST_ASSERT_TRUE(byte >= 0x20 && byte <= 0x7E);
                RB04_EmsScale scale = {cmd.i[1], cmd.i[2], cmd.i[3], cmd.i[4], cmd.i[5]};
                RB04_EmsLimits limits = {cmd.i[1], cmd.i[2], cmd.i[3], cmd.i[4]};
                TEST_ASSERT_TRUE(cmd.id == RB_CMD_MAGCAL_GROUND ||
                                 (cmd.id == RB_CMD_LIGHT && cmd.i[0] >= 0 && cmd.i[0] <= 100) ||
                                 (cmd.id == RB_CMD_EMSBAR && RB04_EmsScale_Valid(cmd.i[0], &scale)) ||
                                 (cmd.id == RB_CMD_EMSNUM && RB04_EmsLimits_Valid(cmd.i[0], &limits)));
            }
    }
    TEST_ASSERT_GREATER_THAN(50, accepted);
}

/* A refused command leaves nothing behind */
void test_refused_command_is_empty(void)
{
    static const RB_Cmd EMPTY;
    DROPPED("ARC,0,320,0,200,60,105,225,361");
    TEST_ASSERT_EQUAL_MEMORY(&EMPTY, &cmd, sizeof(cmd));
    DROPPED("PANEL,1,2,65");
    TEST_ASSERT_EQUAL_MEMORY(&EMPTY, &cmd, sizeof(cmd));
}

/* ---- groups and answers --------------------------------------------------- */

/* Covers: RBP-008-32 */
void test_each_command_has_its_group(void)
{
    static const uint16_t GROUPS[RB_CMD_EMSNUM + 1] = {0, 1, 1, 1, 1, 2, 2, 4, 8, 0x10, 0x10, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20,
                                                       0x200, 0x1000, 0x4000};
    uint16_t all = 0;
    for (int id = 0; id <= RB_CMD_EMSNUM; id++)
    {
        TEST_ASSERT_EQUAL_HEX16(GROUPS[id], RB_Cmd_Group((RB_CmdId)id));
        all |= RB_Cmd_Group((RB_CmdId)id);
    }
    TEST_ASSERT_EQUAL_HEX16(0x523F, all);
    TEST_ASSERT_EQUAL_HEX16(0, RB_Cmd_Group((RB_CmdId)99));
}

static int confirm(char *buf, size_t size, const char *line)
{
    return RB_Cmd_Confirm(buf, size, (const uint8_t *)line, (uint16_t)strlen(line));
}

/* Covers: RBP-008-32 */
void test_confirmation(void)
{
    char buf[128];
    TEST_ASSERT_EQUAL_INT(34, confirm(buf, sizeof(buf), "$RBCMD,LIGHT,60*02"));
    TEST_ASSERT_EQUAL_STRING("$RBDIA,0,SYS, RBCMD;LIGHT;60 02*19", buf);
    /* What ran into the line is not part of it: RB-01 compares with what it sent */
    confirm(buf, sizeof(buf), "I (123) GPS$RBCMD,LIGHT,60*02");
    TEST_ASSERT_EQUAL_STRING("$RBDIA,0,SYS, RBCMD;LIGHT;60 02*19", buf);
    /* Every character that would break a sentence */
    confirm(buf, sizeof(buf), "a,b*c!d\\e^f~g\x01h\x7Fi");
    TEST_ASSERT_EQUAL_STRING_LEN("$RBDIA,0,SYS,a;b c d e f g h i*", buf, 31);
}

/* Covers: RBP-008-32 */
void test_confirmation_is_cut_at_62(void)
{
    char line[64], text[96] = "RBDIA,0,SYS,", buf[128], want[128];
    memset(line, 'A', sizeof(line));
    line[62] = '\0';
    strcat(text, line);
    snprintf(want, sizeof(want), "%s", seal(text));
    TEST_ASSERT_EQUAL_INT(78, confirm(buf, sizeof(buf), line));
    TEST_ASSERT_EQUAL_STRING(want, buf);
    line[62] = 'B';
    line[63] = '\0';
    TEST_ASSERT_EQUAL_INT(78, confirm(buf, sizeof(buf), line));
    TEST_ASSERT_EQUAL_STRING(want, buf);
}

/* Covers: RBP-008-32 */
void test_answer_that_does_not_fit(void)
{
    static const char LINE[] = "$RBCMD,LIGHT,60*02"; /* answered with 34 characters */
    for (size_t size = 0; size <= 35; size++)
    {
        char *buf = malloc(size + (size == 0));
        TEST_ASSERT_EQUAL_INT(size == 35 ? 34 : 0, confirm(buf, size, LINE));
        if (size > 0 && size < 35)
            TEST_ASSERT_EQUAL_STRING("", buf);
        free(buf);
    }
}

/* Covers: RBP-008-32 */
void test_refusal(void)
{
    char buf[128];
    TEST_ASSERT_EQUAL_INT(31, RB_Cmd_Refuse(buf, sizeof(buf), "MAG", "no compass chip"));
    TEST_ASSERT_EQUAL_STRING("$RBDIA,1,MAG,no compass chip*69", buf);
    RB_Cmd_Refuse(buf, sizeof(buf), "M,G", "a,b*c$d");
    TEST_ASSERT_EQUAL_STRING_LEN("$RBDIA,1,M;G,a;b c d*", buf, 21);
    TEST_ASSERT_EQUAL_INT(0, RB_Cmd_Refuse(buf, 20, "MAG", "no compass chip"));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_lines_of_interfaces_md);
    RUN_TEST(test_engine_lines_of_remote_commands_md);
    RUN_TEST(test_whole_numbers);
    RUN_TEST(test_words);
    RUN_TEST(test_screen_code);
    RUN_TEST(test_decimals);
    RUN_TEST(test_speed_dial);
    RUN_TEST(test_engine_bars);
    RUN_TEST(test_engine_numbers);
    RUN_TEST(test_names);
    RUN_TEST(test_number_of_values);
    RUN_TEST(test_what_is_not_a_number);
    RUN_TEST(test_checksum);
    RUN_TEST(test_text_in_front);
    RUN_TEST(test_line_length);
    RUN_TEST(test_line_cut_at_every_byte);
    RUN_TEST(test_every_byte_at_every_place);
    RUN_TEST(test_every_byte_with_a_good_checksum);
    RUN_TEST(test_refused_command_is_empty);
    RUN_TEST(test_each_command_has_its_group);
    RUN_TEST(test_confirmation);
    RUN_TEST(test_confirmation_is_cut_at_62);
    RUN_TEST(test_answer_that_does_not_fit);
    RUN_TEST(test_refusal);
    return UNITY_END();
}
