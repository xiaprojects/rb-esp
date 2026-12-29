/*
 * RBP-015: a remote knob. $RBCMD,NAV from USB and from the GPS port to a key (main/RB/RB_Nav.c), and
 * what each key does (main/RB/RB02_Knob.c). The lines are those of rb-platform
 * docs/display-control/interfaces.md, part F.
 *
 * Fake: the tab view, the message box and actionInTab(). The real ones: the simulator.
 * GPS sentences and keys on the same port: test_gps.c.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "unity.h"
#include "host_stubs.h"
#include "RB02_Knob.c"

/* ---- Fakes ------------------------------------------------------------------- */
uint8_t workflow, DeviceIsDemoMode;
static lv_tabview_t tabs_;
lv_obj_t *tv, *mbox1;
static int64_t clockUs;

static int stored, storedTab, map;
void nvsStoreDefaultScreenOrDemo() { stored++; storedTab = tabs_.tab_cur; }
void lv_tabview_set_act(lv_obj_t *obj, uint32_t id, int anim) { (void)obj; (void)anim; tabs_.tab_cur = (uint16_t)id; }

void lv_obj_set_style_bg_opa(lv_obj_t *obj, uint8_t value, uint32_t selector) { (void)obj; (void)value; (void)selector; }

static const char *const three[] = {"QNH", "CAGE", "CANCEL", ""};
static const char *const two[] = {"RESET", "CANCEL", ""};
static const char *const *buttons;
static uint32_t checked;
static int selected;
static const char *answered;
static bool askOnCenter;
static void ask(const char *const *b) { buttons = b; checked = 0; selected = -1; mbox1 = (lv_obj_t *)&checked; }
lv_obj_t *lv_msgbox_get_btns(lv_obj_t *obj) { return obj; }
const char *lv_btnmatrix_get_btn_text(const lv_obj_t *obj, uint16_t k)
{
    (void)obj;
    for (uint16_t n = 0; n <= k; n++)
        if (buttons[n][0] == '\0')
            return NULL; /* as LVGL: past the last one */
    return buttons[k];
}
void lv_btnmatrix_set_btn_ctrl(lv_obj_t *obj, uint16_t k, int c) { (void)obj; (void)c; checked |= 1u << k; }
void lv_btnmatrix_clear_btn_ctrl_all(lv_obj_t *obj, int c) { (void)obj; (void)c; checked = 0; }
bool lv_btnmatrix_has_btn_ctrl(lv_obj_t *obj, uint16_t k, int c) { (void)obj; (void)c; return (checked >> k) & 1u; }
void lv_btnmatrix_set_selected_btn(lv_obj_t *obj, uint16_t k) { (void)obj; selected = k; }
int lv_event_send(lv_obj_t *obj, int code, void *param)
{
    (void)obj; (void)param;
    TEST_ASSERT_EQUAL_INT(LV_EVENT_VALUE_CHANGED, code);
    answered = buttons[selected];
    mbox1 = NULL; /* as the callbacks of RB02.c */
    return 0;
}

static char taps[64];
void actionInTab(touchLocation location)
{
    static const char names[] = "7N9WCE1S3";
    size_t n = strlen(taps);
    taps[n] = names[location];
    taps[n + 1] = '\0';
    if (location == RB02_TOUCH_NW)
        tabs_.tab_cur = 0;
    if (location == RB02_TOUCH_CENTER && askOnCenter)
        ask(three);
}
bool RB02_ShowScreen(const char *code)
{
    TEST_ASSERT_EQUAL_STRING("MAP", code);
    if (map < 0)
        return false;
    tabs_.tab_cur = (uint16_t)map;
    return true;
}

/* ---- Steps -------------------------------------------------------------------- */
static const struct { const char *line; RB_NavKey key; } good[] = {
    {"$RBCMD,NAV,,UP*2A", RB_NAV_UP}, {"$RBCMD,NAV,,DOWN*3D", RB_NAV_DOWN}, {"$RBCMD,NAV,,PUSH*31", RB_NAV_PUSH},
    {"$RBCMD,NAV,,A*6E", RB_NAV_A}, {"$RBCMD,NAV,,B*6D", RB_NAV_B}, {"$RBCMD,NAV,,C*6C", RB_NAV_C},
    {"$RBCMD,NAV,,D*6B", RB_NAV_D},
};
#define GOOD (sizeof(good) / sizeof(good[0]))
static RB_NavKey parse(const char *s) { return RB_Nav_Parse((const uint8_t *)s, (uint16_t)strlen(s)); }
static void usb(const char *s) { RB_Nav_Receive(RB_NAV_PORT_USB, (const uint8_t *)s, (uint16_t)strlen(s), clockUs); }
static void uart(const char *s) { RB_Nav_Feed(RB_NAV_PORT_UART, (const uint8_t *)s, (int)strlen(s), clockUs); }
static void tick(void)
{
    clockUs += 100000;
    host_stub_set_time_us(clockUs);
    RB02_Knob_Tick(workflow > 100);
}
static void key(RB_NavKey k)
{
    usb(good[k - RB_NAV_UP].line);
    tick();
}
static int keys_waiting(void)
{
    int n = 0;
    while (RB_Nav_Take() != RB_NAV_NONE)
        n++;
    return n;
}

void setUp(void)
{
    clockUs += 60000000;
    host_stub_set_time_us(clockUs);
    keys_waiting();
    uart("\n");
    tv = (lv_obj_t *)&tabs_;
    tabs_.tab_cur = 0;
    mbox1 = NULL;
    workflow = 101;
    DeviceIsDemoMode = 0;
    map = -1;
    askOnCenter = false;
    taps[0] = '\0';
    answered = NULL;
    RB02_Knob_Tick(true); /* nothing left to store from the test before */
    stored = 0;
}
void tearDown(void) {}

/* ---- the line -------------------------------------------------------------------- */

/* Covers: RBP-015-30 */
void test_every_key(void)
{
    for (unsigned i = 0; i < GOOD; i++)
        TEST_ASSERT_EQUAL_INT_MESSAGE(good[i].key, parse(good[i].line), good[i].line);
    TEST_ASSERT_EQUAL_INT(RB_NAV_UP, parse("$RBCMD,NAV,,UP*2a"));
    TEST_ASSERT_EQUAL_INT(RB_NAV_UP, parse("I (123) boot: $GP$RBCMD,NAV,,UP*2A"));
}

/* Covers: RBP-015-30 */
void test_dropped_lines(void)
{
    static const char *const bad[] = {
        "$RBCMD,NAV,,E*6A", "$RBCMD,NAV,,up*2A", "$RBCMD,NAV,UP*06", "$RBCMD,NAV,,UP,1*37",
        "$RBCMD,NAV,tablet,B*67", /* another display */
        "$RBCMD,NAV,,PGPREV*29", "$RBCMD,NAV,,PGNEXT*3F", "$RBCMD,SHOW,,MAP*29", /* step 2 */
        "$RBCMD,NAV,,UP*2B", "$RBCMD,NAV,,UP", "$RBCMD,NAV,,UP*2A ", "$RBCMD,NAV,,*2F", "$RBCMD,NAV,,UP*2G",
        "RBCMD,NAV,,UP*2A", "$rbcmd,NAV,,UP*0A", "$RBCMD,LIGHT,60*02", "$", "*", "",
        "$RBDSP,11,,1.2,,A1B2C3D4E5F8,,,120,1,,,,,,1,0,esp32c3,RB-11-C3-KNOB*05",
    };
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
        TEST_ASSERT_EQUAL_INT_MESSAGE(RB_NAV_NONE, parse(bad[i]), bad[i]);
    TEST_ASSERT_EQUAL_INT(RB_NAV_NONE, RB_Nav_Parse(NULL, 0));
}

/* Covers: RBP-015-30 */
void test_cut_at_every_byte(void)
{
    for (unsigned i = 0; i < GOOD; i++)
    {
        const size_t len = strlen(good[i].line);
        for (size_t n = 0; n < len; n++)
        {
            uint8_t *exact = malloc(n + 1); /* of n bytes from + 1, so that the sanitizer sees a read past the end */
            memcpy(exact + 1, good[i].line, n);
            TEST_ASSERT_EQUAL_INT(RB_NAV_NONE, RB_Nav_Parse(exact + 1, (uint16_t)n));
            free(exact);
            if (n > 0)
                TEST_ASSERT_EQUAL_INT(RB_NAV_NONE, parse(good[i].line + n));
        }
    }
}

/* ---- the GPS port ------------------------------------------------------------------ */

/* Covers: RBP-015-30 */
void test_the_gps_port_in_reads_cut_anywhere(void)
{
    static const char stream[] = "NAV,,UP*2A\r\n$RBCMD,NAV,,UP*2A\r\n$GPRMC,1,A*00\r\n$RBCMD,NAV,,B*6D\n$RBC$RBCMD,NAV,,D*6B\r\n";
    const int len = (int)strlen(stream);
    for (int cut = 0; cut <= len; cut++)
    {
        RB_Nav_Feed(RB_NAV_PORT_UART, (const uint8_t *)stream, cut, clockUs);
        RB_Nav_Feed(RB_NAV_PORT_UART, (const uint8_t *)stream + cut, len - cut, clockUs);
        clockUs += 1000000;
        TEST_ASSERT_EQUAL_INT(RB_NAV_UP, RB_Nav_Take());
        TEST_ASSERT_EQUAL_INT(RB_NAV_B, RB_Nav_Take());
        TEST_ASSERT_EQUAL_INT(RB_NAV_D, RB_Nav_Take());
        TEST_ASSERT_EQUAL_INT(RB_NAV_NONE, RB_Nav_Take());
    }
}

void test_the_bytes_of_two_ports_do_not_mix(void)
{
    static const char up[] = "$RBCMD,NAV,,UP*2A\n", push[] = "$RBCMD,NAV,,PUSH*31\n";
    for (size_t k = 0; k < sizeof(push) - 1; k++)
    {
        if (k < sizeof(up) - 1)
            RB_Nav_Feed(RB_NAV_PORT_USB, (const uint8_t *)up + k, 1, clockUs);
        RB_Nav_Feed(RB_NAV_PORT_UART, (const uint8_t *)push + k, 1, clockUs);
    }
    TEST_ASSERT_EQUAL_INT(RB_NAV_UP, RB_Nav_Take());
    TEST_ASSERT_EQUAL_INT(RB_NAV_PUSH, RB_Nav_Take());
}

void test_the_gps_port_with_a_line_that_never_ends(void)
{
    uart("$RBCMD,NAV,,UP*2A");
    for (int i = 0; i < 1000; i++)
        uart("x");
    uart("\r\n");
    TEST_ASSERT_EQUAL_INT(0, keys_waiting());
    uart("$RBCMD,NAV,,UP*2A\r\n");
    TEST_ASSERT_EQUAL_INT(1, keys_waiting());
}

/* ---- the queue ------------------------------------------------------------------------ */

/* Covers: RBP-015-30 */
void test_a_full_queue_drops_the_new_keys(void)
{
    for (int round = 0; round < 3; round++)
    {
        clockUs += 1000000;
        usb(good[0].line);
        TEST_ASSERT_EQUAL_INT(RB_NAV_UP, RB_Nav_Take()); /* each round starts at another place */
        for (int i = 0; i < 12; i++)
            usb(good[i % GOOD].line);
        for (int i = 0; i < RB_NAV_QUEUE_SIZE; i++)
            TEST_ASSERT_EQUAL_INT(good[i % GOOD].key, RB_Nav_Take());
        TEST_ASSERT_EQUAL_INT(RB_NAV_NONE, RB_Nav_Take());
    }
}

/* Covers: RBP-015-30 */
void test_forty_lines_a_second_from_one_port(void)
{
    int taken = 0, other = 0;
    for (int i = 0; i < 100; i++)
    {
        usb(good[0].line);
        taken += keys_waiting();
        clockUs += 5000;
    }
    TEST_ASSERT_EQUAL_INT(RB_NAV_LINES_PER_SECOND, taken);
    uart("$RBCMD,NAV,,UP*2A\r\n");
    other = keys_waiting();
    TEST_ASSERT_EQUAL_INT(1, other); /* the other port has its own count */
    clockUs += 600000;
    usb(good[0].line);
    TEST_ASSERT_EQUAL_INT(1, keys_waiting());
}

/* ---- the keys --------------------------------------------------------------------------- */

/* Covers: RBP-015-30 */
void test_each_key_is_its_tap(void)
{
    key(RB_NAV_UP);
    key(RB_NAV_DOWN);
    key(RB_NAV_PUSH);
    TEST_ASSERT_EQUAL_STRING("NSC", taps);
    TEST_ASSERT_EQUAL_INT(0, tabs_.tab_cur);
    key(RB_NAV_A); /* no screen before the first */
    TEST_ASSERT_EQUAL_INT(0, tabs_.tab_cur);
    tabs_.tab_cur = RB02_TAB_SET;
    key(RB_NAV_A); /* out of the settings */
    TEST_ASSERT_EQUAL_INT(RB02_TAB_SET - 1, tabs_.tab_cur);
    key(RB_NAV_B);
    TEST_ASSERT_EQUAL_INT(RB02_TAB_SET, tabs_.tab_cur);
    tabs_.tab_cur = RB02_TAB_DEV - 1;
    key(RB_NAV_B); /* as the finger: after the last one, the settings */
    TEST_ASSERT_EQUAL_INT(RB02_TAB_SET, tabs_.tab_cur);
    TEST_ASSERT_EQUAL_STRING("NSC", taps);
    key(RB_NAV_C);
    TEST_ASSERT_EQUAL_STRING("NSC7", taps);
    TEST_ASSERT_EQUAL_INT(0, tabs_.tab_cur);
    key(RB_NAV_D); /* no map in this image */
    TEST_ASSERT_EQUAL_INT(0, tabs_.tab_cur);
    map = 1;
    key(RB_NAV_D);
    TEST_ASSERT_EQUAL_INT(1, tabs_.tab_cur);
}

/* Covers: RBP-015-30 */
void test_nothing_during_the_boot_nor_after_it(void)
{
    static const uint8_t steps[] = {0, 5, 30, 31, 100};
    for (unsigned i = 0; i < sizeof(steps); i++)
    {
        workflow = steps[i];
        tv = i == 0 ? NULL : (lv_obj_t *)&tabs_;
        for (unsigned k = 0; k < GOOD; k++)
            usb(good[k].line);
        tick();
    }
    workflow = 101;
    tick();
    TEST_ASSERT_EQUAL_STRING("", taps);
    TEST_ASSERT_EQUAL_INT(0, tabs_.tab_cur);
}

void test_the_tap_itself_waits_for_the_screens(void)
{
    workflow = 30; /* the NavCore knob comes here without RB02_Knob_Tick() */
    TEST_ASSERT_FALSE(RB02_Knob_Tap(RB02_TOUCH_E));
    RB02_Knob_Tap(RB02_TOUCH_CENTER);
    TEST_ASSERT_EQUAL_STRING("", taps);
    TEST_ASSERT_EQUAL_INT(0, tabs_.tab_cur);
}

/* ---- the start screen in flash --------------------------------------------------------------- */

static void wait_s(int s)
{
    for (int i = 0; i < 10 * s; i++)
        tick();
}

void test_the_start_screen_is_stored_once_5_s_after_the_last_step(void)
{
    for (int i = 0; i < 20; i++)
        key(i % 2 ? RB_NAV_A : RB_NAV_B);
    key(RB_NAV_B);
    wait_s(4);
    TEST_ASSERT_EQUAL_INT(0, stored);
    wait_s(10);
    TEST_ASSERT_EQUAL_INT(1, stored);
    TEST_ASSERT_EQUAL_INT(1, storedTab);
    key(RB_NAV_UP); /* no change of screen */
    wait_s(6);
    TEST_ASSERT_EQUAL_INT(1, stored);
}

void test_the_start_screen_is_not_stored(void)
{
    DeviceIsDemoMode = 1;
    key(RB_NAV_B);
    wait_s(6);
    DeviceIsDemoMode = 0;
    key(RB_NAV_B);
    tabs_.tab_cur = 0; /* a finger or a command went elsewhere */
    wait_s(6);
    TEST_ASSERT_EQUAL_INT(0, stored);
}

/* ---- a question ------------------------------------------------------------------------------- */

/* Covers: RBP-015-32 */
void test_a_question_starts_at_cancel(void)
{
    askOnCenter = true;
    key(RB_NAV_PUSH);
    TEST_ASSERT_NOT_NULL(mbox1);
    TEST_ASSERT_EQUAL_HEX32(1u << 2, checked); /* seen at once */
    key(RB_NAV_PUSH);
    TEST_ASSERT_EQUAL_STRING("CANCEL", answered);
    TEST_ASSERT_NULL(mbox1);
    TEST_ASSERT_EQUAL_STRING("C", taps); /* the second push did not go to the screen below */
}

/* Covers: RBP-015-32 */
void test_the_knob_chooses_and_stops_at_the_ends(void)
{
    ask(three);
    static const struct { RB_NavKey key; int chosen; } steps[] = {
        {RB_NAV_DOWN, 2}, {RB_NAV_UP, 1}, {RB_NAV_UP, 0}, {RB_NAV_UP, 0}, {RB_NAV_DOWN, 1}, {RB_NAV_DOWN, 2}, {RB_NAV_UP, 1}};
    for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); i++)
    {
        key(steps[i].key);
        TEST_ASSERT_EQUAL_HEX32(1u << steps[i].chosen, checked);
        TEST_ASSERT_NULL(answered);
    }
    key(RB_NAV_PUSH);
    TEST_ASSERT_EQUAL_STRING("CAGE", answered);
    TEST_ASSERT_EQUAL_STRING("", taps);
}

/* Covers: RBP-015-32 */
void test_any_other_key_cancels(void)
{
    for (int k = RB_NAV_A; k <= RB_NAV_D; k++)
    {
        map = 1;
        answered = NULL;
        ask(two);
        key(RB_NAV_UP); /* RESET is chosen */
        key((RB_NavKey)k);
        TEST_ASSERT_EQUAL_STRING("CANCEL", answered);
        TEST_ASSERT_EQUAL_INT(0, tabs_.tab_cur);
    }
    TEST_ASSERT_EQUAL_STRING("", taps);
}

/* Asked with a finger, then answered with the knob. Covers: RBP-015-32 */
void test_a_question_asked_by_touch(void)
{
    ask(two);
    tick();
    TEST_ASSERT_EQUAL_HEX32(0, checked); /* no key yet: as it always looked */
    key(RB_NAV_PUSH);
    TEST_ASSERT_EQUAL_STRING("CANCEL", answered);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_every_key);
    RUN_TEST(test_dropped_lines);
    RUN_TEST(test_cut_at_every_byte);
    RUN_TEST(test_the_gps_port_in_reads_cut_anywhere);
    RUN_TEST(test_the_bytes_of_two_ports_do_not_mix);
    RUN_TEST(test_the_gps_port_with_a_line_that_never_ends);
    RUN_TEST(test_a_full_queue_drops_the_new_keys);
    RUN_TEST(test_forty_lines_a_second_from_one_port);
    RUN_TEST(test_each_key_is_its_tap);
    RUN_TEST(test_nothing_during_the_boot_nor_after_it);
    RUN_TEST(test_the_tap_itself_waits_for_the_screens);
    RUN_TEST(test_the_start_screen_is_stored_once_5_s_after_the_last_step);
    RUN_TEST(test_the_start_screen_is_not_stored);
    RUN_TEST(test_a_question_starts_at_cancel);
    RUN_TEST(test_the_knob_chooses_and_stops_at_the_ends);
    RUN_TEST(test_any_other_key_cancels);
    RUN_TEST(test_a_question_asked_by_touch);
    return UNITY_END();
}
