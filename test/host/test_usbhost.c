/*
 * RBP-015-36: this unit as the USB host of a remote knob (main/RB/RB_UsbHost.c), with Espressif's
 * driver faked: one knob, which can be plugged in, pulled out, or stop with an error at any step.
 *
 * Not here: the bus itself, the power and the time a real knob takes to be recognised. Those need a bench.
 */
#include <string.h>
#include "unity.h"
#include "host_stubs.h"
#include "RB02_Defines.h"
#undef RB_ENABLE_USB_HOST
#define RB_ENABLE_USB_HOST 1
#include "RB_UsbHost.c"

struct cdc_dev_s
{
    int unused;
};
static struct cdc_dev_s port;
static cdc_acm_host_device_config_t cfg;
static bool plugged, isOpen, pulledWhileOpening;
static int opens, closes, closesWhileClosed;
static uint16_t vid, pid;
static int64_t clockUs;

esp_err_t usb_host_install(const usb_host_config_t *c) { (void)c; return ESP_OK; }
esp_err_t usb_host_lib_handle_events(TickType_t w, uint32_t *f) { (void)w; (void)f; return ESP_OK; }
esp_err_t cdc_acm_host_install(const cdc_acm_host_driver_config_t *c) { (void)c; return ESP_OK; }

static void event(cdc_acm_host_dev_event_t type)
{
    cdc_acm_host_dev_event_data_t e = {.type = type};
    if (type == CDC_ACM_HOST_DEVICE_DISCONNECTED)
        e.data.cdc_hdl = &port;
    cfg.event_cb(&e, cfg.user_arg);
}
esp_err_t cdc_acm_host_open(uint16_t v, uint16_t p, uint8_t itf, const cdc_acm_host_device_config_t *c, cdc_acm_dev_hdl_t *hdl)
{
    TEST_ASSERT_FALSE_MESSAGE(isOpen, "opened twice");
    TEST_ASSERT_EQUAL_UINT8(0, itf);
    vid = v;
    pid = p;
    cfg = *c;
    if (!plugged)
    {
        clockUs += c->connection_timeout_ms * 1000; /* it searches that long */
        host_stub_set_time_us(clockUs);
        *hdl = NULL;
        return ESP_FAIL;
    }
    opens++;
    isOpen = true;
    *hdl = &port;
    if (pulledWhileOpening)
    {
        pulledWhileOpening = plugged = false;
        event(CDC_ACM_HOST_DEVICE_DISCONNECTED);
    }
    return ESP_OK;
}
esp_err_t cdc_acm_host_close(cdc_acm_dev_hdl_t hdl)
{
    TEST_ASSERT_EQUAL_PTR(&port, hdl);
    if (!isOpen)
        closesWhileClosed++;
    isOpen = false;
    closes++;
    return ESP_OK;
}

static void run(int ms)
{
    for (int64_t end = clockUs + ms * 1000LL; clockUs < end;)
    {
        clockUs += STEP_MS * 1000;
        host_stub_set_time_us(clockUs);
        knob_step();
    }
}
static void send(const char *s)
{
    if (isOpen)
        TEST_ASSERT_TRUE(cfg.data_cb((const uint8_t *)s, strlen(s), cfg.user_arg));
}
static void pull(void)
{
    plugged = false;
    if (isOpen)
        event(CDC_ACM_HOST_DEVICE_DISCONNECTED);
}
#define UP "$RBCMD,NAV,,UP*2A\r\n"
#define DOWN "$RBCMD,NAV,,DOWN*3D\r\n"

void setUp(void)
{
    pull();
    run(1500);
    while (RB_Nav_Take() != RB_NAV_NONE)
    {
    }
    opens = closes = closesWhileClosed = 0;
}
void tearDown(void) { TEST_ASSERT_EQUAL_INT(0, closesWhileClosed); }

/* Covers: RBP-015-36 */
void test_every_key_from_the_knob(void)
{
    static const char *const lines[] = {UP, DOWN, "$RBCMD,NAV,,PUSH*31\r\n", "$RBCMD,NAV,,A*6E\r\n",
                                        "$RBCMD,NAV,,B*6D\r\n", "$RBCMD,NAV,,C*6C\r\n", "$RBCMD,NAV,,D*6B\r\n"};
    plugged = true;
    run(2000);
    TEST_ASSERT_EQUAL_HEX16(0x303A, vid);
    TEST_ASSERT_EQUAL_HEX16(0x1001, pid);
    TEST_ASSERT_EQUAL_UINT(0, cfg.out_buffer_size); /* nothing can be sent to it */
    for (int k = 0; k < 7; k++)
    {
        send(lines[k]);
        TEST_ASSERT_EQUAL_INT(RB_NAV_UP + k, RB_Nav_Take());
    }
    send("$RBDSP,11,,1.2,,A1B2C3D4E5F8,,,120,1,,,,,,1,0,esp32c3,RB-11-C3-KNOB*05\r\n$RBCMD,NAV,left,UP*2A\r\n");
    TEST_ASSERT_EQUAL_INT(RB_NAV_NONE, RB_Nav_Take());
}

void test_a_line_cut_at_every_byte(void)
{
    static const char two[] = UP DOWN;
    plugged = true;
    run(2000);
    for (int cut = 0; cut <= (int)strlen(two); cut++)
    {
        run(1100); /* 40 lines a second */
        cfg.data_cb((const uint8_t *)two, cut, NULL);
        cfg.data_cb((const uint8_t *)two + cut, strlen(two) - cut, NULL);
        TEST_ASSERT_EQUAL_INT(RB_NAV_UP, RB_Nav_Take());
        TEST_ASSERT_EQUAL_INT(RB_NAV_DOWN, RB_Nav_Take());
        TEST_ASSERT_EQUAL_INT(RB_NAV_NONE, RB_Nav_Take());
    }
}

/* Covers: RBP-015-36. The driver's part of the 3 s: the bus needs about half a second before it */
void test_old_presses_are_dropped_and_it_obeys_in_time(void)
{
    for (int phase = 0; phase < 1000; phase += 100) /* plugged in at any moment of the search */
    {
        pull();
        run(1500 + phase);
        const int64_t t0 = clockUs;
        plugged = true;
        while (!isOpen)
            run(100);
        for (int k = 0; k < 5; k++) /* pressed before it was plugged in */
        {
            send(UP);
            TEST_ASSERT_EQUAL_INT(RB_NAV_NONE, RB_Nav_Take());
            run(100);
        }
        while (RB_Nav_Take() == RB_NAV_NONE)
        {
            run(100);
            TEST_ASSERT_LESS_THAN_INT(1500000, (int)(clockUs - t0));
            send(UP);
        }
    }
}

/* Covers: RBP-015-36 */
void test_pulled_and_plugged_twenty_times_while_turning(void)
{
    for (int k = 0; k < 20; k++)
    {
        plugged = true;
        run(1500);
        send(UP "$RBCMD,NAV,,UP"); /* pulled in the middle of a line */
        pull();
        run(1500);
        TEST_ASSERT_EQUAL_INT(RB_NAV_UP, RB_Nav_Take());
        TEST_ASSERT_EQUAL_INT(RB_NAV_NONE, RB_Nav_Take());
    }
    TEST_ASSERT_EQUAL_INT(20, opens);
    TEST_ASSERT_EQUAL_INT(20, closes);
}

void test_half_a_line_is_not_finished_by_the_next_knob(void)
{
    plugged = true;
    run(1500);
    send("$RBCMD,NAV,,U");
    pull();
    plugged = true;
    run(1500);
    send("P*2A\r\n");
    TEST_ASSERT_EQUAL_INT(RB_NAV_NONE, RB_Nav_Take());
}

void test_pulled_while_it_is_being_opened(void)
{
    plugged = pulledWhileOpening = true;
    run(500);
    TEST_ASSERT_FALSE(isOpen);
    plugged = true;
    run(1500);
    send(UP);
    TEST_ASSERT_EQUAL_INT(RB_NAV_UP, RB_Nav_Take());
}

void test_after_an_error_it_is_opened_again(void)
{
    plugged = true;
    run(1500);
    event(CDC_ACM_HOST_ERROR);
    TEST_ASSERT_TRUE_MESSAGE(isOpen, "closed inside the driver's callback");
    run(2500);
    TEST_ASSERT_EQUAL_INT(2, opens);
    send(UP);
    TEST_ASSERT_EQUAL_INT(RB_NAV_UP, RB_Nav_Take());
}

void test_an_error_that_is_an_unplugging(void)
{
    plugged = true;
    run(1500);
    for (int k = 1; k <= 2; k++) /* the second time as the first */
    {
        event(CDC_ACM_HOST_ERROR);
        run(200);
        TEST_ASSERT_TRUE_MESSAGE(isOpen, "closed before the unplugging was reported");
        pull();
        run(3000);
        TEST_ASSERT_EQUAL_INT(k, closes); /* once, by the driver's callback */
        plugged = true;
        run(1500);
    }
    pull();
    run(1500);
    plugged = true;
    run(1500);
    send(UP);
    TEST_ASSERT_EQUAL_INT(RB_NAV_UP, RB_Nav_Take());
}

void test_a_knob_that_went_silent_is_opened_again(void)
{
    plugged = true;
    for (int k = 0; k < 6; k++) /* a minute with only its hello */
    {
        run(10000);
        send("$RBDSP,11\r\n");
    }
    TEST_ASSERT_EQUAL_INT(1, opens);
    run(33000); /* the driver lost it and did not say so */
    TEST_ASSERT_EQUAL_INT(2, opens);
    send(UP);
    TEST_ASSERT_EQUAL_INT(RB_NAV_UP, RB_Nav_Take());
}

void test_nothing_plugged_in_or_another_device(void)
{
    run(60000);
    TEST_ASSERT_EQUAL_INT(0, opens);
    TEST_ASSERT_EQUAL_INT(0, closes);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_every_key_from_the_knob);
    RUN_TEST(test_a_line_cut_at_every_byte);
    RUN_TEST(test_old_presses_are_dropped_and_it_obeys_in_time);
    RUN_TEST(test_pulled_and_plugged_twenty_times_while_turning);
    RUN_TEST(test_half_a_line_is_not_finished_by_the_next_knob);
    RUN_TEST(test_pulled_while_it_is_being_opened);
    RUN_TEST(test_after_an_error_it_is_opened_again);
    RUN_TEST(test_an_error_that_is_an_unplugging);
    RUN_TEST(test_a_knob_that_went_silent_is_opened_again);
    RUN_TEST(test_nothing_plugged_in_or_another_device);
    return UNITY_END();
}
