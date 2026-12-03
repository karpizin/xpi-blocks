// Host tests of the board-independent firmware logic: pio test -e native
#include <unity.h>

#include <xpi_core.h>

using namespace xpi;

void setUp() {}
void tearDown() {}

// ----------------------------------------------------------------------------- quadrature
// Levels (A, B) of one full cycle with A leading = forward.
static const bool kFwd[4][2] = {{true, false}, {true, true}, {false, true}, {false, false}};

static void turn(Quadrature &q, int cycles) {
    for (int c = 0; c < (cycles < 0 ? -cycles : cycles); c++)
        for (int i = 0; i < 4; i++) {
            int k = cycles > 0 ? i : 2 - i;          // reverse: 01 11 10 00 from 00
            if (k < 0) k += 4;
            q.update(kFwd[k][0], kFwd[k][1]);
        }
}

void test_quadrature_counts_four_per_cycle_both_ways() {
    Quadrature q;
    q.begin(false, false);
    turn(q, 10);
    TEST_ASSERT_EQUAL_INT32(40, q.count);
    turn(q, -3);
    TEST_ASSERT_EQUAL_INT32(28, q.count);
    TEST_ASSERT_EQUAL_UINT32(0, q.errors);
}

void test_quadrature_ignores_repeats_and_counts_jumps_as_errors() {
    Quadrature q;
    q.begin(false, false);
    q.update(false, false);                         // same level again (bounce on one line)
    TEST_ASSERT_EQUAL_INT32(0, q.count);
    q.update(true, true);                           // both lines changed: missed edge
    TEST_ASSERT_EQUAL_INT32(0, q.count);
    TEST_ASSERT_EQUAL_UINT32(1, q.errors);
}

void test_quadrature_wraps_like_int32() {
    Quadrature q;
    q.begin(false, false);
    q.count = INT32_MAX;
    q.update(true, false);
    TEST_ASSERT_EQUAL_INT32(INT32_MIN, q.count);
}

// ----------------------------------------------------------------------------- velocity
void test_velocity_estimate_and_wrap() {
    VelocityEstimator v;
    v.alpha = 1.0f;
    v.update(0, 0.01f);                             // first call only primes
    TEST_ASSERT_EQUAL_FLOAT(0.0f, v.value);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 1000.0f, v.update(10, 0.01f));
    v.reset(INT32_MAX - 4);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 1000.0f, v.update(INT32_MIN + 5, 0.01f));   // +10 across the wrap
}

void test_velocity_filter_converges() {
    VelocityEstimator v;
    v.alpha = 0.3f;
    v.reset(0);
    int32_t c = 0;
    for (int i = 0; i < 50; i++) { c += 5; v.update(c, 0.01f); }
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 500.0f, v.value);
}

// ----------------------------------------------------------------------------- controller
void test_open_loop_passes_command_through_clamped() {
    WheelController w;                              // max_ticks_per_s = 0
    TEST_ASSERT_EQUAL_FLOAT(0.4f, w.update(0.4f, 0, 0.01f));
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, w.update(-3.0f, 0, 0.01f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.update(NAN, 0, 0.01f));
}

void test_zero_command_stops_at_once_and_clears_integral() {
    WheelController w;
    w.max_ticks_per_s = 1000; w.ki = 5.0f;
    for (int i = 0; i < 100; i++) w.update(0.5f, 0.0f, 0.01f);   // stalled wheel: integral grows
    TEST_ASSERT_TRUE(w.integral > 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.update(0.0f, 300.0f, 0.01f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, w.integral);
}

// A simple motor model: speed follows duty with a lag; full duty = 1000 ticks/s, but a load
// makes it 20 % slower. The loop must bring it to the commanded speed anyway.
void test_closed_loop_reaches_setpoint_under_load() {
    WheelController w;
    w.max_ticks_per_s = 1000; w.kp = 0.5f; w.ki = 4.0f; w.feedforward = 1.0f;
    float speed = 0, dt = 0.01f;
    for (int i = 0; i < 400; i++) {
        float duty = w.update(0.5f, speed, dt);
        float target = duty * 800.0f;
        speed += (target - speed) * 0.2f;
    }
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 500.0f, speed);
}

void test_no_windup_while_saturated() {
    WheelController w;
    w.max_ticks_per_s = 1000; w.ki = 10.0f;
    for (int i = 0; i < 500; i++) TEST_ASSERT_EQUAL_FLOAT(1.0f, w.update(1.0f, 0.0f, 0.01f));
    float stuck = w.integral;
    TEST_ASSERT_TRUE(stuck < 0.1f);                 // not 5 s worth of error
    // wheel free again and too fast: output leaves saturation within a few steps
    float out = 1.0f;
    for (int i = 0; i < 5; i++) out = w.update(1.0f, 1500.0f, 0.01f);
    TEST_ASSERT_TRUE(out < 1.0f);
}

// ----------------------------------------------------------------------------- watchdog
void test_watchdog_times_out_and_handles_millis_wrap() {
    CommandWatchdog wd;
    wd.timeout_ms = 500;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, wd.get(0));       // never commanded
    wd.set(0.7f, 1000);
    TEST_ASSERT_EQUAL_FLOAT(0.7f, wd.get(1500));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, wd.get(1501));
    wd.set(-0.3f, 0xFFFFFFF0u);                      // just before millis() wraps
    TEST_ASSERT_EQUAL_FLOAT(-0.3f, wd.get(0x00000100u));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, wd.get(0x00000200u));
    wd.set(NAN, 10);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, wd.get(10));
    wd.set(5.0f, 10);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, wd.get(10));
}

// ----------------------------------------------------------------------------- agent link
struct FakeAgent {
    bool up = false;
    int created = 0, destroyed = 0;
    bool fail_create = false;
};

static LinkState step(AgentLink &l, FakeAgent &a, uint32_t now) {
    return l.step(now, [&] { return a.up; },
                  [&] { a.created++; return !a.fail_create; },
                  [&] { a.destroyed++; });
}

void test_link_connects_and_recovers() {
    AgentLink l;
    FakeAgent a;
    uint32_t t = 0;
    for (; t < 2000; t += 10) step(l, a, t);
    TEST_ASSERT_TRUE(l.state == LinkState::WaitingAgent);
    TEST_ASSERT_EQUAL(0, a.created);

    a.up = true;
    for (int i = 0; i < 100 && l.state != LinkState::Connected; i++, t += 10) step(l, a, t);
    TEST_ASSERT_TRUE(l.state == LinkState::Connected);
    TEST_ASSERT_EQUAL(1, a.created);

    a.up = false;                                   // agent stopped / cable pulled
    uint32_t lost_at = t;
    while (l.state == LinkState::Connected) { t += 10; step(l, a, t); }
    TEST_ASSERT_TRUE(t - lost_at >= 2000);          // three missed pings, one per second
    TEST_ASSERT_TRUE(t - lost_at <= 3100);
    step(l, a, t += 10);                            // Disconnected -> destroy
    TEST_ASSERT_EQUAL(1, a.destroyed);
    TEST_ASSERT_EQUAL_UINT32(1, l.reconnects);

    a.up = true;
    for (int i = 0; i < 100 && l.state != LinkState::Connected; i++, t += 10) step(l, a, t);
    TEST_ASSERT_EQUAL(2, a.created);
}

void test_link_single_lost_ping_is_tolerated() {
    AgentLink l;
    FakeAgent a;
    a.up = true;
    uint32_t t = 0;
    for (int i = 0; i < 10; i++, t += 500) step(l, a, t);
    TEST_ASSERT_TRUE(l.state == LinkState::Connected);
    a.up = false;
    t += 1000; step(l, a, t);
    a.up = true;
    for (int i = 0; i < 10; i++) { t += 1000; step(l, a, t); }
    TEST_ASSERT_TRUE(l.state == LinkState::Connected);
    TEST_ASSERT_EQUAL(0, a.destroyed);
}

void test_link_failed_create_cleans_up() {
    AgentLink l;
    FakeAgent a;
    a.up = true; a.fail_create = true;
    uint32_t t = 0;
    for (int i = 0; i < 4; i++, t += 500) step(l, a, t);
    TEST_ASSERT_TRUE(l.state != LinkState::Connected);
    TEST_ASSERT_TRUE(a.created >= 1);
    TEST_ASSERT_EQUAL(a.created, a.destroyed);       // half-made entities are released
}

// ----------------------------------------------------------------------------- battery
void test_battery_divider_and_average() {
    BatteryMonitor b;
    b.adc_ref = 3.3f; b.adc_max = 4095.0f; b.divider = (100.0f + 22.0f) / 22.0f;
    float v = b.update(2482);                        // 2.0 V at the pin
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 11.09f, v);      // first sample taken as is
    for (int i = 0; i < 200; i++) b.update(0);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, b.volts);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_quadrature_counts_four_per_cycle_both_ways);
    RUN_TEST(test_quadrature_ignores_repeats_and_counts_jumps_as_errors);
    RUN_TEST(test_quadrature_wraps_like_int32);
    RUN_TEST(test_velocity_estimate_and_wrap);
    RUN_TEST(test_velocity_filter_converges);
    RUN_TEST(test_open_loop_passes_command_through_clamped);
    RUN_TEST(test_zero_command_stops_at_once_and_clears_integral);
    RUN_TEST(test_closed_loop_reaches_setpoint_under_load);
    RUN_TEST(test_no_windup_while_saturated);
    RUN_TEST(test_watchdog_times_out_and_handles_millis_wrap);
    RUN_TEST(test_link_connects_and_recovers);
    RUN_TEST(test_link_single_lost_ping_is_tolerated);
    RUN_TEST(test_link_failed_create_cleans_up);
    RUN_TEST(test_battery_divider_and_average);
    return UNITY_END();
}
