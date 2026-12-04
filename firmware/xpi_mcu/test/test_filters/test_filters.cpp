// Host tests of xpi_filters.h: pio test -e native
#include <unity.h>

#include <xpi_filters.h>

using namespace xpi;

void setUp() {}
void tearDown() {}

static const float kPi = 3.14159265f;

// ----------------------------------------------------------------------------- Madgwick
void test_madgwick_level_and_still_stays_identity() {
    Madgwick m;
    for (int i = 0; i < 500; i++) m.update(0, 0, 0, 0, 0, kGravity, 0.01f);
    float r, p, y;
    quat_to_euler(m.q, r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0f, r);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0f, p);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0f, y);
}

// Tilted 30 deg about x: gravity in the sensor frame is (0, g sin30, g cos30).
void test_madgwick_starts_from_the_measured_tilt() {
    Madgwick m;
    float a = 30.0f * kDegToRad;
    m.update(0, 0, 0, 0, kGravity * sinf(a), kGravity * cosf(a), 0.01f);
    float r, p, y;
    quat_to_euler(m.q, r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, a, r);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, p);
    // and holds it
    for (int i = 0; i < 300; i++) m.update(0, 0, 0, 0, kGravity * sinf(a), kGravity * cosf(a), 0.01f);
    quat_to_euler(m.q, r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, a, r);
}

// ROS axes (x forward, z up): a body pitched by +p about y measures "up" as g(-sin p, 0, cos p)
void test_madgwick_pitch_sign_matches_ros() {
    Madgwick m;
    float p = 20.0f * kDegToRad;
    m.update(0, 0, 0, -kGravity * sinf(p), 0, kGravity * cosf(p), 0.01f);
    float r, pp, y;
    quat_to_euler(m.q, r, pp, y);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, p, pp);
}

// Turning at 90 deg/s about z for 1 s, level: yaw +90 deg (the gyro alone gives yaw).
void test_madgwick_integrates_yaw_rate() {
    Madgwick m;
    float w = 90.0f * kDegToRad;
    for (int i = 0; i < 100; i++) m.update(0, 0, w, 0, 0, kGravity, 0.01f);
    float r, p, y;
    quat_to_euler(m.q, r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, kPi / 2, y);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, r);
}

// Starts level, but the accelerometer says 30 deg: converges within a few seconds at beta 0.1.
void test_madgwick_converges_to_gravity() {
    Madgwick m;
    m.update(0, 0, 0, 0, 0, kGravity, 0.01f);           // initialised level
    float a = 30.0f * kDegToRad;
    for (int i = 0; i < 600; i++) m.update(0, 0, 0, 0, kGravity * sinf(a), kGravity * cosf(a), 0.01f);
    float r, p, y;
    quat_to_euler(m.q, r, p, y);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, a, r);
}

void test_madgwick_ignores_nan_and_bad_dt() {
    Madgwick m;
    m.update(0, 0, 0, 0, 0, kGravity, 0.01f);
    m.update(NAN, 0, 0, 0, 0, kGravity, 0.01f);
    m.update(1, 0, 0, 0, 0, kGravity, 0.0f);
    m.update(1, 0, 0, 0, 0, kGravity, -1.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0f, m.q.w);
}

// ----------------------------------------------------------------------------- gyro bias
void test_gyro_bias_mean_and_restart_on_motion() {
    GyroBias b;
    b.samples = 50;
    for (int i = 0; i < 30; i++) b.add(0.01f, -0.02f, 0.005f);
    b.add(0.5f, 0, 0);                                   // picked up / bumped
    TEST_ASSERT_EQUAL(1, b.restarts);
    TEST_ASSERT_FALSE(b.done);
    for (int i = 0; i < 50; i++) b.add(0.01f, -0.02f, 0.005f);
    TEST_ASSERT_TRUE(b.done);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.01f, b.bias[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, -0.02f, b.bias[1]);
}

// ----------------------------------------------------------------------------- conversions
void test_mpu6050_conversion() {
    // +1 g on z (8192), -0.5 g on x (-4096), 65.5 = 1 deg/s on gyro z, temp raw 0 -> 36.53 C
    uint8_t raw[14] = {0xF0, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0, 0, 0, 0, 0x00, 0x42};
    raw[12] = 0x00; raw[13] = 0x41;                      // 65 (close to 65.5)
    ImuSample s = mpu6050_convert(raw);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, -0.5f * kGravity, s.ax);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, kGravity, s.az);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 65.0f / 65.5f * kDegToRad, s.gz);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 36.53f, s.temp_c);
}

void test_bno055_conversion() {
    uint8_t q[8] = {0x00, 0x40, 0, 0, 0, 0, 0, 0};       // w = 16384 -> 1.0
    Quat qq = bno055_quat(q);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0f, qq.w);
    uint8_t g[6] = {0x84, 0x03, 0x7C, 0xFC, 0, 0};       // 900 -> 1 rad/s, -900 -> -1 rad/s
    float x, y, z;
    bno055_vec(g, 900.0f, x, y, z);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0f, x);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, -1.0f, y);
}

// ----------------------------------------------------------------------------- median / EMA
void test_median_drops_spikes() {
    MedianFilter<5> f;
    float out = 0;
    float in[] = {1.0f, 1.0f, 5.0f, 1.0f, 1.0f, 0.0f, 1.0f};
    for (float v : in) out = f.update(v);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, out);
    MedianFilter<3> g;
    TEST_ASSERT_EQUAL_FLOAT(2.0f, g.update(2.0f));
    TEST_ASSERT_EQUAL_FLOAT(2.5f, g.update(3.0f));      // even count: mean of the middle two
    TEST_ASSERT_EQUAL_FLOAT(3.0f, g.update(INFINITY));  // +inf sorts last
}

void test_ema() {
    Ema e;
    e.alpha = 0.5f;
    TEST_ASSERT_EQUAL_FLOAT(4.0f, e.update(4.0f));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, e.update(0.0f));
}

// ----------------------------------------------------------------------------- debounce
void test_debounce() {
    Debouncer d;
    d.stable_ms = 20;
    TEST_ASSERT_FALSE(d.update(true, 0));                // primes
    TEST_ASSERT_FALSE(d.update(false, 5));               // bounce
    TEST_ASSERT_FALSE(d.update(true, 8));
    TEST_ASSERT_FALSE(d.update(false, 10));
    TEST_ASSERT_FALSE(d.update(false, 29));
    TEST_ASSERT_TRUE(d.update(false, 30));               // 20 ms stable
    TEST_ASSERT_FALSE(d.state);
    TEST_ASSERT_FALSE(d.update(false, 100));
}

// ----------------------------------------------------------------------------- HC-SR04
void test_echo_to_metres() {
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 1.0f, echo_to_metres(5824, 20.0f));   // 343.4 m/s: 2 m in 5824 us
    TEST_ASSERT_TRUE(isinf(echo_to_metres(0)));
    TEST_ASSERT_TRUE(isinf(echo_to_metres(30000)));                       // > 4 m
    TEST_ASSERT_TRUE(echo_to_metres(5824, 0.0f) < 0.97f);                  // slower sound when cold
}

// ----------------------------------------------------------------------------- obstacle gate
void test_obstacle_gate() {
    ObstacleGate g;
    g.stop_m = 0.2f; g.slow_m = 0.6f;
    float a = 0.5f, b = 0.5f;
    g.apply(a, b, 1.0f, 10);                              // clear
    TEST_ASSERT_EQUAL_FLOAT(0.5f, a);
    TEST_ASSERT_FALSE(g.blocking);
    a = 0.5f; b = 0.5f;
    g.apply(a, b, 0.1f, 10);                              // too close: no forward motion
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, a);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, b);
    TEST_ASSERT_TRUE(g.blocking);
    a = 0.5f; b = 0.5f;
    g.apply(a, b, 0.4f, 10);                              // half-way in the slow zone
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.25f, a);
    a = 0.6f; b = 0.2f;                                   // forward 0.4 + turn
    g.apply(a, b, 0.1f, 10);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.2f, a);              // the turn stays
    TEST_ASSERT_FLOAT_WITHIN(1e-6, -0.2f, b);
    a = -0.5f; b = -0.5f;                                 // reversing away: untouched
    g.apply(a, b, 0.05f, 10);
    TEST_ASSERT_EQUAL_FLOAT(-0.5f, a);
    a = 0.5f; b = 0.5f;                                   // stale reading, fail-safe
    g.apply(a, b, 2.0f, 1000);
    TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, a);
    g.fail_safe = false;
    a = 0.5f; b = 0.5f;
    g.apply(a, b, 2.0f, 1000);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, a);
    g.stop_m = 0;                                         // off
    a = 0.5f; b = 0.5f;
    g.apply(a, b, 0.01f, 10);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, a);
    g.stop_m = 0.2f;                                      // +inf = nothing in range
    g.apply(a, b, INFINITY, 10);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, a);
}

// ----------------------------------------------------------------------------- servos
void test_servo_pulse_and_slew() {
    ServoShape s;
    TEST_ASSERT_EQUAL_FLOAT(1500.0f, s.pulse_us(90));
    TEST_ASSERT_EQUAL_FLOAT(500.0f, s.pulse_us(-20));
    TEST_ASSERT_EQUAL_FLOAT(2500.0f, s.pulse_us(500));
    Slew sl;
    sl.rate = 100.0f;                                      // deg/s
    TEST_ASSERT_EQUAL_FLOAT(90.0f, sl.update(90.0f, 0.02f));   // first target: at once
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 92.0f, sl.update(180.0f, 0.02f));
    for (int i = 0; i < 100; i++) sl.update(180.0f, 0.02f);
    TEST_ASSERT_EQUAL_FLOAT(180.0f, sl.value);
    TEST_ASSERT_EQUAL_FLOAT(180.0f, sl.update(NAN, 0.02f));    // NaN: hold
}

void test_pca9685_math() {
    uint8_t p = pca9685_prescale(50.0f);
    TEST_ASSERT_EQUAL_UINT8(121, p);                      // datasheet example: 25 MHz, 50 Hz
    uint16_t t = pca9685_ticks(1500.0f, p);
    TEST_ASSERT_UINT16_WITHIN(2, 307, t);                 // 1.5 ms of a ~20 ms period
    TEST_ASSERT_EQUAL_UINT8(3, pca9685_prescale(5000.0f));
}

void test_led_level() {
    TEST_ASSERT_EQUAL_UINT8(255, led_level(1.0f));
    TEST_ASSERT_EQUAL_UINT8(0, led_level(0.0f));
    TEST_ASSERT_EQUAL_UINT8(55, led_level(0.5f));         // 0.5^2.2 = 0.218
    TEST_ASSERT_EQUAL_UINT8(128, led_level(1.0f, 0.5f));
    TEST_ASSERT_EQUAL_UINT8(0, led_level(NAN));
    TEST_ASSERT_EQUAL_UINT8(255, led_level(7.0f));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_madgwick_level_and_still_stays_identity);
    RUN_TEST(test_madgwick_starts_from_the_measured_tilt);
    RUN_TEST(test_madgwick_pitch_sign_matches_ros);
    RUN_TEST(test_madgwick_integrates_yaw_rate);
    RUN_TEST(test_madgwick_converges_to_gravity);
    RUN_TEST(test_madgwick_ignores_nan_and_bad_dt);
    RUN_TEST(test_gyro_bias_mean_and_restart_on_motion);
    RUN_TEST(test_mpu6050_conversion);
    RUN_TEST(test_bno055_conversion);
    RUN_TEST(test_median_drops_spikes);
    RUN_TEST(test_ema);
    RUN_TEST(test_debounce);
    RUN_TEST(test_echo_to_metres);
    RUN_TEST(test_obstacle_gate);
    RUN_TEST(test_servo_pulse_and_slew);
    RUN_TEST(test_pca9685_math);
    RUN_TEST(test_led_level);
    return UNITY_END();
}
