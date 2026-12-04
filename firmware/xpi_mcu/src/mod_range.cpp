// Range module: <node>/range (sensor_msgs/Range) from an HC-SR04 (echo timed by interrupts,
// never by busy waiting) or a VL53L0X (I2C), median of 5. The latest reading also feeds the
// obstacle gate of the control loop (range_latest()).
#include "xpi_mcu.h"

#if XPI_RANGE != XPI_RANGE_NONE

#include <sensor_msgs/msg/range.h>

#if XPI_RANGE == XPI_RANGE_VL53L0X
#include <VL53L0X.h>
#endif

namespace xpi {

static rcl_publisher_t g_pub;
static bool g_have_pub = false;
static sensor_msgs__msg__Range g_msg;
static char g_topic[48];
static char g_frame[] = XPI_RANGE_FRAME;
static char g_status[32] = "starting";

static MedianFilter<5> g_median;
static bool g_new = false;
static float g_value = INFINITY;

// for the control core: metres as raw bits + time, read with atomics
static uint32_t g_shared_bits = 0;
static uint32_t g_shared_ms = 0;
static bool g_shared_valid = false;

static void share(float m, uint32_t now_ms) {
    uint32_t bits;
    memcpy(&bits, &m, 4);
    store(g_shared_bits, bits);
    store(g_shared_ms, now_ms);
    store(g_shared_valid, true);
}

bool range_latest(uint32_t now_ms, float &metres, uint32_t &age_ms) {
    if (!load(g_shared_valid)) { metres = NAN; age_ms = UINT32_MAX; return true; }
    uint32_t bits = load(g_shared_bits);
    memcpy(&metres, &bits, 4);
    age_ms = now_ms - load(g_shared_ms);
    return true;
}

#if XPI_RANGE == XPI_RANGE_HCSR04
#if XPI_PIN_TRIG < 0 || XPI_PIN_ECHO < 0
#error "XPI_RANGE_HCSR04 needs XPI_PIN_TRIG and XPI_PIN_ECHO"
#endif
static const uint32_t kPeriodMs = 60;            // datasheet: >= 60 ms between pings (echoes die out)
static const uint32_t kEchoTimeoutUs = 30000;    // ~5 m there and back
static const float kMaxM = 4.0f, kMinM = 0.02f;
static volatile uint32_t g_rise_us = 0, g_width_us = 0;
static volatile bool g_echo_done = false;
static uint32_t g_ping_ms = 0;
static bool g_waiting = false;

#if defined(ARDUINO_ARCH_ESP32)
static void IRAM_ATTR echo_isr() {
#else
static void echo_isr() {
#endif
    uint32_t now = micros();
    if (digitalRead(XPI_PIN_ECHO)) g_rise_us = now;
    else { g_width_us = now - g_rise_us; g_echo_done = true; }
}

static void sensor_setup() {
    pinMode(XPI_PIN_TRIG, OUTPUT);
    digitalWrite(XPI_PIN_TRIG, LOW);
    pinMode(XPI_PIN_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(XPI_PIN_ECHO), echo_isr, CHANGE);
    snprintf(g_status, sizeof(g_status), "ok");
}

// one reading when available: true + metres
static bool sensor_poll(uint32_t now_ms, float &m) {
    if (g_waiting) {
        if (g_echo_done) {
            g_waiting = false;
            m = echo_to_metres(g_width_us, XPI_AIR_TEMP_C, kMaxM);
            return true;
        }
        if ((uint32_t)(now_ms - g_ping_ms) * 1000u > kEchoTimeoutUs) {   // no echo: nothing in range
            g_waiting = false;
            m = INFINITY;
            return true;
        }
        return false;
    }
    if ((uint32_t)(now_ms - g_ping_ms) < kPeriodMs) return false;
    g_ping_ms = now_ms;
    g_echo_done = false;
    digitalWrite(XPI_PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(XPI_PIN_TRIG, LOW);
    g_waiting = true;
    return false;
}

static const uint8_t kRadiation = sensor_msgs__msg__Range__ULTRASOUND;
static const float kFov = 0.26f;                  // ~15 deg

#else  // VL53L0X
static VL53L0X g_tof;
static bool g_tof_ok = false;
static uint32_t g_retry_ms = 0;
static const float kMaxM = 2.0f, kMinM = 0.03f;

static bool tof_start() {
    g_tof.setTimeout(50);
    if (!g_tof.init()) return false;
    g_tof.startContinuous(0);                     // back to back, ~33 ms per reading
    return true;
}

static void sensor_setup() {
    i2c_begin();
    g_tof_ok = tof_start();
    snprintf(g_status, sizeof(g_status), g_tof_ok ? "ok" : "absent (0x29)");
}

static bool sensor_poll(uint32_t now_ms, float &m) {
    if (!g_tof_ok) {
        if ((uint32_t)(now_ms - g_retry_ms) < 2000) return false;
        g_retry_ms = now_ms;
        g_tof_ok = tof_start();
        snprintf(g_status, sizeof(g_status), g_tof_ok ? "ok" : "absent (0x29)");
        return false;
    }
    // data ready? (RESULT_INTERRUPT_STATUS) - reading only then never blocks
    if ((g_tof.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) == 0) return false;
    uint16_t mm = g_tof.readRangeContinuousMillimeters();
    if (g_tof.timeoutOccurred()) { g_tof_ok = false; snprintf(g_status, sizeof(g_status), "timeout"); return false; }
    m = (mm >= 8000 || mm / 1000.0f > kMaxM) ? INFINITY : mm / 1000.0f;   // 8190 / 8191: nothing seen
    return true;
}

static const uint8_t kRadiation = sensor_msgs__msg__Range__INFRARED;
static const float kFov = 0.44f;                  // 25 deg
#endif

static void setup() {
    set_ros_string(g_msg.header.frame_id, g_frame, sizeof(g_frame));
    g_msg.radiation_type = kRadiation;
    g_msg.field_of_view = kFov;
    g_msg.min_range = kMinM;
    g_msg.max_range = kMaxM;
    sensor_setup();
}

static bool create(rcl_node_t *node, rclc_executor_t *) {
    make_topic(g_topic, sizeof(g_topic), "range");
    g_have_pub = rclc_publisher_init_best_effort(&g_pub, node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
                                                 g_topic) == RCL_RET_OK;
    return g_have_pub;
}

static void destroy(rcl_node_t *node) {
    if (g_have_pub) soft(rcl_publisher_fini(&g_pub, node));
    g_have_pub = false;
}

static void poll(uint32_t now_ms, bool connected) {
    float m;
    if (sensor_poll(now_ms, m)) {
        if (m < kMinM) m = -INFINITY;             // closer than it can measure (Range convention)
        g_value = g_median.update(m);
        share(g_value, now_ms);
        g_new = true;
    }
    if (connected && g_have_pub && g_new) {
        g_new = false;
        stamp_now(g_msg.header.stamp);
        g_msg.range = g_value;
        soft(rcl_publish(&g_pub, &g_msg, NULL));
    }
}

static const char *status() {
    if (strcmp(g_status, "ok") == 0 || strncmp(g_status, "ok,", 3) == 0) {
        if (isinf(g_value)) snprintf(g_status, sizeof(g_status), "ok, %s", g_value > 0 ? "clear" : "too close");
        else snprintf(g_status, sizeof(g_status), "ok, %.2f m%s", (double)g_value, obstacle_blocking() ? ", blocking" : "");
    }
    return g_status;
}

const Module kRangeModule = {"range", 0, setup, create, destroy, poll, status};

}  // namespace xpi

#else

namespace xpi {
bool range_latest(uint32_t, float &metres, uint32_t &age_ms) { metres = NAN; age_ms = UINT32_MAX; return false; }
}

#endif
