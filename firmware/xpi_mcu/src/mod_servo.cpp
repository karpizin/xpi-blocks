// Servo module: <node>/servos (std_msgs/Float32MultiArray, degrees). Hobby servos straight on
// the board's pins (ESP32: LEDC channels 4..7 at 50 Hz; Pico: PIO through the Servo library)
// or up to 16 on a PCA9685 (I2C). Rate-limited by XPI_SERVO_SPEED_DPS; no pulse before the
// first command, so nothing jumps at power-on.
#include "xpi_mcu.h"

#if XPI_SERVO != XPI_SERVO_NONE

#include <std_msgs/msg/float32_multi_array.h>

#if XPI_SERVO == XPI_SERVO_DIRECT && defined(ARDUINO_ARCH_RP2040)
#include <Servo.h>
#endif

namespace xpi {

#if XPI_SERVO == XPI_SERVO_DIRECT
#ifndef XPI_SERVO_PINS
#error "XPI_SERVO_DIRECT needs XPI_SERVO_PINS, e.g. -DXPI_SERVO_PINS=\"{12,14}\""
#endif
static const int kPins[] = XPI_SERVO_PINS;
static const int kCount = sizeof(kPins) / sizeof(kPins[0]);
#if defined(CONFIG_IDF_TARGET_ESP32C3)
static_assert(kCount <= 2, "ESP32-C3: LEDC channels 4 and 5 are left for servos (0-3 drive the motors)");
#else
static_assert(kCount <= 4, "up to 4 servos on pins; more: XPI_SERVO_PCA9685");
#endif
#else
static const int kCount = XPI_SERVO_COUNT;
static_assert(kCount >= 1 && kCount <= 16, "PCA9685: 1..16 channels");
#endif

static const uint32_t kPeriodMs = 20;            // 50 Hz updates
static ServoShape g_shape;
static Slew g_slew[kCount];
static float g_target[kCount];
static bool g_on[kCount];                        // got a first command
static uint32_t g_last_ms = 0;
static bool g_hw_ok = false;
static uint32_t g_commands = 0;
static char g_status[32];

static rcl_subscription_t g_sub;
static bool g_have_sub = false;
static std_msgs__msg__Float32MultiArray g_msg;
static float g_msg_data[16];
static std_msgs__msg__MultiArrayDimension g_msg_dims[2];
static char g_msg_labels[2][16];
static char g_topic[48];

// ----------------------------------------------------------------------------- output
#if XPI_SERVO == XPI_SERVO_DIRECT
#if defined(ARDUINO_ARCH_ESP32)
static const int kChannel0 = 4;
static const int kBits = 14;
static void out_setup() {
    for (int i = 0; i < kCount; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
        ledcAttach(kPins[i], 50, kBits);
#else
        ledcSetup(kChannel0 + i, 50, kBits);
        ledcAttachPin(kPins[i], kChannel0 + i);
#endif
    }
    g_hw_ok = true;
}
static void out_write(int i, float us) {
    uint32_t duty = (uint32_t)(us / 20000.0f * ((1u << kBits) - 1) + 0.5f);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(kPins[i], duty);
#else
    ledcWrite(kChannel0 + i, duty);
#endif
}
#else
static Servo g_servo[kCount];
static void out_setup() { g_hw_ok = true; }
static void out_write(int i, float us) {
    if (!g_servo[i].attached()) g_servo[i].attach(kPins[i], (int)XPI_SERVO_MIN_US, (int)XPI_SERVO_MAX_US);
    g_servo[i].writeMicroseconds((int)(us + 0.5f));
}
#endif

#else  // PCA9685
static uint8_t g_prescale = 121;
static uint32_t g_retry_ms = 0;
static void out_setup() {
    i2c_begin();
    g_prescale = pca9685_prescale(50.0f);
    bool ok = i2c_write_reg(XPI_PCA9685_ADDR, 0x00, 0x10);          // MODE1: sleep (to set prescale)
    ok = ok && i2c_write_reg(XPI_PCA9685_ADDR, 0xFE, g_prescale);
    ok = ok && i2c_write_reg(XPI_PCA9685_ADDR, 0x01, 0x04);          // MODE2: totem pole outputs
    ok = ok && i2c_write_reg(XPI_PCA9685_ADDR, 0x00, 0x20);          // wake, register auto-increment
    delayMicroseconds(600);                                          // oscillator start-up
    for (int i = 0; ok && i < kCount; i++)                           // all channels off until commanded
        ok = i2c_write_reg(XPI_PCA9685_ADDR, 0x06 + 4 * i + 3, 0x10);
    g_hw_ok = ok;
}
static void out_write(int i, float us) {
    uint16_t off = pca9685_ticks(us, g_prescale);
    uint8_t base = 0x06 + 4 * i;                                     // LEDn_ON_L
    bool ok = i2c_write_reg(XPI_PCA9685_ADDR, base + 0, 0) && i2c_write_reg(XPI_PCA9685_ADDR, base + 1, 0) &&
              i2c_write_reg(XPI_PCA9685_ADDR, base + 2, off & 0xFF) && i2c_write_reg(XPI_PCA9685_ADDR, base + 3, off >> 8);
    if (!ok) g_hw_ok = false;
}
#endif

// ----------------------------------------------------------------------------- module
static void on_command(const void *msgin) {
    const std_msgs__msg__Float32MultiArray *m = (const std_msgs__msg__Float32MultiArray *)msgin;
    size_t n = m->data.size < (size_t)kCount ? m->data.size : (size_t)kCount;
    for (size_t i = 0; i < n; i++)
        if (isfinite(m->data.data[i])) { g_target[i] = m->data.data[i]; g_on[i] = true; }
    g_commands++;
}

static void setup() {
    g_shape.min_us = XPI_SERVO_MIN_US;
    g_shape.max_us = XPI_SERVO_MAX_US;
    for (int i = 0; i < kCount; i++) { g_slew[i].rate = XPI_SERVO_SPEED_DPS; g_target[i] = NAN; g_on[i] = false; }
    // static storage for the incoming message (no allocation): data and an optional layout
    g_msg.data.data = g_msg_data;
    g_msg.data.size = 0;
    g_msg.data.capacity = 16;
    for (int i = 0; i < 2; i++) set_ros_string(g_msg_dims[i].label, g_msg_labels[i], sizeof(g_msg_labels[i]));
    g_msg.layout.dim.data = g_msg_dims;
    g_msg.layout.dim.size = 0;
    g_msg.layout.dim.capacity = 2;
    out_setup();
}

static bool create(rcl_node_t *node, rclc_executor_t *executor) {
    make_topic(g_topic, sizeof(g_topic), "servos");
    if (rclc_subscription_init_default(&g_sub, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
                                       g_topic) != RCL_RET_OK)
        return false;
    g_have_sub = true;
    return rclc_executor_add_subscription(executor, &g_sub, &g_msg, on_command, ON_NEW_DATA) == RCL_RET_OK;
}

static void destroy(rcl_node_t *node) {
    if (g_have_sub) soft(rcl_subscription_fini(&g_sub, node));
    g_have_sub = false;
}

static void poll(uint32_t now_ms, bool) {
    uint32_t since = now_ms - g_last_ms;
    if (since < kPeriodMs) return;
    g_last_ms = now_ms;
#if XPI_SERVO == XPI_SERVO_PCA9685
    if (!g_hw_ok) {
        if ((uint32_t)(now_ms - g_retry_ms) < 2000) return;
        g_retry_ms = now_ms;
        out_setup();
        if (!g_hw_ok) return;
        for (int i = 0; i < kCount; i++) g_slew[i].value = NAN;      // rewrite every position
    }
#endif
    for (int i = 0; i < kCount; i++) {
        if (!g_on[i]) continue;
        float before = g_slew[i].value;
        float deg = g_slew[i].update(g_target[i], since * 1e-3f);
        if (deg != before) out_write(i, g_shape.pulse_us(deg));
    }
}

static const char *status() {
    if (!g_hw_ok) snprintf(g_status, sizeof(g_status), "PCA9685 absent (0x%02x)", XPI_PCA9685_ADDR);
    else snprintf(g_status, sizeof(g_status), "%d servos, %lu commands", kCount, (unsigned long)g_commands);
    return g_status;
}

const Module kServoModule = {"servos", 1, setup, create, destroy, poll, status};

}  // namespace xpi

#endif
