// xpi_mcu: an ESP32 or Raspberry Pi Pico as a micro-ROS "smart block" of an xpi robot.
//
// Two DC motors (optionally speed-controlled from quadrature encoders), an emergency-stop
// button, a battery voltage divider, and optional peripheral modules (src/mod_*.cpp: IMU,
// range sensor with an obstacle gate, servos, LED strip, GPIO / ADC). Talks to the micro-ROS
// agent on the Pi over USB serial or Wi-Fi (UDP). Topics of the core (prefix = XPI_NODE_NAME):
//
//   sub  <node>/motor_a/cmd, <node>/motor_b/cmd   std_msgs/Float32  -1..1 (diff_drive_node output)
//   pub  <node>/motor_a/ticks, <node>/motor_b/ticks  std_msgs/Int32   cumulative X4 counts
//   pub  <node>/battery_voltage                    std_msgs/Float32  V
//   pub  <node>/estop                              std_msgs/Bool     button pressed / latched
//   pub  /diagnostics                              diagnostic_msgs/DiagnosticArray
//
// The control loop (PWM, speed loop, watchdog, stop button) runs on its own core / task at
// 100 Hz, apart from the micro-ROS traffic: a slow or blocked publish never delays a stop.
//
// Safety, all on the MCU, so it holds when the Pi, the agent or the cable fails:
//   * a motor whose command is older than XPI_CMD_TIMEOUT_MS stops;
//   * agent lost (3 missed pings) -> both motors stop, the board waits and reconnects;
//   * e-stop button -> both motors stop at once; after release they stay stopped until both
//     commands have been zero (or absent), so the robot does not jump off with a held stick.
#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>

#include <diagnostic_msgs/msg/diagnostic_array.h>
#include <diagnostic_msgs/msg/diagnostic_status.h>
#include <diagnostic_msgs/msg/key_value.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/int32.h>

#include <stdio.h>
#include <string.h>

#include "xpi_mcu.h"

#if !defined(MICRO_ROS_TRANSPORT_ARDUINO_SERIAL) && !defined(MICRO_ROS_TRANSPORT_ARDUINO_WIFI)
#error "xpi_mcu: board_microros_transport must be serial or wifi"
#endif

#if defined(ARDUINO_ARCH_RP2040)
#include <pico/critical_section.h>
#endif

#if defined(ARDUINO_ARCH_ESP32) && defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
#define XPI_LEDC_V3 1
#endif

using namespace xpi;

// ============================================================================= modules
static const Module *const kModules[] = {
#if XPI_IMU != XPI_IMU_NONE
    &kImuModule,
#endif
#if XPI_RANGE != XPI_RANGE_NONE
    &kRangeModule,
#endif
#if XPI_SERVO != XPI_SERVO_NONE
    &kServoModule,
#endif
#if XPI_PIN_LEDS >= 0
    &kLedStripModule,
#endif
#if XPI_HAS_GPIO_MODULE
    &kGpioModule,
#endif
    nullptr,   // keeps the array non-empty
};
static const int kModuleCount = sizeof(kModules) / sizeof(kModules[0]) - 1;

// Entities against the limits compiled into the micro-ROS library (xpi.meta). The library is
// built once per environment: after changing a .meta file run `pio run -e <env> -t clean_libmicroros`.
#include <rmw_microxrcedds_c/config.h>
#ifdef XPI_GPIO_IN_PINS
#define XPI_N_GPIO_IN 1
#else
#define XPI_N_GPIO_IN 0
#endif
#ifdef XPI_ADC_PINS
#define XPI_N_ADC 1
#else
#define XPI_N_ADC 0
#endif
#ifdef XPI_GPIO_OUT_PINS
#define XPI_N_GPIO_OUT 1
#else
#define XPI_N_GPIO_OUT 0
#endif
static_assert(RMW_UXRCE_MAX_PUBLISHERS >= 5 + (XPI_IMU != XPI_IMU_NONE) + (XPI_RANGE != XPI_RANGE_NONE) +
                                              XPI_N_GPIO_IN + XPI_N_ADC,
              "micro-ROS library built for fewer publishers: pio run -e <env> -t clean_libmicroros");
static_assert(RMW_UXRCE_MAX_SUBSCRIPTIONS >= 2 + (XPI_SERVO != XPI_SERVO_NONE) + 2 * (XPI_PIN_LEDS >= 0) + XPI_N_GPIO_OUT,
              "micro-ROS library built for fewer subscriptions: pio run -e <env> -t clean_libmicroros");

#if XPI_OBSTACLE_STOP_MM > 0 && XPI_RANGE == XPI_RANGE_NONE
#error "XPI_OBSTACLE_STOP_MM needs a range sensor (XPI_RANGE)"
#endif

// ============================================================================= hardware
struct MotorPins { int pwm, in1, in2; bool invert; };
static const MotorPins kMotor[2] = {
    {XPI_PIN_A_PWM, XPI_PIN_A_IN1, XPI_PIN_A_IN2, XPI_INVERT_A != 0},
    {XPI_PIN_B_PWM, XPI_PIN_B_IN1, XPI_PIN_B_IN2, XPI_INVERT_B != 0},
};
static const int kEncPins[2][2] = {{XPI_PIN_ENC_A1, XPI_PIN_ENC_A2}, {XPI_PIN_ENC_B1, XPI_PIN_ENC_B2}};
static const bool kEncInvert[2] = {XPI_INVERT_ENC_A != 0, XPI_INVERT_ENC_B != 0};
static const uint32_t kPwmMax = (1u << XPI_PWM_BITS) - 1;

static void pwm_setup(int pin, int channel) {
    if (pin < 0) return;
#if defined(ARDUINO_ARCH_ESP32)
#if XPI_LEDC_V3
    (void)channel;
    ledcAttach(pin, XPI_PWM_FREQ_HZ, XPI_PWM_BITS);
#else
    ledcSetup(channel, XPI_PWM_FREQ_HZ, XPI_PWM_BITS);
    ledcAttachPin(pin, channel);
#endif
#else
    (void)channel;
    pinMode(pin, OUTPUT);
    analogWriteFreq(XPI_PWM_FREQ_HZ);
    analogWriteRange(kPwmMax);
    analogWrite(pin, 0);
#endif
}

static void pwm_write(int pin, int channel, uint32_t duty) {
    if (pin < 0) return;
#if defined(ARDUINO_ARCH_ESP32)
#if XPI_LEDC_V3
    (void)channel;
    ledcWrite(pin, duty);
#else
    ledcWrite(channel, duty);
#endif
#else
    (void)channel;
    analogWrite(pin, duty);
#endif
}

[[maybe_unused]] static void pin_out(int pin, bool level) {
    if (pin >= 0) digitalWrite(pin, level ? HIGH : LOW);
}

// PWM channels (ESP32 core 2.x): 0, 1 = motor A, 2, 3 = motor B
static void motor_setup(int m) {
    const MotorPins &p = kMotor[m];
#if XPI_MOTOR_DRIVER == XPI_DRIVER_PWM_PWM
    pwm_setup(p.in1, 2 * m);
    pwm_setup(p.in2, 2 * m + 1);
#else
    pwm_setup(p.pwm, 2 * m);
    if (p.in1 >= 0) pinMode(p.in1, OUTPUT);
    if (p.in2 >= 0) pinMode(p.in2, OUTPUT);
    pin_out(p.in1, false);
    pin_out(p.in2, false);
#endif
}

// duty -1..1; 0 = coast (both inputs low)
static void motor_write(int m, float duty) {
    const MotorPins &p = kMotor[m];
    duty = clampf(isfinite(duty) ? duty : 0.0f, -1.0f, 1.0f);
    if (p.invert) duty = -duty;
    uint32_t mag = (uint32_t)(fabsf(duty) * kPwmMax + 0.5f);
#if XPI_MOTOR_DRIVER == XPI_DRIVER_PWM_PWM
    pwm_write(p.in1, 2 * m, duty > 0 ? mag : 0);
    pwm_write(p.in2, 2 * m + 1, duty < 0 ? mag : 0);
#else
    pin_out(p.in1, duty > 0);
    pin_out(p.in2, duty < 0);
    pwm_write(p.pwm, 2 * m, duty == 0.0f ? 0 : mag);
#endif
}

// ----------------------------------------------------------------------------- encoders
static Quadrature g_enc[2];

#if defined(ARDUINO_ARCH_ESP32)
#define XPI_ISR IRAM_ATTR
#else
#define XPI_ISR
#endif

static void XPI_ISR enc_isr0() { g_enc[0].update(digitalRead(kEncPins[0][0]), digitalRead(kEncPins[0][1])); }
static void XPI_ISR enc_isr1() { g_enc[1].update(digitalRead(kEncPins[1][0]), digitalRead(kEncPins[1][1])); }

static bool encoder_present(int m) { return kEncPins[m][0] >= 0 && kEncPins[m][1] >= 0; }

static void encoder_setup(int m) {
    if (!encoder_present(m)) return;
    pinMode(kEncPins[m][0], INPUT_PULLUP);    // GPIO34-39 on the ESP32 have no pull-ups: external
    pinMode(kEncPins[m][1], INPUT_PULLUP);
    g_enc[m].begin(digitalRead(kEncPins[m][0]), digitalRead(kEncPins[m][1]));
    void (*isr)() = m == 0 ? enc_isr0 : enc_isr1;
    attachInterrupt(digitalPinToInterrupt(kEncPins[m][0]), isr, CHANGE);
    attachInterrupt(digitalPinToInterrupt(kEncPins[m][1]), isr, CHANGE);
}

// 32-bit loads are atomic on both cores; the builtin keeps the compiler from caching
static int32_t encoder_count(int m) {
    int32_t c = __atomic_load_n(&g_enc[m].count, __ATOMIC_RELAXED);
    return kEncInvert[m] ? (int32_t)(0u - (uint32_t)c) : c;
}

static uint32_t encoder_errors(int m) { return __atomic_load_n(&g_enc[m].errors, __ATOMIC_RELAXED); }

// ----------------------------------------------------------------------------- battery
static BatteryMonitor g_battery;

static void battery_setup() {
    g_battery.divider = XPI_BATTERY_DIVIDER;
#if defined(ARDUINO_ARCH_ESP32)
    // analogReadMilliVolts uses the factory calibration of the ESP32 ADC (raw is not linear)
    g_battery.adc_ref = 1.0f;
    g_battery.adc_max = 1000.0f;
#else
    analogReadResolution(12);
    g_battery.adc_ref = XPI_ADC_REF;
    g_battery.adc_max = 4095.0f;
#endif
}

static void battery_sample() {
    if (XPI_PIN_BATTERY < 0) return;
#if defined(ARDUINO_ARCH_ESP32)
    g_battery.update(analogReadMilliVolts(XPI_PIN_BATTERY));
#else
    g_battery.update(analogRead(XPI_PIN_BATTERY));
#endif
}

// ============================================================================= shared state
// Written by one side (micro-ROS loop or control loop), read by the other: plain words through
// __atomic builtins, the command watchdogs under a lock (value and time belong together).
#if defined(ARDUINO_ARCH_ESP32)
static portMUX_TYPE g_lock = portMUX_INITIALIZER_UNLOCKED;
static void lock() { portENTER_CRITICAL(&g_lock); }
static void unlock() { portEXIT_CRITICAL(&g_lock); }
#else
static critical_section_t g_lock;          // both cores: interrupts off + hardware spin lock
static void lock() { critical_section_enter_blocking(&g_lock); }
static void unlock() { critical_section_exit(&g_lock); }
#endif

static CommandWatchdog g_cmd[2];           // under lock
static bool g_link_up = false;             // micro-ROS side -> control: agent connected
static bool g_hw_ready = false;            // setup() done: the control loop may run
static bool g_estop_pressed = false;       // control -> micro-ROS side
static bool g_estop_latched = false;       // released, but waiting for zero commands
static bool g_obstacle = false;            // control -> micro-ROS side: obstacle gate active
static uint32_t g_ctrl_gap_max_us = 0;     // longest time between control steps since last status

static void set_command(int m, float v, uint32_t now_ms) { lock(); g_cmd[m].set(v, now_ms); unlock(); }
static void clear_commands() { lock(); g_cmd[0].clear(); g_cmd[1].clear(); unlock(); }
static float get_command(int m, uint32_t now_ms) { lock(); float v = g_cmd[m].get(now_ms); unlock(); return v; }

// ============================================================================= control loop
// Owned by the control core / task only.
static WheelController g_ctrl[2];
static VelocityEstimator g_vel[2];
static bool g_vel_reset = true;

static AgentLink g_link;                   // micro-ROS side only
static bool g_estop_reported = false;      // micro-ROS side: last value sent on <node>/estop

// NC button: pressed (or wire broken) = pin pulled HIGH; NO button: pressed = LOW
static bool estop_input() {
    if (XPI_PIN_ESTOP < 0) return false;
    bool high = digitalRead(XPI_PIN_ESTOP) == HIGH;
    return XPI_ESTOP_NORMALLY_CLOSED ? high : !high;
}

static void control_step(uint32_t now_ms, float dt) {
    bool pressed = estop_input();
    bool latched = load(g_estop_latched) || pressed;

    bool link = load(g_link_up);
    float cmd[2];
    for (int m = 0; m < 2; m++) cmd[m] = link ? get_command(m, now_ms) : 0.0f;

    // re-arm only once released and both commands are zero
    if (latched && !pressed && cmd[0] == 0.0f && cmd[1] == 0.0f) latched = false;
    store(g_estop_pressed, pressed);
    store(g_estop_latched, latched);

#if XPI_OBSTACLE_STOP_MM > 0
    {
        static ObstacleGate gate;
        gate.stop_m = XPI_OBSTACLE_STOP_MM / 1000.0f;
        gate.slow_m = XPI_OBSTACLE_SLOW_MM / 1000.0f;
        float range_m;
        uint32_t age_ms;
        range_latest(now_ms, range_m, age_ms);
        gate.apply(cmd[0], cmd[1], range_m, age_ms);
        store(g_obstacle, gate.blocking);
    }
#endif

    if (load(g_vel_reset)) {
        for (int m = 0; m < 2; m++) g_vel[m].primed = false;
        store(g_vel_reset, false);
    }
    for (int m = 0; m < 2; m++) {
        float measured = encoder_present(m) ? g_vel[m].update(encoder_count(m), dt) : 0.0f;
        float duty = 0.0f;
        if (latched) g_ctrl[m].reset();
        else duty = g_ctrl[m].update(cmd[m], measured, dt);
        motor_write(m, duty);
    }
}

// One control step, paced by the caller (FreeRTOS task / second core)
static void control_tick() {
    static uint32_t last_us = 0;
    static bool first = true;
    uint32_t now_us = micros();
    if (first) { last_us = now_us; first = false; }
    uint32_t gap = now_us - last_us;
    last_us = now_us;
    if (gap > load(g_ctrl_gap_max_us)) store(g_ctrl_gap_max_us, gap);
    control_step(millis(), gap > 0 ? (float)gap * 1e-6f : 1.0f / XPI_CONTROL_HZ);
}

#if defined(ARDUINO_ARCH_ESP32)
// Core 0 (Arduino's loop() is on core 1), above the idle tasks, below the Wi-Fi stack. On the
// single-core ESP32-C3 both share core 0: the control task's higher priority preempts loop(),
// and a publish that waits for the link blocks only loop().
static void control_task(void *) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        control_tick();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000 / XPI_CONTROL_HZ));
    }
}
#else
// arduino-pico runs setup1() / loop1() on the second core
void setup1() {
    while (!load(g_hw_ready)) delay(1);
}

void loop1() {
    static uint32_t next_us = micros();
    const uint32_t period = 1000000u / XPI_CONTROL_HZ;
    int32_t late = (int32_t)(micros() - next_us);
    if (late < 0) return;
    next_us = late > (int32_t)(5 * period) ? micros() + period : next_us + period;
    control_tick();
}
#endif

// ============================================================================= micro-ROS
static rcl_allocator_t g_allocator;
static rclc_support_t g_support;
static rcl_node_t g_node;
static rclc_executor_t g_executor;
static rcl_subscription_t g_sub_cmd[2];
static rcl_publisher_t g_pub_ticks[2], g_pub_battery, g_pub_estop, g_pub_diag;
static std_msgs__msg__Float32 g_msg_cmd[2];
static std_msgs__msg__Int32 g_msg_ticks;
static std_msgs__msg__Float32 g_msg_battery;
static std_msgs__msg__Bool g_msg_estop;

// Created flags: destroy() releases exactly what create() got to
static bool g_have_support, g_have_node, g_have_executor;
static bool g_have_sub[2], g_have_ticks[2], g_have_battery, g_have_estop, g_have_diag;

static char g_topic[6][48];

void xpi::make_topic(char *buf, size_t size, const char *suffix) {
    snprintf(buf, size, "%s/%s", XPI_NODE_NAME, suffix);
}

static const char *topic(int i, const char *suffix) {
    make_topic(g_topic[i], sizeof(g_topic[i]), suffix);
    return g_topic[i];
}

static void cmd_callback(const void *msgin, void *context) {
    const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
    set_command((int)(intptr_t)context, msg->data, millis());
}

// ----------------------------------------------------------------------------- diagnostics
// Statically allocated: no malloc on the MCU. One status, fixed keys, values as text.
enum { kDiagUptime, kDiagReconnects, kDiagBattery, kDiagEstop, kDiagGap, kDiagEncErr, kDiagN };
static const char *const kDiagKeys[kDiagN] = {"uptime_s", "reconnects", "battery_v", "estop",
                                             "max_control_gap_us", "encoder_errors"};
static char g_diag_values[kDiagN][24];
static char g_diag_message[64];
static diagnostic_msgs__msg__KeyValue g_diag_kv[kDiagN + kModuleCount + 1];
static diagnostic_msgs__msg__DiagnosticStatus g_diag_status;
static diagnostic_msgs__msg__DiagnosticArray g_diag;

void xpi::set_ros_string(rosidl_runtime_c__String &s, const char *text, size_t capacity) {
    s.data = (char *)text;
    s.size = strlen(text);
    s.capacity = capacity ? capacity : s.size + 1;
}
#define set_str set_ros_string

static void diag_init() {
    for (int i = 0; i < kDiagN; i++) {
        set_str(g_diag_kv[i].key, kDiagKeys[i], 0);
        g_diag_values[i][0] = 0;
        set_str(g_diag_kv[i].value, g_diag_values[i], sizeof(g_diag_values[i]));
    }
    set_str(g_diag_status.name, XPI_NODE_NAME, 0);
#if defined(ARDUINO_ARCH_ESP32)
    set_str(g_diag_status.hardware_id, CONFIG_IDF_TARGET, 0);   // "esp32", "esp32s3", "esp32c3"
#else
    set_str(g_diag_status.hardware_id, "rp2040", 0);
#endif
    g_diag_message[0] = 0;
    set_str(g_diag_status.message, g_diag_message, sizeof(g_diag_message));
    for (int i = 0; i < kModuleCount; i++) {       // one key per module, value = its status()
        set_str(g_diag_kv[kDiagN + i].key, kModules[i]->name, 0);
        set_str(g_diag_kv[kDiagN + i].value, "", 1);
    }
    g_diag_status.values.data = g_diag_kv;
    g_diag_status.values.size = kDiagN + kModuleCount;
    g_diag_status.values.capacity = kDiagN + kModuleCount;
    g_diag.status.data = &g_diag_status;
    g_diag.status.size = 1;
    g_diag.status.capacity = 1;
    set_str(g_diag.header.frame_id, "", 1);
}

void xpi::stamp_now(builtin_interfaces__msg__Time &t) {
    int64_t ns = rmw_uros_epoch_synchronized() ? rmw_uros_epoch_nanos() : 0;
    t.sec = (int32_t)(ns / 1000000000LL);
    t.nanosec = (uint32_t)(ns % 1000000000LL);
}

bool xpi::estop_active() { return load(g_estop_pressed) || load(g_estop_latched); }
bool xpi::obstacle_blocking() { return load(g_obstacle); }
bool xpi::link_connected() { return load(g_link_up); }

static void publish_estop() {
    g_estop_reported = estop_active();
    g_msg_estop.data = g_estop_reported;
    soft(rcl_publish(&g_pub_estop, &g_msg_estop, NULL));
}

static void publish_status(uint32_t now_ms) {
    snprintf(g_diag_values[kDiagUptime], 24, "%lu", (unsigned long)(now_ms / 1000));
    snprintf(g_diag_values[kDiagReconnects], 24, "%lu", (unsigned long)g_link.reconnects);
    if (XPI_PIN_BATTERY >= 0 && !isnan(g_battery.volts))
        snprintf(g_diag_values[kDiagBattery], 24, "%.2f", (double)g_battery.volts);
    else
        snprintf(g_diag_values[kDiagBattery], 24, "n/a");
    bool pressed = load(g_estop_pressed), latched = load(g_estop_latched);
    uint32_t gap = __atomic_exchange_n(&g_ctrl_gap_max_us, 0u, __ATOMIC_ACQ_REL);
    snprintf(g_diag_values[kDiagEstop], 24, "%s", pressed ? "pressed" : (latched ? "latched" : "off"));
    snprintf(g_diag_values[kDiagGap], 24, "%lu", (unsigned long)gap);
    snprintf(g_diag_values[kDiagEncErr], 24, "%lu", (unsigned long)(encoder_errors(0) + encoder_errors(1)));

    uint8_t level = diagnostic_msgs__msg__DiagnosticStatus__OK;
    const char *msg = "running";
    if (pressed) { level = diagnostic_msgs__msg__DiagnosticStatus__WARN; msg = "emergency stop pressed"; }
    else if (latched) { level = diagnostic_msgs__msg__DiagnosticStatus__WARN; msg = "emergency stop released: send zero commands to re-arm"; }
    else if (gap > 3 * (1000000 / XPI_CONTROL_HZ)) { level = diagnostic_msgs__msg__DiagnosticStatus__WARN; msg = "control loop late"; }
    snprintf(g_diag_message, sizeof(g_diag_message), "%s", msg);
    for (int i = 0; i < kDiagN; i++) g_diag_kv[i].value.size = strlen(g_diag_values[i]);
    for (int i = 0; i < kModuleCount; i++) {
        const char *st = kModules[i]->status ? kModules[i]->status() : "";
        set_str(g_diag_kv[kDiagN + i].value, st, 0);
    }
    g_diag_status.message.size = strlen(g_diag_message);
    g_diag_status.level = level;
    stamp_now(g_diag.header.stamp);
    soft(rcl_publish(&g_pub_diag, &g_diag, NULL));

    publish_estop();
}

// ----------------------------------------------------------------------------- entities
static void destroy_entities() {
    // the agent is probably gone: do not wait for it to confirm each deletion
    if (g_have_support)
        soft(rmw_uros_set_context_entity_destroy_session_timeout(rcl_context_get_rmw_context(&g_support.context), 0));
    for (int m = 0; m < 2; m++) {
        if (g_have_sub[m]) soft(rcl_subscription_fini(&g_sub_cmd[m], &g_node));
        if (g_have_ticks[m]) soft(rcl_publisher_fini(&g_pub_ticks[m], &g_node));
        g_have_sub[m] = g_have_ticks[m] = false;
    }
    if (g_have_battery) soft(rcl_publisher_fini(&g_pub_battery, &g_node));
    if (g_have_estop) soft(rcl_publisher_fini(&g_pub_estop, &g_node));
    if (g_have_diag) soft(rcl_publisher_fini(&g_pub_diag, &g_node));
    for (int i = 0; i < kModuleCount; i++) kModules[i]->destroy(&g_node);
    if (g_have_executor) soft(rclc_executor_fini(&g_executor));
    if (g_have_node) soft(rcl_node_fini(&g_node));
    if (g_have_support) soft(rclc_support_fini(&g_support));
    g_have_battery = g_have_estop = g_have_diag = g_have_executor = g_have_node = g_have_support = false;
    clear_commands();
}

#define TRY(flag, call) do { if ((call) != RCL_RET_OK) return false; flag = true; } while (0)

static bool create_entities() {
    g_allocator = rcl_get_default_allocator();
    TRY(g_have_support, rclc_support_init(&g_support, 0, NULL, &g_allocator));
    TRY(g_have_node, rclc_node_init_default(&g_node, XPI_NODE_NAME, "", &g_support));

    static const char *const cmd_topic[2] = {"motor_a/cmd", "motor_b/cmd"};
    static const char *const ticks_topic[2] = {"motor_a/ticks", "motor_b/ticks"};
    for (int m = 0; m < 2; m++) {
        // best effort: a lost command is replaced by the next one; the Pi side publishes
        // reliable, which a best-effort subscription accepts
        TRY(g_have_sub[m], rclc_subscription_init_best_effort(
            &g_sub_cmd[m], &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), topic(m, cmd_topic[m])));
        // reliable (default): matches the default QoS of the odometry node's subscriptions
        TRY(g_have_ticks[m], rclc_publisher_init_default(
            &g_pub_ticks[m], &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), topic(2 + m, ticks_topic[m])));
    }
    TRY(g_have_battery, rclc_publisher_init_default(
        &g_pub_battery, &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), topic(4, "battery_voltage")));
    TRY(g_have_estop, rclc_publisher_init_default(
        &g_pub_estop, &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), topic(5, "estop")));
    TRY(g_have_diag, rclc_publisher_init_default(
        &g_pub_diag, &g_node, ROSIDL_GET_MSG_TYPE_SUPPORT(diagnostic_msgs, msg, DiagnosticArray), "/diagnostics"));

    g_executor = rclc_executor_get_zero_initialized_executor();
    size_t handles = 2;
    for (int i = 0; i < kModuleCount; i++) handles += kModules[i]->handles;
    TRY(g_have_executor, rclc_executor_init(&g_executor, &g_support.context, handles, &g_allocator));
    for (int m = 0; m < 2; m++)
        if (rclc_executor_add_subscription_with_context(&g_executor, &g_sub_cmd[m], &g_msg_cmd[m], cmd_callback,
                                                        (void *)(intptr_t)m, ON_NEW_DATA) != RCL_RET_OK)
            return false;
    for (int i = 0; i < kModuleCount; i++)
        if (!kModules[i]->create(&g_node, &g_executor)) return false;

    soft(rmw_uros_sync_session(100));       // header stamps in ROS time
    store(g_vel_reset, true);
    return true;
}

static bool ping_agent() { return rmw_uros_ping_agent(50, 1) == RMW_RET_OK; }

// ============================================================================= LED
// waiting for the agent: slow blink; connected: on; e-stop: fast blink
static void led_update(uint32_t now_ms) {
    if (XPI_PIN_LED < 0) return;
    bool on;
    if (estop_active()) on = (now_ms / 100) % 2;
    else if (g_link.state == LinkState::Connected) on = true;
    else on = (now_ms / 500) % 2;
    digitalWrite(XPI_PIN_LED, on ? HIGH : LOW);
}

// ============================================================================= setup / loop
void setup() {
#if defined(ARDUINO_ARCH_RP2040)
    critical_section_init(&g_lock);
#endif
    if (XPI_PIN_MOTOR_ENABLE >= 0) { pinMode(XPI_PIN_MOTOR_ENABLE, OUTPUT); digitalWrite(XPI_PIN_MOTOR_ENABLE, LOW); }
    for (int m = 0; m < 2; m++) {
        motor_setup(m);
        motor_write(m, 0.0f);
        encoder_setup(m);
        g_cmd[m].timeout_ms = XPI_CMD_TIMEOUT_MS;
        g_ctrl[m].kp = XPI_KP;
        g_ctrl[m].ki = XPI_KI;
        g_ctrl[m].kd = XPI_KD;
        g_ctrl[m].feedforward = XPI_FEEDFORWARD;
        g_ctrl[m].max_ticks_per_s = encoder_present(m) ? (float)XPI_MAX_TICKS_PER_S : 0.0f;
    }
    if (XPI_PIN_ESTOP >= 0) pinMode(XPI_PIN_ESTOP, INPUT_PULLUP);
    if (XPI_PIN_LED >= 0) pinMode(XPI_PIN_LED, OUTPUT);
    battery_setup();
    for (int i = 0; i < kModuleCount; i++) kModules[i]->setup();
    diag_init();
    if (XPI_PIN_MOTOR_ENABLE >= 0) digitalWrite(XPI_PIN_MOTOR_ENABLE, HIGH);
    store(g_hw_ready, true);
#if defined(ARDUINO_ARCH_ESP32)
    xTaskCreatePinnedToCore(control_task, "xpi_control", 4096, NULL, 10, NULL, 0);
#endif

#if defined(MICRO_ROS_TRANSPORT_ARDUINO_WIFI)
    IPAddress agent;
    agent.fromString(XPI_AGENT_IP);
    // blocks until the network is up; the motors are already stopped and set up
    set_microros_wifi_transports((char *)XPI_WIFI_SSID, (char *)XPI_WIFI_PASS, agent, XPI_AGENT_PORT);
#else
    Serial.begin(XPI_SERIAL_BAUD);
    set_microros_serial_transports(Serial);
#endif
}

void loop() {
    static uint32_t last_ticks_ms = 0, last_battery_ms = 0, last_status_ms = 0;
    uint32_t now_ms = millis();

    g_link.step(now_ms, ping_agent, create_entities, destroy_entities);
    store(g_link_up, g_link.state == LinkState::Connected);   // control stops the motors when not

    if (g_link.state == LinkState::Connected) soft(rclc_executor_spin_some(&g_executor, RCL_MS_TO_NS(1)));

    now_ms = millis();
    if ((uint32_t)(now_ms - last_battery_ms) >= 1000u / XPI_BATTERY_HZ) {
        last_battery_ms = now_ms;
        battery_sample();
        if (g_link.state == LinkState::Connected && XPI_PIN_BATTERY >= 0 && !isnan(g_battery.volts)) {
            g_msg_battery.data = g_battery.volts;
            soft(rcl_publish(&g_pub_battery, &g_msg_battery, NULL));
        }
    }
    if (g_link.state == LinkState::Connected) {
        if ((uint32_t)(now_ms - last_ticks_ms) >= 1000u / XPI_TICKS_HZ) {
            last_ticks_ms = now_ms;
            for (int m = 0; m < 2; m++) {
                if (!encoder_present(m)) continue;
                g_msg_ticks.data = encoder_count(m);
                soft(rcl_publish(&g_pub_ticks[m], &g_msg_ticks, NULL));
            }
        }
        if (estop_active() != g_estop_reported) publish_estop();   // at once
        if ((uint32_t)(now_ms - last_status_ms) >= 1000u / XPI_STATUS_HZ) {
            last_status_ms = now_ms;
            publish_status(now_ms);
        }
    }
    bool connected = g_link.state == LinkState::Connected;
    for (int i = 0; i < kModuleCount; i++) kModules[i]->poll(millis(), connected);
    led_update(now_ms);
    delay(1);    // let the idle task run (ESP32 task watchdog); the control loop is elsewhere
}
