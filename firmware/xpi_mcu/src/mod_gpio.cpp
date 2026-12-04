// GPIO / ADC module: digital outputs (<node>/gpio_out, UInt32 bitmask), debounced inputs
// (<node>/gpio_in, UInt32 bitmask) and analog channels (<node>/adc, Float32MultiArray, volts).
// Pins come from XPI_GPIO_OUT_PINS / XPI_GPIO_IN_PINS / XPI_ADC_PINS; any of them can be left out.
#include "xpi_mcu.h"

#if XPI_HAS_GPIO_MODULE

#include <std_msgs/msg/float32_multi_array.h>
#include <std_msgs/msg/u_int32.h>

namespace xpi {

#ifdef XPI_GPIO_OUT_PINS
static const int kOut[] = XPI_GPIO_OUT_PINS;
static const int kOutN = sizeof(kOut) / sizeof(kOut[0]);
#else
static const int kOut[1] = {-1};
static const int kOutN = 0;
#endif
#ifdef XPI_GPIO_IN_PINS
static const int kIn[] = XPI_GPIO_IN_PINS;
static const int kInN = sizeof(kIn) / sizeof(kIn[0]);
#else
static const int kIn[1] = {-1};
static const int kInN = 0;
#endif
#ifdef XPI_ADC_PINS
static const int kAdc[] = XPI_ADC_PINS;
static const int kAdcN = sizeof(kAdc) / sizeof(kAdc[0]);
#else
static const int kAdc[1] = {-1};
static const int kAdcN = 0;
#endif
static_assert(kOutN <= 32 && kInN <= 32, "a UInt32 bitmask holds 32 pins");
static_assert(kAdcN <= 8, "up to 8 ADC channels");

static rcl_subscription_t g_sub_out;
static rcl_publisher_t g_pub_in, g_pub_adc;
static bool g_have_sub_out, g_have_pub_in, g_have_pub_adc;
static std_msgs__msg__UInt32 g_msg_out, g_msg_in;
static std_msgs__msg__Float32MultiArray g_msg_adc;
static float g_adc_data[8];
static char g_topic[3][48];
static char g_status[40];

static uint32_t g_out_bits = 0;
static Debouncer g_deb[kInN > 0 ? kInN : 1];
static uint32_t g_in_bits = 0, g_in_sent = 0xFFFFFFFFu;
static uint32_t g_in_last_ms = 0, g_adc_last_ms = 0, g_sample_ms = 0;
static Ema g_adc[kAdcN > 0 ? kAdcN : 1];
static bool g_was_connected = false;

static void write_outputs(uint32_t bits) {
    for (int i = 0; i < kOutN; i++) digitalWrite(kOut[i], (bits >> i) & 1 ? HIGH : LOW);
}

static void on_out(const void *msgin) {
    g_out_bits = ((const std_msgs__msg__UInt32 *)msgin)->data;
    write_outputs(g_out_bits);
}

static void setup() {
    for (int i = 0; i < kOutN; i++) { pinMode(kOut[i], OUTPUT); digitalWrite(kOut[i], LOW); }
    for (int i = 0; i < kInN; i++) { pinMode(kIn[i], INPUT_PULLUP); g_deb[i].stable_ms = 20; }
#if defined(ARDUINO_ARCH_RP2040)
    analogReadResolution(12);
#endif
    for (int i = 0; i < kAdcN; i++) g_adc[i].alpha = 0.3f;
    g_msg_adc.data.data = g_adc_data;
    g_msg_adc.data.size = kAdcN;
    g_msg_adc.data.capacity = 8;
}

static bool create(rcl_node_t *node, rclc_executor_t *executor) {
    if (kOutN > 0) {
        make_topic(g_topic[0], sizeof(g_topic[0]), "gpio_out");
        if (rclc_subscription_init_default(&g_sub_out, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32),
                                           g_topic[0]) != RCL_RET_OK)
            return false;
        g_have_sub_out = true;
        if (rclc_executor_add_subscription(executor, &g_sub_out, &g_msg_out, on_out, ON_NEW_DATA) != RCL_RET_OK)
            return false;
    }
    if (kInN > 0) {
        make_topic(g_topic[1], sizeof(g_topic[1]), "gpio_in");
        if (rclc_publisher_init_default(&g_pub_in, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32),
                                        g_topic[1]) != RCL_RET_OK)
            return false;
        g_have_pub_in = true;
        g_in_sent = 0xFFFFFFFFu;                  // send the state right after (re)connecting
    }
    if (kAdcN > 0) {
        make_topic(g_topic[2], sizeof(g_topic[2]), "adc");
        if (rclc_publisher_init_best_effort(&g_pub_adc, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
                                            g_topic[2]) != RCL_RET_OK)
            return false;
        g_have_pub_adc = true;
    }
    return true;
}

static void destroy(rcl_node_t *node) {
    if (g_have_sub_out) soft(rcl_subscription_fini(&g_sub_out, node));
    if (g_have_pub_in) soft(rcl_publisher_fini(&g_pub_in, node));
    if (g_have_pub_adc) soft(rcl_publisher_fini(&g_pub_adc, node));
    g_have_sub_out = g_have_pub_in = g_have_pub_adc = false;
}

static float adc_volts(int pin) {
#if defined(ARDUINO_ARCH_ESP32)
    return analogReadMilliVolts(pin) / 1000.0f;   // factory-calibrated
#else
    return analogRead(pin) * (XPI_ADC_REF / 4095.0f);
#endif
}

static void poll(uint32_t now_ms, bool connected) {
    // outputs off when the agent goes away (relays, pumps, heaters)
    if (g_was_connected && !connected && !XPI_GPIO_OUT_HOLD) { g_out_bits = 0; write_outputs(0); }
    g_was_connected = connected;

    if ((uint32_t)(now_ms - g_sample_ms) < 5) return;   // inputs and ADC at 200 Hz at most
    g_sample_ms = now_ms;
    for (int i = 0; i < kInN; i++) {
        g_deb[i].update(digitalRead(kIn[i]) == HIGH, now_ms);
        if (g_deb[i].state) g_in_bits |= 1u << i;
        else g_in_bits &= ~(1u << i);
    }
    bool adc_due = kAdcN > 0 && (uint32_t)(now_ms - g_adc_last_ms) >= 1000u / XPI_ADC_HZ;
    for (int i = 0; i < kAdcN; i++) g_adc[i].update(adc_volts(kAdc[i]));

    if (!connected) return;
    if (g_have_pub_in && (g_in_bits != g_in_sent || (uint32_t)(now_ms - g_in_last_ms) >= 1000)) {
        g_in_last_ms = now_ms;
        g_in_sent = g_in_bits;
        g_msg_in.data = g_in_bits;
        soft(rcl_publish(&g_pub_in, &g_msg_in, NULL));
    }
    if (g_have_pub_adc && adc_due) {
        g_adc_last_ms = now_ms;
        for (int i = 0; i < kAdcN; i++) g_adc_data[i] = g_adc[i].value;
        soft(rcl_publish(&g_pub_adc, &g_msg_adc, NULL));
    }
}

static const char *status() {
    snprintf(g_status, sizeof(g_status), "out 0x%lx, in 0x%lx, %d ADC", (unsigned long)g_out_bits,
             (unsigned long)g_in_bits, kAdcN);
    return g_status;
}

const Module kGpioModule = {"gpio", kOutN > 0 ? 1 : 0, setup, create, destroy, poll, status};

}  // namespace xpi

#endif
