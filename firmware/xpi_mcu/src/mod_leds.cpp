// LED strip module: WS2812 / SK6812 with effects that run on the board (lib/xpi_core/xpi_led_fx.h:
// solid, off, blink, breathe, static_rainbow, rainbow_cycle, comet, larson_scanner,
// theater_chase, color_wipe, sparkle, fire_2012 - the names of the Pi's driver). The Pi sends
// only commands; the animation keeps running when the Pi or the link is gone.
//
//   <node>/leds         std_msgs/ColorRGBA   colour of the effects (r, g, b 0..1), a = brightness
//   <node>/leds_effect  std_msgs/String      "comet" or "comet 2.5" (name and speed multiplier)
//
// With XPI_LED_STATUS the first LED shows the board state and the effect runs on the others.
// Output: gamma 2.2 after the brightness, then XPI_LED_MAX_BRIGHTNESS as a current cap.
#include "xpi_mcu.h"

#if XPI_PIN_LEDS >= 0

#include <Adafruit_NeoPixel.h>
#include <std_msgs/msg/color_rgba.h>
#include <std_msgs/msg/string.h>

#include <stdlib.h>

#include "xpi_led_fx.h"

namespace xpi {

static const int kStatus = XPI_LED_STATUS ? 1 : 0;
static const uint16_t kFxCount = XPI_LED_COUNT > kStatus ? XPI_LED_COUNT - kStatus : 0;
static const uint32_t kFramePeriodMs = 20;       // 50 frames/s

static Adafruit_NeoPixel g_strip(XPI_LED_COUNT, XPI_PIN_LEDS, NEO_GRB + NEO_KHZ800);
static Rgb g_px[XPI_LED_COUNT];
static uint8_t g_heat[XPI_LED_COUNT];
static LedFx g_fx(kFxCount, g_px, g_heat);
static uint8_t g_lut[256];
static uint32_t g_frame[XPI_LED_COUNT];
static uint32_t g_last_ms = 0;
static uint32_t g_commands = 0;
static char g_unknown[24] = "";                  // last effect name that does not exist here
static char g_status[64];

static rcl_subscription_t g_sub_colour, g_sub_effect;
static bool g_have_colour, g_have_effect;
static std_msgs__msg__ColorRGBA g_msg_colour;
static std_msgs__msg__String g_msg_effect;
static char g_effect_buf[48];
static char g_topic[2][48];

static void set_brightness(float b) {
    gamma_table(g_lut, b, 2.2f, XPI_LED_MAX_BRIGHTNESS);
}

static uint8_t channel(float c) {
    if (!isfinite(c)) c = 0.0f;
    return (uint8_t)(clampf(c, 0.0f, 1.0f) * 255.0f + 0.5f);
}

static void on_colour(const void *msgin) {
    const std_msgs__msg__ColorRGBA *c = (const std_msgs__msg__ColorRGBA *)msgin;
    g_fx.color = {channel(c->r), channel(c->g), channel(c->b)};
    set_brightness(isfinite(c->a) ? clampf(c->a, 0.0f, 1.0f) : 1.0f);
    g_commands++;
}

// "name" or "name speed"
static void apply_effect_command(const char *text) {
    char buf[sizeof(g_effect_buf)];
    snprintf(buf, sizeof(buf), "%s", text);
    char *name = strtok(buf, " \t");
    char *speed = strtok(NULL, " \t");
    if (!name) return;
    Fx f;
    if (!fx_from_name(name, f)) {
        snprintf(g_unknown, sizeof(g_unknown), "%s", name);
        return;
    }
    g_unknown[0] = 0;
    g_fx.set_effect(f);
    if (speed) {
        char *end;
        float s = strtof(speed, &end);
        if (end != speed) g_fx.set_speed(s);
    }
}

static void on_effect(const void *msgin) {
    const std_msgs__msg__String *m = (const std_msgs__msg__String *)msgin;
    apply_effect_command(m->data.data ? m->data.data : "");
    g_commands++;
}

static uint32_t status_colour(uint32_t now_ms) {
    bool blink = (now_ms / 250) % 2;
    uint8_t v = led_level(1.0f, XPI_LED_MAX_BRIGHTNESS);
    if (estop_active()) return blink ? Adafruit_NeoPixel::Color(v, 0, 0) : 0;
    if (!link_connected()) return blink ? Adafruit_NeoPixel::Color(0, 0, v) : 0;
    if (obstacle_blocking()) return Adafruit_NeoPixel::Color(v, v / 3, 0);
    return Adafruit_NeoPixel::Color(0, v / 2, 0);
}

static void setup() {
    g_strip.begin();
    g_strip.clear();
    g_strip.show();
    for (int i = 0; i < XPI_LED_COUNT; i++) g_frame[i] = 0;
    // start-up state from the build flags: the strip animates before (or without) the Pi
    uint32_t rgb = (uint32_t)(XPI_LED_RGB);
    g_fx.color = {(uint8_t)(rgb >> 16), (uint8_t)(rgb >> 8), (uint8_t)rgb};
    g_fx.set_speed(XPI_LED_SPEED);
    apply_effect_command(XPI_LED_EFFECT);
    set_brightness(1.0f);
    // static storage for the incoming string (no allocation)
    g_msg_effect.data.data = g_effect_buf;
    g_msg_effect.data.size = 0;
    g_msg_effect.data.capacity = sizeof(g_effect_buf);
}

static bool create(rcl_node_t *node, rclc_executor_t *executor) {
    make_topic(g_topic[0], sizeof(g_topic[0]), "leds");
    make_topic(g_topic[1], sizeof(g_topic[1]), "leds_effect");
    if (rclc_subscription_init_default(&g_sub_colour, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, ColorRGBA),
                                       g_topic[0]) != RCL_RET_OK)
        return false;
    g_have_colour = true;
    if (rclc_subscription_init_default(&g_sub_effect, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
                                       g_topic[1]) != RCL_RET_OK)
        return false;
    g_have_effect = true;
    return rclc_executor_add_subscription(executor, &g_sub_colour, &g_msg_colour, on_colour, ON_NEW_DATA) == RCL_RET_OK &&
           rclc_executor_add_subscription(executor, &g_sub_effect, &g_msg_effect, on_effect, ON_NEW_DATA) == RCL_RET_OK;
}

static void destroy(rcl_node_t *node) {
    if (g_have_colour) soft(rcl_subscription_fini(&g_sub_colour, node));
    if (g_have_effect) soft(rcl_subscription_fini(&g_sub_effect, node));
    g_have_colour = g_have_effect = false;
}

static void poll(uint32_t now_ms, bool) {
    if ((uint32_t)(now_ms - g_last_ms) < kFramePeriodMs) return;
    g_last_ms = now_ms;
    g_fx.render(now_ms);
    bool dirty = false;
    for (int i = 0; i < XPI_LED_COUNT; i++) {
        uint32_t c;
        if (i < kStatus) {
            c = status_colour(now_ms);
        } else {
            const Rgb &p = g_px[i - kStatus];
            c = Adafruit_NeoPixel::Color(g_lut[p.r], g_lut[p.g], g_lut[p.b]);
        }
        if (c != g_frame[i]) { g_frame[i] = c; dirty = true; }
    }
    if (!dirty) return;                          // a still picture is not resent
    for (int i = 0; i < XPI_LED_COUNT; i++) g_strip.setPixelColor(i, g_frame[i]);
    g_strip.show();
}

static const char *status() {
    if (g_unknown[0])
        snprintf(g_status, sizeof(g_status), "unknown effect '%.23s'", g_unknown);
    else
        snprintf(g_status, sizeof(g_status), "%s x%.2g, %lu commands", fx_name(g_fx.fx), (double)g_fx.speed,
                 (unsigned long)g_commands);
    return g_status;
}

const Module kLedStripModule = {"leds", 2, setup, create, destroy, poll, status};

}  // namespace xpi

#endif
