// LED strip module: WS2812 / SK6812. <node>/leds (std_msgs/ColorRGBA) colours the strip; the
// first LED can show the board state (XPI_LED_STATUS). Refreshed at most 30 times a second and
// only when something changed (a refresh stops the strip's data line for ~30 us per LED).
#include "xpi_mcu.h"

#if XPI_PIN_LEDS >= 0

#include <Adafruit_NeoPixel.h>
#include <std_msgs/msg/color_rgba.h>

namespace xpi {

static Adafruit_NeoPixel g_strip(XPI_LED_COUNT, XPI_PIN_LEDS, NEO_GRB + NEO_KHZ800);
static rcl_subscription_t g_sub;
static bool g_have_sub = false;
static std_msgs__msg__ColorRGBA g_msg;
static char g_topic[48];
static char g_status[32];

static uint8_t g_rgb[3] = {0, 0, 0};             // user colour, gamma and brightness applied
static uint32_t g_frame[XPI_LED_COUNT];
static bool g_dirty = true;
static uint32_t g_last_ms = 0;
static uint32_t g_commands = 0;

static void on_colour(const void *msgin) {
    const std_msgs__msg__ColorRGBA *c = (const std_msgs__msg__ColorRGBA *)msgin;
    float b = clampf(isfinite(c->a) ? c->a : 1.0f, 0.0f, 1.0f) * XPI_LED_MAX_BRIGHTNESS;
    g_rgb[0] = led_level(c->r, b);
    g_rgb[1] = led_level(c->g, b);
    g_rgb[2] = led_level(c->b, b);
    g_commands++;
    g_dirty = true;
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
}

static bool create(rcl_node_t *node, rclc_executor_t *executor) {
    make_topic(g_topic, sizeof(g_topic), "leds");
    if (rclc_subscription_init_default(&g_sub, node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, ColorRGBA),
                                       g_topic) != RCL_RET_OK)
        return false;
    g_have_sub = true;
    return rclc_executor_add_subscription(executor, &g_sub, &g_msg, on_colour, ON_NEW_DATA) == RCL_RET_OK;
}

static void destroy(rcl_node_t *node) {
    if (g_have_sub) soft(rcl_subscription_fini(&g_sub, node));
    g_have_sub = false;
}

static void poll(uint32_t now_ms, bool) {
    if ((uint32_t)(now_ms - g_last_ms) < 33) return;
    g_last_ms = now_ms;
    uint32_t user = Adafruit_NeoPixel::Color(g_rgb[0], g_rgb[1], g_rgb[2]);
    for (int i = 0; i < XPI_LED_COUNT; i++) {
        uint32_t c = (XPI_LED_STATUS && i == 0) ? status_colour(now_ms) : user;
        if (c != g_frame[i]) { g_frame[i] = c; g_dirty = true; }
    }
    if (!g_dirty) return;
    for (int i = 0; i < XPI_LED_COUNT; i++) g_strip.setPixelColor(i, g_frame[i]);
    g_strip.show();
    g_dirty = false;
}

static const char *status() {
    snprintf(g_status, sizeof(g_status), "%d LEDs, %lu commands", XPI_LED_COUNT, (unsigned long)g_commands);
    return g_status;
}

const Module kLedStripModule = {"leds", 1, setup, create, destroy, poll, status};

}  // namespace xpi

#endif
