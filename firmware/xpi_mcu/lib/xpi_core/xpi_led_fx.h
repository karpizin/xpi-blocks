// xpi_led_fx: LED strip effects that run on the board, so the strip animates without the Pi.
//
// A subset of the Pi's effect library (src/xpi_actuators/.../lib/led_effects) with the same names
// and the same clock: `speed` multiplies an animation clock (1.0 = normal, 0 = frozen, < 0 =
// backwards). Effects that are a pure function of time are drawn from it; the others advance in
// ticks of 1/30 s of effect time, as many per frame as time has passed - so the look does not
// depend on how often the strip is refreshed, and matches the Pi's effects at speed 1.0.
//
// Board-independent: no Arduino; time and the pixel buffers are passed in. Tested on the host.
#pragma once

#include <math.h>
#include <stdint.h>
#include <string.h>

namespace xpi {

struct Rgb {
    uint8_t r, g, b;
    bool operator==(const Rgb &o) const { return r == o.r && g == o.g && b == o.b; }
    bool operator!=(const Rgb &o) const { return !(*this == o); }
};

enum class Fx : uint8_t {
    Solid, Off, Blink, Breathe, StaticRainbow, RainbowCycle, Comet, LarsonScanner,
    TheaterChase, ColorWipe, Sparkle, Fire2012, Count
};

// The names ~/set_effect of the Pi's driver uses for the same effects
static const char *const kFxNames[] = {
    "solid", "off", "blink", "breathe", "static_rainbow", "rainbow_cycle", "comet",
    "larson_scanner", "theater_chase", "color_wipe", "sparkle", "fire_2012",
};
static_assert(sizeof(kFxNames) / sizeof(kFxNames[0]) == (size_t)Fx::Count, "a name per effect");

inline bool fx_from_name(const char *name, Fx &out) {
    for (size_t i = 0; i < (size_t)Fx::Count; i++)
        if (strcmp(name, kFxNames[i]) == 0) { out = (Fx)i; return true; }
    return false;
}

inline const char *fx_name(Fx f) { return f < Fx::Count ? kFxNames[(size_t)f] : "?"; }

// Effects drawn straight from the clock (no state between frames)
inline bool fx_is_timed(Fx f) {
    return f == Fx::Solid || f == Fx::Off || f == Fx::Blink || f == Fx::Breathe ||
           f == Fx::StaticRainbow;
}

// Small, fast, deterministic random numbers (the tests seed it)
struct XorShift32 {
    uint32_t s = 2463534242u;
    uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
    uint32_t below(uint32_t n) { return n ? next() % n : 0; }          // 0..n-1
    int range(int lo, int hi) { return lo + (int)below((uint32_t)(hi - lo + 1)); }   // lo..hi
};

// Colour wheel 0..255: red -> green -> blue -> red (as wheel() on the Pi)
inline Rgb color_wheel(uint8_t pos) {
    if (pos < 85) return {(uint8_t)(pos * 3), (uint8_t)(255 - pos * 3), 0};
    if (pos < 170) { pos -= 85; return {(uint8_t)(255 - pos * 3), 0, (uint8_t)(pos * 3)}; }
    pos -= 170;
    return {0, (uint8_t)(pos * 3), (uint8_t)(255 - pos * 3)};
}

// Fire2012 heat 0..255 -> black, red, yellow, white
inline Rgb heat_color(uint8_t heat) {
    uint8_t t192 = (uint8_t)((heat * 191) / 255);
    uint8_t ramp = (uint8_t)((t192 & 0x3F) << 2);
    if (t192 > 0x80) return {255, 255, ramp};
    if (t192 > 0x40) return {255, ramp, 0};
    return {ramp, 0, 0};
}

inline Rgb scaled(Rgb c, float k) {
    k = k < 0 ? 0 : (k > 1 ? 1 : k);
    return {(uint8_t)(c.r * k), (uint8_t)(c.g * k), (uint8_t)(c.b * k)};
}

struct LedFx {
    static constexpr float kTickHz = 30.0f;
    static constexpr int kMaxTicks = 16;            // a stalled loop does not burst
    static constexpr float kMaxDt = 0.25f;
    static constexpr float kMaxSpeed = 100.0f;

    uint16_t n;
    Rgb *px;                                        // n pixels, linear values (before gamma)
    uint8_t *heat;                                  // n bytes, fire_2012
    Fx fx = Fx::Solid;
    Rgb color{0, 0, 0};
    float speed = 1.0f;
    uint8_t fire_cooling = 55, fire_sparking = 120;
    XorShift32 rng;

    float t = 0.0f;                                 // animation time, s
    int32_t step = 0;
    float tick_acc = 0.0f;
    bool fresh = true;
    bool have_last = false;
    uint32_t last_ms = 0;

    LedFx(uint16_t count, Rgb *pixels, uint8_t *heat_buf) : n(count), px(pixels), heat(heat_buf) { reset(); }

    void set_effect(Fx f) { if (f != fx) { fx = f; reset(); } }
    void set_speed(float s) {
        if (!isfinite(s)) return;
        speed = s > kMaxSpeed ? kMaxSpeed : (s < -kMaxSpeed ? -kMaxSpeed : s);
    }

    void reset() {
        t = 0.0f; step = 0; tick_acc = 0.0f; fresh = true;
        memset(px, 0, sizeof(Rgb) * n);
        memset(heat, 0, n);
    }

    // One frame at now_ms (millis(); wraps). Leaves the picture in px.
    void render(uint32_t now_ms) {
        float dt = 0.0f;
        if (have_last) {
            dt = (float)(uint32_t)(now_ms - last_ms) * 1e-3f;
            if (dt > kMaxDt) dt = kMaxDt;
        }
        have_last = true;
        last_ms = now_ms;
        t += dt * speed;
        if (n == 0) return;
        if (fx_is_timed(fx)) {
            draw_timed();
        } else {
            tick_acc += dt * fabsf(speed) * kTickHz;
            int ticks = (int)tick_acc;
            tick_acc -= ticks;
            if (ticks > kMaxTicks) ticks = kMaxTicks;
            if (fresh && ticks == 0) ticks = 1;     // draw the first frame even when frozen
            int dir = speed > 0 ? 1 : (speed < 0 ? -1 : 0);
            for (int i = 0; i < ticks; i++) tick(dir);
        }
        fresh = false;
    }

    // ---------------------------------------------------------------------------- helpers
    void fill(Rgb c) { for (uint16_t i = 0; i < n; i++) px[i] = c; }

    // Dim by scale/255; at least 1 off a lit channel so a fade always ends black
    void fade(uint8_t scale) {
        if (!scale) return;
        uint16_t keep = 255 - scale;
        for (uint16_t i = 0; i < n; i++) {
            uint8_t *ch = &px[i].r;
            for (int k = 0; k < 3; k++) {
                uint8_t v = ch[k], d = (uint8_t)(v * keep / 255);
                ch[k] = d < v ? d : (v ? v - 1 : 0);
            }
        }
    }

    uint16_t wrap(int32_t i) const { int32_t m = i % (int32_t)n; return (uint16_t)(m < 0 ? m + n : m); }

    // ---------------------------------------------------------------------------- timed effects
    void draw_timed() {
        switch (fx) {
            case Fx::Solid: fill(color); break;
            case Fx::Off: fill({0, 0, 0}); break;
            case Fx::Blink: fill(fmodf(fabsf(t), 2.0f) < 1.0f ? color : Rgb{0, 0, 0}); break;   // 1 s on, 1 s off
            case Fx::Breathe: {                                                             // 2 s period
                float v = (expf(sinf(t * (float)M_PI)) - 0.36787944f) * 108.0f / 255.0f;
                fill(scaled(color, v));
                break;
            }
            case Fx::StaticRainbow:
                for (uint16_t i = 0; i < n; i++) px[i] = color_wheel((uint8_t)(i * 256 / n));
                break;
            default: break;
        }
    }

    // ---------------------------------------------------------------------------- tick effects
    void tick(int dir) {
        const int32_t s = step;     // position of this tick (the first tick draws at 0)
        step += dir;
        switch (fx) {
            case Fx::RainbowCycle:                               // one wheel step per tick
                for (uint16_t i = 0; i < n; i++) px[i] = color_wheel((uint8_t)((i * 256 / n + s) & 255));
                break;
            case Fx::Comet:                                      // 30 px/s, fading tail
                fade(80);
                px[wrap(s)] = color;
                break;
            case Fx::LarsonScanner: {                            // back and forth
                fade(150);
                int32_t period = n > 1 ? 2 * (n - 1) : 1;
                int32_t p = ((s % period) + period) % period;
                px[p < n ? p : period - p] = color;
                break;
            }
            case Fx::TheaterChase: {                             // every third pixel, moving
                fill({0, 0, 0});
                uint16_t off = wrap(s) % 3;
                for (uint16_t i = off; i < n; i += 3) px[i] = color;
                break;
            }
            case Fx::ColorWipe: {                                // fill one pixel per tick, then clear
                int32_t idx = ((s % (2 * n)) + 2 * n) % (2 * n);
                if (idx < n) px[idx] = color;
                else px[idx - n] = {0, 0, 0};
                break;
            }
            case Fx::Sparkle:
                fade(50);
                if (rng.below(100) < 5) px[rng.below(n)] = color;
                break;
            case Fx::Fire2012: fire_tick(); break;
            default: draw_timed(); break;
        }
    }

    void fire_tick() {
        int cool = fire_cooling * 10 / n + 2;
        for (uint16_t i = 0; i < n; i++) {
            int h = heat[i] - rng.range(0, cool);
            heat[i] = (uint8_t)(h < 0 ? 0 : h);
        }
        for (int i = n - 1; i >= 2; i--) heat[i] = (uint8_t)((heat[i - 1] + 2 * heat[i - 2]) / 3);
        if ((int)rng.below(256) < fire_sparking) {
            uint16_t y = (uint16_t)rng.below(n < 7 ? n : 7);
            int h = heat[y] + rng.range(160, 255);
            heat[y] = (uint8_t)(h > 255 ? 255 : h);
        }
        for (uint16_t i = 0; i < n; i++) px[i] = heat_color(heat[i]);
    }
};

// 256-entry output table: out = 255 * cap * (v/255 * brightness) ^ gamma. Brightness before the
// gamma (0.5 looks half as bright), cap after it (a current limit: 0.3 = 30 % of the full-white
// current). A lit input stays lit at full brightness.
inline void gamma_table(uint8_t lut[256], float brightness, float gamma = 2.2f, float cap = 1.0f) {
    brightness = brightness < 0 ? 0 : (brightness > 1 ? 1 : brightness);
    cap = cap < 0 ? 0 : (cap > 1 ? 1 : cap);
    for (int v = 0; v < 256; v++) {
        float x = v / 255.0f * brightness;
        int out = x > 0 ? (int)(255.0f * cap * powf(x, gamma) + 0.5f) : 0;
        if (v > 0 && brightness >= 1.0f && cap > 0 && out == 0) out = 1;
        lut[v] = (uint8_t)out;
    }
}

}  // namespace xpi
