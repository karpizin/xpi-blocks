// Host tests of the on-board LED effects (xpi_led_fx.h): pio test -e native
#include <unity.h>

#include <xpi_led_fx.h>

using namespace xpi;

void setUp() {}
void tearDown() {}

static const uint16_t N = 60;
static Rgb g_px[N];
static uint8_t g_heat[N];
static const Rgb WHITE{255, 255, 255};

static LedFx make(Fx f, Rgb c = WHITE, float speed = 1.0f, uint16_t n = N) {
    LedFx fx(n, g_px, g_heat);
    fx.set_effect(f);
    fx.color = c;
    fx.set_speed(speed);
    return fx;
}

// run `seconds` at `fps` frames per second, starting at t0_ms
static void run(LedFx &fx, float seconds, int fps, uint32_t t0_ms = 1000) {
    int frames = (int)(seconds * fps + 0.5f);
    for (int k = 0; k <= frames; k++) fx.render(t0_ms + (uint32_t)(k * 1000 / fps));
}

static int brightest(const LedFx &fx) {
    int best = 0, sum = -1;
    for (int i = 0; i < fx.n; i++) {
        int s = fx.px[i].r + fx.px[i].g + fx.px[i].b;
        if (s > sum) { sum = s; best = i; }
    }
    return best;
}

static int lit(const LedFx &fx) {
    int c = 0;
    for (int i = 0; i < fx.n; i++) c += fx.px[i] != Rgb{0, 0, 0};
    return c;
}

// ----------------------------------------------------------------------------- names
void test_names_match_the_pi_effects() {
    Fx f;
    TEST_ASSERT_TRUE(fx_from_name("fire_2012", f));
    TEST_ASSERT_TRUE(f == Fx::Fire2012);
    TEST_ASSERT_TRUE(fx_from_name("rainbow_cycle", f));
    TEST_ASSERT_FALSE(fx_from_name("plasma_2d", f));
    TEST_ASSERT_EQUAL_STRING("comet", fx_name(Fx::Comet));
}

// ----------------------------------------------------------------------------- clock
void test_comet_pace_does_not_depend_on_the_frame_rate() {
    int fps_list[] = {10, 30, 50, 100};
    for (int fps : fps_list) {
        LedFx fx = make(Fx::Comet);
        run(fx, 1.0f, fps);
        int head = brightest(fx);
        TEST_ASSERT_INT_WITHIN(1, 30, head);           // 30 px/s
    }
}

void test_speed_multiplies_and_zero_freezes() {
    LedFx a = make(Fx::Comet, WHITE, 2.0f);
    run(a, 0.5f, 30);
    LedFx b = make(Fx::Comet, WHITE, 1.0f);
    run(b, 1.0f, 30);
    TEST_ASSERT_EQUAL(brightest(b), brightest(a));
    LedFx z = make(Fx::Comet, WHITE, 0.0f);
    run(z, 1.0f, 30);
    TEST_ASSERT_EQUAL(0, z.step);
    TEST_ASSERT_EQUAL(1, lit(z));                       // first frame drawn
}

void test_backwards_and_limits() {
    LedFx fx = make(Fx::Comet, WHITE, -1.0f);
    run(fx, 0.5f, 30);
    TEST_ASSERT_INT_WITHIN(1, N - 15, brightest(fx));  // wrapped, moving down
    fx.set_speed(NAN);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, fx.speed);
    fx.set_speed(1e9f);
    TEST_ASSERT_EQUAL_FLOAT(LedFx::kMaxSpeed, fx.speed);
    LedFx s = make(Fx::Comet);
    s.render(0);
    s.render(60000);                                    // a stalled minute
    TEST_ASSERT_TRUE(s.step <= 1 + LedFx::kMaxTicks);
}

void test_millis_wrap() {
    LedFx fx = make(Fx::Breathe);
    fx.render(0xFFFFFF00u);
    fx.render(0x00000100u);                             // 512 ms later
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.25f, fx.t);        // capped at kMaxDt
}

// ----------------------------------------------------------------------------- effects
void test_solid_off_blink() {
    LedFx fx = make(Fx::Solid, {10, 20, 30});
    fx.render(0);
    TEST_ASSERT_TRUE(fx.px[N - 1] == (Rgb{10, 20, 30}));
    fx.set_effect(Fx::Blink);
    fx.t = 0.5f; fx.draw_timed();
    TEST_ASSERT_EQUAL(N, lit(fx));
    fx.t = 1.5f; fx.draw_timed();
    TEST_ASSERT_EQUAL(0, lit(fx));
    fx.set_effect(Fx::Off);
    fx.render(10);
    TEST_ASSERT_EQUAL(0, lit(fx));
}

void test_breathe_period_two_seconds() {
    LedFx fx = make(Fx::Breathe, WHITE);
    fx.t = 0.5f; fx.draw_timed();
    uint8_t peak = fx.px[0].r;
    fx.t = 1.5f; fx.draw_timed();
    uint8_t low = fx.px[0].r;
    fx.t = 2.5f; fx.draw_timed();
    TEST_ASSERT_TRUE(peak > 240 && low < 5);
    TEST_ASSERT_EQUAL(peak, fx.px[0].r);
}

void test_rainbows() {
    LedFx fx = make(Fx::StaticRainbow);
    fx.render(0);
    TEST_ASSERT_TRUE(fx.px[0] == color_wheel(0));
    TEST_ASSERT_TRUE(fx.px[30] == color_wheel(128));
    LedFx c = make(Fx::RainbowCycle);
    run(c, 1.0f, 30);
    TEST_ASSERT_TRUE(c.px[0] == color_wheel((uint8_t)(c.step - 1)));   // one wheel step per tick
    TEST_ASSERT_INT_WITHIN(1, 31, c.step);
}

void test_larson_bounces() {
    LedFx fx = make(Fx::LarsonScanner, {255, 0, 0});
    int max_pos = 0, last = 0;
    bool came_back = false;
    for (int k = 0; k <= 120; k++) {
        fx.tick(1);                                     // one step at a time
        int p = brightest(fx);
        if (p > max_pos) max_pos = p;
        if (p < last) came_back = true;
        last = p;
    }
    TEST_ASSERT_EQUAL(N - 1, max_pos);
    TEST_ASSERT_TRUE(came_back);
}

void test_theater_chase_and_wipe() {
    LedFx fx = make(Fx::TheaterChase);
    fx.render(0);
    TEST_ASSERT_EQUAL(N / 3, lit(fx));
    LedFx w = make(Fx::ColorWipe, {0, 0, 255}, 4.0f);
    run(w, 0.25f, 30);                                  // 30 ticks
    int count = lit(w);
    TEST_ASSERT_INT_WITHIN(1, 31, count);
    for (int i = 0; i < count; i++) TEST_ASSERT_TRUE(w.px[i] != (Rgb{0, 0, 0}));   // no gaps
}

void test_sparkle_and_fade() {
    LedFx fx = make(Fx::Sparkle);
    fx.rng.s = 12345;
    int sparks = 0;
    for (int k = 0; k <= 300; k++) {                   // 10 s: ~5 % of 300 ticks spark
        fx.render(1000 + k * 1000 / 30);
        sparks += lit(fx) > 0;
    }
    TEST_ASSERT_TRUE(sparks > 50);
    LedFx f = make(Fx::Solid, {8, 8, 8});
    f.render(0);
    f.fade(10);
    TEST_ASSERT_TRUE(f.px[0] == (Rgb{7, 7, 7}));       // dim colours fade, not vanish
    for (int i = 0; i < 20; i++) f.fade(1);
    TEST_ASSERT_TRUE(f.px[0] == (Rgb{0, 0, 0}));
}

void test_fire_burns_from_the_start_of_the_strip() {
    LedFx fx = make(Fx::Fire2012);
    fx.rng.s = 99;
    long low = 0, high = 0;
    for (int k = 0; k < 300; k++) {
        fx.render(1000 + k * 1000 / 30);
        if (k > 60) {
            for (int i = 0; i < 10; i++) low += fx.px[i].r + fx.px[i].g;
            for (int i = N - 10; i < N; i++) high += fx.px[i].r + fx.px[i].g;
        }
    }
    TEST_ASSERT_TRUE(low > 3 * (high + 1));
    LedFx cold = make(Fx::Fire2012);
    cold.fire_sparking = 0;
    run(cold, 2.0f, 30);
    TEST_ASSERT_EQUAL(0, lit(cold));
}

void test_tiny_strips() {
    for (int f = 0; f < (int)Fx::Count; f++) {
        LedFx one = make((Fx)f, WHITE, 3.0f, 1);
        run(one, 1.0f, 30);
        LedFx none = make((Fx)f, WHITE, 1.0f, 0);
        run(none, 0.2f, 30);
    }
    TEST_PASS();
}

// ----------------------------------------------------------------------------- output
void test_gamma_table() {
    uint8_t lut[256];
    gamma_table(lut, 1.0f);
    TEST_ASSERT_EQUAL(0, lut[0]);
    TEST_ASSERT_EQUAL(255, lut[255]);
    TEST_ASSERT_EQUAL(56, lut[128]);
    TEST_ASSERT_EQUAL(1, lut[1]);
    gamma_table(lut, 0.5f);
    TEST_ASSERT_EQUAL(55, lut[255]);
    gamma_table(lut, 0.0f);
    TEST_ASSERT_EQUAL(0, lut[255]);
    gamma_table(lut, 1.0f, 2.2f, 0.3f);                 // current cap after the gamma
    TEST_ASSERT_EQUAL(77, lut[255]);
    TEST_ASSERT_EQUAL(1, lut[1]);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_names_match_the_pi_effects);
    RUN_TEST(test_comet_pace_does_not_depend_on_the_frame_rate);
    RUN_TEST(test_speed_multiplies_and_zero_freezes);
    RUN_TEST(test_backwards_and_limits);
    RUN_TEST(test_millis_wrap);
    RUN_TEST(test_solid_off_blink);
    RUN_TEST(test_breathe_period_two_seconds);
    RUN_TEST(test_rainbows);
    RUN_TEST(test_larson_bounces);
    RUN_TEST(test_theater_chase_and_wipe);
    RUN_TEST(test_sparkle_and_fade);
    RUN_TEST(test_fire_burns_from_the_start_of_the_strip);
    RUN_TEST(test_tiny_strips);
    RUN_TEST(test_gamma_table);
    return UNITY_END();
}
