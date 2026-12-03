// xpi_filters: sensor filters and unit conversions of the xpi_mcu modules.
//
// Board-independent like xpi_core.h: no Arduino, no micro-ROS, time passed in. Tested on the
// host with `pio test -e native`.
#pragma once

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "xpi_core.h"

namespace xpi {

static const float kGravity = 9.80665f;
static const float kDegToRad = 0.017453292519943295f;

// --------------------------------------------------------------------------- quaternion
struct Quat {
    float w = 1, x = 0, y = 0, z = 0;
};

// roll / pitch / yaw (rad, ZYX) of a quaternion, for tests and diagnostics
inline void quat_to_euler(const Quat &q, float &roll, float &pitch, float &yaw) {
    roll = atan2f(2.0f * (q.w * q.x + q.y * q.z), 1.0f - 2.0f * (q.x * q.x + q.y * q.y));
    float s = 2.0f * (q.w * q.y - q.z * q.x);
    pitch = fabsf(s) >= 1.0f ? copysignf(1.5707963f, s) : asinf(s);
    yaw = atan2f(2.0f * (q.w * q.z + q.x * q.y), 1.0f - 2.0f * (q.y * q.y + q.z * q.z));
}

// --------------------------------------------------------------------------- Madgwick
// Orientation from a gyro and an accelerometer (6 axes, no magnetometer: roll and pitch are
// held by gravity, yaw only integrates the gyro and drifts). S. Madgwick, "An efficient
// orientation filter for inertial and inertial/magnetic sensor arrays", 2010.
// beta: how hard gravity pulls the estimate (higher = faster, noisier). The first update with a
// valid accelerometer reading starts from that tilt instead of converging from level.
struct Madgwick {
    float beta = 0.1f;
    Quat q;
    bool initialised = false;

    void reset() { q = Quat(); initialised = false; }

    // gyro in rad/s, accel in any unit (only its direction is used), dt in s
    void update(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
        if (!(dt > 0.0f) || !isfinite(gx + gy + gz + ax + ay + az)) return;
        float an = sqrtf(ax * ax + ay * ay + az * az);
        if (!initialised) {
            if (an > 0.0f) init_from_accel(ax / an, ay / an, az / an);
            initialised = true;
        }
        float q0 = q.w, q1 = q.x, q2 = q.y, q3 = q.z;
        // rate of change from the gyro
        float qd0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        float qd1 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
        float qd2 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
        float qd3 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);
        if (an > 0.0f) {
            ax /= an; ay /= an; az /= an;
            // gradient descent step towards the measured gravity
            float f1 = 2.0f * (q1 * q3 - q0 * q2) - ax;
            float f2 = 2.0f * (q0 * q1 + q2 * q3) - ay;
            float f3 = 1.0f - 2.0f * (q1 * q1 + q2 * q2) - az;
            float s0 = -2.0f * q2 * f1 + 2.0f * q1 * f2;
            float s1 = 2.0f * q3 * f1 + 2.0f * q0 * f2 - 4.0f * q1 * f3;
            float s2 = -2.0f * q0 * f1 + 2.0f * q3 * f2 - 4.0f * q2 * f3;
            float s3 = 2.0f * q1 * f1 + 2.0f * q2 * f2;
            float sn = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
            if (sn > 0.0f) {
                qd0 -= beta * s0 / sn; qd1 -= beta * s1 / sn;
                qd2 -= beta * s2 / sn; qd3 -= beta * s3 / sn;
            }
        }
        q0 += qd0 * dt; q1 += qd1 * dt; q2 += qd2 * dt; q3 += qd3 * dt;
        float n = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        if (n > 0.0f) { q.w = q0 / n; q.x = q1 / n; q.y = q2 / n; q.z = q3 / n; }
    }

    // tilt that makes the body z axis point along the measured "up" (yaw 0)
    void init_from_accel(float ax, float ay, float az) {
        float roll = atan2f(ay, az);
        float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
        float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
        float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
        q.w = cr * cp; q.x = sr * cp; q.y = cr * sp; q.z = -sr * sp;
    }
};

// --------------------------------------------------------------------------- gyro bias
// Mean of the gyro while the robot stands still at start; `done` after `samples` readings.
// A reading that moves more than `motion_limit` rad/s from the running mean restarts it (the
// robot was moved): better a late start than a yaw that drifts from the first second.
struct GyroBias {
    uint16_t samples = 200;
    float motion_limit = 0.05f;
    float bias[3] = {0, 0, 0};
    float sum[3] = {0, 0, 0};
    uint16_t count = 0;
    bool done = false;
    uint16_t restarts = 0;

    void add(float gx, float gy, float gz) {
        if (done) return;
        float g[3] = {gx, gy, gz};
        if (count > 10) {
            for (int i = 0; i < 3; i++)
                if (fabsf(g[i] - sum[i] / count) > motion_limit) {
                    count = 0; sum[0] = sum[1] = sum[2] = 0; restarts++;
                    return;
                }
        }
        for (int i = 0; i < 3; i++) sum[i] += g[i];
        if (++count >= samples) {
            for (int i = 0; i < 3; i++) bias[i] = sum[i] / count;
            done = true;
        }
    }
};

// --------------------------------------------------------------------------- MPU6050
// Raw big-endian registers 0x3B..0x48 (accel xyz, temperature, gyro xyz) to SI units, for the
// ranges the module sets: accel +-4 g (8192 LSB/g), gyro +-500 deg/s (65.5 LSB/(deg/s)).
struct ImuSample {
    float ax, ay, az;   // m/s^2
    float gx, gy, gz;   // rad/s
    float temp_c;
};

inline int16_t be16(const uint8_t *p) { return (int16_t)((uint16_t)p[0] << 8 | p[1]); }
inline int16_t le16(const uint8_t *p) { return (int16_t)((uint16_t)p[1] << 8 | p[0]); }

inline ImuSample mpu6050_convert(const uint8_t raw[14]) {
    const float a = kGravity / 8192.0f, g = kDegToRad / 65.5f;
    ImuSample s;
    s.ax = be16(raw + 0) * a; s.ay = be16(raw + 2) * a; s.az = be16(raw + 4) * a;
    s.temp_c = be16(raw + 6) / 340.0f + 36.53f;
    s.gx = be16(raw + 8) * g; s.gy = be16(raw + 10) * g; s.gz = be16(raw + 12) * g;
    return s;
}

// --------------------------------------------------------------------------- BNO055
// Little-endian registers in the units the module selects (UNIT_SEL = 0x02): quaternion
// 1/16384, gyro rad/s 1/900, accel m/s^2 1/100.
inline Quat bno055_quat(const uint8_t raw[8]) {
    Quat q;
    q.w = le16(raw + 0) / 16384.0f; q.x = le16(raw + 2) / 16384.0f;
    q.y = le16(raw + 4) / 16384.0f; q.z = le16(raw + 6) / 16384.0f;
    return q;
}
inline void bno055_vec(const uint8_t raw[6], float scale, float &x, float &y, float &z) {
    x = le16(raw + 0) / scale; y = le16(raw + 2) / scale; z = le16(raw + 4) / scale;
}

// --------------------------------------------------------------------------- median
// Median of the last N values: drops single spikes (an ultrasonic echo off the floor) without
// the lag of a long average.
template <int N>
struct MedianFilter {
    float buf[N];
    int count = 0, head = 0;

    void reset() { count = 0; head = 0; }

    float update(float v) {
        buf[head] = v;
        head = (head + 1) % N;
        if (count < N) count++;
        float tmp[N];
        memcpy(tmp, buf, sizeof(float) * count);
        // insertion sort: N is small; +inf (no echo) sorts last, as it should
        for (int i = 1; i < count; i++) {
            float x = tmp[i];
            int j = i - 1;
            while (j >= 0 && tmp[j] > x) { tmp[j + 1] = tmp[j]; j--; }
            tmp[j + 1] = x;
        }
        return count % 2 ? tmp[count / 2] : 0.5f * (tmp[count / 2 - 1] + tmp[count / 2]);
    }
};

// --------------------------------------------------------------------------- EMA
struct Ema {
    float alpha = 0.2f;
    float value = NAN;
    float update(float v) {
        value = isnan(value) ? v : value + alpha * (v - value);
        return value;
    }
};

// --------------------------------------------------------------------------- debounce
// A level counts once it has been stable for `stable_ms`.
struct Debouncer {
    uint32_t stable_ms = 20;
    bool state = false;
    bool candidate = false;
    uint32_t since = 0;
    bool primed = false;

    // returns true when `state` changed
    bool update(bool level, uint32_t now_ms) {
        if (!primed) { state = candidate = level; since = now_ms; primed = true; return false; }
        if (level != candidate) { candidate = level; since = now_ms; return false; }
        if (candidate != state && (uint32_t)(now_ms - since) >= stable_ms) { state = candidate; return true; }
        return false;
    }
};

// --------------------------------------------------------------------------- HC-SR04
// Echo pulse width to metres (sound travels there and back). Speed of sound in dry air:
// 331.3 + 0.606 * T (m/s). 0 or longer than the sensor's range -> +inf ("nothing in range", as
// sensor_msgs/Range defines it).
inline float echo_to_metres(uint32_t width_us, float temp_c = 20.0f, float max_m = 4.0f) {
    if (width_us == 0) return INFINITY;
    float c = 331.3f + 0.606f * temp_c;
    float d = (float)width_us * 1e-6f * c * 0.5f;
    return d > max_m ? INFINITY : d;
}

// --------------------------------------------------------------------------- obstacle gate
// Diff drive, commands -1..1 for the left (a) and right (b) wheel, positive = forward. With an
// obstacle closer than `stop_m` ahead, the forward part of the motion is removed; turning on
// the spot and reversing still work, so the robot can get away. Between stop_m and slow_m the
// forward part is scaled down linearly. A reading older than `max_age_ms` counts as an obstacle
// when `fail_safe` (a dead sensor stops forward driving rather than being ignored).
struct ObstacleGate {
    float stop_m = 0.0f;          // 0 = off
    float slow_m = 0.0f;          // > stop_m: slow down from here
    uint32_t max_age_ms = 300;
    bool fail_safe = true;
    bool blocking = false;        // last apply() limited the forward motion

    // range_m: last reading (+inf = clear), age_ms: how old it is
    void apply(float &a, float &b, float range_m, uint32_t age_ms) {
        blocking = false;
        if (!(stop_m > 0.0f)) return;
        float forward = 0.5f * (a + b);
        if (forward <= 0.0f) return;
        float allowed;
        if (age_ms > max_age_ms || isnan(range_m)) allowed = fail_safe ? 0.0f : 1.0f;
        else if (range_m <= stop_m) allowed = 0.0f;
        else if (slow_m > stop_m && range_m < slow_m) allowed = (range_m - stop_m) / (slow_m - stop_m);
        else allowed = 1.0f;
        if (allowed >= 1.0f) return;
        float cut = forward * (1.0f - allowed);
        a -= cut; b -= cut;
        blocking = true;
    }
};

// --------------------------------------------------------------------------- servos
// Angle (deg) to pulse (us), and a rate limit so a servo does not slam to a new position.
struct ServoShape {
    float min_deg = 0.0f, max_deg = 180.0f;
    float min_us = 500.0f, max_us = 2500.0f;   // SG90 / MG996R class; many need 1000-2000

    float pulse_us(float deg) const {
        deg = clampf(deg, min_deg, max_deg);
        return min_us + (deg - min_deg) / (max_deg - min_deg) * (max_us - min_us);
    }
};

struct Slew {
    float rate = 0.0f;            // units/s, 0 = no limit
    float value = NAN;            // NAN until the first target

    float update(float target, float dt) {
        if (isnan(target)) return value;
        if (isnan(value) || !(rate > 0.0f)) { value = target; return value; }
        float step = rate * dt;
        float d = target - value;
        value += d > step ? step : (d < -step ? -step : d);
        return value;
    }
};

// --------------------------------------------------------------------------- PCA9685
// 25 MHz oscillator, 12-bit counter: prescale for a PWM frequency, and the counter value of a
// pulse width.
inline uint8_t pca9685_prescale(float freq_hz) {
    float p = 25000000.0f / (4096.0f * freq_hz) - 1.0f;
    return (uint8_t)clampf(roundf(p), 3.0f, 255.0f);
}
inline uint16_t pca9685_ticks(float pulse_us, uint8_t prescale) {
    float period_us = 4096.0f * (prescale + 1) / 25.0f;   // one tick = (prescale+1)/25 MHz
    float t = pulse_us / period_us * 4096.0f;
    return (uint16_t)clampf(roundf(t), 0.0f, 4095.0f);
}

// --------------------------------------------------------------------------- colours
// 0..1 colour channel to an 8-bit LED value, with a gamma curve so that 0.5 looks half as
// bright, and the alpha used as brightness.
inline uint8_t led_level(float c, float brightness = 1.0f, float gamma = 2.2f) {
    if (!isfinite(c)) c = 0.0f;
    if (!isfinite(brightness)) brightness = 1.0f;
    float v = powf(clampf(c, 0.0f, 1.0f), gamma) * clampf(brightness, 0.0f, 1.0f);
    return (uint8_t)(v * 255.0f + 0.5f);
}

}  // namespace xpi
