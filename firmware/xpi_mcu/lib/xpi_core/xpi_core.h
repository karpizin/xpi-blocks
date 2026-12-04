// xpi_core: the board-independent logic of the xpi_mcu firmware.
//
// No Arduino, no micro-ROS: plain C++ on integers and floats, so the same code runs on the
// ESP32, the RP2040 and the host (`pio test -e native`). Time is always passed in, never read.
#pragma once

#include <math.h>
#include <stdint.h>

namespace xpi {

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// --------------------------------------------------------------------------- quadrature
// X4 decoding: every edge of A and B counts. Index = (previous AB << 2) | new AB.
// +1 / -1 for a valid step, 0 for no change or an invalid jump (both lines changed: a missed
// edge; counting it either way would be a guess).
static const int8_t kQuadTable[16] = {0, -1, +1, 0, +1, 0, 0, -1, -1, 0, 0, +1, 0, +1, -1, 0};

struct Quadrature {
    uint8_t state = 0;       // last AB
    int32_t count = 0;       // wraps at +-2^31 like the Int32 topic; consumers handle the wrap
    uint32_t errors = 0;     // invalid transitions (noise, or edges faster than the ISR)

    void begin(bool a, bool b) { state = (uint8_t)((a ? 2 : 0) | (b ? 1 : 0)); }

    // Called from the pin interrupt with the current levels of both lines.
    void update(bool a, bool b) {
        uint8_t now = (uint8_t)((a ? 2 : 0) | (b ? 1 : 0));
        uint8_t idx = (uint8_t)((state << 2) | now);
        int8_t step = kQuadTable[idx];
        if (step == 0 && now != state) errors++;
        // unsigned add: wrap-around is defined behaviour
        count = (int32_t)((uint32_t)count + (uint32_t)(int32_t)step);
        state = now;
    }
};

// --------------------------------------------------------------------------- velocity
// Ticks per second from the change of a cumulative count, low-pass filtered.
struct VelocityEstimator {
    float alpha = 0.3f;      // weight of the new sample (1 = no filter)
    float value = 0.0f;      // ticks/s
    int32_t last = 0;
    bool primed = false;

    void reset(int32_t count) { last = count; value = 0.0f; primed = true; }

    float update(int32_t count, float dt) {
        if (!primed || !(dt > 0.0f)) { reset(count); return value; }
        int32_t delta = (int32_t)((uint32_t)count - (uint32_t)last);   // wrap-safe
        last = count;
        float raw = (float)delta / dt;
        value += alpha * (raw - value);
        return value;
    }
};

// --------------------------------------------------------------------------- PID
// Velocity loop: duty = feedforward * setpoint/max + PID(error), clamped to +-1.
// The integrator stops growing while the output is saturated (no wind-up), and is cleared
// when the setpoint is zero: stopping never waits for the loop.
struct WheelController {
    float kp = 0.0f, ki = 0.0f, kd = 0.0f;   // per unit of normalised speed (setpoint/max)
    float feedforward = 1.0f;                 // duty at full speed command
    float max_ticks_per_s = 0.0f;             // 0 = open loop: duty = command
    float integral = 0.0f;
    float last_error = 0.0f;

    void reset() { integral = 0.0f; last_error = 0.0f; }

    // command: -1..1 (fraction of max speed). measured: ticks/s. Returns the duty -1..1.
    float update(float command, float measured, float dt) {
        if (!isfinite(command)) command = 0.0f;
        command = clampf(command, -1.0f, 1.0f);
        if (command == 0.0f) { reset(); return 0.0f; }
        if (!(max_ticks_per_s > 0.0f)) return command;            // open loop
        float error = command - measured / max_ticks_per_s;        // normalised units
        float deriv = dt > 0.0f ? (error - last_error) / dt : 0.0f;
        last_error = error;
        float unsat = feedforward * command + kp * error + ki * (integral + error * dt) + kd * deriv;
        float out = clampf(unsat, -1.0f, 1.0f);
        // conditional integration: only if not pushing further into saturation
        if (out == unsat || (unsat > 1.0f && error < 0.0f) || (unsat < -1.0f && error > 0.0f))
            integral += error * dt;
        return out;
    }
};

// --------------------------------------------------------------------------- watchdog
// A command older than timeout_ms counts as zero. now_ms wraps (millis()); the subtraction
// is unsigned so the wrap after 49 days is harmless.
struct CommandWatchdog {
    uint32_t timeout_ms = 500;
    uint32_t last_ms = 0;
    float value = 0.0f;
    bool seen = false;

    void set(float v, uint32_t now_ms) {
        value = isfinite(v) ? clampf(v, -1.0f, 1.0f) : 0.0f;
        last_ms = now_ms;
        seen = true;
    }
    bool expired(uint32_t now_ms) const { return !seen || (uint32_t)(now_ms - last_ms) > timeout_ms; }
    float get(uint32_t now_ms) const { return expired(now_ms) ? 0.0f : value; }
    void clear() { seen = false; value = 0.0f; }
};

// --------------------------------------------------------------------------- agent link
// The usual micro-ROS reconnection loop: wait for the agent, create the entities, run while
// pings succeed, tear down and start over when the agent or the cable goes away.
enum class LinkState : uint8_t { WaitingAgent, AgentAvailable, Connected, Disconnected };

struct AgentLink {
    LinkState state = LinkState::WaitingAgent;
    uint32_t last_check_ms = 0;
    uint32_t wait_period_ms = 500;     // ping while waiting
    uint32_t check_period_ms = 1000;   // ping while connected
    uint8_t failed_pings = 0;
    uint8_t max_failed_pings = 3;      // one lost ping is not a lost agent
    uint32_t reconnects = 0;

    bool due(uint32_t now_ms) const {
        uint32_t period = state == LinkState::Connected ? check_period_ms : wait_period_ms;
        return (uint32_t)(now_ms - last_check_ms) >= period;
    }

    // One step. ping(): is the agent answering. create(): make node/publishers/...; true on
    // success. destroy(): release them. Returns the state after the step.
    template <typename Ping, typename Create, typename Destroy>
    LinkState step(uint32_t now_ms, Ping ping, Create create, Destroy destroy) {
        switch (state) {
            case LinkState::WaitingAgent:
                if (due(now_ms)) {
                    last_check_ms = now_ms;
                    if (ping()) state = LinkState::AgentAvailable;
                }
                break;
            case LinkState::AgentAvailable:
                if (create()) {
                    state = LinkState::Connected;
                    failed_pings = 0;
                    last_check_ms = now_ms;
                } else {
                    destroy();
                    state = LinkState::WaitingAgent;
                }
                break;
            case LinkState::Connected:
                if (due(now_ms)) {
                    last_check_ms = now_ms;
                    if (ping()) failed_pings = 0;
                    else if (++failed_pings >= max_failed_pings) state = LinkState::Disconnected;
                }
                break;
            case LinkState::Disconnected:
                destroy();
                reconnects++;
                state = LinkState::WaitingAgent;
                break;
        }
        return state;
    }
};

// --------------------------------------------------------------------------- battery
// Voltage at the battery from an ADC reading behind a divider, averaged.
struct BatteryMonitor {
    float adc_ref = 3.3f;        // V at full scale
    float adc_max = 4095.0f;     // full-scale reading
    float divider = 1.0f;        // V_battery / V_pin, e.g. 100k/22k -> (100+22)/22
    float alpha = 0.1f;
    float volts = NAN;

    float update(uint32_t raw) {
        float v = (float)raw / adc_max * adc_ref * divider;
        volts = isnan(volts) ? v : volts + alpha * (v - volts);
        return volts;
    }
};

}  // namespace xpi
