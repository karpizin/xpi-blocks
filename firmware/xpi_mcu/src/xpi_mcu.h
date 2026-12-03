// Shared by main.cpp and the peripheral modules (src/mod_*.cpp).
//
// A module is a peripheral that can be switched on with a build flag (see include/config.h):
// it sets up its hardware once, creates its publishers / subscriptions each time the agent
// connects, releases them when it goes, and does its work in poll() on the micro-ROS loop.
// Nothing in a module runs on the control core: a module can never delay a motor stop.
#pragma once

#include <Arduino.h>

#include <builtin_interfaces/msg/time.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rosidl_runtime_c/string.h>

#include <stddef.h>
#include <stdint.h>

#include "config.h"
#include "xpi_core.h"
#include "xpi_filters.h"

namespace xpi {

// a failed publish / fini is not fatal (the link monitor notices a lost agent)
template <typename T> static inline void soft(T) {}
template <typename T> static inline T load(const T &v) { return __atomic_load_n(&v, __ATOMIC_ACQUIRE); }
template <typename T> static inline void store(T &v, T x) { __atomic_store_n(&v, x, __ATOMIC_RELEASE); }

struct Module {
    const char *name;                              // key in /diagnostics
    uint8_t handles;                               // executor handles (subscriptions) it adds
    void (*setup)();                               // once, from setup()
    bool (*create)(rcl_node_t *node, rclc_executor_t *executor);   // agent connected
    void (*destroy)(rcl_node_t *node);             // agent gone (or create failed half-way)
    void (*poll)(uint32_t now_ms, bool connected); // every pass of the micro-ROS loop
    const char *(*status)();                       // short state for /diagnostics
};

// ---- provided by main.cpp
// "<XPI_NODE_NAME>/<suffix>" into buf
void make_topic(char *buf, size_t size, const char *suffix);
// header stamp: ROS time once synchronised with the agent, else 0
void stamp_now(builtin_interfaces__msg__Time &t);
// point a ROS string at a static buffer (no allocation on the MCU)
void set_ros_string(rosidl_runtime_c__String &s, const char *text, size_t capacity);
bool link_connected();
bool estop_active();
bool obstacle_blocking();

// ---- I2C (mod_i2c.cpp): one bus for every I2C module, used from the micro-ROS loop only
bool i2c_begin();                                  // idempotent
bool i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value);
bool i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, size_t n);
bool i2c_present(uint8_t addr);

// ---- range for the obstacle gate (mod_range.cpp); false when there is no range sensor
bool range_latest(uint32_t now_ms, float &metres, uint32_t &age_ms);

// ---- modules (each defined only when its flag is on)
extern const Module kImuModule;
extern const Module kRangeModule;
extern const Module kServoModule;
extern const Module kLedStripModule;
extern const Module kGpioModule;

}  // namespace xpi
