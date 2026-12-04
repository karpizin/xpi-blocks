// IMU module: <node>/imu (sensor_msgs/Imu) from an MPU6050 (Madgwick filter on the board) or
// a BNO055 (its own fusion). Sampled at 100 Hz, published at XPI_IMU_HZ. A missing chip is
// retried every 2 s, so it can be plugged in (or come back after a glitch) without a reset.
#include "xpi_mcu.h"

#if XPI_IMU != XPI_IMU_NONE

#include <sensor_msgs/msg/imu.h>

namespace xpi {

static const uint32_t kSamplePeriodMs = 10;
static const uint32_t kRetryMs = 2000;

enum class ImuState : uint8_t { Absent, Calibrating, Running };
static ImuState g_state = ImuState::Absent;
static uint32_t g_last_try_ms = 0, g_last_sample_ms = 0, g_last_pub_ms = 0;
static uint32_t g_errors = 0;
static char g_status[32] = "absent";

static rcl_publisher_t g_pub;
static bool g_have_pub = false;
static sensor_msgs__msg__Imu g_msg;
static char g_topic[48];
static char g_frame[] = XPI_IMU_FRAME;

// latest values
static Quat g_q;
static float g_gyro[3], g_acc[3];
static bool g_have_data = false;

#if XPI_IMU == XPI_IMU_MPU6050
static Madgwick g_filter;
static GyroBias g_bias;

static bool chip_init() {
    uint8_t who = 0;
    if (!i2c_read_regs(XPI_IMU_ADDR, 0x75, &who, 1)) return false;
    // MPU6050 0x68, MPU6500 0x70, MPU9250 0x71, MPU9255 0x73; many clones answer 0x98 / 0x72
    if (who != 0x68 && who != 0x70 && who != 0x71 && who != 0x72 && who != 0x73 && who != 0x98) return false;
    bool ok = i2c_write_reg(XPI_IMU_ADDR, 0x6B, 0x80);          // reset
    delay(50);
    ok = ok && i2c_write_reg(XPI_IMU_ADDR, 0x6B, 0x01);          // wake, clock = gyro X PLL
    ok = ok && i2c_write_reg(XPI_IMU_ADDR, 0x1A, 0x03);          // DLPF 44 Hz (sampled at 100 Hz)
    ok = ok && i2c_write_reg(XPI_IMU_ADDR, 0x19, 0x09);          // 1 kHz / (1 + 9) = 100 Hz
    ok = ok && i2c_write_reg(XPI_IMU_ADDR, 0x1B, 0x08);          // gyro +-500 deg/s
    ok = ok && i2c_write_reg(XPI_IMU_ADDR, 0x1C, 0x08);          // accel +-4 g
    g_filter.reset();
    g_filter.beta = XPI_MADGWICK_BETA;
    g_bias = GyroBias();
    return ok;
}

static bool chip_read(float dt) {
    uint8_t raw[14];
    if (!i2c_read_regs(XPI_IMU_ADDR, 0x3B, raw, sizeof(raw))) return false;
    ImuSample s = mpu6050_convert(raw);
    if (!g_bias.done) {
        g_bias.add(s.gx, s.gy, s.gz);
        g_state = g_bias.done ? ImuState::Running : ImuState::Calibrating;
        return true;
    }
    g_gyro[0] = s.gx - g_bias.bias[0];
    g_gyro[1] = s.gy - g_bias.bias[1];
    g_gyro[2] = s.gz - g_bias.bias[2];
    g_acc[0] = s.ax; g_acc[1] = s.ay; g_acc[2] = s.az;
    g_filter.update(g_gyro[0], g_gyro[1], g_gyro[2], s.ax, s.ay, s.az, dt);
    g_q = g_filter.q;
    g_have_data = true;
    return true;
}

// roll / pitch from gravity: good; yaw: gyro only, drifts
static const double kOrientCov[3] = {0.0025, 0.0025, 1000.0};

#else  // BNO055

static bool chip_init() {
    uint8_t id = 0;
    if (!i2c_read_regs(XPI_IMU_ADDR, 0x00, &id, 1) || id != 0xA0) return false;
    bool ok = i2c_write_reg(XPI_IMU_ADDR, 0x3D, 0x00);           // CONFIG mode
    delay(25);
    ok = ok && i2c_write_reg(XPI_IMU_ADDR, 0x3E, 0x00);          // normal power
    ok = ok && i2c_write_reg(XPI_IMU_ADDR, 0x07, 0x00);          // register page 0
    ok = ok && i2c_write_reg(XPI_IMU_ADDR, 0x3B, 0x02);          // m/s^2, rad/s
    ok = ok && i2c_write_reg(XPI_IMU_ADDR, 0x3D, 0x0C);          // NDOF fusion
    delay(20);
    g_state = ImuState::Running;
    return ok;
}

static bool chip_read(float) {
    uint8_t q[8], g[6], a[6];
    if (!i2c_read_regs(XPI_IMU_ADDR, 0x20, q, 8)) return false;
    if (!i2c_read_regs(XPI_IMU_ADDR, 0x14, g, 6)) return false;
    if (!i2c_read_regs(XPI_IMU_ADDR, 0x08, a, 6)) return false;
    g_q = bno055_quat(q);
    bno055_vec(g, 900.0f, g_gyro[0], g_gyro[1], g_gyro[2]);
    bno055_vec(a, 100.0f, g_acc[0], g_acc[1], g_acc[2]);
    // all-zero quaternion: fusion not running yet
    g_have_data = (g_q.w != 0.0f || g_q.x != 0.0f || g_q.y != 0.0f || g_q.z != 0.0f);
    return true;
}

static const double kOrientCov[3] = {0.0025, 0.0025, 0.01};
#endif

static void setup() {
    i2c_begin();
    set_ros_string(g_msg.header.frame_id, g_frame, sizeof(g_frame));
    for (int i = 0; i < 9; i++) {
        g_msg.orientation_covariance[i] = 0.0;
        g_msg.angular_velocity_covariance[i] = 0.0;
        g_msg.linear_acceleration_covariance[i] = 0.0;
    }
    for (int i = 0; i < 3; i++) {
        g_msg.orientation_covariance[i * 4] = kOrientCov[i];
        g_msg.angular_velocity_covariance[i * 4] = 0.0004;     // ~1 deg/s noise
        g_msg.linear_acceleration_covariance[i * 4] = 0.04;    // ~0.2 m/s^2
    }
}

static bool create(rcl_node_t *node, rclc_executor_t *) {
    make_topic(g_topic, sizeof(g_topic), "imu");
    // best effort, like the sensor drivers on the Pi (SensorDataQoS)
    g_have_pub = rclc_publisher_init_best_effort(&g_pub, node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
                                                 g_topic) == RCL_RET_OK;
    return g_have_pub;
}

static void destroy(rcl_node_t *node) {
    if (g_have_pub) soft(rcl_publisher_fini(&g_pub, node));
    g_have_pub = false;
}

static void poll(uint32_t now_ms, bool connected) {
    if (g_state == ImuState::Absent) {
        if ((uint32_t)(now_ms - g_last_try_ms) < kRetryMs) return;
        g_last_try_ms = now_ms;
        if (chip_init()) {
            if (g_state == ImuState::Absent) g_state = ImuState::Calibrating;
            g_last_sample_ms = now_ms;
        }
        return;
    }
    uint32_t since = now_ms - g_last_sample_ms;
    if (since < kSamplePeriodMs) return;
    g_last_sample_ms = now_ms;
    if (!chip_read(since * 1e-3f)) {
        if (++g_errors % 10 == 0) { g_state = ImuState::Absent; g_have_data = false; }   // re-init
        return;
    }
    if (!connected || !g_have_pub || !g_have_data) return;
    if ((uint32_t)(now_ms - g_last_pub_ms) < 1000u / XPI_IMU_HZ) return;
    g_last_pub_ms = now_ms;
    stamp_now(g_msg.header.stamp);
    g_msg.orientation.w = g_q.w; g_msg.orientation.x = g_q.x;
    g_msg.orientation.y = g_q.y; g_msg.orientation.z = g_q.z;
    g_msg.angular_velocity.x = g_gyro[0]; g_msg.angular_velocity.y = g_gyro[1]; g_msg.angular_velocity.z = g_gyro[2];
    g_msg.linear_acceleration.x = g_acc[0]; g_msg.linear_acceleration.y = g_acc[1]; g_msg.linear_acceleration.z = g_acc[2];
    soft(rcl_publish(&g_pub, &g_msg, NULL));
}

static const char *status() {
    switch (g_state) {
        case ImuState::Absent: snprintf(g_status, sizeof(g_status), "absent (0x%02x)", XPI_IMU_ADDR); break;
        case ImuState::Calibrating: snprintf(g_status, sizeof(g_status), "calibrating gyro, keep still"); break;
        case ImuState::Running: snprintf(g_status, sizeof(g_status), "ok, %lu read errors", (unsigned long)g_errors); break;
    }
    return g_status;
}

const Module kImuModule = {"imu", 0, setup, create, destroy, poll, status};

}  // namespace xpi

#endif
