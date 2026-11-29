/**
 * [2단계 통합] Pico 2 W (RP2350) Dual-Core micro-ROS Mecanum Rover Firmware
 *
 * Core 1:
 *   - PS2 무선 조종기 C++ 비트뱅잉 SPI 폴링 (15ms 주기)
 *   - 5샘플 Median Filter 및 데드존(15) 적용
 *   - START 버튼 0.3초 이상 홀드 시 Manual <-> Auto 모드 전환
 *
 * Core 0:
 *   - PCA9685 (0x60, 60Hz) 비차단 전원 대기 및 Hot-Plug 자동 초기화
 *   - 4채널 엔코더 카운팅 (GP6~GP13)
 *   - 50Hz(20ms) Feed-Forward + PI 모터 속도 제어 및 500ms /cmd_vel Failsafe
 *   - micro-ROS 에이전트 재연결 상태 머신 (WAITING_AGENT <-> AGENT_CONNECTED <-> AGENT_DISCONNECTED)
 *   - Subscribe: /cmd_vel (geometry_msgs/msg/Twist)
 *   - Publish:   /wheel_ticks (std_msgs/msg/Int32MultiArray, [M1, M2, M3, M4])
 *   - Publish:   /rover/is_auto (std_msgs/msg/Bool)
 *   - 하드웨어 워치독 타이머 적용
 */

#include <stdio.h>
#include <math.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/mutex.h"
#include "pico/cyw43_arch.h"
#include "hardware/watchdog.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/vector3.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/bool.h>

#include "rover_config.hpp"
#include "pca9685_driver.hpp"
#include "ps2x_bitbang.hpp"
#include "quadrature_encoder.hpp"

extern "C" {
bool pico_serial_transport_open(struct uxrCustomTransport * transport);
bool pico_serial_transport_close(struct uxrCustomTransport * transport);
size_t pico_serial_transport_write(struct uxrCustomTransport * transport, const uint8_t *buf, size_t len, uint8_t *errcode);
size_t pico_serial_transport_read(struct uxrCustomTransport * transport, uint8_t *buf, size_t len, int timeout, uint8_t *errcode);
}

// ============================================================================
// Shared Dual-Core State & Dynamic PID Gains
// ============================================================================
static mutex_t g_state_mutex;
static volatile bool g_is_auto_mode = false;
static float g_manual_targets[4]    = {0.0f, 0.0f, 0.0f, 0.0f};
static float g_auto_targets[4]      = {0.0f, 0.0f, 0.0f, 0.0f};
static volatile uint32_t g_last_cmd_vel_ms = 0;

static float g_kp = RoverConfig::PI_KP;
static float g_ki = RoverConfig::PI_KI;
static float g_kf = RoverConfig::PI_KF;

// ============================================================================
// Core 1 Entry: PS2 Controller Polling & Mode Switching
// ============================================================================
void core1_ps2_entry() {
    PS2BitBangController ps2;
    ps2.init();

    uint32_t start_press_begin_ms = 0;
    bool start_latched = false;

    while (true) {
        bool ok = ps2.read_gamepad();
        uint32_t now_ms = to_ms_since_boot(get_absolute_time());

        if (ok && (ps2.buttons & PS2BitBangController::PSB_START)) {
            if (start_press_begin_ms == 0) {
                start_press_begin_ms = now_ms;
            } else if (!start_latched && (now_ms - start_press_begin_ms >= RoverConfig::PS2_START_HOLD_MS)) {
                mutex_enter_blocking(&g_state_mutex);
                g_is_auto_mode = !g_is_auto_mode;
                for (int i = 0; i < 4; ++i) {
                    g_manual_targets[i] = 0.0f;
                    g_auto_targets[i]   = 0.0f;
                }
                mutex_exit(&g_state_mutex);
                start_latched = true;
            }
        } else {
            start_press_begin_ms = 0;
            start_latched = false;
        }

        float manual_vel[4];
        ps2.get_manual_wheel_targets(manual_vel);

        mutex_enter_blocking(&g_state_mutex);
        for (int i = 0; i < 4; ++i) {
            g_manual_targets[i] = manual_vel[i];
        }
        mutex_exit(&g_state_mutex);

        sleep_ms(15);
    }
}

// ============================================================================
// micro-ROS Entities & Agent State Machine (Core 0)
// ============================================================================
enum class AgentState {
    WAITING_AGENT,
    AGENT_AVAILABLE,
    AGENT_CONNECTED,
    AGENT_DISCONNECTED
};

static rcl_allocator_t g_allocator;
static rclc_support_t g_support;
static rcl_node_t g_node;
static rcl_subscription_t g_cmd_vel_sub;
static rcl_subscription_t g_pid_gains_sub;
static rcl_publisher_t g_ticks_pub;
static rcl_publisher_t g_mode_pub;
static rclc_executor_t g_executor;

static geometry_msgs__msg__Twist g_cmd_vel_msg;
static geometry_msgs__msg__Vector3 g_pid_gains_msg;
static std_msgs__msg__Int32MultiArray g_ticks_msg;
static int32_t g_ticks_buffer[4] = {0, 0, 0, 0};
static std_msgs__msg__Bool g_mode_msg;

void cmd_vel_callback(const void *msgin) {
    const auto *msg = static_cast<const geometry_msgs__msg__Twist *>(msgin);

    const float vx = static_cast<float>(msg->linear.x);
    const float vy = static_cast<float>(msg->linear.y);
    const float wz = static_cast<float>(msg->angular.z);
    const float L  = RoverConfig::HALF_WHEELBASE_LX_M + RoverConfig::HALF_TRACK_LY_M;

    // Linear wheel velocities (m/s) for M1(RL), M2(RR), M3(FR), M4(FL)
    const float v_rl = vx + vy - L * wz;
    const float v_rr = vx - vy + L * wz;
    const float v_fr = vx + vy + L * wz;
    const float v_fl = vx - vy - L * wz;

    // Convert m/s -> target ticks per 50ms reference window
    const float circumference = 2.0f * static_cast<float>(M_PI) * RoverConfig::WHEEL_RADIUS_M;
    const float mps_to_ticks_50ms = (RoverConfig::TICKS_PER_REV / circumference) * 0.05f;

    mutex_enter_blocking(&g_state_mutex);
    g_auto_targets[0] = v_rl * mps_to_ticks_50ms;
    g_auto_targets[1] = v_rr * mps_to_ticks_50ms;
    g_auto_targets[2] = v_fr * mps_to_ticks_50ms;
    g_auto_targets[3] = v_fl * mps_to_ticks_50ms;
    g_last_cmd_vel_ms = to_ms_since_boot(get_absolute_time());
    mutex_exit(&g_state_mutex);
}

void pid_gains_callback(const void *msgin) {
    const auto *msg = static_cast<const geometry_msgs__msg__Vector3 *>(msgin);
    if (msg->x >= 0.0f && msg->y >= 0.0f && msg->z >= 0.0f) {
        mutex_enter_blocking(&g_state_mutex);
        g_kp = static_cast<float>(msg->x);
        // Note: msg->y is Ki in 50ms domain, scaled to 20ms control period
        g_ki = static_cast<float>(msg->y) * (static_cast<float>(RoverConfig::CONTROL_PERIOD_MS) / 50.0f);
        g_kf = static_cast<float>(msg->z);
        mutex_exit(&g_state_mutex);
    }
}

bool create_microros_entities() {
    g_allocator = rcl_get_default_allocator();

    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    if (rcl_init_options_init(&init_options, g_allocator) != RCL_RET_OK) return false;
    if (rcl_init_options_set_domain_id(&init_options, RoverConfig::ROS_DOMAIN_ID) != RCL_RET_OK) {
        (void)rcl_init_options_fini(&init_options);
        return false;
    }

    if (rclc_support_init_with_options(&g_support, 0, NULL, &init_options, &g_allocator) != RCL_RET_OK) {
        (void)rcl_init_options_fini(&init_options);
        return false;
    }
    (void)rcl_init_options_fini(&init_options);

    if (rclc_node_init_default(&g_node, "pico_mecanum_rover_node", "", &g_support) != RCL_RET_OK) return false;

    if (rclc_subscription_init_default(
            &g_cmd_vel_sub,
            &g_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
            "/cmd_vel") != RCL_RET_OK) return false;

    if (rclc_subscription_init_default(
            &g_pid_gains_sub,
            &g_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
            "/rover/set_pid_gains") != RCL_RET_OK) return false;

    if (rclc_publisher_init_default(
            &g_ticks_pub,
            &g_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
            "/wheel_ticks") != RCL_RET_OK) return false;

    if (rclc_publisher_init_default(
            &g_mode_pub,
            &g_node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
            "/rover/is_auto") != RCL_RET_OK) return false;

    // 2 subscription handles: /cmd_vel and /rover/set_pid_gains
    if (rclc_executor_init(&g_executor, &g_support.context, 2, &g_allocator) != RCL_RET_OK) return false;
    if (rclc_executor_add_subscription(&g_executor, &g_cmd_vel_sub, &g_cmd_vel_msg, &cmd_vel_callback, ON_NEW_DATA) != RCL_RET_OK) return false;
    if (rclc_executor_add_subscription(&g_executor, &g_pid_gains_sub, &g_pid_gains_msg, &pid_gains_callback, ON_NEW_DATA) != RCL_RET_OK) return false;

    g_ticks_msg.data.data = g_ticks_buffer;
    g_ticks_msg.data.size = 4;
    g_ticks_msg.data.capacity = 4;
    return true;
}

void destroy_microros_entities() {
    rmw_context_t *rmw_context = rcl_context_get_rmw_context(&g_support.context);
    (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

    (void)rcl_subscription_fini(&g_cmd_vel_sub, &g_node);
    (void)rcl_subscription_fini(&g_pid_gains_sub, &g_node);
    (void)rcl_publisher_fini(&g_ticks_pub, &g_node);
    (void)rcl_publisher_fini(&g_mode_pub, &g_node);
    (void)rclc_executor_fini(&g_executor);
    (void)rcl_node_fini(&g_node);
    (void)rclc_support_fini(&g_support);
}

// ============================================================================
// Main (Core 0)
// ============================================================================
int main() {
    rmw_uros_set_custom_transport(
        true,
        NULL,
        pico_serial_transport_open,
        pico_serial_transport_close,
        pico_serial_transport_write,
        pico_serial_transport_read
    );

    mutex_init(&g_state_mutex);

    bool cyw43_ok = (cyw43_arch_init() == 0);
    PCA9685Driver pca(i2c0);
    pca.init_i2c_pins();
    QuadratureEncoders::init();

    // Launch PS2 polling on Core 1
    multicore_launch_core1(core1_ps2_entry);

    // Enable hardware watchdog (2000ms timeout)
    watchdog_enable(2000, true);

    AgentState agent_state = AgentState::WAITING_AGENT;
    uint32_t last_control_ms = to_ms_since_boot(get_absolute_time());
    uint32_t last_ping_ms    = last_control_ms;

    int32_t prev_positions[4] = {0, 0, 0, 0};
    float integral[4]         = {0.0f, 0.0f, 0.0f, 0.0f};

    while (true) {
        watchdog_update();
        uint32_t now_ms = to_ms_since_boot(get_absolute_time());

        // 1. PCA9685 Non-blocking Power-Wait & Hot-Plug Auto-Init
        bool pca_ready = pca.ensure_connected(now_ms);
        if (!pca_ready) {
            // Reset integral terms while motor driver power is off to prevent wind-up
            for (int i = 0; i < 4; ++i) {
                integral[i] = 0.0f;
            }
        }

        // 2. micro-ROS Reconnection State Machine
        switch (agent_state) {
            case AgentState::WAITING_AGENT:
                if (now_ms - last_ping_ms >= 500) {
                    last_ping_ms = now_ms;
                    if (rmw_uros_ping_agent(50, 1) == RMW_RET_OK) {
                        agent_state = AgentState::AGENT_AVAILABLE;
                    }
                }
                break;

            case AgentState::AGENT_AVAILABLE:
                if (create_microros_entities()) {
                    agent_state = AgentState::AGENT_CONNECTED;
                    last_ping_ms = now_ms;
                } else {
                    destroy_microros_entities();
                    agent_state = AgentState::WAITING_AGENT;
                }
                break;

            case AgentState::AGENT_CONNECTED:
                // Non-blocking message polling (timeout=0) to eliminate packet drop & jitter
                rclc_executor_spin_some(&g_executor, RCL_MS_TO_NS(0));
                break;

            case AgentState::AGENT_DISCONNECTED:
                destroy_microros_entities();
                agent_state = AgentState::WAITING_AGENT;
                break;
        }

        // 3. 50Hz (20ms) Velocity Control & Odometry Tick Publishing Loop
        if (now_ms - last_control_ms >= RoverConfig::CONTROL_PERIOD_MS) {
            last_control_ms = now_ms;

            bool is_auto = false;
            float targets[4] = {0.0f, 0.0f, 0.0f, 0.0f};
            float kp, ki, kf;

            mutex_enter_blocking(&g_state_mutex);
            is_auto = g_is_auto_mode;
            kp = g_kp;
            ki = g_ki;
            kf = g_kf;

            if (is_auto) {
                if (now_ms - g_last_cmd_vel_ms <= RoverConfig::CMD_VEL_TIMEOUT_MS &&
                    agent_state == AgentState::AGENT_CONNECTED) {
                    for (int i = 0; i < 4; ++i) targets[i] = g_auto_targets[i];
                } else {
                    for (int i = 0; i < 4; ++i) targets[i] = 0.0f; // 1000ms Failsafe
                }
            } else {
                for (int i = 0; i < 4; ++i) targets[i] = g_manual_targets[i];
            }
            mutex_exit(&g_state_mutex);

            // Update onboard LED (Manual = OFF, Auto = ON)
            if (cyw43_ok) {
                cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, is_auto ? 1 : 0);
            }

            // Snapshot encoder ticks & compute Feed-Forward + PI output
            int32_t curr_positions[4];
            QuadratureEncoders::get_snapshot(curr_positions);

            for (int i = 0; i < 4; ++i) {
                int32_t delta_ticks = curr_positions[i] - prev_positions[i];
                prev_positions[i] = curr_positions[i];

                // Scale 20ms delta to 50ms reference window to match verified gains
                float current_vel = static_cast<float>(delta_ticks) * RoverConfig::VEL_WINDOW_SCALE;
                float error = targets[i] - current_vel;

                if (fabsf(targets[i]) < 0.01f) {
                    integral[i] *= 0.5f;
                    if (fabsf(current_vel) <= 2.0f) {
                        integral[i] = 0.0f;
                    }
                } else {
                    integral[i] += error;
                    if (integral[i] > RoverConfig::INTEGRAL_LIMIT)  integral[i] = RoverConfig::INTEGRAL_LIMIT;
                    if (integral[i] < -RoverConfig::INTEGRAL_LIMIT) integral[i] = -RoverConfig::INTEGRAL_LIMIT;
                }

                // Dynamic PID Gain computation
                float pwm_val = (targets[i] * kf) +
                                (error * kp) +
                                (integral[i] * ki);

                int32_t out_pwm = 0;
                if (fabsf(targets[i]) < 0.01f && fabsf(current_vel) <= 2.0f) {
                    out_pwm = 0;
                } else {
                    if (pwm_val > RoverConfig::PWM_MAX_LIMIT)  pwm_val = RoverConfig::PWM_MAX_LIMIT;
                    if (pwm_val < -RoverConfig::PWM_MAX_LIMIT) pwm_val = -RoverConfig::PWM_MAX_LIMIT;
                    out_pwm = static_cast<int32_t>(pwm_val) * RoverConfig::MOTOR_FLIP[i];
                }

                if (pca_ready) {
                    pca.set_motor_pwm(i, out_pwm);
                }
            }

            // Publish /wheel_ticks and /rover/is_auto if connected to micro_ros_agent
            if (agent_state == AgentState::AGENT_CONNECTED) {
                for (int i = 0; i < 4; ++i) {
                    g_ticks_buffer[i] = curr_positions[i];
                }
                rcl_ret_t ret1 = rcl_publish(&g_ticks_pub, &g_ticks_msg, NULL);

                g_mode_msg.data = is_auto;
                rcl_ret_t ret2 = rcl_publish(&g_mode_pub, &g_mode_msg, NULL);

                // Disconnection detection without blocking pings
                static int consecutive_pub_errors = 0;
                if (ret1 != RCL_RET_OK || ret2 != RCL_RET_OK) {
                    consecutive_pub_errors++;
                    if (consecutive_pub_errors >= 10) { // 10 consecutive failures (200ms) = agent disconnected
                        agent_state = AgentState::AGENT_DISCONNECTED;
                        consecutive_pub_errors = 0;
                    }
                } else {
                    consecutive_pub_errors = 0;
                }
            }
        }

        sleep_ms(1);
    }
    return 0;
}
