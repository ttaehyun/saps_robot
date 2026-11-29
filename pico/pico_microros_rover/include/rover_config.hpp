#pragma once
#include <stdint.h>

namespace RoverConfig {

// ============================================================================
// 1. I2C0 & PCA9685 Motor Driver Configuration & ROS 2 Settings
// ============================================================================
constexpr size_t   ROS_DOMAIN_ID      = 7;       // ROS 2 Domain ID matching Jetson host
constexpr uint8_t  I2C_SDA_PIN        = 4;       // GP4 (Pin 6)
constexpr uint8_t  I2C_SCL_PIN        = 5;       // GP5 (Pin 7)
constexpr uint32_t I2C_BAUDRATE_HZ    = 400000;  // 400kHz Fast Mode
constexpr uint8_t  PCA9685_ADDR       = 0x60;    // Shield v5.6 PCA9685 address
constexpr float    PCA9685_PWM_FREQ   = 60.0f;   // Verified 60Hz PWM frequency
constexpr uint32_t I2C_TIMEOUT_US     = 2500;    // 2.5ms non-blocking I2C timeout
constexpr uint32_t PCA_RETRY_MS       = 500;     // Retry PCA9685 probe every 500ms when powered off

// PCA9685 Channel Mapping: M1(RL), M2(RR), M3(FR), M4(FL)
constexpr uint8_t MOTOR_CH_A[4]       = {8, 10, 14, 12};
constexpr uint8_t MOTOR_CH_B[4]       = {9, 11, 15, 13};
constexpr int8_t  MOTOR_FLIP[4]       = {1,  1,  1,  1};

// ============================================================================
// 2. Quadrature Encoder Pin Mapping (GM37-520, 12V 333RPM, 1:30, 12PPR)
//    A-phase rising+falling edges = 720 ticks/rev
// ============================================================================
constexpr uint8_t ENC_A_PINS[4]       = {6,  8, 10, 12}; // M1(RL), M2(RR), M3(FR), M4(FL)
constexpr uint8_t ENC_B_PINS[4]       = {7,  9, 11, 13};
// Direction polarity when A == B:
// M1(RL): (A==B) ? -- : ++  -> -1
// M2(RR): (A==B) ? ++ : --  -> +1
// M3(FR): (A==B) ? -- : ++  -> -1
// M4(FL): (A==B) ? ++ : --  -> +1
constexpr int8_t  ENC_A_EQ_B_STEP[4]  = {-1, +1, -1, +1};

// ============================================================================
// 3. PS2 Wireless Controller Bit-Bang SPI Pins (3.3V, 1kOhm pull-up on DAT)
// ============================================================================
constexpr uint8_t PS2_ATT_PIN         = 16; // GP16 (Pin 21, CS)
constexpr uint8_t PS2_CMD_PIN         = 17; // GP17 (Pin 22, MOSI)
constexpr uint8_t PS2_DAT_PIN         = 18; // GP18 (Pin 24, MISO)
constexpr uint8_t PS2_CLK_PIN         = 19; // GP19 (Pin 25, SCK)
constexpr int16_t PS2_DEADZONE        = 15;
constexpr uint32_t PS2_START_HOLD_MS  = 300; // 0.3s hold toggles Manual <-> Auto

// ============================================================================
// 4. Mecanum Rover Kinematics Constants (Measured from Fusion 360 STL files)
//    - Wheel diameter = 80.0mm -> WHEEL_RADIUS_M = 0.040m
//    - Wheelbase (2*lx) = 240.0mm -> HALF_WHEELBASE_LX_M = 0.120m
//    - Track width (2*ly) = 211.0mm -> HALF_TRACK_LY_M = 0.1055m
// ============================================================================
constexpr float WHEEL_RADIUS_M        = 0.040f;  // Wheel radius R (m)
constexpr float HALF_WHEELBASE_LX_M   = 0.120f;  // Half wheelbase lx (m)
constexpr float HALF_TRACK_LY_M       = 0.1055f; // Half track width ly (m)
constexpr float TICKS_PER_REV         = 720.0f;  // A-phase both edges: 12 PPR * 30 * 2 = 720

// ============================================================================
// 5. Feed-Forward + PI Velocity Control Parameters
//    Verified 50ms(20Hz) gains: Kf=10.0, Kp=8.0, Ki=1.0 (target in ticks/50ms).
//    At 20ms(50Hz) control period, we express target_vel & current_vel in
//    "equivalent ticks per 50ms window" (delta_ticks * (50.0f / 20.0f)) so the
//    verified gains Kf=10.0, Kp=8.0, Ki=1.0, and clamp [-400, 400] remain 100% identical!
// ============================================================================
constexpr uint32_t CONTROL_PERIOD_MS  = 20;      // 50Hz control & publish loop
constexpr float    VEL_WINDOW_SCALE   = 50.0f / static_cast<float>(CONTROL_PERIOD_MS); // 2.5f
constexpr float    PI_KF              = 10.0f;
constexpr float    PI_KP              = 8.0f;
constexpr float    PI_KI              = 1.0f * (static_cast<float>(CONTROL_PERIOD_MS) / 50.0f);
constexpr float    INTEGRAL_LIMIT     = 400.0f;
constexpr float    PWM_MAX_LIMIT      = 4095.0f;
constexpr uint32_t CMD_VEL_TIMEOUT_MS = 1000;    // 1000ms auto-stop failsafe (smooth execution without stutter)

} // namespace RoverConfig
