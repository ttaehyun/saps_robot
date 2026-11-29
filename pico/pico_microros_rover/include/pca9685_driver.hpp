#pragma once
#include <stdint.h>
#include <math.h>
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include "rover_config.hpp"

/**
 * PCA9685 I2C PWM Driver with Non-Blocking Power-Wait & Runtime Hot-Plug Recovery.
 *
 * - Allows Pico 2 W (USB powered) to boot and run micro-ROS before the 12V motor
 *   shield switch is turned on.
 * - Automatically detects when PCA9685 (0x60) powers on, initializes 60Hz PWM,
 *   and caches channel values to minimize I2C bus traffic.
 * - If 12V power is turned off during runtime, detects I2C NACK and safely
 *   re-initializes when power returns.
 */
class PCA9685Driver {
public:
    PCA9685Driver(i2c_inst_t* i2c_port, uint8_t addr = RoverConfig::PCA9685_ADDR)
        : i2c_(i2c_port), addr_(addr), is_online_(false), last_probe_ms_(0) {
        for (int i = 0; i < 4; ++i) {
            cached_pwm_[i] = 99999; // Force first write upon initialization
        }
    }

    void init_i2c_pins() {
        i2c_init(i2c_, RoverConfig::I2C_BAUDRATE_HZ);
        gpio_set_function(RoverConfig::I2C_SDA_PIN, GPIO_FUNC_I2C);
        gpio_set_function(RoverConfig::I2C_SCL_PIN, GPIO_FUNC_I2C);
        gpio_pull_up(RoverConfig::I2C_SDA_PIN);
        gpio_pull_up(RoverConfig::I2C_SCL_PIN);
    }

    bool is_online() const { return is_online_; }

    /**
     * Non-blocking check & auto-initialization.
     * Returns true if PCA9685 is powered and configured; false if still waiting for power.
     */
    bool ensure_connected(uint32_t now_ms) {
        if (is_online_) {
            return true;
        }
        if (now_ms - last_probe_ms_ < RoverConfig::PCA_RETRY_MS) {
            return false;
        }
        last_probe_ms_ = now_ms;

        if (!probe_device()) {
            return false;
        }
        return configure_60hz();
    }

    /**
     * Set motor speed [-4095 .. +4095] for motor index 0..3.
     * Skips I2C transaction if PWM value has not changed.
     * Automatically marks device offline if an I2C NACK/timeout occurs.
     */
    bool set_motor_pwm(int motor_idx, int32_t signed_pwm) {
        if (!is_online_ || motor_idx < 0 || motor_idx >= 4) {
            return false;
        }

        if (signed_pwm > 4095)  signed_pwm = 4095;
        if (signed_pwm < -4095) signed_pwm = -4095;

        // I2C traffic optimization: only transmit if value changed
        if (cached_pwm_[motor_idx] == signed_pwm) {
            return true;
        }

        uint8_t ch_a = RoverConfig::MOTOR_CH_A[motor_idx];
        uint8_t ch_b = RoverConfig::MOTOR_CH_B[motor_idx];
        uint16_t mag = static_cast<uint16_t>(signed_pwm >= 0 ? signed_pwm : -signed_pwm);

        bool ok = false;
        if (signed_pwm > 0) {
            ok = set_channel_pwm(ch_a, 0, mag) && set_channel_pwm(ch_b, 0, 0);
        } else if (signed_pwm < 0) {
            ok = set_channel_pwm(ch_a, 0, 0) && set_channel_pwm(ch_b, 0, mag);
        } else {
            ok = set_channel_pwm(ch_a, 0, 0) && set_channel_pwm(ch_b, 0, 0);
        }

        if (!ok) {
            // Motor shield lost power -> switch to offline waiting state
            mark_offline();
            return false;
        }

        cached_pwm_[motor_idx] = signed_pwm;
        return true;
    }

    void stop_all() {
        if (!is_online_) return;
        for (int i = 0; i < 4; ++i) {
            cached_pwm_[i] = 99999;
            set_motor_pwm(i, 0);
        }
    }

    void mark_offline() {
        is_online_ = false;
        for (int i = 0; i < 4; ++i) {
            cached_pwm_[i] = 99999;
        }
    }

private:
    i2c_inst_t* i2c_;
    uint8_t addr_;
    bool is_online_;
    uint32_t last_probe_ms_;
    int32_t cached_pwm_[4];

    bool probe_device() {
        uint8_t dummy = 0x00; // MODE1 register address
        int ret = i2c_write_timeout_us(i2c_, addr_, &dummy, 1, false, RoverConfig::I2C_TIMEOUT_US);
        return (ret == 1);
    }

    bool write_reg(uint8_t reg, uint8_t val) {
        uint8_t buf[2] = {reg, val};
        int ret = i2c_write_timeout_us(i2c_, addr_, buf, 2, false, RoverConfig::I2C_TIMEOUT_US);
        return (ret == 2);
    }

    bool configure_60hz() {
        // 1. Reset MODE1
        if (!write_reg(0x00, 0x00)) return false;
        // 2. Calculate prescale for 60Hz: floor(25MHz / (4096 * 60Hz) - 0.5) = 101 (0x65)
        uint8_t prescale = static_cast<uint8_t>(floorf(25000000.0f / (4096.0f * RoverConfig::PCA9685_PWM_FREQ) - 0.5f));
        // 3. Enter sleep mode to set prescale (MODE1 = 0x10)
        if (!write_reg(0x00, 0x10)) return false;
        if (!write_reg(0xFE, prescale)) return false;
        // 4. Wake up (MODE1 = 0x00), wait 5ms for oscillator, then enable Auto-Increment (0xA1)
        if (!write_reg(0x00, 0x00)) return false;
        sleep_ms(5);
        if (!write_reg(0x00, 0xA1)) return false;

        is_online_ = true;
        for (int i = 0; i < 4; ++i) {
            cached_pwm_[i] = 99999;
            set_motor_pwm(i, 0);
        }
        return true;
    }

    bool set_channel_pwm(uint8_t channel, uint16_t on_val, uint16_t off_val) {
        uint8_t reg = static_cast<uint8_t>(0x06 + 4 * channel);
        uint8_t buf[5] = {
            reg,
            static_cast<uint8_t>(on_val & 0xFF),
            static_cast<uint8_t>((on_val >> 8) & 0xFF),
            static_cast<uint8_t>(off_val & 0xFF),
            static_cast<uint8_t>((off_val >> 8) & 0xFF)
        };
        int ret = i2c_write_timeout_us(i2c_, addr_, buf, 5, false, RoverConfig::I2C_TIMEOUT_US);
        return (ret == 5);
    }
};
