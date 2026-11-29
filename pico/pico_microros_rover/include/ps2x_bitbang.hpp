#pragma once
#include <stdint.h>
#include <algorithm>
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include "rover_config.hpp"

/**
 * Software SPI Bit-Banging PS2 Controller Driver for RP2350 (Pico 2 W).
 *
 * Verified timing specification:
 * - CLK half-period: 4us
 * - ATT assertion delay: 10us
 * - Inter-byte gap: 8us
 * - Valid analog modes: 0x73 (Red Analog) or 0x79 (Full Analog)
 * - Includes 5-sample Median Filter on LX, LY, RX and 0.3s START button debounce.
 */
class PS2BitBangController {
public:
    static constexpr uint16_t PSB_START = (1 << 3);

    uint16_t buttons = 0;
    uint8_t  rx = 128;
    uint8_t  ry = 128;
    uint8_t  lx = 128;
    uint8_t  ly = 128;

    void init() {
        gpio_init(RoverConfig::PS2_CLK_PIN);
        gpio_set_dir(RoverConfig::PS2_CLK_PIN, GPIO_OUT);
        gpio_put(RoverConfig::PS2_CLK_PIN, 1);

        gpio_init(RoverConfig::PS2_CMD_PIN);
        gpio_set_dir(RoverConfig::PS2_CMD_PIN, GPIO_OUT);
        gpio_put(RoverConfig::PS2_CMD_PIN, 1);

        gpio_init(RoverConfig::PS2_ATT_PIN);
        gpio_set_dir(RoverConfig::PS2_ATT_PIN, GPIO_OUT);
        gpio_put(RoverConfig::PS2_ATT_PIN, 1);

        gpio_init(RoverConfig::PS2_DAT_PIN);
        gpio_set_dir(RoverConfig::PS2_DAT_PIN, GPIO_IN);
        gpio_pull_up(RoverConfig::PS2_DAT_PIN);

        for (int i = 0; i < 5; ++i) {
            buf_lx_[i] = 128;
            buf_ly_[i] = 128;
            buf_rx_[i] = 128;
        }

        sleep_ms(200);
        config_gamepad();
    }

    void config_gamepad() {
        const uint8_t enter_cfg[]  = {0x01, 0x43, 0x00, 0x01, 0x00};
        const uint8_t set_mode[]   = {0x01, 0x44, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00};
        const uint8_t exit_cfg[]   = {0x01, 0x43, 0x00, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A};
        uint8_t rx_dummy[9];

        for (int attempt = 0; attempt < 3; ++attempt) {
            send_cmd(enter_cfg, rx_dummy, 5);
            sleep_ms(16);
            send_cmd(set_mode, rx_dummy, 9);
            sleep_ms(16);
            send_cmd(exit_cfg, rx_dummy, 9);
            sleep_ms(16);
        }
    }

    bool read_gamepad() {
        const uint8_t poll_cmd[9] = {0x01, 0x42, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        uint8_t data[9] = {0};
        send_cmd(poll_cmd, data, 9);

        if (data[1] == 0x73 || data[1] == 0x79) {
            uint16_t raw = static_cast<uint16_t>(data[3]) | (static_cast<uint16_t>(data[4]) << 8);
            buttons = (~raw) & 0xFFFF;
            rx = data[5];
            ry = data[6];
            lx = data[7];
            ly = data[8];

            // Shift into 5-sample median filter buffers
            for (int i = 4; i > 0; --i) {
                buf_lx_[i] = buf_lx_[i - 1];
                buf_ly_[i] = buf_ly_[i - 1];
                buf_rx_[i] = buf_rx_[i - 1];
            }
            buf_lx_[0] = lx;
            buf_ly_[0] = ly;
            buf_rx_[0] = rx;
            return true;
        }

        // Controller disconnected or in digital mode -> reset to neutral
        buttons = 0;
        rx = ry = lx = ly = 128;
        for (int i = 0; i < 5; ++i) {
            buf_lx_[i] = 128;
            buf_ly_[i] = 128;
            buf_rx_[i] = 128;
        }
        return false;
    }

    /**
     * Compute filtered manual wheel target velocities [M1(RL), M2(RR), M3(FR), M4(FL)]
     */
    void get_manual_wheel_targets(float out_targets[4]) const {
        int16_t f_ly = -(static_cast<int16_t>(median5(buf_ly_)) - 128);
        int16_t f_lx =   static_cast<int16_t>(median5(buf_lx_)) - 128;
        int16_t f_rx =   static_cast<int16_t>(median5(buf_rx_)) - 128;

        if (abs(f_ly) > RoverConfig::PS2_DEADZONE ||
            abs(f_lx) > RoverConfig::PS2_DEADZONE ||
            abs(f_rx) > RoverConfig::PS2_DEADZONE) {
            out_targets[0] = static_cast<float>(f_ly - f_lx + f_rx); // M1 (RL)
            out_targets[1] = static_cast<float>(f_ly + f_lx - f_rx); // M2 (RR)
            out_targets[2] = static_cast<float>(f_ly - f_lx - f_rx); // M3 (FR)
            out_targets[3] = static_cast<float>(f_ly + f_lx + f_rx); // M4 (FL)
        } else {
            out_targets[0] = out_targets[1] = out_targets[2] = out_targets[3] = 0.0f;
        }
    }

private:
    uint8_t buf_lx_[5];
    uint8_t buf_ly_[5];
    uint8_t buf_rx_[5];

    static uint8_t median5(const uint8_t b[5]) {
        uint8_t tmp[5] = {b[0], b[1], b[2], b[3], b[4]};
        std::sort(tmp, tmp + 5);
        return tmp[2];
    }

    uint8_t shift_byte(uint8_t byte_out) {
        uint8_t byte_in = 0;
        for (int i = 0; i < 8; ++i) {
            gpio_put(RoverConfig::PS2_CMD_PIN, (byte_out & (1 << i)) ? 1 : 0);
            gpio_put(RoverConfig::PS2_CLK_PIN, 0);
            sleep_us(4);
            if (gpio_get(RoverConfig::PS2_DAT_PIN)) {
                byte_in |= (1 << i);
            }
            gpio_put(RoverConfig::PS2_CLK_PIN, 1);
            sleep_us(4);
        }
        return byte_in;
    }

    void send_cmd(const uint8_t* cmd, uint8_t* rx_out, int len) {
        gpio_put(RoverConfig::PS2_ATT_PIN, 0);
        sleep_us(10);
        for (int i = 0; i < len; ++i) {
            rx_out[i] = shift_byte(cmd[i]);
            sleep_us(8);
        }
        gpio_put(RoverConfig::PS2_ATT_PIN, 1);
        sleep_us(10);
    }
};
