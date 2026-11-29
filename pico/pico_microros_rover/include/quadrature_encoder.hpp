#pragma once
#include <stdint.h>
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include "rover_config.hpp"

/**
 * 4-Channel Quadrature Encoder Counter (M1: GP6/7, M2: GP8/9, M3: GP10/11, M4: GP12/13).
 * Uses hardware GPIO rising+falling edge interrupts on A-phase (720 ticks/rev).
 */
class QuadratureEncoders {
public:
    static volatile int32_t positions[4];

    static void init() {
        for (int i = 0; i < 4; ++i) {
            positions[i] = 0;
            gpio_init(RoverConfig::ENC_A_PINS[i]);
            gpio_set_dir(RoverConfig::ENC_A_PINS[i], GPIO_IN);
            gpio_pull_up(RoverConfig::ENC_A_PINS[i]);

            gpio_init(RoverConfig::ENC_B_PINS[i]);
            gpio_set_dir(RoverConfig::ENC_B_PINS[i], GPIO_IN);
            gpio_pull_up(RoverConfig::ENC_B_PINS[i]);
        }

        // Register shared GPIO IRQ callback on core 0
        gpio_set_irq_enabled_with_callback(
            RoverConfig::ENC_A_PINS[0],
            GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
            true,
            &gpio_irq_handler
        );
        for (int i = 1; i < 4; ++i) {
            gpio_set_irq_enabled(
                RoverConfig::ENC_A_PINS[i],
                GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
                true
            );
        }
    }

    static void get_snapshot(int32_t out_ticks[4]) {
        for (int i = 0; i < 4; ++i) {
            out_ticks[i] = positions[i];
        }
    }

private:
    static void gpio_irq_handler(uint gpio, uint32_t events) {
        (void)events;
        for (int i = 0; i < 4; ++i) {
            if (gpio == RoverConfig::ENC_A_PINS[i]) {
                bool a_val = gpio_get(RoverConfig::ENC_A_PINS[i]);
                bool b_val = gpio_get(RoverConfig::ENC_B_PINS[i]);
                int8_t step = (a_val == b_val)
                                ? RoverConfig::ENC_A_EQ_B_STEP[i]
                                : -RoverConfig::ENC_A_EQ_B_STEP[i];
                positions[i] += step;
                break;
            }
        }
    }
};

volatile int32_t QuadratureEncoders::positions[4] = {0, 0, 0, 0};
