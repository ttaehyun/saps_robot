/**
 * [1단계 검증] Pico 2 W (RP2350) <-> Jetson Orin Nano micro-ROS 연결 확인 최소 예제
 *
 * 기능:
 * - USB CDC Serial (/dev/ttyACM0) 커스텀 트랜스포트로 micro_ros_agent 핑(Ping) 체크
 * - 연결 성공 시 Pico 2 W 내장 LED(CYW43_WL_GPIO_LED_PIN) 점등 및 10Hz로 /pico/ping_count 발행
 */

#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32.h>
#include <rmw_microros/rmw_microros.h>

extern "C" {
bool pico_serial_transport_open(struct uxrCustomTransport * transport);
bool pico_serial_transport_close(struct uxrCustomTransport * transport);
size_t pico_serial_transport_write(struct uxrCustomTransport * transport, const uint8_t *buf, size_t len, uint8_t *errcode);
size_t pico_serial_transport_read(struct uxrCustomTransport * transport, uint8_t *buf, size_t len, int timeout, uint8_t *errcode);
}

rcl_publisher_t ping_pub;
std_msgs__msg__Int32 ping_msg;

void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
    (void)last_call_time;
    if (timer != NULL) {
        rcl_publish(&ping_pub, &ping_msg, NULL);
        ping_msg.data++;
    }
}

int main() {
    rmw_uros_set_custom_transport(
        true,
        NULL,
        pico_serial_transport_open,
        pico_serial_transport_close,
        pico_serial_transport_write,
        pico_serial_transport_read
    );

    if (cyw43_arch_init() != 0) {
        return -1;
    }

    // micro_ros_agent 연결 대기 (2초마다 LED 토글)
    bool led_state = false;
    while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) {
        led_state = !led_state;
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, led_state);
        sleep_ms(500);
    }

    // 에이전트 연결 완료 시 내장 LED 상시 ON
    cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);

    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    rclc_support_init(&support, 0, NULL, &allocator);

    rcl_node_t node;
    rclc_node_init_default(&node, "pico2w_stage1_ping_node", "", &support);

    rclc_publisher_init_default(
        &ping_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
        "/pico/ping_count"
    );

    rcl_timer_t timer;
    rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(100), timer_callback);

    rclc_executor_t executor;
    rclc_executor_init(&executor, &support.context, 1, &allocator);
    rclc_executor_add_timer(&executor, &timer);

    ping_msg.data = 0;
    while (true) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(50));
        sleep_ms(10);
    }
    return 0;
}
