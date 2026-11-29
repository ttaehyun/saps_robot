#!/usr/bin/env python3
"""
VL53L8CX ROS 2 PointCloud2 Publisher Node (Multi-Target Dual-Depth Enabled)
Publishes /vl53l8cx/points (sensor_msgs/msg/PointCloud2)
Supports simultaneous front and back object detection per zone!
"""

import os
import sys
import math
import time
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import PointCloud2, PointField, Image
from std_msgs.msg import Header
from sensor_msgs_py import point_cloud2
from cv_bridge import CvBridge

# 드라이버 모듈 경로 추가
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from vl53l8cx_ft232h import VL53L8CX

class VL53L8CXNode(Node):
    def __init__(self):
        super().__init__('vl53l8cx_node')

        # 파라미터 선언 (스펙 기반: 10mm ~ 4000mm)
        self.declare_parameter('frame_id', 'tof_link')
        self.declare_parameter('frequency', 15)  # 15Hz
        self.declare_parameter('optical_frame', True) # True: Z전방, X우측, Y하방 / False: X전방, Y좌측, Z상방
        self.declare_parameter('min_distance_mm', 10)
        self.declare_parameter('max_distance_mm', 4000)

        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        self.frequency = self.get_parameter('frequency').get_parameter_value().integer_value
        self.optical_frame = self.get_parameter('optical_frame').get_parameter_value().bool_value
        self.min_dist = self.get_parameter('min_distance_mm').get_parameter_value().integer_value
        self.max_dist = self.get_parameter('max_distance_mm').get_parameter_value().integer_value

        self.publisher_ = self.create_publisher(PointCloud2, '/vl53l8cx/points', 10)
        self.pub_depth_image = self.create_publisher(Image, '/vl53l8cx/depth_image', 10)
        self.pub_depth_dual = self.create_publisher(Image, '/vl53l8cx/depth_dual_image', 10)
        self.bridge = CvBridge()

        # PointField 정의 (x, y, z, intensity, target_id)
        # target_id: 0.0 -> 첫 번째 물체(앞), 1.0 -> 두 번째 물체(뒤)
        self.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name='target_id', offset=16, datatype=PointField.FLOAT32, count=1),
        ]

        # 센서 FoV 기준 각도 분할 (가로/세로 45도, 8x8)
        self.angle_per_zone = math.radians(45.0 / 8.0)

        # 하드웨어 초기화
        self.get_logger().info("Connecting to VL53L8CX via FT232H...")
        self.sensor = VL53L8CX()

        if not self.sensor.is_alive():
            self.get_logger().error("VL53L8CX is not alive! Check wiring/power.")
            raise RuntimeError("VL53L8CX alive check failed")

        self.get_logger().info("✓ Sensor is alive. Uploading firmware & initializing (84KB)...")
        t0 = time.time()
        status = self.sensor.init()
        if status != 0:
            self.get_logger().error(f"Sensor init failed with status: {status}")
            raise RuntimeError(f"Sensor init failed: {status}")
        self.get_logger().info(f"✓ Sensor initialized successfully in {time.time()-t0:.2f}s!")

        self.nb_targets = self.sensor.get_nb_targets_per_zone()
        self.sensor.set_resolution_8x8()
        self.sensor.set_ranging_frequency_hz(self.frequency)
        # Closest target first (가장 가까운 타겟을 0번 타겟으로 자동 정렬)
        self.sensor.set_target_order_closest()
        self.sensor.start_ranging()

        self.get_logger().info(f"✓ Ranging started at {self.frequency}Hz!")
        self.get_logger().info(f"✓ Multi-Target Dual-Depth Activated: Max {64 * self.nb_targets} 3D Points per frame")
        self.get_logger().info("✓ Publishing PointCloud2 to /vl53l8cx/points (Frame: 'tof_link')")

        # 타이머 생성 (30Hz 고속 폴링)
        timer_period = 1.0 / (self.frequency * 2.0)
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.frame_count = 0
        self.last_log_time = time.time()

    def timer_callback(self):
        if not self.sensor.is_data_ready():
            return

        distances, statuses = self.sensor.get_ranging_data()
        if distances is None:
            return

        points = []
        multi_target_count = 0

        for row in range(8):
            for col in range(8):
                zone_idx = row * 8 + col
                zone_detected_targets = 0

                # 2개의 타겟 순회 (t=0: 앞 타겟, t=1: 뒤 타겟)
                for t in range(self.nb_targets):
                    arr_idx = zone_idx * self.nb_targets + t
                    d_mm = distances[arr_idx]
                    s = statuses[arr_idx]

                    # 유효한 거리 필터링 (미검출 0, 타겟없음 255 제외)
                    if s not in (0, 255) and (self.min_dist <= d_mm <= self.max_dist):
                        dist_m = d_mm / 1000.0

                        # 각도 계산 (중심 0도 기준)
                        theta_x = (col - 3.5) * self.angle_per_zone
                        theta_y = (3.5 - row) * self.angle_per_zone

                        if self.optical_frame:
                            # Optical Frame: Z 전방, X 우측, Y 하방
                            vx = math.tan(theta_x)
                            vy = -math.tan(theta_y)
                            vz = 1.0
                            norm = math.sqrt(vx*vx + vy*vy + vz*vz)
                            x = float(dist_m * (vx / norm))
                            y = float(dist_m * (vy / norm))
                            z = float(dist_m * (vz / norm))
                        else:
                            # Standard Robot Frame: X 전방, Y 좌측, Z 상방
                            vx = 1.0
                            vy = -math.tan(theta_x)
                            vz = math.tan(theta_y)
                            norm = math.sqrt(vx*vx + vy*vy + vz*vz)
                            x = float(dist_m * (vx / norm))
                            y = float(dist_m * (vy / norm))
                            z = float(dist_m * (vz / norm))

                        intensity = float(d_mm)
                        target_id = float(t) # 0.0: 앞 물체, 1.0: 뒤 물체
                        points.append([x, y, z, intensity, target_id])
                        zone_detected_targets += 1

                if zone_detected_targets >= 2:
                    multi_target_count += 1

        # PointCloud2 메시지 생성 및 퍼블리시
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.frame_id

        cloud_msg = point_cloud2.create_cloud(header, self.fields, points)
        self.publisher_.publish(cloud_msg)
        self.frame_count += 1

        # 2D 흑백 뎁스 이미지 퍼블리시
        self.publish_depth_images(distances, statuses, header)

        # 2초마다 상태 요약 출력
        now = time.time()
        if now - self.last_log_time >= 2.0:
            fps = self.frame_count / (now - self.last_log_time)
            max_pts = 64 * self.nb_targets
            self.get_logger().info(
                f"[Publishing] Frame #{self.frame_count} ({fps:.1f} Hz) - "
                f"Points: {len(points)}/{max_pts} (Zones with Front+Back Dual Targets: {multi_target_count})"
            )
            self.frame_count = 0
            self.last_log_time = now

    def _create_gray_depth_map(self, dist_8x8, status_8x8, max_range=2000):
        # 거리 d_mm를 0~255 흑백 명암으로 변환: 가까울수록 밝게 (255), max_range 이상 또는 미검출은 어둡게 (0)
        norm = np.clip((dist_8x8 - self.min_dist) / float(max_range - self.min_dist), 0.0, 1.0)
        gray = (255.0 * (1.0 - norm)).astype(np.uint8)

        # 미검출 또는 범위 밖 픽셀은 0 (검은색)
        mask = (status_8x8 == 0) | (status_8x8 == 255) | (dist_8x8 < self.min_dist) | (dist_8x8 > self.max_dist)
        gray[mask] = 0

        # 시각화를 위해 320x320 픽셀로 확대 (INTER_NEAREST: 픽셀 블록 유지)
        img_large = cv2.resize(gray, (320, 320), interpolation=cv2.INTER_NEAREST)

        # 8x8 그리드 구분선 그리기 (시인성 향상)
        for k in range(1, 8):
            pos = k * 40
            cv2.line(img_large, (pos, 0), (pos, 320), (50,), 1)
            cv2.line(img_large, (0, pos), (320, pos), (50,), 1)

        return img_large

    def publish_depth_images(self, distances, statuses, header):
        # Target 0 (앞 물체) 추출
        t0_dist = np.array([distances[i * self.nb_targets] for i in range(64)], dtype=np.float32).reshape((8, 8))
        t0_stat = np.array([statuses[i * self.nb_targets] for i in range(64)], dtype=np.uint8).reshape((8, 8))
        img_t0 = self._create_gray_depth_map(t0_dist, t0_stat)

        # 단일 흑백 뎁스 이미지 퍼블리시 (/vl53l8cx/depth_image)
        msg_t0 = self.bridge.cv2_to_imgmsg(img_t0, encoding="mono8")
        msg_t0.header = header
        self.pub_depth_image.publish(msg_t0)

        # 만약 멀티타겟 모드(nb_targets >= 2)라면 Dual 비교 이미지 생성
        if self.nb_targets >= 2:
            t1_dist = np.array([distances[i * self.nb_targets + 1] for i in range(64)], dtype=np.float32).reshape((8, 8))
            t1_stat = np.array([statuses[i * self.nb_targets + 1] for i in range(64)], dtype=np.uint8).reshape((8, 8))
            img_t1 = self._create_gray_depth_map(t1_dist, t1_stat)

            # 좌우로 결합 (640x320)
            dual_img = np.hstack([img_t0, img_t1])

            # 라벨 텍스트 추가
            cv2.putText(dual_img, "Target 0 (Front)", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,), 2)
            cv2.putText(dual_img, "Target 1 (Back)", (330, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255,), 2)
            cv2.line(dual_img, (320, 0), (320, 320), (200,), 2)

            msg_dual = self.bridge.cv2_to_imgmsg(dual_img, encoding="mono8")
            msg_dual.header = header
            self.pub_depth_dual.publish(msg_dual)

    def destroy_node(self):
        try:
            self.sensor.close()
        except Exception:
            pass
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VL53L8CXNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as e:
        import traceback
        traceback.print_exc()
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
