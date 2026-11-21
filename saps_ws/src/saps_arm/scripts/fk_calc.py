#!/usr/bin/env python3
import rclpy
import math
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Point, PointStamped

# TF2 관련 라이브러리
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class FKTFCompare(Node):
    def __init__(self):
        super().__init__('fk_tf_compare_node')

        self.subscription = self.create_subscription(
            JointState, 
            '/joint_states', 
            self.callback, 
            10
        )
        # self.pick_sub = self.create_subscription(
        #     PointStamped,
        #     '/rover/stone_3d_point',
        #     self.vision_callback,
        #     10
        # )
        self.fk_publisher = self.create_publisher(Point, '/fk_position', 10)
        
        # TF2 버퍼와 리스너 초기화
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pick_x = None
        self.pick_y = None
        
        self.create_timer(0.1, self.position_callback)
        self.position = None

    # def vision_callback(self, msg):
    #     self.pick_x = -msg.x
    #     self.pick_y = msg.y + 0.12  # y_offset

    def position_callback(self):
        msg = Point()
        if self.position is not None:
            msg.x = self.position[0]
            msg.y = self.position[1]
            msg.z = self.position[2]
        self.fk_publisher.publish(msg)

    def callback(self, msg):
        # 1. 조인트 인덱스 찾기
        try:
            # 기존 q0 ~ q4 인덱싱 유지
            idx_q0 = msg.name.index('joint0')
            idx_q1 = msg.name.index('joint1')
            idx_q2 = msg.name.index('joint2')
            idx_q3 = msg.name.index('joint3')
            idx_q4 = msg.name.index('joint4')
        except ValueError:
            return

        q0 = msg.position[idx_q0]
        q1 = msg.position[idx_q1]
        q2 = msg.position[idx_q2]
        q3 = msg.position[idx_q3]
        q4 = msg.position[idx_q4]

        # 2. 직접 구한 DH 파라미터 기반의 FK 연산 실행
        self.position = self.fk_calculation(q0, q1, q2, q3, q4)

        # 3. ROS가 계산한 실제 좌표 (TF2) 가져오기
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link', 
                'gripper_frame', 
                rclpy.time.Time()
            )
            
            tf_x = t.transform.translation.x
            tf_y = t.transform.translation.y
            tf_z = t.transform.translation.z

            # 4. 결과 나란히 출력하여 비교
            pick_str_x = f"{self.pick_x:.5f}" if self.pick_x is not None else "None"
            pick_str_y = f"{self.pick_y:.5f}" if self.pick_y is not None else "None"

            self.get_logger().info(
                f"조인트 (rad): q0:{q0:.2f}, q1:{q1:.2f}, q2:{q2:.2f}, q3:{q3:.2f}, q4:{q4:.2f}\n"
                f"[Math FK] X: {self.position[0]: .5f}, Y: {self.position[1]: .5f}, Z: {self.position[2]: .5f}\n"
                f"[TF2 ] X: {tf_x: .5f}, Y: {tf_y: .5f}, Z: {tf_z: .5f}\n"
                f"[Pick] X: {pick_str_x}, Y: {pick_str_y}\n"
                f"------------------------------------------------"
            )

        except TransformException as ex:
            self.get_logger().debug(f'TF를 아직 받아오지 못했습니다: {ex}')

    def get_dh_matrix(self, theta, d, a, alpha):
        """
        표준 DH 파라미터를 받아 단일 관절의 4x4 변환 행렬을 생성합니다.
        """
        ct, st = math.cos(theta), math.sin(theta)
        ca, sa = math.cos(alpha), math.sin(alpha)
        
        return np.array([
            [ct, -st * ca,  st * sa, a * ct],
            [st,  ct * ca, -ct * sa, a * st],
            [0,   sa,       ca,      d],
            [0,   0,        0,       1]
        ])

    def fk_calculation(self, q0, q1, q2, q3, q4):
        """
        사용자가 작성한 DH 파라미터 테이블을 순차적으로 행렬곱하여 
        최종 엔드이펙터의 (x, y, z) 좌표를 반환합니다.
        """
        # 직접 작성하신 DH 테이블 데이터 그대로 매핑
        # i | theta       | d     | a      | alpha
        # 1 | q0/2          | 0.095 | 0      | pi/2
        # 2 | q1          | 0     | 0.244  | 0
        # 3 | -q2         | 0     | 0.1628 | 0
        # 4 | -q3         | 0     | 0.087  | pi/2
        
        # q1의 방향을 반대로 뒤집음
        corrected_q1 = -q1
        
        # 💡 중요: q1이 뒤집히면 하위 관절들의 상대 각도 매칭도 영향을 받으므로,
        # 사용자가 유도하신 DH 테이블 구조(-q2, -q3)에 맞게 결합 부호를 정렬합니다.
        # 만약 하위 관절들도 부호가 어긋난다면 여기서 추가 조정이 가능합니다.
        
        T1 = self.get_dh_matrix(q0/2,           0.095, 0,      math.pi / 2.0)
        T2 = self.get_dh_matrix(q1 + math.pi /2.0, 0,     0.244,  0)
        T3 = self.get_dh_matrix(-q2 - math.pi / 2.0,          0,     0.1628, 0.0)
        T4 = self.get_dh_matrix(-q3,          0.0,     0.087, -math.pi / 2.0)
        T5 = self.get_dh_matrix(0.0,          0.02,     0.0, 0.0)
        
        # Base 프레임부터 엔드이펙터까지 행렬 곱셈 수행
        T_base_to_end = T1 @ T2 @ T3 @ T4 @ T5
        
        x = T_base_to_end[0, 3]
        y = T_base_to_end[1, 3]
        z = T_base_to_end[2, 3]
        
        return (x, y, z)

def main(args=None):
    rclpy.init(args=args)
    node = FKTFCompare()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()