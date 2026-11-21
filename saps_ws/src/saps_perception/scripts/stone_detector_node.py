#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from saps_interfaces.action import RoverCommand
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped, Twist, Vector3
from cv_bridge import CvBridge
import cv2
import numpy as np
from ultralytics import YOLO
import math
from nav_msgs.msg import Odometry

class StoneDetectorNode(Node):
    def __init__(self):
        super().__init__('stone_detector_node')
        self.bridge = CvBridge()
        
        # YOLO 모델 로드 (학습된 가중치 파일 경로로 변경하세요. ex: 'best.pt')
        # 추후 Jetson에서 변환한 'best.engine'을 넣으면 속도가 비약적으로 상승합니다.
        #self.yolo_model = YOLO('saps_ws/src/saps_perception/model/best.pt')
        self.yolo_model = YOLO('/home/a/saps_robot/saps_ws/src/saps_perception/model/best.engine', task='detect')
        
        self.callback_group = ReentrantCallbackGroup()
        self._action_server = ActionServer(
            self,
            RoverCommand,
            '/align_stone', # 비전 정렬을 위한 액션 이름 (task_server와 구분)
            execute_callback=self.execute_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.callback_group
        )

        # Camera Info 캐싱용 변수
        self.camera_info = None
        
        # 최신 뎁스 이미지 캐싱용
        self.latest_depth_img = None
        
        # Yaw 유지(Heading Hold)를 위한 오도메트리 구독
        self.sub_odom = self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_cb, 10, callback_group=self.callback_group)
        self.current_yaw = 0.0
        self.target_yaw = None
        
        # 토픽 구독
        self.sub_cam_info = self.create_subscription(
            CameraInfo, '/rover/camera/aligned_depth_to_color/camera_info', self.cam_info_cb, 10, callback_group=self.callback_group)
        
        self.sub_depth = self.create_subscription(
            Image, '/rover/camera/aligned_depth_to_color/image_raw', self.depth_cb, 10, callback_group=self.callback_group)
            
        self.sub_color = self.create_subscription(
            Image, '/rover/camera/color/image_raw', self.color_cb, 10, callback_group=self.callback_group)
            
        # 돌의 3D 좌표 퍼블리셔 (로봇팔 전달용)
        self.pub_stone_point = self.create_publisher(PointStamped, '/rover/stone_3d_point', 10)
        
        # 추후 로버 정렬을 위한 cmd_vel 퍼블리셔
        self.pub_cmd_vel = self.create_publisher(Twist, '/cmd_vel', 10)

        # 제어 목표 상수 설정
        self.target_z_distance = 0.34  # 돌을 잡기 위한 목표 거리 (미터, 예: 40cm)
        self.image_center_x = 848 / 2 # 이미지 가로 해상도의 절반 (424)

        # PI 제어기용 적분 및 시간 변수
        self.err_sum_x = 0.0
        self.err_sum_z = 0.0
        self.err_sum_yaw = 0.0
        self.last_time = None

        # PlotJuggler 디버깅용 퍼블리셔
        self.pub_debug_z = self.create_publisher(Vector3, '/debug/align_z', 10)
        self.pub_debug_x = self.create_publisher(Vector3, '/debug/align_x', 10)

        # Action Server 상태 변수
        self.is_aligning = False
        self.align_success = False

    def odom_cb(self, msg):
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)

    def cam_info_cb(self, msg):
        # 1회만 받아오면 됩니다. fx, fy, cx, cy 파라미터 추출
        if self.camera_info is None:
            self.camera_info = msg
            self.fx = msg.k[0]
            self.cx = msg.k[2]
            self.fy = msg.k[4]
            self.cy = msg.k[5]

    def depth_cb(self, msg):
        # 뎁스 이미지를 numpy 배열로 변환 (보통 16UC1 포맷, 단위는 mm)
        self.latest_depth_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')

    def color_cb(self, msg):
        if self.camera_info is None or self.latest_depth_img is None:
            return
            
        cv_rgb_raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
        cv_image = cv2.cvtColor(cv_rgb_raw, cv2.COLOR_RGB2BGR)
        
        # YOLO 추론 (conf=0.5 등 신뢰도 임계값 설정 가능, verbose=False로 로그 최소화)
        results = self.yolo_model(cv_image, verbose=False, conf=0.5)
        
        stone_detected = False
        for r in results:
            boxes = r.boxes
            if len(boxes) > 0:
                # 첫 번째로 탐지된 객체의 Bounding Box 추출
                box = boxes[0]
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                
                # 1. Bounding Box의 정중앙 픽셀 좌표 (u, v) 계산
                u = int((x1 + x2) / 2)
                v = int((y1 + y2) / 2)
                
                # 2. 3D 좌표 변환 및 정렬 로직 실행
                self.process_stone_detection(u, v, cv_image)
                stone_detected = True
                break  # 우선 화면에 보이는 돌 하나만 타겟팅 (추후 가장 가까운 돌 등으로 조건 변경 가능)
                
        # 돌이 탐지되지 않았을 때도 카메라 화면을 업데이트해서 보여주기 위함
        
        # cv2.imshow("Stone Detection", cv_image)
        # cv2.waitKey(1)

    def process_stone_detection(self, u, v, cv_image):
        # 1. Depth 이미지에서 (u, v) 픽셀의 깊이값(mm -> m) 추출
        # 참고: RealSense의 16비트 Depth는 보통 1단위가 1mm를 의미합니다.
        z = self.latest_depth_img[v, u] * 0.001 
        
        if z <= 0.0 or z > 5.0: # 노이즈거나 너무 먼 경우 무시
            return

        # 2. Pinhole 카메라 모델을 통한 3D 좌표 (X, Y, Z) 계산 (De-projection)
        # 좌표계: X=Right, Y=Down, Z=Forward (카메라 광학 좌표계 기준)
        x = (u - self.cx) * z / self.fx
        y = (v - self.cy) * z / self.fy
        
        self.get_logger().info(f"Stone 3D Pos wrt Camera: X={x:.3f}, Y={y:.3f}, Z={z:.3f} m")

        # 3. 로봇팔에게 좌표 퍼블리시
        point_msg = PointStamped()
        point_msg.header.stamp = self.get_clock().now().to_msg()
        point_msg.header.frame_id = "camera_link"  # 카메라 기준 좌표
        point_msg.point.x = float(x)
        point_msg.point.y = float(y)
        point_msg.point.z = float(z)
        self.pub_stone_point.publish(point_msg)

        # 4. 로버 정렬 및 거리 조절 (Visual Servoing)
        self.align_rover_to_stone(u, z)

        # 화면에 그리기용 (디버깅)
        cv2.circle(cv_image, (u, v), 5, (0, 255, 0), -1)
        cv2.putText(cv_image, f"Z: {z:.2f}m", (u+10, v), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        # cv2.imshow("Stone Detection", cv_image)
        # cv2.waitKey(1)

    def cancel_callback(self, goal_handle):
        self.get_logger().info('Received cancel request for alignment')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        self.get_logger().info('--- Alignment Mission Started ---')
        
        # 제어 상태 초기화
        self.is_aligning = True
        self.align_success = False
        self.target_yaw = None
        self.last_time = None
        self.err_sum_x = 0.0
        self.err_sum_z = 0.0
        self.err_sum_yaw = 0.0

        feedback_msg = RoverCommand.Feedback()
        
        # 정렬 완료 상태가 될 때까지 대기
        while rclpy.ok() and not self.align_success:
            if goal_handle.is_cancel_requested:
                self.is_aligning = False
                goal_handle.canceled()
                self.get_logger().warn('Alignment Canceled')
                self.pub_cmd_vel.publish(Twist()) # 취소 시 정지
                return RoverCommand.Result(success=False, message='Canceled')
            
            feedback_msg.status = 'Aligning to stone...'
            goal_handle.publish_feedback(feedback_msg)
            time.sleep(0.1)

        self.is_aligning = False
        goal_handle.succeed()
        self.get_logger().info('--- Alignment Mission Succeeded ---')
        
        return RoverCommand.Result(success=True, message='Alignment Complete')

    def align_rover_to_stone(self, u, z):
        """돌을 중앙에 맞추고 목표 거리로 이동하는 PI 제어기"""
        if not self.is_aligning:
            # 미션 수행 중이 아닐 때는 제어 명령을 내보내지 않습니다.
            return

        cmd = Twist()
        
        now = self.get_clock().now()
        if self.last_time is None:
            self.last_time = now
            return
            
        dt = (now - self.last_time).nanoseconds / 1e9  # 초 단위 시간차
        self.last_time = now
        
        if dt > 1.0: # 타겟을 놓쳤다가 오랜만에 찾은 경우 적분기 초기화
            self.err_sum_x = 0.0
            self.err_sum_z = 0.0
            self.err_sum_yaw = 0.0
            self.target_yaw = self.current_yaw # 추적 시작 시점의 차체 각도(차선 일직선) 기억
            dt = 0.03

        err_x = self.image_center_x - u
        err_z = z - self.target_z_distance
        
        if self.target_yaw is None:
            self.target_yaw = self.current_yaw
            
        err_yaw = self.target_yaw - self.current_yaw
        err_yaw = math.atan2(math.sin(err_yaw), math.cos(err_yaw)) # -pi ~ pi 정규화

        # 정렬 완료로 간주할 허용 오차 (원하는 '어느 정도' 수준에 맞춰 값 조정)
        TOLERANCE_X = 40.0     # 좌우 픽셀 오차 (기존 20 -> 40 픽셀로 완화)
        TOLERANCE_Z = 0.005     # 앞뒤 거리 오차 m (기존 0.005m -> 0.02m = 2cm로 완화)
        TOLERANCE_YAW = 0.05   # 회전 각도 오차 rad (기존 0.03rad -> 약 2.8도로 완화)

        # 허용 오차 (Deadband) 설정 및 적분(I) 업데이트
        if abs(err_x) <= TOLERANCE_X:
            err_x = 0.0
            self.err_sum_x = 0.0  # 목표 도달 시 적분 초기화
        else:
            self.err_sum_x += err_x * dt
            
        if abs(err_z) <= TOLERANCE_Z:
            err_z = 0.0
            self.err_sum_z = 0.0
        else:
            self.err_sum_z += err_z * dt

        if abs(err_yaw) <= TOLERANCE_YAW:
            err_yaw = 0.0
            self.err_sum_yaw = 0.0
        else:
            self.err_sum_yaw += err_yaw * dt

        # Anti-windup (적분기 누적 한계 설정 - 로봇이 미쳐 날뛰는 것 방지)
        self.err_sum_x = max(-500.0, min(500.0, self.err_sum_x))
        self.err_sum_z = max(-1.0, min(1.0, self.err_sum_z))
        self.err_sum_yaw = max(-0.5, min(0.5, self.err_sum_yaw))

        # PI 제어 게인 (테스트하며 조절 필요)
        Kp_ang_y, Ki_ang_y = 0.001, 0.0005    # 측면 이동 (Y)
        Kp_lin_x, Ki_lin_x = 0.4, 0.02      # 전진 이동 (X)
        Kp_yaw, Ki_yaw = 0.8, 0.05          # 차체 각도 교정 (Yaw)

        # 제어 명령 계산
        if err_x != 0.0:
            cmd.linear.y = float(err_x * Kp_ang_y + self.err_sum_x * Ki_ang_y)

        if err_z != 0.0:
            # 각도 정렬이 어느 정도 되었을 때만 직진
            if abs(err_x) <= 100:
                cmd.linear.x = float(err_z * Kp_lin_x + self.err_sum_z * Ki_lin_x)
                
        if err_yaw != 0.0:
            cmd.angular.z = float(err_yaw * Kp_yaw + self.err_sum_yaw * Ki_yaw)

        # 최고 속도 제한 (안전용)
        cmd.linear.x = max(-0.5, min(0.5, cmd.linear.x))
        cmd.linear.y = max(-0.5, min(0.5, cmd.linear.y))
        cmd.angular.z = max(-0.5, min(0.5, cmd.angular.z))

        # 돌을 잡을 수 있는 최적의 상태 도달 시
        if cmd.linear.x == 0.0 and cmd.linear.y == 0.0 and cmd.angular.z == 0.0:
            self.align_success = True
            self.get_logger().info("로버 정렬 완료! 돌 집기 준비 완료.")
            
        self.pub_cmd_vel.publish(cmd)

        # PlotJuggler 디버깅 데이터 발행 (Vector3 활용)
        # align_z -> x: 현재거리, y: 목표거리, z: 출력속도(linear.x)
        self.pub_debug_z.publish(Vector3(x=float(z), y=float(self.target_z_distance), z=float(cmd.linear.x)))
        # align_x -> x: 현재픽셀(u), y: 목표픽셀(center), z: 출력속도(angular.z)
        self.pub_debug_x.publish(Vector3(x=float(u), y=float(self.image_center_x), z=float(cmd.linear.y)))

def main(args=None):
    rclpy.init(args=args)
    node = StoneDetectorNode()
    executor = MultiThreadedExecutor()
    try:
        rclpy.spin(node, executor=executor)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
