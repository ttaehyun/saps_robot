"""ROS 2 (rclpy) background bridge connecting SAPS arm topics & safety services to PyQt5."""

import math
import threading
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PointStamped
from PyQt5.QtCore import QObject, pyqtSignal
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger


class ArmRosNode(Node):
    JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']

    def __init__(self, bridge: 'RosBridge') -> None:
        super().__init__('saps_arm_gui_node')
        self.bridge = bridge

        # Subscribers
        self.create_subscription(JointState, '/arm/joint_states', self._on_joint_states, 20)
        self.create_subscription(JointState, '/arm/joint_commands', self._on_joint_commands, 20)
        self.create_subscription(PointStamped, '/arm/tcp_point', self._on_tcp_point, 10)

        # Publishers
        self.joint_cmd_pub = self.create_publisher(JointState, '/arm/joint_commands', 10)
        self.ik_target_pub = self.create_publisher(PointStamped, '/arm/ik_target', 10)

        # Safety Trigger Service Clients
        self.estop_cli = self.create_client(Trigger, '/arm/estop')
        self.enable_cli = self.create_client(Trigger, '/arm/enable')
        self.disable_cli = self.create_client(Trigger, '/arm/disable')
        self.set_zero_cli = self.create_client(Trigger, '/arm/set_zero')

        # Dynamic parameter client for IK controller
        self.ik_param_cli = self.create_client(SetParameters, '/dh_ik_controller/set_parameters')

    def _extract_ordered_deg(self, msg: JointState) -> Optional[List[float]]:
        if not msg.name or not msg.position:
            return None
        name_map: Dict[str, float] = {
            n: math.degrees(p) for n, p in zip(msg.name, msg.position)
        }
        if not any(jn in name_map for jn in self.JOINT_NAMES):
            return None
        return [name_map.get(jn, float('nan')) for jn in self.JOINT_NAMES]

    def _on_joint_states(self, msg: JointState) -> None:
        vals = self._extract_ordered_deg(msg)
        if vals is not None:
            self.bridge.joint_states_received.emit(vals)

    def _on_joint_commands(self, msg: JointState) -> None:
        vals = self._extract_ordered_deg(msg)
        if vals is not None:
            self.bridge.joint_commands_received.emit(vals)

    def _on_tcp_point(self, msg: PointStamped) -> None:
        self.bridge.tcp_point_received.emit(
            float(msg.point.x), float(msg.point.y), float(msg.point.z)
        )

    def publish_joint_commands_deg(self, q_deg: List[float]) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.JOINT_NAMES)
        msg.position = [math.radians(val) for val in q_deg[:6]]
        self.joint_cmd_pub.publish(msg)

    def publish_ik_target(self, x: float, y: float, z: float, frame_id: str = 'base_link') -> None:
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.point.x = float(x)
        msg.point.y = float(y)
        msg.point.z = float(z)
        self.ik_target_pub.publish(msg)

    def call_trigger_async(self, service_name: str) -> None:
        client_map = {
            '/arm/estop': self.estop_cli,
            '/arm/enable': self.enable_cli,
            '/arm/disable': self.disable_cli,
            '/arm/set_zero': self.set_zero_cli,
        }
        cli = client_map.get(service_name)
        if cli is None:
            return
        if not cli.service_is_ready():
            self.bridge.service_result.emit(
                service_name, False, f'Service {service_name} not available (is mks_can_bridge_node running?)'
            )
            return

        fut = cli.call_async(Trigger.Request())

        def _done_cb(f) -> None:
            try:
                res = f.result()
                self.bridge.service_result.emit(service_name, bool(res.success), str(res.message))
            except Exception as exc:
                self.bridge.service_result.emit(service_name, False, f'Service call failed: {exc}')

        fut.add_done_callback(_done_cb)

    def set_ik_parameters_async(
        self, max_vel_deg_s: float, move_time: float, preferred_pitch_deg: float
    ) -> None:
        if not self.ik_param_cli.service_is_ready():
            return

        def _make_double_param(name: str, value: float) -> Parameter:
            p = Parameter()
            p.name = name
            p.value = ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE,
                double_value=float(value),
            )
            return p

        req = SetParameters.Request()
        req.parameters = [
            _make_double_param('max_joint_vel_deg_s', max_vel_deg_s),
            _make_double_param('move_time', move_time),
            _make_double_param('preferred_pitch_deg', preferred_pitch_deg),
        ]
        self.ik_param_cli.call_async(req)


class RosBridge(QObject):
    """Thread-safe Qt signal wrapper around ArmRosNode."""

    joint_states_received = pyqtSignal(list)               # [deg x 6]
    joint_commands_received = pyqtSignal(list)             # [deg x 6]
    tcp_point_received = pyqtSignal(float, float, float)   # (x, y, z)
    service_result = pyqtSignal(str, bool, str)            # (service_name, ok, message)
    log_message = pyqtSignal(str, str, str)                # (source, level, msg)

    def __init__(self, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._node: Optional[ArmRosNode] = None
        self._executor: Optional[SingleThreadedExecutor] = None
        self._thread: Optional[threading.Thread] = None
        self._running = False

    def start(self) -> None:
        if not rclpy.ok():
            rclpy.init()
        self._node = ArmRosNode(self)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._running = True
        self._thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._thread.start()

    def _spin_loop(self) -> None:
        while self._running and rclpy.ok():
            try:
                if self._executor is not None:
                    self._executor.spin_once(timeout_sec=0.05)
            except Exception:
                break

    def shutdown(self) -> None:
        self._running = False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._executor is not None and self._node is not None:
            try:
                self._executor.remove_node(self._node)
            except Exception:
                pass
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass

    def publish_joint_commands_deg(self, q_deg: List[float]) -> None:
        if self._node is not None:
            self._node.publish_joint_commands_deg(q_deg)

    def publish_ik_target(
        self, x: float, y: float, z: float, max_vel: float, move_time: float, pitch_deg: float
    ) -> None:
        if self._node is not None:
            self._node.set_ik_parameters_async(max_vel, move_time, pitch_deg)
            self._node.publish_ik_target(x, y, z)

    def call_trigger(self, service_name: str) -> None:
        if self._node is not None:
            self._node.call_trigger_async(service_name)

    @staticmethod
    def compute_urdf_fk(q_deg: List[float]) -> Tuple[float, float, float, float]:
        """Analytical URDF FK fallback matching fk_calc.py & saps_robot.xacro."""
        q1 = math.radians(q_deg[0])
        a2 = math.radians(q_deg[1])
        a3 = a2 + math.radians(q_deg[2])
        a4 = a3 + math.radians(q_deg[3])
        a5 = a4 + math.radians(q_deg[4])

        r = (
            0.200 * math.sin(a2)
            + 0.200 * math.sin(a3)
            + 0.100 * math.sin(a4)
            + 0.188 * math.sin(a5)
        )
        z = (
            0.230
            + 0.200 * math.cos(a2)
            + 0.200 * math.cos(a3)
            + 0.100 * math.cos(a4)
            + 0.188 * math.cos(a5)
        )
        x = 0.095 + r * math.cos(q1)
        y = r * math.sin(q1)
        return x, y, z, r
