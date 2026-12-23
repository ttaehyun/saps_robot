#!/usr/bin/env python3
"""
SAPS Arm Control & Verification Studio (PyQt5 + rclpy)

Features:
- Top Fixed Safety Bar: CAN Bus (can0/can1), Fake HW toggle, SET ZERO (with confirmation popup),
  TORQUE OFF (/arm/disable), and E-STOP (/arm/estop)
- Left Panel: Plug-and-Play ROS 2 Node Manager (YAML-driven Core + Research/Sim Plugins + Add Node)
- Center Panel: 6-DOF Joint Jog & Gear/Direction Calibration (/arm/joint_commands) + IK Target (/arm/ik_target)
- Right Panel: Live Telemetry (FK TCP X/Y/Z, lightweight 2D R-Z side view, 6-DOF q_cmd/q_meas/Δq table)
- Bottom Panel: Real-time Node Log Viewer with node & level filtering
"""

import datetime
import math
import os
import signal
import sys
from typing import Dict, List, Optional, Tuple

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSlider,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from saps_arm_gui.arm_view_2d import ArmView2D
from saps_arm_gui.process_manager import NodeProcessManager, NodeSpec
from saps_arm_gui.ros_bridge import RosBridge
from saps_arm_gui.theme import DARK_QSS


JOINT_LABELS = [
    'Base Yaw',
    'Shoulder Pitch',
    'Elbow Pitch',
    'Forearm Pitch',
    'Wrist Pitch',
    'Wrist Roll',
]


def resolve_arm_params_yaml() -> str:
    try:
        share = get_package_share_directory('saps_arm_can')
        path = os.path.join(share, 'config', 'arm_params.yaml')
        if os.path.exists(path):
            return path
    except PackageNotFoundError:
        pass
    # Fallback relative to source tree
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.abspath(
        os.path.join(here, '..', '..', 'saps_arm_can', 'config', 'arm_params.yaml')
    )


def resolve_nodes_config_yaml() -> str:
    # Prefer user-editable config in ~/.config/saps_arm_gui if present, else package share
    try:
        share = get_package_share_directory('saps_arm_gui')
        path = os.path.join(share, 'config', 'nodes_config.yaml')
        if os.path.exists(path):
            return path
    except PackageNotFoundError:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.abspath(os.path.join(here, '..', 'config', 'nodes_config.yaml'))


def resolve_poses_yaml() -> str:
    # Prefer persistent source-tree config inside shared workspace if writable, else ~/.config
    candidates = [
        '/home/user/share/saps_robot/saps_ws/src/saps_arm_gui/config/poses.yaml',
        os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'poses.yaml')),
        os.path.expanduser('~/.config/saps_arm_gui/poses.yaml'),
    ]
    for path in candidates:
        parent = os.path.dirname(path)
        if os.path.exists(path) and os.access(path, os.W_OK):
            return path
        if os.path.isdir(parent) and os.access(parent, os.W_OK):
            return path
    return candidates[-1]


class AddNodeDialog(QDialog):
    """Dialog for registering a new Plug-and-Play ROS 2 node at runtime."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setWindowTitle('Add Plug-and-Play Node')
        self.setMinimumWidth(420)
        self.setStyleSheet(DARK_QSS)

        layout = QVBoxLayout(self)
        form = QFormLayout()

        self.name_edit = QLineEdit()
        self.name_edit.setPlaceholderText('e.g. DMPC Controller')
        self.pkg_edit = QLineEdit()
        self.pkg_edit.setPlaceholderText('e.g. saps_dmpc')
        self.cmd_edit = QLineEdit()
        self.cmd_edit.setPlaceholderText('e.g. ros2 run saps_dmpc dmpc_node')
        self.group_combo = QComboBox()
        self.group_combo.addItems(['ext', 'core'])

        form.addRow('Display Name:', self.name_edit)
        form.addRow('Package:', self.pkg_edit)
        form.addRow('Command:', self.cmd_edit)
        form.addRow('Group:', self.group_combo)
        layout.addLayout(form)

        buttons = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def get_spec(self) -> Optional[NodeSpec]:
        name = self.name_edit.text().strip()
        cmd = self.cmd_edit.text().strip()
        if not name or not cmd:
            return None
        key = ''.join(ch if ch.isalnum() else '_' for ch in name.lower()).strip('_')
        pkg = self.pkg_edit.text().strip() or 'custom'
        group = self.group_combo.currentText()
        return NodeSpec(key=key or 'custom_node', name=name, pkg=pkg, group=group, command=cmd)


class NodeRowWidget(QFrame):
    """Single Plug-and-Play node card with LED status, PID, and START/STOP button."""

    def __init__(self, spec: NodeSpec, on_toggle, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setObjectName('Card')
        self.spec = spec

        layout = QHBoxLayout(self)
        layout.setContentsMargins(8, 6, 8, 6)
        layout.setSpacing(8)

        self.led = QLabel()
        self.led.setFixedSize(10, 10)
        layout.addWidget(self.led)

        info_box = QVBoxLayout()
        info_box.setSpacing(1)
        self.name_lbl = QLabel(spec.name)
        self.name_lbl.setStyleSheet('font-weight: 700; color: #e6edf3; font-size: 12px;')
        self.sub_lbl = QLabel(f'{spec.pkg} · STOPPED')
        self.sub_lbl.setStyleSheet('color: #8b949e; font-size: 11px;')
        info_box.addWidget(self.name_lbl)
        info_box.addWidget(self.sub_lbl)
        layout.addLayout(info_box, 1)

        self.btn = QPushButton('START')
        self.btn.setObjectName('BtnStart')
        self.btn.setFixedWidth(64)
        self.btn.clicked.connect(lambda: on_toggle(spec.key))
        layout.addWidget(self.btn)

        self.set_status('stopped', None)

    def set_status(self, status: str, pid: Optional[int]) -> None:
        if status == 'running':
            self.led.setStyleSheet('background-color: #22c55e; border-radius: 5px;')
            self.sub_lbl.setText(f'{self.spec.pkg} · PID {pid}')
            self.sub_lbl.setStyleSheet('color: #3fb950; font-size: 11px;')
            self.btn.setText('STOP')
            self.btn.setObjectName('BtnStop')
        elif status == 'error':
            self.led.setStyleSheet('background-color: #ef4444; border-radius: 5px;')
            self.sub_lbl.setText(f'{self.spec.pkg} · ERROR')
            self.sub_lbl.setStyleSheet('color: #f85149; font-size: 11px;')
            self.btn.setText('START')
            self.btn.setObjectName('BtnStart')
        else:
            self.led.setStyleSheet('background-color: #6e7681; border-radius: 5px;')
            self.sub_lbl.setText(f'{self.spec.pkg} · STOPPED')
            self.sub_lbl.setStyleSheet('color: #8b949e; font-size: 11px;')
            self.btn.setText('START')
            self.btn.setObjectName('BtnStart')

        self.btn.style().unpolish(self.btn)
        self.btn.style().polish(self.btn)


class SapsArmGuiWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle('SAPS Arm Control & Verification Studio — ROS 2 Humble')
        self.resize(1380, 860)
        self.setStyleSheet(DARK_QSS)

        # State
        self.arm_params_path = resolve_arm_params_yaml()
        self.nodes_config_path = resolve_nodes_config_yaml()
        self.poses_yaml_path = resolve_poses_yaml()
        self.joint_presets: Dict[str, List[float]] = {}
        self.ik_presets: Dict[str, List[float]] = {}
        self._load_poses_from_yaml()
        self.can_ids, self.gear_ratios, self.directions = self._load_arm_hw_meta()

        self.q_cmd_deg: List[float] = [0.0] * 6
        self.q_meas_deg: List[float] = [0.0] * 6
        self.has_joint_state: bool = False
        self.last_tcp_topic: Optional[Tuple[float, float, float]] = None
        self.estop_active: bool = False

        self.node_rows: Dict[str, NodeRowWidget] = {}
        self.joint_spinboxes: List[QDoubleSpinBox] = []
        self.log_entries: List[Tuple[str, str, str, str]] = []  # (time, node, level, msg)

        # Core Managers
        self.proc_mgr = NodeProcessManager(self)
        self.ros = RosBridge(self)

        self._build_ui()
        self._load_nodes_from_yaml()
        self._connect_signals()

        # Start rclpy background bridge
        self.ros.start()
        self._append_log('GUI', 'INFO', f'SAPS Arm Control Studio ready (arm_params: {self.arm_params_path})')

        # 20Hz UI telemetry refresh timer
        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self._refresh_telemetry_ui)
        self.ui_timer.start(50)

    def _load_arm_hw_meta(self) -> Tuple[List[int], List[float], List[int]]:
        can_ids = [1, 2, 3, 4, 5, 6]
        gear_ratios = [20.0, 30.0, 30.0, 20.0, 20.0, 1.0]
        directions = [1, -1, 1, -1, 1, 1]
        if os.path.exists(self.arm_params_path):
            try:
                with open(self.arm_params_path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f) or {}
                params = data.get('mks_can_bridge_node', {}).get('ros__parameters', {})
                if 'can_ids' in params and len(params['can_ids']) == 6:
                    can_ids = [int(x) for x in params['can_ids']]
                if 'gear_ratios' in params and len(params['gear_ratios']) == 6:
                    gear_ratios = [float(x) for x in params['gear_ratios']]
                if 'directions' in params and len(params['directions']) == 6:
                    directions = [1 if int(x) >= 0 else -1 for x in params['directions']]
            except Exception:
                pass
        return can_ids, gear_ratios, directions

    def _load_poses_from_yaml(self) -> None:
        self.joint_presets = {'Home (Vertical)': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}
        self.ik_presets = {
            'Ready': [0.320, 0.000, 0.420],
            'Pick L': [0.400, 0.120, 0.220],
            'Pick R': [0.380, -0.120, 0.260],
        }
        if os.path.exists(self.poses_yaml_path):
            try:
                with open(self.poses_yaml_path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f) or {}
                if isinstance(data.get('joint_presets'), dict):
                    self.joint_presets = {
                        str(k): [float(x) for x in v[:6]]
                        for k, v in data['joint_presets'].items()
                        if isinstance(v, list) and len(v) >= 6
                    }
                if isinstance(data.get('ik_presets'), dict):
                    self.ik_presets = {
                        str(k): [float(x) for x in v[:3]]
                        for k, v in data['ik_presets'].items()
                        if isinstance(v, list) and len(v) >= 3
                    }
            except Exception:
                pass

    def _save_poses_to_yaml(self) -> None:
        try:
            os.makedirs(os.path.dirname(self.poses_yaml_path), exist_ok=True)
            payload = {
                'joint_presets': {
                    k: [round(float(x), 2) for x in v] for k, v in self.joint_presets.items()
                },
                'ik_presets': {
                    k: [round(float(x), 4) for x in v] for k, v in self.ik_presets.items()
                },
            }
            with open(self.poses_yaml_path, 'w', encoding='utf-8') as f:
                yaml.safe_dump(payload, f, sort_keys=False, allow_unicode=True)
        except Exception as exc:
            self._append_log('GUI', 'ERROR', f'Failed to save poses.yaml: {exc}')

    # =========================================================================
    # UI CONSTRUCTION
    # =========================================================================
    def _build_ui(self) -> None:
        central = QWidget()
        central.setObjectName('CentralRoot')
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(8)

        # 1. Top Fixed Safety Bar
        root.addWidget(self._build_top_bar())

        # E-STOP Warning Banner (hidden by default)
        self.estop_banner = QFrame()
        self.estop_banner.setObjectName('EstopBanner')
        banner_lay = QHBoxLayout(self.estop_banner)
        banner_lay.setContentsMargins(12, 6, 12, 6)
        banner_lbl = QLabel(
            '[!] EMERGENCY STOP ACTIVE — Joint & IK commands are locked. Verify hardware before Re-Arm.'
        )
        banner_lbl.setStyleSheet('color: #ffa198; font-weight: 700;')
        self.btn_rearm = QPushButton('Re-Arm (Clear E-STOP)')
        self.btn_rearm.clicked.connect(self._on_rearm_estop)
        banner_lay.addWidget(banner_lbl, 1)
        banner_lay.addWidget(self.btn_rearm)
        self.estop_banner.setVisible(False)
        root.addWidget(self.estop_banner)

        # 2. Vertical Splitter: Main 3-Column Area (top) + Log Viewer (bottom)
        v_split = QSplitter(Qt.Vertical)
        v_split.setChildrenCollapsible(False)

        h_split = QSplitter(Qt.Horizontal)
        h_split.setChildrenCollapsible(False)
        h_split.addWidget(self._build_node_manager_panel())
        h_split.addWidget(self._build_control_panel())
        h_split.addWidget(self._build_telemetry_panel())
        h_split.setSizes([300, 620, 460])

        v_split.addWidget(h_split)
        v_split.addWidget(self._build_log_panel())
        v_split.setSizes([600, 200])

        root.addWidget(v_split, 1)

    def _build_top_bar(self) -> QFrame:
        bar = QFrame()
        bar.setObjectName('Panel')
        lay = QHBoxLayout(bar)
        lay.setContentsMargins(12, 8, 12, 8)
        lay.setSpacing(10)

        # Title
        title_box = QVBoxLayout()
        title_box.setSpacing(1)
        t1 = QLabel('SAPS ARM CONTROL STUDIO')
        t1.setStyleSheet('font-size: 14px; font-weight: 800; color: #f0f6fc;')
        t2 = QLabel('ROS 2 Humble · MKS SERVO42D/57D 6-DOF Verification Console')
        t2.setObjectName('Muted')
        title_box.addWidget(t1)
        title_box.addWidget(t2)
        lay.addLayout(title_box)

        # CAN / Fake HW Selector Card
        hw_card = QFrame()
        hw_card.setObjectName('Card')
        hw_lay = QHBoxLayout(hw_card)
        hw_lay.setContentsMargins(8, 4, 8, 4)
        hw_lay.setSpacing(8)

        hw_lay.addWidget(QLabel('CAN Bus:'))
        self.can_combo = QComboBox()
        self.can_combo.addItems(['can0', 'can1'])
        self.can_combo.setCurrentText('can0')
        hw_lay.addWidget(self.can_combo)

        self.fake_hw_chk = QCheckBox('Fake HW (Sim)')
        self.fake_hw_chk.setChecked(False)
        hw_lay.addWidget(self.fake_hw_chk)

        self.hw_status_lbl = QLabel('● REAL CAN')
        self.hw_status_lbl.setStyleSheet('color: #3fb950; font-weight: 700; font-size: 11px;')
        hw_lay.addWidget(self.hw_status_lbl)

        lay.addWidget(hw_card)
        lay.addStretch(1)

        # Safety Buttons
        self.btn_set_zero = QPushButton('SET ZERO')
        self.btn_set_zero.setObjectName('BtnSetZero')
        self.btn_set_zero.setToolTip('Call /arm/set_zero (0x92) — set current pose as 0° origin')
        self.btn_set_zero.clicked.connect(self._on_set_zero_clicked)

        self.btn_torque_on = QPushButton('TORQUE ON')
        self.btn_torque_on.setObjectName('BtnTorqueOn')
        self.btn_torque_on.setToolTip('Call /arm/enable (0x3D + 0xF3 0x01 + 0x92 sync) & sync GUI q_cmd <- q_meas')
        self.btn_torque_on.clicked.connect(self._on_torque_on_clicked)

        self.btn_torque_off = QPushButton('TORQUE OFF')
        self.btn_torque_off.setObjectName('BtnTorqueOff')
        self.btn_torque_off.setToolTip('Call /arm/disable (0xF3 0x00) — release motor torque')
        self.btn_torque_off.clicked.connect(self._on_torque_off_clicked)

        self.btn_estop = QPushButton('E-STOP')
        self.btn_estop.setObjectName('BtnEstop')
        self.btn_estop.setToolTip('Call /arm/estop (0xF7) — immediate emergency stop')
        self.btn_estop.clicked.connect(self._on_estop_clicked)

        lay.addWidget(self.btn_set_zero)
        lay.addWidget(self.btn_torque_on)
        lay.addWidget(self.btn_torque_off)
        lay.addWidget(self.btn_estop)
        return bar

    def _build_node_manager_panel(self) -> QFrame:
        panel = QFrame()
        panel.setObjectName('Panel')
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)

        header = QFrame()
        header.setObjectName('PanelHeader')
        h_lay = QHBoxLayout(header)
        h_lay.setContentsMargins(10, 7, 10, 7)
        title = QLabel('NODE MANAGER (YAML)')
        title.setObjectName('PanelTitle')
        h_lay.addWidget(title)
        h_lay.addStretch(1)

        btn_core = QPushButton('All Core')
        btn_core.setObjectName('BtnStart')
        btn_core.clicked.connect(self._start_all_core_nodes)
        btn_stop = QPushButton('Stop All')
        btn_stop.clicked.connect(self._stop_all_nodes)
        h_lay.addWidget(btn_core)
        h_lay.addWidget(btn_stop)
        lay.addWidget(header)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        body = QWidget()
        body.setObjectName('PanelContent')
        body_lay = QVBoxLayout(body)
        body_lay.setContentsMargins(10, 10, 10, 10)
        body_lay.setSpacing(8)

        core_hdr = QLabel('CORE ARM STACK')
        core_hdr.setStyleSheet('color: #8b949e; font-weight: 700; font-size: 11px;')
        body_lay.addWidget(core_hdr)
        self.core_nodes_layout = QVBoxLayout()
        self.core_nodes_layout.setSpacing(6)
        body_lay.addLayout(self.core_nodes_layout)

        ext_hdr_row = QHBoxLayout()
        ext_hdr = QLabel('RESEARCH & 3D SIM PLUGINS')
        ext_hdr.setStyleSheet('color: #8b949e; font-weight: 700; font-size: 11px; margin-top: 6px;')
        btn_add = QPushButton('+ Add Node')
        btn_add.setStyleSheet('color: #58a6ff; padding: 3px 8px;')
        btn_add.clicked.connect(self._on_add_node_clicked)
        ext_hdr_row.addWidget(ext_hdr)
        ext_hdr_row.addStretch(1)
        ext_hdr_row.addWidget(btn_add)
        body_lay.addLayout(ext_hdr_row)

        self.ext_nodes_layout = QVBoxLayout()
        self.ext_nodes_layout.setSpacing(6)
        body_lay.addLayout(self.ext_nodes_layout)

        body_lay.addStretch(1)
        scroll.setWidget(body)
        lay.addWidget(scroll, 1)
        return panel

    def _build_control_panel(self) -> QFrame:
        panel = QFrame()
        panel.setObjectName('Panel')
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)

        self.ctrl_tabs = QTabWidget()
        self.ctrl_tabs.addTab(self._build_joint_jog_tab(), 'Joint Jog & Calib')
        self.ctrl_tabs.addTab(self._build_ik_target_tab(), 'IK Target (X, Y, Z)')
        lay.addWidget(self.ctrl_tabs)
        return panel

    def _build_joint_jog_tab(self) -> QWidget:
        tab = QWidget()
        tab.setObjectName('PanelContent')
        lay = QVBoxLayout(tab)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(8)

        # Toolbar
        top_row = QHBoxLayout()
        hint = QLabel('Topic: /arm/joint_commands (deg)')
        hint.setObjectName('Muted')
        btn_sync = QPushButton('Sync Cmd <- Meas')
        btn_sync.setToolTip('Copy current encoder angles (q_meas) into target commands (q_cmd)')
        btn_sync.clicked.connect(self._on_sync_cmd_from_meas)
        btn_home = QPushButton('All 0° (Home)')
        btn_home.setStyleSheet('color: #79c0ff;')
        btn_home.clicked.connect(self._on_all_zero)

        top_row.addWidget(hint)
        top_row.addStretch(1)
        top_row.addWidget(btn_sync)
        top_row.addWidget(btn_home)
        lay.addLayout(top_row)

        # Saved Joint Poses (Teach & Replay) bar
        pose_card = QFrame()
        pose_card.setObjectName('Card')
        pose_lay = QHBoxLayout(pose_card)
        pose_lay.setContentsMargins(8, 5, 8, 5)
        pose_lay.setSpacing(6)
        pose_lbl = QLabel('Saved Pose:')
        pose_lbl.setObjectName('Muted')
        self.joint_preset_combo = QComboBox()
        self._refresh_joint_preset_combo()
        btn_move_pose = QPushButton('Move')
        btn_move_pose.setObjectName('JogGoBtn')
        btn_move_pose.setFixedWidth(52)
        btn_move_pose.setToolTip('Move 6 joints to selected saved pose')
        btn_move_pose.clicked.connect(self._on_move_joint_preset)
        btn_save_pose = QPushButton('+ Save Current')
        btn_save_pose.setToolTip('Save current encoder angles (q_meas) as a new pose preset')
        btn_save_pose.clicked.connect(self._on_save_joint_preset)
        btn_del_pose = QPushButton('Del')
        btn_del_pose.setFixedWidth(40)
        btn_del_pose.clicked.connect(self._on_delete_joint_preset)

        pose_lay.addWidget(pose_lbl)
        pose_lay.addWidget(self.joint_preset_combo, 1)
        pose_lay.addWidget(btn_move_pose)
        pose_lay.addWidget(btn_save_pose)
        pose_lay.addWidget(btn_del_pose)
        lay.addWidget(pose_card)

        # 6 Joint Cards
        self.joint_spinboxes.clear()
        for i in range(6):
            card = QFrame()
            card.setObjectName('Card')
            r_lay = QHBoxLayout(card)
            r_lay.setContentsMargins(8, 6, 8, 6)
            r_lay.setSpacing(5)

            badge = QLabel(f'J{i + 1}')
            badge.setAlignment(Qt.AlignCenter)
            badge.setFixedSize(28, 28)
            badge.setStyleSheet(
                'background-color: #161b22; border: 1px solid #30363d; '
                'border-radius: 5px; color: #79c0ff; font-weight: 800;'
            )
            r_lay.addWidget(badge)

            meta_box = QVBoxLayout()
            meta_box.setSpacing(1)
            lbl_name = QLabel(JOINT_LABELS[i])
            lbl_name.setStyleSheet('font-weight: 700; color: #e6edf3;')
            dir_str = '+1' if self.directions[i] > 0 else '-1'
            dir_col = '#3fb950' if self.directions[i] > 0 else '#f0b429'
            lbl_meta = QLabel(
                f'0x{self.can_ids[i]:02X} · {self.gear_ratios[i]:.0f}:1 · '
                f'<span style="color:{dir_col};">dir {dir_str}</span>'
            )
            lbl_meta.setStyleSheet('color: #8b949e; font-size: 11px;')
            meta_box.addWidget(lbl_name)
            meta_box.addWidget(lbl_meta)
            r_lay.addLayout(meta_box, 1)

            # One-click Jog buttons: -15, -5, 0, +5, +15
            for delta in (-15.0, -5.0, 0.0, 5.0, 15.0):
                txt = '0°' if delta == 0.0 else f'{delta:+.0f}°'
                btn = QPushButton(txt)
                if delta == 0.0:
                    btn.setObjectName('JogZeroBtn')
                    btn.setFixedWidth(34)
                    btn.clicked.connect(lambda _=False, idx=i: self._jog_joint_abs(idx, 0.0))
                else:
                    btn.setObjectName('JogBtn')
                    btn.setFixedWidth(46 if abs(delta) >= 10 else 40)
                    btn.clicked.connect(lambda _=False, idx=i, d=delta: self._jog_joint_rel(idx, d))
                r_lay.addWidget(btn)

            spin = QDoubleSpinBox()
            spin.setRange(-180.0, 180.0)
            spin.setDecimals(1)
            spin.setSingleStep(5.0)
            spin.setFixedWidth(68)
            spin.setAlignment(Qt.AlignRight)
            self.joint_spinboxes.append(spin)
            r_lay.addWidget(spin)

            btn_go = QPushButton('Go')
            btn_go.setObjectName('JogGoBtn')
            btn_go.setFixedWidth(40)
            btn_go.clicked.connect(lambda _=False, idx=i: self._jog_joint_abs(idx, self.joint_spinboxes[idx].value()))
            r_lay.addWidget(btn_go)

            lay.addWidget(card)

        lay.addStretch(1)
        return tab

    def _build_ik_target_tab(self) -> QWidget:
        tab = QWidget()
        tab.setObjectName('PanelContent')
        lay = QVBoxLayout(tab)
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(12)

        # Dynamic IK Presets Card (Load / Save Input / Save Current TCP / Delete)
        preset_card = QFrame()
        preset_card.setObjectName('Card')
        preset_v = QVBoxLayout(preset_card)
        preset_v.setContentsMargins(8, 6, 8, 6)
        preset_v.setSpacing(6)

        lbl = QLabel('IK Target Presets (/arm/ik_target, base_link, m)')
        lbl.setObjectName('Muted')
        preset_v.addWidget(lbl)

        preset_row = QHBoxLayout()
        preset_row.setSpacing(5)
        self.ik_preset_combo = QComboBox()
        self._refresh_ik_preset_combo()
        self.ik_preset_combo.currentTextChanged.connect(self._on_ik_preset_selected)

        btn_load_ik = QPushButton('Load')
        btn_load_ik.setFixedWidth(48)
        btn_load_ik.clicked.connect(lambda: self._on_ik_preset_selected(self.ik_preset_combo.currentText()))

        btn_save_ik_input = QPushButton('+ Save XYZ')
        btn_save_ik_input.setToolTip('Save current X/Y/Z input fields as a named IK preset')
        btn_save_ik_input.clicked.connect(self._on_save_ik_input_preset)

        btn_save_ik_tcp = QPushButton('+ Save Current TCP')
        btn_save_ik_tcp.setStyleSheet('color: #3fb950;')
        btn_save_ik_tcp.setToolTip('Save the current measured FK TCP (X, Y, Z) as a named IK preset')
        btn_save_ik_tcp.clicked.connect(self._on_save_current_tcp_preset)

        btn_del_ik = QPushButton('Del')
        btn_del_ik.setFixedWidth(40)
        btn_del_ik.clicked.connect(self._on_delete_ik_preset)

        preset_row.addWidget(self.ik_preset_combo, 1)
        preset_row.addWidget(btn_load_ik)
        preset_row.addWidget(btn_save_ik_input)
        preset_row.addWidget(btn_save_ik_tcp)
        preset_row.addWidget(btn_del_ik)
        preset_v.addLayout(preset_row)
        lay.addWidget(preset_card)

        # X / Y / Z SpinBoxes
        xyz_grid = QGridLayout()
        xyz_grid.setSpacing(8)
        self.ik_x = self._make_xyz_card('X (Forward, m)', '#f85149', 0.35, -0.8, 0.9)
        self.ik_y = self._make_xyz_card('Y (Left, m)', '#3fb950', 0.00, -0.8, 0.8)
        self.ik_z = self._make_xyz_card('Z (Up, m)', '#58a6ff', 0.34, -0.1, 1.0)
        xyz_grid.addWidget(self.ik_x[0], 0, 0)
        xyz_grid.addWidget(self.ik_y[0], 0, 1)
        xyz_grid.addWidget(self.ik_z[0], 0, 2)
        lay.addLayout(xyz_grid)

        # Speed & Pitch Card
        param_card = QFrame()
        param_card.setObjectName('Card')
        p_lay = QVBoxLayout(param_card)
        p_lay.setContentsMargins(12, 10, 12, 10)
        p_lay.setSpacing(10)

        vel_hdr = QHBoxLayout()
        vel_hdr.addWidget(QLabel('Max Joint Velocity (max_joint_vel_deg_s)'))
        vel_hdr.addStretch(1)
        self.vel_lbl = QLabel('40.0 °/s')
        self.vel_lbl.setStyleSheet('color: #58a6ff; font-weight: 800;')
        vel_hdr.addWidget(self.vel_lbl)
        p_lay.addLayout(vel_hdr)

        self.ik_vel_slider = QSlider(Qt.Horizontal)
        self.ik_vel_slider.setRange(5, 100)
        self.ik_vel_slider.setSingleStep(5)
        self.ik_vel_slider.setValue(40)
        self.ik_vel_slider.valueChanged.connect(lambda v: self.vel_lbl.setText(f'{v:.1f} °/s'))
        p_lay.addWidget(self.ik_vel_slider)

        sub_row = QHBoxLayout()
        sub_row.addWidget(QLabel('Preferred Pitch (°):'))
        self.ik_pitch_spin = QDoubleSpinBox()
        self.ik_pitch_spin.setRange(-120.0, 30.0)
        self.ik_pitch_spin.setSingleStep(5.0)
        self.ik_pitch_spin.setValue(-85.0)
        sub_row.addWidget(self.ik_pitch_spin)

        sub_row.addSpacing(14)
        sub_row.addWidget(QLabel('Move Time (s):'))
        self.ik_time_spin = QDoubleSpinBox()
        self.ik_time_spin.setRange(0.5, 15.0)
        self.ik_time_spin.setSingleStep(0.5)
        self.ik_time_spin.setValue(2.0)
        sub_row.addWidget(self.ik_time_spin)
        p_lay.addLayout(sub_row)

        lay.addWidget(param_card)

        btn_send_ik = QPushButton('▶  SEND IK TARGET TO /arm/ik_target')
        btn_send_ik.setObjectName('BtnPrimary')
        btn_send_ik.clicked.connect(self._on_send_ik_target)
        lay.addWidget(btn_send_ik)

        lay.addStretch(1)
        return tab

    def _make_xyz_card(
        self, title: str, color: str, default: float, vmin: float, vmax: float
    ) -> Tuple[QFrame, QDoubleSpinBox]:
        card = QFrame()
        card.setObjectName('Card')
        v = QVBoxLayout(card)
        v.setContentsMargins(10, 8, 10, 8)
        lbl = QLabel(title)
        lbl.setStyleSheet(f'color: {color}; font-weight: 700; font-size: 11px;')
        spin = QDoubleSpinBox()
        spin.setRange(vmin, vmax)
        spin.setDecimals(3)
        spin.setSingleStep(0.01)
        spin.setValue(default)
        spin.setFont(QFont('Monospace', 11, QFont.Bold))
        v.addWidget(lbl)
        v.addWidget(spin)
        return card, spin

    def _build_telemetry_panel(self) -> QFrame:
        panel = QFrame()
        panel.setObjectName('Panel')
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)

        header = QFrame()
        header.setObjectName('PanelHeader')
        h_lay = QHBoxLayout(header)
        h_lay.setContentsMargins(10, 7, 10, 7)
        title = QLabel('LIVE TELEMETRY')
        title.setObjectName('PanelTitle')
        self.telem_src_lbl = QLabel('Waiting /arm/joint_states...')
        self.telem_src_lbl.setStyleSheet('color: #8b949e; font-size: 11px;')
        h_lay.addWidget(title)
        h_lay.addStretch(1)
        h_lay.addWidget(self.telem_src_lbl)
        lay.addWidget(header)

        body = QVBoxLayout()
        body.setContentsMargins(10, 10, 10, 10)
        body.setSpacing(8)

        # FK TCP Card + 2D Arm Preview
        fk_card = QFrame()
        fk_card.setObjectName('Card')
        fk_lay = QVBoxLayout(fk_card)
        fk_lay.setContentsMargins(8, 8, 8, 8)
        fk_lay.setSpacing(6)

        fk_hdr = QHBoxLayout()
        fk_t = QLabel('FK TCP POSE (/arm/tcp_point)')
        fk_t.setStyleSheet('color: #8b949e; font-weight: 700; font-size: 11px;')
        self.fk_reach_lbl = QLabel('r = 0.000 m')
        self.fk_reach_lbl.setStyleSheet('color: #8b949e; font-family: monospace; font-size: 11px;')
        fk_hdr.addWidget(fk_t)
        fk_hdr.addStretch(1)
        fk_hdr.addWidget(self.fk_reach_lbl)
        fk_lay.addLayout(fk_hdr)

        xyz_row = QHBoxLayout()
        self.fk_x_lbl = self._make_fk_box(xyz_row, 'X (m)', '#f85149')
        self.fk_y_lbl = self._make_fk_box(xyz_row, 'Y (m)', '#3fb950')
        self.fk_z_lbl = self._make_fk_box(xyz_row, 'Z (m)', '#58a6ff')
        fk_lay.addLayout(xyz_row)

        self.arm_view_2d = ArmView2D()
        fk_lay.addWidget(self.arm_view_2d)
        body.addWidget(fk_card)

        # 6-DOF Joint Telemetry Table
        self.telem_table = QTableWidget(6, 4)
        self.telem_table.setHorizontalHeaderLabels(['Axis', 'q_cmd (°)', 'q_meas (°)', 'Δq (°)'])
        self.telem_table.verticalHeader().setVisible(False)
        self.telem_table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.telem_table.setSelectionMode(QTableWidget.NoSelection)
        self.telem_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.telem_table.setFixedHeight(205)

        mono = QFont('Monospace', 10)
        for row in range(6):
            self.telem_table.setRowHeight(row, 28)
            for col in range(4):
                item = QTableWidgetItem('--')
                item.setFont(mono)
                item.setTextAlignment(Qt.AlignLeft | Qt.AlignVCenter if col == 0 else Qt.AlignRight | Qt.AlignVCenter)
                self.telem_table.setItem(row, col, item)
            self.telem_table.item(row, 0).setText(f'J{row + 1} (0x{self.can_ids[row]:02X})')
            self.telem_table.item(row, 0).setForeground(QColor('#79c0ff'))

        body.addWidget(self.telem_table)

        foot = QHBoxLayout()
        foot_lbl = QLabel('Δq = q_cmd - q_meas (Tracking Error / Load Debug)')
        foot_lbl.setObjectName('Muted')
        self.max_dq_lbl = QLabel('Max |Δq|: 0.00°')
        self.max_dq_lbl.setStyleSheet('color: #3fb950; font-family: monospace; font-weight: 700;')
        foot.addWidget(foot_lbl)
        foot.addStretch(1)
        foot.addWidget(self.max_dq_lbl)
        body.addLayout(foot)
        body.addStretch(1)

        lay.addLayout(body, 1)
        return panel

    def _make_fk_box(self, parent_layout: QHBoxLayout, label: str, color: str) -> QLabel:
        box = QFrame()
        box.setStyleSheet('background-color: #161b22; border: 1px solid #30363d; border-radius: 5px;')
        v = QVBoxLayout(box)
        v.setContentsMargins(8, 4, 8, 4)
        v.setSpacing(0)
        l_hdr = QLabel(label)
        l_hdr.setStyleSheet(f'color: {color}; font-size: 11px; font-weight: 700; border: none;')
        l_val = QLabel('0.000')
        l_val.setStyleSheet('color: #f0f6fc; font-size: 15px; font-weight: 800; font-family: monospace; border: none;')
        v.addWidget(l_hdr)
        v.addWidget(l_val)
        parent_layout.addWidget(box)
        return l_val

    def _build_log_panel(self) -> QFrame:
        panel = QFrame()
        panel.setObjectName('Panel')
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)

        header = QFrame()
        header.setObjectName('PanelHeader')
        h_lay = QHBoxLayout(header)
        h_lay.setContentsMargins(10, 6, 10, 6)
        title = QLabel('NODE LOG VIEWER')
        title.setObjectName('PanelTitle')
        h_lay.addWidget(title)
        h_lay.addSpacing(12)

        h_lay.addWidget(QLabel('Node:'))
        self.log_node_filter = QComboBox()
        self.log_node_filter.addItems(['ALL', 'GUI'])
        self.log_node_filter.currentTextChanged.connect(self._rerender_logs)
        h_lay.addWidget(self.log_node_filter)

        h_lay.addSpacing(8)
        h_lay.addWidget(QLabel('Level:'))
        self.log_level_filter = QComboBox()
        self.log_level_filter.addItems(['ALL', 'INFO', 'WARN', 'ERROR'])
        self.log_level_filter.currentTextChanged.connect(self._rerender_logs)
        h_lay.addWidget(self.log_level_filter)

        h_lay.addStretch(1)
        btn_clear = QPushButton('Clear Log')
        btn_clear.clicked.connect(self._clear_logs)
        h_lay.addWidget(btn_clear)
        lay.addWidget(header)

        self.log_view = QPlainTextEdit()
        self.log_view.setObjectName('LogViewer')
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(1500)
        lay.addWidget(self.log_view, 1)
        return panel

    # =========================================================================
    # NODE CONFIG LOADING & SIGNALS
    # =========================================================================
    def _load_nodes_from_yaml(self) -> None:
        specs: List[NodeSpec] = []
        if os.path.exists(self.nodes_config_path):
            try:
                with open(self.nodes_config_path, 'r', encoding='utf-8') as f:
                    data = yaml.safe_load(f) or {}
                for item in data.get('nodes', []):
                    specs.append(
                        NodeSpec(
                            key=str(item['key']),
                            name=str(item['name']),
                            pkg=str(item.get('pkg', 'custom')),
                            group=str(item.get('group', 'ext')),
                            command=str(item['command']),
                        )
                    )
            except Exception as exc:
                self._append_log('GUI', 'ERROR', f'Failed to load nodes_config.yaml: {exc}')

        for spec in specs:
            self._register_node_ui(spec)

    def _register_node_ui(self, spec: NodeSpec) -> None:
        self.proc_mgr.register_node(spec)
        row = NodeRowWidget(spec, self._toggle_node)
        self.node_rows[spec.key] = row
        if spec.group == 'core':
            self.core_nodes_layout.addWidget(row)
        else:
            self.ext_nodes_layout.addWidget(row)
        if self.log_node_filter.findText(spec.key) == -1:
            self.log_node_filter.addItem(spec.key)

    def _connect_signals(self) -> None:
        self.proc_mgr.log_received.connect(self._append_log)
        self.proc_mgr.status_changed.connect(self._on_node_status_changed)

        self.ros.joint_states_received.connect(self._on_joint_states_rx)
        self.ros.joint_commands_received.connect(self._on_joint_commands_rx)
        self.ros.tcp_point_received.connect(self._on_tcp_point_rx)
        self.ros.service_result.connect(self._on_service_result)

        self.can_combo.currentTextChanged.connect(
            lambda v: self._append_log('GUI', 'INFO', f'CAN interface selected: {v} (restart mks_can_bridge_node to apply)')
        )
        self.fake_hw_chk.toggled.connect(self._on_fake_hw_toggled)

    # =========================================================================
    # NODE MANAGER ACTIONS
    # =========================================================================
    def _current_placeholders(self) -> Dict[str, str]:
        return {
            'can_interface': self.can_combo.currentText(),
            'use_fake_hardware': 'true' if self.fake_hw_chk.isChecked() else 'false',
            'arm_params_yaml': self.arm_params_path,
            'max_joint_vel_deg_s': f'{self.ik_vel_slider.value():.1f}',
            'move_time': f'{self.ik_time_spin.value():.2f}',
            'preferred_pitch_deg': f'{self.ik_pitch_spin.value():.1f}',
        }

    def _toggle_node(self, key: str) -> None:
        if self.proc_mgr.is_running(key):
            self.proc_mgr.stop_node(key)
        else:
            self.proc_mgr.start_node(key, self._current_placeholders())

    def _start_all_core_nodes(self) -> None:
        ph = self._current_placeholders()
        for key, mp in self.proc_mgr.get_all_nodes().items():
            if mp.spec.group == 'core' and not self.proc_mgr.is_running(key):
                self.proc_mgr.start_node(key, ph)

    def _stop_all_nodes(self) -> None:
        self.proc_mgr.stop_all()

    def _on_node_status_changed(self, key: str, status: str, pid: Optional[int]) -> None:
        row = self.node_rows.get(key)
        if row is not None:
            row.set_status(status, pid)

    def _on_add_node_clicked(self) -> None:
        dlg = AddNodeDialog(self)
        if dlg.exec_() == QDialog.Accepted:
            spec = dlg.get_spec()
            if spec is None:
                return
            if spec.key in self.node_rows:
                QMessageBox.warning(self, 'Duplicate Key', f'Node key "{spec.key}" already exists.')
                return
            self._register_node_ui(spec)
            self._append_log('GUI', 'INFO', f'Added Plug-and-Play node "{spec.name}" ({spec.command})')

    def _on_fake_hw_toggled(self, checked: bool) -> None:
        if checked:
            self.hw_status_lbl.setText('● FAKE HW SIM')
            self.hw_status_lbl.setStyleSheet('color: #79c0ff; font-weight: 700; font-size: 11px;')
        else:
            self.hw_status_lbl.setText('● REAL CAN')
            self.hw_status_lbl.setStyleSheet('color: #3fb950; font-weight: 700; font-size: 11px;')
        self._append_log('GUI', 'INFO', f'use_fake_hardware := {checked}')

    # =========================================================================
    # SAFETY BAR ACTIONS
    # =========================================================================
    def _on_estop_clicked(self) -> None:
        self.estop_active = True
        self.estop_banner.setVisible(True)
        self._append_log('GUI', 'ERROR', 'E-STOP pressed! Calling /arm/estop (0xF7)...')
        self.ros.call_trigger('/arm/estop')

    def _on_rearm_estop(self) -> None:
        self.estop_active = False
        self.estop_banner.setVisible(False)
        self._append_log('GUI', 'INFO', 'E-STOP cleared (Re-Armed). GUI control unlocked.')

    def _on_torque_on_clicked(self) -> None:
        self._append_log('GUI', 'INFO', 'TORQUE ON pressed! Calling /arm/enable (0x3D + 0xF3 0x01 + 0x92 sync)...')
        self.ros.call_trigger('/arm/enable')

    def _on_torque_off_clicked(self) -> None:
        self._append_log('GUI', 'WARN', 'TORQUE OFF pressed! Calling /arm/disable (0xF3 0x00)...')
        self.ros.call_trigger('/arm/disable')

    def _on_set_zero_clicked(self) -> None:
        reply = QMessageBox.warning(
            self,
            'Confirm SET ZERO (/arm/set_zero)',
            'This will overwrite the current 6-DOF arm pose as the 0.0° origin (MKS CAN 0x92).\n'
            'Please verify that all 6 joints are physically aligned at home zero.\n\n'
            'Proceed with SET ZERO?',
            QMessageBox.Yes | QMessageBox.Cancel,
            QMessageBox.Cancel,
        )
        if reply != QMessageBox.Yes:
            self._append_log('GUI', 'INFO', 'SET ZERO cancelled by user.')
            return

        self._append_log('GUI', 'WARN', 'SET ZERO confirmed! Calling /arm/set_zero (0x92)...')
        self.ros.call_trigger('/arm/set_zero')
        self.q_cmd_deg = [0.0] * 6
        for spin in self.joint_spinboxes:
            spin.setValue(0.0)

    def _on_service_result(self, srv: str, ok: bool, msg: str) -> None:
        level = 'INFO' if ok else 'ERROR'
        self._append_log('ROS2', level, f'{srv} -> {"OK" if ok else "FAIL"}: {msg}')
        if srv == '/arm/enable' and ok:
            self._on_sync_cmd_from_meas()

    # =========================================================================
    # JOINT JOG & IK CONTROL ACTIONS
    # =========================================================================
    def _check_estop_blocked(self) -> bool:
        if self.estop_active:
            self._append_log('GUI', 'ERROR', 'Command blocked: E-STOP is active. Re-Arm first.')
            return True
        return False

    def _jog_joint_rel(self, idx: int, delta_deg: float) -> None:
        if self._check_estop_blocked():
            return
        new_val = max(-180.0, min(180.0, self.q_cmd_deg[idx] + delta_deg))
        self._jog_joint_abs(idx, new_val)

    def _jog_joint_abs(self, idx: int, target_deg: float) -> None:
        if self._check_estop_blocked():
            return
        self.q_cmd_deg[idx] = max(-180.0, min(180.0, target_deg))
        self.joint_spinboxes[idx].setValue(self.q_cmd_deg[idx])
        self.ros.publish_joint_commands_deg(self.q_cmd_deg)
        self._append_log(
            'GUI',
            'INFO',
            f'Published /arm/joint_commands -> J{idx + 1} = {self.q_cmd_deg[idx]:.1f}°',
        )

    def _on_all_zero(self) -> None:
        if self._check_estop_blocked():
            return
        self.q_cmd_deg = [0.0] * 6
        for spin in self.joint_spinboxes:
            spin.setValue(0.0)
        self.ros.publish_joint_commands_deg(self.q_cmd_deg)
        self._append_log('GUI', 'INFO', 'Published /arm/joint_commands -> All joints 0.0°')

    def _on_sync_cmd_from_meas(self) -> None:
        self.q_cmd_deg = list(self.q_meas_deg)
        for i, spin in enumerate(self.joint_spinboxes):
            spin.setValue(self.q_cmd_deg[i])
        self._append_log('GUI', 'INFO', 'Synced q_cmd ← q_meas (current encoder angles).')

    def _set_ik_inputs(self, x: float, y: float, z: float) -> None:
        self.ik_x[1].setValue(x)
        self.ik_y[1].setValue(y)
        self.ik_z[1].setValue(z)

    # =========================================================================
    # POSE PRESETS (TEACH / LOAD / SAVE / DELETE)
    # =========================================================================
    def _refresh_joint_preset_combo(self) -> None:
        cur = self.joint_preset_combo.currentText()
        self.joint_preset_combo.blockSignals(True)
        self.joint_preset_combo.clear()
        self.joint_preset_combo.addItems(list(self.joint_presets.keys()))
        if cur in self.joint_presets:
            self.joint_preset_combo.setCurrentText(cur)
        self.joint_preset_combo.blockSignals(False)

    def _refresh_ik_preset_combo(self) -> None:
        cur = self.ik_preset_combo.currentText()
        self.ik_preset_combo.blockSignals(True)
        self.ik_preset_combo.clear()
        self.ik_preset_combo.addItems(list(self.ik_presets.keys()))
        if cur in self.ik_presets:
            self.ik_preset_combo.setCurrentText(cur)
        self.ik_preset_combo.blockSignals(False)

    def _on_move_joint_preset(self) -> None:
        if self._check_estop_blocked():
            return
        name = self.joint_preset_combo.currentText()
        pose = self.joint_presets.get(name)
        if not pose:
            return
        self.q_cmd_deg = list(pose[:6])
        for i, spin in enumerate(self.joint_spinboxes):
            spin.setValue(self.q_cmd_deg[i])
        self.ros.publish_joint_commands_deg(self.q_cmd_deg)
        self._append_log('GUI', 'INFO', f'Moving to saved joint pose "{name}": {[round(x, 1) for x in self.q_cmd_deg]}')

    def _on_save_joint_preset(self) -> None:
        name, ok = QInputDialog.getText(
            self,
            'Save Current Joint Pose',
            f'Current q_meas: {[round(x, 1) for x in self.q_meas_deg]}\nEnter pose name:',
        )
        name = name.strip()
        if not ok or not name:
            return
        self.joint_presets[name] = [round(x, 2) for x in self.q_meas_deg]
        self._save_poses_to_yaml()
        self._refresh_joint_preset_combo()
        self.joint_preset_combo.setCurrentText(name)
        self._append_log('GUI', 'INFO', f'Saved joint pose "{name}" -> {self.poses_yaml_path}')

    def _on_delete_joint_preset(self) -> None:
        name = self.joint_preset_combo.currentText()
        if name not in self.joint_presets:
            return
        del self.joint_presets[name]
        self._save_poses_to_yaml()
        self._refresh_joint_preset_combo()
        self._append_log('GUI', 'WARN', f'Deleted joint pose "{name}".')

    def _on_ik_preset_selected(self, name: str) -> None:
        coords = self.ik_presets.get(name)
        if coords and len(coords) >= 3:
            self._set_ik_inputs(coords[0], coords[1], coords[2])

    def _on_save_ik_input_preset(self) -> None:
        x, y, z = self.ik_x[1].value(), self.ik_y[1].value(), self.ik_z[1].value()
        name, ok = QInputDialog.getText(
            self,
            'Save IK Target Preset',
            f'XYZ Input: ({x:.3f}, {y:.3f}, {z:.3f}) m\nEnter preset name:',
        )
        name = name.strip()
        if not ok or not name:
            return
        self.ik_presets[name] = [round(x, 4), round(y, 4), round(z, 4)]
        self._save_poses_to_yaml()
        self._refresh_ik_preset_combo()
        self.ik_preset_combo.setCurrentText(name)
        self._append_log('GUI', 'INFO', f'Saved IK preset "{name}" ({x:.3f}, {y:.3f}, {z:.3f}) -> {self.poses_yaml_path}')

    def _on_save_current_tcp_preset(self) -> None:
        if self.last_tcp_topic is not None:
            x, y, z = self.last_tcp_topic
        else:
            x, y, z, _ = RosBridge.compute_urdf_fk(self.q_meas_deg)
        name, ok = QInputDialog.getText(
            self,
            'Save Current FK TCP as IK Preset',
            f'Current TCP: ({x:.3f}, {y:.3f}, {z:.3f}) m\nEnter preset name:',
        )
        name = name.strip()
        if not ok or not name:
            return
        self.ik_presets[name] = [round(x, 4), round(y, 4), round(z, 4)]
        self._save_poses_to_yaml()
        self._refresh_ik_preset_combo()
        self.ik_preset_combo.setCurrentText(name)
        self._set_ik_inputs(x, y, z)
        self._append_log('GUI', 'INFO', f'Saved current TCP "{name}" ({x:.3f}, {y:.3f}, {z:.3f}) -> {self.poses_yaml_path}')

    def _on_delete_ik_preset(self) -> None:
        name = self.ik_preset_combo.currentText()
        if name not in self.ik_presets:
            return
        del self.ik_presets[name]
        self._save_poses_to_yaml()
        self._refresh_ik_preset_combo()
        self._append_log('GUI', 'WARN', f'Deleted IK preset "{name}".')

    def _on_send_ik_target(self) -> None:
        if self._check_estop_blocked():
            return
        x = self.ik_x[1].value()
        y = self.ik_y[1].value()
        z = self.ik_z[1].value()
        vel = float(self.ik_vel_slider.value())
        mtime = self.ik_time_spin.value()
        pitch = self.ik_pitch_spin.value()

        self.arm_view_2d.set_target_xyz(x, y, z)
        self.ros.publish_ik_target(x, y, z, vel, mtime, pitch)
        self._append_log(
            'GUI',
            'INFO',
            f'Published /arm/ik_target ({x:.3f}, {y:.3f}, {z:.3f}) | max_vel={vel:.1f}°/s, T={mtime:.1f}s, pitch={pitch:.0f}°',
        )

    # =========================================================================
    # TELEMETRY CALLBACKS & REFRESH
    # =========================================================================
    def _on_joint_states_rx(self, vals_deg: List[float]) -> None:
        first_sync = not self.has_joint_state
        for i in range(6):
            if not math.isnan(vals_deg[i]):
                self.q_meas_deg[i] = vals_deg[i]
        self.has_joint_state = True
        if first_sync:
            self.q_cmd_deg = list(self.q_meas_deg)
            for i, spin in enumerate(self.joint_spinboxes):
                spin.setValue(self.q_cmd_deg[i])
            self._append_log('GUI', 'INFO', 'Initial auto-sync: q_cmd <- q_meas (Δq = 0.00°).')

    def _on_joint_commands_rx(self, vals_deg: List[float]) -> None:
        for i in range(6):
            if not math.isnan(vals_deg[i]):
                self.q_cmd_deg[i] = vals_deg[i]

    def _on_tcp_point_rx(self, x: float, y: float, z: float) -> None:
        self.last_tcp_topic = (x, y, z)

    def _refresh_telemetry_ui(self) -> None:
        if self.has_joint_state:
            self.telem_src_lbl.setText('● /arm/joint_states LIVE')
            self.telem_src_lbl.setStyleSheet('color: #3fb950; font-size: 11px; font-weight: 700;')

        max_dq = 0.0
        for i in range(6):
            cmd = self.q_cmd_deg[i]
            meas = self.q_meas_deg[i]
            dq = cmd - meas
            abs_dq = abs(dq)
            if abs_dq > max_dq:
                max_dq = abs_dq

            self.telem_table.item(i, 1).setText(f'{cmd:+7.2f}')
            self.telem_table.item(i, 2).setText(f'{meas:+7.2f}')
            dq_item = self.telem_table.item(i, 3)
            dq_item.setText(f'{dq:+7.2f}')
            if abs_dq > 3.0:
                dq_item.setForeground(QColor('#f85149'))
            elif abs_dq > 0.8:
                dq_item.setForeground(QColor('#f0b429'))
            else:
                dq_item.setForeground(QColor('#3fb950'))

        self.max_dq_lbl.setText(f'Max |Δq|: {max_dq:.2f}°')
        if max_dq > 3.0:
            self.max_dq_lbl.setStyleSheet('color: #f85149; font-family: monospace; font-weight: 800;')
        elif max_dq > 0.8:
            self.max_dq_lbl.setStyleSheet('color: #f0b429; font-family: monospace; font-weight: 700;')
        else:
            self.max_dq_lbl.setStyleSheet('color: #3fb950; font-family: monospace; font-weight: 700;')

        # FK TCP Display (prefer /arm/tcp_point if available, else analytical URDF FK)
        if self.last_tcp_topic is not None:
            x, y, z = self.last_tcp_topic
            r = math.hypot(x - 0.095, y)
        else:
            x, y, z, r = RosBridge.compute_urdf_fk(self.q_meas_deg)

        self.fk_x_lbl.setText(f'{x:.3f}')
        self.fk_y_lbl.setText(f'{y:.3f}')
        self.fk_z_lbl.setText(f'{z:.3f}')
        self.fk_reach_lbl.setText(f'r = {r:.3f} m')
        self.arm_view_2d.set_joints_deg(self.q_meas_deg)

    # =========================================================================
    # LOG VIEWER
    # =========================================================================
    def _append_log(self, node_key: str, level: str, msg: str) -> None:
        ts = datetime.datetime.now().strftime('%H:%M:%S.%f')[:-3]
        self.log_entries.append((ts, node_key, level, msg))
        if len(self.log_entries) > 1500:
            self.log_entries.pop(0)

        if self._log_matches_filter(node_key, level):
            self.log_view.appendHtml(self._format_log_html(ts, node_key, level, msg))

    def _log_matches_filter(self, node_key: str, level: str) -> bool:
        nf = self.log_node_filter.currentText()
        lf = self.log_level_filter.currentText()
        return (nf == 'ALL' or nf == node_key) and (lf == 'ALL' or lf == level)

    @staticmethod
    def _format_log_html(ts: str, node_key: str, level: str, msg: str) -> str:
        lv_col = '#f85149' if level == 'ERROR' else ('#f0b429' if level == 'WARN' else '#3fb950')
        safe_msg = msg.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
        return (
            f'<span style="color:#6e7681;">[{ts}]</span> '
            f'<span style="color:{lv_col};font-weight:700;">[{level:5s}]</span> '
            f'<span style="color:#79c0ff;">[{node_key}]</span> '
            f'<span style="color:#c9d1d9;">{safe_msg}</span>'
        )

    def _rerender_logs(self) -> None:
        self.log_view.clear()
        for ts, nk, lv, msg in self.log_entries:
            if self._log_matches_filter(nk, lv):
                self.log_view.appendHtml(self._format_log_html(ts, nk, lv, msg))

    def _clear_logs(self) -> None:
        self.log_entries.clear()
        self.log_view.clear()

    def closeEvent(self, event) -> None:
        self.ui_timer.stop()
        self.proc_mgr.stop_all()
        self.ros.shutdown()
        event.accept()


def main() -> None:
    signal.signal(signal.SIGINT, signal.SIG_DFL)
    app = QApplication(sys.argv)
    win = SapsArmGuiWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
