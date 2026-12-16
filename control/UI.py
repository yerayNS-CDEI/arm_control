#!/usr/bin/env python3
import html
import json
import math
import sys
import os
import shlex
import subprocess
import signal
import socket
import re
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from PyQt5.QtWidgets import *
from PyQt5.QtCore import QEvent, QTimer, QProcess, QProcessEnvironment, Qt, QPointF, QRectF
from PyQt5.QtGui import (
    QFontMetrics, QIcon, QPixmap, QPalette, QColor, QIntValidator,
    QBrush, QFont, QPainter, QPainterPath, QPen, QPolygonF, QTextCursor, QTextFormat,
)
from PyQt5.QtWidgets import QApplication
from ament_index_python.packages import get_package_share_directory
from UI_utils.qtermwidget_wrapper import QTermWidget
from UI_utils import localization_monitor
from UI_utils.map_view import MapView
from UI_utils import fsm_problems
from UI_utils.multi_robot_sim_tab import MultiRobotSimTab, POKEYE_SETUP
try:
    # Process lookups limited to one robot (navi-wall, shared with the FSM):
    # two simulated robots can share this computer (Multi-Robot Sim tab).
    from navi_wall_launcher import procs as launcher_procs
except ImportError:
    launcher_procs = None
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from std_srvs.srv import Trigger
from std_msgs.msg import Bool, Empty, Float32MultiArray, Float64MultiArray, String
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from ur_msgs.msg import IOStates
from ur_msgs.srv import SetIO
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

def _detect_system_dark():
    """Return True if the GNOME/Ubuntu system colour-scheme is set to dark."""
    try:
        out = subprocess.run(
            ['gsettings', 'get', 'org.gnome.desktop.interface', 'color-scheme'],
            capture_output=True, text=True, timeout=2
        ).stdout
        return 'dark' in out.lower()
    except Exception:
        return False

def _make_dark_palette():
    p = QPalette()
    c = QColor
    p.setColor(QPalette.Window,          c('#1c2128'))
    p.setColor(QPalette.WindowText,      c('#cdd9e5'))
    p.setColor(QPalette.Base,            c('#2d333b'))
    p.setColor(QPalette.AlternateBase,   c('#22272e'))
    p.setColor(QPalette.ToolTipBase,     c('#2d333b'))
    p.setColor(QPalette.ToolTipText,     c('#cdd9e5'))
    p.setColor(QPalette.Text,            c('#cdd9e5'))
    p.setColor(QPalette.Button,          c('#2d333b'))
    p.setColor(QPalette.ButtonText,      c('#cdd9e5'))
    p.setColor(QPalette.BrightText,      c('#ffffff'))
    p.setColor(QPalette.Link,            c('#539bf5'))
    p.setColor(QPalette.Highlight,       c('#1f6feb'))
    p.setColor(QPalette.HighlightedText, c('#ffffff'))
    p.setColor(QPalette.Disabled, QPalette.WindowText, c('#768390'))
    p.setColor(QPalette.Disabled, QPalette.Text,       c('#768390'))
    p.setColor(QPalette.Disabled, QPalette.ButtonText, c('#768390'))
    p.setColor(QPalette.Disabled, QPalette.Base,       c('#22272e'))
    p.setColor(QPalette.Disabled, QPalette.Button,     c('#22272e'))
    return p


# Jetson/PC2 split: task_planner_fsm's process_launcher, running on PC2, starts
# the perception half of the stacks (stack:=perception) for this computer and
# publishes their console output on <launcher>/output.
PC2_LAUNCHER = '/process_launcher'
# The launches the FSM runs (partly) on PC2: task_planner_fsm's proc_utils.PLACEMENT.
FSM_PC2_KEYS = ('mapping', 'nav_sim', 'explore')
# Stop FSM waits this long for the FSM's own split teardown: rtabmap's save on
# PC2 (the FSM allows it 180 s) and the remote stops of its launches.
FSM_SPLIT_STOP_TIMEOUT_S = 300.0


# ── FSM graph view ──
# Python port of the task_planner_fsm RViz panel's graph
# (task_planner_fsm_rviz_panel/src/fsm_panel.cpp). Node positions and groups
# come from fsm_node's /fsm/graph payload (task_planner_fsm/telemetry.py), so
# only the drawing lives here; keep the edge routing in step with the panel.

_FSM_NODE_W = 220.0
_FSM_NODE_H = 92.0
_FSM_OBSTACLE_MARGIN = 8.0
_FSM_EDGE_COLOR = '#8b949e'
_FSM_EDGE_ACTIVE_COLOR = '#2ea043'


def _fsm_group_color(group):
    return QColor({
        'phase_1': '#DDEAF7',
        'phase_2': '#E2F4E7',
        'terminal': '#F1E3E3',
    }.get(group, '#EEE9DD'))


def _fsm_ellipse_boundary_point(center, rx, ry, target):
    dx = target.x() - center.x()
    dy = target.y() - center.y()
    denom = math.sqrt((dx * dx) / (rx * rx) + (dy * dy) / (ry * ry))
    if denom < 1e-6:
        return QPointF(center)
    return QPointF(center.x() + dx / denom, center.y() + dy / denom)


def _fsm_unit(v):
    length = math.hypot(v.x(), v.y())
    if length < 1e-6:
        return QPointF(0.0, 0.0)
    return QPointF(v.x() / length, v.y() / length)


def _fsm_path_clear(path, obstacles, samples=64):
    """True when no obstacle rectangle contains a sampled point of the path."""
    for i in range(samples + 1):
        point = path.pointAtPercent(i / samples)
        for rect in obstacles:
            if rect.contains(point):
                return False
    return True


def _fsm_edge_path(from_center, to_center, rx, ry, obstacles):
    """Straight edge when it clears every other node, else the first bowed
    curve (both sides, growing offset) that does; a self-transition is a loop
    above the node."""
    if math.hypot(to_center.x() - from_center.x(), to_center.y() - from_center.y()) < 1e-6:
        top = QPointF(from_center.x(), from_center.y() - ry)
        loop = QPainterPath(top + QPointF(-18.0, 0.0))
        loop.cubicTo(
            from_center + QPointF(-70.0, -ry - 80.0),
            from_center + QPointF(70.0, -ry - 80.0),
            top + QPointF(18.0, 0.0))
        return loop

    straight = QPainterPath(_fsm_ellipse_boundary_point(from_center, rx, ry, to_center))
    straight.lineTo(_fsm_ellipse_boundary_point(to_center, rx, ry, from_center))
    if _fsm_path_clear(straight, obstacles):
        return straight

    chord = to_center - from_center
    direction = _fsm_unit(chord)
    normal = QPointF(-direction.y(), direction.x())
    for offset in range(80, 681, 20):
        for side in (1.0, -1.0):
            bulge = normal * (side * offset)
            start = _fsm_ellipse_boundary_point(from_center, rx, ry, from_center + bulge)
            end = _fsm_ellipse_boundary_point(to_center, rx, ry, to_center + bulge)
            curve = QPainterPath(start)
            curve.cubicTo(start + chord * 0.25 + bulge, end - chord * 0.25 + bulge, end)
            if _fsm_path_clear(curve, obstacles):
                return curve
    return straight


def _fsm_arrow_head(path):
    tip = path.pointAtPercent(1.0)
    direction = _fsm_unit(tip - path.pointAtPercent(0.94))
    if direction.isNull():
        direction = QPointF(1.0, 0.0)
    normal = QPointF(-direction.y(), direction.x())
    base = tip - direction * 15.0
    return QPolygonF([tip, base + normal * 7.0, base - normal * 7.0])


class _SortableTreeItem(QTreeWidgetItem):
    """Sorts by the Qt.UserRole value of a column when it has one (times and
    counts), by the text otherwise."""

    def __lt__(self, other):
        column = self.treeWidget().sortColumn() if self.treeWidget() else 0
        mine, theirs = self.data(column, Qt.UserRole), other.data(column, Qt.UserRole)
        if mine is not None and theirs is not None:
            return mine < theirs
        return self.text(column) < other.text(column)


class ActivityTabBar(QTabBar):
    """Tab bar that fills a tab with the started-button green while something
    started from it still runs, so it shows from any other tab."""

    ACTIVE_COLOR = QColor('#4CAF50')

    def __init__(self, parent=None):
        super().__init__(parent)
        self._active = frozenset()

    def set_active_tabs(self, indices):
        indices = frozenset(indices)
        if indices != self._active:
            self._active = indices
            self.update()

    def paintEvent(self, event):
        if not self._active:
            super().paintEvent(event)
            return
        painter = QStylePainter(self)
        current = self.currentIndex()
        # The selected tab is drawn last, over its neighbours, as QTabBar does.
        order = [i for i in range(self.count()) if i != current]
        if current >= 0:
            order.append(current)
        for index in order:
            option = QStyleOptionTab()
            self.initStyleOption(option, index)
            if index not in self._active:
                painter.drawControl(QStyle.CE_TabBarTab, option)
                continue
            painter.drawControl(QStyle.CE_TabBarTabShape, option)
            painter.fillRect(option.rect.adjusted(2, 2, -2, 0), self.ACTIVE_COLOR)
            option.palette.setColor(QPalette.WindowText, Qt.white)
            option.palette.setColor(QPalette.ButtonText, Qt.white)
            painter.drawControl(QStyle.CE_TabBarTabLabel, option)


class FsmGraphView(QGraphicsView):
    """Zoomable FSM graph: the current state in green (red for Error), the
    last transition's endpoints in amber and its edge highlighted."""

    def __init__(self, parent=None):
        self._scene = QGraphicsScene()
        super().__init__(self._scene, parent)
        self.setRenderHint(QPainter.Antialiasing, True)
        self.setDragMode(QGraphicsView.ScrollHandDrag)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setResizeAnchor(QGraphicsView.AnchorUnderMouse)
        self._payload = None
        self._nodes = {}   # state id -> (ellipse item, group)
        self._edges = []   # (from, to, path item, arrow item)
        self._current = ''
        self._last_from = ''
        self._last_to = ''
        # The graph usually arrives while its (Viz) tab is hidden, when the
        # view does not have its real size yet: fit once it is shown.
        self._fit_pending = False

    def showEvent(self, event):
        super().showEvent(event)
        if self._fit_pending:
            self.fit()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self._fit_pending and self.isVisible():
            self.fit()

    def wheelEvent(self, event):
        delta = event.angleDelta().y()
        if delta == 0:
            super().wheelEvent(event)
            return
        self.zoom(1.15 if delta > 0 else 1.0 / 1.15)
        event.accept()

    def zoom(self, factor):
        self.scale(factor, factor)

    def fit(self):
        self._fit_pending = not self.isVisible()
        self.resetTransform()
        self.fitInView(self._scene.sceneRect(), Qt.KeepAspectRatio)

    def set_graph(self, payload):
        """Rebuild the scene from a parsed /fsm/graph payload."""
        # The graph is latched and republished on every restart; skip the
        # (Python-slow) edge routing when nothing changed.
        if payload == self._payload:
            return
        self._payload = payload
        self._scene.clear()
        self._nodes = {}
        self._edges = []

        rx, ry = _FSM_NODE_W / 2.0, _FSM_NODE_H / 2.0
        label_font = QFont('Sans Serif', 12, QFont.Bold)
        for state in payload.get('states', []):
            state_id = state.get('id', '')
            if not state_id:
                continue
            x = float(state.get('x', 0.0))
            y = float(state.get('y', 0.0))
            group = state.get('group', '')
            ellipse = self._scene.addEllipse(
                QRectF(x, y, _FSM_NODE_W, _FSM_NODE_H),
                QPen(QColor('#56616F'), 1.5), QBrush(_fsm_group_color(group)))
            ellipse.setZValue(1.0)
            text = self._scene.addSimpleText(state.get('label', state_id), label_font)
            text.setBrush(QBrush(Qt.black))
            bounds = text.boundingRect()
            text.setPos(x + (_FSM_NODE_W - bounds.width()) / 2.0,
                        y + (_FSM_NODE_H - bounds.height()) / 2.0)
            text.setZValue(2.0)
            self._nodes[state_id] = (ellipse, group)

        m = _FSM_OBSTACLE_MARGIN
        for edge in payload.get('edges', []):
            src, dst = edge.get('from', ''), edge.get('to', '')
            if src not in self._nodes or dst not in self._nodes:
                continue
            # Every node except this edge's own endpoints is an obstacle.
            obstacles = [
                item.rect().adjusted(-m, -m, m, m)
                for state_id, (item, _) in self._nodes.items()
                if state_id not in (src, dst)
            ]
            path = _fsm_edge_path(
                self._nodes[src][0].rect().center(), self._nodes[dst][0].rect().center(),
                rx, ry, obstacles)
            pen = QPen(QColor(_FSM_EDGE_COLOR), 1.5)
            path_item = self._scene.addPath(path, pen)
            path_item.setZValue(0.0)
            arrow_item = self._scene.addPolygon(
                _fsm_arrow_head(path), pen, QBrush(QColor(_FSM_EDGE_COLOR)))
            arrow_item.setZValue(0.5)
            self._edges.append((src, dst, path_item, arrow_item))

        self._scene.setSceneRect(self._scene.itemsBoundingRect().adjusted(-80.0, -80.0, 80.0, 80.0))
        self._restyle()
        self.fit()

    def set_highlight(self, current, last_from, last_to):
        self._current = current or ''
        self._last_from = last_from or ''
        self._last_to = last_to or ''
        self._restyle()

    def _restyle(self):
        for state_id, (item, group) in self._nodes.items():
            fill, border, width = _fsm_group_color(group), QColor('#56616F'), 1.5
            if state_id == self._current:
                if state_id == 'Error':
                    fill, border = QColor('#F3B4B4'), QColor('#9D2323')
                else:
                    fill, border = QColor('#84D39A'), QColor('#1E6F43')
                width = 3.0
            elif state_id in (self._last_from, self._last_to):
                fill, border, width = QColor('#F6E2A1'), QColor('#8C6A12'), 2.0
            item.setBrush(QBrush(fill))
            item.setPen(QPen(border, width))

        for src, dst, path_item, arrow_item in self._edges:
            active = (src == self._last_from and dst == self._last_to)
            color = QColor(_FSM_EDGE_ACTIVE_COLOR if active else _FSM_EDGE_COLOR)
            pen = QPen(color, 3.0 if active else 1.5)
            path_item.setPen(pen)
            arrow_item.setPen(pen)
            arrow_item.setBrush(QBrush(color))


class RobotControlUI(QMainWindow):
    def __init__(self):
        super().__init__()
        self._dark_theme = _detect_system_dark()
 
        # Initialize ROS only if not already initialized
        if not rclpy.ok():
            rclpy.init()
            
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
 
        self.node = rclpy.create_node('robot_control_ui')
        self.emergency_stop_publisher = self.node.create_publisher(Bool, '/emergency_stop', qos)
        self.distance_sensor_publisher = self.node.create_publisher(Float32MultiArray, '/arm/distance_sensors', 10)
        self.emergency_stop_subscriber = self.node.create_subscription(Bool, '/emergency_stop', self._on_emergency_stop_state, qos)
        # Persistent publishers for emergency stop topics (keyed by topic name), created on demand
        self._emergency_stop_publishers = {}
        self.arm_joint_names = [
            'arm_shoulder_pan_joint',
            'arm_shoulder_lift_joint',
            'arm_elbow_joint',
            'arm_wrist_1_joint',
            'arm_wrist_2_joint',
            'arm_wrist_3_joint',
        ]
        self.arm_joint_limits = {
            'arm_shoulder_pan_joint': (-6.28, 6.28),
            'arm_shoulder_lift_joint': (-6.28, 6.28),
            'arm_elbow_joint': (-6.28, 6.28),
            'arm_wrist_1_joint': (-6.28, 6.28),
            'arm_wrist_2_joint': (-6.28, 6.28),
            'arm_wrist_3_joint': (-6.28, 6.28),
        }
        self.joint_state_subscriber = self.node.create_subscription(
            JointState,
            '/joint_states',
            lambda msg: self._on_joint_states(msg, '/joint_states'),
            10,
        )
        self.arm_joint_state_subscriber = self.node.create_subscription(
            JointState,
            '/arm/joint_states',
            lambda msg: self._on_joint_states(msg, '/arm/joint_states'),
            10,
        )

        # Latched parking-active flag from the base controller. Used to wait for the
        # chassis-parking maneuver to finish before shutting down the base robot.
        self._parking_active = False
        parking_active_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.parking_active_subscriber = self.node.create_subscription(
            Bool,
            '/sim_controller/parking_active',
            self._on_parking_active,
            parking_active_qos,
        )

        # Track processes and their associated buttons
        self.process_map = {}
        self.button_map = {}
 
        # Store cleared status text for restore functionality
        self.cleared_status_backup = None
        self.base_cleared_status_backup = None
        self.gpr_cleared_status_backup = None
        self.fsm_cleared_status_backup = None

        # FSM processes
        self.fsm_launch_process = None
        self.fsm_node_process = None

        # FSM restart (fsm_node's /fsm/restart). The current state comes from
        # /fsm/current_state (latched, republished every tick); the button is
        # only live while the node sits in Error or Finished.
        self._fsm_current_state = None
        self._fsm_restart_pending = False
        fsm_state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.fsm_current_state_subscriber = self.node.create_subscription(
            String, '/fsm/current_state', self._on_fsm_current_state, fsm_state_qos)
        self.fsm_restart_publisher = self.node.create_publisher(String, '/fsm/restart', 10)
        # FSM skip (fsm_node's /fsm/skip): leave the running state now and jump
        # to a later one. Only live while the FSM is running (not Error/Finished).
        self._fsm_skip_pending = False
        self.fsm_skip_publisher = self.node.create_publisher(String, '/fsm/skip', 10)
        # Viz tab goals, same topic as RViz's "2D Goal Pose" (bt_navigator follows it).
        self.nav_goal_publisher = self.node.create_publisher(PoseStamped, '/goal_pose', 10)
        # Viz tab "2D Pose Estimate": same topic as RViz's tool in navigation.rviz.
        # The pose is that of the frame RTAB-Map tracks (turret_footprint in omni,
        # on the turret axis and facing the turret's heading), as the Viz tab
        # draws the robot.
        self.initial_pose_publisher = self.node.create_publisher(
            PoseWithCovarianceStamped, '/rtabmap/initialpose', 10)
        self._map_pick_target = None    # 'goal' or 'pose' while a Viz pick button is on

        # FSM telemetry (same /fsm/* JSON topics as the RViz FsmPanel). Status
        # and graph are latched like the current state; transitions are not.
        self._fsm_status = {}
        self._fsm_transition = None  # (from, to, reason)
        # (last transition, summary) label pairs: FSM tab status box and Viz tab.
        self.fsm_transition_summary_labels = []
        self.fsm_status_subscriber = self.node.create_subscription(
            String, '/fsm/status', self._on_fsm_status, fsm_state_qos)
        self.fsm_graph_subscriber = self.node.create_subscription(
            String, '/fsm/graph', self._on_fsm_graph, fsm_state_qos)
        self.fsm_transition_subscriber = self.node.create_subscription(
            String, '/fsm/transition', self._on_fsm_transition,
            QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE))

        # Jetson/PC2 split. The launcher's service clients are created on first
        # use; _pc2_keys maps a manual launch (process_map key) to the key its
        # perception half runs under on PC2. _pc2_only holds the launches that
        # run wholly on PC2 (Nav2, Exploration), which have no process_map
        # entry: process key -> (PC2 key, button, name).
        self._pc2_clients = {}
        self._pc2_keys = {}
        self._pc2_only = {}
        self._pc2_status_pending = set()
        self.pc2_output_subscriber = self.node.create_subscription(
            String, f'{PC2_LAUNCHER}/output', self._on_pc2_output,
            QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))

        # RTAB-Map localization health (replaces watching RViz). Runs on its
        # own executor thread; the indicators are repainted by a 2 Hz timer.
        self.localization_monitor = localization_monitor.LocalizationMonitor()
        self.localization_indicators = []

        # FSM log buffer (html, plain_text, add_newline) for filter rebuilds
        self.fsm_log_entries = []
        self.fsm_log_backup = []

        # Problems panel (FSM tab): the failure cards from /fsm/event retry and
        # error events, and the errors/warnings ErrorWatcher picks out of the
        # FSM output. Logic in UI_utils/fsm_problems.py.
        self.fsm_error_watcher = fsm_problems.ErrorWatcher()
        self.fsm_failure_cards = []
        self._fsm_expanded_cards = set()
        self._fsm_problem_items = {}  # ErrorWatcher entry key -> tree item
        self._fsm_problems_dirty = False
        self.fsm_event_subscriber = self.node.create_subscription(
            String, '/fsm/event', self._on_fsm_event,
            QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
        
        # Store process list for kill functionality
        self.current_process_list = []
        self.ps_output_accumulator = ""
        
        # Emergency stop UI state
        self.emergency_stop_active = False
        self.freedrive_active = False
        self.freedrive_transition_in_progress = False
        self.freedrive_transition_target_active = False
        self.freedrive_trajectory_controller = None
        self.freedrive_controller_manager = '/controller_manager'
 
        # Robot dashboard connection
        self.robot_socket = None
        self.robot_host = '192.168.56.101'
        self.robot_port = 29999
 
        # Action client for canceling trajectory goals
        self.action_client = ActionClient(
            self.node, 
            FollowJointTrajectory, 
            '/arm/joint_trajectory_controller/follow_joint_trajectory'
        )
        self.current_goal_handle = None
 
        self.setWindowTitle("Robot Control Panel")
        self.setGeometry(100, 100, 1200, 700)
 
        # Set window icon
        try:
            pkg_share = get_package_share_directory('arm_control')
            icon_path = os.path.join(pkg_share, 'resource', 'robot_icon.png')
            if os.path.exists(icon_path):
                self.setWindowIcon(QIcon(icon_path))
        except Exception:
            # Fallback to source directory if package not found
            icon_path = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'resource', 'robot_icon.png')
            if os.path.exists(icon_path):
                self.setWindowIcon(QIcon(icon_path))
 
        # Central widget
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)
 
        # Theme toggle button
        theme_bar = QHBoxLayout()
        theme_bar.addStretch()
        self.btn_theme_toggle = QPushButton("☀ Light Theme")
        self.btn_theme_toggle.setFixedWidth(120)
        self.btn_theme_toggle.clicked.connect(self._toggle_theme)
        theme_bar.addWidget(self.btn_theme_toggle)
        main_layout.addLayout(theme_bar)

        # Create tab widget for Arm Control and Base Control
        tabs = QTabWidget()
        # Set before any addTab: QTabWidget only accepts a new tab bar while empty.
        tabs.setTabBar(ActivityTabBar())
        main_layout.addWidget(tabs)

        self.tabs = tabs
        self.gpr_request_groups = self._build_gpr_request_groups()
        self.gpr_group_combos = {}
        self.gpr_request_processes = {}
        # Generic per-widget log buffers and filter inputs
        self.tab_log_entries: dict = {}   # id(widget) -> list of (html, plain_text, add_newline)
        self.tab_log_backups: dict = {}   # id(widget) -> backup list for clear/restore
        self.tab_filter_inputs: dict = {} # id(widget) -> QLineEdit
        # ===== ARM CONTROL TAB =====
        arm_tab = QWidget()
        arm_tab_layout = QVBoxLayout(arm_tab)
 
        # Simulation parameter selector (at top)
        arm_sim_param_layout = QHBoxLayout()
        arm_sim_param_layout.addWidget(QLabel("Simulation Mode:"))
        self.arm_sim_mode_combo = QComboBox()
        self.arm_sim_mode_combo.addItems(['false', 'true'])
        self.arm_sim_mode_combo.currentTextChanged.connect(self._update_init_box_state)
        self.arm_sim_mode_combo.currentTextChanged.connect(self._update_headless_visibility)
        self.arm_sim_mode_combo.currentTextChanged.connect(self._update_arm_planner_constraints)
        arm_sim_param_layout.addWidget(self.arm_sim_mode_combo)
        arm_sim_param_layout.addWidget(QLabel("Planner Backend:"))
        self.arm_planner_backend_combo = QComboBox()
        self.arm_planner_backend_combo.addItems(['moveit', 'legacy'])
        self.arm_planner_backend_combo.setCurrentText('legacy')
        self.arm_planner_backend_combo.currentTextChanged.connect(self._update_arm_planner_constraints)
        arm_sim_param_layout.addWidget(self.arm_planner_backend_combo)
        self.arm_moveit_pipeline_label = QLabel("MoveIt Pipeline:")
        arm_sim_param_layout.addWidget(self.arm_moveit_pipeline_label)
        self.arm_moveit_pipeline_combo = QComboBox()
        self.arm_moveit_pipeline_combo.addItems(['pilz_industrial_motion_planner', 'move_group'])
        self.arm_moveit_pipeline_combo.setCurrentText('pilz_industrial_motion_planner')
        self.arm_moveit_pipeline_combo.currentTextChanged.connect(
            self._update_moveit_option_visibility
        )
        arm_sim_param_layout.addWidget(self.arm_moveit_pipeline_combo)
        self.arm_moveit_planner_id_label = QLabel("Planner ID:")
        arm_sim_param_layout.addWidget(self.arm_moveit_planner_id_label)
        self.arm_moveit_planner_id_combo = QComboBox()
        self.arm_moveit_planner_id_combo.addItems(['PTP', 'LIN'])
        self.arm_moveit_planner_id_combo.setCurrentText('PTP')
        arm_sim_param_layout.addWidget(self.arm_moveit_planner_id_combo)
        self.arm_hybrid_sim_label = QLabel("URsim:")
        arm_sim_param_layout.addWidget(self.arm_hybrid_sim_label)
        self.arm_hybrid_sim_combo = QComboBox()
        self.arm_hybrid_sim_combo.addItems(['false', 'true'])
        self.arm_hybrid_sim_combo.setCurrentText('true')
        self.arm_hybrid_sim_combo.currentTextChanged.connect(self._update_init_box_state)
        self.arm_hybrid_sim_combo.currentTextChanged.connect(self._update_arm_planner_constraints)
        arm_sim_param_layout.addWidget(self.arm_hybrid_sim_combo)
        self.arm_moveit_status_label = QLabel("")
        self.arm_moveit_status_label.setStyleSheet("color: #0066cc; font-style: italic;")
        arm_sim_param_layout.addWidget(self.arm_moveit_status_label)
        arm_sim_param_layout.addStretch()
        arm_tab_layout.addLayout(arm_sim_param_layout)
        
        # Horizontal layout for three boxes side by side
        boxes_layout = QHBoxLayout()
        arm_tab_layout.addLayout(boxes_layout)
        
        # Control Box
        control_box = QGroupBox("Control")
        control_layout = QVBoxLayout()
        control_box.setLayout(control_layout)
 
        # Launch General button
        control_layout.addWidget(QLabel("System Control:"))
        self.btn_general_launch = QPushButton("Start Arm")
        self.btn_general_launch.clicked.connect(self.toggle_arm_launch)
        self.btn_general_launch.setToolTip("robot_ip=192.168.56.101 when URsim=true, else 192.168.1.102")
        control_layout.addWidget(self.btn_general_launch)
 
        # RQT Joint Controller button
        self.btn_rqt_controller = QPushButton("Launch RQT Joint Controller")
        self.btn_rqt_controller.clicked.connect(self.toggle_rqt_controller)
        self.btn_rqt_controller.setToolTip("ros2 run rqt_joint_trajectory_controller rqt_joint_trajectory_controller --force-discover --ros-args -r __ns:=/arm\n(Requires General Launch to be running)")
        control_layout.addWidget(self.btn_rqt_controller)
 
        # Dropdown for position selection
        control_layout.addWidget(QLabel("Select Position:"))
        position_sender_layout = QHBoxLayout()
        self.position_names = [
            'custom', 'folded', 'unfolded', 'up', 'down', 'front',
            'left', 'right', 'one', 'two', 'three', 'four', 'five',
            'six', 'p1', 'initial', 'under', 'under1', 'under2'
        ]
        # Full Robot tab additionally exposes the FSM named poses so they can be
        # commanded manually without running the FSM.
        self.full_control_position_names = self.position_names + [
            'unfolded_fsm', 'unfolded_fsm_xpol', 'folded_fsm', 'object_id_fsm'
        ]
        self.position_dropdown = QComboBox()
        self.position_dropdown.addItems(self.position_names)
        position_sender_layout.addWidget(self.position_dropdown)
 
        btn_send_position = QPushButton("Send Position")
        btn_send_position.clicked.connect(self.send_position_command)
        btn_send_position.setToolTip("Uses /send_position for the Arm Control launch")
        position_sender_layout.addWidget(btn_send_position)
        control_layout.addLayout(position_sender_layout)
 
        # Reset Planner button
        self.btn_arm_reset_planner = QPushButton("Reset Planner")
        self.btn_arm_reset_planner.clicked.connect(self.reset_planner_arm)
        self.btn_arm_reset_planner.setToolTip('ros2 topic pub --once /planner/reset std_msgs/msg/Bool "{data: true}"')
        control_layout.addWidget(self.btn_arm_reset_planner)

        self.btn_arm_reset_octomap = QPushButton("Reset Octomap")
        self.btn_arm_reset_octomap.clicked.connect(self.reset_octomap_arm)
        self.btn_arm_reset_octomap.setToolTip('ros2 service call /octomap_server/reset std_srvs/srv/Empty "{}"')
        control_layout.addWidget(self.btn_arm_reset_octomap)
 
        # List Controllers button
        btn_list_controllers = QPushButton("List Controllers")
        btn_list_controllers.clicked.connect(self.list_controllers)
        btn_list_controllers.setToolTip("List controllers for all detected controller_manager nodes")
        control_layout.addWidget(btn_list_controllers)
 
        # Emergency stop button
        goal_layout = QHBoxLayout()
 
        self.btn_emergency_stop = QPushButton("EMERGENCY STOP (Click to Activate)")
        self.btn_emergency_stop.setCheckable(True)
        self.btn_emergency_stop.setStyleSheet("background-color: red; color: white; font-weight: bold;")
        self.btn_emergency_stop.clicked.connect(lambda: self.emergency_stop(context='arm'))
        self.btn_emergency_stop.setToolTip("Toggle emergency stop on /emergency_stop and cancel trajectory goals when activating")
        goal_layout.addWidget(self.btn_emergency_stop)
        control_layout.addLayout(goal_layout)
 
        control_layout.addStretch()
 
        # Initialization Box (formerly Status, now first)
        init_box = QGroupBox("Initialization")
        init_layout = QVBoxLayout()
        init_box.setLayout(init_layout)
        self.init_box = init_box
        # Status Commands
        btn_send_all_status = QPushButton("Send All Status Commands")
        btn_send_all_status.clicked.connect(lambda: self.send_all_status_commands())
        btn_send_all_status.setToolTip("Send all status commands sequentially: robotmode, safetystatus, programState, running, get loaded program, is in remote control")
        init_layout.addWidget(btn_send_all_status)

        self.arm_status_indicators = self._build_status_indicators(init_layout)

        # Control Commands
        init_layout.addWidget(QLabel("\nControl Commands:"))
        self.control_cmd_combo = QComboBox()
        self.control_cmd_combo.addItems([
            'power on',
            'power off',
            'brake release',
            'play',
            'pause',
            'shutdown',
            'stop',
            'close popup',
            'restart safety',
            'load Test_external_control.urp',
            'close safety popup',
            'unlock protective stop'
        ])
        init_layout.addWidget(self.control_cmd_combo)

        btn_send_control = QPushButton("Send Control Command")
        btn_send_control.clicked.connect(lambda: self.send_control_command())
        init_layout.addWidget(btn_send_control)

        init_layout.addWidget(QLabel("Freedrive Mode:"))
        self.btn_arm_freedrive = QPushButton("Start Freedrive")
        self.btn_arm_freedrive.clicked.connect(lambda: self.toggle_freedrive(context='arm'))
        self.btn_arm_freedrive.setToolTip(
            "Start freedrive with controller switch + keepalive publisher. "
            "Click again to stop freedrive and restore joint_trajectory_controller."
        )
        init_layout.addWidget(self.btn_arm_freedrive)

        init_layout.addWidget(QLabel("Robot Screen:"))
        self.btn_arm_vnc = QPushButton("Start Robot Screen")
        self.btn_arm_vnc.clicked.connect(lambda: self.toggle_vnc_viewer(context='arm'))
        self.btn_arm_vnc.setToolTip(
            "vncviewer 192.168.1.102\n"
            "Shows the teach pendant screen. Only available when simulation=false."
        )
        init_layout.addWidget(self.btn_arm_vnc)

        init_layout.addStretch()
        boxes_layout.addWidget(init_box)
 
        # Control Box (now second)
        boxes_layout.addWidget(control_box)
 
        # Sensors Box
        sensors_box = QGroupBox("Sensors")
        sensors_layout = QVBoxLayout()
        sensors_box.setLayout(sensors_layout)
 
        # Arduino sensor node button
        self.btn_arduino_sensors = QPushButton("Start Distance Sensors")
        self.btn_arduino_sensors.clicked.connect(self.toggle_arduino_sensors)
        self.btn_arduino_sensors.setToolTip("ros2 run arm_control arduino_sensors")
        sensors_layout.addWidget(self.btn_arduino_sensors)
 
        # Sensors orientation node button
        self.btn_align_ee_to_wall = QPushButton("Start Align EE to Wall")
        self.btn_align_ee_to_wall.clicked.connect(self.toggle_align_ee_to_wall)
        self.btn_align_ee_to_wall.setToolTip("ros2 run arm_control align_ee_to_wall")
        sensors_layout.addWidget(self.btn_align_ee_to_wall)
 
        sensors_layout.addStretch()
        boxes_layout.addWidget(sensors_box)
 
        # Live Joint Monitor and Status for Arm Control tab (side by side)
        arm_terminal_status_layout = QHBoxLayout()

        # Left side: Live joint position monitor (read-only)
        arm_joint_monitor = QGroupBox("Live Arm Joint Positions (rad)")
        arm_joint_monitor_layout = QVBoxLayout()
        arm_joint_monitor.setLayout(arm_joint_monitor_layout)
        self.arm_control_joint_sliders = []
        self.arm_control_joint_value_labels = []

        for joint_name in self.arm_joint_names:
            joint_row = QHBoxLayout()

            label = QLabel(f"{joint_name}:")
            label.setMinimumWidth(150)
            joint_row.addWidget(label)

            min_limit, max_limit = self.arm_joint_limits[joint_name]
            slider = QSlider(Qt.Horizontal)
            slider.setRange(int(min_limit * 100), int(max_limit * 100))
            slider.setValue(0)
            slider.setTickPosition(QSlider.TicksBelow)
            slider.setTickInterval(100)
            slider.setEnabled(False)
            joint_row.addWidget(slider)

            value_label = QLabel("0.000 rad")
            value_label.setMinimumWidth(95)
            joint_row.addWidget(value_label)

            self.arm_control_joint_sliders.append(slider)
            self.arm_control_joint_value_labels.append(value_label)
            arm_joint_monitor_layout.addLayout(joint_row)

        arm_joint_monitor_layout.addStretch()
        arm_terminal_status_layout.addWidget(arm_joint_monitor)
        
        # Right side: Status display
        self.status_text = QTextEdit()
        self.status_text.setReadOnly(True)
        self.status_text.setAcceptRichText(True)
        self.status_text.setStyleSheet("background-color: #22272e; color: #adbac7; border: 1px solid #444c56; font-family: 'Courier New', monospace; white-space: pre;")
        
        # Set tab stops to 8 characters (standard terminal width)
        from PyQt5.QtGui import QFontMetrics
        font_metrics = QFontMetrics(self.status_text.font())
        tab_width = font_metrics.horizontalAdvance(' ') * 8
        self.status_text.setTabStopDistance(tab_width)
        arm_terminal_status_layout.addWidget(self.status_text)

        status_header = QHBoxLayout()
        status_header.addWidget(QLabel("Arm Control - Live Joints + Status"))
        status_header.addStretch()

        # Filter bar
        status_header.addWidget(QLabel("Filter:"))
        self.search_input = QLineEdit()
        self.search_input.setPlaceholderText("Filter output lines...")
        self.search_input.setMaximumWidth(200)
        self.search_input.textChanged.connect(lambda: self._log_apply_filter(self.status_text))
        status_header.addWidget(self.search_input)
        self.tab_filter_inputs[id(self.status_text)] = self.search_input

        self.btn_restore_status = QPushButton("Restore")
        self.btn_restore_status.clicked.connect(self.restore_status)
        self.btn_restore_status.setMaximumWidth(80)
        self.btn_restore_status.setVisible(False)
        status_header.addWidget(self.btn_restore_status)

        btn_clear_status = QPushButton("Clear")
        btn_clear_status.clicked.connect(self.clear_status)
        btn_clear_status.setMaximumWidth(80)
        status_header.addWidget(btn_clear_status)
        arm_tab_layout.addLayout(status_header)

        arm_tab_layout.addLayout(arm_terminal_status_layout)
 
        # ===== BASE CONTROL TAB =====
        base_tab = QWidget()
        base_tab_layout = QVBoxLayout(base_tab)
 
        # Horizontal layout for control boxes side by side
        base_boxes_layout = QHBoxLayout()
        base_tab_layout.addLayout(base_boxes_layout)
 
        # Simulation parameter selector (at top)
        sim_param_layout = QHBoxLayout()
        sim_param_layout.addWidget(QLabel("Simulation Mode:"))
        self.sim_mode_combo = QComboBox()
        self.sim_mode_combo.addItems(['false', 'true'])
        self.sim_mode_combo.currentTextChanged.connect(self._update_headless_visibility)
        sim_param_layout.addWidget(self.sim_mode_combo)
        sim_param_layout.addWidget(QLabel("Controller Type:"))
        self.controller_type_combo = QComboBox()
        self.controller_type_combo.addItems(['omni', 'diff'])
        sim_param_layout.addWidget(self.controller_type_combo)
        self.base_headless_label = QLabel("Headless:")
        self.base_headless_combo = QComboBox()
        self.base_headless_combo.addItems(['false', 'true'])
        self.base_headless_combo.setCurrentText('true')
        sim_param_layout.addWidget(self.base_headless_label)
        sim_param_layout.addWidget(self.base_headless_combo)
        sim_param_layout.addStretch()
        base_tab_layout.insertLayout(0, sim_param_layout)
 
        # Mapping and Localization Box
        mapping_loc_box = QGroupBox("Mapping and Localization")
        mapping_loc_layout = QVBoxLayout()
        mapping_loc_box.setLayout(mapping_loc_layout)

        self.btn_launch_base_robot = QPushButton("Launch Base Robot")
        self.btn_launch_base_robot.clicked.connect(self.toggle_base_control_launch)
        self.btn_launch_base_robot.setToolTip(
            "ros2 launch navi_wall platform.launch.py sim:=<mode> mode:=base "
            "controller_type:=<type> odom_tf_from_controller:=true "
            "publish_controller_odom_tf:=true launch_rviz:=true "
            "headless:=<true/false> [stack:=control]"
        )
        mapping_loc_layout.addWidget(self.btn_launch_base_robot)
 
        # Launch Mapping button
        self.btn_launch_mapping = QPushButton("Start Mapping")
        self.btn_launch_mapping.clicked.connect(lambda: self.toggle_mapping(controller_type_combo=self.controller_type_combo, headless_combo=self.base_headless_combo))
        self.btn_launch_mapping.setToolTip("ros2 launch navi_wall mapping_3d.launch.py sim:=<mode> mode:=base controller_type:=<type> headless:=<true/false>")
        mapping_loc_layout.addWidget(self.btn_launch_mapping)

        # Launch Localization button
        self.btn_launch_localization = QPushButton("Start Localization")
        self.btn_launch_localization.clicked.connect(lambda: self.toggle_localization(controller_type_combo=self.controller_type_combo, headless_combo=self.base_headless_combo))
        self.btn_launch_localization.setToolTip("ros2 launch navi_wall move_robot.launch.py sim:=<mode> mode:=base controller_type:=<type> headless:=<true/false>")
        mapping_loc_layout.addWidget(self.btn_launch_localization)
        self.base_pc2_check = QCheckBox("Perception on PC2")
        self.base_pc2_check.setToolTip(
            "Start Mapping/Localization with the perception half (lidars, cameras,\n"
            "rtabmap, Nav2) on PC2, through task_planner_fsm's process_launcher\n"
            "there; this computer runs the control half. In sim the camera images\n"
            "stay off (cameras:=false) so they do not flood the network.\n"
            "The robot launch button then runs stack:=control: the lidars and\n"
            "cameras are wired to PC2, so their drivers and the cloud merger run there.\n"
            "Nav2 and Exploration run wholly on PC2.")
        # On the robot the lidars and cameras are wired to PC2, not this computer.
        self.base_pc2_check.setChecked(True)
        mapping_loc_layout.addWidget(self.base_pc2_check)
 
        # View map button
        self.btn_view_map = QPushButton("View map")
        self.btn_view_map.clicked.connect(self.toggle_view_map)
        self.btn_view_map.setToolTip("rtabmap-databaseViewer rtabmap.db")
        mapping_loc_layout.addWidget(self.btn_view_map)

        self._build_localization_indicator(mapping_loc_layout)
 
        mapping_loc_layout.addStretch()
        base_boxes_layout.addWidget(mapping_loc_box)
 
        # Navigation and Exploration Box
        nav_explore_box = QGroupBox("Navigation and Exploration")
        nav_explore_layout = QVBoxLayout()
        nav_explore_box.setLayout(nav_explore_layout)
 
        # Launch Nav2 button
        self.btn_launch_nav2 = QPushButton("Launch Nav2")
        self.btn_launch_nav2.clicked.connect(lambda: self.toggle_nav2(controller_type_combo=self.controller_type_combo))
        self.btn_launch_nav2.setToolTip("ros2 launch navi_wall navigation_launch.py use_sim_time:=<mode> controller_type:=<type>")
        nav_explore_layout.addWidget(self.btn_launch_nav2)
 
        # Launch Exploration button
        self.btn_launch_exploration = QPushButton("Launch Exploration(explore_lite)")
        self.btn_launch_exploration.clicked.connect(lambda: self.toggle_exploration())
        self.btn_launch_exploration.setToolTip("ros2 run navi_wall explore --ros-args --params-file arm_control/config/explore_params.yaml")
        nav_explore_layout.addWidget(self.btn_launch_exploration)
 
        nav_explore_layout.addStretch()
        base_boxes_layout.addWidget(nav_explore_box)
 
        # Troubleshooting Box
        troubleshooting_box = QGroupBox("Troubleshooting")
        troubleshooting_layout = QVBoxLayout()
        troubleshooting_box.setLayout(troubleshooting_layout)
 
        # PS AUX button
        btn_ps_ros = QPushButton("List ROS2 Processes")
        btn_ps_ros.clicked.connect(self.run_ps_ros)
        btn_ps_ros.setToolTip("ps aux | grep -E 'ros2|robot'")
        troubleshooting_layout.addWidget(btn_ps_ros)
 
        # List Controllers button
        btn_list_base_controllers = QPushButton("List Controllers")
        btn_list_base_controllers.clicked.connect(self.run_list_base_controllers)
        btn_list_base_controllers.setToolTip("List controllers for all detected controller_manager nodes")
        troubleshooting_layout.addWidget(btn_list_base_controllers)
 
        # Launch RQT button
        self.btn_launch_rqt = QPushButton("Start RQT")
        self.btn_launch_rqt.clicked.connect(self.toggle_rqt)
        self.btn_launch_rqt.setToolTip("rqt")
        troubleshooting_layout.addWidget(self.btn_launch_rqt)
 
        troubleshooting_layout.addStretch()
        base_boxes_layout.addWidget(troubleshooting_box)
 
        # Terminal and Status for Base Control tab (side by side)
        base_terminal_status_layout = QHBoxLayout()
        
        # Left side: Terminal
        self.base_terminal = QTermWidget()
        base_terminal_status_layout.addWidget(self.base_terminal)
        
        # Right side: Status display
        self.base_status_text = QTextEdit()
        self.base_status_text.setReadOnly(True)
        self.base_status_text.setAcceptRichText(True)
        self.base_status_text.setStyleSheet("background-color: #22272e; color: #adbac7; border: 1px solid #444c56; font-family: 'Courier New', monospace; white-space: pre;")
        
        # Set tab stops to 8 characters (standard terminal width)
        from PyQt5.QtGui import QFontMetrics
        font_metrics = QFontMetrics(self.base_status_text.font())
        tab_width = font_metrics.horizontalAdvance(' ') * 8
        self.base_status_text.setTabStopDistance(tab_width)
        base_terminal_status_layout.addWidget(self.base_status_text)

        base_status_header = QHBoxLayout()
        base_status_header.addWidget(QLabel("Terminal + Status:"))
        base_status_header.addStretch()

        # Filter bar
        base_status_header.addWidget(QLabel("Filter:"))
        self.base_search_input = QLineEdit()
        self.base_search_input.setPlaceholderText("Filter output lines...")
        self.base_search_input.setMaximumWidth(200)
        self.base_search_input.textChanged.connect(lambda: self._log_apply_filter(self.base_status_text))
        base_status_header.addWidget(self.base_search_input)
        self.tab_filter_inputs[id(self.base_status_text)] = self.base_search_input

        self.btn_restore_base_status = QPushButton("Restore")
        self.btn_restore_base_status.clicked.connect(self.restore_base_status)
        self.btn_restore_base_status.setMaximumWidth(80)
        self.btn_restore_base_status.setVisible(False)
        base_status_header.addWidget(self.btn_restore_base_status)

        btn_clear_base_status = QPushButton("Clear")
        btn_clear_base_status.clicked.connect(self.clear_base_status)
        btn_clear_base_status.setMaximumWidth(80)
        base_status_header.addWidget(btn_clear_base_status)
        base_tab_layout.addLayout(base_status_header)

        base_tab_layout.addLayout(base_terminal_status_layout)
 
        tabs.addTab(base_tab, "Base Control")
        tabs.addTab(arm_tab, "Arm Control")
 
        # ===== JOINT CONTROL TAB =====
        joint_tab = QWidget()
        joint_tab_layout = QVBoxLayout(joint_tab)
        
        # Joint Control Box
        joint_control_box = QGroupBox("Joint Position Control")
        joint_control_layout = QVBoxLayout()
        joint_control_box.setLayout(joint_control_layout)
        
        joint_control_layout.addWidget(QLabel("<b>Joint Positions (radians):</b>"))
        
        # Joint names and limits in the correct order for publishing
        joint_names = self.arm_joint_names
        joint_limits = self.arm_joint_limits

        # Create sliders and input fields for each joint
        self.joint_inputs = []
        self.joint_sliders = []
        for joint_name in joint_names:
            joint_row = QHBoxLayout()
            
            # Joint label
            label = QLabel(f"{joint_name}:")
            label.setMinimumWidth(150)
            joint_row.addWidget(label)
            
            # Get limits for this joint
            min_limit, max_limit = joint_limits[joint_name]
            
            # Slider (scale by 100 to handle 2 decimal places)
            slider = QSlider()
            slider.setOrientation(1)  # Horizontal
            slider.setRange(int(min_limit * 100), int(max_limit * 100))
            slider.setValue(0)
            slider.setTickPosition(QSlider.TicksBelow)
            slider.setTickInterval(100)
            joint_row.addWidget(slider)
            
            # Input field
            input_field = QDoubleSpinBox()
            input_field.setRange(min_limit, max_limit)
            input_field.setValue(0.0)
            input_field.setDecimals(3)
            input_field.setSingleStep(0.1)
            input_field.setSuffix(" rad")
            input_field.setMaximumWidth(120)
            input_field.setEnabled(False)  # Disabled until positions are read
            joint_row.addWidget(input_field)
            
            # Connect slider and input field
            slider.valueChanged.connect(lambda val, field=input_field: field.setValue(val / 100.0))
            input_field.valueChanged.connect(lambda val, s=slider: s.setValue(int(val * 100)))
            
            # Disable slider by default for safety
            slider.setEnabled(False)
            
            self.joint_inputs.append(input_field)
            self.joint_sliders.append(slider)
            
            joint_control_layout.addLayout(joint_row)
        # Time from start input
        time_layout = QHBoxLayout()
        time_layout.addWidget(QLabel("Time from start:"))
        self.time_from_start_input = QDoubleSpinBox()
        self.time_from_start_input.setRange(0.1, 60.0)
        self.time_from_start_input.setValue(1.0)
        self.time_from_start_input.setDecimals(1)
        self.time_from_start_input.setSingleStep(0.5)
        self.time_from_start_input.setSuffix(" sec")
        time_layout.addWidget(self.time_from_start_input)
        time_layout.addStretch()
        joint_control_layout.addLayout(time_layout)
        
        # Buttons
        button_layout = QHBoxLayout()
        
        btn_read_joints = QPushButton("Read Current Joint Positions")
        btn_read_joints.clicked.connect(self.read_joint_positions)
        btn_read_joints.setToolTip("Reads /arm/joint_states only for the Full Control hybrid launch, otherwise /joint_states")
        button_layout.addWidget(btn_read_joints)
        
        self.btn_publish_joints = QPushButton("Publish Joint Trajectory")
        self.btn_publish_joints.clicked.connect(self.publish_joint_trajectory)
        self.btn_publish_joints.setToolTip("Publishes to /arm/planned_trajectory only for the Full Control hybrid launch, otherwise /planned_trajectory")
        self.btn_publish_joints.setEnabled(False)  # Disabled until positions are read
        button_layout.addWidget(self.btn_publish_joints)

        # Reset Planner button for Joint Control tab
        self.btn_joint_reset_planner = QPushButton("Reset Planner")
        self.btn_joint_reset_planner.clicked.connect(self.reset_planner_joint)
        self.btn_joint_reset_planner.setToolTip('ros2 topic pub --once /planner/reset std_msgs/msg/Bool "{data: true}"')
        button_layout.addWidget(self.btn_joint_reset_planner)

        self.btn_joint_reset_octomap = QPushButton("Reset Octomap")
        self.btn_joint_reset_octomap.clicked.connect(self.reset_octomap_joint)
        self.btn_joint_reset_octomap.setToolTip('ros2 service call /octomap_server/reset std_srvs/srv/Empty "{}"')
        button_layout.addWidget(self.btn_joint_reset_octomap)
        
        joint_control_layout.addLayout(button_layout)
        
        joint_tab_layout.addWidget(joint_control_box)
        
        # Terminal and Status for Joint Control tab (side by side)
        joint_terminal_status_layout = QHBoxLayout()
        
        # Left side: Terminal
        self.joint_terminal = QTermWidget()
        joint_terminal_status_layout.addWidget(self.joint_terminal)
        
        # Right side: Status display
        self.joint_status_text = QTextEdit()
        self.joint_status_text.setReadOnly(True)
        self.joint_status_text.setAcceptRichText(True)
        self.joint_status_text.setStyleSheet("background-color: #22272e; color: #adbac7; border: 1px solid #444c56; font-family: 'Courier New', monospace; white-space: pre;")
        
        # Set tab stops to 8 characters (standard terminal width)
        from PyQt5.QtGui import QFontMetrics
        font_metrics = QFontMetrics(self.joint_status_text.font())
        tab_width = font_metrics.horizontalAdvance(' ') * 8
        self.joint_status_text.setTabStopDistance(tab_width)
        joint_terminal_status_layout.addWidget(self.joint_status_text)
        
        joint_status_header = QHBoxLayout()
        joint_status_header.addWidget(QLabel("1:sudo apt install xterm 2:apt-get install xterm 3: sudo apt install libqtermwidget5-0"))
        joint_status_header.addStretch()
        
        btn_clear_joint_status = QPushButton("Clear")
        btn_clear_joint_status.clicked.connect(self.clear_joint_status)
        btn_clear_joint_status.setMaximumWidth(80)
        joint_status_header.addWidget(btn_clear_joint_status)
        joint_tab_layout.addLayout(joint_status_header)
        
        joint_tab_layout.addLayout(joint_terminal_status_layout)
        
        tabs.addTab(joint_tab, "Joint Control")
        # ===== FULL CONTROL TAB =====
        full_control_tab = QWidget()
        full_control_tab_layout = QVBoxLayout(full_control_tab)

        # Simulation parameter selector (at top)
        full_control_sim_param_layout = QHBoxLayout()
        full_control_sim_param_layout.addWidget(QLabel("Simulation Mode:"))
        self.full_control_sim_mode_combo = QComboBox()
        self.full_control_sim_mode_combo.addItems(['false', 'true'])
        self.full_control_sim_mode_combo.currentTextChanged.connect(self._update_full_control_sim_mode)
        full_control_sim_param_layout.addWidget(self.full_control_sim_mode_combo)
        full_control_sim_param_layout.addWidget(QLabel("Controller Type:"))
        self.full_control_controller_type_combo = QComboBox()
        self.full_control_controller_type_combo.addItems(['omni', 'diff'])
        full_control_sim_param_layout.addWidget(self.full_control_controller_type_combo)
        full_control_sim_param_layout.addWidget(QLabel("Planner Backend:"))
        self.full_control_planner_backend_combo = QComboBox()
        self.full_control_planner_backend_combo.addItems(['moveit', 'legacy'])
        self.full_control_planner_backend_combo.setCurrentText('legacy')
        self.full_control_planner_backend_combo.currentTextChanged.connect(self._update_full_control_planner_constraints)
        full_control_sim_param_layout.addWidget(self.full_control_planner_backend_combo)
        self.full_control_moveit_pipeline_label = QLabel("MoveIt Pipeline:")
        full_control_sim_param_layout.addWidget(self.full_control_moveit_pipeline_label)
        self.full_control_moveit_pipeline_combo = QComboBox()
        self.full_control_moveit_pipeline_combo.addItems(['pilz_industrial_motion_planner', 'move_group'])
        self.full_control_moveit_pipeline_combo.setCurrentText('pilz_industrial_motion_planner')
        self.full_control_moveit_pipeline_combo.currentTextChanged.connect(
            self._update_moveit_option_visibility
        )
        full_control_sim_param_layout.addWidget(self.full_control_moveit_pipeline_combo)
        self.full_control_moveit_planner_id_label = QLabel("Planner ID:")
        full_control_sim_param_layout.addWidget(self.full_control_moveit_planner_id_label)
        self.full_control_moveit_planner_id_combo = QComboBox()
        self.full_control_moveit_planner_id_combo.addItems(['PTP', 'LIN'])
        self.full_control_moveit_planner_id_combo.setCurrentText('PTP')
        full_control_sim_param_layout.addWidget(self.full_control_moveit_planner_id_combo)
        self.full_control_hybrid_sim_label = QLabel("Hybrid Sim:")
        self.full_control_hybrid_sim_combo = QComboBox()
        self.full_control_hybrid_sim_combo.addItems(['false', 'true'])
        self.full_control_hybrid_sim_combo.setCurrentText('false')
        self.full_control_hybrid_sim_combo.currentTextChanged.connect(self._on_full_control_hybrid_changed)
        full_control_sim_param_layout.addWidget(self.full_control_hybrid_sim_label)
        full_control_sim_param_layout.addWidget(self.full_control_hybrid_sim_combo)
        self.full_control_headless_label = QLabel("Headless:")
        self.full_control_headless_combo = QComboBox()
        self.full_control_headless_combo.addItems(['false', 'true'])
        self.full_control_headless_combo.setCurrentText('true')
        self.full_control_headless_combo.currentTextChanged.connect(
            self._update_full_control_launch_tooltip
        )
        full_control_sim_param_layout.addWidget(self.full_control_headless_label)
        full_control_sim_param_layout.addWidget(self.full_control_headless_combo)
        full_control_sim_param_layout.addStretch()
        full_control_tab_layout.addLayout(full_control_sim_param_layout)

        # Horizontal layout for control boxes side by side
        full_control_boxes_layout = QHBoxLayout()
        full_control_tab_layout.addLayout(full_control_boxes_layout)

        # Initialization Box (create new comboboxes for Full Control)
        full_control_init_box = QGroupBox("Robot Initialization")
        full_control_init_layout = QVBoxLayout()
        full_control_init_box.setLayout(full_control_init_layout)

        btn_full_control_send_all_status = QPushButton("Send All Status Commands")
        btn_full_control_send_all_status.clicked.connect(
            lambda: self.send_all_full_control_status_commands()
        )
        full_control_init_layout.addWidget(btn_full_control_send_all_status)

        self.full_status_indicators = self._build_status_indicators(full_control_init_layout)

        # Control commands
        full_control_init_layout.addWidget(QLabel("\nControl Commands:"))
        self.full_control_control_cmd_combo = QComboBox()
        self.full_control_control_cmd_combo.addItems([
            'power on',
            'power off',
            'brake release',
            'play',
            'pause',
            'shutdown',
            'stop',
            'close popup',
            'restart safety',
            'load Test_external_control.urp',
            'close safety popup',
            'unlock protective stop'
        ])
        full_control_init_layout.addWidget(self.full_control_control_cmd_combo)

        btn_full_control_send_control = QPushButton("Send Control Command")
        btn_full_control_send_control.clicked.connect(
            lambda: self.send_full_control_control_command()
        )
        full_control_init_layout.addWidget(btn_full_control_send_control)

        full_control_init_layout.addWidget(QLabel("Freedrive Mode:"))
        self.btn_full_control_freedrive = QPushButton("Start Freedrive")
        self.btn_full_control_freedrive.clicked.connect(
            lambda: self.toggle_freedrive(context='full')
        )
        self.btn_full_control_freedrive.setToolTip(
            "Start freedrive with controller switch + keepalive publisher. "
            "Click again to stop freedrive and restore joint_trajectory_controller."
        )
        full_control_init_layout.addWidget(self.btn_full_control_freedrive)

        full_control_init_layout.addWidget(QLabel("Robot Screen:"))
        self.btn_full_control_vnc = QPushButton("Start Robot Screen")
        self.btn_full_control_vnc.clicked.connect(lambda: self.toggle_vnc_viewer(context='full'))
        self.btn_full_control_vnc.setToolTip(
            "vncviewer 192.168.1.102\n"
            "Shows the teach pendant screen. Only available when simulation=false."
        )
        full_control_init_layout.addWidget(self.btn_full_control_vnc)

        full_control_init_layout.addStretch()
        full_control_boxes_layout.addWidget(full_control_init_box)
        self.full_control_init_box = full_control_init_box

        # Mapping, Localization, Navigation, Exploration Box
        full_control_mapping_box = QGroupBox("Mapping, Localization, Navigation, Exploration")
        full_control_mapping_layout = QVBoxLayout()
        full_control_mapping_box.setLayout(full_control_mapping_layout)

        self.btn_full_control_launch = QPushButton("Launch Full Robot")
        self.btn_full_control_launch.clicked.connect(self.toggle_full_control_launch)
        self.btn_full_control_launch.setToolTip(
            "Uses `ros2 launch navi_wall hybrid_simulation.launch.py` when "
            "`hybrid_sim=true`, otherwise `ros2 launch navi_wall "
            "oliwall_mobile_manipulator.launch.py`."
        )
        full_control_mapping_layout.addWidget(self.btn_full_control_launch)

        self.btn_full_control_mapping = QPushButton("Start Mapping")
        self.btn_full_control_mapping.clicked.connect(
            lambda: self.toggle_mapping(
                mode='full',
                button=self.btn_full_control_mapping,
                sim_combo=self.full_control_sim_mode_combo,
                controller_type_combo=self.full_control_controller_type_combo,
                headless_combo=self.full_control_headless_combo,
                hybrid_sim_combo=self.full_control_hybrid_sim_combo,
            )
        )
        self.btn_full_control_mapping.setToolTip("ros2 launch navi_wall mapping_3d.launch.py sim:=<mode> mode:=full controller_type:=<type> hybrid_sim:=<true/false> headless:=<true/false>")
        full_control_mapping_layout.addWidget(self.btn_full_control_mapping)

        self.btn_full_control_localization = QPushButton("Start Localization")
        self.btn_full_control_localization.clicked.connect(
            lambda: self.toggle_localization(
                mode='full',
                button=self.btn_full_control_localization,
                sim_combo=self.full_control_sim_mode_combo,
                controller_type_combo=self.full_control_controller_type_combo,
                headless_combo=self.full_control_headless_combo,
                hybrid_sim_combo=self.full_control_hybrid_sim_combo,
            )
        )
        self.btn_full_control_localization.setToolTip("ros2 launch navi_wall move_robot.launch.py sim:=<mode> mode:=full controller_type:=<type> hybrid_sim:=<true/false> planner_backend:=<moveit|legacy> [moveit_planning_pipeline:=<...> moveit_pose_planner_id:=<...>] headless:=<true/false>")
        full_control_mapping_layout.addWidget(self.btn_full_control_localization)
        self.full_control_pc2_check = QCheckBox("Perception on PC2")
        self.full_control_pc2_check.setToolTip(
            "Start Mapping/Localization with the perception half (lidars, cameras,\n"
            "rtabmap, Nav2) on PC2, through task_planner_fsm's process_launcher\n"
            "there; this computer runs the control half. In sim the camera images\n"
            "stay off (cameras:=false) so they do not flood the network.\n"
            "The robot launch button then runs stack:=control: the lidars and\n"
            "cameras are wired to PC2, so their drivers and the cloud merger run there.\n"
            "Nav2 and Exploration run wholly on PC2.")
        self.full_control_pc2_check.setChecked(True)
        full_control_mapping_layout.addWidget(self.full_control_pc2_check)

        self.btn_full_control_nav2 = QPushButton("Launch Nav2")
        self.btn_full_control_nav2.clicked.connect(lambda: self.toggle_nav2(mode='full', button=self.btn_full_control_nav2, sim_combo=self.full_control_sim_mode_combo, controller_type_combo=self.full_control_controller_type_combo))
        self.btn_full_control_nav2.setToolTip("ros2 launch navi_wall navigation_launch.py use_sim_time:= controller_type:=<type>")
        full_control_mapping_layout.addWidget(self.btn_full_control_nav2)

        self.btn_full_control_exploration = QPushButton("Launch Exploration (explore_lite)")
        self.btn_full_control_exploration.clicked.connect(lambda: self.toggle_exploration(mode='full', button=self.btn_full_control_exploration, sim_combo=self.full_control_sim_mode_combo))
        self.btn_full_control_exploration.setToolTip("ros2 run navi_wall explore --ros-args --params-file config/explore_params.yaml")
        full_control_mapping_layout.addWidget(self.btn_full_control_exploration)

        self._build_localization_indicator(full_control_mapping_layout)

        full_control_position_separator = QFrame()
        full_control_position_separator.setFrameShape(QFrame.HLine)
        full_control_position_separator.setFrameShadow(QFrame.Sunken)
        full_control_mapping_layout.addWidget(full_control_position_separator)

        full_control_mapping_layout.addWidget(QLabel("Select Position:"))
        full_control_position_layout = QHBoxLayout()
        self.full_control_position_dropdown = QComboBox()
        self.full_control_position_dropdown.addItems(self.full_control_position_names)
        full_control_position_layout.addWidget(self.full_control_position_dropdown)

        btn_full_control_send_position = QPushButton("Send Position")
        btn_full_control_send_position.clicked.connect(self.send_full_control_position_command)
        btn_full_control_send_position.setToolTip("Uses /arm/send_position when hybrid_sim=true, otherwise /send_position")
        full_control_position_layout.addWidget(btn_full_control_send_position)
        full_control_mapping_layout.addLayout(full_control_position_layout)

        # Reset Planner button
        self.btn_full_control_reset_planner = QPushButton("Reset Planner")
        self.btn_full_control_reset_planner.clicked.connect(self.reset_planner)
        self.btn_full_control_reset_planner.setToolTip('ros2 topic pub --once /planner/reset std_msgs/msg/Bool "{data: true}"')
        full_control_mapping_layout.addWidget(self.btn_full_control_reset_planner)

        self.btn_full_control_reset_octomap = QPushButton("Reset Octomap")
        self.btn_full_control_reset_octomap.clicked.connect(self.reset_octomap)
        self.btn_full_control_reset_octomap.setToolTip('ros2 service call /octomap_server/reset std_srvs/srv/Empty "{}"')
        full_control_mapping_layout.addWidget(self.btn_full_control_reset_octomap)

        # Emergency stop button for Full Control tab
        full_control_mapping_layout.addWidget(QLabel(""))  # Spacer
        self.btn_full_control_emergency_stop = QPushButton("EMERGENCY STOP (Click to Activate)")
        self.btn_full_control_emergency_stop.setCheckable(True)
        self.btn_full_control_emergency_stop.setStyleSheet("background-color: red; color: white; font-weight: bold;")
        self.btn_full_control_emergency_stop.clicked.connect(lambda: self.emergency_stop(context='full'))
        self.btn_full_control_emergency_stop.setToolTip("Toggle emergency stop and cancel trajectory goals when activating\nUses /arm/emergency_stop when simulation=true AND hybrid_sim=true, otherwise /emergency_stop")
        full_control_mapping_layout.addWidget(self.btn_full_control_emergency_stop)

        full_control_mapping_layout.addStretch()
        full_control_boxes_layout.addWidget(full_control_mapping_box)

        # Sensors Box (Full Control)
        full_control_sensors_box = QGroupBox("Sensors")
        full_control_sensors_layout = QVBoxLayout()
        full_control_sensors_box.setLayout(full_control_sensors_layout)

        # Set background image for sensors box using a label
        try:
            pkg_share = get_package_share_directory('arm_control')
            bg_image_path = os.path.join(pkg_share, 'resource', 'oliwall.png')
        except Exception:
            # Fallback to source directory if package not found
            bg_image_path = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'resource', 'oliwall.png')
        
        if os.path.exists(bg_image_path):
            # Create a label to hold the background image
            self.full_control_sensors_bg_label = QLabel(full_control_sensors_box)
            pixmap = QPixmap(bg_image_path)
            # Scale pixmap to fit within a reasonable size while maintaining aspect ratio
            scaled_pixmap = pixmap.scaled(250, 200, Qt.KeepAspectRatio, Qt.SmoothTransformation)
            self.full_control_sensors_bg_label.setPixmap(scaled_pixmap)
            self.full_control_sensors_bg_label.setAlignment(Qt.AlignCenter)
            self.full_control_sensors_bg_label.setScaledContents(False)
            full_control_sensors_layout.addWidget(self.full_control_sensors_bg_label)

        self.btn_full_control_align_ee = QPushButton("Start Align EE to Wall")
        self.btn_full_control_align_ee.clicked.connect(
            lambda: self.toggle_full_control_align_ee()
        )
        self.btn_full_control_align_ee.setToolTip("ros2 run arm_control align_ee_to_wall")
        full_control_sensors_layout.addWidget(self.btn_full_control_align_ee)

        full_control_sensors_layout.addStretch()
        full_control_boxes_layout.addWidget(full_control_sensors_box)

        # Troubleshooting Box (Full Control)
        full_control_troubleshooting_box = QGroupBox("Troubleshooting")
        full_control_troubleshooting_layout = QVBoxLayout()
        full_control_troubleshooting_box.setLayout(full_control_troubleshooting_layout)

        self.btn_full_control_view_map = QPushButton("View map")
        self.btn_full_control_view_map.clicked.connect(
            lambda: self.toggle_view_map(mode='full', button=self.btn_full_control_view_map)
        )
        self.btn_full_control_view_map.setToolTip("rtabmap-databaseViewer rtabmap.db")
        full_control_troubleshooting_layout.addWidget(self.btn_full_control_view_map)

        self.btn_full_control_list_controllers = QPushButton("List Controllers")
        self.btn_full_control_list_controllers.clicked.connect(self.run_list_full_controllers)
        self.btn_full_control_list_controllers.setToolTip("List controllers for all detected controller_manager nodes")
        full_control_troubleshooting_layout.addWidget(self.btn_full_control_list_controllers)

        self.btn_full_control_rqt = QPushButton("Start RQT")
        self.btn_full_control_rqt.clicked.connect(
            lambda: self.toggle_rqt(mode='full', button=self.btn_full_control_rqt)
        )
        self.btn_full_control_rqt.setToolTip("rqt")
        full_control_troubleshooting_layout.addWidget(self.btn_full_control_rqt)

        # List ROS2 Processes button
        btn_full_control_ps_ros = QPushButton("List ROS2 Processes")
        btn_full_control_ps_ros.clicked.connect(self.run_full_control_ps_ros)
        btn_full_control_ps_ros.setToolTip("ps aux | grep -E 'ros2|robot'")
        full_control_troubleshooting_layout.addWidget(btn_full_control_ps_ros)

        # ROS2 Topics Section
        full_control_troubleshooting_layout.addWidget(QLabel("\nROS2 Topics:"))
        
        # Topic selector with refresh button
        topic_selector_layout = QHBoxLayout()
        self.topics_combo = QComboBox()
        self.topics_combo.setEditable(True)  # Enable search/filtering
        self.topics_combo.setMinimumWidth(200)
        topic_selector_layout.addWidget(self.topics_combo)
        
        btn_refresh_topics = QPushButton("Refresh")
        btn_refresh_topics.clicked.connect(self.refresh_topics_list)
        btn_refresh_topics.setToolTip("Refresh available ROS2 topics")
        btn_refresh_topics.setMaximumWidth(80)
        topic_selector_layout.addWidget(btn_refresh_topics)
        full_control_troubleshooting_layout.addLayout(topic_selector_layout)
        
        # Topic action buttons
        topic_actions_layout = QHBoxLayout()
        
        btn_topic_bw = QPushButton("Bandwidth")
        btn_topic_bw.clicked.connect(self.check_topic_bandwidth)
        btn_topic_bw.setToolTip("Check topic bandwidth (ros2 topic bw)")
        topic_actions_layout.addWidget(btn_topic_bw)
        
        btn_topic_hz = QPushButton("Frequency")
        btn_topic_hz.clicked.connect(self.check_topic_frequency)
        btn_topic_hz.setToolTip("Check topic frequency (ros2 topic hz)")
        topic_actions_layout.addWidget(btn_topic_hz)
        
        btn_topic_echo = QPushButton("Echo Once")
        btn_topic_echo.clicked.connect(self.echo_topic_once)
        btn_topic_echo.setToolTip("Echo topic once (ros2 topic echo --once)")
        topic_actions_layout.addWidget(btn_topic_echo)
        
        full_control_troubleshooting_layout.addLayout(topic_actions_layout)
        
        # Topic info display area
        self.topic_info_display = QTextEdit()
        self.topic_info_display.setReadOnly(True)
        self.topic_info_display.setMaximumHeight(60)
        self.topic_info_display.setPlaceholderText("Topic bandwidth and frequency info will appear here...")
        self.topic_info_display.setStyleSheet("background-color: #f6f8fa; color: #1f2328; border: 1px solid #d0d7de; font-family: 'Courier New', monospace; padding: 4px;")
        full_control_troubleshooting_layout.addWidget(self.topic_info_display)

        # Process Kill Section
        full_control_troubleshooting_layout.addWidget(QLabel("\nProcess Management:"))
        
        # Process selector with kill button
        process_selector_layout = QHBoxLayout()
        self.process_combo = QComboBox()
        self.process_combo.setEditable(False)
        self.process_combo.setMinimumWidth(150)
        self.process_combo.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        self.process_combo.setPlaceholderText("Select process to kill...")
        process_selector_layout.addWidget(self.process_combo, 1)  # Stretch factor of 1
        
        btn_kill_process = QPushButton("Kill Process")
        btn_kill_process.clicked.connect(self.kill_selected_process)
        btn_kill_process.setToolTip("Kill the selected process using kill -9")
        btn_kill_process.setMaximumWidth(120)
        btn_kill_process.setStyleSheet("background-color: #d73a49; color: white; font-weight: bold;")
        process_selector_layout.addWidget(btn_kill_process, 0)  # No stretch
        
        btn_kill_all = QPushButton("Kill All")
        btn_kill_all.clicked.connect(self.kill_all_processes)
        btn_kill_all.setToolTip("Kill all detected processes except UI and ros2 daemon")
        btn_kill_all.setMaximumWidth(120)
        btn_kill_all.setStyleSheet("background-color: #8B0000; color: white; font-weight: bold;")
        process_selector_layout.addWidget(btn_kill_all, 0)  # No stretch
        
        full_control_troubleshooting_layout.addLayout(process_selector_layout)

        full_control_troubleshooting_layout.addStretch()
        full_control_boxes_layout.addWidget(full_control_troubleshooting_box)

        # Live Joint Monitor and Status for Full Control tab (side by side)
        full_control_terminal_status_layout = QHBoxLayout()

        # Left side: Live joint position monitor (read-only)
        full_control_joint_monitor = QGroupBox("Live Arm Joint Positions (rad)")
        full_control_joint_monitor_layout = QVBoxLayout()
        full_control_joint_monitor.setLayout(full_control_joint_monitor_layout)
        self.full_control_joint_sliders = []
        self.full_control_joint_value_labels = []

        for joint_name in self.arm_joint_names:
            joint_row = QHBoxLayout()

            label = QLabel(f"{joint_name}:")
            label.setMinimumWidth(150)
            joint_row.addWidget(label)

            min_limit, max_limit = self.arm_joint_limits[joint_name]
            slider = QSlider(Qt.Horizontal)
            slider.setRange(int(min_limit * 100), int(max_limit * 100))
            slider.setValue(0)
            slider.setTickPosition(QSlider.TicksBelow)
            slider.setTickInterval(100)
            slider.setEnabled(False)
            joint_row.addWidget(slider)

            value_label = QLabel("0.000 rad")
            value_label.setMinimumWidth(95)
            joint_row.addWidget(value_label)

            self.full_control_joint_sliders.append(slider)
            self.full_control_joint_value_labels.append(value_label)
            full_control_joint_monitor_layout.addLayout(joint_row)

        full_control_joint_monitor_layout.addStretch()
        full_control_terminal_status_layout.addWidget(full_control_joint_monitor)

        # Right side: NEW Status display for Full Control
        self.full_control_status_text = QTextEdit()
        self.full_control_status_text.setReadOnly(True)
        self.full_control_status_text.setAcceptRichText(True)
        self.full_control_status_text.setStyleSheet("background-color: #22272e; color: #adbac7; border: 1px solid #444c56; font-family: 'Courier New', monospace; white-space: pre;")

        # Set tab stops to 8 characters (standard terminal width)
        from PyQt5.QtGui import QFontMetrics
        font_metrics = QFontMetrics(self.full_control_status_text.font())
        tab_width = font_metrics.horizontalAdvance(' ') * 8
        self.full_control_status_text.setTabStopDistance(tab_width)
        full_control_terminal_status_layout.addWidget(self.full_control_status_text)

        # Status header with search functionality
        full_control_status_header = QHBoxLayout()
        full_control_status_header.addWidget(QLabel("Full Control - Live Joints + Status"))
        full_control_status_header.addStretch()

        # Filter bar for Full Control
        full_control_status_header.addWidget(QLabel("Filter:"))
        self.full_control_search_input = QLineEdit()
        self.full_control_search_input.setPlaceholderText("Filter output lines...")
        self.full_control_search_input.setMaximumWidth(200)
        self.full_control_search_input.textChanged.connect(lambda: self._log_apply_filter(self.full_control_status_text))
        full_control_status_header.addWidget(self.full_control_search_input)
        self.tab_filter_inputs[id(self.full_control_status_text)] = self.full_control_search_input

        self.btn_restore_full_control_status = QPushButton("Restore")
        self.btn_restore_full_control_status.clicked.connect(self.restore_full_control_status)
        self.btn_restore_full_control_status.setMaximumWidth(80)
        self.btn_restore_full_control_status.setVisible(False)
        full_control_status_header.addWidget(self.btn_restore_full_control_status)

        btn_clear_full_control_status = QPushButton("Clear")
        btn_clear_full_control_status.clicked.connect(self.clear_full_control_status)
        btn_clear_full_control_status.setMaximumWidth(80)
        full_control_status_header.addWidget(btn_clear_full_control_status)

        full_control_tab_layout.addLayout(full_control_status_header)
        full_control_tab_layout.addLayout(full_control_terminal_status_layout)
        # Add Full Control tab after Joint Control
        tabs.addTab(full_control_tab, "Full Control")
        tabs.addTab(self._create_gpr_api_test_tab(), "Sensors")
        # The FSM graph lives in the Viz tab, but the FSM tab updates it while
        # being built, so it is created first.
        fsm_graph_group = self._create_fsm_graph_group()
        tabs.addTab(self._create_fsm_tab(), "FSM")
        tabs.addTab(self._create_map_tab(fsm_graph_group), "Viz")
        self._demo_tab_page = self._create_demo_tab()
        tabs.addTab(self._demo_tab_page, "Demo")
        # Simulation computers only: needs Pokeye's workspace next to this one.
        self.multi_robot_tab = None
        if os.path.isfile(POKEYE_SETUP):
            self.multi_robot_tab = MultiRobotSimTab(self)
            tabs.addTab(self.multi_robot_tab, "Multi-Robot Sim")

        # Connect tab change signal to check joint states when Joint Control tab is activated
        tabs.currentChanged.connect(lambda index: self._on_tab_changed(index, tabs))
        
        # Timer for ROS spinning
        self.timer = QTimer()
        self.timer.timeout.connect(self._spin_ros)
        self.timer.start(100)  # 10 Hz

        # Notices a launch running wholly on PC2 that exited by itself.
        self.pc2_only_timer = QTimer()
        self.pc2_only_timer.timeout.connect(self._poll_pc2_only)
        self.pc2_only_timer.start(2000)

        self.localization_timer = QTimer()
        self.localization_timer.timeout.connect(self._refresh_localization_indicators)
        self.localization_timer.start(500)  # 2 Hz

        self.map_timer = QTimer()
        self.map_timer.timeout.connect(self._refresh_map_tab)
        self.map_timer.start(200)  # 5 Hz, no-op while the Viz tab is hidden

        self.tab_activity_timer = QTimer()
        self.tab_activity_timer.timeout.connect(self._refresh_tab_activity)
        self.tab_activity_timer.start(500)  # 2 Hz
        
        # Initial UI update for consistent visuals
        self._update_emergency_stop_button_ui()
        self._update_freedrive_button_ui()
        self.BASE_TAB_INDEX = 0
        self.ARM_TAB_INDEX = 1
        self.JOINT_TAB_INDEX = 2
        self.FULL_CONTROL_TAB_INDEX = 3
        self._active_planner_context = 'arm'
        self._update_init_box_state()
        self._update_full_control_init_box_state()
        self._update_headless_visibility()
        self._update_arm_planner_constraints()
        self._update_full_control_planner_constraints()
        
        # Initial topics list refresh
        QTimer.singleShot(1000, self.refresh_topics_list)  # Delay 1s to ensure ROS is ready

        self._apply_theme()

    def _toggle_theme(self):
        self._dark_theme = not self._dark_theme
        self._apply_theme()

    def _apply_theme(self):
        dark = self._dark_theme
        app = QApplication.instance()
        if dark:
            app.setPalette(_make_dark_palette())
            log_style = (
                "background-color: #22272e; color: #adbac7; border: 1px solid #444c56; "
                "font-family: 'Courier New', monospace;"
            )
            info_style = (
                "background-color: #22272e; color: #adbac7; border: 1px solid #444c56; "
                "font-family: 'Courier New', monospace; padding: 4px;"
            )
        else:
            app.setPalette(app.style().standardPalette())
            log_style = (
                "background-color: #f0f0f0; color: #1f2328; border: 1px solid #d0d7de; "
                "font-family: 'Courier New', monospace;"
            )
            info_style = (
                "background-color: #f0f0f0; color: #1f2328; border: 1px solid #d0d7de; "
                "font-family: 'Courier New', monospace; padding: 4px;"
            )

        for attr in ('status_text', 'base_status_text', 'joint_status_text',
                     'full_control_status_text', 'gpr_status_text'):
            if hasattr(self, attr):
                getattr(self, attr).setStyleSheet(log_style)

        if hasattr(self, 'topic_info_display'):
            self.topic_info_display.setStyleSheet(info_style)

        if hasattr(self, 'btn_theme_toggle'):
            self.btn_theme_toggle.setText("☀ Light Theme" if dark else "☾ Dark Theme")

    def _update_full_control_sim_mode(self):
        """Refresh Full Control state when its simulation mode changes."""
        self._update_full_control_planner_constraints()
        if hasattr(self, "btn_full_control_vnc"):
            self.btn_full_control_vnc.setEnabled(
                self.full_control_sim_mode_combo.currentText() == 'false'
            )

    def _on_full_control_hybrid_changed(self):
        """Refresh dependent UI elements when Full Control hybrid_sim changes."""
        self._update_full_control_init_box_state()
        self._update_headless_visibility()
        self._update_full_control_launch_tooltip()

    def _is_robot_bringup_process(self, process_key):
        """Return whether a process key belongs to a robot bringup launch."""
        return process_key in {'mobile_platform', 'full_mobile_manipulator'}

    def _is_base_tab_state_process(self, process_key):
        """Return whether a process should lock the Base Control tab context."""
        return process_key in {'mobile_platform', 'mapping', 'localization', 'nav2', 'exploration'}

    def _get_base_process_start_text(self, process_key, name):
        """Return the idle button label for base/full-control launch buttons."""
        if process_key == 'full_mobile_manipulator':
            return 'Launch Full Robot'
        if process_key == 'mobile_platform':
            return 'Launch Base Robot'
        return f"Start {name}"

    def _get_base_process_stop_text(self, process_key, name):
        """Return the running button label for base/full-control launch buttons."""
        if process_key == 'full_mobile_manipulator':
            return 'Stop Full Robot'
        if process_key == 'mobile_platform':
            return 'Stop Base Robot'
        return f"Stop {name}"

    def _sync_full_control_hybrid_sim_state(self):
        """Apply Full Control hybrid_sim constraints and return the effective value."""
        sim_mode = (
            self.full_control_sim_mode_combo.currentText()
            if hasattr(self, 'full_control_sim_mode_combo')
            else 'false'
        )
        planner_backend = self._get_planner_backend(context='full')

        if sim_mode != 'true':
            desired_hybrid_sim = 'false'
            should_lock_hybrid_sim = True
        elif hasattr(self, 'full_control_hybrid_sim_combo'):
            # When sim=true: user is free to choose regardless of planner backend
            desired_hybrid_sim = self.full_control_hybrid_sim_combo.currentText()
            should_lock_hybrid_sim = False
        else:
            desired_hybrid_sim = 'false'
            should_lock_hybrid_sim = False

        if hasattr(self, 'full_control_hybrid_sim_combo'):
            previous_signal_state = self.full_control_hybrid_sim_combo.blockSignals(True)
            if should_lock_hybrid_sim:
                self.full_control_hybrid_sim_combo.setCurrentText(desired_hybrid_sim)
            self.full_control_hybrid_sim_combo.setEnabled(not should_lock_hybrid_sim)
            self.full_control_hybrid_sim_combo.blockSignals(previous_signal_state)

        return desired_hybrid_sim

    def _get_full_control_launch_file(self, hybrid_sim=None):
        """Pick the Full Control launch file from the effective hybrid_sim value."""
        if hybrid_sim is None:
            hybrid_sim = self._sync_full_control_hybrid_sim_state()
        if hybrid_sim == 'true':
            return 'hybrid_simulation.launch.py'
        return 'oliwall_mobile_manipulator.launch.py'

    def _update_full_control_launch_tooltip(self):
        """Keep the Full Control launch tooltip aligned with the selected launch file."""
        if not hasattr(self, 'btn_full_control_launch'):
            return

        hybrid_sim = self._sync_full_control_hybrid_sim_state()
        launch_file = self._get_full_control_launch_file(hybrid_sim=hybrid_sim)
        headless = (
            self.full_control_headless_combo.currentText()
            if hasattr(self, 'full_control_headless_combo')
            else 'false'
        )

        if launch_file == 'hybrid_simulation.launch.py':
            tooltip = (
                "ros2 launch navi_wall hybrid_simulation.launch.py "
                "mode:=full robot_ip:=<auto> controller_type:=<type> "
                f"planner_backend:=<moveit|legacy> headless:={headless} "
                "[moveit_planning_pipeline:=<...> moveit_pose_planner_id:=<...>]"
            )
        else:
            tooltip = (
                "ros2 launch navi_wall oliwall_mobile_manipulator.launch.py "
                "mode:=full sim:=<mode> hybrid_sim:=<true/false> robot_ip:=<auto> "
                f"controller_type:=<type> planner_backend:=<moveit|legacy> headless:={headless} "
                "[stack:=control] [moveit_planning_pipeline:=<...> moveit_pose_planner_id:=<...>]"
            )

        self.btn_full_control_launch.setToolTip(tooltip)

    def _update_arm_planner_constraints(self):
        """Lock/unlock URSim selector based on Arm tab planner backend selection and simulation mode."""
        planner = self._get_planner_backend(context='arm')
        if hasattr(self, 'arm_hybrid_sim_combo'):
            if planner == 'moveit':
                # Get current simulation mode
                sim_mode = self.arm_sim_mode_combo.currentText()
                if sim_mode == 'true':
                    # Allow user to freely choose URsim or Gazebo when simulating with MoveIt
                    self.arm_hybrid_sim_combo.setEnabled(True)
                    if hasattr(self, 'arm_moveit_status_label'):
                        self.arm_moveit_status_label.setVisible(False)
                else:
                    # Real robot: lock URsim to false
                    self.arm_hybrid_sim_combo.setCurrentText('false')
                    self.arm_hybrid_sim_combo.setEnabled(False)
                    if hasattr(self, 'arm_moveit_status_label'):
                        self.arm_moveit_status_label.setText("Running moveit in Real Robot")
                        self.arm_moveit_status_label.setVisible(True)
            else:
                self.arm_hybrid_sim_combo.setEnabled(True)
                # Hide status label when not using MoveIt
                if hasattr(self, 'arm_moveit_status_label'):
                    self.arm_moveit_status_label.setVisible(False)

        # Disable Reset Planner button when backend is moveit
        if hasattr(self, 'btn_arm_reset_planner'):
            self.btn_arm_reset_planner.setEnabled(planner != 'moveit')

        # Update Joint Control tab state based on the active planner tab
        self._update_joint_control_tab_state()

        self._update_moveit_option_visibility()
        self._update_headless_visibility()
        self._update_init_box_state()

    def _update_full_control_planner_constraints(self):
        """Keep Full Control hybrid_sim aligned with simulation and refresh planner UI."""
        planner = self._get_planner_backend(context='full')
        self._sync_full_control_hybrid_sim_state()

        # Disable Reset Planner button when backend is moveit
        if hasattr(self, 'btn_full_control_reset_planner'):
            self.btn_full_control_reset_planner.setEnabled(planner != 'moveit')

        # Update Joint Control tab state based on the active planner tab
        self._update_joint_control_tab_state()

        self._update_moveit_option_visibility()
        self._update_full_control_init_box_state()
        self._update_headless_visibility()
        self._update_full_control_launch_tooltip()

    def _update_moveit_option_visibility(self):
        """Show MoveIt pipeline/planner selectors only when they are relevant."""
        arm_backend_is_moveit = self._get_planner_backend(context='arm') == 'moveit'
        arm_pipeline_is_pilz = (
            hasattr(self, 'arm_moveit_pipeline_combo')
            and self.arm_moveit_pipeline_combo.currentText() == 'pilz_industrial_motion_planner'
        )
        if hasattr(self, 'arm_moveit_pipeline_label'):
            self.arm_moveit_pipeline_label.setVisible(arm_backend_is_moveit)
        if hasattr(self, 'arm_moveit_pipeline_combo'):
            self.arm_moveit_pipeline_combo.setVisible(arm_backend_is_moveit)
        if hasattr(self, 'arm_moveit_planner_id_label'):
            self.arm_moveit_planner_id_label.setVisible(
                arm_backend_is_moveit and arm_pipeline_is_pilz
            )
        if hasattr(self, 'arm_moveit_planner_id_combo'):
            self.arm_moveit_planner_id_combo.setVisible(
                arm_backend_is_moveit and arm_pipeline_is_pilz
            )

        full_backend_is_moveit = self._get_planner_backend(context='full') == 'moveit'
        full_pipeline_is_pilz = (
            hasattr(self, 'full_control_moveit_pipeline_combo')
            and self.full_control_moveit_pipeline_combo.currentText()
            == 'pilz_industrial_motion_planner'
        )
        if hasattr(self, 'full_control_moveit_pipeline_label'):
            self.full_control_moveit_pipeline_label.setVisible(full_backend_is_moveit)
        if hasattr(self, 'full_control_moveit_pipeline_combo'):
            self.full_control_moveit_pipeline_combo.setVisible(full_backend_is_moveit)
        if hasattr(self, 'full_control_moveit_planner_id_label'):
            self.full_control_moveit_planner_id_label.setVisible(
                full_backend_is_moveit and full_pipeline_is_pilz
            )
        if hasattr(self, 'full_control_moveit_planner_id_combo'):
            self.full_control_moveit_planner_id_combo.setVisible(
                full_backend_is_moveit and full_pipeline_is_pilz
            )

    def _get_active_planner_context(self):
        """Use the currently open planner tab, falling back to the last Arm/Full tab visited."""
        if hasattr(self, 'tabs'):
            current_index = self.tabs.currentIndex()
            if hasattr(self, 'ARM_TAB_INDEX') and current_index == self.ARM_TAB_INDEX:
                self._active_planner_context = 'arm'
            elif hasattr(self, 'FULL_CONTROL_TAB_INDEX') and current_index == self.FULL_CONTROL_TAB_INDEX:
                self._active_planner_context = 'full'

        return getattr(self, '_active_planner_context', 'arm')

    def _update_joint_control_tab_state(self):
        """Disable Joint Control only when moveit is selected in the active planner tab."""
        planner_context = self._get_active_planner_context()
        planner_backend = self._get_planner_backend(context=planner_context)
        is_moveit_active = (planner_backend == 'moveit')

        if hasattr(self, 'tabs') and hasattr(self, 'JOINT_TAB_INDEX'):
            self.tabs.setTabEnabled(self.JOINT_TAB_INDEX, not is_moveit_active)

    def _update_full_control_init_box_state(self):
        """Disable Full Control initialization only when sim=true and hybrid_sim=false."""
        full_sim_mode = self.full_control_sim_mode_combo.currentText() if hasattr(self, "full_control_sim_mode_combo") else 'false'
        full_hybrid_mode = self._sync_full_control_hybrid_sim_state()
        should_disable = (full_sim_mode == 'true' and full_hybrid_mode == 'false')
        if hasattr(self, "full_control_init_box"):
            self.full_control_init_box.setEnabled(not should_disable)

    def _update_headless_visibility(self):
        """Show simulation-only selectors only when simulation mode is true."""
        arm_sim_mode = self.arm_sim_mode_combo.currentText() if hasattr(self, "arm_sim_mode_combo") else 'false'
        arm_planner = self._get_planner_backend(context='arm')
        # URSim selector is always visible when planner_backend is moveit (must be locked true)
        arm_ursim_visible = (arm_sim_mode == 'true') or (arm_planner == 'moveit')
        if hasattr(self, "arm_hybrid_sim_combo") and not arm_ursim_visible:
            self.arm_hybrid_sim_combo.setCurrentText('false')
        if hasattr(self, "arm_hybrid_sim_label"):
            self.arm_hybrid_sim_label.setVisible(arm_ursim_visible)
        if hasattr(self, "arm_hybrid_sim_combo"):
            self.arm_hybrid_sim_combo.setVisible(arm_ursim_visible)

        base_sim_mode = self.sim_mode_combo.currentText() if hasattr(self, "sim_mode_combo") else 'false'
        base_visible = (base_sim_mode == 'true')
        if hasattr(self, "base_headless_label"):
            self.base_headless_label.setVisible(base_visible)
        if hasattr(self, "base_headless_combo"):
            self.base_headless_combo.setVisible(base_visible)

        full_sim_mode = self.full_control_sim_mode_combo.currentText() if hasattr(self, "full_control_sim_mode_combo") else 'false'
        full_visible = (full_sim_mode == 'true')
        full_hybrid_mode = self._sync_full_control_hybrid_sim_state()
        if hasattr(self, "full_control_headless_label"):
            self.full_control_headless_label.setVisible(full_visible)
        if hasattr(self, "full_control_headless_combo"):
            self.full_control_headless_combo.setVisible(full_visible)

        # Full Control hybrid selector is only meaningful in sim mode.
        if hasattr(self, "full_control_hybrid_sim_label"):
            self.full_control_hybrid_sim_label.setVisible(full_visible)
        if hasattr(self, "full_control_hybrid_sim_combo"):
            self.full_control_hybrid_sim_combo.setVisible(full_visible)

        # In Full Control, headless is only meaningful when hybrid_sim is false.
        full_headless_visible = full_visible and (full_hybrid_mode == 'false')
        if hasattr(self, "full_control_headless_label"):
            self.full_control_headless_label.setVisible(full_headless_visible)
        if hasattr(self, "full_control_headless_combo"):
            self.full_control_headless_combo.setVisible(full_headless_visible)

    def _set_tab_enabled(self, tab_index, enabled):
        """Enable or disable a tab (make it clickable or unclickable)"""
        self.tabs.setTabEnabled(tab_index, enabled)

    def _update_tab_states_for_base(self):
        """Update tab states based on base control processes"""
        # Any base (non-full) process running?
        base_running = any(self._is_base_tab_state_process(key)
                           for key in [*self.process_map, *self._pc2_only])

        if base_running:
            # Disable Arm and Full Control tabs (Base stays enabled, Joint stays enabled)
            self._set_tab_enabled(self.ARM_TAB_INDEX, False)
            self._set_tab_enabled(self.FULL_CONTROL_TAB_INDEX, False)
        else:
            # Re‑enable when base processes stop
            self._set_tab_enabled(self.ARM_TAB_INDEX, True)
            self._set_tab_enabled(self.FULL_CONTROL_TAB_INDEX, True)

    def _update_tab_states_for_full_control(self):
        """Update tab states based on full control processes"""
        full_running = any(
            key in self.process_map or key in self._pc2_only
            for key in [
                'full_mobile_manipulator',
                'full_mapping',
                'full_localization',
                'full_nav2',
                'full_exploration',
            ]
        )

        if full_running:
            # Disable Base, Arm, and Joint tabs (Full Control stays enabled)
            self._set_tab_enabled(self.BASE_TAB_INDEX, False)
            self._set_tab_enabled(self.ARM_TAB_INDEX, False)
            # self._set_tab_enabled(self.JOINT_TAB_INDEX, False)
        else:
            # Re‑enable them when full control processes stop
            self._set_tab_enabled(self.BASE_TAB_INDEX, True)
            self._set_tab_enabled(self.ARM_TAB_INDEX, True)
            # self._set_tab_enabled(self.JOINT_TAB_INDEX, True)


    def _update_init_box_state(self):
        """Disable Arm initialization only when sim=true and URsim=false."""
        sim_mode = self.arm_sim_mode_combo.currentText()
        hybrid_mode = self.arm_hybrid_sim_combo.currentText() if hasattr(self, "arm_hybrid_sim_combo") else 'false'
        should_disable = (sim_mode == 'true' and hybrid_mode == 'false')
        self.init_box.setEnabled(not should_disable)
        if hasattr(self, "btn_arm_vnc"):
            self.btn_arm_vnc.setEnabled(sim_mode == 'false')

    def _update_tab_states_for_arm(self):
        """Update tab states based on arm control processes"""
        arm_running = 'arm_launch' in self.process_map

        if arm_running:
            # Disable Base and Full Control tabs only
            self._set_tab_enabled(self.BASE_TAB_INDEX, False)
            self._set_tab_enabled(self.FULL_CONTROL_TAB_INDEX, False)
            # Joint tab remains enabled
        else:
            self._set_tab_enabled(self.BASE_TAB_INDEX, True)
            self._set_tab_enabled(self.FULL_CONTROL_TAB_INDEX, True)

    def _spin_ros(self):
        """Safely spin ROS, checking context is valid first"""
        try:
            if rclpy.ok():
                rclpy.spin_once(self.node, timeout_sec=0)
        except Exception:
            pass  # Ignore errors if context is shutting down

    def _on_parking_active(self, msg):
        """Cache the controller's parking-active flag (true while parking is running)."""
        self._parking_active = bool(msg.data)

    def _on_joint_states(self, msg, source_topic=None):
        """Update live joint sliders in Arm and Full Control tabs from joint states topics."""
        if source_topic is not None:
            arm_topic = self._get_joint_states_topic_for_ui(context='arm')
            full_topic = self._get_joint_states_topic_for_ui(context='full')
            if source_topic not in (arm_topic, full_topic):
                return

        if not msg.name or not msg.position:
            return

        joint_position_map = dict(zip(msg.name, msg.position))
        updated_positions = {}

        monitor_sets = [
            ('arm_control_joint_sliders', 'arm_control_joint_value_labels'),
            ('full_control_joint_sliders', 'full_control_joint_value_labels'),
        ]

        for slider_attr, label_attr in monitor_sets:
            if not hasattr(self, slider_attr) or not hasattr(self, label_attr):
                continue

            sliders = getattr(self, slider_attr)
            labels = getattr(self, label_attr)

            for i, joint_name in enumerate(self.arm_joint_names):
                if joint_name not in joint_position_map:
                    continue
                if i >= len(sliders) or i >= len(labels):
                    continue

                position = joint_position_map[joint_name]
                slider = sliders[i]
                slider_value = int(position * 100)
                slider_value = max(slider.minimum(), min(slider.maximum(), slider_value))
                slider.setValue(slider_value)
                labels[i].setText(f"{position:.3f} rad")
                updated_positions[joint_name] = position

        if len(updated_positions) == len(self.arm_joint_names):
            self.current_joint_positions = updated_positions
    
    def _on_tab_changed(self, index, tabs):
        """Handle tab change - check joint states when Joint Control tab is activated"""
        self._update_joint_control_tab_state()

        # Check if the Joint Control tab (index 2) is now active
        if index == 2 and tabs.tabText(index) == "Joint Control":
            # Disable controls first for safety
            for input_field in self.joint_inputs:
                input_field.setEnabled(False)
            for slider in self.joint_sliders:
                slider.setEnabled(False)
            self.btn_publish_joints.setEnabled(False)
            
            # Automatically read current joint positions to verify topic is still publishing
            self.joint_status_text.insertHtml("<b style='color: #539bf5;'> Checking for current joint positions...</b>")
            self.read_joint_positions()
 
    @staticmethod
    def _strip_html(text):
        """Strip HTML tags to get plain text for filter matching."""
        import re as _re
        return _re.sub(r'<[^>]+>', '', text)

    def _log_append(self, widget, content, add_newline=True):
        """Store entry in the per-widget log buffer and render it if it passes the current filter."""
        plain = self._strip_html(content)
        self.tab_log_entries.setdefault(id(widget), []).append((content, plain, add_newline))
        filt = self.tab_filter_inputs.get(id(widget))
        term = filt.text().strip().lower() if filt else ''
        if not term or term in plain.lower():
            self._append_to_text_widget(widget, content, add_newline)

    def _log_apply_filter(self, widget):
        """Rebuild the widget showing only entries whose plain text matches the current filter."""
        filt = self.tab_filter_inputs.get(id(widget))
        term = filt.text().strip().lower() if filt else ''
        scrollbar = widget.verticalScrollBar()
        was_at_bottom = scrollbar.value() >= scrollbar.maximum() - 10
        widget.clear()
        for h, plain, nl in self.tab_log_entries.get(id(widget), []):
            if not term or term in plain.lower():
                self._append_to_text_widget(widget, h, nl)
        if was_at_bottom:
            scrollbar.setValue(scrollbar.maximum())

    def _ansi_to_html(self, text):
        """Convert ANSI color codes to HTML"""
        # ANSI color code mapping
        ansi_colors = {
            '30': '#adbac7',  # black (using default text color)
            '31': '#f47067',  # red
            '32': '#57ab5a',  # green
            '33': '#c69026',  # yellow
            '34': '#539bf5',  # blue
            '35': '#b083f0',  # magenta
            '36': '#76e3ea',  # cyan
            '37': '#adbac7',  # white
            '90': '#636e7b',  # bright black (gray)
            '91': '#ff938a',  # bright red
            '92': '#6bc46d',  # bright green
            '93': '#daaa3f',  # bright yellow
            '94': '#6cb6ff',  # bright blue
            '95': '#d2a8ff',  # bright magenta
            '96': '#96d0ff',  # bright cyan
            '97': '#cdd9e5',  # bright white
        }
 
        # First, expand tabs to spaces (8-char tab stops like terminal)
        expanded_text = ''
        col = 0
        for char in text:
            if char == '\t':
                # Calculate spaces needed to reach next 8-char boundary
                spaces_needed = 8 - (col % 8)
                expanded_text += ' ' * spaces_needed
                col += spaces_needed
            elif char == '\033':
                # ANSI escape sequence doesn't affect column position
                expanded_text += char
            else:
                expanded_text += char
                if char not in '\033\r':  # Don't count escape sequences
                    col += 1
 
        # Now process ANSI codes
        result = []
        current_color = None
 
        # Split by ANSI codes
        parts = re.split(r'\033\[([0-9;]+)m', expanded_text)
 
        for i, part in enumerate(parts):
            if i % 2 == 0:  # Text content
                if part:
                    # Escape HTML special chars
                    escaped_part = part.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
                    if current_color:
                        result.append(f"<span style='color: {current_color};'>{escaped_part}</span>")
                    else:
                        result.append(escaped_part)
            else:  # ANSI code
                codes = part.split(';')
                if '0' in codes or not codes[0]:  # Reset
                    current_color = None
                else:
                    # Look for color code
                    for code in codes:
                        if code in ansi_colors:
                            current_color = ansi_colors[code]
                            break
 
        return ''.join(result)
    
    def _append_to_text_widget(self, text_widget, html_content, add_newline=True):
        """
        Append content to a text widget with smart scrolling.
        Only auto-scrolls if the user is already viewing the bottom.
        
        Args:
            text_widget: QTextEdit widget to append to
            html_content: HTML content to append
            add_newline: Whether to add a newline after the content
        """
        # Check if scrollbar is at the bottom before appending
        scrollbar = text_widget.verticalScrollBar()
        was_at_bottom = scrollbar.value() >= scrollbar.maximum() - 10  # Small tolerance for rounding
        
        # Save the current scroll position
        old_scroll_value = scrollbar.value()
        
        # Append the content
        cursor = text_widget.textCursor()
        cursor.movePosition(cursor.End)
        cursor.insertHtml(html_content)
        if add_newline:
            cursor.insertText('\n')
        
        # Restore scroll position or scroll to bottom as appropriate
        if was_at_bottom:
            # User was at bottom, scroll to new bottom
            scrollbar.setValue(scrollbar.maximum())
        else:
            # User was scrolled up, maintain their position
            scrollbar.setValue(old_scroll_value)

    def _handle_freedrive_output(self, process, status_text):
        """Stream freedrive command output while suppressing repetitive keepalive spam."""
        output = process.readAllStandardOutput().data().decode()
        if not output:
            return

        for line in output.splitlines():
            stripped = line.strip()
            if not stripped:
                continue
            if stripped == 'publisher: beginning loop' or stripped.startswith('publishing #'):
                continue

            self._append_to_text_widget(status_text, self._ansi_to_html(line))

    def _build_freedrive_command_text(self, ros2_args):
        """Format a ros2 command for status display."""
        return 'ros2 ' + ' '.join(shlex.quote(arg) for arg in ros2_args)

    def _run_freedrive_command(self, process_key, ros2_args, status_text, finished_callback):
        """Run a one-shot freedrive-related ros2 command."""
        if process_key in self.process_map:
            existing_process = self.process_map[process_key]
            if existing_process.state() == QProcess.Running:
                existing_process.kill()
                existing_process.waitForFinished(1000)
            del self.process_map[process_key]

        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda: self._handle_freedrive_output(process, status_text)
        )
        process.finished.connect(
            lambda exit_code, _exit_status: self._on_freedrive_command_finished(
                process_key, exit_code, status_text, finished_callback
            )
        )

        cmd_str = self._build_freedrive_command_text(ros2_args)
        self._append_to_text_widget(status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        process.start('ros2', ros2_args)
        self.process_map[process_key] = process

    def _on_freedrive_command_finished(self, process_key, exit_code, status_text, finished_callback):
        """Clean up a one-shot freedrive command and continue the sequence."""
        if process_key in self.process_map:
            del self.process_map[process_key]
        finished_callback(exit_code, status_text)

    def _interrupt_freedrive_process(self, process_key, status_text, label):
        """Best-effort Ctrl+C style stop for a freedrive-related process."""
        if process_key not in self.process_map:
            return False

        process = self.process_map[process_key]
        try:
            process.finished.disconnect()
        except Exception:
            pass

        pid = process.processId()
        if pid:
            try:
                os.kill(pid, signal.SIGINT)
                status_text.append(f"⏹ Sent Ctrl+C to {label}")
            except ProcessLookupError:
                pass
            except Exception as exc:
                status_text.append(
                    f"<span style='color: #c69026;'>⚠ Could not send Ctrl+C to {label}: {exc}</span>"
                )

        if process.state() == QProcess.Running:
            process.waitForFinished(1500)
        if process.state() == QProcess.Running:
            process.terminate()
            process.waitForFinished(1000)
        if process.state() == QProcess.Running:
            process.kill()
            process.waitForFinished(1000)

        if process_key in self.process_map:
            del self.process_map[process_key]
        return True

    def _stop_freedrive_start_processes(self, status_text):
        """Interrupt the freedrive start-side processes if they are still running."""
        self._interrupt_freedrive_process(
            'freedrive_start_switch',
            status_text,
            'freedrive controller switch',
        )
        self._interrupt_freedrive_process(
            'freedrive_enable_publisher',
            status_text,
            'freedrive keepalive publisher',
        )

    def _stop_freedrive_stop_processes(self, status_text):
        """Interrupt any lingering freedrive stop-side commands before restarting."""
        self._interrupt_freedrive_process(
            'freedrive_stop_disable',
            status_text,
            'freedrive disable publisher',
        )
        self._interrupt_freedrive_process(
            'freedrive_stop_switch',
            status_text,
            'trajectory controller restore switch',
        )

    def _freedrive_namespace_prefix(self):
        """Namespace prefix derived from the active controller_manager (e.g. '/arm' or '')."""
        cm = self.freedrive_controller_manager or '/controller_manager'
        suffix = '/controller_manager'
        return cm[:-len(suffix)] if cm.endswith(suffix) else ''

    def _freedrive_enable_topic(self):
        """Enable/keepalive topic for the freedrive controller, namespaced to its controller_manager."""
        return f"{self._freedrive_namespace_prefix()}/freedrive_mode_controller/enable_freedrive_mode"

    def _start_freedrive_publisher(self, status_text):
        """Start the persistent freedrive keepalive publisher."""
        process_key = 'freedrive_enable_publisher'
        ros2_args = [
            'topic',
            'pub',
            '--rate',
            '2',
            self._freedrive_enable_topic(),
            'std_msgs/msg/Bool',
            '{data: true}',
        ]

        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(
            lambda: self._handle_freedrive_output(process, status_text)
        )
        process.finished.connect(
            lambda exit_code, _exit_status: self._on_freedrive_publisher_finished(
                exit_code, status_text
            )
        )

        cmd_str = self._build_freedrive_command_text(ros2_args)
        self._append_to_text_widget(status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        process.start('ros2', ros2_args)
        self.process_map[process_key] = process

    def _on_freedrive_publisher_finished(self, exit_code, status_text):
        """Handle the persistent freedrive publisher exiting unexpectedly."""
        process_key = 'freedrive_enable_publisher'
        if process_key in self.process_map:
            del self.process_map[process_key]

        self.freedrive_active = False
        self._update_freedrive_button_ui()

        if exit_code == 0:
            status_text.append("⏹ Freedrive keepalive publisher stopped")
        else:
            status_text.append(
                f"<span style='color: #f47067;'>✗ Freedrive keepalive publisher exited unexpectedly (exit code {exit_code})</span>"
            )

    def _update_freedrive_button_ui(self):
        """Keep freedrive buttons in sync across Arm Control and Full Control tabs."""
        if self.freedrive_active:
            text = "Stop Freedrive"
            style = "background-color: #4CAF50; color: white; font-weight: bold;"
        else:
            text = "Start Freedrive"
            style = ""

        if hasattr(self, "btn_arm_freedrive"):
            self.btn_arm_freedrive.setText(text)
            self.btn_arm_freedrive.setStyleSheet(style)
            self.btn_arm_freedrive.setEnabled(True)

        if hasattr(self, "btn_full_control_freedrive"):
            self.btn_full_control_freedrive.setText(text)
            self.btn_full_control_freedrive.setStyleSheet(style)
            self.btn_full_control_freedrive.setEnabled(True)

    def _detect_freedrive_controller_manager(self):
        """Find the controller_manager node that hosts freedrive_mode_controller.

        The arm stack can run under the /arm namespace (Full Control hybrid sim),
        in which case its controllers live on /arm/controller_manager rather than
        the root /controller_manager. Falls back to /controller_manager.
        """
        try:
            nodes = subprocess.run(
                ['bash', '-lc', "ros2 node list 2>/dev/null | grep -E '(^|/)controller_manager$' | sort -u"],
                capture_output=True,
                text=True,
                timeout=15,
            )
        except Exception:
            return '/controller_manager'

        candidates = [line.strip() for line in nodes.stdout.splitlines() if line.strip()]
        for cm in candidates:
            try:
                result = subprocess.run(
                    ['bash', '-lc', f"ros2 control list_controllers -c {cm} 2>/dev/null"],
                    capture_output=True,
                    text=True,
                    timeout=15,
                )
            except Exception:
                continue
            if 'freedrive_mode_controller' in result.stdout:
                return cm

        return '/controller_manager'

    def _get_freedrive_controller_check_command(self, controller_manager='/controller_manager'):
        """Return the shell command used to detect freedrive-related controllers."""
        return f"ros2 control list_controllers -c {controller_manager} | grep -E 'freedrive|trajectory_controller'"

    def _get_controller_states(self, status_text=None):
        """Return freedrive-related controller states parsed from the direct shell command output."""
        controller_manager = self._detect_freedrive_controller_manager()
        self.freedrive_controller_manager = controller_manager
        check_command = self._get_freedrive_controller_check_command(controller_manager)
        try:
            result = subprocess.run(
                ['bash', '-lc', check_command],
                capture_output=True,
                text=True,
                timeout=15,
            )
        except subprocess.TimeoutExpired:
            if status_text is not None:
                self._append_to_text_widget(
                    status_text,
                    "<span style='color: #c69026;'>Freedrive controller check timed out</span>",
                )
            return {}
        except Exception as exc:
            if status_text is not None:
                self._append_to_text_widget(
                    status_text,
                    f"<span style='color: #c69026;'>Freedrive controller check failed: {html.escape(str(exc))}</span>",
                )
            return {}

        controller_output = f"{result.stdout}\n{result.stderr or ''}"
        controller_states = {}

        if status_text is not None:
            cmd_str = check_command
            self._append_to_text_widget(status_text, f"<b style='color: #57ab5a;'>▶ {html.escape(cmd_str)}</b>")
            stripped_output = controller_output.strip()
            if stripped_output:
                self._append_to_text_widget(
                    status_text,
                    (
                        "<pre style=\"margin: 0; font-family: 'Courier New', monospace;\">"
                        f"{html.escape(stripped_output)}"
                        "</pre>"
                    ),
                    add_newline=False,
                )

        for raw_line in controller_output.splitlines():
            line = re.sub(r'\x1b\[[0-9;]*m', '', raw_line).strip()
            if not line:
                continue
            if line.startswith('[INFO]') or line.startswith('[WARN]') or line.startswith('[ERROR]'):
                continue

            match = re.match(
                r'^([A-Za-z0-9_./-]+)\s+([A-Za-z0-9_./:-]+)\s+(active|inactive|unconfigured|finalized)\b',
                line,
            )
            if not match:
                continue

            controller_states[match.group(1)] = match.group(3)

        return controller_states

    def _get_available_trajectory_controller(self, controller_states=None):
        """Return the preferred trajectory controller if one is loaded."""
        if controller_states is None:
            controller_states = self._get_controller_states()
        trajectory_controller_candidates = (
            'passthrough_trajectory_controller',
            'joint_trajectory_controller',
            'scaled_joint_trajectory_controller',
        )

        for controller_name in trajectory_controller_candidates:
            if controller_states.get(controller_name) == 'active':
                return controller_name

        for controller_name in trajectory_controller_candidates:
            if controller_name in controller_states:
                return controller_name

        return None

    def _freedrive_controllers_are_loaded(self, status_text=None):
        """Return True when freedrive and a compatible trajectory controller are available."""
        controller_states = self._get_controller_states(status_text=status_text)
        trajectory_controller = self._get_available_trajectory_controller(controller_states)
        self.freedrive_trajectory_controller = trajectory_controller
        return bool(trajectory_controller and 'freedrive_mode_controller' in controller_states)

    def _show_no_controllers_running_message(self, status_text):
        """Notify the user that freedrive cannot start because controllers are unavailable."""
        message = (
            "Freedrive requires freedrive_mode_controller and either "
            "joint_trajectory_controller or scaled_joint_trajectory_controller."
        )
        QMessageBox.warning(self, 'Freedrive Mode', message)
        status_text.append(f"<span style='color: #c69026;'>{message}</span>")

    def _confirm_freedrive_start(self):
        """Ask the user to confirm the freedrive start sequence."""
        reply = QMessageBox.question(
            self,
            'Confirm Freedrive',
            "Are you sure you want to start freedrive?\n\n"
            "Make sure you have calibrated the PAYLOAD in the teach pendant. "
            "If not hold the arm by hand before it falls or moves up.",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        return reply == QMessageBox.Yes

    def toggle_freedrive(self, context='arm'):
        """Toggle freedrive mode with confirmation before activation."""
        status_text = self._get_status_text_for_context(context)

        if self.freedrive_active:
            self._stop_freedrive(status_text)
            return

        if not self._freedrive_controllers_are_loaded(status_text=status_text):
            self._show_no_controllers_running_message(status_text)
            return

        if not self._confirm_freedrive_start():
            return

        self._start_freedrive(status_text)

    def _start_freedrive(self, status_text):
        """Activate the freedrive controller and start the enable publisher."""
        trajectory_controller = self.freedrive_trajectory_controller or self._get_available_trajectory_controller()
        if not trajectory_controller:
            self.freedrive_active = False
            self._update_freedrive_button_ui()
            self._show_no_controllers_running_message(status_text)
            return

        self.freedrive_trajectory_controller = trajectory_controller
        self._stop_freedrive_stop_processes(status_text)
        self._stop_freedrive_start_processes(status_text)
        self.freedrive_active = True
        self.freedrive_transition_in_progress = False
        self.freedrive_transition_target_active = False
        self._update_freedrive_button_ui()
        status_text.append("<span style='color: #57ab5a; font-weight: bold;'>✓ Freedrive mode requested</span>")
        self._run_freedrive_command(
            'freedrive_start_switch',
            [
                'control',
                'switch_controllers',
                '-c',
                self.freedrive_controller_manager,
                '--deactivate',
                trajectory_controller,
                'force_mode_controller',
                '--activate',
                'freedrive_mode_controller',
            ],
            status_text,
            self._on_freedrive_start_switch_finished,
        )

    def _on_freedrive_start_switch_finished(self, exit_code, status_text):
        """Start the keepalive publisher after the controller switch succeeds."""
        if exit_code == 0:
            status_text.append("✓ Freedrive controller activated")
            self._start_freedrive_publisher(status_text)
        else:
            self.freedrive_active = False
            self._update_freedrive_button_ui()
            status_text.append(
                f"<span style='color: #f47067;'>✗ Freedrive controller switch failed (exit code {exit_code})</span>"
            )

    def _stop_freedrive(self, status_text):
        """Stop the freedrive publisher, disable freedrive, and restore trajectory control."""
        trajectory_controller = self.freedrive_trajectory_controller or self._get_available_trajectory_controller()
        self.freedrive_active = False
        self.freedrive_transition_in_progress = False
        self.freedrive_transition_target_active = False
        self._update_freedrive_button_ui()
        self._stop_freedrive_start_processes(status_text)
        self._stop_freedrive_stop_processes(status_text)
        self._run_freedrive_command(
            'freedrive_stop_disable',
            [
                'topic',
                'pub',
                '--once',
                self._freedrive_enable_topic(),
                'std_msgs/msg/Bool',
                '{data: false}',
            ],
            status_text,
            self._on_freedrive_disable_finished,
        )

    def _on_freedrive_disable_finished(self, exit_code, status_text):
        """Switch controllers back after sending the freedrive disable message."""
        trajectory_controller = self.freedrive_trajectory_controller or self._get_available_trajectory_controller()
        if exit_code == 0:
            status_text.append("✓ Freedrive disable message sent")
        else:
            status_text.append(
                f"<span style='color: #c69026;'>⚠ Freedrive disable message failed (exit code {exit_code}); switching controllers back anyway</span>"
            )

        if not trajectory_controller:
            status_text.append(
                "<span style='color: #f47067;'>✗ Could not determine which trajectory controller to restore</span>"
            )
            return

        self._run_freedrive_command(
            'freedrive_stop_switch',
            [
                'control',
                'switch_controllers',
                '-c',
                self.freedrive_controller_manager,
                '--deactivate',
                'freedrive_mode_controller',
                '--activate',
                trajectory_controller,
                'force_mode_controller',
            ],
            status_text,
            self._on_freedrive_stop_switch_finished,
        )

    def _on_freedrive_stop_switch_finished(self, exit_code, status_text):
        """Finalize freedrive shutdown and restore the button state."""
        if exit_code == 0:
            status_text.append(
                "<span style='color: #57ab5a; font-weight: bold;'>✓ Freedrive mode disabled</span>"
            )
        else:
            status_text.append(
                f"<span style='color: #f47067;'>✗ Failed to restore joint_trajectory_controller (exit code {exit_code})</span>"
            )

    def _build_gpr_request_groups(self):
        """Return the supported GPR API requests grouped for the UI."""
        probe_status_tooltip = """Get information about Probe. The response **must** include:

- If GP App is connected to a Probe. If that’s the case:
    
    - Serial Number of the Probe
        
    - Probe model (GP8000, GP8100, GP8800)
        
    - Battery status of the Probe
        

If no probe is connected, the probe field should be absent""".strip()

        probe_connect_tooltip = """Connect to Probe at a given IP address (optional) and serial number.

This endpoint should wait until connection is successful or fails before
returning. The app should not show any alert in case of failure.

If no contract is found, or if contract does not have API access feature
flag, the app should disconnect from the probe immediately and return a
403 error.

If an IP was specified, and connection was successful, but serial number
does not match the one that was provided, app should disconnect and
throw an error.""".strip()

        line_get_tooltip = """Gets the current line being measured.

If the measurement has not been started, return index: 0 and started:
false.""".strip()

        presets_tooltip = """Set measurement parameters:

- Resolution (max depth / max speed)
    
- Repetition rate (number, time triggered, or “rising edge” (GP8800
only))
    

This endpoint can only be called before any data has been added to a
measurement.

#### Fixed step size

``` json
{
    "mode": "FIXED_STEP",
    "stepSize": 0.5, // For metric, value in [scans/cm]. For imperial value in [scans/in],
    "unit": "METRIC" | "IMPERIAL",
    "resolution": "MAX_SPEED" | "MAX_DEPTH" // only available with GP8000
}
```

#### Time-triggered

``` json
{
    "mode": "TIMED",
    "scanFrequency": 0.5 // Value in scans / second
    "unit": "METRIC" | "IMPERIAL",
    "resolution": "MAX_SPEED" | "MAX_DEPTH" // only available with GP8000
}
```

#### External trigger (GP8800 only)

``` json
{
    "mode": "EXTERNAL"
}
```""".strip()

        measurement_start_tooltip = """Start a new measurement. The endpoint **must** allow to create one of
those measurement types:

- Line scan
    
- Superline scan (GP8100 only)
    
- Area scan
    

The endpoint will return when the the measurement is ready to start and
a line can be started. The app will navigate to the measurements screen.

If a new measurement has already been started, but no data has been
added to it, it should be discarded. If data has been added, an error
should be thrown (see below) until the measurement has been stopped.
This is similar to the current behavior in the app when pressing the “+”
button or going back to explorer screen.""".strip()

        display_tooltip = """Set display parameters:

- View to apply to
    
- Color map
    
    - Scheme name
        
    - Brightness
        
- Slice start and end (C-Scan and superline view only)
    

Setting the parameters for a given view must switch the app to that view
and apply the settings. The applied display parameters are then to be
used for image generation.""".strip()

        processing_tooltip = """Set image processing parameters:

- View to apply to
    
- Gain
    
    - Auto gain (on/off)
        
    - Adjust gain (press “ok” button)
        
    - Linear gain (dB)
        
    - Time gain compensation (dB/ns)
        
- Noise cancellation (on/off)
    
- Background removal depth (ns)
    
- Depth / time window (ns)
    
- Dielectric constant
    

This endpoint can only be called at any time. If the gain object is
present, the view must change to reflect that which is specified in the
view property.""".strip()

        export_bscan_tooltip = """Get a B-Scan as a PNG image.

Grid lines, marker lines and tags, must not be visible. This should be a
raw image of the migrated B-Scan data.

- For a superline scan (GP8100 only), given a channel (A-F).
    
- For an area scan, given a line / column ID
    
    - For GP8100, an additional channel (A-F) is required
        

The endpoint **must** use the post-processing and display parameters for
the MIGRATED_B_SCAN view:

- Color map (scheme + brightness)
    
- Gain
    
- Noise cancellation
    
- Background removal
    
- Depth / time window (GP8000 only)
    

The image returned will be of the native resolution for the device,
meaning:

- **Width:** amount of a-scans for the line
    
- **Height:** amount of samples for an a-scan
    

This endpoint can be called at any time if data is available for the
specified channel / line combination.""".strip()

        export_cscan_tooltip = """Get a C-Scan as a PNG image.

This is only available in Area Scan.

Grid lines, marker lines and tags, must not be visible. This should be a
raw image of C-Scan

The endpoint **must** use the post-processing and display parameters for
the C_SCAN view:

- Color map (scheme + brightness)
    
- Gain
    
- Noise cancellation
    
- Background removal
    
- Depth / time window (GP8000 only)
    

The image returned will be of the resolution provided by the user

This endpoint can be called at any time if data is available.""".strip()

        export_ascan_tooltip = """Get an A-Scan as a CSV.

- For a line scan, given a distance from the start.
    
- For a superline scan (GP8100 only), given a distance from the start
and a channel (A-F)
    
- For an area scan, given a line / column ID and a distance from the
start of the line / column (= X and Y coordinate)
    
    - For GP8100, an additional channel (A-F) is required
        
- The returned CSV contains the full raw data of a-scan.""".strip()

        return {
            'probe': [
                {
                    'label': 'Connect to probe',
                    'method': 'POST',
                    'path': '/probe/connect',
                    'body': {'serialNumber': 'GP88-007-0081', 'ip': '192.168.1.99'},
                    'description': 'Connect to the GPR probe at its static IP using the provided serial number (no manual accept on the GP App).',
                    'tooltip': probe_connect_tooltip,
                },
                {
                    'label': 'Disconnect probe',
                    'method': 'POST',
                    'path': '/probe/disconnect',
                    'body': None,
                    'description': 'Disconnect from the currently connected probe.',
                    'tooltip': "Disconnects from the currently connected probe.",
                },
                {
                    'label': 'Get probe status',
                    'method': 'GET',
                    'path': '/probe',
                    'body': None,
                    'description': 'Get the current probe connection status and probe details when connected.',
                    'tooltip': probe_status_tooltip,
                },
            ],
            'line': [
                {
                    'label': 'Start line',
                    'method': 'POST',
                    'path': '/measurement/line/start',
                    'body': None,
                    'description': 'Start the current line. The probe should wake up if needed.',
                    'tooltip': """Start line.

This works for any measurement type. If the device is in sleep mode, it
should wake it up and return only when the device is ready and a-scans
can be fed to the app.""".strip(),
                },
                {
                    'label': 'Stop line',
                    'method': 'POST',
                    'path': '/measurement/line/stop',
                    'body': None,
                    'description': 'Stop the current line. In Area Scan it does not advance until the next line is started.',
                    'tooltip': """Stop line. In area scan, this should **not** move to the next line until
it has been started.

This works for any measurement type. If the device is in sleep mode, it
should wake it up and return only when the device is ready and a-scans
can be fed to the app.""".strip(),
                },
                {
                    'label': 'Pause line',
                    'method': 'POST',
                    'path': '/measurement/line/pause',
                    'body': None,
                    'description': 'Pause the current measurement line.',
                    'tooltip': """Pauses current line.

This works for any measurement type. If the device is in sleep mode, it
should wake it up and return only when the device is ready and a-scans
can be fed to the app.""".strip(),
                },
                {
                    'label': 'Unpause line',
                    'method': 'POST',
                    'path': '/measurement/line/unpause',
                    'body': None,
                    'description': 'Resume a paused measurement line.',
                    'tooltip': """Unpauses current line.

Only works if the current line has been paused""".strip(),
                },
                {
                    'label': 'Get current line',
                    'method': 'GET',
                    'path': '/measurement/line',
                    'body': None,
                    'description': 'Get the current line status, scan count, length, and line index.',
                    'tooltip': line_get_tooltip,
                },
                {
                    'label': 'Delete current line',
                    'method': 'DELETE',
                    'path': '/measurement/line',
                    'body': None,
                    'description': 'Delete the current line and move back to the previous line. Area Scan only.',
                    'tooltip': """Deletes the current line being measured. Sets the current line to the
previous line.

Only available for Area Scan.""".strip(),
                },
            ],
            'presets': [
                {
                    'label': 'Set Fixed Step',
                    'method': 'POST',
                    'path': '/measurement/presets',
                    'body': {'mode': 'FIXED_STEP', 'repetitionRate': 0.5, 'unit': 'METRIC'},
                    'description': 'Set measurement presets for fixed-step acquisition before data is added.',
                    'tooltip': presets_tooltip,
                },
                {
                    'label': 'Set Time Trigger',
                    'method': 'POST',
                    'path': '/measurement/presets',
                    'body': {'mode': 'TIMED', 'scanFrequency': 0.5, 'unit': 'METRIC'},
                    'description': 'Set measurement presets for time-triggered acquisition. Swagger examples use scanFrequency for this mode.',
                    'tooltip': presets_tooltip,
                },
                {
                    'label': 'Set External Trigger',
                    'method': 'POST',
                    'path': '/measurement/presets',
                    'body': {'mode': 'EXTERNAL'},
                    'description': 'Set measurement presets for external triggering. Available for GP8800 according to the Swagger examples.',
                    'tooltip': presets_tooltip,
                },
            ],
            'measurements': [
                {
                    'label': 'Start measurement',
                    'method': 'POST',
                    'path': '/measurement/start',
                    'body': {'type': 'LINE_SCAN', 'name': 'GPR API Test'},
                    'description': 'Create and start a new measurement session.',
                    'tooltip': measurement_start_tooltip,
                },
                {
                    'label': 'Stop measurement',
                    'method': 'POST',
                    'path': '/measurement/stop',
                    'body': None,
                    'description': 'Stop the current measurement and leave the measurement screen.',
                    'tooltip': """Stop the measurement. This will exit from the measurement screen and
return to the home screen.""".strip(),
                },
                {
                    'label': 'Delete measurement',
                    'method': 'DELETE',
                    'path': '/measurement',
                    'body': None,
                    'description': 'Delete the current measurement. The API description says a new measurement is created afterward.',
                    'tooltip': "Deletes the current measurement and creates a new one.",
                },
                {
                    'label': 'Trigger sync',
                    'method': 'POST',
                    'path': '/measurement/sync',
                    'body': None,
                    'description': 'Sync the current measurement to Workspace after the line has been stopped.',
                    'tooltip': """Triggers a sync of the current measurement to Workspace.

This endpoint can only be called when line has been stopped.

This endpoint locks the UI of the GP App during syncing. Requires GP App
to have access to the internet.""".strip(),
                },
                {
                    'label': 'Get measurement info',
                    'method': 'GET',
                    'path': '/measurement/info',
                    'body': None,
                    'description': 'Get current measurement metadata and settings.',
                    'tooltip': "Gets the current measurement information",
                },
                {
                    'label': 'Set display params',
                    'method': 'POST',
                    'path': '/measurement/display',
                    'body': {'view': 'B_SCAN', 'colorMap': {'scheme': 'COOL', 'brightness': 0}},
                    'description': 'Set display parameters for a measurement view, such as the active colormap.',
                    'tooltip': display_tooltip,
                },
                {
                    'label': 'Set processing params',
                    'method': 'POST',
                    'path': '/measurement/processing',
                    'body': {
                        'gain': {'view': 'B_SCAN', 'autoGain': True},
                        'noiseCancellation': True,
                        'backgroundRemovalDepth': 0,
                        'dielectricConstant': 6,
                    },
                    'description': 'Set image processing parameters such as gain, noise cancellation, and dielectric constant.',
                    'tooltip': processing_tooltip,
                },
            ],
            'export': [
                {
                    'label': 'Export raw data',
                    'method': 'POST',
                    'path': '/measurement/export/raw',
                    'body': None,
                    'description': 'Export raw measurement data as an offline SEG-Y zip package.',
                    'download_extension': 'zip',
                    'tooltip': """Exports raw data of the measurement.

Generates a local (offline) SEG-Y export of the entire measurement. The
result is a zip file containing all b-scans, along with a CSV.""".strip(),
                },
                {
                    'label': 'Get B-Scan',
                    'method': 'POST',
                    'path': '/measurement/export/bscan',
                    'body': {'migrated': True},
                    'description': 'Export a B-Scan PNG. Additional channel or line fields may be needed for some measurement types.',
                    'download_extension': 'png',
                    'tooltip': export_bscan_tooltip,
                },
                {
                    'label': 'Get C-Scan',
                    'method': 'POST',
                    'path': '/measurement/export/cscan',
                    'body': {'width': 300, 'height': 300},
                    'description': 'Export a C-Scan PNG. This is only available for Area Scan measurements.',
                    'download_extension': 'png',
                    'tooltip': export_cscan_tooltip,
                },
                {
                    'label': 'Get A-Scan',
                    'method': 'POST',
                    'path': '/measurement/export/ascan',
                    'body': {'index': 0},
                    'description': 'Export an A-Scan CSV. Additional channel or line fields may be needed for some measurement types.',
                    'download_extension': 'csv',
                    'tooltip': export_ascan_tooltip,
                },
            ],
        }

    def _create_gpr_api_test_tab(self):
        """Create the Sensors tab UI (GPR API test + hyperspectral camera)."""
        gpr_tab = QWidget()
        gpr_tab_layout = QVBoxLayout(gpr_tab)

        sensors_layout = QHBoxLayout()
        gpr_tab_layout.addLayout(sensors_layout)

        gpr_panel = QGroupBox("GPR API Test")
        gpr_panel_layout = QVBoxLayout()
        gpr_panel.setLayout(gpr_panel_layout)
        sensors_layout.addWidget(gpr_panel, 1)

        hyperspectral_panel = QGroupBox("Hyperspectral")
        hyperspectral_panel_layout = QVBoxLayout()
        hyperspectral_panel.setLayout(hyperspectral_panel_layout)

        hyperspectral_buttons_layout = QHBoxLayout()

        self.btn_hyperspectral_camera = QPushButton("Camera and Calibration")
        self.btn_hyperspectral_camera.setToolTip("ros2 run arm_control hyperspectral_node")
        self.btn_hyperspectral_camera.clicked.connect(
            lambda: self._toggle_sensors_process(
                'hyperspectral_camera',
                self.btn_hyperspectral_camera,
                'Camera & Calibration',
                'ros2',
                ['run', 'arm_control', 'hyperspectral_node'],
            )
        )
        hyperspectral_buttons_layout.addWidget(self.btn_hyperspectral_camera)

        self.btn_hyperspectral_inference = QPushButton("AI Inference")
        self.btn_hyperspectral_inference.setToolTip("ros2 run arm_control ml_inference_node")
        self.btn_hyperspectral_inference.clicked.connect(
            lambda: self._toggle_sensors_process(
                'hyperspectral_inference',
                self.btn_hyperspectral_inference,
                'AI Inference',
                'ros2',
                ['run', 'arm_control', 'ml_inference_node'],
            )
        )
        hyperspectral_buttons_layout.addWidget(self.btn_hyperspectral_inference)
        hyperspectral_panel_layout.addLayout(hyperspectral_buttons_layout)

        inspection_manager_box = QGroupBox("Inspection Manager")
        inspection_manager_layout = QVBoxLayout()
        inspection_manager_box.setLayout(inspection_manager_layout)

        focus_speed_layout = QHBoxLayout()
        focus_speed_layout.addWidget(QLabel("Focus Speed:"))
        self.focus_speed_combo = QComboBox()
        self.focus_speed_combo.addItem("140000 (Default)", 140000)
        self.focus_speed_combo.addItem("80000", 80000)
        self.focus_speed_combo.addItem("210000", 210000)
        self.focus_speed_combo.addItem("Custom", None)
        self.focus_speed_combo.currentIndexChanged.connect(self._update_focus_speed_controls)
        focus_speed_layout.addWidget(self.focus_speed_combo)

        self.focus_speed_input = QLineEdit("140000")
        self.focus_speed_input.setValidator(QIntValidator(1, 10000000, self))
        self.focus_speed_input.setPlaceholderText("Enter focus speed")
        self.focus_speed_input.setMaximumWidth(140)
        self.focus_speed_input.setVisible(False)
        self.focus_speed_input.textChanged.connect(self._update_focus_speed_controls)
        focus_speed_layout.addWidget(self.focus_speed_input)

        self.btn_focus_optical_calibration = QPushButton("Focusing and Optical Calibration Test")
        self.btn_focus_optical_calibration.clicked.connect(self.toggle_focus_optical_calibration_test)
        focus_speed_layout.addWidget(self.btn_focus_optical_calibration)
        inspection_manager_layout.addLayout(focus_speed_layout)

        collect_separator = QFrame()
        collect_separator.setFrameShape(QFrame.HLine)
        collect_separator.setFrameShadow(QFrame.Sunken)
        inspection_manager_layout.addWidget(collect_separator)

        collect_row_one = QHBoxLayout()
        self.collect_training_label_input = QLineEdit()
        self.collect_training_label_input.setPlaceholderText("Fusta")
        self.collect_training_label_input.textChanged.connect(self._update_collect_training_controls)
        collect_row_one.addWidget(QLabel("Label:"))
        collect_row_one.addWidget(self.collect_training_label_input)

        self.collect_training_zone_input = QLineEdit()
        self.collect_training_zone_input.setPlaceholderText("wall1")
        self.collect_training_zone_input.textChanged.connect(self._update_collect_training_controls)
        collect_row_one.addWidget(QLabel("Zone:"))
        collect_row_one.addWidget(self.collect_training_zone_input)
        inspection_manager_layout.addLayout(collect_row_one)

        collect_row_two = QHBoxLayout()
        self.collect_training_captures_input = QSpinBox()
        self.collect_training_captures_input.setRange(1, 999)
        self.collect_training_captures_input.setValue(5)
        self.collect_training_captures_input.valueChanged.connect(self._update_collect_training_controls)
        collect_row_two.addWidget(QLabel("Captures:"))
        collect_row_two.addWidget(self.collect_training_captures_input)

        self.collect_training_delay_input = QDoubleSpinBox()
        self.collect_training_delay_input.setRange(0.0, 60.0)
        self.collect_training_delay_input.setDecimals(2)
        self.collect_training_delay_input.setSingleStep(0.1)
        self.collect_training_delay_input.setValue(0.7)
        self.collect_training_delay_input.setSuffix(" s")
        self.collect_training_delay_input.valueChanged.connect(self._update_collect_training_controls)
        collect_row_two.addWidget(QLabel("Capture Delay:"))
        collect_row_two.addWidget(self.collect_training_delay_input)
        inspection_manager_layout.addLayout(collect_row_two)

        collect_row_three = QHBoxLayout()
        self.collect_training_plot_combo = QComboBox()
        self.collect_training_plot_combo.addItem("False", False)
        self.collect_training_plot_combo.addItem("True", True)
        self.collect_training_plot_combo.currentIndexChanged.connect(self._update_collect_training_controls)
        collect_row_three.addWidget(QLabel("Plot:"))
        collect_row_three.addWidget(self.collect_training_plot_combo)

        self.collect_training_bracket_combo = QComboBox()
        self.collect_training_bracket_combo.addItem("False", False)
        self.collect_training_bracket_combo.addItem("True", True)
        self.collect_training_bracket_combo.currentIndexChanged.connect(self._update_collect_training_controls)
        collect_row_three.addWidget(QLabel("Bracket:"))
        collect_row_three.addWidget(self.collect_training_bracket_combo)
        inspection_manager_layout.addLayout(collect_row_three)

        self.btn_capture_training_data = QPushButton("Capture data for training")
        self.btn_capture_training_data.clicked.connect(self.toggle_capture_training_data)
        inspection_manager_layout.addWidget(self.btn_capture_training_data)

        predict_separator = QFrame()
        predict_separator.setFrameShape(QFrame.HLine)
        predict_separator.setFrameShadow(QFrame.Sunken)
        inspection_manager_layout.addWidget(predict_separator)

        predict_row_one = QHBoxLayout()
        self.daily_inspection_x_input = QDoubleSpinBox()
        self.daily_inspection_x_input.setRange(-1000.0, 1000.0)
        self.daily_inspection_x_input.setDecimals(3)
        self.daily_inspection_x_input.setSingleStep(0.1)
        self.daily_inspection_x_input.setValue(0.0)
        self.daily_inspection_x_input.valueChanged.connect(self._update_daily_inspection_controls)
        predict_row_one.addWidget(QLabel("X:"))
        predict_row_one.addWidget(self.daily_inspection_x_input)

        self.daily_inspection_y_input = QDoubleSpinBox()
        self.daily_inspection_y_input.setRange(-1000.0, 1000.0)
        self.daily_inspection_y_input.setDecimals(3)
        self.daily_inspection_y_input.setSingleStep(0.1)
        self.daily_inspection_y_input.setValue(0.0)
        self.daily_inspection_y_input.valueChanged.connect(self._update_daily_inspection_controls)
        predict_row_one.addWidget(QLabel("Y:"))
        predict_row_one.addWidget(self.daily_inspection_y_input)

        self.daily_inspection_z_input = QDoubleSpinBox()
        self.daily_inspection_z_input.setRange(-1000.0, 1000.0)
        self.daily_inspection_z_input.setDecimals(3)
        self.daily_inspection_z_input.setSingleStep(0.1)
        self.daily_inspection_z_input.setValue(0.0)
        self.daily_inspection_z_input.valueChanged.connect(self._update_daily_inspection_controls)
        predict_row_one.addWidget(QLabel("Z:"))
        predict_row_one.addWidget(self.daily_inspection_z_input)
        inspection_manager_layout.addLayout(predict_row_one)

        predict_row_two = QHBoxLayout()
        self.daily_inspection_zone_input = QLineEdit()
        self.daily_inspection_zone_input.setPlaceholderText("wall1")
        self.daily_inspection_zone_input.textChanged.connect(self._update_daily_inspection_controls)
        predict_row_two.addWidget(QLabel("Zone:"))
        predict_row_two.addWidget(self.daily_inspection_zone_input)

        self.daily_inspection_captures_input = QSpinBox()
        self.daily_inspection_captures_input.setRange(1, 999)
        self.daily_inspection_captures_input.setValue(5)
        self.daily_inspection_captures_input.valueChanged.connect(self._update_daily_inspection_controls)
        predict_row_two.addWidget(QLabel("Captures:"))
        predict_row_two.addWidget(self.daily_inspection_captures_input)
        inspection_manager_layout.addLayout(predict_row_two)

        predict_row_three = QHBoxLayout()
        self.daily_inspection_plot_combo = QComboBox()
        self.daily_inspection_plot_combo.addItem("False", False)
        self.daily_inspection_plot_combo.addItem("True", True)
        self.daily_inspection_plot_combo.currentIndexChanged.connect(self._update_daily_inspection_controls)
        predict_row_three.addWidget(QLabel("Plot:"))
        predict_row_three.addWidget(self.daily_inspection_plot_combo)
        predict_row_three.addStretch()
        inspection_manager_layout.addLayout(predict_row_three)

        self.btn_daily_inspection = QPushButton("Daily Inspection")
        self.btn_daily_inspection.clicked.connect(self.toggle_daily_inspection)
        inspection_manager_layout.addWidget(self.btn_daily_inspection)

        hyperspectral_panel_layout.addWidget(inspection_manager_box)
        self._update_focus_speed_controls()
        self._update_collect_training_controls()
        self._update_daily_inspection_controls()

        hyperspectral_panel_layout.addStretch()
        sensors_layout.addWidget(hyperspectral_panel, 1)

        gpr_base_url_layout = QHBoxLayout()
        gpr_base_url_layout.addWidget(QLabel("Base URL:"))
        self.gpr_base_url_input = QLineEdit("http://192.168.1.239:9000")
        self.gpr_base_url_input.setPlaceholderText("http://192.168.1.239:9000")
        self.gpr_base_url_input.setToolTip("Base URL for the GPR HTTP server.")
        gpr_base_url_layout.addWidget(self.gpr_base_url_input)
        gpr_base_url_layout.addStretch()
        gpr_panel_layout.addLayout(gpr_base_url_layout)

        gpr_groups_layout = QGridLayout()
        gpr_groups_layout.setHorizontalSpacing(12)
        gpr_groups_layout.setVerticalSpacing(12)
        # Two columns: the GPR panel now shares the tab width with the
        # hyperspectral panel, so 'presets' drops to its own row.
        group_positions = [
            ('probe', 'Probe', 0, 0),
            ('line', 'Line', 0, 1),
            ('measurements', 'Measurements', 1, 0),
            ('presets', 'Presets', 2, 0),
            ('export', 'Export', 1, 1),
        ]
        for group_key, title, row, col in group_positions:
            gpr_groups_layout.addWidget(self._create_gpr_group_box(group_key, title), row, col)
        gpr_groups_layout.setColumnStretch(0, 1)
        gpr_groups_layout.setColumnStretch(1, 1)
        gpr_groups_layout.setColumnStretch(2, 1)
        gpr_panel_layout.addLayout(gpr_groups_layout)

        self.gpr_status_text = QTextEdit()
        self.gpr_status_text.setReadOnly(True)
        self.gpr_status_text.setAcceptRichText(True)
        self.gpr_status_text.setStyleSheet(
            "background-color: #22272e; color: #adbac7; border: 1px solid #444c56; "
            "font-family: 'Courier New', monospace; white-space: pre;"
        )
        font_metrics = QFontMetrics(self.gpr_status_text.font())
        tab_width = font_metrics.horizontalAdvance(' ') * 8
        self.gpr_status_text.setTabStopDistance(tab_width)

        gpr_status_header = QHBoxLayout()
        gpr_status_header.addWidget(QLabel("Sensors - Command Output"))
        gpr_status_header.addStretch()
        gpr_status_header.addWidget(QLabel("Filter:"))
        self.gpr_search_input = QLineEdit()
        self.gpr_search_input.setPlaceholderText("Filter output lines...")
        self.gpr_search_input.setMaximumWidth(200)
        self.gpr_search_input.textChanged.connect(lambda: self._log_apply_filter(self.gpr_status_text))
        gpr_status_header.addWidget(self.gpr_search_input)
        self.tab_filter_inputs[id(self.gpr_status_text)] = self.gpr_search_input

        self.btn_restore_gpr_status = QPushButton("Restore")
        self.btn_restore_gpr_status.clicked.connect(self.restore_gpr_status)
        self.btn_restore_gpr_status.setMaximumWidth(80)
        self.btn_restore_gpr_status.setVisible(False)
        gpr_status_header.addWidget(self.btn_restore_gpr_status)

        btn_clear_gpr_status = QPushButton("Clear")
        btn_clear_gpr_status.clicked.connect(self.clear_gpr_status)
        btn_clear_gpr_status.setMaximumWidth(80)
        gpr_status_header.addWidget(btn_clear_gpr_status)

        gpr_tab_layout.addLayout(gpr_status_header)
        gpr_tab_layout.addWidget(self.gpr_status_text, 1)

        sensors_input_row = QHBoxLayout()
        sensors_input_row.addWidget(QLabel("Send input:"))
        self.sensors_stdin_input = QLineEdit()
        self.sensors_stdin_input.setPlaceholderText(
            "Type input for a running hyperspectral process and press Enter (leave blank to send Enter)..."
        )
        self.sensors_stdin_input.setEnabled(False)
        self.sensors_stdin_input.returnPressed.connect(self._send_sensors_input)
        self.sensors_stdin_input.installEventFilter(self)
        sensors_input_row.addWidget(self.sensors_stdin_input)

        self.btn_sensors_send_input = QPushButton("Send")
        self.btn_sensors_send_input.setMaximumWidth(70)
        self.btn_sensors_send_input.setEnabled(False)
        self.btn_sensors_send_input.clicked.connect(self._send_sensors_input)
        sensors_input_row.addWidget(self.btn_sensors_send_input)
        gpr_tab_layout.addLayout(sensors_input_row)

        return gpr_tab

    def _create_gpr_group_box(self, group_key, title):
        """Create a labeled group box with a request combobox and send button."""
        group_box = QGroupBox(title)
        group_layout = QVBoxLayout()
        group_box.setLayout(group_layout)

        request_combo = QComboBox()
        request_combo.setMinimumWidth(220)
        self._populate_gpr_request_combo(request_combo, self.gpr_request_groups[group_key])
        group_layout.addWidget(request_combo)

        send_button = QPushButton("Send")
        send_button.clicked.connect(
            lambda _, combo=request_combo, button=send_button: self.send_gpr_request(combo, button)
        )
        group_layout.addWidget(send_button)
        group_layout.addStretch()

        self.gpr_group_combos[group_key] = request_combo
        return group_box

    def _toggle_sensors_process(self, process_key, button, name, program, args):
        """Toggle a Sensors-tab process and stream output to the shared status pane."""
        if process_key in self.process_map:
            process = self.process_map[process_key]
            try:
                process.finished.disconnect()
            except Exception:
                pass

            process.terminate()
            process.waitForFinished(3000)
            if process.state() == QProcess.Running:
                process.kill()
                process.waitForFinished(2000)

            if process_key in self.process_map:
                del self.process_map[process_key]
            self._remove_sensors_process_key(process_key)
            process.deleteLater()

            button.setStyleSheet("")
            self._log_append(self.gpr_status_text, f"⏹ Stopped {name}")
            self._sensors_set_input_enabled(self._get_active_sensors_input_process() is not None)
            return

        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(lambda: self._handle_sensors_output(process))
        process.finished.connect(
            lambda: self._on_sensors_process_finished(process_key, button, name)
        )

        cmd_str = program + ' ' + ' '.join(args)
        self._log_append(self.gpr_status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        process.start(program, args)
        self.process_map[process_key] = process
        self._remember_sensors_process_key(process_key)
        button.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
        self._sensors_set_input_enabled(True)

    def _handle_sensors_output(self, process):
        """Append Sensors-tab process output to the shared status pane."""
        output = process.readAllStandardOutput().data().decode()
        if output:
            for line in output.split('\n'):
                if 'process has died' in line and 'exit code -9' in line:
                    continue
                self._log_append(self.gpr_status_text, self._ansi_to_html(line))

    def _on_sensors_process_finished(self, process_key, button, name):
        """Reset Sensors-tab process button state when a process exits."""
        if process_key in self.process_map:
            process = self.process_map.pop(process_key)
            self._remove_sensors_process_key(process_key)
            button.setStyleSheet("")
            self._log_append(self.gpr_status_text, f"⚠ {name} exited")
            process.deleteLater()
            self._sensors_set_input_enabled(self._get_active_sensors_input_process() is not None)

    def _remember_sensors_process_key(self, process_key):
        """Track Sensors-tab process start order for stdin routing."""
        if not hasattr(self, '_sensors_process_order'):
            self._sensors_process_order = []
        self._remove_sensors_process_key(process_key)
        self._sensors_process_order.append(process_key)

    def _remove_sensors_process_key(self, process_key):
        """Drop a Sensors-tab process key from the stdin routing order."""
        if not hasattr(self, '_sensors_process_order'):
            return
        self._sensors_process_order = [key for key in self._sensors_process_order if key != process_key]

    def _get_active_sensors_input_process(self):
        """Return the most recent running Sensors-tab process that can receive stdin."""
        candidate_keys = getattr(self, '_sensors_process_order', [])
        for process_key in reversed(candidate_keys):
            process = self.process_map.get(process_key)
            if process is not None and process.state() == QProcess.Running:
                return process
        return None

    def _sensors_set_input_enabled(self, enabled: bool):
        """Enable or disable the Sensors-tab stdin controls."""
        if hasattr(self, 'sensors_stdin_input'):
            self.sensors_stdin_input.setEnabled(enabled)
            if not enabled:
                self.sensors_stdin_input.clear()
        if hasattr(self, 'btn_sensors_send_input'):
            self.btn_sensors_send_input.setEnabled(enabled)

    def _send_sensors_input(self):
        """Send user input to the active Sensors-tab process, allowing blank Enter sends."""
        target = self._get_active_sensors_input_process()
        if target is None:
            self._log_append(
                self.gpr_status_text,
                "<span style='color: #f47067;'>⚠ No running hyperspectral process to send input to</span>",
            )
            self._sensors_set_input_enabled(False)
            return

        text = self.sensors_stdin_input.text()
        target.write((text + '\n').encode())
        display_text = text if text else '<ENTER>'
        self._log_append(
            self.gpr_status_text,
            f"<span style='color: #76e3ea;'>▷ {html.escape(display_text)}</span>",
        )
        self.sensors_stdin_input.clear()

    def eventFilter(self, obj, event):
        """Handle Enter/Return explicitly for the Sensors stdin field."""
        if (
            obj is getattr(self, 'sensors_stdin_input', None)
            and event.type() == QEvent.KeyPress
            and event.key() in (Qt.Key_Return, Qt.Key_Enter)
        ):
            self._send_sensors_input()
            return True
        return super().eventFilter(obj, event)

    def _get_focus_speed_value(self):
        """Return the currently selected focus speed for the inspection manager focus test."""
        selected_value = self.focus_speed_combo.currentData() if hasattr(self, 'focus_speed_combo') else 140000
        if selected_value is not None:
            return selected_value

        custom_text = self.focus_speed_input.text().strip() if hasattr(self, 'focus_speed_input') else ''
        if custom_text.isdigit():
            return int(custom_text)
        return 140000

    def _update_focus_speed_controls(self):
        """Keep the focus-speed controls and tooltip in sync with the selected value."""
        if not hasattr(self, 'focus_speed_combo'):
            return

        is_custom = self.focus_speed_combo.currentData() is None
        if hasattr(self, 'focus_speed_input'):
            self.focus_speed_input.setVisible(is_custom)

        focus_speed = self._get_focus_speed_value()
        command = (
            'ros2 run arm_control inspection_manager '
            f'--mode focus --focus-speed {focus_speed}'
        )
        if hasattr(self, 'btn_focus_optical_calibration'):
            self.btn_focus_optical_calibration.setToolTip(command)

    def toggle_focus_optical_calibration_test(self):
        """Toggle the inspection manager focus-mode test using the selected focus speed."""
        focus_speed = self._get_focus_speed_value()
        self._toggle_sensors_process(
            'inspection_manager_focus_test',
            self.btn_focus_optical_calibration,
            'Focusing and Optical Calibration Test',
            'ros2',
            ['run', 'arm_control', 'inspection_manager', '--mode', 'focus', '--focus-speed', str(focus_speed)],
        )

    def _format_collect_training_delay(self):
        """Return the capture-delay value without unnecessary trailing zeroes."""
        delay_value = self.collect_training_delay_input.value() if hasattr(self, 'collect_training_delay_input') else 0.7
        return f"{delay_value:.2f}".rstrip('0').rstrip('.')

    @staticmethod
    def _format_float_argument(value):
        """Return a compact string representation for a float CLI argument."""
        return f"{value:.3f}".rstrip('0').rstrip('.')

    def _build_collect_training_args(self, include_placeholder_values=False):
        """Build the inspection_manager collect-mode arguments from the UI state."""
        label = ''
        zone = ''
        if hasattr(self, 'collect_training_label_input'):
            label = self.collect_training_label_input.text().strip()
        if hasattr(self, 'collect_training_zone_input'):
            zone = self.collect_training_zone_input.text().strip()

        if include_placeholder_values:
            if not label and hasattr(self, 'collect_training_label_input'):
                label = self.collect_training_label_input.placeholderText().strip()
            if not zone and hasattr(self, 'collect_training_zone_input'):
                zone = self.collect_training_zone_input.placeholderText().strip()

        args = ['run', 'arm_control', 'inspection_manager', '--mode', 'collect']
        if label:
            args.extend(['--label', label])
        if zone:
            args.extend(['--zone', zone])

        if hasattr(self, 'collect_training_captures_input'):
            captures = self.collect_training_captures_input.value()
            if captures != 5:
                args.extend(['--captures', str(captures)])

        if hasattr(self, 'collect_training_delay_input'):
            delay_value = self.collect_training_delay_input.value()
            if abs(delay_value - 0.7) > 1e-9:
                args.extend(['--capture-delay', self._format_collect_training_delay()])

        if hasattr(self, 'collect_training_plot_combo') and self.collect_training_plot_combo.currentData():
            args.append('--plot')
        if hasattr(self, 'collect_training_bracket_combo') and self.collect_training_bracket_combo.currentData():
            args.append('--bracket')

        return args

    def _update_collect_training_controls(self):
        """Keep the collect-mode button tooltip aligned with the current form values."""
        if not hasattr(self, 'btn_capture_training_data'):
            return

        args = self._build_collect_training_args(include_placeholder_values=True)
        command = 'ros2 ' + ' '.join(shlex.quote(arg) for arg in args)
        self.btn_capture_training_data.setToolTip(command)

    def toggle_capture_training_data(self):
        """Toggle inspection_manager collect mode using the current training-capture form values."""
        label = self.collect_training_label_input.text().strip() if hasattr(self, 'collect_training_label_input') else ''
        zone = self.collect_training_zone_input.text().strip() if hasattr(self, 'collect_training_zone_input') else ''

        if not label or not zone:
            QMessageBox.warning(
                self,
                'Capture data for training',
                'Label and Zone are required before starting the training capture.',
            )
            return

        self._toggle_sensors_process(
            'inspection_manager_collect_training',
            self.btn_capture_training_data,
            'Capture data for training',
            'ros2',
            self._build_collect_training_args(),
        )

    def _build_daily_inspection_args(self, include_placeholder_values=False):
        """Build the inspection_manager predict-mode arguments from the UI state."""
        x_value = self.daily_inspection_x_input.value() if hasattr(self, 'daily_inspection_x_input') else 0.0
        y_value = self.daily_inspection_y_input.value() if hasattr(self, 'daily_inspection_y_input') else 0.0
        z_value = self.daily_inspection_z_input.value() if hasattr(self, 'daily_inspection_z_input') else 0.0

        zone = ''
        if hasattr(self, 'daily_inspection_zone_input'):
            zone = self.daily_inspection_zone_input.text().strip()
        if include_placeholder_values and not zone and hasattr(self, 'daily_inspection_zone_input'):
            zone = self.daily_inspection_zone_input.placeholderText().strip()

        args = [
            'run',
            'arm_control',
            'inspection_manager',
            self._format_float_argument(x_value),
            self._format_float_argument(y_value),
            self._format_float_argument(z_value),
            '--mode',
            'predict',
        ]

        if zone:
            args.extend(['--zone', zone])

        if hasattr(self, 'daily_inspection_captures_input'):
            captures = self.daily_inspection_captures_input.value()
            if captures != 5:
                args.extend(['--captures', str(captures)])

        if hasattr(self, 'daily_inspection_plot_combo') and self.daily_inspection_plot_combo.currentData():
            args.append('--plot')

        return args

    def _update_daily_inspection_controls(self):
        """Keep the predict-mode button tooltip aligned with the current form values."""
        if not hasattr(self, 'btn_daily_inspection'):
            return

        args = self._build_daily_inspection_args(include_placeholder_values=True)
        command = 'ros2 ' + ' '.join(shlex.quote(arg) for arg in args)
        self.btn_daily_inspection.setToolTip(command)

    def toggle_daily_inspection(self):
        """Toggle inspection_manager predict mode using the current daily inspection form values."""
        zone = self.daily_inspection_zone_input.text().strip() if hasattr(self, 'daily_inspection_zone_input') else ''
        if not zone:
            QMessageBox.warning(
                self,
                'Daily Inspection',
                'Zone is required before starting the daily inspection.',
            )
            return

        self._toggle_sensors_process(
            'inspection_manager_daily_inspection',
            self.btn_daily_inspection,
            'Daily Inspection',
            'ros2',
            self._build_daily_inspection_args(),
        )

    def _populate_gpr_request_combo(self, combo, requests):
        """Populate a GPR request combobox with tooltip metadata."""
        for request in requests:
            combo.addItem(request['label'], request)
            item_index = combo.count() - 1
            combo.setItemData(item_index, request.get('tooltip', request['description']), Qt.ToolTipRole)

        combo.currentIndexChanged.connect(lambda _, c=combo: self._update_gpr_combo_tooltip(c))
        self._update_gpr_combo_tooltip(combo)

    def _update_gpr_combo_tooltip(self, combo):
        """Keep the combobox tooltip aligned with the selected request."""
        request = combo.currentData()
        combo.setToolTip(request.get('tooltip', request['description']) if request else "")

    def _get_gpr_download_dir(self):
        """Return the directory used for downloaded GPR API artifacts."""
        return os.path.expanduser('~/Downloads/GP_API_Test')

    def _build_gpr_download_path(self, request):
        """Build a timestamped download path for file-based GPR API responses."""
        download_dir = self._get_gpr_download_dir()
        safe_stem = request['path'].strip('/').replace('/', '_') or 'gpr_download'
        timestamp = time.strftime('%Y%m%d_%H%M%S')
        extension = request['download_extension']
        return os.path.join(download_dir, f'{safe_stem}_{timestamp}.{extension}')

    def _populate_gpr_request_combo(self, combo, requests):
        """Populate a GPR request combobox with tooltip metadata."""
        for request in requests:
            combo.addItem(request['label'], request)
            item_index = combo.count() - 1
            combo.setItemData(item_index, request.get('tooltip', request['description']), Qt.ToolTipRole)

        combo.currentIndexChanged.connect(lambda _, c=combo: self._update_gpr_combo_tooltip(c))
        self._update_gpr_combo_tooltip(combo)

    def _update_gpr_combo_tooltip(self, combo):
        """Keep the combobox tooltip aligned with the selected request."""
        request = combo.currentData()
        combo.setToolTip(request.get('tooltip', request['description']) if request else "")

    def _get_gpr_download_dir(self):
        """Return the directory used for downloaded GPR API artifacts."""
        return os.path.expanduser('~/Downloads/GP_API_Test')

    def _build_gpr_download_path(self, request):
        """Build a timestamped download path for file-based GPR API responses."""
        download_dir = self._get_gpr_download_dir()
        safe_stem = request['path'].strip('/').replace('/', '_') or 'gpr_download'
        timestamp = time.strftime('%Y%m%d_%H%M%S')
        extension = request['download_extension']
        return os.path.join(download_dir, f'{safe_stem}_{timestamp}.{extension}')

    def _describe_gpr_download(self, output_path):
        """One line about a downloaded response: size, path and, for the raw
        export zip, the files inside (the .sgy + .csv sidecar the processing
        needs) -- never the bytes themselves."""
        try:
            size = os.path.getsize(output_path)
        except OSError:
            return f"saved response to {output_path}"
        text = f"saved {size:,} bytes to {output_path}"
        if output_path.lower().endswith('.zip'):
            try:
                import zipfile
                with zipfile.ZipFile(output_path) as zf:
                    members = [m for m in zf.infolist() if not m.is_dir()]
                listing = ', '.join(
                    f"{os.path.basename(m.filename)} ({m.file_size:,} B)" for m in members
                )
                text += f" — {len(members)} file(s): {listing}"
            except zipfile.BadZipFile:
                text += " — not a zip archive (check the app's response)"
        return text

    def _extract_gpr_http_status(self, output_text):
        """Extract the curl write-out HTTP status code from buffered output."""
        match = re.search(r'HTTP_STATUS:(\d{3})', output_text or '')
        return int(match.group(1)) if match else None

    def send_gpr_request(self, combo, button):
        """Send the selected GPR HTTP request using curl."""
        request = combo.currentData()
        if not request:
            self._log_append(
                self.gpr_status_text,
                "<span style='color: #c69026;'>⚠ No GPR request selected</span>",
            )
            return

        base_url = self.gpr_base_url_input.text().strip().rstrip('/')
        if not base_url:
            self._log_append(
                self.gpr_status_text,
                "<span style='color: #c69026;'>⚠ Base URL is empty</span>",
            )
            return

        url = f"{base_url}{request['path']}"
        output_path = None
        if request.get('download_extension'):
            download_dir = self._get_gpr_download_dir()
            try:
                os.makedirs(download_dir, exist_ok=True)
            except OSError as exc:
                self._log_append(
                    self.gpr_status_text,
                    f"<span style='color: #f47067;'>✗ Could not create download directory {html.escape(download_dir)}: {html.escape(str(exc))}</span>",
                )
                return
            output_path = self._build_gpr_download_path(request)

        args = [
            '--silent',
            '--show-error',
            '--location',
            '--max-time',
            '30',
            '--request',
            request['method'],
            url,
            '--write-out',
            '\nHTTP_STATUS:%{http_code}\n',
        ]

        if request['body'] is not None:
            payload = json.dumps(request['body'], separators=(',', ':'))
            args.extend([
                '--header',
                'Content-Type: application/json',
                '--data',
                payload,
            ])

        if output_path:
            args.extend(['--output', output_path])

        cmd_str = 'curl ' + ' '.join(shlex.quote(arg) for arg in args)
        self._log_append(
            self.gpr_status_text,
            f"<b style='color: #57ab5a;'>▶ {html.escape(cmd_str)}</b>",
        )
        self._log_append(
            self.gpr_status_text,
            f"<span style='color: #76e3ea;'>Request: {html.escape(request['description'])}</span>",
        )
        if output_path:
            self._log_append(
                self.gpr_status_text,
                f"<span style='color: #76e3ea;'>Saving response to: {html.escape(output_path)}</span>",
            )

        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.setProperty('had_output', False)
        process.setProperty('gpr_output_buffer', '')
        process.setProperty('gpr_output_path', output_path or '')
        process.readyReadStandardOutput.connect(lambda p=process: self.handle_gpr_output(p))
        process.finished.connect(
            lambda exit_code, exit_status, p=process, b=button: self._on_gpr_request_finished(
                p, exit_code, exit_status, b
            )
        )

        button.setEnabled(False)
        button.setText("Sending...")
        process.start('curl', args)
        self.gpr_request_processes[id(process)] = process

    def handle_gpr_output(self, process):
        """Append curl output for GPR requests to the GPR status pane."""
        output = process.readAllStandardOutput().data().decode(errors='replace')
        if not output:
            return

        process.setProperty('had_output', True)
        previous_output = process.property('gpr_output_buffer') or ''
        process.setProperty('gpr_output_buffer', previous_output + output)
        if process.property('gpr_output_path'):
            return
        self._log_append(
            self.gpr_status_text,
            (
                "<pre style=\"margin: 0; font-family: 'Courier New', monospace;\">"
                f"{html.escape(output)}</pre>"
            ),
            add_newline=False,
        )

    def _on_gpr_request_finished(self, process, exit_code, exit_status, button):
        """Restore the button state and log the curl completion status."""
        self.gpr_request_processes.pop(id(process), None)
        button.setEnabled(True)
        button.setText("Send")
        output_path = process.property('gpr_output_path') or ''
        output_text = process.property('gpr_output_buffer') or ''
        http_status = self._extract_gpr_http_status(output_text)

        if exit_code == 0:
            if http_status is not None and http_status >= 400:
                if output_path and os.path.exists(output_path):
                    try:
                        os.remove(output_path)
                    except OSError:
                        pass
                self._log_append(
                    self.gpr_status_text,
                    f"<span style='color: #f47067;'>✗ Request completed with HTTP status {http_status}</span>",
                )
            elif output_path:
                self._log_append(
                    self.gpr_status_text,
                    f"<span style='color: #57ab5a;'>✓ HTTP {http_status}: "
                    f"{html.escape(self._describe_gpr_download(output_path))}</span>",
                )
            elif not bool(process.property('had_output')):
                self._log_append(
                    self.gpr_status_text,
                    "<span style='color: #57ab5a;'>✓ Request completed (no response body)</span>",
                )
            else:
                self._log_append(
                    self.gpr_status_text,
                    "<span style='color: #57ab5a;'>✓ Request completed</span>",
                )
        else:
            if output_path and os.path.exists(output_path):
                try:
                    os.remove(output_path)
                except OSError:
                    pass
            self._log_append(
                self.gpr_status_text,
                (
                    "<span style='color: #f47067;'>"
                    f"✗ curl exited with code {exit_code}</span>"
                ),
            )

        self._log_append(self.gpr_status_text, "")
        process.deleteLater()

    def clear_gpr_status(self):
        widget = self.gpr_status_text
        self.tab_log_backups[id(widget)] = list(self.tab_log_entries.get(id(widget), []))
        self.tab_log_entries[id(widget)] = []
        widget.clear()
        self.btn_restore_gpr_status.setVisible(True)

    def restore_gpr_status(self):
        widget = self.gpr_status_text
        backup = self.tab_log_backups.get(id(widget))
        if backup:
            current = self.tab_log_entries.get(id(widget), [])
            self.tab_log_entries[id(widget)] = backup + current
            self.tab_log_backups[id(widget)] = []
            self._log_apply_filter(widget)
            self.btn_restore_gpr_status.setVisible(False)

    def toggle_arm_launch(self):
        sim_mode = self.arm_sim_mode_combo.currentText()
        hybrid_sim = 'true' if self._is_hybrid_sim_enabled(context='arm') else 'false'
        robot_ip = self._get_robot_ip_for_launch(context='arm')
        planner_backend = self._get_planner_backend(context='arm')
        namespace_arm = self._get_namespace_for_arm_launch(planner_backend)
        launch_args = [
            'launch', 'arm_control', 'arm.launch.py',
            f'robot_ip:={robot_ip}',
            f'sim:={sim_mode}',
            f'hybrid_sim:={hybrid_sim}',
            f'planner_backend:={planner_backend}',
            'mode:=arm',
        ]
        launch_args.extend(self._get_moveit_launch_args(context='arm'))
        if namespace_arm:
            launch_args.append(f'namespace_arm:={namespace_arm}')
        self._toggle_process('arm_launch', self.btn_general_launch, 'Arm',
                            'ros2', launch_args)
        
        # Update tab states
        self._update_tab_states_for_arm()

    def toggle_base_control_launch(self):
        """Toggle the base-only bringup from the Base Control tab."""
        sim_mode = self.sim_mode_combo.currentText()
        controller_type = self.controller_type_combo.currentText()
        headless = self.base_headless_combo.currentText()

        launch_args = [
            'launch', 'navi_wall', 'platform.launch.py',
            f'sim:={sim_mode}',
            'mode:=base',
            f'controller_type:={controller_type}',
            'odom_tf_from_controller:=true',
            'publish_controller_odom_tf:=true',
            'launch_rviz:=true',
            f'headless:={headless}',
        ]
        if self.base_pc2_check.isChecked():
            launch_args.append('stack:=control')
        if 'mobile_platform' not in self.process_map:
            self.btn_launch_base_robot.setProperty('uses_gazebo', sim_mode == 'true')

        self._toggle_bringup_process(
            'mobile_platform',
            self.btn_launch_base_robot,
            'Base Robot',
            launch_args,
            sim_mode,
        )
        self._update_tab_states_for_base()

    def toggle_full_control_launch(self):
        """Toggle the full mobile manipulator bringup from the Full Control tab."""
        sim_mode = self.full_control_sim_mode_combo.currentText()
        hybrid_sim = self._sync_full_control_hybrid_sim_state()
        launch_file = self._get_full_control_launch_file(hybrid_sim=hybrid_sim)
        controller_type = self.full_control_controller_type_combo.currentText()
        publish_controller_odom_tf = 'true'
        headless = self.full_control_headless_combo.currentText()
        robot_ip = self._get_robot_ip_for_launch(context='full')

        launch_args = [
            'launch', 'navi_wall', launch_file,
            'mode:=full',
            f'robot_ip:={robot_ip}',
            f'controller_type:={controller_type}',
            f'publish_controller_odom_tf:={publish_controller_odom_tf}',
            f'planner_backend:={self._get_planner_backend(context="full")}',
            f'headless:={headless}',
        ]
        if launch_file == 'oliwall_mobile_manipulator.launch.py':
            launch_args.extend([
                f'sim:={sim_mode}',
                f'hybrid_sim:={hybrid_sim}',
            ])
            if self.full_control_pc2_check.isChecked():
                launch_args.append('stack:=control')
        launch_args.extend(self._get_moveit_launch_args(context='full'))
        if 'full_mobile_manipulator' not in self.process_map:
            self.btn_full_control_launch.setProperty('uses_gazebo', sim_mode == 'true')

        self._toggle_bringup_process(
            'full_mobile_manipulator',
            self.btn_full_control_launch,
            'Full Robot',
            launch_args,
            sim_mode,
        )
        self._update_tab_states_for_full_control()

    def send_all_status_commands(self, status_text=None):
        """Send all status commands sequentially"""
        if status_text is None:
            status_text = self.status_text
        status_commands = [
            'robotmode',
            'safetystatus',
            'programState',
            'running',
            'get loaded program',
            'is in remote control'
        ]
        
        self._log_append(status_text, "=" * 50)
        self._log_append(status_text, "📋 Sending all status commands...")
        self._log_append(status_text, "=" * 50)

        success_count = 0
        for command in status_commands:
            response = self._send_robot_command(command, status_text=status_text)
            if response is not None:
                success_count += 1
            # Add a small visual separator between commands
            self._log_append(status_text, "-" * 50)

        if success_count == len(status_commands):
            self._log_append(status_text, "✓ All status commands sent")
        elif success_count == 0:
            self._log_append(status_text, "✗ All status commands failed")
        else:
            self._log_append(status_text,
                f"⚠ {success_count}/{len(status_commands)} status commands succeeded"
            )
        self._log_append(status_text, "")

    def toggle_rqt_controller(self):
        self._toggle_process('rqt_controller', self.btn_rqt_controller, 'RQT Joint Controller',
                            'ros2', ['run', 'rqt_joint_trajectory_controller', 'rqt_joint_trajectory_controller', 
                                    '--force-discover'])
 
    def toggle_arduino_sensors(self):
        sim_mode = self.arm_sim_mode_combo.currentText()
        if sim_mode == 'true':
            self._toggle_process('arduino_sensors_sim', self.btn_arduino_sensors, 'Arduino Sensors (Sim Mode)',
                                'ros2', ['run', 'arm_control', 'arduino_sensors_sim'])
        else:
            self._toggle_process('arduino_sensors', self.btn_arduino_sensors, 'Arduino Sensors',
                            'ros2', ['run', 'arm_control', 'arduino_sensors'])
 
    def toggle_vnc_viewer(self, context='arm'):
        """Toggle the VNC viewer showing the robot teach pendant screen."""
        button = self.btn_arm_vnc if context == 'arm' else self.btn_full_control_vnc
        self._toggle_process('vnc_viewer', button, 'Robot Screen',
                            'vncviewer', ['192.168.1.102'])
        process = self.process_map.get('vnc_viewer')
        if process is not None:
            # Keep both tabs' buttons in sync if the viewer window is closed directly
            process.finished.connect(self._sync_vnc_buttons)
        self._sync_vnc_buttons()

    def _sync_vnc_buttons(self):
        """Mirror the shared vnc_viewer process state on both Robot Screen buttons."""
        running = 'vnc_viewer' in self.process_map
        for button in (getattr(self, 'btn_arm_vnc', None),
                       getattr(self, 'btn_full_control_vnc', None)):
            if button is None:
                continue
            if running:
                button.setText("Stop Robot Screen")
                button.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
            else:
                button.setText("Start Robot Screen")
                button.setStyleSheet("")

    def toggle_align_ee_to_wall(self):
        self._toggle_process('align_ee_to_wall', self.btn_align_ee_to_wall, 'Align EE to Wall',
                            'ros2', ['run', 'arm_control', 'align_ee_to_wall'])
        
    def toggle_mapping(self, mode='base', button=None, sim_combo=None, controller_type_combo=None, headless_combo=None, hybrid_sim_combo=None):
        """Toggle mapping with configurable mode parameter"""
        if button is None:
            button = self.btn_launch_mapping
        if sim_combo is None:
            sim_combo = self.sim_mode_combo
        if controller_type_combo is None:
            controller_type_combo = self.controller_type_combo
        if headless_combo is None:
            headless_combo = self.base_headless_combo if mode == 'base' else self.full_control_headless_combo
        if hybrid_sim_combo is None and mode == 'full' and hasattr(self, "full_control_hybrid_sim_combo"):
            hybrid_sim_combo = self.full_control_hybrid_sim_combo
        
        sim_mode = sim_combo.currentText()
        controller_type = controller_type_combo.currentText()
        headless = headless_combo.currentText() if headless_combo else 'false'
        if mode == 'full':
            hybrid_sim = self._sync_full_control_hybrid_sim_state()
        else:
            hybrid_sim = hybrid_sim_combo.currentText() if hybrid_sim_combo else 'false'
        
        args = [
            'launch',
            'navi_wall',
            'mapping_3d.launch.py',
            f'sim:={sim_mode}',
            f'mode:={mode}',
            f'controller_type:={controller_type}',
        ]
        if mode == 'full':
            args.append(f'hybrid_sim:={hybrid_sim}')
        args.append(f'headless:={headless}')
        
        process_key = f'{mode}_mapping' if mode != 'base' else 'mapping'
        display_name = 'Mapping'
        
        self._toggle_stack_process(process_key, button, display_name, args, sim_mode)
        
        if mode == 'full':
            self._update_tab_states_for_full_control()  
        # Disable/enable localization button based on mapping state
        localization_button = self._get_localization_button_for_mode(mode)
        
        if localization_button:
            if process_key in self.process_map:
                localization_button.setEnabled(False)
            else:
                localization_button.setEnabled(True)
        
        # Update tab states only for base mode
        if mode == 'base':
            self._update_tab_states_for_base()

    
    def toggle_localization(self, mode='base', button=None, sim_combo=None, controller_type_combo=None, headless_combo=None, hybrid_sim_combo=None):
        """Toggle localization with configurable mode parameter"""
        if button is None:
            button = self.btn_launch_localization
        if sim_combo is None:
            sim_combo = self.sim_mode_combo
        if controller_type_combo is None:
            controller_type_combo = self.controller_type_combo
        if headless_combo is None:
            headless_combo = self.base_headless_combo if mode == 'base' else self.full_control_headless_combo
        if hybrid_sim_combo is None and mode == 'full' and hasattr(self, "full_control_hybrid_sim_combo"):
            hybrid_sim_combo = self.full_control_hybrid_sim_combo
        
        sim_mode = sim_combo.currentText()
        controller_type = controller_type_combo.currentText()
        headless = headless_combo.currentText() if headless_combo else 'false'
        if mode == 'full':
            hybrid_sim = self._sync_full_control_hybrid_sim_state()
        else:
            hybrid_sim = hybrid_sim_combo.currentText() if hybrid_sim_combo else 'false'
        
        process_key = f'{mode}_localization' if mode != 'base' else 'localization'
        display_name = 'Localization'
        
        localization_args = [
            'launch', 'navi_wall', 'move_robot.launch.py',
            f'sim:={sim_mode}', f'mode:={mode}', f'controller_type:={controller_type}',
        ]
        if mode == 'full':
            localization_args.append(f'hybrid_sim:={hybrid_sim}')
            localization_args.append(f'planner_backend:={self._get_planner_backend(context="full")}')
            localization_args.extend(self._get_moveit_launch_args(context='full'))
        localization_args.append(f'headless:={headless}')

        self._toggle_stack_process(process_key, button, display_name, localization_args, sim_mode)
        if mode == 'full':
            self._update_tab_states_for_full_control()
        
        # Disable/enable mapping button based on localization state
        mapping_button = self._get_mapping_button_for_mode(mode)
        disable_buttons = self._get_buttons_to_disable_for_localization(mode)
        if mapping_button:
            if process_key in self.process_map:
                mapping_button.setEnabled(False)
                # Also disable other buttons that conflict with localization
                for btn in disable_buttons:
                    btn.setEnabled(False)
            else:
                mapping_button.setEnabled(True)
                # Re-enable other buttons when localization stops
                for btn in disable_buttons:
                    btn.setEnabled(True)
        
        # Update tab states only for base mode
        if mode == 'base':
            self._update_tab_states_for_base()

 
    def toggle_view_map(self, mode='base', button=None):
        if button is None:
            button = self.btn_view_map

        # Get package path for rtabmap.db
        try:
            pkg_share = get_package_share_directory('navi_wall')
            db_path = os.path.join(pkg_share, 'maps', 'rtabmap.db')
        except Exception as e:
            status_text = self.full_control_status_text if mode == 'full' else self.base_status_text
            self._log_append(status_text, f"Error: Could not find navi_wall package: {e}")
            return
        
        process_key = 'full_view_map' if mode == 'full' else 'view_map'
        self._toggle_base_process(process_key, button, 'View map',
                                 'rtabmap-databaseViewer', [db_path])
    
    def toggle_nav2(self, mode='base', button=None, sim_combo=None, controller_type_combo=None):
        """Toggle Nav2 with configurable mode parameter"""
        if button is None:
            button = self.btn_launch_nav2
        if sim_combo is None:
            sim_combo = self.sim_mode_combo
        if controller_type_combo is None:
            controller_type_combo = self.controller_type_combo
        
        sim_mode = sim_combo.currentText()
        controller_type = controller_type_combo.currentText()
        process_key = f'{mode}_nav2' if mode != 'base' else 'nav2'
        display_name = 'Nav2'
        args = ['launch', 'navi_wall', 'navigation_launch.py',
                f'use_sim_time:={sim_mode}', f'controller_type:={controller_type}']

        if self._pc2_only_requested(process_key):
            self._toggle_pc2_only_process(process_key, button, display_name, ['ros2', *args])
        else:
            self._toggle_base_process(process_key, button, display_name, 'ros2', args)
        if mode == 'full':
            self._update_tab_states_for_full_control()
        else:
            self._update_tab_states_for_base()
            
    def toggle_exploration(self, mode='base', button=None, sim_combo=None):
        """Toggle exploration with configurable mode parameter"""
        if button is None:
            button = self.btn_launch_exploration
        if sim_combo is None:
            sim_combo = self.sim_mode_combo
        
        # Get package path for explore_params.yaml
        try:
            pkg_share = get_package_share_directory('navi_wall')
            params_file = os.path.join(pkg_share, 'config', 'explore_params.yaml')
        except:
            params_file = '/home/zed/ros2_ws/src/navi-wall/config/explore_params.yaml'
        
        process_key = f'{mode}_exploration' if mode != 'base' else 'exploration'
        display_name = 'Exploration'

        if self._pc2_only_requested(process_key):
            # PC2's launcher only runs ros2 launch: the FSM's exploration
            # launch, explore plus find_frontiers, ending when explore does.
            self._toggle_pc2_only_process(
                process_key, button, display_name,
                ['ros2', 'launch', 'navi_wall', 'exploration.launch.py',
                 f'use_sim_time:={sim_combo.currentText()}'])
        else:
            self._toggle_base_process(process_key, button, display_name,
                                    'ros2', ['run', 'navi_wall', 'explore',
                                            '--ros-args', '--params-file', params_file])
        if mode == 'full':
            self._update_tab_states_for_full_control()
        else:
            self._update_tab_states_for_base()
   
    # Helper methods to get the correct buttons for each mode
    def _get_mapping_button_for_mode(self, mode):
        """Get the mapping button for a given mode"""
        if mode == 'base':
            return self.btn_launch_mapping
        elif mode == 'full':
            return self.btn_full_control_mapping
        return None
    def _get_buttons_to_disable_for_localization(self, mode):
        if mode == 'base':
            return [self.btn_launch_mapping, self.btn_launch_exploration, self.btn_launch_nav2]
        elif mode == 'full':
            return [self.btn_full_control_mapping, self.btn_full_control_exploration, self.btn_full_control_nav2]
        return []
    
    def _get_localization_button_for_mode(self, mode):
        """Get the localization button for a given mode"""
        if mode == 'base':
            return self.btn_launch_localization
        elif mode == 'full':
            return self.btn_full_control_localization
        return None

    def clear_full_control_status(self):
        widget = self.full_control_status_text
        self.tab_log_backups[id(widget)] = list(self.tab_log_entries.get(id(widget), []))
        self.tab_log_entries[id(widget)] = []
        widget.clear()
        self.btn_restore_full_control_status.setVisible(True)

    def restore_full_control_status(self):
        widget = self.full_control_status_text
        backup = self.tab_log_backups.get(id(widget))
        if backup:
            current = self.tab_log_entries.get(id(widget), [])
            self.tab_log_entries[id(widget)] = backup + current
            self.tab_log_backups[id(widget)] = []
            self._log_apply_filter(widget)
            self.btn_restore_full_control_status.setVisible(False)

    def toggle_rqt(self, mode='base', button=None):
        """Toggle RQT on/off"""
        if button is None:
            button = self.btn_launch_rqt
        process_key = 'full_rqt' if mode == 'full' else 'rqt'
        self._toggle_base_process(process_key, button, 'RQT', 'rqt', [])
 
    def run_ps_ros(self):
        """Run ps aux | grep ros2 command"""
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(lambda: self.handle_base_output(process))
 
        # Display command in bold green
        cmd_str = 'ps aux | grep -E \'ros2|robot\' | grep -v grep'
        self._log_append(self.base_status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        # Run the command using shell to support pipe
        process_key = 'ps_ros2'
        process.finished.connect(lambda: self._cleanup_ps_ros(process_key))
        process.start('bash', ['-c', 'ps aux | grep -E \'ros2|robot\' | grep -v grep'])
        self.process_map[process_key] = process
 
    def _cleanup_ps_ros(self, process_key):
        """Clean up finished ps aux process"""
        if process_key in self.process_map:
            del self.process_map[process_key]
        # Jetson/PC2 split: PC2's processes too, when its launcher is up.
        self._pc2_list_processes(self.base_status_text)

    def _build_list_all_controllers_script(self):
        """Shell script that lists controllers for every detected controller_manager node."""
        return (
            "manager_nodes=$(ros2 node list 2>/dev/null | grep -E '(^|/)controller_manager$' | sort -u); "
            "if [ -z \"$manager_nodes\" ]; then "
            "  echo \"No controller_manager nodes found.\"; "
            "  exit 1; "
            "fi; "
            "for cm in $manager_nodes; do "
            "  echo \"===== $cm =====\"; "
            "  timeout 8 ros2 control list_controllers -c \"$cm\" || echo \"[WARN] Failed to query $cm\"; "
            "  echo; "
            "done"
        )
 
    def run_list_base_controllers(self):
        """List controllers for all detected controller_manager nodes."""
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(lambda: self.handle_base_output(process))
 
        # Display command in bold green
        cmd_str = "for cm in $(ros2 node list | grep -E '(^|/)controller_manager$'); do ros2 control list_controllers -c $cm; done"
        self._log_append(self.base_status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        # Run the command with timeout (10 seconds)
        process_key = 'list_base_controllers'
        process.finished.connect(lambda: self._cleanup_list_base_controllers(process_key))
        process.start('bash', ['-c', self._build_list_all_controllers_script()])
        self.process_map[process_key] = process
 
    def _cleanup_list_base_controllers(self, process_key):
        """Clean up finished list controllers process"""
        if process_key in self.process_map:
            exit_code = self.process_map[process_key].exitCode()
            del self.process_map[process_key]
            if exit_code != 0:
                self._log_append(self.base_status_text, f"<span style='color: #c69026;'>⚠ List controllers command finished with exit code {exit_code}</span>")
            else:
                self._log_append(self.base_status_text, "✓ List controllers command completed")

    def run_list_full_controllers(self):
        """List controllers for all detected controller_manager nodes (Full Control tab)."""
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(lambda: self.handle_full_control_output(process))

        # Display command in bold green
        cmd_str = "for cm in $(ros2 node list | grep -E '(^|/)controller_manager$'); do ros2 control list_controllers -c $cm; done"
        self._log_append(self.full_control_status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        # Run the command with timeout (10 seconds)
        process_key = 'full_list_base_controllers'
        process.finished.connect(lambda: self._cleanup_list_full_controllers(process_key))
        process.start('bash', ['-c', self._build_list_all_controllers_script()])
        self.process_map[process_key] = process

    def _cleanup_list_full_controllers(self, process_key):
        """Clean up finished list controllers process (Full Control tab)"""
        if process_key in self.process_map:
            exit_code = self.process_map[process_key].exitCode()
            del self.process_map[process_key]
            if exit_code != 0:
                self._log_append(self.full_control_status_text,
                    f"<span style='color: #c69026;'>⚠ List controllers command finished with exit code {exit_code}</span>"
                )
            else:
                self._log_append(self.full_control_status_text, "✓ List controllers command completed")
 
    def refresh_topics_list(self):
        """Refresh the list of available ROS2 topics"""
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        
        # Display command in status
        cmd_str = 'ros2 topic list'
        self._log_append(self.full_control_status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        # Start process and capture output
        process.finished.connect(lambda: self._on_topics_list_finished(process))
        process.start('ros2', ['topic', 'list'])
        
    def _on_topics_list_finished(self, process):
        """Process the output of ros2 topic list command"""
        output = process.readAllStandardOutput().data().decode('utf-8')
        
        # Clear and populate the combobox
        self.topics_combo.clear()
        topics = [line.strip() for line in output.split('\n') if line.strip()]
        
        if topics:
            self.topics_combo.addItems(topics)
            self._log_append(self.full_control_status_text, f"✓ Found {len(topics)} topics")
        else:
            self._log_append(self.full_control_status_text, "<span style='color: #c69026;'>⚠ No topics found</span>")
    
    def check_topic_bandwidth(self):
        """Check bandwidth of selected topic"""
        topic = self.topics_combo.currentText()
        if not topic:
            self.topic_info_display.setPlainText("⚠ No topic selected")
            return
        
        self.topic_info_display.setPlainText("Measuring bandwidth...")
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        
        # Store flags and buffers for this process
        self._bw_output_buffer = ""
        self._bw_result_found = False
        process.readyReadStandardOutput.connect(lambda: self._accumulate_bw_output(process))
        
        # Start process with timeout
        process_key = 'topic_bw'
        process.finished.connect(lambda: self._on_bandwidth_finished(process))
        process.start('timeout', ['4', 'ros2', 'topic', 'bw', topic])
        self.process_map[process_key] = process
    
    def _accumulate_bw_output(self, process):
        """Accumulate bandwidth output as it arrives and parse first result"""
        output = process.readAllStandardOutput().data().decode('utf-8')
        self._bw_output_buffer += output
        
        # If we haven't found a result yet, try to parse it now
        if not self._bw_result_found:
            lines = self._bw_output_buffer.split('\n')
            for line in lines:
                if 'Message size mean:' in line:
                    try:
                        parts = line.split('Message size mean:')
                        if len(parts) > 1:
                            mean_part = parts[1].strip().split()[0:2]  # Get "0.07 MB"
                            msg_size_mean = ' '.join(mean_part)
                            self.topic_info_display.setPlainText(f"Message size mean: {msg_size_mean}")
                            self._bw_result_found = True
                            # Kill the process since we got what we need
                            if 'topic_bw' in self.process_map:
                                self.process_map['topic_bw'].kill()
                            break
                    except:
                        pass
    
    def check_topic_frequency(self):
        """Check frequency of selected topic"""
        topic = self.topics_combo.currentText()
        if not topic:
            self.topic_info_display.setPlainText("⚠ No topic selected")
            return
        
        self.topic_info_display.setPlainText("Measuring frequency...")
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        
        # Store flags and buffers for this process
        self._hz_output_buffer = ""
        self._hz_result_found = False
        process.readyReadStandardOutput.connect(lambda: self._accumulate_hz_output(process))
        
        # Start process with timeout
        process_key = 'topic_hz'
        process.finished.connect(lambda: self._on_frequency_finished(process))
        process.start('timeout', ['4', 'ros2', 'topic', 'hz', topic])
        self.process_map[process_key] = process
    
    def _accumulate_hz_output(self, process):
        """Accumulate frequency output as it arrives and parse first result"""
        output = process.readAllStandardOutput().data().decode('utf-8')
        self._hz_output_buffer += output
        
        # If we haven't found a result yet, try to parse it now
        if not self._hz_result_found:
            lines = self._hz_output_buffer.split('\n')
            for line in lines:
                if 'average rate:' in line:
                    try:
                        parts = line.split('average rate:')
                        if len(parts) > 1:
                            avg_rate = parts[1].strip().split()[0]
                            self.topic_info_display.setPlainText(f"Average rate: {avg_rate} Hz")
                            self._hz_result_found = True
                            # Kill the process since we got what we need
                            if 'topic_hz' in self.process_map:
                                self.process_map['topic_hz'].kill()
                            break
                    except:
                        pass
    
    def echo_topic_once(self):
        """Echo selected topic once"""
        topic = self.topics_combo.currentText()
        if not topic:
            self._log_append(self.full_control_status_text, "<span style='color: #c69026;'>⚠ No topic selected</span>")
            return
        
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(lambda: self.handle_full_control_output(process))
        
        # Display command
        cmd_str = f'timeout 10 ros2 topic echo --once {topic}'
        self._log_append(self.full_control_status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        # Start process with timeout
        process_key = f'topic_echo_{topic}'
        process.finished.connect(lambda: self._cleanup_topic_command(process_key))
        process.start('timeout', ['10', 'ros2', 'topic', 'echo', '--once', topic])
        self.process_map[process_key] = process
    
    def _on_bandwidth_finished(self, process):
        """Handle bandwidth process completion"""
        if 'topic_bw' in self.process_map:
            del self.process_map['topic_bw']
        
        # If we didn't get a result during execution, try one more time
        if not self._bw_result_found:
            final_output = process.readAllStandardOutput().data().decode('utf-8')
            output = self._bw_output_buffer + final_output
            
            if not output.strip():
                self.topic_info_display.setPlainText("⚠ No data received")
                return
            
            # Try to find the result in the complete output
            lines = output.split('\n')
            for line in lines:
                if 'Message size mean:' in line:
                    try:
                        parts = line.split('Message size mean:')
                        if len(parts) > 1:
                            mean_part = parts[1].strip().split()[0:2]
                            msg_size_mean = ' '.join(mean_part)
                            self.topic_info_display.setPlainText(f"Message size mean: {msg_size_mean}")
                            return
                    except:
                        pass
            
            self.topic_info_display.setPlainText("⚠ Could not parse bandwidth data")
        
        # Clear buffer
        self._bw_output_buffer = ""
    
    def _on_frequency_finished(self, process):
        """Handle frequency process completion"""
        if 'topic_hz' in self.process_map:
            del self.process_map['topic_hz']
        
        # If we didn't get a result during execution, try one more time
        if not self._hz_result_found:
            final_output = process.readAllStandardOutput().data().decode('utf-8')
            output = self._hz_output_buffer + final_output
            
            if not output.strip():
                self.topic_info_display.setPlainText("⚠ No data received")
                return
            
            # Try to find the result in the complete output
            lines = output.split('\n')
            for line in lines:
                if 'average rate:' in line:
                    try:
                        parts = line.split('average rate:')
                        if len(parts) > 1:
                            avg_rate = parts[1].strip().split()[0]
                            self.topic_info_display.setPlainText(f"Average rate: {avg_rate} Hz")
                            return
                    except:
                        pass
            
            self.topic_info_display.setPlainText("⚠ Could not parse frequency data")
        
        # Clear buffer
        self._hz_output_buffer = ""
    
    def _cleanup_topic_command(self, process_key):
        """Clean up finished topic command process"""
        if process_key in self.process_map:
            exit_code = self.process_map[process_key].exitCode()
            del self.process_map[process_key]
            if exit_code == 124:  # timeout exit code
                self._log_append(self.full_control_status_text, "<span style='color: #c69026;'>⚠ Command timed out</span>")
            elif exit_code != 0:
                self._log_append(self.full_control_status_text, f"<span style='color: #c69026;'>⚠ Command finished with exit code {exit_code}</span>")
            else:
                self._log_append(self.full_control_status_text, "✓ Command completed")

    def _show_stopping(self, button):
        """Relabel a green "Stop X" button "Stopping X" and paint it now: the
        stop blocks the UI thread until the process is gone, and the code
        after it puts back the "Start X" label."""
        text = button.text()
        if text.startswith('Stop '):
            button.setText('Stopping ' + text[len('Stop '):])
            button.repaint()

    def _toggle_process(self, process_key, button, name, program, args):
        """Toggle a process on/off and update button state"""
        if process_key in self.process_map:
            # Stop the process
            self._show_stopping(button)
            process = self.process_map[process_key]
            # Disconnect finished signal to prevent race condition
            try:
                process.finished.disconnect()
            except:
                pass
 
            # For launch processes, kill only child processes (including rviz2)
            if process_key in ['ur_control', 'arm_launch']:
                pid = process.processId()
                if pid:
                    try:
                        # Kill all children of this specific launch process
                        subprocess.run(['pkill', '-9', '-P', str(pid)], timeout=2, stderr=subprocess.DEVNULL)
                    except:
                        pass
                # Extra cleanup for child ROS processes spawned by launch files
                self._cleanup_ros_children_of_pid(pid)
                # Kill Gazebo processes when stopping Arm launch
                if process_key == 'arm_launch':
                    self._kill_gazebo_processes()
 
            process.terminate()
            process.waitForFinished(3000)
            if process.state() == QProcess.Running:
                process.kill()
 
            del self.process_map[process_key]
            button.setText(f"Start {name}")
            button.setStyleSheet("")
            self._log_append(self.status_text, f"⏹ Stopped {name}")
        else:
            # Start the process
            process = QProcess(self)
            process.setProcessChannelMode(QProcess.MergedChannels)
            process.readyReadStandardOutput.connect(lambda: self.handle_output(process))
            process.finished.connect(lambda: self._on_process_finished(process_key, button, name))

            # Display command in bold green
            cmd_str = program + ' ' + ' '.join(args)
            self._log_append(self.status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")
 
            process.start(program, args)
            self.process_map[process_key] = process
            button.setText(f"Stop {name}")
            button.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
 
    def _park_chassis_before_stop(self, process_key, status_text):
        """Call the chassis-parking service and wait for alignment before stopping the
        base-robot bringup, so the launch shuts down with the chassis aligned to the
        turret. This is the safe, deterministic alternative to parking on Ctrl+C: the
        maneuver runs while the control loop is alive and nothing is tearing it down.

        Best-effort: if the service is unavailable (e.g. diff controller, or the
        controller is not up) it skips quickly and lets normal shutdown proceed.
        """
        # Bringups that run the base controller and should park the chassis before
        # shutdown. Base Control tab: Launch Base Robot, Start Mapping, Start
        # Localization. Full Control tab: Launch Full Robot, Start Mapping, Start
        # Localization. (The full-robot base controller is also /sim_controller; if it
        # were ever named differently, the service-list check below skips gracefully.)
        if process_key not in (
            'mobile_platform', 'mapping', 'localization',
            'full_mobile_manipulator', 'full_mapping', 'full_localization',
        ):
            return

        service = '/sim_controller/park_now'

        # Fast availability check so diff-mode / no-controller stops don't block on a
        # service call that would otherwise wait for a service that never appears.
        try:
            listed = subprocess.run(
                ['ros2', 'service', 'list'],
                capture_output=True, text=True, timeout=5)
            if service not in (listed.stdout or ''):
                return  # not present (e.g. diff controller) -> skip silently
        except Exception:
            return

        self._log_append(status_text, "🅿 Parking chassis before shutdown...")

        try:
            result = subprocess.run(
                ['ros2', 'service', 'call', service, 'std_srvs/srv/Trigger'],
                capture_output=True, text=True, timeout=8)
        except Exception as e:
            self._log_append(status_text, f"⚠ Park service call failed ({e}); proceeding to shutdown.")
            return
        if result.returncode != 0 or 'success=True' not in (result.stdout or ''):
            self._log_append(status_text, "⚠ Park service call did not succeed; proceeding to shutdown.")
            return

        # Wait on the controller's /sim_controller/parking_active flag: it is true while
        # the maneuver runs and false when the chassis is aligned. We keep waiting for as
        # long as the flag stays active (so large-angle parks, which can take ~30 s near a
        # half turn, are never cut short), and finish the instant it goes back to false.
        # If it never goes active within a short grace (robot already aligned, nothing to
        # do), we proceed. A generous absolute ceiling guards against a hung controller so
        # the UI can never block indefinitely.
        absolute_deadline = time.time() + 120.0
        first_active_grace = time.time() + 3.0
        saw_active = False
        while time.time() < absolute_deadline:
            try:
                if rclpy.ok():
                    rclpy.spin_once(self.node, timeout_sec=0)
            except Exception:
                pass
            QApplication.processEvents()
            if self._parking_active:
                saw_active = True
            elif saw_active:
                # active -> inactive transition: parking finished.
                self._log_append(status_text, "✓ Chassis aligned; proceeding to shutdown.")
                return
            elif time.time() > first_active_grace:
                # never went active: already aligned / nothing to park.
                self._log_append(status_text, "✓ Chassis already aligned; proceeding to shutdown.")
                return
            time.sleep(0.05)
        self._log_append(status_text, "⚠ Parking did not confirm in time; proceeding to shutdown.")

    def _toggle_base_process(self, process_key, button, name, program, args):
        # Decide status widget
        status_text = self.full_control_status_text if process_key.startswith('full') else self.base_status_text

        if process_key in self.process_map:
            # ===== STOP PROCESS =====
            self._show_stopping(button)
            process = self.process_map[process_key]

            # Align the chassis with the turret before shutting down the base robot, so
            # the launch stops with the robot parked. Best-effort and bounded.
            self._park_chassis_before_stop(process_key, status_text)

            # Disconnect finished to avoid double cleanup
            try:
                process.finished.disconnect()
            except Exception:
                pass

            pid = process.processId()
            # Taken now: once the launch exits, what it leaves behind is
            # reparented and no longer found from its pid.
            descendants = self._process_tree(pid) if pid else []

            # Try graceful SIGINT (Ctrl+C equivalent)
            if pid:
                try:
                    os.kill(pid, signal.SIGINT)
                    # The controller manager deactivates the column first,
                    # and its retract blocks ~5 s; only then does the base
                    # disable the drives via PDO (~0.3 s more). Escalating
                    # earlier kills it mid-shutdown, and the drives latch
                    # error 50 until the next start. Mapping also needs the
                    # time to save rtabmap.db. waitForFinished() returns as
                    # soon as the launch exits.
                    wait_ms = 10000
                    if 'mapping' in process_key:
                        self._log_append(status_text, "💾 Saving mapping database... (waiting for shutdown)")
                    process.waitForFinished(wait_ms)
                except ProcessLookupError:
                    # Process already gone
                    pass
                except Exception as e:
                    self._log_append(status_text, f"⚠ Could not send SIGINT: {e}")

            # If still running, escalate
            if process.state() == QProcess.Running:
                process.terminate()
                process.waitForFinished(2000)
            if process.state() == QProcess.Running:
                process.kill()
                process.waitForFinished(2000)

            # Kill orphaned launch children/Gazebo for simulator-backed launches.
            if self._is_robot_bringup_process(process_key) and pid:
                try:
                    subprocess.run(['pkill', '-9', '-P', str(pid)], timeout=2, stderr=subprocess.DEVNULL)
                except Exception:
                    pass
                self._cleanup_ros_children_of_pid(pid)

            uses_gazebo = bool(button.property('uses_gazebo'))

            # Kill Gazebo processes when stopping mapping, localization, or a sim-backed full robot bringup
            if (
                'mapping' in process_key
                or 'localization' in process_key
                or (self._is_robot_bringup_process(process_key) and uses_gazebo)
            ):
                self._kill_gazebo_processes()

            self._kill_launch_survivors(descendants, status_text)

            # Final cleanup
            if process_key in self.process_map:
                del self.process_map[process_key]

            button.setText(self._get_base_process_start_text(process_key, name))
            button.setStyleSheet("")
            if self._is_robot_bringup_process(process_key):
                button.setProperty('uses_gazebo', False)
            self._log_append(status_text, f"⏹ Stopped {name}")

            # Re‑enable mutually exclusive buttons
            if 'mapping' in process_key:
                mode = 'full' if process_key.startswith('full') else 'base'
                btn = self._get_localization_button_for_mode(mode)
                if btn:
                    btn.setEnabled(True)
            elif 'localization' in process_key:
                mode = 'full' if process_key.startswith('full') else 'base'
                btn = self._get_mapping_button_for_mode(mode)
                if btn:
                    btn.setEnabled(True)

            # Only base mode affects tab states
            if not process_key.startswith('full') and self._is_base_tab_state_process(process_key):
                self._update_tab_states_for_base()

        else:
            # ===== START PROCESS (unchanged) =====
            process = QProcess(self)
            process.setProcessChannelMode(QProcess.MergedChannels)

            if process_key.startswith('full'):
                process.readyReadStandardOutput.connect(lambda: self.handle_full_control_output(process))
            else:
                process.readyReadStandardOutput.connect(lambda: self.handle_base_output(process))

            process.finished.connect(lambda: self._on_base_process_finished(process_key, button, name))

            cmd_str = program + ' ' + ' '.join(args)
            self._log_append(status_text, f"<b style='color:#57ab5a;'>▶ {cmd_str}</b>")

            process.start(program, args)
            self.process_map[process_key] = process
            button.setText(self._get_base_process_stop_text(process_key, name))
            button.setStyleSheet("background-color:#4CAF50; color:white; font-weight:bold;")


            
    def handle_full_control_output(self, process):
        """Handle output for full control processes (outputs to full_control_status_text)"""
        output = process.readAllStandardOutput().data().decode()
        if output:
            lines = output.split('\n')
            for line in lines:
                # Skip expected shutdown messages
                if 'process has died' in line and 'exit code -9' in line:
                    continue

                # Convert ANSI color codes to HTML
                html_line = self._ansi_to_html(line)

                # Use insertHtml to properly render HTML entities
                self._log_append(self.full_control_status_text, html_line)

    def handle_joint_output(self, process):
        """Handle output for joint control processes (outputs to joint_status_text)"""
        output = process.readAllStandardOutput().data().decode()
        if output:
            lines = output.split('\n')
            for line in lines:
                # Skip expected shutdown messages
                if 'process has died' in line and 'exit code -9' in line:
                    continue

                # Convert ANSI color codes to HTML
                html_line = self._ansi_to_html(line)

                # Use insertHtml to properly render HTML entities
                self._append_to_text_widget(self.joint_status_text, html_line)
 
    def _on_process_finished(self, process_key, button, name):
        """Handle when a process finishes unexpectedly"""
        if process_key in self.process_map:
            del self.process_map[process_key]
            button.setText(f"Start {name}")
            button.setStyleSheet("")
            self._log_append(self.status_text, f"⚠ {name} exited")
            
            # Update tab states when arm processes finish
            if process_key == 'arm_launch':
                self._update_tab_states_for_arm()

 
    # ── Jetson/PC2 split ──────────────────────────────────────────────────
    # With a tab's "Perception on PC2" box ticked, Mapping and Localization
    # start their launch here with stack:=control and the same launch on PC2,
    # through task_planner_fsm's process_launcher, with stack:=perception
    # (lidars, cameras, rtabmap, Nav2). Stopping saves rtabmap on PC2, stops
    # PC2's half, then this computer's half: the order the FSM uses, so Nav2
    # stops commanding the base before the base goes down. Nav2 and
    # Exploration have no control half and run wholly on PC2.

    def _on_pc2_output(self, msg):
        """A console line from a launch that process_launcher runs on PC2."""
        key, sep, line = msg.data.partition('| ')
        if not sep or not line.strip():
            return
        html_line = "<span style='color:#986ee2;'>[PC2]</span> " + self._ansi_to_html(line)
        # Route by the ui_<process_key> naming, not by _pc2_keys/_pc2_only:
        # output arrives before the key is registered (the start call spins)
        # and after it is dropped (stopping spins too).
        if key.startswith('ui_'):
            widget = (self.full_control_status_text if key[3:].startswith('full')
                      else self.base_status_text)
            self._log_append(widget, html_line)
            return
        # Anything else was started by the FSM.
        self._fsm_append_log(html_line, f"[PC2] {line}")

    def _pc2_client(self, name, srv_type):
        client = self._pc2_clients.get(name)
        if client is None:
            client = self.node.create_client(srv_type, f'{PC2_LAUNCHER}/{name}')
            self._pc2_clients[name] = client
        return client

    def _pc2_call(self, name, srv_type, request, timeout):
        """Call a process_launcher service on PC2 without freezing the UI.

        Returns the response, or None when the launcher did not answer.
        """
        client = self._pc2_client(name, srv_type)
        if not client.wait_for_service(timeout_sec=3.0):
            return None
        future = client.call_async(request)
        deadline = time.time() + timeout
        while not future.done() and time.time() < deadline:
            try:
                if rclpy.ok():
                    rclpy.spin_once(self.node, timeout_sec=0.05)
            except Exception:
                pass
            QApplication.processEvents()
        return future.result() if future.done() else None

    def _pc2_split_requested(self, process_key):
        box = self.full_control_pc2_check if process_key.startswith('full') else self.base_pc2_check
        return box.isChecked()

    def _pc2_only_requested(self, process_key):
        """Whether Nav2/Exploration's next toggle goes to PC2: stopping goes
        wherever the launch runs, starting follows the tab's box."""
        if process_key in self.process_map:
            return False
        return process_key in self._pc2_only or self._pc2_split_requested(process_key)

    def _toggle_pc2_only_process(self, process_key, button, name, cmd):
        """Start or stop a launch that runs wholly on PC2 (Nav2, Exploration)."""
        status_text = self.full_control_status_text if process_key.startswith('full') else self.base_status_text
        entry = self._pc2_only.pop(process_key, None)
        if entry is not None:
            self._show_stopping(button)
            self._pc2_stop(entry[0], status_text, save_rtabmap=False, button=button)
            button.setText(self._get_base_process_start_text(process_key, name))
            button.setStyleSheet("")
            self._log_append(status_text, f"⏹ Stopped {name}")
            return

        from navi_wall.srv import StartLaunch
        remote_key = f'ui_{process_key}'
        self._log_append(status_text, f"<b style='color:#986ee2;'>▶ [PC2] {html.escape(' '.join(cmd))}</b>")
        button.setEnabled(False)
        try:
            res = self._pc2_call('start', StartLaunch,
                                 StartLaunch.Request(key=remote_key, cmd=cmd), 15.0)
        finally:
            button.setEnabled(True)
        if res is None or not res.success:
            reason = res.message if res is not None else (
                f"no answer from {PC2_LAUNCHER}; is process_launcher running on PC2?")
            self._log_append(status_text, f"<span style='color:#f47067;'>✗ PC2 did not start: "
                                          f"{html.escape(reason)}</span>")
            return
        self._pc2_only[process_key] = (remote_key, button, name)
        button.setText(self._get_base_process_stop_text(process_key, name))
        button.setStyleSheet("background-color:#4CAF50; color:white; font-weight:bold;")

    def _poll_pc2_only(self):
        """Ask PC2 whether its Nav2/Exploration launches still run: exploration
        ends by itself once no frontiers are left."""
        if not self._pc2_only:
            return
        from navi_wall.srv import LaunchStatus
        client = self._pc2_client('status', LaunchStatus)
        if not client.service_is_ready():
            return
        for process_key, (remote_key, _, _) in list(self._pc2_only.items()):
            if remote_key in self._pc2_status_pending:
                continue
            self._pc2_status_pending.add(remote_key)
            future = client.call_async(LaunchStatus.Request(key=remote_key))
            future.add_done_callback(
                lambda f, pk=process_key, rk=remote_key: self._on_pc2_only_status(pk, rk, f))

    def _on_pc2_only_status(self, process_key, remote_key, future):
        self._pc2_status_pending.discard(remote_key)
        entry = self._pc2_only.get(process_key)
        if entry is None or entry[0] != remote_key:
            return  # stopped from the UI meanwhile
        try:
            res = future.result()
        except Exception:
            return
        if res is None or (res.known and res.running):
            return
        _, button, name = self._pc2_only.pop(process_key)
        button.setText(self._get_base_process_start_text(process_key, name))
        button.setStyleSheet("")
        status_text = self.full_control_status_text if process_key.startswith('full') else self.base_status_text
        code = f" (exit code {res.return_code})" if res.known else ""
        self._log_append(status_text, f"<span style='color:#986ee2;'>[PC2]</span> {name} exited{code}")
        if process_key.startswith('full'):
            self._update_tab_states_for_full_control()
        else:
            self._update_tab_states_for_base()

    def _toggle_stack_process(self, process_key, button, name, args, sim_mode):
        """_toggle_base_process for Mapping/Localization, split across PC2 when asked."""
        status_text = self.full_control_status_text if process_key.startswith('full') else self.base_status_text
        if process_key in self.process_map:
            self._show_stopping(button)
            remote_key = self._pc2_keys.pop(process_key, None)
            if remote_key:
                self._pc2_stop(remote_key, status_text, save_rtabmap='mapping' in process_key,
                               button=button)
            self._toggle_base_process(process_key, button, name, 'ros2', args)
            return
        # Fast DDS shared memory left by killed processes broke local delivery:
        # robot_state_publisher's TF reached nobody. Only unused files go.
        try:
            subprocess.run(['fastdds', 'shm', 'clean'], capture_output=True, timeout=10)
        except Exception:
            pass
        if not self._pc2_split_requested(process_key):
            self._toggle_base_process(process_key, button, name, 'ros2', args)
            return

        from navi_wall.srv import StartLaunch
        # Sim only: Gazebo runs on this computer, so the raw camera images would
        # cross the network and flood it; on the robot the cameras are on PC2.
        extra = ['cameras:=false'] if sim_mode == 'true' else []
        remote_key = f'ui_{process_key}'
        remote_cmd = ['ros2', *args, *extra, 'stack:=perception']
        self._log_append(status_text, f"<b style='color:#986ee2;'>▶ [PC2] {html.escape(' '.join(remote_cmd))}</b>")
        button.setEnabled(False)
        try:
            res = self._pc2_call('start', StartLaunch,
                                 StartLaunch.Request(key=remote_key, cmd=remote_cmd), 15.0)
        finally:
            button.setEnabled(True)
        if res is None or not res.success:
            reason = res.message if res is not None else (
                f"no answer from {PC2_LAUNCHER}; is process_launcher running on PC2?")
            self._log_append(status_text, f"<span style='color:#f47067;'>✗ PC2 did not start: "
                                          f"{html.escape(reason)}</span>")
            return
        self._pc2_keys[process_key] = remote_key
        self._toggle_base_process(process_key, button, name, 'ros2',
                                  [*args, *extra, 'stack:=control'])

    def _toggle_bringup_process(self, process_key, button, name, args, sim_mode):
        """_toggle_base_process for Base Robot / Full Robot. Run with
        stack:=control on the real robot, they leave the joystick to PC2, where
        its USB dongle is (reachable from outside the robot's cover): PC2 runs
        joy_reader.launch.py through process_launcher, under _pc2_keys like a
        split stack's perception half, so it stops with this launch or when
        this launch dies. A PC2 that does not answer only costs the joystick."""
        status_text = self.full_control_status_text if process_key.startswith('full') else self.base_status_text
        if process_key in self.process_map:
            remote_key = self._pc2_keys.pop(process_key, None)
            if remote_key:
                self._pc2_stop(remote_key, status_text, save_rtabmap=False, button=button)
            self._toggle_base_process(process_key, button, name, 'ros2', args)
            return
        if 'stack:=control' in args and sim_mode != 'true':
            from navi_wall.srv import StartLaunch
            remote_key = f'ui_{process_key}_joy'
            remote_cmd = ['ros2', 'launch', 'navi_wall', 'joy_reader.launch.py']
            self._log_append(status_text, f"<b style='color:#986ee2;'>▶ [PC2] {html.escape(' '.join(remote_cmd))}</b>")
            button.setEnabled(False)
            try:
                res = self._pc2_call('start', StartLaunch,
                                     StartLaunch.Request(key=remote_key, cmd=remote_cmd), 15.0)
            finally:
                button.setEnabled(True)
            if res is not None and res.success:
                self._pc2_keys[process_key] = remote_key
            else:
                reason = res.message if res is not None else (
                    f"no answer from {PC2_LAUNCHER}; is process_launcher running on PC2?")
                self._log_append(status_text, f"<span style='color:#e3b341;'>⚠ No joystick: PC2 did "
                                              f"not start its reader: {html.escape(reason)}</span>")
        self._toggle_base_process(process_key, button, name, 'ros2', args)

    def _pc2_stop(self, remote_key, status_text, save_rtabmap, button=None):
        """Stop PC2's half of a manual launch, saving rtabmap there first."""
        from navi_wall.srv import SaveRtabmap, StopLaunch
        if button is not None:
            button.setEnabled(False)
        try:
            if save_rtabmap:
                self._log_append(status_text, "💾 Saving mapping database on PC2... (waiting for rtabmap)")
                res = self._pc2_call('save_rtabmap', SaveRtabmap, SaveRtabmap.Request(timeout=180.0), 200.0)
                if res is not None and res.success:
                    self._log_append(status_text, "✓ PC2: rtabmap saved.")
                else:
                    reason = res.message if res is not None else "no answer from the launcher"
                    self._log_append(status_text, f"<span style='color:#f47067;'>⚠ PC2: "
                                                  f"{html.escape(reason)}</span>")
            res = self._pc2_call('stop', StopLaunch,
                                 StopLaunch.Request(key=remote_key, timeout=10.0), 60.0)
            if res is not None and res.success:
                self._log_append(status_text, f"⏹ PC2: {html.escape(res.message)}")
            else:
                self._log_append(status_text, "<span style='color:#f47067;'>⚠ PC2 did not confirm "
                                              "the stop; check process_launcher there.</span>")
        finally:
            if button is not None:
                button.setEnabled(True)

    def _pc2_launcher_up(self):
        """Whether PC2's launcher, with its process services, is in the ROS
        graph. Instant: a UI without a PC2 never waits for it."""
        try:
            names = {name for name, _ in self.node.get_service_names_and_types()}
        except Exception:
            return False
        return f'{PC2_LAUNCHER}/list_processes' in names

    def _pc2_list_processes(self, status_text):
        """PC2's ROS processes (the same 'ros2|robot' filter as the local
        list), logged to `status_text`, as process-list entries marked
        host='PC2'. [] when PC2's launcher is not running."""
        if not self._pc2_launcher_up():
            return []
        from navi_wall.srv import ListProcesses
        self._log_append(status_text, "<b style='color:#986ee2;'>▶ [PC2] ROS2 processes</b>")
        res = self._pc2_call('list_processes', ListProcesses, ListProcesses.Request(), 10.0)
        if res is None:
            self._log_append(status_text, "<span style='color:#f47067;'>⚠ PC2 did not answer "
                                          "the process list</span>")
            return []
        if not res.pids:
            self._log_append(status_text, "<span style='color:#986ee2;'>[PC2]</span> no ROS2 processes")
            return []
        entries = []
        for pid, command in zip(res.pids, res.commands):
            self._log_append(status_text, f"<span style='color:#986ee2;'>[PC2]</span> {pid} "
                                          f"{html.escape(command)}")
            entries.append({'pid': str(pid), 'command': command, 'host': 'PC2'})
        return entries

    def _pc2_kill(self, pids):
        """SIGKILL processes on PC2 through its launcher, logging each result.
        Returns (killed, failed) counts."""
        from navi_wall.srv import KillProcesses
        status = self.full_control_status_text
        self._log_append(status, f"<b style='color:#d73a49;'>▶ [PC2] kill -9 "
                                 f"{' '.join(str(p) for p in pids)}</b>")
        res = self._pc2_call('kill_processes', KillProcesses,
                             KillProcesses.Request(pids=[int(p) for p in pids]), 15.0)
        if res is None:
            self._log_append(status, "<span style='color:#d73a49;'>✗ PC2 did not answer the kill "
                                     "request; is process_launcher running there?</span>")
            return 0, len(pids)
        for pid in res.killed_pids:
            self._log_append(status, f"<span style='color:#57ab5a;'>✓ Killed PC2 PID {pid}</span>")
        for error in res.errors:
            self._log_append(status, f"<span style='color:#e3b341;'>⚠ PC2: {html.escape(error)}</span>")
        return len(res.killed_pids), len(res.errors)

    def _on_base_process_finished(self, process_key, button, name):
        """Handle when a base process finishes unexpectedly"""
        remote_key = self._pc2_keys.pop(process_key, None)
        if remote_key:
            # This computer's half died: don't leave PC2's half running alone.
            status_text = (self.full_control_status_text if process_key.startswith('full')
                           else self.base_status_text)
            self._pc2_stop(remote_key, status_text, save_rtabmap='mapping' in process_key)
        if process_key in self.process_map:
            del self.process_map[process_key]
            button.setText(self._get_base_process_start_text(process_key, name))
            button.setStyleSheet("")
            
            # Determine which status text to use
            if process_key.startswith('full'):
                status_text = self.full_control_status_text
            else:
                status_text = self.base_status_text
            
            self._log_append(status_text, f"{name} exited")

            if self._is_robot_bringup_process(process_key) and bool(button.property('uses_gazebo')):
                self._kill_gazebo_processes()
                button.setProperty('uses_gazebo', False)
            
            # Re-enable mutually exclusive buttons
            if 'mapping' in process_key:
                mode = 'full' if process_key.startswith('full') else 'base'
                localization_button = self._get_localization_button_for_mode(mode)
                if localization_button:
                    localization_button.setEnabled(True)
            elif 'localization' in process_key:
                mode = 'full' if process_key.startswith('full') else 'base'
                mapping_button = self._get_mapping_button_for_mode(mode)
                if mapping_button:
                    mapping_button.setEnabled(True)
                # Re-enable other buttons disabled during localization
                for btn in self._get_buttons_to_disable_for_localization(mode):
                    btn.setEnabled(True)
            
            # Update tab states when base processes finish
            if not process_key.startswith('full') and self._is_base_tab_state_process(process_key):
                self._update_tab_states_for_base()

            elif process_key.startswith('full') and any(
                p in process_key
                for p in ['mobile_manipulator', 'mapping', 'localization', 'nav2', 'exploration']
            ):
                self._update_tab_states_for_full_control()
 
    def handle_output(self, process):
        output = process.readAllStandardOutput().data().decode()
        if output:
            # Don't strip output to preserve formatting (especially for YAML)
            lines = output.split('\n')
            for line in lines:
                # Skip expected shutdown messages (exit code -9 from our kill signals)
                if 'process has died' in line and 'exit code -9' in line:
                    continue
 
                # Convert ANSI color codes to HTML
                html_line = self._ansi_to_html(line)
 
                # Use insertHtml to properly render HTML entities
                self._log_append(self.status_text, html_line)

    def handle_base_output(self, process):
        """Handle output for base control processes (outputs to base_status_text)"""
        output = process.readAllStandardOutput().data().decode()
        if output:
            # Don't strip output to preserve formatting (especially for YAML)
            lines = output.split('\n')
            for line in lines:
                # Skip expected shutdown messages (exit code -9 from our kill signals)
                if 'process has died' in line and 'exit code -9' in line:
                    continue
 
                # Convert ANSI color codes to HTML
                html_line = self._ansi_to_html(line)
 
                # Use insertHtml to properly render HTML entities
                self._log_append(self.base_status_text, html_line)

    def _connect_robot_socket(self, status_text=None):
        """Connect to robot dashboard if not already connected"""
        if status_text is None:
            status_text = self.status_text

        context = 'full' if status_text is self.full_control_status_text else 'arm'
        desired_host = self._get_robot_ip_for_launch(context=context)
        if self.robot_host != desired_host:
            if self.robot_socket:
                try:
                    self.robot_socket.close()
                except Exception:
                    pass
                self.robot_socket = None
            self.robot_host = desired_host

        if self.robot_socket is None:
            try:
                self.robot_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.robot_socket.settimeout(5)
                self.robot_socket.connect((self.robot_host, self.robot_port))
                # Read initial connection message
                data = self.robot_socket.recv(1024)
                response = data.decode('utf-8').strip()
                self._log_append(status_text, f"✓ Connected to robot: {response}")
                return True
            except Exception as e:
                self._log_append(status_text, f"<span style='color: #f47067;'>✗ Failed to connect to robot: {e}</span>")
                self.robot_socket = None
                return False
        return True
 
    def _build_status_indicators(self, parent_layout):
        """Add Robot Mode / Safety Status / Program State indicator rows to parent_layout.

        Returns a dict keyed by command name ('robotmode', 'safetystatus',
        'programState') with (icon_label, value_label) tuples for later updates.
        """
        indicators = {}
        rows = [
            ('robotmode',    'Robot Mode'),
            ('safetystatus', 'Safety Status'),
            ('programState', 'Program State'),
        ]
        for key, label_text in rows:
            row = QHBoxLayout()
            icon = QLabel("○")
            icon.setStyleSheet("color: #8b949e; font-size: 16pt; font-weight: bold;")
            icon.setFixedWidth(24)
            icon.setAlignment(Qt.AlignCenter)
            name = QLabel(label_text + ":")
            name.setStyleSheet("font-weight: bold;")
            name.setFixedWidth(110)
            value = QLabel("—")
            value.setStyleSheet("color: #8b949e;")
            value.setWordWrap(True)
            row.addWidget(icon)
            row.addWidget(name)
            row.addWidget(value, 1)
            parent_layout.addLayout(row)
            indicators[key] = (icon, value)
        return indicators

    # icon, colour, label per localization_monitor state
    _LOCALIZATION_STYLES = {
        localization_monitor.OFFLINE:       ("○", "#8b949e", "OFFLINE"),
        localization_monitor.CHECKING_MODE: ("○", "#8b949e", "CHECKING MODE"),
        localization_monitor.MAPPING:       ("●", "#539bf5", "MAPPING"),
        localization_monitor.NO_ODOM:       ("●", "#f47067", "NO ODOMETRY"),
        localization_monitor.ODOM_LOST:     ("⛔", "#f47067", "ODOMETRY LOST"),
        localization_monitor.NOT_LOCALIZED: ("●", "#f47067", "NOT LOCALIZED"),
        localization_monitor.UNCERTAIN:     ("●", "#d29922", "UNCERTAIN"),
        localization_monitor.LOCALIZED:     ("●", "#2ea043", "LOCALIZED"),
    }

    def _build_localization_indicator(self, parent_layout):
        """Add a Localization indicator row (same look as the status indicators).

        In a QFormLayout the name goes in the form's label column, unstyled
        like the other rows there.
        """
        in_form = isinstance(parent_layout, QFormLayout)
        row = QHBoxLayout()
        icon = QLabel("○")
        icon.setStyleSheet("color: #8b949e; font-size: 16pt; font-weight: bold;")
        icon.setFixedWidth(24)
        icon.setAlignment(Qt.AlignCenter)
        name = QLabel("Localization:")
        if not in_form:
            name.setStyleSheet("font-weight: bold;")
        value = QLabel("—")
        value.setStyleSheet("color: #8b949e;")
        value.setWordWrap(True)
        tooltip = (
            "RTAB-Map localization health, from /rtabmap/localization_pose and /rtabmap/odom.\n"
            f"Green: σ ≤ {localization_monitor.SIGMA_OK} m and a map correction within "
            f"the last {localization_monitor.DRIFT_DISTANCE} m driven.\n"
            "Amber: dead-reckoning on odometry for too long, or σ too large.\n"
            "Red: never matched the map yet, or odometry lost/missing.\n"
            "Blue: RTAB-Map is mapping, not localizing."
        )
        for widget in (icon, name, value):
            widget.setToolTip(tooltip)
        row.addWidget(icon)
        if in_form:
            row.addWidget(value, 1)
            parent_layout.addRow(name, row)
        else:
            row.addWidget(name)
            row.addWidget(value, 1)
            parent_layout.addLayout(row)
        self.localization_indicators.append((icon, value))

    def _refresh_localization_indicators(self):
        state, detail = self.localization_monitor.snapshot()
        symbol, color, label = self._LOCALIZATION_STYLES[state]
        for icon, value in self.localization_indicators:
            icon.setText(symbol)
            icon.setStyleSheet(f"color: {color}; font-size: 16pt; font-weight: bold;")
            value.setText(f"{label} — {detail}")
            value.setStyleSheet(f"color: {color};")

    def _update_status_indicator(self, command, response, status_text):
        """Update icon/value labels based on the dashboard response."""
        if command not in ('robotmode', 'safetystatus', 'programState'):
            return
        if status_text is self.status_text:
            indicators = getattr(self, 'arm_status_indicators', None)
        elif status_text is getattr(self, 'full_control_status_text', None):
            indicators = getattr(self, 'full_status_indicators', None)
        else:
            indicators = None
        if not indicators or command not in indicators:
            return

        icon_label, value_label = indicators[command]
        text = (response or "").strip()
        GREEN = "#2ea043"
        RED = "#f47067"
        GREY = "#8b949e"

        if command == 'robotmode':
            val = text.split(':', 1)[-1].strip() if ':' in text else text
            ok = val.upper() == 'RUNNING'
            icon_label.setText("●")
            icon_label.setStyleSheet(
                f"color: {GREEN if ok else RED}; font-size: 16pt; font-weight: bold;"
            )
            value_label.setText(val or "—")
            value_label.setStyleSheet(f"color: {GREEN if ok else RED};")
        elif command == 'safetystatus':
            val = text.split(':', 1)[-1].strip() if ':' in text else text
            ok = val.upper() == 'NORMAL'
            icon_label.setText("☑" if ok else "⛔")
            icon_label.setStyleSheet(
                f"color: {GREEN if ok else RED}; font-size: 16pt; font-weight: bold;"
            )
            value_label.setText(val or "—")
            value_label.setStyleSheet(f"color: {GREEN if ok else RED};")
        elif command == 'programState':
            first = text.split()[0].upper() if text else ""
            ok = first == 'PLAYING'
            icon_label.setText("●")
            icon_label.setStyleSheet(
                f"color: {GREEN if ok else RED}; font-size: 16pt; font-weight: bold;"
            )
            value_label.setText("PLAYING" if ok else "STOPPED")
            value_label.setStyleSheet(f"color: {GREEN if ok else RED};")

    # Map of control commands to the status query(ies) that should be re-issued
    # afterwards so the indicators reflect the actual post-command robot state.
    _CONTROL_STATUS_REFRESH = {
        'power on':                 ['robotmode'],
        'power off':                ['robotmode'],
        'brake release':            ['robotmode'],
        'shutdown':                 ['robotmode'],
        'play':                     ['programState', 'robotmode'],
        'pause':                    ['programState'],
        'stop':                     ['programState'],
        'load Test_external_control.urp': ['programState'],
        'restart safety':           ['safetystatus', 'robotmode'],
        'close safety popup':       ['safetystatus'],
        'unlock protective stop':   ['safetystatus', 'robotmode'],
    }

    def _schedule_status_refresh(self, command, status_text):
        """If `command` is a control command we know about, query the related
        status(es) shortly afterwards so the indicators reflect the actual
        robot state (e.g. 'play' that fails should not leave PLAYING showing)."""
        refreshes = self._CONTROL_STATUS_REFRESH.get(command)
        if not refreshes:
            return

        def _do_refresh():
            for s in refreshes:
                self._send_robot_command(s, status_text=status_text)

        # Small delay so the robot has time to transition before we query.
        QTimer.singleShot(500, _do_refresh)

    def _send_robot_command(self, command, status_text=None):
        """Send command to robot dashboard and return response"""
        if status_text is None:
            status_text = self.status_text
        if not self._connect_robot_socket(status_text=status_text):
            return None

        try:
            self.robot_socket.send(str.encode(command + '\n'))
            self._log_append(status_text, f"<b style='color: #57ab5a;'>→ SENT: {command}</b>")
            self._log_append(status_text, "")  # Add newline after command

            data = self.robot_socket.recv(1024)
            response = data.decode('utf-8').strip()
            self._log_append(status_text, f"← RECV: {response}")
            self._update_status_indicator(command, response, status_text)
            self._schedule_status_refresh(command, status_text)
            return response
        except Exception as e:
            self._log_append(status_text, f"<span style='color: #f47067;'>✗ Command failed: {e}</span>")
            # Close socket on error so it reconnects next time
            if self.robot_socket:
                self.robot_socket.close()
                self.robot_socket = None
            return None
 
    def send_control_command(self, status_text=None):
        """Send selected control command to robot"""
        command = self.control_cmd_combo.currentText()
        self._send_robot_command(command, status_text=status_text)

    def send_all_full_control_status_commands(self):
        """Send all status commands sequentially (Full Control tab)"""
        status_commands = [
            'robotmode',
            'safetystatus',
            'programState',
            'running',
            'get loaded program',
            'is in remote control'
        ]
        
        self._log_append(self.full_control_status_text, "=" * 50)
        self._log_append(self.full_control_status_text, "📋 Sending all status commands...")
        self._log_append(self.full_control_status_text, "=" * 50)

        success_count = 0
        for command in status_commands:
            response = self._send_robot_command(command, status_text=self.full_control_status_text)
            if response is not None:
                success_count += 1
            # Add a small visual separator between commands
            self._log_append(self.full_control_status_text, "-" * 50)

        if success_count == len(status_commands):
            self._log_append(self.full_control_status_text, "✓ All status commands sent")
        elif success_count == 0:
            self._log_append(self.full_control_status_text, "✗ All status commands failed")
        else:
            self._log_append(self.full_control_status_text,
                f"⚠ {success_count}/{len(status_commands)} status commands succeeded"
            )
        self._log_append(self.full_control_status_text, "")
    
    def send_full_control_control_command(self):
        """Send selected control command to robot (Full Control tab)"""
        command = self.full_control_control_cmd_combo.currentText()
        self._send_robot_command(command, status_text=self.full_control_status_text)
    
    def run_full_control_ps_ros(self):
        """Run ps aux | grep ros2 command (Full Control tab)"""
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        
        # Clear accumulator for new ps command
        self.ps_output_accumulator = ""
        
        # Connect to special handler that accumulates output
        process.readyReadStandardOutput.connect(lambda: self._handle_ps_output(process))
 
        # Display command in bold green
        cmd_str = 'ps aux | grep -E \'ros2|robot\' | grep -v grep'
        self._log_append(self.full_control_status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        # Run the command using shell to support pipe
        process_key = 'full_ps_ros2'
        process.finished.connect(lambda: self._cleanup_full_ps_ros(process_key, process))
        process.start('bash', ['-c', 'ps aux | grep -E \'ros2|robot\' | grep -v grep'])
        self.process_map[process_key] = process
 
    def _handle_ps_output(self, process):
        """Handle output from ps command, accumulating it and displaying it"""
        output = process.readAllStandardOutput().data().decode()
        if output:
            # Accumulate for later parsing
            self.ps_output_accumulator += output
            
            # Also display it
            lines = output.split('\n')
            for line in lines:
                if line.strip():
                    html_line = self._ansi_to_html(line)
                    self._log_append(self.full_control_status_text, html_line)

    def _cleanup_full_ps_ros(self, process_key, process):
        """Clean up finished ps aux process and populate process combobox (Full Control tab)"""
        # Read any remaining output
        remaining_output = process.readAllStandardOutput().data().decode()
        if remaining_output:
            self.ps_output_accumulator += remaining_output
        
        # Parse the accumulated process list and populate combobox
        self.populate_process_combo(self.ps_output_accumulator)
        self._add_pc2_processes_to_combo()

        if process_key in self.process_map:
            del self.process_map[process_key]

    def _add_pc2_processes_to_combo(self):
        """Append PC2's ROS processes (Jetson/PC2 split) after the local ones."""
        pc2 = self._pc2_list_processes(self.full_control_status_text)
        if not pc2:
            return
        if not self.current_process_list:
            self.process_combo.clear()  # the "No processes found" placeholder
        for info in pc2:
            index = self.process_combo.count()
            self.current_process_list.append(info)
            self.process_combo.addItem(f"PC2 PID: {info['pid']}")
            self.process_combo.setItemData(
                index, f"PC2 PID: {info['pid']}\nCommand: {info['command']}", Qt.ToolTipRole)
        self._log_append(self.full_control_status_text,
                         f"<span style='color: #57ab5a;'>Found {len(pc2)} ROS2 processes on PC2</span>")
    
    def toggle_full_control_align_ee(self):
        """Toggle Align EE to Wall (Full Control tab)"""
        self._toggle_full_control_process('full_align_ee_to_wall', self.btn_full_control_align_ee, 
                                         'Align EE to Wall', 'ros2', 
                                         ['run', 'arm_control', 'align_ee_to_wall'])
    
    def _toggle_full_control_process(self, process_key, button, name, program, args):
        """Toggle a process on/off for Full Control tab"""
        if process_key in self.process_map:
            # Stop the process
            self._show_stopping(button)
            process = self.process_map[process_key]
            try:
                process.finished.disconnect()
            except:
                pass
 
            process.terminate()
            process.waitForFinished(3000)
            if process.state() == QProcess.Running:
                process.kill()
 
            del self.process_map[process_key]
            button.setText(f"Start {name}")
            button.setStyleSheet("")
            self._log_append(self.full_control_status_text, f"⏹ Stopped {name}")
        else:
            # Start the process
            process = QProcess(self)
            process.setProcessChannelMode(QProcess.MergedChannels)
            process.readyReadStandardOutput.connect(lambda: self.handle_full_control_output(process))
            process.finished.connect(lambda: self._on_full_control_process_finished(process_key, button, name))

            # Display command in bold green
            cmd_str = program + ' ' + ' '.join(args)
            self._log_append(self.full_control_status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")
 
            process.start(program, args)
            self.process_map[process_key] = process
            button.setText(f"Stop {name}")
            button.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
    
    def _on_full_control_process_finished(self, process_key, button, name):
        """Handle when a Full Control process finishes unexpectedly"""
        if process_key in self.process_map:
            del self.process_map[process_key]
            button.setText(f"Start {name}")
            button.setStyleSheet("")
            self._log_append(self.full_control_status_text, f"⚠ {name} exited")

    def list_controllers(self):
        """List controllers for all detected controller_manager nodes (Arm tab)."""
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(lambda: self.handle_output(process))
 
        # Display command in bold green
        cmd_str = "for cm in $(ros2 node list | grep -E '(^|/)controller_manager$'); do ros2 control list_controllers -c $cm; done"
        self._log_append(self.status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        # Run the command
        process_key = 'list_controllers'
        process.finished.connect(lambda: self._cleanup_list_controllers(process_key))
        process.start('bash', ['-c', self._build_list_all_controllers_script()])
        self.process_map[process_key] = process
 
    def _cleanup_list_controllers(self, process_key):
        """Clean up finished list controllers process"""
        if process_key in self.process_map:
            exit_code = self.process_map[process_key].exitCode()
            del self.process_map[process_key]
            if exit_code != 0:
                self._log_append(self.status_text, f"<span style='color: #c69026;'>⚠ List controllers command finished with exit code {exit_code}</span>")
            else:
                self._log_append(self.status_text, "✓ List controllers command completed")
 
    def clear_status(self):
        widget = self.status_text
        self.tab_log_backups[id(widget)] = list(self.tab_log_entries.get(id(widget), []))
        self.tab_log_entries[id(widget)] = []
        widget.clear()
        self.btn_restore_status.setVisible(True)

    def restore_status(self):
        widget = self.status_text
        backup = self.tab_log_backups.get(id(widget))
        if backup:
            current = self.tab_log_entries.get(id(widget), [])
            self.tab_log_entries[id(widget)] = backup + current
            self.tab_log_backups[id(widget)] = []
            self._log_apply_filter(widget)
            self.btn_restore_status.setVisible(False)

    def clear_base_status(self):
        widget = self.base_status_text
        self.tab_log_backups[id(widget)] = list(self.tab_log_entries.get(id(widget), []))
        self.tab_log_entries[id(widget)] = []
        widget.clear()
        self.btn_restore_base_status.setVisible(True)

    def restore_base_status(self):
        widget = self.base_status_text
        backup = self.tab_log_backups.get(id(widget))
        if backup:
            current = self.tab_log_entries.get(id(widget), [])
            self.tab_log_entries[id(widget)] = backup + current
            self.tab_log_backups[id(widget)] = []
            self._log_apply_filter(widget)
            self.btn_restore_base_status.setVisible(False)

    def clear_joint_status(self):
        """Clear joint control status text"""
        self.joint_status_text.clear()
    
    def read_joint_positions(self, silent=False):
        """Read current joint positions from the active joint_states topic and populate input fields."""
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        joint_states_topic = self._get_joint_states_topic_for_ui(context='full')
        
        # Display command in bold green (only if not silent)
        if not silent:
            self._append_to_text_widget(
                self.joint_status_text,
                f"<b style='color: #539bf5;'>▶ ros2 topic echo {joint_states_topic} --once</b><br>"
            )
        
        # Store the process to retrieve output later
        process.finished.connect(lambda: self.parse_joint_states(process, silent))
        process.start('bash', ['-c', f'timeout 5 ros2 topic echo {joint_states_topic} --once'])

    
    def parse_joint_states(self, process, silent=False):
        """Parse joint states output and populate input fields"""
        output = process.readAllStandardOutput().data().decode('utf-8')
        
        # Display the output line by line to preserve formatting (only if not silent)
        if not silent:
            lines = output.split('\n')
            for line in lines:
                html_line = self._ansi_to_html(line)
                self._append_to_text_widget(self.joint_status_text, html_line)
        
        # Check if topic actually published data (not timeout or error)
        if not output.strip() or 'ERROR' in output or output.strip().startswith('timeout'):
            self.joint_status_text.append("")
            self.joint_status_text.insertHtml("<span style='color: #f47067;'>✗ No data received - Topic may not be publishing yet</span><br>")
            self.joint_status_text.append("")
            return
        
        try:
            # Parse the YAML-like output
            lines = output.split('\n')
            name_section = False
            position_section = False
            joint_names = []
            positions = []
            
            for line in lines:
                if 'name:' in line:
                    name_section = True
                    position_section = False
                    continue
                elif 'position:' in line:
                    position_section = True
                    name_section = False
                    continue
                elif 'velocity:' in line or 'effort:' in line:
                    name_section = False
                    position_section = False
                    continue
                
                if name_section and line.strip().startswith('-'):
                    joint_name = line.strip()[2:].strip()
                    joint_names.append(joint_name)
                elif position_section and line.strip().startswith('-'):
                    try:
                        position = float(line.strip()[2:].strip())
                        positions.append(position)
                    except ValueError:
                        pass
            
            # Verify we have valid data before enabling controls
            if len(joint_names) == 0 or len(positions) == 0:
                if not silent:
                    self.joint_status_text.append("")
                    self.joint_status_text.insertHtml("<span style='color: #f47067;'>✗ No valid joint data received</span><br>")
                    self.joint_status_text.append("")
                return
            
            if len(joint_names) != len(positions):
                if not silent:
                    self.joint_status_text.append("")
                    self.joint_status_text.insertHtml("<span style='color: #f47067;'>✗ Error: Joint names and positions count mismatch</span><br>")
                    self.joint_status_text.append("")
                return
            
            # Create a mapping from joint name to position
            joint_position_map = dict(zip(joint_names, positions))
            
            # Expected joint order (for UI display and publishing)
            expected_joints = self.arm_joint_names
            
            # Verify all expected joints are present
            missing_joints = [j for j in expected_joints if j not in joint_position_map]
            if missing_joints:
                if not silent:
                    self.joint_status_text.append("")
                    self.joint_status_text.insertHtml(f"<span style='color: #f47067;'>✗ Missing joints: {', '.join(missing_joints)}</span><br>")
                    self.joint_status_text.append("")
                return
            
            # Block signals to prevent cascading updates while setting values
            for input_field in self.joint_inputs:
                input_field.blockSignals(True)
            for slider in self.joint_sliders:
                slider.blockSignals(True)
            
            # Populate input fields in the expected order
            for i, joint_name in enumerate(expected_joints):
                if joint_name in joint_position_map:
                    self.joint_inputs[i].setValue(joint_position_map[joint_name])
                    # Also update slider to match
                    self.joint_sliders[i].setValue(int(joint_position_map[joint_name] * 100))
            
            # Unblock signals
            for input_field in self.joint_inputs:
                input_field.blockSignals(False)
            for slider in self.joint_sliders:
                slider.blockSignals(False)
            
            # Store current joint positions for safety comparison (as dictionary by joint name)
            self.current_joint_positions = {joint_name: joint_position_map[joint_name] for joint_name in expected_joints}
            
            # Enable controls only after confirming we have valid, complete joint data
            for input_field in self.joint_inputs:
                input_field.setEnabled(True)
            for slider in self.joint_sliders:
                slider.setEnabled(True)
            self.btn_publish_joints.setEnabled(True)
            
            # Success message
            self.joint_status_text.append("")
            if silent:
                self.joint_status_text.insertHtml("<span style='color: #76e3ea;'>🔄 Joint positions updated</span><br>")
            else:
                self.joint_status_text.insertHtml("<span style='color: #57ab5a;'>✓ Joint positions updated - Controls enabled</span><br>")
            self.joint_status_text.append("")
            
        except Exception as e:
            if not silent:
                self.joint_status_text.append("")
                self.joint_status_text.insertHtml(f"<span style='color: #f47067;'>✗ Error parsing joint states: {str(e)}</span><br>")
                self.joint_status_text.append("")

     
    def publish_joint_trajectory(self):
        """Publish joint trajectory to the active planned_trajectory topic."""
        planned_trajectory_topic = self._get_planned_trajectory_topic_for_ui()

        # Expected joint order for publishing
        expected_joints = self.arm_joint_names
        
        # Get joint positions from input fields (in expected order)
        positions = [field.value() for field in self.joint_inputs]
        positions_str = ', '.join([f'{pos:.4f}' for pos in positions])
        
        # Safety check: ensure only one joint position is different from current
        if hasattr(self, 'current_joint_positions') and self.current_joint_positions:
            differences = []
            tolerance = 0.015
            
            for i, (joint_name, requested) in enumerate(zip(expected_joints, positions)):
                if joint_name in self.current_joint_positions:
                    current = self.current_joint_positions[joint_name]
                    if abs(current - requested) > tolerance:
                        differences.append((i, joint_name, current, requested))
            
            if len(differences) > 1:
                changed_joints_str = ', '.join([f"{name} (Joint {i})" for i, name, _, _ in differences])
                self.joint_status_text.append("")
                self.joint_status_text.insertHtml("<b style='color: #f47067;'>⚠ Safety Warning: Cannot change multiple joints at once!</b><br>")
                self.joint_status_text.append(f"Changed joints: {changed_joints_str}")
                self.joint_status_text.append("Requested joint positions should differ in only one joint for safety.")
                self.joint_status_text.append("")
                
                # Show the differences for debugging
                self.joint_status_text.append("Differences detected:")
                for i, name, current, requested in differences:
                    diff = abs(requested - current)
                    self.joint_status_text.append(f"  {name}: Current={current:.4f}, Requested={requested:.4f}, Diff={diff:.4f} rad")
                self.joint_status_text.append("")
                return
            elif len(differences) == 0:
                self.joint_status_text.append("")
                self.joint_status_text.insertHtml("<b style='color: #c69026;'>⚠ Warning: No joint positions changed</b><br>")
                self.joint_status_text.append("Current and requested positions are identical (within tolerance).")
                self.joint_status_text.append("")
                return
            else:
                # Exactly one joint changed - show which one
                i, name, current, requested = differences[0]
                diff = abs(requested - current)
                self.joint_status_text.append("")
                self.joint_status_text.insertHtml(f"<b style='color: #57ab5a;'>✓ Moving single joint: {name}</b><br>")
                self.joint_status_text.append(f"  Current: {current:.4f} rad, Requested: {requested:.4f} rad, Change: {diff:.4f} rad")
                self.joint_status_text.append("")
        
        # Get time from start
        time_sec = int(self.time_from_start_input.value())
        time_nanosec = int((self.time_from_start_input.value() - time_sec) * 1e9)
        
        # Build the ros2 topic pub command
        cmd = f"ros2 topic pub --once {planned_trajectory_topic} trajectory_msgs/msg/JointTrajectory \"{{header: {{stamp: {{sec: 0, nanosec: 0}}, frame_id: ''}}, joint_names: ['arm_shoulder_pan_joint', 'arm_shoulder_lift_joint', 'arm_elbow_joint', 'arm_wrist_1_joint', 'arm_wrist_2_joint', 'arm_wrist_3_joint'], points: [{{positions: [{positions_str}], velocities: [], accelerations: [], effort: [], time_from_start: {{sec: {time_sec}, nanosec: {time_nanosec}}}}}]}}\""
        
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(lambda: self._handle_joint_publish_output(process))
        
        # Display command in bold green
        self._append_to_text_widget(self.joint_status_text, "<b style='color: #57ab5a;'>📤 Publishing joint trajectory...</b><br>", add_newline=True)
        
        # Show the positions being published
        self.joint_status_text.append(f"Positions: {positions_str}")
        self.joint_status_text.append(f"Time from start: {self.time_from_start_input.value():.1f} sec")
        
        process.finished.connect(lambda: self.on_joint_publish_finished(process))
        process.start('bash', ['-c', cmd])
 

    def _handle_joint_publish_output(self, process):
        """Handle output from joint trajectory publish command"""
        output = process.readAllStandardOutput().data().decode('utf-8')
        if output:
            # Display output line by line to preserve formatting
            lines = output.split('\n')
            for line in lines:
                html_line = self._ansi_to_html(line)
                self._append_to_text_widget(self.joint_status_text, html_line)

    def on_joint_publish_finished(self, process):
        """Handle completion of joint trajectory publish command"""
        exit_code = process.exitCode()
        
        if exit_code == 0:
            self.joint_status_text.append("")
            self.joint_status_text.insertHtml("<span style='color: #57ab5a;'>✓ Joint trajectory published successfully</span><br>")
            self.joint_status_text.append("")
            
            # Wait a moment for the robot to move, then re-read positions silently
            from PyQt5.QtCore import QTimer
            QTimer.singleShot(1500, lambda: self.read_joint_positions(silent=True))
        else:
            self.joint_status_text.append("")
            self.joint_status_text.insertHtml(f"<span style='color: #f47067;'>✗ Publish failed with exit code {exit_code}</span><br>")
            self.joint_status_text.append("")
            


    def send_position_command(self):
        """Send selected position using dynamic send_position service endpoint (Arm Control tab)."""
        position_name = self.position_dropdown.currentText()
        self._send_position_service_call(
            position_name=position_name,
            status_text=self.status_text,
            output_handler=self.handle_output,
            ui_context='arm',
        )

    def send_full_control_position_command(self):
        """Send selected position using dynamic send_position service endpoint (Full Control tab)."""
        position_name = self.full_control_position_dropdown.currentText()
        self._send_position_service_call(
            position_name=position_name,
            status_text=self.full_control_status_text,
            output_handler=self.handle_full_control_output,
            ui_context='full',
        )

    def reset_planner_arm(self):
        """Reset the planner from Arm Control tab"""
        self._reset_planner_generic('reset_planner_arm', self.status_text, self.handle_output)

    def reset_octomap_arm(self):
        """Reset the octomap from Arm Control tab"""
        self._reset_octomap_generic('reset_octomap_arm', self.status_text, self.handle_output)

    def reset_planner(self):
        """Reset the planner from Full Control tab"""
        self._reset_planner_generic('reset_planner_full', self.full_control_status_text, self.handle_full_control_output)

    def reset_octomap(self):
        """Reset the octomap from Full Control tab"""
        self._reset_octomap_generic('reset_octomap_full', self.full_control_status_text, self.handle_full_control_output)

    def reset_planner_joint(self):
        """Reset the planner from Joint Control tab"""
        self._reset_planner_generic('reset_planner_joint', self.joint_status_text, self.handle_joint_output)

    def reset_octomap_joint(self):
        """Reset the octomap from Joint Control tab"""
        self._reset_octomap_generic('reset_octomap_joint', self.joint_status_text, self.handle_joint_output)
    
    def _reset_planner_generic(self, process_key, status_text_widget, output_handler):
        """Generic method to reset the planner by publishing to /planner/reset topic"""
        # Clean up existing process if any
        if process_key in self.process_map:
            existing_process = self.process_map[process_key]
            if existing_process.state() == QProcess.Running:
                existing_process.kill()
                existing_process.waitForFinished(1000)
            del self.process_map[process_key]
        
        # Create and start the process
        process = QProcess()
        command = 'ros2'
        args = ['topic', 'pub', '--once', '/planner/reset', 'std_msgs/msg/Bool', '{data: true}']
        
        # Display command in bold green
        cmd_str = command + ' ' + ' '.join(args)
        self._log_append(status_text_widget, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")
        
        # Connect output handler
        process.readyReadStandardOutput.connect(lambda: output_handler(process))
        process.readyReadStandardError.connect(lambda: output_handler(process))
        process.finished.connect(lambda: self._cleanup_reset_planner(process_key, status_text_widget))
        
        # Start the process
        process.start(command, args)
        self.process_map[process_key] = process
    
    def _cleanup_reset_planner(self, process_key, status_text_widget):
        """Clean up reset planner process"""
        if process_key in self.process_map:
            process = self.process_map[process_key]
            exit_code = process.exitCode()
            if exit_code == 0:
                self._append_to_text_widget(
                    status_text_widget,
                    f"<span style='color: #3fb950;'>[Reset Planner]</span> Successfully reset planner."
                )
            else:
                self._append_to_text_widget(
                    status_text_widget,
                    f"<span style='color: #f85149;'>[Reset Planner]</span> Command failed with exit code {exit_code}."
                )
            del self.process_map[process_key]

    def _reset_octomap_generic(self, process_key, status_text_widget, output_handler):
        """Generic method to reset octomap_server by calling its reset service"""
        if process_key in self.process_map:
            existing_process = self.process_map[process_key]
            if existing_process.state() == QProcess.Running:
                existing_process.kill()
                existing_process.waitForFinished(1000)
            del self.process_map[process_key]

        process = QProcess()
        command = 'ros2'
        args = ['service', 'call', '/octomap_server/reset', 'std_srvs/srv/Empty', '{}']

        cmd_str = command + ' ' + ' '.join(args)
        self._log_append(status_text_widget, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        process.readyReadStandardOutput.connect(lambda: output_handler(process))
        process.readyReadStandardError.connect(lambda: output_handler(process))
        process.finished.connect(lambda: self._cleanup_reset_octomap(process_key, status_text_widget))

        process.start(command, args)
        self.process_map[process_key] = process

    def _cleanup_reset_octomap(self, process_key, status_text_widget):
        """Clean up reset octomap process"""
        if process_key in self.process_map:
            process = self.process_map[process_key]
            exit_code = process.exitCode()
            if exit_code == 0:
                self._append_to_text_widget(
                    status_text_widget,
                    f"<span style='color: #3fb950;'>[Reset Octomap]</span> Successfully reset octomap."
                )
            else:
                self._append_to_text_widget(
                    status_text_widget,
                    (
                        f"<span style='color: #d29922;'>[Reset Octomap]</span> "
                        f"Reset command exited with code {exit_code}. "
                        "If octomap_server restarted while handling the reset, wait a few seconds for the respawned node to come back up and then retry if needed."
                    )
                )
                self._append_to_text_widget(
                    status_text_widget,
                    "<span style='color: #8b949e;'>[Reset Octomap]</span> Automatic respawn is enabled for octomap_server in the launch configuration."
                )
            del self.process_map[process_key]

    def _is_hybrid_sim_enabled(self, context='full'):
        """Return True when the requested tab is using hybrid / URSim mode."""
        if context == 'arm':
            if not hasattr(self, "arm_hybrid_sim_combo"):
                return False
            return self.arm_hybrid_sim_combo.currentText() == 'true'

        if not hasattr(self, "full_control_sim_mode_combo"):
            return False
        return self._sync_full_control_hybrid_sim_state() == 'true'

    def _get_joint_states_topic_for_ui(self, context='arm'):
        """Pick the joint_states topic for slider updates/readback based on context and simulation settings."""
        if context == 'arm':
            planner_backend = self._get_planner_backend(context='arm')
            if planner_backend == 'moveit':
                return '/arm/joint_states'
            return '/joint_states'
        # Full Control tab uses namespace when both simulation and hybrid_sim are true
        if (
            hasattr(self, 'full_control_sim_mode_combo')
            and self.full_control_sim_mode_combo.currentText() == 'true'
            and self._sync_full_control_hybrid_sim_state() == 'true'
        ):
            return '/arm/joint_states'
        return '/joint_states'

    def _get_planned_trajectory_topic_for_ui(self):
        """Pick the planned_trajectory topic for Joint Control publishing."""
        if self._full_control_uses_arm_namespace():
            return '/arm/planned_trajectory'
        return '/planned_trajectory'

    def _get_robot_ip_for_launch(self, context='arm'):
        """Pick robot_ip based on the tab's hybrid/URSim selector."""
        if self._is_hybrid_sim_enabled(context=context):
            return '192.168.56.101'
        return '192.168.1.102'

    def _get_planner_backend(self, context='arm'):
        """Pick planner_backend from the requested tab."""
        if context == 'full':
            if hasattr(self, 'full_control_planner_backend_combo'):
                return self.full_control_planner_backend_combo.currentText()
            return 'legacy'

        if hasattr(self, 'arm_planner_backend_combo'):
            return self.arm_planner_backend_combo.currentText()
        return 'legacy'

    def _get_moveit_planning_pipeline(self, context='arm'):
        """Pick the MoveIt planning pipeline from the requested tab."""
        if context == 'full':
            if hasattr(self, 'full_control_moveit_pipeline_combo'):
                return self.full_control_moveit_pipeline_combo.currentText()
        elif hasattr(self, 'arm_moveit_pipeline_combo'):
            return self.arm_moveit_pipeline_combo.currentText()
        return 'pilz_industrial_motion_planner'

    def _get_moveit_planner_id(self, context='arm'):
        """Pick the MoveIt planner id from the requested tab."""
        if context == 'full':
            if hasattr(self, 'full_control_moveit_planner_id_combo'):
                return self.full_control_moveit_planner_id_combo.currentText()
        elif hasattr(self, 'arm_moveit_planner_id_combo'):
            return self.arm_moveit_planner_id_combo.currentText()
        return 'PTP'

    def _get_moveit_launch_args(self, context='arm'):
        """Build launch arguments for the selected MoveIt pipeline and planner id."""
        if self._get_planner_backend(context=context) != 'moveit':
            return []

        planning_pipeline = self._get_moveit_planning_pipeline(context=context)
        moveit_args = [f'moveit_planning_pipeline:={planning_pipeline}']

        if planning_pipeline == 'pilz_industrial_motion_planner':
            pose_planner_id = self._get_moveit_planner_id(context=context)
            moveit_args.append(f'moveit_pose_planner_id:={pose_planner_id}')
            moveit_args.append('moveit_joint_planner_id:=PTP')
        else:
            moveit_args.append('moveit_pose_planner_id:=RRTConnectkConfigDefault')
            moveit_args.append('moveit_joint_planner_id:=RRTConnectkConfigDefault')

        return moveit_args

    def _get_namespace_for_arm_launch(self, planner_backend):
        """Arm launches now stay in the root namespace for both backends."""
        return ''

    def _full_control_uses_arm_namespace(self):
        """Only the Full Control hybrid launch keeps the arm stack under /arm."""
        return (
            hasattr(self, 'full_control_sim_mode_combo') and
            self.full_control_sim_mode_combo.currentText() == 'true' and
            self._sync_full_control_hybrid_sim_state() == 'true'
        )

    def _get_robot_ip_for_arm_launch(self):
        """Backward-compatible arm launch helper."""
        return self._get_robot_ip_for_launch(context='arm')

    def _get_emergency_stop_topic_for_ui(self, context='arm'):
        """Pick the emergency_stop topic based on context and simulation settings."""
        if context == 'arm':
            planner_backend = self._get_planner_backend(context='arm')
            if planner_backend == 'moveit':
                return '/arm/emergency_stop'
            return '/emergency_stop'
        # Full Control tab uses namespace when both simulation and hybrid_sim are true
        if (
            hasattr(self, 'full_control_sim_mode_combo')
            and self.full_control_sim_mode_combo.currentText() == 'true'
            and self._sync_full_control_hybrid_sim_state() == 'true'
        ):
            return '/arm/emergency_stop'
        return '/emergency_stop'

    def _get_status_text_for_context(self, context='arm'):
        """Get the appropriate status text widget based on context."""
        if context == 'full':
            return self.full_control_status_text
        return self.status_text

    def _get_emergency_stop_button_for_context(self, context='arm'):
        """Get the appropriate emergency stop button based on context."""
        if context == 'full' and hasattr(self, 'btn_full_control_emergency_stop'):
            return self.btn_full_control_emergency_stop
        return self.btn_emergency_stop

    def _get_send_position_service_name(self, context='arm'):
        """Pick send_position service name based on the active tab and planner backend."""
        if context == 'arm':
            planner_backend = self._get_planner_backend(context='arm')
            namespace = self._get_namespace_for_arm_launch(planner_backend)
            if namespace:
                return f'/{namespace}/send_position'
            return '/send_position'
        if self._is_hybrid_sim_enabled(context=context):
            return '/arm/send_position'
        return '/send_position'

    def _send_position_service_call(self, position_name, status_text, output_handler, ui_context='arm'):
        """Execute ros2 service call for the selected send_position service and stream output."""
        payload = f"{{position_name: '{position_name}'}}"
        service_name = self._get_send_position_service_name(context=ui_context)
        ros2_args = [
            'service',
            'call',
            service_name,
            'arm_control/srv/SendPosition',
            payload,
        ]

        cmd_str = f'ros2 service call {service_name} arm_control/srv/SendPosition "{payload}"'
        self._log_append(status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        process.readyReadStandardOutput.connect(lambda: output_handler(process))

        process_key = f"send_position_service_{time.time_ns()}"
        process.finished.connect(
            lambda: self._cleanup_send_position_service_call(process_key, position_name, status_text)
        )

        process.start('ros2', ros2_args)
        self.process_map[process_key] = process

    def _cleanup_send_position_service_call(self, process_key, position_name, status_text):
        """Clean up one-shot send position service call process."""
        if process_key not in self.process_map:
            return

        exit_code = self.process_map[process_key].exitCode()
        del self.process_map[process_key]

        if exit_code == 0:
            self._log_append(status_text, f"✓ Position '{position_name}' request completed")
        else:
            self._log_append(status_text,
                f"<span style='color: #c69026;'>⚠ Position '{position_name}' request finished with exit code {exit_code}</span>"
            )
 
    def emergency_stop(self, context='arm'):
        """Toggle emergency stop state (latched)."""
        self.set_emergency_stop_state(not self.emergency_stop_active, source="ui", context=context)
            
    def _on_emergency_stop_state(self, msg: Bool):
        """Sync UI with the latched /arm/emergency_stop state (even if published externally)."""
        self.set_emergency_stop_state(bool(msg.data), source="topic", context='arm')

    def set_emergency_stop_state(self, active: bool, source: str = "ui", context: str = "arm"):
        """
        Centralized state setter.

        Behavior (matches old behavior):
        - Only publishes to emergency_stop topic when source == "ui"
        - Only publishes when the state actually changes
        - Topic callbacks only update UI (no re-publish), preventing feedback loops
        - Topic namespace depends on context and simulation settings
        """
        # If no change, do nothing (prevents repeated publishes / UI churn)
        if active == getattr(self, "emergency_stop_active", False):
            return

        # Update internal state + UI
        self.emergency_stop_active = active
        self._update_emergency_stop_button_ui(context=context)
        # QApplication.processEvents()

        # If this came from the topic, do not publish or trigger side effects
        if source != "ui":
            return

        # Get the appropriate status text widget for this context
        status_text = self._get_status_text_for_context(context)

        if not rclpy.ok():
            self._log_append(status_text, "<span style='color: #c69026;'>⚠ ROS context invalid - cannot set emergency stop</span>")
            return

        # Determine the correct topic based on context and simulation settings
        emergency_stop_topic = self._get_emergency_stop_topic_for_ui(context)

        # Display the command being executed in green color
        action_str = "true" if active else "false"
        cmd_str = f'ros2 topic pub --once {emergency_stop_topic} std_msgs/msg/Bool "{{data: {action_str}}}"'
        self._log_append(status_text, f"<b style='color: #57ab5a;'>▶ {cmd_str}</b>")

        # Publish only on user-triggered change
        try:
            stop_msg = Bool()
            stop_msg.data = active

            # Get or create a persistent publisher for the determined topic
            publisher = self._emergency_stop_publishers.get(emergency_stop_topic)
            if publisher is None:
                qos_profile = QoSProfile(
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=10,
                )
                publisher = self.node.create_publisher(Bool, emergency_stop_topic, qos_profile)
                self._emergency_stop_publishers[emergency_stop_topic] = publisher

            publisher.publish(stop_msg)

        except Exception as e:
            self._log_append(status_text, f"<span style='color: #f47067;'>❌ Failed to publish {emergency_stop_topic}: {e}</span>")
            return

        # User-triggered side-effects only
        try:
            if active:
                self._log_append(status_text, "<span style='color: #c69026; font-weight: bold;'>⚠ EMERGENCY STOP - Published stop signal</span>")

                if self.current_goal_handle is not None:
                    self.current_goal_handle.cancel_goal_async()
                    self._log_append(status_text, "<span style='color: #c69026;'>⚠ Canceling current trajectory goal...</span>")
                    self.current_goal_handle = None

                response = self._send_robot_command('stop', status_text=status_text)
                if response:
                    self._log_append(status_text, "<span style='color: #c69026; font-weight: bold;'>⚠ Robot protective stop triggered</span>")

            else:
                self._log_append(status_text, "<span style='color: #57ab5a; font-weight: bold;'>✓ EMERGENCY STOP RELEASED - Published release signal</span>")

                self._send_robot_command('close safety popup', status_text=status_text)
                response = self._send_robot_command('unlock protective stop', status_text=status_text)
                if response:
                    self._log_append(status_text, "<span style='color: #57ab5a; font-weight: bold;'>✓ Robot protective stop released (requested)</span>")

                    play_resp = self._send_robot_command('play', status_text=status_text)
                    if play_resp:
                        self._log_append(status_text, "<span style='color: #57ab5a; font-weight: bold;'>✓ Robot program started (play)</span>")

        except Exception as e:
            self._log_append(status_text, f"<span style='color: #f47067;'>❌ Error while applying emergency stop state: {e}</span>")


    def _update_emergency_stop_button_ui(self, context='arm'):
        """Update button label + color according to emergency stop state.
        Updates both buttons to keep them in sync."""
        if self.emergency_stop_active:
            text = "EMERGENCY STOP ACTIVE (Click to Release)"
            style = "background-color: #8b0000; color: white; font-weight: bold;"
            checked = True
        else:
            text = "EMERGENCY STOP (Click to Activate)"
            style = "background-color: red; color: white; font-weight: bold;"
            checked = False

        # Update Arm Control button
        if hasattr(self, "btn_emergency_stop"):
            self.btn_emergency_stop.setText(text)
            self.btn_emergency_stop.setStyleSheet(style)
            self.btn_emergency_stop.setChecked(checked)

        # Update Full Control button
        if hasattr(self, "btn_full_control_emergency_stop"):
            self.btn_full_control_emergency_stop.setText(text)
            self.btn_full_control_emergency_stop.setStyleSheet(style)
            self.btn_full_control_emergency_stop.setChecked(checked)
 
    def _refresh_tab_activity(self):
        """Fill each tab that has something running with the started-button green.

        Every start in this UI turns its button #4CAF50 and every stop or exit
        clears it, PC2-only launches included, so a green button is the running
        flag. The Demo tab has no such button and goes by its process."""
        active = []
        for index in range(self.tabs.count()):
            page = self.tabs.widget(index)
            if any('4caf50' in button.styleSheet().lower()
                   for button in page.findChildren(QPushButton)):
                active.append(index)
            elif page is self._demo_tab_page and self.demo_process is not None:
                active.append(index)
        self.tabs.tabBar().set_active_tabs(active)
        return active

    def _confirm_close_while_running(self):
        """Ask before closing on anything still running; True closes."""
        active = self._refresh_tab_activity()
        if not active:
            return True
        names = ', '.join(self.tabs.tabText(index) for index in active)
        message = (f"Still running from: {names}.\n\n"
                   "These keep running after the window closes, and a reopened UI "
                   "cannot stop them; only a terminal can.")
        if self.demo_process is not None:
            message += "\n\nThe Demo is stopped on close."
        reply = QMessageBox.question(
            self,
            'Close while running?',
            message + "\n\nClose anyway?",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        return reply == QMessageBox.Yes

    def closeEvent(self, event):
        if not self._confirm_close_while_running():
            event.ignore()
            return
        # Stop the embedded xterms while the window they draw into still exists.
        # Child widgets get no close event of their own, so they used to outlive
        # the UI and die later on an X BadWindow error.
        for terminal in (self.base_terminal, self.joint_terminal):
            terminal.close()
        # A demo must not keep driving with its panel gone.
        if getattr(self, 'demo_process', None) is not None:
            self._abort_demo()
            self._signal_demo_tree(self.demo_process, signal.SIGINT)
        self.timer.stop()
        self.pc2_only_timer.stop()
        self.localization_timer.stop()
        self.map_timer.stop()
        self.tab_activity_timer.stop()
        self.localization_monitor.stop()

        # Detach every QProcess from this window so Qt does NOT send SIGTERM
        # to the underlying OS processes when the window is destroyed.
        for process in list(self.process_map.values()):
            try:
                process.setParent(None)
            except Exception:
                pass
        self.process_map.clear()

        for proc in (self.fsm_launch_process, self.fsm_node_process):
            if proc is not None:
                try:
                    proc.setParent(None)
                except Exception:
                    pass
        self.fsm_launch_process = None
        self.fsm_node_process = None
        if self.multi_robot_tab is not None:
            self.multi_robot_tab.detach()

        # Close robot socket if connected
        if self.robot_socket:
            try:
                self.robot_socket.close()
            except Exception:
                pass

        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        event.accept()

    def _cleanup_ros_children(self):
        """Best-effort cleanup of ROS child processes launched by ros2 launch/run. Only called on window close."""
        patterns = [
            'rviz2',
            'ros2_control_node',
            'publisher_joint_trajectory_planned',
            'planner_node',
            'end_effector_pose_node',
            'position_sender_node',
            'align_ee_to_wall',
            'robot_state_publisher',
        ]
        for pat in patterns:
            try:
                subprocess.run(['pkill', '-9', '-f', pat], timeout=1, stderr=subprocess.DEVNULL)
            except:
                pass
 
    def _process_tree(self, pid):
        """``(pid, command line)`` of every descendant of `pid`."""
        found, todo = [], [pid]
        while todo:
            parent = todo.pop()
            try:
                children = subprocess.run(['pgrep', '-P', str(parent)], capture_output=True,
                                          text=True, timeout=1).stdout.split()
            except Exception:
                children = []
            for child in children:
                command = self._cmdline(int(child))
                if command is not None:
                    found.append((int(child), command))
                    todo.append(int(child))
        return found

    @staticmethod
    def _cmdline(pid):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                return f.read().replace(b'\0', b' ').decode(errors='replace').strip()
        except OSError:
            return None

    def _kill_launch_survivors(self, tree, status_text):
        """SIGTERM, then SIGKILL, the processes of a stopped launch that are still
        running. ``ros2 launch`` can exit before its nodes do, and a node that
        ignores SIGINT (octomap_server) was then left running, one more after
        every stop. A pid whose command line changed was reused and is left
        alone, and so is rtabmap: a local mapping save may still be writing
        the database, and it exits by itself when done.
        """
        survivors = [(pid, cmd) for pid, cmd in tree
                     if self._cmdline(pid) == cmd and 'rtabmap_slam' not in cmd]
        if not survivors:
            return
        self._log_append(status_text, f"⚠ {len(survivors)} process(es) outlived the launch; "
                                      f"terminating: {', '.join(str(p) for p, _ in survivors)}")
        for pid, _ in survivors:
            try:
                os.kill(pid, signal.SIGTERM)
            except OSError:
                pass
        deadline = time.time() + 3.0
        while time.time() < deadline and any(self._cmdline(p) == c for p, c in survivors):
            QApplication.processEvents()
            time.sleep(0.1)
        for pid, cmd in survivors:
            if self._cmdline(pid) == cmd:
                try:
                    os.kill(pid, signal.SIGKILL)
                except OSError:
                    pass

    def _cleanup_ros_children_of_pid(self, parent_pid):
        """Kill specific ROS child processes that are descendants of the given parent PID."""
        if not parent_pid:
            return
 
        # Get all child PIDs recursively
        try:
            result = subprocess.run(['pgrep', '-P', str(parent_pid)], 
                                  capture_output=True, text=True, timeout=1)
            child_pids = result.stdout.strip().split('\n')
 
            for child_pid in child_pids:
                if child_pid:
                    # Recursively kill children's children
                    self._cleanup_ros_children_of_pid(int(child_pid))
                    # Kill this child
                    try:
                        subprocess.run(['kill', '-9', child_pid], timeout=1, stderr=subprocess.DEVNULL)
                    except:
                        pass
        except:
            pass

    def _this_robot_pids(self, pattern):
        """``pgrep -f pattern``, limited to this UI's robot: the same ROS domain and
        Gazebo partition as the UI, not the multi-robot link's processes. Pokeye's
        simulation (Multi-Robot Sim tab) runs in another domain and partition."""
        try:
            r = subprocess.run(['pgrep', '-f', pattern], capture_output=True, text=True, timeout=2)
            pids = [int(x) for x in r.stdout.split()]
        except Exception:
            return []
        if launcher_procs is None:
            return pids
        scope = launcher_procs.robot_identity(os.environ)
        return [pid for pid in pids
                if pid != os.getpid() and launcher_procs.in_robot_scope(pid, scope)]

    def _kill_gazebo_processes(self):
        """SIGKILL this robot's Gazebo (Ignition/gz) processes. Only Gazebo started
        from this UI's environment: Pokeye's Gazebo (another partition) is left alone."""
        gz_patterns = [
            'gz sim',
            'ign gazebo',
            'ruby.*gz',
            'gzserver',
            'gz-sim',
        ]
        for pattern in gz_patterns:
            for pid in self._this_robot_pids(pattern):
                try:
                    os.kill(pid, signal.SIGKILL)
                except OSError:
                    pass
    
    def populate_process_combo(self, ps_output):
        """Parse ps output and populate the process combobox"""
        self.current_process_list = []
        self.process_combo.clear()
        
        if not ps_output:
            self.process_combo.addItem("No processes found")
            return
        
        lines = ps_output.strip().split('\n')
        item_index = 0
        for line in lines:
            if not line.strip():
                continue
            
            # Parse ps aux output: USER PID %CPU %MEM VSZ RSS TTY STAT START TIME COMMAND
            parts = line.split(None, 10)  # Split into max 11 parts
            if len(parts) >= 11:
                pid = parts[1]
                command = parts[10]
                
                # Store process info and add to combobox
                process_info = {'pid': pid, 'command': command, 'full_line': line}
                self.current_process_list.append(process_info)
                
                # Display only PID in the combobox
                display_text = f"PID: {pid}"
                self.process_combo.addItem(display_text)
                
                # Set tooltip to show full command
                tooltip = f"PID: {pid}\nCommand: {command}"
                self.process_combo.setItemData(item_index, tooltip, Qt.ToolTipRole)
                item_index += 1
        
        if not self.current_process_list:
            self.process_combo.addItem("No processes found")
        else:
            self._log_append(self.full_control_status_text,
                             f"<span style='color: #57ab5a;'>Found {len(self.current_process_list)} ROS2 processes</span>")

    def kill_selected_process(self):
        """Kill the process selected in the combobox"""
        current_index = self.process_combo.currentIndex()

        if current_index < 0 or current_index >= len(self.current_process_list):
            self._log_append(self.full_control_status_text,
                             "<span style='color: #d73a49;'>No process selected or invalid selection</span>")
            return

        process_info = self.current_process_list[current_index]
        pid = process_info['pid']
        command = process_info['command']

        from PyQt5.QtWidgets import QMessageBox
        if process_info.get('host') == 'PC2':
            # A PC2 pid means nothing here: only PC2's launcher may kill it.
            reply = QMessageBox.question(
                self,
                'Confirm Kill Process on PC2',
                f"Are you sure you want to kill process {pid} on PC2?\n\nCommand: {command[:100]}",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No
            )
            if reply == QMessageBox.Yes:
                self._pc2_kill([pid])
                QTimer.singleShot(500, self.run_full_control_ps_ros)
            return

        # Confirm and kill
        reply = QMessageBox.question(
            self,
            'Confirm Kill Process',
            f"Are you sure you want to kill process {pid}?\n\nCommand: {command[:100]}",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )

        if reply == QMessageBox.Yes:
            # Execute kill command
            kill_process = QProcess(self)
            kill_process.setProcessChannelMode(QProcess.MergedChannels)

            cmd_str = f'kill -9 {pid}'
            self._log_append(self.full_control_status_text,
                             f"<b style='color: #d73a49;'>▶ {cmd_str}</b>")

            kill_process.finished.connect(lambda: self._on_kill_process_finished(pid, kill_process))
            kill_process.start('kill', ['-9', pid])

    def _on_kill_process_finished(self, pid, process):
        """Handle kill process completion"""
        exit_code = process.exitCode()

        if exit_code == 0:
            self._log_append(self.full_control_status_text,
                             f"<span style='color: #57ab5a;'>✓ Successfully killed process {pid}</span>")
            # Refresh the process list after killing
            QTimer.singleShot(500, self.run_full_control_ps_ros)
        else:
            error_output = process.readAllStandardOutput().data().decode()
            self._log_append(self.full_control_status_text,
                             f"<span style='color: #d73a49;'>✗ Failed to kill process {pid}: {error_output}</span>")

    def kill_all_processes(self):
        """Kill all detected processes except UI itself and ros2 daemon"""
        if not self.current_process_list:
            self._log_append(self.full_control_status_text,
                             "<span style='color: #d73a49;'>No processes to kill</span>")
            return

        # Get our own PID to exclude
        ui_pid = os.getpid()

        # Filter processes to kill (exclude UI and ros2 daemon)
        processes_to_kill = []
        pc2_to_kill = []
        for process_info in self.current_process_list:
            pid = process_info['pid']
            command = process_info['command'].lower()

            # PC2's processes go to PC2's launcher, never to os.kill here: the
            # same number is a different process (maybe this UI) on this computer.
            if process_info.get('host') == 'PC2':
                if not ('ros2' in command and 'daemon' in command):
                    pc2_to_kill.append(process_info)
                continue

            # Skip our own process
            if int(pid) == ui_pid:
                continue

            # Skip ros2 daemon
            if 'ros2' in command and 'daemon' in command:
                continue

            # Skip if it's the UI.py script
            if 'ui.py' in command:
                continue

            processes_to_kill.append(process_info)

        if not processes_to_kill and not pc2_to_kill:
            self._log_append(self.full_control_status_text,
                             "<span style='color: #d73a49;'>No processes to kill (all are protected)</span>")
            return

        # Confirm kill all
        from PyQt5.QtWidgets import QMessageBox
        where = (f"{len(processes_to_kill)} here and {len(pc2_to_kill)} on PC2" if pc2_to_kill
                 else f"{len(processes_to_kill)}")
        spared = " and PC2's process launcher" if pc2_to_kill else ""
        reply = QMessageBox.question(
            self,
            'Confirm Kill All Processes',
            f"Are you sure you want to kill {where} process(es)?\n\n"
            f"This will kill all detected processes except the UI, the ros2 daemon{spared}.",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )

        if reply == QMessageBox.Yes:
            killed_count = 0
            failed_count = 0

            self._log_append(self.full_control_status_text,
                             f"<b style='color: #d73a49;'>▶ Killing {len(processes_to_kill)} process(es)...</b>")

            for process_info in processes_to_kill:
                pid = process_info['pid']
                command = process_info['command']

                try:
                    # Use os.kill for synchronous killing
                    os.kill(int(pid), signal.SIGKILL)
                    self._log_append(self.full_control_status_text,
                                     f"<span style='color: #57ab5a;'>✓ Killed PID {pid}: {command[:60]}...</span>")
                    killed_count += 1
                except ProcessLookupError:
                    self._log_append(self.full_control_status_text,
                                     f"<span style='color: #e3b341;'>⚠ Process {pid} already terminated</span>")
                    failed_count += 1
                except PermissionError:
                    self._log_append(self.full_control_status_text,
                                     f"<span style='color: #d73a49;'>✗ Permission denied for PID {pid}</span>")
                    failed_count += 1
                except Exception as e:
                    self._log_append(self.full_control_status_text,
                                     f"<span style='color: #d73a49;'>✗ Failed to kill PID {pid}: {str(e)}</span>")
                    failed_count += 1

            if pc2_to_kill:
                pc2_killed, pc2_failed = self._pc2_kill([info['pid'] for info in pc2_to_kill])
                killed_count += pc2_killed
                failed_count += pc2_failed

            self._log_append(self.full_control_status_text,
                             f"<b style='color: #57ab5a;'>Finished: {killed_count} killed, {failed_count} failed</b>")

            # Refresh the process list after killing
            QTimer.singleShot(500, self.run_full_control_ps_ros)
 
    # ───────────────────────── FSM TAB ─────────────────────────

    def _create_fsm_tab(self):
        """Create the FSM control tab."""
        fsm_tab = QWidget()
        fsm_tab_layout = QVBoxLayout(fsm_tab)

        # ── Controls row ──
        controls_row = QHBoxLayout()

        controls_row.addWidget(QLabel("Sim Mode:"))
        self.fsm_sim_combo = QComboBox()
        # Real robot first, so a freshly opened UI does not start the FSM in
        # simulation: with "true" listed first, four field attempts on
        # 2026-09-18 brought up Gazebo instead of the robot and were read as
        # random node crashes (point_cloud_aggregator, headless rviz). This is
        # the only sim selector in the UI that defaulted to true; the arm
        # panel's and fsm_node's own --sim both default to false.
        self.fsm_sim_combo.addItems(["false", "true"])
        controls_row.addWidget(self.fsm_sim_combo)

        controls_row.addSpacing(16)
        controls_row.addWidget(QLabel("Planner Backend:"))
        self.fsm_planner_combo = QComboBox()
        self.fsm_planner_combo.addItems(["legacy", "moveit"])
        controls_row.addWidget(self.fsm_planner_combo)

        controls_row.addSpacing(16)
        controls_row.addWidget(QLabel("Initial State:"))
        self.fsm_state_combo = QComboBox()
        self.fsm_state_combo.addItems([
            "ScanWall", "CreateMap", "ObjectID", "GeometryReconstruction", "ScanFloor",
            "ArmFolding", "ArmUnfolding", "NavigateToTarget",
            # Offline: process the latest recorded sensor session from disk and
            # finish. No robot stack is launched (fsm_node's offline bootstrap).
            "SensorDataProcessing",
        ])
        controls_row.addWidget(self.fsm_state_combo)

        # Whole-body control for the ScanWall sweep. "true" replaces the Nav2
        # position goal + wall_parallel_controller during a segment sweep with a
        # single base+arm control law (task_planner_fsm/wbc). Passed through as
        # the ctx flag the state reads; the FSM itself gates it to simulation.
        controls_row.addSpacing(16)
        controls_row.addWidget(QLabel("WBC:"))
        self.fsm_wbc_combo = QComboBox()
        self.fsm_wbc_combo.addItems(["false", "true"])
        self.fsm_wbc_combo.setToolTip(
            "Whole-body (base + arm) sweep in ScanWall instead of the Nav2 sweep.\n"
            "Simulation only: on the real robot force_mode cannot run alongside\n"
            "the streaming velocity controller it needs."
        )
        controls_row.addWidget(self.fsm_wbc_combo)
        # Whether the whole-body sweep presses the plate onto the wall or holds
        # a standoff. Always passed as -p wbc_press so the run does what the box
        # shows; it follows the sim combo to fsm_node's own default (press on the
        # robot, not in Gazebo, which has no F/T sensor to end a press).
        self.fsm_wbc_press_check = QCheckBox("Press")
        self.fsm_wbc_press_check.setToolTip(
            "Press the sensor plate onto the wall during the WBC sweep\n"
            "(fsm_node -p wbc_press:=true). Unticked holds a standoff instead.\n"
            "Follows Sim Mode (ticked on the robot, unticked in sim); leave it\n"
            "unticked in sim, where no contact force ever arrives.")
        self.fsm_wbc_press_check.setChecked(self.fsm_sim_combo.currentText() == "false")
        self.fsm_sim_combo.currentTextChanged.connect(
            lambda sim: self.fsm_wbc_press_check.setChecked(sim == "false"))
        controls_row.addWidget(self.fsm_wbc_press_check)
        # Recorded session for the offline SensorDataProcessing run. Only
        # meaningful for that state; the FSM's own fallback ("latest") is the
        # default, and a named session goes to fsm_node as the same parameter
        # override the README documents (-p hyperspectral_session_dir / -p
        # sensor_session_id), so the UI cannot drift from the terminal path.
        controls_row.addSpacing(16)
        self.fsm_session_label = QLabel("Session:")
        controls_row.addWidget(self.fsm_session_label)
        self.fsm_session_combo = QComboBox()
        self.fsm_session_combo.setMinimumWidth(220)
        self.fsm_session_combo.setToolTip(
            "Recorded session under task_planner_fsm/data/raw to process\n"
            "(SensorDataProcessing only). 'latest' lets fsm_node pick: the newest\n"
            "hyperspectral session, else the GPR session with the newest manifest.")
        controls_row.addWidget(self.fsm_session_combo)
        self.btn_fsm_session_refresh = QPushButton("\u21bb")
        self.btn_fsm_session_refresh.setFixedWidth(28)
        self.btn_fsm_session_refresh.setToolTip("Rescan the recorded sessions")
        self.btn_fsm_session_refresh.clicked.connect(self._refresh_fsm_sessions)
        controls_row.addWidget(self.btn_fsm_session_refresh)
        self.fsm_state_combo.currentTextChanged.connect(self._on_fsm_state_changed)
        self._refresh_fsm_sessions()
        self._on_fsm_state_changed(self.fsm_state_combo.currentText())

        controls_row.addSpacing(24)
        self.btn_fsm_start = QPushButton("Start FSM")
        self.btn_fsm_start.clicked.connect(self._toggle_fsm)
        controls_row.addWidget(self.btn_fsm_start)

        controls_row.addStretch()
        fsm_tab_layout.addLayout(controls_row)

        # ── Options row (GPR bridge) ──
        options_row = QHBoxLayout()

        # GPR in the sweep. Ticked leaves fsm_node's own default (probe on for
        # the real robot, off in sim); unticked forces gpr_enabled:=false, e.g.
        # to sweep with the camera alone. Forcing true is deliberately not
        # offered: in sim ScanWall would try to reach the GP8800 and fail.
        self.fsm_gpr_check = QCheckBox("GPR in sweep")
        self.fsm_gpr_check.setChecked(True)
        self.fsm_gpr_check.setToolTip(
            "Drive the GPR probe during the wall sweeps.\n"
            "Unticked: fsm_node -p gpr_enabled:=false (the trigger bridge is not\n"
            "started either). The probe is never driven in sim.")
        self.fsm_gpr_check.toggled.connect(self._on_fsm_gpr_toggled)
        options_row.addWidget(self.fsm_gpr_check)
        options_row.addSpacing(16)

        # GPR trigger bridge (ESP32 fake encoder on Oliwall_2G). Off by default:
        # it is only useful with the real probe on the robot, and a node with
        # nothing to talk to is wasted Jetson time. Ticked, the box starts the
        # bridge from task_planner.launch.py (gpr_trigger_bridge:=true, so it
        # dies with the rest of the launch on Stop) and hands fsm_node
        # gpr_trigger_bridge_required so a sweep refuses to start on a dead link.
        # Unticked, the probe runs on its own wheel: gpr_trigger_publish:=false.
        self.fsm_gpr_bridge_check = QCheckBox("GPR trigger bridge")
        self.fsm_gpr_bridge_check.setToolTip(
            "Start gpr_trigger_bridge (/gpr/trigger -> UDP -> ESP32) with the FSM\n"
            "and require the board to answer before every wall sweep.\n"
            "Unticked: the GPR runs on its own wheel and no triggers are sent\n"
            "(plate travel and unseated stretches are still recorded).\n"
            "Real robot only; leave off in sim and when the GPR is not mounted.")
        self.fsm_gpr_bridge_check.toggled.connect(self._on_fsm_gpr_bridge_toggled)
        options_row.addWidget(self.fsm_gpr_bridge_check)
        # Pre-filled with task_planner.launch.py's gpr_receiver_ip default.
        self.fsm_gpr_ip_input = QLineEdit("192.168.1.166")
        self.fsm_gpr_ip_input.setPlaceholderText("ESP32 IP")
        self.fsm_gpr_ip_input.setMaximumWidth(130)
        self.fsm_gpr_ip_input.setToolTip("ESP32 address on Oliwall_2G (DHCP reservation).")
        options_row.addWidget(self.fsm_gpr_ip_input)

        # Cross-polarized pass: ScanWall sweeps every partition a second time
        # with the plate rolled -90 deg (the GPR's second polarization). On by
        # default, like the FSM's own scan_wall_cross_pol; the value is always
        # passed so the box, not a default somewhere else, decides. Only for the
        # GPR: unticking "GPR in sweep" greys it out and sweeps once.
        options_row.addSpacing(16)
        self.fsm_cross_pol_check = QCheckBox("Cross-polarized sweep")
        self.fsm_cross_pol_check.setChecked(True)
        self.fsm_cross_pol_check.setToolTip(
            "Sweep every wall segment twice: upright, then back with the plate\n"
            "rolled -90 deg (unfolded_fsm_xpol) -- right after each segment, or\n"
            "the whole line back, by scan_wall_cross_pol_order.\n"
            "Unticked: one upright sweep per segment\n"
            "(fsm_node -p scan_wall_cross_pol:=false).")
        options_row.addWidget(self.fsm_cross_pol_check)
        self._on_fsm_gpr_toggled(self.fsm_gpr_check.isChecked())

        # Hyperspectral camera: ScanWall samples it during every wall sweep and
        # SensorDataProcessing classifies what it recorded. Off by default, like
        # the FSM's own hyperspectral_enabled. The box does not start the camera:
        # hyperspectral_node needs the operator for its calibration, so it is
        # started and calibrated from the Sensors tab (or a terminal) first.
        options_row.addSpacing(16)
        self.fsm_hyperspectral_check = QCheckBox("Hyperspectral camera")
        self.fsm_hyperspectral_check.setToolTip(
            "Sample the hyperspectral camera during every wall sweep\n"
            "(fsm_node -p hyperspectral_enabled:=true).\n"
            "Start and calibrate hyperspectral_node in the Sensors tab first:\n"
            "without a calibration the FSM skips the camera and the GPR carries on.")
        options_row.addWidget(self.fsm_hyperspectral_check)
        # Plate travel between two captures (hyperspectral_sample_spacing_m).
        # The FSM's own default is 0.10 m; the UI asks for 0.5 m.
        self.fsm_hyperspectral_spacing_input = QDoubleSpinBox()
        self.fsm_hyperspectral_spacing_input.setRange(0.05, 5.0)
        self.fsm_hyperspectral_spacing_input.setSingleStep(0.05)
        self.fsm_hyperspectral_spacing_input.setDecimals(2)
        self.fsm_hyperspectral_spacing_input.setSuffix(" m")
        self.fsm_hyperspectral_spacing_input.setValue(0.5)
        self.fsm_hyperspectral_spacing_input.setToolTip(
            "Sensor-plate travel between two hyperspectral captures\n"
            "(fsm_node -p hyperspectral_sample_spacing_m).")
        options_row.addWidget(self.fsm_hyperspectral_spacing_input)
        self.fsm_hyperspectral_check.toggled.connect(
            self.fsm_hyperspectral_spacing_input.setEnabled)
        self.fsm_hyperspectral_spacing_input.setEnabled(
            self.fsm_hyperspectral_check.isChecked())

        options_row.addStretch()
        fsm_tab_layout.addLayout(options_row)

        # ── Walls row ──
        # Ticked: the run scans every wall navi-wall detected, each at the
        # heights typed here, without asking for walls in the input box below
        # (fsm_node -p scan_all_walls); a wall the robot cannot reach is skipped.
        # Unticked: the FSM asks for the walls and heights as before.
        walls_row = QHBoxLayout()
        self.fsm_all_walls_check = QCheckBox("Scan all walls (no prompts)")
        self.fsm_all_walls_check.setChecked(True)
        self.fsm_all_walls_check.setToolTip(
            "Scan every detected wall, nearest first, with no wall prompts\n"
            "(fsm_node -p scan_all_walls:=true). A wall the robot cannot reach\n"
            "is skipped instead of stopping the run.\n"
            "Untick to pick the walls and heights in the input box.")
        walls_row.addWidget(self.fsm_all_walls_check)
        walls_row.addSpacing(16)
        self.fsm_lines_z_label = QLabel("Line heights (m):")
        walls_row.addWidget(self.fsm_lines_z_label)
        self.fsm_lines_z_input = QLineEdit("1.5")
        self.fsm_lines_z_input.setMaximumWidth(140)
        self.fsm_lines_z_input.setToolTip(
            "Map-frame height of each scan line on every wall, e.g. 1.5 or 1.5 2.2\n"
            "(fsm_node -p scan_all_walls_lines_z).")
        walls_row.addWidget(self.fsm_lines_z_input)
        self.fsm_all_walls_check.toggled.connect(self.fsm_lines_z_label.setEnabled)
        self.fsm_all_walls_check.toggled.connect(self.fsm_lines_z_input.setEnabled)
        walls_row.addStretch()
        fsm_tab_layout.addLayout(walls_row)

        # ── Jetson/PC2 split row ──
        # The perception half of the FSM's stacks (lidars, cameras, rtabmap,
        # Nav2) runs on PC2 under task_planner_fsm's process_launcher; its
        # console output comes back into this log marked [PC2].
        split_row = QHBoxLayout()
        self.fsm_pc2_check = QCheckBox("Perception on PC2")
        self.fsm_pc2_check.setToolTip(
            "Run the perception half of the FSM's stacks on PC2\n"
            f"(fsm_node -p perception_launcher:={PC2_LAUNCHER}).\n"
            "process_launcher must be running on PC2, with the same\n"
            "ROS_DOMAIN_ID and Fast DDS profile as this computer.")
        split_row.addWidget(self.fsm_pc2_check)
        split_row.addSpacing(16)
        # Sim only: Gazebo runs here, so the raw camera images would cross the
        # network (~30 MB/s of fragmented UDP) and flood it. On the robot the
        # cameras are plugged into PC2 and this stays off.
        self.fsm_no_cameras_check = QCheckBox("Sim: no camera images")
        self.fsm_no_cameras_check.setToolTip(
            "Run the stacks without the RealSense images (lidar-only rtabmap)\n"
            "(fsm_node -p stack_launch_args:=cameras:=false).\n"
            "For the two-computer sim test only; leave off on the robot.")
        self.fsm_no_cameras_check.setEnabled(False)
        self.fsm_pc2_check.toggled.connect(self.fsm_no_cameras_check.setEnabled)
        # On the robot the lidars and cameras are wired to PC2, not this
        # computer. Ticked after the connect so the camera box follows it.
        self.fsm_pc2_check.setChecked(True)
        split_row.addWidget(self.fsm_no_cameras_check)
        split_row.addStretch()
        fsm_tab_layout.addLayout(split_row)
        # ── Restart row: new run from Error/Finished, robot stack kept up ──
        # (The FSM state it depends on is shown in the status panel below.)
        restart_row = QHBoxLayout()
        restart_row.addWidget(QLabel("Restart at:"))
        self.fsm_restart_combo = QComboBox()
        # fsm_node's RESTART_TARGET_STATES: ObjectID onward. Initialization and
        # CreateMap are refused by the node (mapping replaces the running stack).
        self.fsm_restart_combo.addItems(self.FSM_RESTART_TARGETS)
        self.fsm_restart_combo.setCurrentText("GeometryReconstruction")
        restart_row.addWidget(self.fsm_restart_combo)
        self.btn_fsm_restart = QPushButton("Restart")
        self.btn_fsm_restart.setToolTip(
            "Start a new run at the chosen state without stopping fsm_node or the\n"
            "robot stack. Only available while the FSM is in Error or Finished.\n"
            "Wall prompts are answered in the input box below, as on a normal start.\n"
            "The arm is not folded first: check it is clear after an arm-state error.")
        self.btn_fsm_restart.clicked.connect(self._restart_fsm)
        restart_row.addWidget(self.btn_fsm_restart)
        restart_row.addSpacing(24)
        # ── Skip: leave the running state now and jump to a later one ──
        restart_row.addWidget(QLabel("Skip to:"))
        self.fsm_skip_combo = QComboBox()
        # Refilled on every state change with the states after the current one;
        # the first item is the next state.
        self.fsm_skip_combo.addItems(self.FSM_RESTART_TARGETS)
        restart_row.addWidget(self.fsm_skip_combo)
        self.btn_fsm_skip = QPushButton("Skip \u2192")
        self.btn_fsm_skip.setToolTip(
            "Leave the running state now and go to the chosen state. The states in\n"
            "between do not run. Nav2 goals are cancelled first; an arm motion that\n"
            "was already sent is NOT stopped. Skipping past ObjectID uses the walls\n"
            "already saved on disk. Not available in Localize, Error or Finished.")
        self.btn_fsm_skip.clicked.connect(self._skip_fsm_state)
        restart_row.addWidget(self.btn_fsm_skip)
        restart_row.addStretch()
        fsm_tab_layout.addLayout(restart_row)

        # ── Status header ──
        fsm_status_header = QHBoxLayout()
        fsm_status_header.addWidget(QLabel("FSM Output"))
        fsm_status_header.addStretch()

        fsm_status_header.addWidget(QLabel("Filter:"))
        self.fsm_filter_input = QLineEdit()
        self.fsm_filter_input.setPlaceholderText("Filter output lines...")
        self.fsm_filter_input.setMaximumWidth(200)
        self.fsm_filter_input.textChanged.connect(self._fsm_apply_filter)
        fsm_status_header.addWidget(self.fsm_filter_input)

        self.btn_restore_fsm_status = QPushButton("Restore")
        self.btn_restore_fsm_status.clicked.connect(self.restore_fsm_status)
        self.btn_restore_fsm_status.setMaximumWidth(80)
        self.btn_restore_fsm_status.setVisible(False)
        fsm_status_header.addWidget(self.btn_restore_fsm_status)

        btn_clear_fsm_status = QPushButton("Clear")
        btn_clear_fsm_status.clicked.connect(self.clear_fsm_status)
        btn_clear_fsm_status.setMaximumWidth(80)
        fsm_status_header.addWidget(btn_clear_fsm_status)

        # ── Split: output log (left) | status (right; the graph is in the Viz tab) ──
        fsm_split = QSplitter(Qt.Horizontal)
        fsm_log_pane = QWidget()
        fsm_log_layout = QVBoxLayout(fsm_log_pane)
        fsm_log_layout.setContentsMargins(0, 0, 0, 0)
        fsm_log_layout.addLayout(fsm_status_header)

        # ── Status output (full width, wrapped) ──
        self.fsm_status_text = QTextEdit()
        self.fsm_status_text.setReadOnly(True)
        self.fsm_status_text.setAcceptRichText(True)
        self.fsm_status_text.setLineWrapMode(QTextEdit.WidgetWidth)
        self.fsm_status_text.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.fsm_status_text.setStyleSheet(
            "background-color: #22272e; color: #adbac7; border: 1px solid #444c56; "
            "font-family: 'Courier New', monospace; white-space: pre-wrap;"
        )
        font_metrics = QFontMetrics(self.fsm_status_text.font())
        self.fsm_status_text.setTabStopDistance(font_metrics.horizontalAdvance(' ') * 8)
        fsm_log_layout.addWidget(self.fsm_status_text, 1)
        fsm_split.addWidget(fsm_log_pane)
        fsm_split.addWidget(self._create_fsm_telemetry_pane())
        fsm_split.setStretchFactor(0, 3)
        fsm_split.setStretchFactor(1, 1)
        fsm_split.setChildrenCollapsible(False)
        # Problems above the output, in a splitter so either can be given the
        # height.
        fsm_vsplit = QSplitter(Qt.Vertical)
        fsm_vsplit.addWidget(self._create_fsm_problems_group())
        fsm_vsplit.addWidget(fsm_split)
        fsm_vsplit.setStretchFactor(0, 1)
        fsm_vsplit.setStretchFactor(1, 3)
        fsm_vsplit.setChildrenCollapsible(False)
        fsm_vsplit.setSizes([240, 440])
        fsm_tab_layout.addWidget(fsm_vsplit, 1)
        self.fsm_problems_vsplit = fsm_vsplit
        self._update_fsm_restart_ui()

        # ── Stdin input row ──
        stdin_row = QHBoxLayout()
        stdin_row.addWidget(QLabel("Send input:"))
        self.fsm_stdin_input = QLineEdit()
        self.fsm_stdin_input.setPlaceholderText("Type input for the running FSM process and press Enter...")
        self.fsm_stdin_input.setEnabled(False)
        self.fsm_stdin_input.returnPressed.connect(self._send_fsm_input)
        stdin_row.addWidget(self.fsm_stdin_input)
        self.btn_fsm_send_input = QPushButton("Send")
        self.btn_fsm_send_input.setMaximumWidth(70)
        self.btn_fsm_send_input.setEnabled(False)
        self.btn_fsm_send_input.clicked.connect(self._send_fsm_input)
        stdin_row.addWidget(self.btn_fsm_send_input)
        fsm_tab_layout.addLayout(stdin_row)

        return fsm_tab

    def _create_fsm_problems_group(self):
        """Why the FSM failed, without reading the whole output: a card for each
        state failure (/fsm/event) and the errors found in the output."""
        group = QGroupBox("Problems")
        layout = QVBoxLayout(group)
        layout.setContentsMargins(6, 4, 6, 6)

        header = QHBoxLayout()
        self.fsm_problems_summary_label = QLabel()
        self.fsm_problems_summary_label.setTextFormat(Qt.RichText)
        header.addWidget(self.fsm_problems_summary_label, 1)
        self.fsm_show_warnings_check = QCheckBox("Show warnings")
        self.fsm_show_warnings_check.setToolTip(
            "List [WARN] lines too. Off by default: a normal run prints many.")
        self.fsm_show_warnings_check.toggled.connect(self._fsm_refresh_problems)
        header.addWidget(self.fsm_show_warnings_check)
        btn_save = QPushButton("Save report…")
        btn_save.setToolTip(
            "Write the failures and the error/warning list to a text file, with\n"
            "the whole FSM output next to it (<name>_full_log.txt).")
        btn_save.clicked.connect(self._fsm_save_problem_report)
        header.addWidget(btn_save)
        btn_clear = QPushButton("Clear")
        btn_clear.setMaximumWidth(80)
        btn_clear.setToolTip("Forget the failures and errors listed here (Start FSM does this too).")
        btn_clear.clicked.connect(self._fsm_clear_problems)
        header.addWidget(btn_clear)
        layout.addLayout(header)

        split = QSplitter(Qt.Vertical)
        split.setChildrenCollapsible(False)
        self.fsm_failures_view = QTextBrowser()
        self.fsm_failures_view.setOpenLinks(False)
        self.fsm_failures_view.anchorClicked.connect(self._on_fsm_failure_link)
        self.fsm_failures_view.setStyleSheet(
            "background-color: #22272e; color: #adbac7; border: 1px solid #444c56; "
            "font-family: 'Courier New', monospace;")
        self.fsm_failures_view.setVisible(False)
        split.addWidget(self.fsm_failures_view)

        self.fsm_problems_tree = QTreeWidget()
        self.fsm_problems_tree.setHeaderLabels(["Last seen", "×", "State", "Source", "Message"])
        # Decorated for the "During shutdown" group row.
        self.fsm_problems_tree.setRootIsDecorated(True)
        self.fsm_problems_tree.setUniformRowHeights(True)
        self.fsm_problems_tree.setAlternatingRowColors(True)
        self.fsm_problems_tree.setSortingEnabled(True)
        self.fsm_problems_tree.sortByColumn(0, Qt.DescendingOrder)
        self.fsm_problems_tree.setToolTip("Double-click a line to show it in the FSM output.")
        self.fsm_problems_tree.header().setStretchLastSection(True)
        metrics = QFontMetrics(self.fsm_problems_tree.font())
        for column, sample in ((0, "Last seen__"), (1, "9999_"), (2, "WallTargetSelection"),
                               (3, "PC2 · controller_server")):
            self.fsm_problems_tree.setColumnWidth(column, metrics.horizontalAdvance(sample) + 16)
        self.fsm_problems_tree.itemActivated.connect(self._on_fsm_problem_activated)
        split.addWidget(self.fsm_problems_tree)
        layout.addWidget(split, 1)
        self.fsm_problems_split = split

        self._fsm_refresh_problems()
        return group

    def _create_fsm_telemetry_pane(self):
        """Status fields from the /fsm/* telemetry topics."""
        pane = QWidget()
        layout = QVBoxLayout(pane)
        layout.setContentsMargins(0, 0, 0, 0)

        status_group = QGroupBox("FSM Status")
        form = QFormLayout(status_group)
        self.fsm_current_state_label = QLabel("—")
        self.fsm_current_state_label.setStyleSheet("font-weight: bold;")
        self.fsm_phase_label = QLabel("—")
        self.fsm_elapsed_label = QLabel("—")
        self.fsm_progress_label = QLabel("—")
        form.addRow("Current state:", self.fsm_current_state_label)
        self._build_fsm_transition_summary_rows(form)
        form.addRow("Phase:", self.fsm_phase_label)
        form.addRow("Elapsed:", self.fsm_elapsed_label)
        form.addRow("Progress:", self.fsm_progress_label)
        self._build_localization_indicator(form)
        layout.addWidget(status_group)
        layout.addStretch()
        return pane

    def _build_fsm_transition_summary_rows(self, form):
        """Add "Last transition" and "Summary" rows, kept up to date by
        _update_fsm_telemetry_ui, to a QFormLayout."""
        transition, summary = QLabel("—"), QLabel("—")
        for label in (transition, summary):
            label.setWordWrap(True)
        form.addRow("Last transition:", transition)
        form.addRow("Summary:", summary)
        self.fsm_transition_summary_labels.append((transition, summary))

    def _create_fsm_graph_group(self):
        """State graph from /fsm/graph, shown in the Viz tab next to the map."""
        graph_group = QGroupBox("FSM Graph")
        graph_layout = QVBoxLayout(graph_group)
        zoom_row = QHBoxLayout()
        zoom_hint = QLabel("Wheel to zoom")
        zoom_hint.setMinimumWidth(1)
        zoom_row.addWidget(zoom_hint)
        zoom_row.addStretch()
        self.fsm_graph_view = FsmGraphView()
        self.fsm_graph_view.setMinimumSize(200, 200)
        for text, action in (
            ("-", lambda: self.fsm_graph_view.zoom(1.0 / 1.15)),
            ("Reset", self.fsm_graph_view.fit),
            ("+", lambda: self.fsm_graph_view.zoom(1.15)),
        ):
            button = QPushButton(text)
            button.setMaximumWidth(60)
            button.clicked.connect(action)
            zoom_row.addWidget(button)
        graph_layout.addLayout(zoom_row)
        graph_layout.addWidget(self.fsm_graph_view, 1)
        return graph_group

    def _create_map_tab(self, fsm_graph_group):
        """Viz tab: 2D map with the robot, its footprint, Nav2 path/goal and detected walls (RViz stand-in)."""
        map_tab = QWidget()
        layout = QVBoxLayout(map_tab)

        # View options, then the FSM graph, in a column left of the map. The
        # options start collapsed behind a toggle so the graph gets the height.
        options_pane = QWidget()
        column = QVBoxLayout(options_pane)
        column.setContentsMargins(0, 0, 0, 0)
        options_toggle = QToolButton()
        options_toggle.setText("Display")
        options_toggle.setCheckable(True)
        options_toggle.setAutoRaise(True)
        options_toggle.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        options_toggle.setArrowType(Qt.RightArrow)
        column.addWidget(options_toggle)
        options_box = QWidget()
        options_box.setVisible(False)
        column.addWidget(options_box)
        options_toggle.toggled.connect(options_box.setVisible)
        options_toggle.toggled.connect(
            lambda checked: options_toggle.setArrowType(Qt.DownArrow if checked else Qt.RightArrow))
        options = QVBoxLayout(options_box)
        options.setContentsMargins(12, 0, 0, 0)
        self.map_follow_check = QCheckBox("Follow robot")
        self.map_follow_check.setChecked(True)
        options.addWidget(self.map_follow_check)
        self.map_grid_check = QCheckBox("2D map")
        self.map_grid_check.setChecked(True)
        self.map_grid_check.setToolTip(
            "RTAB-Map's /map occupancy grid. Subscribed only while shown and the\n"
            "Viz tab is visible; cleared when RTAB-Map stops.")
        options.addWidget(self.map_grid_check)
        self.map_walls_check = QCheckBox("Wall markers")
        self.map_walls_check.setChecked(True)
        self.map_walls_check.setToolTip("Walls from /wall_detection_node/walls, labelled W1, W2, ...")
        options.addWidget(self.map_walls_check)
        self.map_costmap_check = QCheckBox("Local costmap")
        self.map_costmap_check.setChecked(True)
        self.map_costmap_check.setToolTip(
            "Nav2's /local_costmap/costmap (rolling window around the robot, ~2 Hz).\n"
            "Subscribed only while shown and the Viz tab is visible.")
        options.addWidget(self.map_costmap_check)
        self.map_footprint_check = QCheckBox("Footprint")
        self.map_footprint_check.setChecked(True)
        self.map_footprint_check.setToolTip(
            "Nav2's /local_costmap/published_footprint (arm-aware when the\n"
            "dynamic footprint publisher runs).")
        options.addWidget(self.map_footprint_check)
        self.map_peer_check = QCheckBox("Pokeye")
        self.map_peer_check.setChecked(True)
        self.map_peer_check.setToolTip(
            "Pokeye from its /pokeye/robot_state (its own localization, relayed into\n"
            "this domain): current footprint, the next metres of its Nav2 plan and\n"
            "its name, in orange. Real robots and the multi-robot simulation alike;\n"
            "nothing while Oliwall works alone.")
        options.addWidget(self.map_peer_check)
        self.map_plan_footprints_check = QCheckBox("Plan footprints")
        self.map_plan_footprints_check.setChecked(False)
        self.map_plan_footprints_check.setToolTip(
            "/plan_footprints: the footprint along Nav2's plan at its planned headings\n"
            "(navi_wall plan_footprint_visualizer, runs with the dynamic footprint).\n"
            "Subscribed only while shown and the Viz tab is visible.")
        options.addWidget(self.map_plan_footprints_check)
        self.map_frames_check = QCheckBox("TF frames")
        self.map_frames_check.setChecked(True)
        self.map_frames_check.setToolTip(
            "map and odom axes (x red, y green), odom at /tf's map->odom.\n"
            "Subscribes to /tf only while shown and the Viz tab is visible.")
        options.addWidget(self.map_frames_check)
        column.addWidget(fsm_graph_group, 1)

        toolbar = QHBoxLayout()
        self.map_goal_button = QPushButton("2D Goal Pose")
        self.map_goal_button.setCheckable(True)
        self.map_goal_button.setToolTip(
            "Click on the map for the goal position, drag for its heading (Esc to abort).\n"
            "Publishes /goal_pose like RViz; it preempts any Nav2 goal in progress.")
        toolbar.addWidget(self.map_goal_button)
        self.map_pose_button = QPushButton("2D Pose Estimate")
        self.map_pose_button.setCheckable(True)
        self.map_pose_button.setToolTip(
            "Click on the map where the robot is, drag for the turret's heading (Esc to abort).\n"
            "Publishes /rtabmap/initialpose like RViz; RTAB-Map then relocalizes around it.")
        toolbar.addWidget(self.map_pose_button)
        self.map_relocalize_button = QPushButton("Relocalize")
        self.map_relocalize_button.setToolTip(
            "Search the whole map for the robot with the lidars (global_relocalizer).\n"
            "Sets RTAB-Map's pose if the match is clear; keeps it if it already agrees.\n"
            "Needs localization mode with global_relocalization:=true (the default).")
        self.map_relocalize_button.clicked.connect(self._relocalize)
        toolbar.addWidget(self.map_relocalize_button)
        self.map_goal_label = QLabel("")
        toolbar.addWidget(self.map_goal_label)
        toolbar.addStretch()

        # Hint and summary in their own row, shrinkable: as minimum widths they
        # widened the whole window when the tab was shown (and the summary
        # changes on every refresh).
        info_row = QHBoxLayout()
        hint = QLabel("Mouse wheel to zoom, drag to pan, Shift+drag to rotate")
        hint.setMinimumWidth(1)
        info_row.addWidget(hint)
        info_row.addStretch()
        self.map_summary_label = QLabel("—")
        self.map_summary_label.setStyleSheet("color: #8b949e;")
        self.map_summary_label.setMinimumWidth(1)
        info_row.addWidget(self.map_summary_label)

        state_colors = {state: color for state, (_, color, _) in self._LOCALIZATION_STYLES.items()}
        self.map_view = MapView(self.localization_monitor, state_colors)
        self.map_view.setMinimumSize(400, 300)
        self.map_follow_check.toggled.connect(
            lambda checked: setattr(self.map_view, 'follow_robot', checked))
        self.map_grid_check.toggled.connect(self.map_view.set_map_visible)
        self.map_walls_check.toggled.connect(self.map_view.set_walls_visible)
        self.map_costmap_check.toggled.connect(self.map_view.set_costmap_visible)
        self.map_footprint_check.toggled.connect(self.map_view.set_footprint_visible)
        self.map_peer_check.toggled.connect(self.map_view.set_peer_visible)
        self.map_plan_footprints_check.toggled.connect(self.map_view.set_plan_footprints_visible)
        self.map_frames_check.toggled.connect(self.map_view.set_frames_visible)
        self.map_goal_button.toggled.connect(
            lambda checked: self._on_map_pick_toggled('goal', checked))
        self.map_pose_button.toggled.connect(
            lambda checked: self._on_map_pick_toggled('pose', checked))
        self.map_view.goal_selected.connect(self._on_map_pose_picked)
        for text, action in (
            ("-", lambda: self.map_view.zoom(1.0 / 1.15)),
            ("Fit map", self._fit_map_view),
            ("+", lambda: self.map_view.zoom(1.15)),
        ):
            button = QPushButton(text)
            button.setMaximumWidth(80)
            button.clicked.connect(action)
            toolbar.addWidget(button)
        layout.addLayout(toolbar)
        layout.addLayout(info_row)

        fsm_form = QFormLayout()
        self._build_fsm_transition_summary_rows(fsm_form)
        layout.addLayout(fsm_form)
        self._update_fsm_telemetry_ui()
        self._build_localization_indicator(layout)
        # Splitter so the column can be dragged wider to read the graph.
        map_split = QSplitter(Qt.Horizontal)
        map_split.addWidget(options_pane)
        map_split.addWidget(self.map_view)
        map_split.setStretchFactor(0, 0)
        map_split.setStretchFactor(1, 1)
        map_split.setSizes([300, 1000])
        map_split.setChildrenCollapsible(False)
        layout.addWidget(map_split, 1)
        return map_tab

    def _fit_map_view(self):
        # Fitting shows the whole map, so stop re-centring on the robot.
        self.map_follow_check.setChecked(False)
        self.map_view.fit()

    def _on_map_pick_toggled(self, target, checked):
        # Both buttons share MapView's press-drag-release pose picking; only one
        # is on at a time and it decides what the picked pose is published as.
        buttons = {'goal': self.map_goal_button, 'pose': self.map_pose_button}
        if checked:
            for name, button in buttons.items():
                if name != target:
                    button.setChecked(False)
            self._map_pick_target = target
            self.map_view.set_goal_mode(True)
        elif self._map_pick_target == target:
            self._map_pick_target = None
            self.map_view.set_goal_mode(False)

    def _on_map_pose_picked(self, x, y, yaw):
        if self._map_pick_target == 'pose':
            self._publish_map_initial_pose(x, y, yaw)
        else:
            self._publish_map_goal(x, y, yaw)

    _RELOCALIZE_SERVICE = '/rtabmap/global_relocalizer/relocalize'
    _RELOCALIZE_TIMEOUT = 30.0  # (s) a whole-map search takes ~3 s on the PC

    def _relocalize(self):
        """Ask global_relocalizer for one whole-map search, without blocking the
        Qt thread (the node is spun from a QTimer): poll the future."""
        if getattr(self, '_relocalize_client', None) is None:
            self._relocalize_client = self.node.create_client(Trigger, self._RELOCALIZE_SERVICE)
        if not self._relocalize_client.service_is_ready():
            self._show_relocalize_result(
                False, "relocalizer not running (needs localization mode with "
                       "global_relocalization:=true)")
            return
        future = self._relocalize_client.call_async(Trigger.Request())
        deadline = time.monotonic() + self._RELOCALIZE_TIMEOUT
        self.map_relocalize_button.setEnabled(False)
        self.map_relocalize_button.setText("Searching…")
        timer = QTimer(self)

        def poll():
            if future.done() or time.monotonic() > deadline:
                timer.stop()
                timer.deleteLater()
                self.map_relocalize_button.setEnabled(True)
                self.map_relocalize_button.setText("Relocalize")
                result = future.result() if future.done() else None
                if result is None:
                    future.cancel()
                    self._show_relocalize_result(
                        False, f"no reply in {self._RELOCALIZE_TIMEOUT:.0f} s")
                else:
                    self._show_relocalize_result(result.success, result.message)

        timer.timeout.connect(poll)
        timer.start(100)

    def _show_relocalize_result(self, success, message):
        # The decision comes first ("published ...", "already localized ...",
        # "ambiguous ..."); the scores follow and go to the tooltip.
        summary = message.removeprefix('on request: ').split(' score ')[0]
        self.map_goal_label.setText(f"relocalize: {summary}" if success
                                    else f"relocalize failed: {summary}")
        self.map_goal_label.setStyleSheet("" if success else "color: #f85149;")
        self.map_goal_label.setToolTip(message)

    def _publish_map_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        # RViz's 2D Pose Estimate defaults: x, y 0.25 m^2, yaw 0.0685 rad^2.
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.06853891909122467
        self.initial_pose_publisher.publish(msg)
        self.map_pose_button.setChecked(False)  # one estimate per click, as in RViz
        self.map_goal_label.setStyleSheet("")
        self.map_goal_label.setText(
            f"initial pose ({x:.2f}, {y:.2f}) m, {math.degrees(yaw):.0f}°")

    def _publish_map_goal(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.nav_goal_publisher.publish(msg)
        self.map_goal_button.setChecked(False)  # one goal per click, as in RViz
        self.map_goal_label.setStyleSheet("")
        self.map_goal_label.setText(
            f"sent ({x:.2f}, {y:.2f}) m, {math.degrees(yaw):.0f}°")

    def _refresh_map_tab(self):
        if not self.map_view.isVisible():
            return
        state, _ = self.localization_monitor.snapshot()
        self.map_summary_label.setText(self.map_view.refresh(state))

    # ── Demo tab: omnidirectional base choreography (task_planner_fsm omni_demo) ──

    # (key, label, tooltip, checked by default), in the order the node runs them.
    DEMO_BEHAVIOURS = [
        ("cross", "Cross + diagonals",
         "Forward and back, left and right, then the forward-left diagonal out and back.\n"
         "Turret heading fixed.", True),
        ("square", "Square (clockwise)",
         "Square centred on the start, clockwise, with a stop at every corner.\n"
         "Turret heading fixed.", True),
        ("figure8", "Figure-8",
         "Figure-of-eight through the start, lobes to the left and right.\n"
         "Turret heading fixed.", False),
        ("orbit", "Orbit (facing the centre)",
         "Back off the orbit radius, circle the start clockwise with the turret\n"
         "always facing it, drive back in.", False),
    ]
    # (param, label, min, max, step, decimals, default, suffix); decimals 0 = integer.
    DEMO_PARAMS = [
        ("speed", "Speed", 0.03, 0.20, 0.01, 2, 0.15, " m/s"),
        ("move_distance", "Cross distance", 0.10, 1.50, 0.05, 2, 0.35, " m"),
        ("square_side", "Square side", 0.20, 2.00, 0.05, 2, 0.70, " m"),
        ("square_laps", "Square laps", 1, 5, 1, 0, 2, ""),
        ("figure8_length", "Figure-8 length (L-R)", 0.20, 2.00, 0.05, 2, 0.70, " m"),
        ("figure8_width", "Figure-8 width (F-B)", 0.10, 1.50, 0.05, 2, 0.50, " m"),
        ("figure8_laps", "Figure-8 laps", 1, 5, 1, 0, 1, ""),
        ("orbit_radius", "Orbit radius", 0.15, 1.00, 0.05, 2, 0.35, " m"),
        ("orbit_laps", "Orbit laps", 1, 3, 1, 0, 1, ""),
        ("corner_pause_s", "Pause at corners", 0.0, 5.0, 0.1, 1, 0.5, " s"),
        ("behaviour_pause_s", "Pause between behaviours", 0.0, 10.0, 0.5, 1, 2.0, " s"),
        ("safety_margin", "Safety margin", 0.0, 0.50, 0.01, 2, 0.05, " m"),
    ]
    # (param, label, tooltip, default)
    DEMO_SAFETY = [
        ("check_arm_folded", "Require folded arm",
         "Refuse to start unless the arm joints are at folded_fsm (or folded).\n"
         "Untick only for a base-only stack without arm joint states.", True),
        ("check_clearance", "Pre-start clearance check",
         "Refuse to start if the local costmap shows an obstacle within\n"
         "robot radius (0.6 m) + safety margin of anywhere the path goes.\n"
         "Needs Nav2's /local_costmap/costmap.", True),
        ("runtime_guard", "Hold still if an obstacle approaches",
         "While moving, an obstacle within robot radius + 0.15 m of the robot\n"
         "pauses the demo until it has been clear for 1.5 s.", True),
        ("park_at_start", "Park before starting",
         "Turn the chassis in line with the turret first, so every run starts\n"
         "from the same chassis angle.", True),
        ("park_at_end", "Park at the end",
         "After returning to the start pose, turn the chassis back in line\n"
         "with the turret (the parking procedure).", True),
    ]

    def _create_demo_tab(self):
        """Omnidirectional base demo for expos: a fixed choreography around the
        start pose (task_planner_fsm omni_demo), with checks, RViz view and abort."""
        self.demo_process = None
        self.demo_preflight = False
        self.demo_abort_publisher = self.node.create_publisher(Empty, '/omni_demo/abort', 10)
        self.demo_cmd_vel_publisher = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.demo_status_subscriber = self.node.create_subscription(
            String, '/omni_demo/status', self._on_demo_status,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))

        demo_tab = QWidget()
        layout = QVBoxLayout(demo_tab)

        # ── Controls row ──
        controls = QHBoxLayout()
        controls.addWidget(QLabel("Sim Mode:"))
        self.demo_sim_combo = QComboBox()
        self.demo_sim_combo.addItems(["false", "true"])  # real robot first, as the FSM tab
        self.demo_sim_combo.setToolTip("true runs the demo node with use_sim_time:=true (Gazebo).")
        controls.addWidget(self.demo_sim_combo)
        controls.addSpacing(16)
        self.btn_demo_start = QPushButton("Start Demo")
        self.btn_demo_start.setMinimumWidth(140)
        self.btn_demo_start.setToolTip(
            "ros2 run task_planner_fsm omni_demo with the options below.\n"
            "The robot stack (Full Robot or the FSM) must already be running and the\n"
            "robot standing in the middle of the free area. While running, this\n"
            "button aborts: the robot stops where it is (no return, no parking).\n"
            "The joystick also aborts the demo as soon as it is used.")
        self.btn_demo_start.clicked.connect(self._toggle_demo)
        controls.addWidget(self.btn_demo_start)
        self.btn_demo_check = QPushButton("Check Only")
        self.btn_demo_check.setToolTip(
            "Run the arm and clearance checks and draw the planned path in RViz\n"
            "without moving the robot (omni_demo -p preflight_only:=true).")
        self.btn_demo_check.clicked.connect(lambda: self._start_demo(preflight_only=True))
        controls.addWidget(self.btn_demo_check)
        controls.addSpacing(16)
        self.btn_demo_fold = QPushButton("Fold Arm")
        self.btn_demo_fold.setToolTip("Send the arm to folded_fsm (/send_position, Full Robot stack).")
        self.btn_demo_fold.clicked.connect(lambda: self._send_position_service_call(
            position_name='folded_fsm', status_text=self.demo_status_text,
            output_handler=self._handle_demo_output, ui_context='full'))
        controls.addWidget(self.btn_demo_fold)
        self.btn_demo_rviz = QPushButton("Open Demo RViz")
        self.btn_demo_rviz.setToolTip(
            "rviz2 with task_planner_fsm/rviz/omni_demo.rviz: top-down view centred on the\n"
            "start pose, planned path (blue), driven trail (orange), required clear area,\n"
            "local costmap and the obstacles that failed the check (red).")
        self.btn_demo_rviz.clicked.connect(self._open_demo_rviz)
        controls.addWidget(self.btn_demo_rviz)
        controls.addStretch()
        layout.addLayout(controls)

        # ── Options: behaviours | parameters | safety ──
        options = QHBoxLayout()

        behaviours_box = QGroupBox("Behaviours (run in this order)")
        behaviours_layout = QVBoxLayout(behaviours_box)
        self.demo_behaviour_checks = {}
        for key, label, tip, checked in self.DEMO_BEHAVIOURS:
            box = QCheckBox(label)
            box.setToolTip(tip)
            box.setChecked(checked)
            box.toggled.connect(self._update_demo_estimate)
            behaviours_layout.addWidget(box)
            self.demo_behaviour_checks[key] = box
        hint = QLabel("The robot returns to the start pose\nbetween behaviours.")
        hint.setStyleSheet("color: #8b949e;")
        behaviours_layout.addWidget(hint)
        behaviours_layout.addStretch()
        options.addWidget(behaviours_box)

        params_box = QGroupBox("Parameters")
        params_grid = QGridLayout(params_box)
        self.demo_param_inputs = {}
        half = (len(self.DEMO_PARAMS) + 1) // 2
        for i, (name, label, lo, hi, step, decimals, default, suffix) in enumerate(self.DEMO_PARAMS):
            if decimals == 0:
                spin = QSpinBox()
                spin.setRange(int(lo), int(hi))
                spin.setSingleStep(int(step))
                spin.setValue(int(default))
            else:
                spin = QDoubleSpinBox()
                spin.setRange(lo, hi)
                spin.setSingleStep(step)
                spin.setDecimals(decimals)
                spin.setValue(default)
            spin.setSuffix(suffix)
            spin.valueChanged.connect(self._update_demo_estimate)
            row, col = i % half, 2 * (i // half)
            params_grid.addWidget(QLabel(label + ":"), row, col)
            params_grid.addWidget(spin, row, col + 1)
            self.demo_param_inputs[name] = spin
        btn_defaults = QPushButton("Defaults")
        btn_defaults.setToolTip("Reset the parameters to the 2 x 2 m defaults.")
        btn_defaults.clicked.connect(self._reset_demo_params)
        params_grid.addWidget(btn_defaults, half, 3)
        options.addWidget(params_box, 1)

        safety_box = QGroupBox("Safety")
        safety_layout = QVBoxLayout(safety_box)
        self.demo_safety_checks = {}
        for name, label, tip, checked in self.DEMO_SAFETY:
            box = QCheckBox(label)
            box.setToolTip(tip)
            box.setChecked(checked)
            safety_layout.addWidget(box)
            self.demo_safety_checks[name] = box
        safety_layout.addStretch()
        options.addWidget(safety_box)
        layout.addLayout(options)

        # ── Estimate + live status ──
        self.demo_estimate_label = QLabel("")
        self.demo_estimate_label.setWordWrap(True)
        layout.addWidget(self.demo_estimate_label)
        status_row = QHBoxLayout()
        status_row.addWidget(QLabel("Status:"))
        self.demo_status_label = QLabel("—")
        self.demo_status_label.setStyleSheet("font-weight: bold;")
        self.demo_status_label.setWordWrap(True)
        status_row.addWidget(self.demo_status_label, 1)
        layout.addLayout(status_row)

        # ── Output log ──
        log_header = QHBoxLayout()
        log_header.addWidget(QLabel("Demo Output"))
        log_header.addStretch()
        log_header.addWidget(QLabel("Filter:"))
        self.demo_filter_input = QLineEdit()
        self.demo_filter_input.setPlaceholderText("Filter output lines...")
        self.demo_filter_input.setMaximumWidth(200)
        log_header.addWidget(self.demo_filter_input)
        btn_clear = QPushButton("Clear")
        btn_clear.setMaximumWidth(80)
        log_header.addWidget(btn_clear)
        layout.addLayout(log_header)
        self.demo_status_text = QTextEdit()
        self.demo_status_text.setReadOnly(True)
        self.demo_status_text.setAcceptRichText(True)
        self.demo_status_text.setLineWrapMode(QTextEdit.WidgetWidth)
        self.demo_status_text.setStyleSheet(
            "background-color: #22272e; color: #adbac7; border: 1px solid #444c56; "
            "font-family: 'Courier New', monospace; white-space: pre-wrap;"
        )
        layout.addWidget(self.demo_status_text, 1)
        self.tab_filter_inputs[id(self.demo_status_text)] = self.demo_filter_input
        self.demo_filter_input.textChanged.connect(lambda: self._log_apply_filter(self.demo_status_text))
        btn_clear.clicked.connect(self._clear_demo_log)

        self._update_demo_estimate()
        return demo_tab

    def _demo_selected_behaviours(self):
        return [key for key, *_ in self.DEMO_BEHAVIOURS if self.demo_behaviour_checks[key].isChecked()]

    def _reset_demo_params(self):
        for name, _label, _lo, _hi, _step, decimals, default, _suffix in self.DEMO_PARAMS:
            spin = self.demo_param_inputs[name]
            spin.setValue(int(default) if decimals == 0 else default)

    def _refresh_demo_buttons(self):
        """Start/Abort and Check Only from the run state and the selection."""
        running = self.demo_process is not None
        selected = bool(self._demo_selected_behaviours())
        if running and not self.demo_preflight:
            self.btn_demo_start.setText("ABORT Demo")
            self.btn_demo_start.setStyleSheet(
                "background-color: #c0392b; color: white; font-weight: bold;")
            self.btn_demo_start.setEnabled(True)
        else:
            self.btn_demo_start.setText("Start Demo")
            self.btn_demo_start.setStyleSheet("")
            self.btn_demo_start.setEnabled(not running and selected)
        self.btn_demo_check.setEnabled(not running and selected)
        for widget in (list(self.demo_behaviour_checks.values()) + list(self.demo_param_inputs.values())
                       + list(self.demo_safety_checks.values()) + [self.demo_sim_combo]):
            widget.setEnabled(not running)

    def _update_demo_estimate(self, *_args):
        behaviours = self._demo_selected_behaviours()
        self._refresh_demo_buttons()
        if not behaviours:
            self.demo_estimate_label.setText(
                "<span style='color:#f47067;'>Select at least one behaviour.</span>")
            return
        try:
            from task_planner_fsm import omni_demo
            values = {name: spin.value() for name, spin in self.demo_param_inputs.items()}
            cfg = omni_demo.DemoConfig(behaviours=tuple(behaviours), **values)
            depth, width = omni_demo.required_area(cfg)
            minutes = omni_demo.plan_duration(omni_demo.build_plan(cfg)) / 60.0
        except Exception as e:  # task_planner_fsm not built/sourced: no estimate
            self.demo_estimate_label.setText(f"(No area estimate: {html.escape(str(e))})")
            return
        self.demo_estimate_label.setText(
            f"Needs a clear area of <b>{depth:.2f} m (forward) × {width:.2f} m (sideways)</b> "
            f"centred on the robot (path + 0.6 m robot radius + margin). "
            f"About {minutes:.1f} min of driving, plus the chassis turning at corners and parking.")

    def _start_demo(self, preflight_only=False):
        if self.demo_process is not None:
            return
        behaviours = self._demo_selected_behaviours()
        if not behaviours:
            self._log_append(self.demo_status_text,
                             "<span style='color:#f47067;'>⚠ Select at least one behaviour.</span>")
            return
        if (not preflight_only and self.fsm_node_process is not None
                and self._fsm_current_state not in self.FSM_TERMINAL_STATES):
            self._log_append(self.demo_status_text, (
                "<span style='color:#f47067;'>⚠ The FSM is running "
                f"({html.escape(str(self._fsm_current_state))}) and may drive the base: wait for "
                "Finished/Error (or stop it) before starting the demo.</span>"))
            return
        args = ['run', 'task_planner_fsm', 'omni_demo', '--ros-args',
                '-p', f"use_sim_time:={self.demo_sim_combo.currentText()}",
                '-p', f"behaviours:=[{','.join(behaviours)}]"]
        for name, _label, _lo, _hi, _step, decimals, _default, _suffix in self.DEMO_PARAMS:
            value = self.demo_param_inputs[name].value()
            args += ['-p', f"{name}:={int(value)}" if decimals == 0 else f"{name}:={float(value):.3f}"]
        for name, box in self.demo_safety_checks.items():
            args += ['-p', f"{name}:={'true' if box.isChecked() else 'false'}"]
        if preflight_only:
            args += ['-p', 'preflight_only:=true']

        self._log_append(self.demo_status_text,
                         f"<b style='color: #57ab5a;'>▶ ros2 {html.escape(' '.join(args))}</b>")
        process = QProcess(self)
        process.setProcessChannelMode(QProcess.MergedChannels)
        env = QProcessEnvironment.systemEnvironment()
        env.insert('PYTHONUNBUFFERED', '1')
        env.insert('RCUTILS_LOGGING_BUFFERED_STREAM', '0')
        process.setProcessEnvironment(env)
        process.readyReadStandardOutput.connect(lambda p=process: self._handle_demo_output(p))
        process.finished.connect(lambda code, _status, p=process: self._on_demo_finished(p, code))
        process.start('ros2', args)
        self.demo_process = process
        self.demo_preflight = preflight_only
        self.demo_status_label.setText("Starting…")
        self.demo_status_label.setStyleSheet("font-weight: bold;")
        self._refresh_demo_buttons()

    def _toggle_demo(self):
        if self.demo_process is None:
            self._start_demo()
        else:
            self._abort_demo()

    def _abort_demo(self):
        """Stop the robot now, then make sure the demo node goes away."""
        process = self.demo_process
        # The node stops the base and exits on /omni_demo/abort; the zero twists
        # also stop it should the node be wedged (twist_mux navigation channel).
        self.demo_abort_publisher.publish(Empty())
        for _ in range(3):
            self.demo_cmd_vel_publisher.publish(Twist())
        self._log_append(self.demo_status_text,
                         "<b style='color:#f47067;'>■ Abort sent: robot stopped where it is.</b>")
        if process is None:
            return
        # ros2 run does not forward signals to the node, so signal the whole tree.
        QTimer.singleShot(1500, lambda p=process: self._signal_demo_tree(p, signal.SIGINT))
        QTimer.singleShot(5000, lambda p=process: self._signal_demo_tree(p, signal.SIGKILL))

    def _signal_demo_tree(self, process, sig):
        if process is not self.demo_process or process.state() != QProcess.Running:
            return
        pid = process.processId()
        pids = []
        stack = [pid] if pid else []
        while stack:
            parent = stack.pop()
            try:
                out = subprocess.run(['pgrep', '-P', str(parent)], capture_output=True,
                                     text=True, timeout=1).stdout
            except Exception:
                out = ''
            children = [int(x) for x in out.split()]
            pids.extend(children)
            stack.extend(children)
        for target in pids + ([pid] if pid else []):
            try:
                os.kill(target, sig)
            except (ProcessLookupError, PermissionError):
                pass

    def _handle_demo_output(self, process):
        output = process.readAllStandardOutput().data().decode(errors='replace')
        for line in output.split('\n'):
            if line.strip():
                self._log_append(self.demo_status_text, self._ansi_to_html(line))

    def _on_demo_finished(self, process, exit_code):
        if process is not self.demo_process:
            return
        self.demo_process = None
        text, colour = {0: ("finished", "#57ab5a"), 2: ("aborted", "#e3b341")}.get(
            exit_code, ("failed or refused", "#f47067"))
        self._log_append(self.demo_status_text,
                         f"<span style='color: {colour};'>omni_demo {text} (exit code {exit_code})</span>")
        process.deleteLater()
        self._refresh_demo_buttons()

    def _on_demo_status(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(payload, dict):
            return
        phase = str(payload.get('phase') or '')
        parts = []
        if payload.get('behaviour'):
            parts.append(str(payload['behaviour']))
        if payload.get('steps'):
            parts.append(f"step {payload.get('step', 0)}/{payload['steps']}")
        parts.append(str(payload.get('message') or ''))
        colour = {'done': '#57ab5a', 'failed': '#f47067', 'aborted': '#e3b341'}.get(phase, '')
        self.demo_status_label.setText(" · ".join(p for p in parts if p))
        self.demo_status_label.setStyleSheet(
            f"font-weight: bold; color: {colour};" if colour else "font-weight: bold;")

    def _open_demo_rviz(self):
        try:
            config = os.path.join(get_package_share_directory('task_planner_fsm'), 'rviz', 'omni_demo.rviz')
        except Exception:
            config = ''
        if not config or not os.path.exists(config):
            self._log_append(self.demo_status_text,
                             "<span style='color:#f47067;'>⚠ omni_demo.rviz not installed: "
                             "colcon build --packages-select task_planner_fsm</span>")
            return
        args = ['-d', config, '--ros-args', '-p', f"use_sim_time:={self.demo_sim_combo.currentText()}"]
        if QProcess.startDetached('rviz2', args):
            self._log_append(self.demo_status_text, f"▶ rviz2 -d {html.escape(config)}")
        else:
            self._log_append(self.demo_status_text, "<span style='color:#f47067;'>⚠ Could not start rviz2</span>")

    def _clear_demo_log(self):
        widget = self.demo_status_text
        self.tab_log_entries[id(widget)] = []
        widget.clear()

    # States fsm_node accepts on /fsm/restart (its RESTART_TARGET_STATES).
    FSM_RESTART_TARGETS = [
        "ObjectID", "WallLinesComputation", "GeometryReconstruction",
        "ComputeWallPoints", "WallTargetSelection", "NavigateToTarget",
        "ArmUnfolding", "ScanWall", "SensorDataProcessing", "SendDataToPokeye",
        "ArmFolding", "ScanFloor", "ScanCeiling", "HomePosition",
    ]
    FSM_TERMINAL_STATES = ("Error", "Finished")
    # fsm_node's FSM_STATE_ORDER, for "the states after the current one".
    FSM_STATE_ORDER = ["Initialization", "CreateMap"] + FSM_RESTART_TARGETS
    # fsm_node refuses a skip out of these (SKIP_REFUSED_SOURCE_STATES).
    FSM_NO_SKIP_STATES = FSM_TERMINAL_STATES + ("Localize",)

    def _on_fsm_current_state(self, msg):
        state = msg.data
        if state != self._fsm_current_state:
            # Any change ends a pending restart or skip: it either moved the FSM
            # or the FSM was (re)started from scratch.
            self._fsm_restart_pending = False
            self._fsm_skip_pending = False
            self._fill_fsm_skip_targets(state)
        self._fsm_current_state = state
        self._update_fsm_restart_ui()

    def _fill_fsm_skip_targets(self, state):
        """Offer the skip targets after ``state``, the next state first."""
        targets = self.FSM_RESTART_TARGETS
        if state in self.FSM_STATE_ORDER:
            here = self.FSM_STATE_ORDER.index(state)
            targets = [t for t in targets if self.FSM_STATE_ORDER.index(t) > here]
        self.fsm_skip_combo.clear()
        self.fsm_skip_combo.addItems(targets)

    def _update_fsm_restart_ui(self):
        state = self._fsm_current_state
        running = self.fsm_node_process is not None
        self.fsm_current_state_label.setText(state if (running and state) else "\u2014")
        colour = {"Error": "#f47067", "Finished": "#57ab5a"}.get(state if running else None, "")
        self.fsm_current_state_label.setStyleSheet(
            f"font-weight: bold; color: {colour};" if colour else "font-weight: bold;")
        self.btn_fsm_restart.setEnabled(
            running and state in self.FSM_TERMINAL_STATES and not self._fsm_restart_pending)
        self.btn_fsm_skip.setEnabled(
            running and bool(state) and state not in self.FSM_NO_SKIP_STATES
            and self.fsm_skip_combo.count() > 0 and not self._fsm_skip_pending)
        # Every change of state or of the node's lifecycle passes through here.
        self._update_fsm_telemetry_ui()

    def _on_fsm_status(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(payload, dict):
            self._fsm_status = payload
            self._update_fsm_telemetry_ui()

    def _on_fsm_transition(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(payload, dict):
            self._fsm_transition = (
                str(payload.get('from') or '?'),
                str(payload.get('to') or '?'),
                str(payload.get('reason') or ''),
            )
            self._update_fsm_telemetry_ui()

    def _on_fsm_graph(self, msg):
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(payload, dict):
            self.fsm_graph_view.set_graph(payload)
            self._update_fsm_telemetry_ui()

    def _reset_fsm_telemetry(self):
        """Forget the last node's status and transition (the graph layout is
        kept: it is the same for every run)."""
        self._fsm_status = {}
        self._fsm_transition = None

    def _update_fsm_telemetry_ui(self):
        # Like the state label: only shown for the fsm_node this UI started.
        running = self.fsm_node_process is not None
        status = self._fsm_status if running else {}
        transition = self._fsm_transition if running else None
        dash = "\u2014"

        if transition:
            src, dst, reason = transition
            text = f"{src} \u2192 {dst}" + (f" [{reason}]" if reason else "")
        else:
            text = dash
        colour = {'error': '#f47067', 'warn': '#e3b341'}.get(status.get('level'), '')
        for transition_label, summary_label in self.fsm_transition_summary_labels:
            transition_label.setText(text)
            summary_label.setText(str(status.get('summary') or dash))
            summary_label.setStyleSheet(f"color: {colour};" if colour else "")

        self.fsm_phase_label.setText(str(status.get('phase') or dash))

        elapsed = status.get('elapsed_s')
        if isinstance(elapsed, (int, float)) and not isinstance(elapsed, bool):
            self.fsm_elapsed_label.setText(f"{elapsed:.1f} s")
        else:
            self.fsm_elapsed_label.setText(dash)

        progress = status.get('progress')
        if isinstance(progress, dict) and (
                progress.get('current') is not None or progress.get('total') is not None):
            current, total = progress.get('current'), progress.get('total')
            self.fsm_progress_label.setText(
                f"{'?' if current is None else current} / {'?' if total is None else total}")
        else:
            self.fsm_progress_label.setText(dash)

        self.fsm_graph_view.set_highlight(
            self._fsm_current_state if running else None,
            transition[0] if transition else None,
            transition[1] if transition else None,
        )

    def _restart_fsm(self):
        """Ask the running fsm_node for a new run at the chosen state."""
        target = self.fsm_restart_combo.currentText()
        if self.fsm_node_process is None or self._fsm_current_state not in self.FSM_TERMINAL_STATES:
            self._update_fsm_restart_ui()
            return
        self.fsm_restart_publisher.publish(String(data=json.dumps({"state": target})))
        self._fsm_append_log(
            f"<b style='color: #57ab5a;'>\u21bb Restart at {target} requested "
            f"(from {self._fsm_current_state})</b>",
            f"\u21bb Restart at {target} requested (from {self._fsm_current_state})",
        )
        # Held until /fsm/current_state changes. A refused restart leaves the
        # state as it was (the reason is in the FSM output), so re-arm after a
        # while in that case.
        self._fsm_restart_pending = True
        self._update_fsm_restart_ui()
        QTimer.singleShot(5000, self._clear_fsm_restart_pending)

    def _skip_fsm_state(self):
        """Ask the running fsm_node to leave its state and jump to the chosen one."""
        source, target = self._fsm_current_state, self.fsm_skip_combo.currentText()
        if (self.fsm_node_process is None or not source or not target
                or source in self.FSM_NO_SKIP_STATES):
            self._update_fsm_restart_ui()
            return
        reply = QMessageBox.question(
            self, 'Skip FSM state',
            f"Leave {source} now and go to {target}?\n\n"
            "The states in between will not run. Nav2 goals are cancelled, "
            "but an arm motion already in progress is NOT stopped.",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        # The FSM may have moved on while the dialog was open.
        if reply != QMessageBox.Yes or self._fsm_current_state != source:
            return
        self.fsm_skip_publisher.publish(String(data=json.dumps({"state": target})))
        self._fsm_append_log(
            f"<b style='color: #e3b341;'>\u21e5 Skip {source} \u2192 {target} requested</b>",
            f"\u21e5 Skip {source} \u2192 {target} requested",
        )
        # Held until /fsm/current_state changes, as for a restart. A refused
        # skip leaves the state as it was (reason in the FSM output).
        self._fsm_skip_pending = True
        self._update_fsm_restart_ui()
        QTimer.singleShot(5000, self._clear_fsm_skip_pending)

    def _clear_fsm_skip_pending(self):
        self._fsm_skip_pending = False
        self._update_fsm_restart_ui()

    def _clear_fsm_restart_pending(self):
        self._fsm_restart_pending = False
        self._update_fsm_restart_ui()

    def _on_fsm_state_changed(self, state):
        offline = (state == "SensorDataProcessing")
        for w in (self.fsm_session_label, self.fsm_session_combo, self.btn_fsm_session_refresh):
            w.setEnabled(offline)

    def _refresh_fsm_sessions(self):
        """Fill the session combo from task_planner_fsm's data/raw folders.

        Each item carries the fsm_node parameter that selects it: a
        hyperspectral session by its directory, a GPR-only session by its
        stamp (the folder name after ``session_``, which may be a hand-given
        name like ``wheel``). The listing comes from the package's own
        ``sensors.paths`` so the UI shows exactly what the FSM would find.
        """
        combo = self.fsm_session_combo
        current = combo.currentData()
        combo.blockSignals(True)
        combo.clear()
        combo.addItem("latest (auto)", None)
        try:
            from task_planner_fsm.sensors import paths as sensor_paths
            hsi = list(reversed(sensor_paths.raw_session_dirs()))
            gpr = sorted(sensor_paths.gpr_session_dirs(), reverse=True)
            for d in hsi:
                combo.addItem(f"hsi  {d.name}", ("hyperspectral_session_dir", str(d)))
            for d in gpr:
                combo.addItem(f"gpr  {d.name}", ("sensor_session_id", sensor_paths.session_stamp_of(d)))
            if not hsi and not gpr:
                combo.addItem("(no recorded session found)", None)
        except Exception as exc:  # noqa: BLE001 -- the UI must not die on a missing package
            combo.addItem(f"(cannot list sessions: {exc})", None)
        idx = combo.findData(current) if current is not None else 0
        combo.setCurrentIndex(idx if idx >= 0 else 0)
        combo.blockSignals(False)

    def _fsm_session_override(self, state):
        """``['--ros-args', '-p', 'key:=value']`` for the chosen session, or []."""
        if state != "SensorDataProcessing":
            return []
        data = self.fsm_session_combo.currentData()
        if not data:
            return []
        key, value = data
        return ['--ros-args', '-p', f'{key}:={value}']

    def _on_fsm_gpr_toggled(self, checked):
        # No GPR, no bridge: grey the bridge box out rather than untick it, so
        # the operator's choice comes back with the GPR.
        self.fsm_gpr_bridge_check.setEnabled(bool(checked))
        self.fsm_cross_pol_check.setEnabled(bool(checked))
        self._on_fsm_gpr_bridge_toggled(self.fsm_gpr_bridge_check.isChecked())

    def _on_fsm_gpr_bridge_toggled(self, checked):
        self.fsm_gpr_ip_input.setEnabled(bool(checked) and self.fsm_gpr_check.isChecked())

    def _fsm_gpr_override(self):
        """``['-p', ...]`` keeping the GPR out of the sweep when unticked."""
        if self.fsm_gpr_check.isChecked():
            return []
        return ['-p', 'gpr_enabled:=false']

    def _fsm_all_walls_override(self):
        """``['-p', ...]``: every detected wall at the typed heights, or the
        FSM's wall prompts. None when the heights are not numbers."""
        if not self.fsm_all_walls_check.isChecked():
            return ['-p', 'scan_all_walls:=false']
        try:
            lines = [float(t) for t in self.fsm_lines_z_input.text().replace(',', ' ').split()]
        except ValueError:
            return None
        if not lines:
            return None
        # str(float): "1.0", never "1" -- a ROS array must not mix ints and doubles.
        return ['-p', 'scan_all_walls:=true',
                '-p', f"scan_all_walls_lines_z:=[{','.join(str(z) for z in lines)}]"]

    def _fsm_cross_pol_override(self):
        """``['-p', 'scan_wall_cross_pol:=...']``: the rolled second sweep, only
        with the GPR in the sweep and the box ticked."""
        enabled = self.fsm_gpr_check.isChecked() and self.fsm_cross_pol_check.isChecked()
        return ['-p', f"scan_wall_cross_pol:={'true' if enabled else 'false'}"]

    def _fsm_gpr_bridge_enabled(self):
        return self.fsm_gpr_check.isChecked() and self.fsm_gpr_bridge_check.isChecked()

    def _fsm_gpr_bridge_launch_args(self):
        """Launch arguments that start the bridge from task_planner.launch.py."""
        if not self._fsm_gpr_bridge_enabled():
            return []
        ip = self.fsm_gpr_ip_input.text().strip()
        return ['gpr_trigger_bridge:=true', f'gpr_receiver_ip:={ip}']

    def _fsm_split_override(self):
        """``['-p', ...]`` sending the perception half of the stacks to PC2."""
        if not self.fsm_pc2_check.isChecked():
            return []
        args = ['-p', f'perception_launcher:={PC2_LAUNCHER}']
        if self.fsm_no_cameras_check.isChecked():
            args += ['-p', 'stack_launch_args:=cameras:=false']
        return args

    def _fsm_hyperspectral_override(self):
        """``['-p', ...]`` making ScanWall sample the camera during the sweeps."""
        if not self.fsm_hyperspectral_check.isChecked():
            return []
        spacing = self.fsm_hyperspectral_spacing_input.value()
        return ['-p', 'hyperspectral_enabled:=true',
                '-p', f'hyperspectral_sample_spacing_m:={spacing:g}']

    def _fsm_gpr_bridge_override(self):
        """``['-p', ...]``: with the bridge, make fsm_node refuse a sweep on a
        dead link; without it the probe runs on its own wheel, so no triggers
        (plate travel and unseated stretches are still recorded)."""
        if not self._fsm_gpr_bridge_enabled():
            return ['-p', 'gpr_trigger_publish:=false']
        return ['-p', 'gpr_trigger_bridge_required:=true']

    def _toggle_fsm(self):
        """Start or stop the FSM launch + node pair."""
        if self.fsm_launch_process is not None or self.fsm_node_process is not None:
            self._show_stopping(self.btn_fsm_start)
            self._stop_fsm()
        else:
            self._start_fsm()

    def _start_fsm(self):
        sim = self.fsm_sim_combo.currentText()
        planner = self.fsm_planner_combo.currentText()
        state = self.fsm_state_combo.currentText()
        wbc = self.fsm_wbc_combo.currentText()
        wbc_press = 'true' if self.fsm_wbc_press_check.isChecked() else 'false'

        # The bridge exits at once without a receiver_ip; better to say so
        # here than to have the sweep fail later on "no bridge status".
        if self._fsm_gpr_bridge_enabled() and not self.fsm_gpr_ip_input.text().strip():
            self._fsm_append_log(
                "<span style='color: #f47067;'>GPR trigger bridge is ticked but the "
                "ESP32 IP is empty; fill it in or untick the box.</span>",
                "GPR trigger bridge is ticked but the ESP32 IP is empty; fill it in or untick the box.",
            )
            return

        all_walls = self._fsm_all_walls_override()
        if all_walls is None:
            self._fsm_append_log(
                "<span style='color: #f47067;'>Line heights must be numbers in metres, "
                "e.g. 1.5 or 1.5 2.2.</span>",
                "Line heights must be numbers in metres, e.g. 1.5 or 1.5 2.2.",
            )
            return

        # Not a refusal: the camera may be running from a terminal.
        if self.fsm_hyperspectral_check.isChecked() and 'hyperspectral_camera' not in self.process_map:
            self._fsm_append_log(
                "<span style='color: #e0b44c;'>Hyperspectral camera is ticked but "
                "hyperspectral_node is not running from the Sensors tab; start and "
                "calibrate it there before the first sweep.</span>",
                "Hyperspectral camera is ticked but hyperspectral_node is not running from the "
                "Sensors tab; start and calibrate it there before the first sweep.",
            )

        # A new run starts with an empty Problems panel.
        self._fsm_clear_problems()

        # Stop FSM must then wait for the FSM's teardown on PC2 (see _stop_fsm).
        self._fsm_split = self.fsm_pc2_check.isChecked()
        self._fsm_sim = sim == 'true'   # its rtabmap save stays within this robot
        self.btn_fsm_start.setText("Stop FSM")
        self.btn_fsm_start.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
        self._fsm_set_input_enabled(True)

        # ── Step 1: launch file ──
        launch_args = ['launch', 'task_planner_fsm', 'task_planner.launch.py'] \
            + self._fsm_gpr_bridge_launch_args()
        self._fsm_append_log(
            f"<b style='color: #57ab5a;'>▶ ros2 {' '.join(launch_args)}</b>",
            f"▶ ros2 {' '.join(launch_args)}",
        )
        proc_launch = QProcess(self)
        proc_launch.setProcessChannelMode(QProcess.MergedChannels)
        proc_launch.readyReadStandardOutput.connect(
            lambda p=proc_launch: self._handle_fsm_output(p)
        )
        proc_launch.finished.connect(
            lambda code, status, p=proc_launch: self._on_fsm_launch_finished(p, code)
        )
        proc_launch.start('ros2', launch_args)
        self.fsm_launch_process = proc_launch

        # ── Step 2: fsm_node (delayed so launch has time to spin up) ──
        node_args = [
            'run', 'task_planner_fsm', 'fsm_node',
            '--sim', sim,
            '--planner-backend', planner,
            '--initial-state', state,

            # sweep_use_wbc is not an fsm_node CLI flag: the node bridges every
            # ROS parameter into its ctx, which is how the per-state knobs are
            # configured. Hence --ros-args rather than another '--' option, and
            # it must stay last so nothing follows it into ROS's arg parser.
            '--ros-args', '-p', f'sweep_use_wbc:={wbc}',
            '-p', f'wbc_press:={wbc_press}',
            *self._fsm_split_override(),
            *self._fsm_gpr_override(),
            *self._fsm_gpr_bridge_override(),
            *self._fsm_cross_pol_override(),
            *self._fsm_hyperspectral_override(),
            *all_walls,
        ] + self._fsm_session_override(state)
        QTimer.singleShot(3000, lambda: self._start_fsm_node(node_args))

    def _start_fsm_node(self, node_args):
        """Start the fsm_node process (called after launch delay)."""
        if self.fsm_launch_process is None:
            # Launch was already stopped before the timer fired
            return
        self._fsm_append_log(
            f"<b style='color: #57ab5a;'>▶ ros2 {' '.join(node_args)}</b>",
            f"▶ ros2 {' '.join(node_args)}",
        )
        proc_node = QProcess(self)
        proc_node.setProcessChannelMode(QProcess.MergedChannels)
        proc_node.readyReadStandardOutput.connect(
            lambda p=proc_node: self._handle_fsm_output(p)
        )
        proc_node.finished.connect(
            lambda code, status, p=proc_node: self._on_fsm_node_finished(p, code)
        )
        proc_node.start('ros2', node_args)
        self.fsm_node_process = proc_node

    def _rtabmap_slam_pids(self):
        """PIDs of the running rtabmap SLAM node(s).

        Matches on ``rtabmap_slam`` in the command line -- the SLAM node executes
        from ``.../rtabmap_slam/lib/rtabmap_slam/rtabmap`` -- the same pattern the
        FSM's ``graceful_rtabmap_save`` uses. The odometry/sync/viz helpers live in
        ``rtabmap_odom``/``rtabmap_sync``/``rtabmap_viz`` and are intentionally not
        matched.
        """
        if getattr(self, '_fsm_sim', False):
            # Not Pokeye's rtabmap (multi-robot simulation): it would stop localizing.
            return set(self._this_robot_pids('rtabmap_slam'))
        try:
            r = subprocess.run(['pgrep', '-f', 'rtabmap_slam'],
                               capture_output=True, text=True, timeout=2)
            return {int(x) for x in r.stdout.split()}
        except Exception:
            return set()

    @staticmethod
    def _pid_alive(pid):
        """True while `pid` exists and has not become a zombie."""
        try:
            with open(f'/proc/{pid}/stat', 'rb') as f:
                # The comm field is parenthesised and may contain spaces, so split
                # after the last ')': the next field is the process state.
                fields = f.read().decode(errors='replace').rsplit(')', 1)[-1].split()
        except Exception:
            return False
        return bool(fields) and fields[0] != 'Z'

    @staticmethod
    def _control_node_pids(pids):
        """Subset of `pids` that are ros2_control_node processes.

        The column hardware interface retracts the column from its
        ``on_deactivate`` callback, which only runs when ros2_control_node shuts
        down gracefully -- so its pid is what tells us whether the retraction has
        finished.
        """
        matches = set()
        for pid in pids:
            try:
                with open(f'/proc/{pid}/cmdline', 'rb') as f:
                    cmdline = f.read().decode(errors='replace')
            except Exception:
                continue
            if 'ros2_control_node' in cmdline:
                matches.add(pid)
        return matches

    def _wait_for_column_retraction(self, control_pids, timeout=30.0):
        """Wait (UI-responsive) for the ros2_control node(s) to exit.

        ``ColumnHardwareInterface::on_deactivate`` drives the column back to 0 and
        keeps pumping the Modbus heartbeat -- the drive stops the instant the
        heartbeat does -- for as long as the retraction takes (up to ~15 s). That
        runs inside ros2_control_node's own shutdown, so SIGKILLing the process
        tree before it has exited leaves the column stuck wherever it was. Waiting
        for the process to disappear is our proof the retraction finished.
        """
        if not control_pids:
            return
        self._fsm_append_log(
            "<span style='color: #58a6ff;'>⬇ Retracting column (waiting for ros2_control to shut down)...</span>",
            "⬇ Retracting column (waiting for ros2_control to shut down)...",
        )
        deadline = time.time() + timeout
        while time.time() < deadline:
            if not any(self._pid_alive(pid) for pid in control_pids):
                self._fsm_append_log(
                    "<span style='color: #57ab5a;'>✓ ros2_control shut down cleanly (column retracted).</span>",
                    "✓ ros2_control shut down cleanly (column retracted).",
                )
                return
            QApplication.processEvents()
            try:
                if rclpy.ok():
                    rclpy.spin_once(self.node, timeout_sec=0)
            except Exception:
                pass
            time.sleep(0.1)

        self._fsm_append_log(
            f"<span style='color: #e3b341;'>⚠ ros2_control still running after {timeout:.0f}s; "
            f"proceeding with shutdown (the column may stay extended).</span>",
            f"⚠ ros2_control still running after {timeout:.0f}s; proceeding with shutdown.",
        )

    def _wait_for_rtabmap_db_save(self, timeout=180.0):
        """SIGINT the rtabmap SLAM node and wait (UI-responsive) for it to exit.

        rtabmap only writes its visual-word dictionary + optimized graph to
        rtabmap.db on a clean SIGINT shutdown; SIGKILLing it mid-save leaves a
        database with 0 words (``VWDictionary ... dict size=0`` on reload). On a
        large (>1 GB) map that flush can take well over a minute -- far longer than
        the 3 s grace in ``_stop_fsm`` -- so we block here until the SLAM process
        actually disappears (our proof the save finished) before the caller hard-
        kills the rest of the tree. Pumps the Qt event loop so the UI stays alive.

        Returns the SLAM pids seen at entry, so the caller can exclude them from
        its SIGKILL sweep and never tear the node down before the save completes.
        """
        initial = self._rtabmap_slam_pids()
        if not initial:
            return set()

        # Belt-and-suspenders: make sure a SIGINT reaches the SLAM node even if the
        # FSM's own signal handler missed it (e.g. it was mid-transition).
        for pid in initial:
            try:
                os.kill(pid, signal.SIGINT)
            except Exception:
                pass

        self._fsm_append_log(
            "<span style='color: #58a6ff;'>💾 Saving mapping database (waiting for rtabmap to flush)...</span>",
            "💾 Saving mapping database (waiting for rtabmap to flush)...",
        )
        deadline = time.time() + timeout
        while time.time() < deadline:
            if not self._rtabmap_slam_pids():
                self._fsm_append_log(
                    "<span style='color: #57ab5a;'>✓ rtabmap database saved.</span>",
                    "✓ rtabmap database saved.",
                )
                return initial
            QApplication.processEvents()
            try:
                if rclpy.ok():
                    rclpy.spin_once(self.node, timeout_sec=0)
            except Exception:
                pass
            time.sleep(0.1)

        self._fsm_append_log(
            f"<span style='color: #e3b341;'>⚠ rtabmap still saving after {timeout:.0f}s; "
            f"proceeding with shutdown (database may be incomplete).</span>",
            f"⚠ rtabmap still saving after {timeout:.0f}s; proceeding with shutdown.",
        )
        return initial

    def _stop_fsm(self):
        """Stop both FSM processes and their entire spawned process trees."""
        # Everything printed from here on is the teardown: the Problems panel
        # files it under "During shutdown", away from the run's own errors.
        self.fsm_error_watcher.begin_shutdown()
        self._fsm_schedule_problems_refresh()

        # ── Phase 1: collect all descendant PIDs BEFORE sending any signals.
        # Once a parent is killed its children are reparented to init (PID 1),
        # so pgrep -P <dead_parent> returns nothing. We must snapshot the tree now.
        def _collect_descendants(parent_pid):
            pids = []
            if not parent_pid:
                return pids
            try:
                r = subprocess.run(
                    ['pgrep', '-P', str(parent_pid)],
                    capture_output=True, text=True, timeout=1,
                )
                for s in r.stdout.strip().split('\n'):
                    if s.strip():
                        child = int(s)
                        pids.extend(_collect_descendants(child))
                        pids.append(child)
            except Exception:
                pass
            return pids

        procs = [p for p in (self.fsm_node_process, self.fsm_launch_process) if p is not None]
        proc_pids = []
        all_descendants = []
        for proc in procs:
            try:
                proc.finished.disconnect()
            except Exception:
                pass
            pid = proc.processId()
            proc_pids.append(pid)
            if pid:
                all_descendants.extend(_collect_descendants(pid))

        # ── Phase 2: graceful SIGINT so the FSM runs its own clean teardown (which
        # SIGINTs rtabmap to save the map database) and every node it launched gets
        # to shut down properly.
        #
        # The whole tree must be signalled, not just the parents: the FSM node
        # process is started as `ros2 run task_planner_fsm fsm_node`, and `ros2 run`
        # does NOT forward signals to the executable it spawned -- it assumes the
        # signal was delivered to the whole process group, which is only true for a
        # Ctrl+C in a terminal (see ros2run/api/__init__.py). Signalling only the
        # wrapper therefore left the real fsm_node untouched, so its stop_all()
        # teardown never ran and the move_robot launch it started (ros2_control, and
        # with it the column) was hard-killed in Phase 3 instead of shutting down --
        # which is why the column stayed extended after "Stop FSM" while "Stop Full
        # Robot" retracted it. Signalling the descendants as well also reaches
        # ros2_control_node directly, so the column starts retracting immediately
        # even if the FSM's own handler is busy (same belt-and-suspenders reasoning
        # as the rtabmap SIGINT below).
        control_pids = self._control_node_pids(all_descendants)
        for pid in proc_pids + all_descendants:
            if pid:
                try:
                    os.kill(pid, signal.SIGINT)
                except Exception:
                    pass

        # ── Phase 2b: let rtabmap finish writing rtabmap.db BEFORE the Phase 3
        # SIGKILL below. Without this the SLAM node is hard-killed mid-save on a
        # large map, leaving a 0-word database ("VWDictionary dict size=0"). The
        # returned pids are excluded from the SIGKILL sweep so we never tear the
        # SLAM node down before its save completes.
        rtabmap_pids = self._wait_for_rtabmap_db_save()

        # ── Phase 2c: let the column finish retracting before the SIGKILL sweep.
        # ros2_control_node retracts the column inside its shutdown (see
        # _wait_for_column_retraction); killing it first freezes the column
        # mid-travel and leaves it extended.
        self._wait_for_column_retraction(control_pids)

        if getattr(self, '_fsm_split', False):
            # With the perception half on PC2 the FSM's own teardown saves
            # rtabmap there and stops its launches through the launcher, which
            # takes longer than the 3 s below: killing the FSM sooner left PC2's
            # half running. Wait for it, then make sure from here as well.
            self.btn_fsm_start.setEnabled(False)
            try:
                self._wait_for_fsm_split_teardown()
                self._pc2_stop_fsm_launches()
            finally:
                self.btn_fsm_start.setEnabled(True)

        for proc in procs:
            proc.waitForFinished(3000)

        # ── Phase 3: SIGKILL every collected descendant, except the rtabmap SLAM
        # node (it has already exited after saving; never hard-killed here).
        for dpid in all_descendants:
            if dpid in rtabmap_pids:
                continue
            try:
                os.kill(dpid, signal.SIGKILL)
            except Exception:
                pass

        # ── Phase 4: force-kill the parent QProcesses if still alive.
        for proc in procs:
            if proc.state() == QProcess.Running:
                proc.terminate()
                proc.waitForFinished(1000)
            if proc.state() == QProcess.Running:
                proc.kill()
                proc.waitForFinished(1000)
            proc.deleteLater()

        # ── Phase 5: wipe out Gazebo and any remaining stragglers.
        self._kill_gazebo_processes()

        self.fsm_node_process = None
        self.fsm_launch_process = None
        self.btn_fsm_start.setText("Start FSM")
        self.btn_fsm_start.setStyleSheet("")
        self._fsm_set_input_enabled(False)
        self._fsm_append_log(
            "<span style='color: #e3b341;'>⏹ FSM stopped</span>",
            "⏹ FSM stopped",
        )

    def _wait_for_fsm_split_teardown(self):
        """Wait for fsm_node to exit after its SIGINT, keeping the UI responsive."""
        node_proc = self.fsm_node_process
        if node_proc is None or node_proc.state() != QProcess.Running:
            return
        self._fsm_append_log(
            "<span style='color:#986ee2;'>⏳ Waiting for the FSM to save rtabmap and stop its "
            "half on PC2...</span>",
            "⏳ Waiting for the FSM to save rtabmap and stop its half on PC2...")
        deadline = time.time() + FSM_SPLIT_STOP_TIMEOUT_S
        while node_proc.state() == QProcess.Running and time.time() < deadline:
            QApplication.processEvents()
            node_proc.waitForFinished(100)
        if node_proc.state() == QProcess.Running:
            msg = (f"⚠ The FSM did not finish its PC2 teardown within "
                   f"{FSM_SPLIT_STOP_TIMEOUT_S:.0f} s; stopping PC2's half from here.")
            self._fsm_append_log(f"<span style='color:#e3b341;'>{msg}</span>", msg)

    def _pc2_stop_fsm_launches(self):
        """Save rtabmap on PC2 and stop the FSM's launches there, if any is still
        running (the FSM was killed, or its teardown failed). Nothing to do
        when the FSM already did it."""
        if not self._pc2_launcher_up():
            return
        from navi_wall.srv import LaunchStatus, SaveRtabmap, StopLaunch
        left = []
        for key in FSM_PC2_KEYS:
            res = self._pc2_call('status', LaunchStatus, LaunchStatus.Request(key=key), 10.0)
            if res is not None and res.known and res.running:
                left.append(key)
        if not left:
            return
        msg = f"PC2 still runs the FSM's {', '.join(left)}; saving rtabmap and stopping them."
        self._fsm_append_log(f"<span style='color:#e3b341;'>⚠ {msg}</span>", f"⚠ {msg}")
        res = self._pc2_call('save_rtabmap', SaveRtabmap, SaveRtabmap.Request(timeout=180.0), 200.0)
        saved = "rtabmap saved" if res is not None and res.success else (
            res.message if res is not None else "no answer from the launcher")
        self._fsm_append_log(f"<span style='color:#986ee2;'>[PC2]</span> {html.escape(saved)}",
                             f"[PC2] {saved}")
        for key in left:
            res = self._pc2_call('stop', StopLaunch, StopLaunch.Request(key=key, timeout=25.0), 90.0)
            done = res.message if res is not None else f"'{key}': no answer from the launcher"
            self._fsm_append_log(f"<span style='color:#986ee2;'>[PC2]</span> {html.escape(done)}",
                                 f"[PC2] {done}")

    def _handle_fsm_output(self, process):
        """Stream output from a FSM process into the status pane."""
        output = process.readAllStandardOutput().data().decode(errors='replace')
        if not output:
            return
        for line in output.split('\n'):
            if line.strip():
                self._fsm_append_log(self._ansi_to_html(line), line)

    def _on_fsm_launch_finished(self, process, exit_code):
        if process is not self.fsm_launch_process:
            return
        self.fsm_launch_process = None
        color = '#57ab5a' if exit_code == 0 else '#f47067'
        msg = f"Launch exited (code {exit_code})"
        self._fsm_append_log(f"<span style='color: {color};'>{msg}</span>", msg)
        process.deleteLater()
        if self.fsm_node_process is None:
            self.btn_fsm_start.setText("Start FSM")
            self.btn_fsm_start.setStyleSheet("")
            self._fsm_set_input_enabled(False)

    def _on_fsm_node_finished(self, process, exit_code):
        if process is not self.fsm_node_process:
            return
        self.fsm_node_process = None
        color = '#57ab5a' if exit_code == 0 else '#f47067'
        msg = f"fsm_node exited (code {exit_code})"
        self._fsm_append_log(f"<span style='color: {color};'>{msg}</span>", msg)
        process.deleteLater()
        self._fsm_current_state = None
        self._reset_fsm_telemetry()
        self._update_fsm_restart_ui()
        if self.fsm_launch_process is None:
            self.btn_fsm_start.setText("Start FSM")
            self.btn_fsm_start.setStyleSheet("")
            self._fsm_set_input_enabled(False)

    def _fsm_set_input_enabled(self, enabled: bool):
        self.fsm_stdin_input.setEnabled(enabled)
        self.btn_fsm_send_input.setEnabled(enabled)
        if not enabled:
            self.fsm_stdin_input.clear()
            # The node is gone: forget its last state (latched, so a new node
            # republishes its own) and disarm the restart.
            self._fsm_current_state = None
            self._fsm_restart_pending = False
            self._reset_fsm_telemetry()
        self._update_fsm_restart_ui()

    def _send_fsm_input(self):
        text = self.fsm_stdin_input.text()
        if not text:
            return
        # Prefer the node process; fall back to the launch process
        target = self.fsm_node_process or self.fsm_launch_process
        if target is None or target.state() != QProcess.Running:
            self._fsm_append_log(
                "<span style='color: #f47067;'>⚠ No running FSM process to send input to</span>",
                "⚠ No running FSM process to send input to",
            )
            return
        target.write((text + '\n').encode())
        self._fsm_append_log(
            f"<span style='color: #76e3ea;'>▷ {html.escape(text)}</span>",
            f"▷ {text}",
        )
        self.fsm_stdin_input.clear()

    def _fsm_append_log(self, html_content, plain_text, add_newline=True):
        """Store entry in the log buffer and display it if it passes the current filter."""
        entry = (html_content, plain_text, add_newline)
        self.fsm_log_entries.append(entry)
        term = self.fsm_filter_input.text().strip().lower()
        if not term or term in plain_text.lower():
            self._append_to_text_widget(self.fsm_status_text, html_content, add_newline)
        # The tuple itself is the reference the Problems panel jumps back to.
        try:
            if self.fsm_error_watcher.feed(
                    plain_text, state=self._fsm_current_state or "", ref=entry) is not None:
                self._fsm_schedule_problems_refresh()
        except Exception as exc:  # never let the watcher break the log
            print(f"[UI] FSM error watcher: {exc}", file=sys.stderr)

    def _fsm_apply_filter(self):
        """Rebuild the status pane showing only lines that match the filter text."""
        term = self.fsm_filter_input.text().strip().lower()
        scrollbar = self.fsm_status_text.verticalScrollBar()
        was_at_bottom = scrollbar.value() >= scrollbar.maximum() - 10
        self.fsm_status_text.setExtraSelections([])
        self.fsm_status_text.clear()
        for h, plain, nl in self.fsm_log_entries:
            if not term or term in plain.lower():
                self._append_to_text_widget(self.fsm_status_text, h, nl)
        if was_at_bottom:
            scrollbar.setValue(scrollbar.maximum())

    def clear_fsm_status(self):
        self.fsm_log_backup = list(self.fsm_log_entries)
        self.fsm_log_entries.clear()
        self.fsm_status_text.setExtraSelections([])
        self.fsm_status_text.clear()
        self.btn_restore_fsm_status.setVisible(True)

    def restore_fsm_status(self):
        if self.fsm_log_backup:
            self.fsm_log_entries = self.fsm_log_backup + self.fsm_log_entries
            self.fsm_log_backup = []
            self._fsm_apply_filter()
            self.btn_restore_fsm_status.setVisible(False)

    # ── Problems panel ───────────────────────────────────────────────────

    def _on_fsm_event(self, msg):
        """/fsm/event: a retry or error event becomes a failure card."""
        # Like the status fields: only for the fsm_node this UI started.
        if self.fsm_node_process is None:
            return
        try:
            card = fsm_problems.parse_failure_event(json.loads(msg.data))
        except ValueError:
            return
        if card is None:
            return
        self.fsm_failure_cards.append(card)
        # The newest card opens with its details; older ones keep their state.
        self._fsm_expanded_cards.add(len(self.fsm_failure_cards) - 1)
        if len(self.fsm_failure_cards) == 1:
            # First card: grow the panel to ~45% of the tab (never shrink what
            # the user set), then give the card most of it over the error list.
            outer = self.fsm_problems_vsplit.sizes()
            total = sum(outer)
            if total > 0 and outer[0] < total * 0.45:
                top = int(total * 0.45)
                self.fsm_problems_vsplit.setSizes([top, total - top])
            inner = max(sum(self.fsm_problems_split.sizes()), 200)
            self.fsm_problems_split.setSizes([inner * 3 // 5, inner - inner * 3 // 5])
        # Newest on top, and shown: it says which state failed and why.
        self._fsm_render_failure_cards(keep_scroll=False)
        self._fsm_refresh_problems()

    def _fsm_render_failure_cards(self, keep_scroll=True):
        view = self.fsm_failures_view
        cards = self.fsm_failure_cards
        view.setVisible(bool(cards))
        if not cards:
            view.clear()
            return
        scroll = view.verticalScrollBar().value()
        # Newest first, so the failure that stopped the run is on top.
        view.setHtml("".join(
            fsm_problems.card_html(card, i, i in self._fsm_expanded_cards)
            for i, card in reversed(list(enumerate(cards)))))
        view.verticalScrollBar().setValue(scroll if keep_scroll else 0)

    def _on_fsm_failure_link(self, url):
        kind, _, value = url.toString().partition(':')
        if kind == 'toggle' and value.isdigit():
            index = int(value)
            if index in self._fsm_expanded_cards:
                self._fsm_expanded_cards.discard(index)
            else:
                self._fsm_expanded_cards.add(index)
            self._fsm_render_failure_cards()

    def _fsm_schedule_problems_refresh(self):
        """Coalesce bursts of errors (a spamming node) into one repaint."""
        if not self._fsm_problems_dirty:
            self._fsm_problems_dirty = True
            QTimer.singleShot(300, self._fsm_refresh_problems)

    def _fsm_refresh_problems(self, *_):
        self._fsm_problems_dirty = False
        show_warnings = self.fsm_show_warnings_check.isChecked()
        tree = self.fsm_problems_tree
        entries = self.fsm_error_watcher.entries

        # Entries the watcher dropped (full, or cleared).
        for key in [k for k in self._fsm_problem_items if k not in entries]:
            item = self._fsm_problem_items.pop(key)
            parent = item.parent()
            if parent is not None:
                parent.removeChild(item)
            else:
                tree.takeTopLevelItem(tree.indexOfTopLevelItem(item))

        tree.setSortingEnabled(False)
        shutdown_group = self._fsm_shutdown_group_item(tree)
        for key, entry in entries.items():
            item = self._fsm_problem_items.get(key)
            if item is None:
                item = _SortableTreeItem()
                colour = QColor(fsm_problems.RED if entry.severity == fsm_problems.ERROR
                                else fsm_problems.AMBER)
                item.setForeground(4, QBrush(colour))
                item.setTextAlignment(1, Qt.AlignRight | Qt.AlignVCenter)
                if entry.shutdown:
                    shutdown_group.addChild(item)
                else:
                    tree.addTopLevelItem(item)
                self._fsm_problem_items[key] = item
            item.setText(0, fsm_problems.clock(entry.last_stamp))
            item.setData(0, Qt.UserRole, entry.last_stamp)
            item.setText(1, str(entry.count))
            item.setData(1, Qt.UserRole, entry.count)
            item.setText(2, entry.state or "—")
            item.setText(3, entry.source or "—")
            item.setText(4, entry.message)
            level = "Error" if entry.severity == fsm_problems.ERROR else "Warning"
            seen = (f"seen once at {fsm_problems.clock(entry.first_stamp)}" if entry.count == 1 else
                    f"seen {entry.count} times, {fsm_problems.clock(entry.first_stamp)}"
                    f"–{fsm_problems.clock(entry.last_stamp)}")
            item.setToolTip(4, f"{level}, {seen}, first in state {entry.state or '—'}\n\n"
                               f"{entry.message}\n\nDouble-click to show it in the FSM output.")
            item.setHidden(entry.severity == fsm_problems.WARN and not show_warnings)

        counts = self.fsm_error_watcher.counts()
        if shutdown_group is not None:
            n_err = counts["shutdown_" + fsm_problems.ERROR]
            n_warn = counts["shutdown_" + fsm_problems.WARN]
            shown = n_err + (n_warn if show_warnings else 0)
            since = self.fsm_error_watcher.shutdown_since
            shutdown_group.setText(0, fsm_problems.clock(since))
            shutdown_group.setData(0, Qt.UserRole, since)
            shutdown_group.setText(1, str(shown))
            shutdown_group.setData(1, Qt.UserRole, shown)
            shutdown_group.setText(4, (
                f"During shutdown, after Stop FSM: {n_err} error{'s' if n_err != 1 else ''}"
                + (f", {n_warn} warning{'s' if n_warn != 1 else ''}" if show_warnings else "")
                + " (mostly the teardown itself; expand to see)"))
        tree.setSortingEnabled(True)

        failures = len(self.fsm_failure_cards)
        parts = []
        if failures:
            parts.append(f"<b style='color:{fsm_problems.RED};'>"
                         f"{failures} state failure{'s' if failures != 1 else ''}</b>")
        n_err, n_warn = counts[fsm_problems.ERROR], counts[fsm_problems.WARN]
        parts.append(f"<span style='color:{fsm_problems.RED if n_err else ''};'>"
                     f"{n_err} error{'s' if n_err != 1 else ''}</span>")
        parts.append(f"{n_warn} warning{'s' if n_warn != 1 else ''}"
                     + ("" if show_warnings or not n_warn else " (hidden)"))
        n_down = counts["shutdown_" + fsm_problems.ERROR] + (
            counts["shutdown_" + fsm_problems.WARN] if show_warnings else 0)
        if self.fsm_error_watcher.shutdown_since is not None:
            parts.append(f"<span style='color:{fsm_problems.MUTED};'>"
                         f"{n_down} during shutdown</span>")
        if not failures and not n_err:
            parts.insert(0, "No failures or errors so far.")
        self.fsm_problems_summary_label.setText(" · ".join(parts))

    def _fsm_shutdown_group_item(self, tree):
        """The collapsed "During shutdown" row, made once Stop FSM was pressed
        (None before); dropped again when the panel is cleared."""
        group = getattr(self, '_fsm_shutdown_group', None)
        if self.fsm_error_watcher.shutdown_since is None:
            if group is not None:
                tree.takeTopLevelItem(tree.indexOfTopLevelItem(group))
                self._fsm_shutdown_group = None
            return None
        if group is None:
            group = _SortableTreeItem()
            for column in range(5):
                group.setForeground(column, QBrush(QColor(fsm_problems.MUTED)))
            group.setTextAlignment(1, Qt.AlignRight | Qt.AlignVCenter)
            group.setText(2, "—")
            group.setText(3, "—")
            group.setToolTip(4, "Lines printed after Stop FSM was pressed: the processes\n"
                                "shutting down. Kept apart so they don't read as run errors.")
            tree.addTopLevelItem(group)
            group.setExpanded(False)
            self._fsm_shutdown_group = group
        return group

    def _on_fsm_problem_activated(self, item, _column=0):
        key = next((k for k, v in self._fsm_problem_items.items() if v is item), None)
        entry = self.fsm_error_watcher.entries.get(key)
        if entry is not None:
            self._fsm_show_in_log(entry.ref, entry.message)

    def _fsm_show_in_log(self, ref, message=""):
        """Scroll the FSM output to the log entry ``ref`` and highlight it."""
        index = next((i for i, e in enumerate(self.fsm_log_entries) if e is ref), None)
        if index is None:
            QMessageBox.information(
                self, "FSM output",
                "That line is no longer in the FSM output (it was cleared).\n"
                "Use Restore above the output to bring it back.")
            return
        if self.fsm_filter_input.text():
            self.fsm_filter_input.clear()  # rebuilds the output unfiltered
        text_edit = self.fsm_status_text
        document = text_edit.document()
        # One block per entry that ends a line; check the text in case an
        # entry spanned several lines, and look nearby if so.
        guess = sum(1 for e in self.fsm_log_entries[:index] if e[2])
        needle = fsm_problems.strip_ansi(ref[1]).strip()[:60]
        block = document.findBlockByNumber(min(guess, document.blockCount() - 1))
        if needle and needle not in block.text():
            for offset in range(1, 200):
                candidates = (document.findBlockByNumber(guess + offset),
                              document.findBlockByNumber(guess - offset))
                found = next((b for b in candidates if b.isValid() and needle in b.text()), None)
                if found is not None:
                    block = found
                    break
        cursor = QTextCursor(block)
        selection = QTextEdit.ExtraSelection()
        selection.cursor = cursor
        selection.format.setBackground(QColor(227, 179, 65, 90))
        selection.format.setProperty(QTextFormat.FullWidthSelection, True)
        text_edit.setExtraSelections([selection])
        text_edit.setTextCursor(cursor)
        scrollbar = text_edit.verticalScrollBar()
        scrollbar.setValue(scrollbar.value() + text_edit.cursorRect(cursor).top()
                           - text_edit.viewport().height() // 3)

    def _fsm_clear_problems(self):
        self.fsm_error_watcher.clear()
        self.fsm_failure_cards = []
        self._fsm_expanded_cards = set()
        self.fsm_status_text.setExtraSelections([])
        self._fsm_render_failure_cards()
        self._fsm_refresh_problems()

    def _fsm_save_problem_report(self):
        report_dir = os.path.expanduser('~/fsm_reports')
        default = os.path.join(
            report_dir, time.strftime('fsm_problems_%Y%m%d_%H%M%S.txt'))
        try:
            os.makedirs(report_dir, exist_ok=True)
        except OSError:
            default = os.path.basename(default)
        path, _ = QFileDialog.getSaveFileName(
            self, "Save FSM problem report", default, "Text files (*.txt);;All files (*)")
        if not path:
            return
        report = fsm_problems.report_text(
            self.fsm_failure_cards,
            self.fsm_error_watcher.sorted_entries(),
            current_state=self._fsm_current_state or "",
            include_warnings=True,
            shutdown_since=self.fsm_error_watcher.shutdown_since,
        )
        stem, ext = os.path.splitext(path)
        log_path = f"{stem}_full_log{ext or '.txt'}"
        try:
            with open(path, 'w', encoding='utf-8') as f:
                f.write(report)
            with open(log_path, 'w', encoding='utf-8') as f:
                for _, plain, add_newline in self.fsm_log_backup + self.fsm_log_entries:
                    f.write(fsm_problems.strip_ansi(plain) + ('\n' if add_newline else ''))
        except OSError as exc:
            QMessageBox.warning(self, "Save report", f"Could not write the report:\n{exc}")
            return
        self._fsm_append_log(
            f"<span style='color: #57ab5a;'>Problem report saved: {html.escape(path)} "
            f"(full output: {html.escape(log_path)})</span>",
            f"Problem report saved: {path} (full output: {log_path})",
        )


if __name__ == '__main__':
    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    window = RobotControlUI()
    window.show()
    sys.exit(app.exec_())
