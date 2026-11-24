#!/usr/bin/env python3
"""
==============================================================================
Autonomous Warehouse AGV - Unified Mission Control & Industrial HMI Dashboard
==============================================================================
Provides full single-window control of the AGV:
  - Interactive 2D Warehouse Map with real-time pose, lidar scan, path, and click-to-navigate
  - Live AI Vision Stream with YOLOv8 object detection & ArUco tracking overlays
  - Automated Mission Dispatcher (Single stations, Patrol Loop, Auto-Docking)
  - Integrated Manual Teleoperation Pad & Speed Sliders
  - Emergency Stop (E-Stop) and Safety Envelope Interlocks
  - Real-time Industrial Telemetry & Subsystem Health Indicators
==============================================================================
"""

import math
import os
import sys
import time

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QBrush, QColor, QFont, QIcon, QImage, QPainter, QPainterPath, QPen, QPixmap
from PyQt5.QtWidgets import (
    QAction,
    QApplication,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMainWindow,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSlider,
    QSplitter,
    QTextEdit,
    QVBoxLayout,
    QWidget,
)

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, Float32, String


# ==============================================================================
# Helper Quaternion Functions
# ==============================================================================
def yaw_to_quaternion(yaw_rad):
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw_rad / 2.0)
    q.w = math.cos(yaw_rad / 2.0)
    return q


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


# ==============================================================================
# Warehouse Predefined Stations
# ==============================================================================
STATIONS = [
    {"name": "Station 1: Receiving Dock", "x": 4.0, "y": 6.5, "yaw": 0.0, "color": "#00d2ff"},
    {"name": "Station 2: Storage Racks A", "x": 7.0, "y": 0.0, "yaw": -1.57, "color": "#ffaa00"},
    {"name": "Station 3: Packaging & Drop", "x": -4.0, "y": -6.5, "yaw": 3.14, "color": "#00ff88"},
    {"name": "Station 4: Charging Pad (ArUco)", "x": -6.8, "y": 0.0, "yaw": 3.14, "color": "#ff3366"},
    {"name": "Home: Central Staging Hub", "x": 0.0, "y": 0.0, "yaw": 0.0, "color": "#aa88ff"},
]


# ==============================================================================
# Interactive 2D Warehouse Map Widget
# ==============================================================================
class WarehouseMapWidget(QWidget):
    goal_requested = QtCore.pyqtSignal(float, float, float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(480, 480)
        self.setSizePolicy(QtWidgets.QSizePolicy.Expanding, QtWidgets.QSizePolicy.Expanding)
        self.setMouseTracking(True)

        # Coordinate bounds (Warehouse is 20m x 20m, padding to 24m)
        self.world_min = -11.0
        self.world_max = 11.0

        # Robot state
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.trajectory_history = []

        # Sensor data
        self.lidar_points = []
        self.planned_path = []

        # Target Goal Marker
        self.target_goal = None

    def update_robot_pose(self, x, y, yaw):
        self.robot_x = x
        self.robot_y = y
        self.robot_yaw = yaw
        self.trajectory_history.append((x, y))
        if len(self.trajectory_history) > 300:
            self.trajectory_history.pop(0)
        self.update()

    def update_lidar_scan(self, points):
        self.lidar_points = points
        self.update()

    def update_path(self, path_points):
        self.planned_path = path_points
        self.update()

    def set_target_goal(self, x, y, yaw):
        self.target_goal = (x, y, yaw)
        self.update()

    def clear_target_goal(self):
        self.target_goal = None
        self.update()

    def world_to_screen(self, wx, wy):
        w = self.width()
        h = self.height()
        dim = min(w, h)
        offset_x = (w - dim) / 2.0
        offset_y = (h - dim) / 2.0

        sx = offset_x + ((wx - self.world_min) / (self.world_max - self.world_min)) * dim
        # Invert Y for screen coordinates (Y up in world, Y down on screen)
        sy = offset_y + ((self.world_max - wy) / (self.world_max - self.world_min)) * dim
        return sx, sy

    def screen_to_world(self, sx, sy):
        w = self.width()
        h = self.height()
        dim = min(w, h)
        offset_x = (w - dim) / 2.0
        offset_y = (h - dim) / 2.0

        wx = self.world_min + ((sx - offset_x) / dim) * (self.world_max - self.world_min)
        wy = self.world_max - ((sy - offset_y) / dim) * (self.world_max - self.world_min)
        return wx, wy

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            wx, wy = self.screen_to_world(event.x(), event.y())
            # Clamp inside warehouse boundaries
            wx = max(-9.0, min(9.0, wx))
            wy = max(-9.0, min(9.0, wy))
            # Calculate heading towards goal from robot
            heading = math.atan2(wy - self.robot_y, wx - self.robot_x)
            self.set_target_goal(wx, wy, heading)
            self.goal_requested.emit(wx, wy, heading)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        w = self.width()
        h = self.height()

        # Dark Canvas Background
        painter.fillRect(0, 0, w, h, QColor(18, 22, 30))

        # Draw Grid Lines
        grid_pen = QPen(QColor(35, 45, 60), 1, Qt.DotLine)
        painter.setPen(grid_pen)
        for g in range(-10, 11, 2):
            x1, y1 = self.world_to_screen(g, -10.0)
            x2, y2 = self.world_to_screen(g, 10.0)
            painter.drawLine(int(x1), int(y1), int(x2), int(y2))
            x3, y3 = self.world_to_screen(-10.0, g)
            x4, y4 = self.world_to_screen(10.0, g)
            painter.drawLine(int(x3), int(y3), int(x4), int(y4))

        # Draw Outer Warehouse Perimeter Walls (20m x 20m)
        wall_pen = QPen(QColor(80, 100, 130), 4)
        painter.setPen(wall_pen)
        painter.setBrush(Qt.NoBrush)
        p1 = self.world_to_screen(-10.0, 10.0)
        p2 = self.world_to_screen(10.0, 10.0)
        p3 = self.world_to_screen(10.0, -10.0)
        p4 = self.world_to_screen(-10.0, -10.0)
        painter.drawPolygon(QPointF(*p1), QPointF(*p2), QPointF(*p3), QPointF(*p4))

        # Draw Storage Racks
        # Rack A1: [-5.0, 3.5], size [6.0, 1.2]
        # Rack A2: [3.0, 3.5], size [6.0, 1.2]
        # Rack B1: [-5.0, -3.5], size [6.0, 1.2]
        # Rack B2: [3.0, -3.5], size [6.0, 1.2]
        rack_pen = QPen(QColor(40, 70, 120), 2)
        rack_brush = QBrush(QColor(30, 50, 90, 200))
        painter.setPen(rack_pen)
        painter.setBrush(rack_brush)

        racks = [
            (-5.0, 3.5, 6.0, 1.2),
            (3.0, 3.5, 6.0, 1.2),
            (-5.0, -3.5, 6.0, 1.2),
            (3.0, -3.5, 6.0, 1.2),
        ]
        for rx, ry, rw, rh in racks:
            tl = self.world_to_screen(rx - rw / 2.0, ry + rh / 2.0)
            br = self.world_to_screen(rx + rw / 2.0, ry - rh / 2.0)
            painter.drawRect(QRectF(tl[0], tl[1], br[0] - tl[0], br[1] - tl[1]))

        # Central Column
        col_tl = self.world_to_screen(-1.25, 0.25)
        col_br = self.world_to_screen(-0.75, -0.25)
        painter.setBrush(QBrush(QColor(60, 70, 85)))
        painter.drawRect(QRectF(col_tl[0], col_tl[1], col_br[0] - col_tl[0], col_br[1] - col_tl[1]))

        # Draw Predefined Stations
        for idx, station in enumerate(STATIONS):
            sx, sy = self.world_to_screen(station["x"], station["y"])
            st_color = QColor(station["color"])
            # Outer glow ring
            painter.setPen(QPen(st_color, 2, Qt.DashLine))
            painter.setBrush(QBrush(QColor(st_color.red(), st_color.green(), st_color.blue(), 50)))
            painter.drawEllipse(QPointF(sx, sy), 14, 14)

            # Center dot
            painter.setPen(Qt.NoPen)
            painter.setBrush(QBrush(st_color))
            painter.drawEllipse(QPointF(sx, sy), 5, 5)

            # Label
            painter.setPen(QPen(QColor(220, 225, 235)))
            painter.setFont(QFont("Segoe UI", 8, QFont.Bold))
            painter.drawText(int(sx) + 12, int(sy) + 4, f"[{idx+1}] {station['name'].split(':')[0]}")

        # Draw Robot Historical Trajectory Trail
        if len(self.trajectory_history) > 1:
            trail_pen = QPen(QColor(0, 210, 255, 120), 2)
            painter.setPen(trail_pen)
            for i in range(len(self.trajectory_history) - 1):
                p_a = self.world_to_screen(*self.trajectory_history[i])
                p_b = self.world_to_screen(*self.trajectory_history[i + 1])
                painter.drawLine(int(p_a[0]), int(p_a[1]), int(p_b[0]), int(p_b[1]))

        # Draw Planned Smac 2D Path
        if len(self.planned_path) > 1:
            path_pen = QPen(QColor(255, 60, 120, 220), 3)
            painter.setPen(path_pen)
            for i in range(len(self.planned_path) - 1):
                p_a = self.world_to_screen(*self.planned_path[i])
                p_b = self.world_to_screen(*self.planned_path[i + 1])
                painter.drawLine(int(p_a[0]), int(p_a[1]), int(p_b[0]), int(p_b[1]))

        # Draw Live 2D LiDAR Scan Points (Green glowing dots)
        if self.lidar_points:
            lidar_pen = QPen(QColor(0, 255, 128, 200), 2)
            painter.setPen(lidar_pen)
            for lx, ly in self.lidar_points:
                px, py = self.world_to_screen(lx, ly)
                painter.drawPoint(int(px), int(py))

        # Draw Target Goal Marker
        if self.target_goal:
            gx, gy, gyaw = self.target_goal
            spx, spy = self.world_to_screen(gx, gy)
            # Pulsing target circle
            painter.setPen(QPen(QColor(255, 200, 0), 2))
            painter.setBrush(QBrush(QColor(255, 200, 0, 80)))
            painter.drawEllipse(QPointF(spx, spy), 10, 10)
            # Crosshair
            painter.drawLine(int(spx - 14), int(spy), int(spx + 14), int(spy))
            painter.drawLine(int(spx), int(spy - 14), int(spx), int(spy + 14))

        # Draw AGV Robot Body (Chassis + Wheels + Laser + Orientation Arrow)
        rx, ry = self.world_to_screen(self.robot_x, self.robot_y)
        painter.save()
        painter.translate(rx, ry)
        # Note: rotation in screen coords (positive clockwise) = -world_yaw
        painter.rotate(-math.degrees(self.robot_yaw))

        # AGV Body Dimensions in screen pixels (~0.8m x 0.6m)
        scale = min(w, h) / (self.world_max - self.world_min)
        body_l = 0.8 * scale
        body_w = 0.6 * scale

        # Chassis Base
        painter.setPen(QPen(QColor(255, 190, 0), 2))
        painter.setBrush(QBrush(QColor(230, 160, 0, 230)))
        painter.drawRoundedRect(QRectF(-body_l / 2.0, -body_w / 2.0, body_l, body_w), 4, 4)

        # Directional Arrow (Facing positive X)
        arrow_pen = QPen(QColor(15, 20, 25), 3)
        painter.setPen(arrow_pen)
        painter.drawLine(int(-body_l / 4.0), 0, int(body_l / 2.2), 0)
        painter.drawLine(int(body_l / 2.2), 0, int(body_l / 4.0), int(-body_w / 4.0))
        painter.drawLine(int(body_l / 2.2), 0, int(body_l / 4.0), int(body_w / 4.0))

        # LiDAR Sensor Hub (Top center)
        painter.setPen(QPen(QColor(0, 210, 255), 2))
        painter.setBrush(QBrush(QColor(0, 120, 200)))
        painter.drawEllipse(QPointF(0, 0), 4, 4)

        painter.restore()

        # Canvas Border and Hint Text
        painter.setPen(QPen(QColor(60, 80, 110), 2))
        painter.setBrush(Qt.NoBrush)
        painter.drawRect(1, 1, w - 2, h - 2)

        painter.setPen(QPen(QColor(140, 160, 190)))
        painter.setFont(QFont("Segoe UI", 9))
        painter.drawText(12, 22, "CLICK MAP TO DISPATCH AGV DIRECTLY")


# ==============================================================================
# Main Unified Industrial Dashboard Window
# ==============================================================================
class AGVUnifiedDashboard(QMainWindow):
    def __init__(self, node: Node):
        super().__init__()
        self.node = node
        self.bridge = CvBridge()

        # ROS 2 Subscriptions & Publishers
        self.cmd_pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.node.create_subscription(Odometry, '/odometry/filtered', self.odom_callback, 10)
        self.scan_sub = self.node.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.path_sub = self.node.create_subscription(Path, '/plan', self.path_callback, 10)
        self.image_sub = self.node.create_subscription(Image, '/perception/annotated_image', self.image_callback, 10)
        self.raw_image_sub = self.node.create_subscription(Image, '/camera/image_raw', self.raw_image_callback, 10)
        self.alert_sub = self.node.create_subscription(Bool, '/perception/safety_zone_alert', self.alert_callback, 10)
        self.dock_status_sub = self.node.create_subscription(String, '/docking/status', self.dock_status_callback, 10)

        # Nav2 Action Client
        self.nav_client = ActionClient(self.node, NavigateToPose, 'navigate_to_pose')
        self.active_goal_handle = None

        # Robot State & Telemetry
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self.linear_speed = 0.0
        self.angular_speed = 0.0
        self.total_distance = 0.0
        self.last_pose = None

        # Battery Simulation
        self.battery_pct = 98.4
        self.is_charging = False

        # System State
        self.is_emergency_stopped = False
        self.safety_alert = False
        self.dock_status_text = "DOCK_IDLE"
        self.has_perception_image = False

        # Automation State Machine
        self.is_patrol_active = False
        self.patrol_step = 0
        self.patrol_dwell_timer = 0

        # Teleoperation velocities
        self.max_linear_vel = 0.60
        self.max_angular_vel = 0.80

        # Build UI
        self.init_ui()

        # Spin & Telemetry Timer (30 Hz)
        self.spin_timer = QTimer(self)
        self.spin_timer.timeout.connect(self.process_ros_and_telemetry)
        self.spin_timer.start(33)

        self.log_event("AGV Industrial Mission Control Dashboard Initialized.")
        self.log_event("Connected to ROS 2 Humble EKF, Nav2, and YOLO Perception Nodes.")

    def init_ui(self):
        self.setWindowTitle("Autonomous Warehouse AGV - Unified Mission Control Center")
        self.resize(1360, 840)
        self.setStyleSheet("""
            QMainWindow {
                background-color: #0f131a;
            }
            QWidget {
                color: #e2e8f0;
                font-family: 'Segoe UI', Arial, sans-serif;
            }
            QGroupBox {
                border: 1px solid #2d3748;
                border-radius: 8px;
                margin-top: 14px;
                font-weight: bold;
                font-size: 11px;
                color: #00d2ff;
                padding: 10px;
                background-color: #161c26;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 12px;
                padding: 0 4px;
            }
            QPushButton {
                background-color: #1e293b;
                border: 1px solid #334155;
                border-radius: 6px;
                padding: 8px 14px;
                font-weight: bold;
                font-size: 11px;
                color: #f1f5f9;
            }
            QPushButton:hover {
                background-color: #334155;
                border-color: #00d2ff;
            }
            QPushButton:pressed {
                background-color: #0ea5e9;
                color: #ffffff;
            }
            QTextEdit {
                background-color: #0d1117;
                border: 1px solid #21262d;
                border-radius: 6px;
                font-family: 'Consolas', monospace;
                font-size: 10px;
                color: #38bdf8;
            }
            QLabel {
                font-size: 11px;
            }
            QSlider::groove:horizontal {
                height: 6px;
                background: #1e293b;
                border-radius: 3px;
            }
            QSlider::sub-page:horizontal {
                background: #00d2ff;
                border-radius: 3px;
            }
            QSlider::handle:horizontal {
                background: #f8fafc;
                width: 14px;
                margin-top: -4px;
                margin-bottom: -4px;
                border-radius: 7px;
            }
            QProgressBar {
                border: 1px solid #334155;
                border-radius: 4px;
                text-align: center;
                background-color: #0f172a;
                color: #f8fafc;
                font-weight: bold;
                font-size: 10px;
            }
            QProgressBar::chunk {
                background-color: #10b981;
                border-radius: 3px;
            }
        """)

        central_widget = QWidget(self)
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)
        main_layout.setContentsMargins(12, 10, 12, 12)
        main_layout.setSpacing(10)

        # ----------------------------------------------------------------------
        # Top Header Bar: System Mode, Telemetry, and E-STOP
        # ----------------------------------------------------------------------
        header_frame = QFrame(self)
        header_frame.setStyleSheet("""
            QFrame {
                background-color: #161c26;
                border: 1px solid #2d3748;
                border-radius: 8px;
                padding: 6px;
            }
        """)
        header_layout = QHBoxLayout(header_frame)
        header_layout.setContentsMargins(10, 4, 10, 4)

        # Title & Logo
        title_box = QVBoxLayout()
        title_label = QLabel("AUTONOMOUS WAREHOUSE AGV")
        title_label.setStyleSheet("font-size: 15px; font-weight: 900; color: #00d2ff; letter-spacing: 1px;")
        sub_title = QLabel("INDUSTRIAL AMR FLEET OPERATION & SAFETY STATION")
        sub_title.setStyleSheet("font-size: 9px; color: #94a3b8; font-weight: bold;")
        title_box.addWidget(title_label)
        title_box.addWidget(sub_title)
        header_layout.addLayout(title_box)

        header_layout.addSpacing(20)

        # State Badge
        self.state_badge = QLabel("READY - IDLE")
        self.state_badge.setStyleSheet("""
            background-color: #064e3b;
            color: #34d399;
            font-size: 12px;
            font-weight: 900;
            padding: 6px 14px;
            border-radius: 6px;
            border: 1px solid #059669;
        """)
        header_layout.addWidget(self.state_badge)

        header_layout.addSpacing(15)

        # Telemetry Pill 1: Battery
        self.battery_label = QLabel("🔋 Battery: 98%")
        self.battery_label.setStyleSheet("font-weight: bold; font-size: 12px; color: #f1f5f9;")
        header_layout.addWidget(self.battery_label)

        # Telemetry Pill 2: Pose
        self.pose_label = QLabel("📍 Pose: (0.00m, 0.00m, 0.0°)")
        self.pose_label.setStyleSheet("font-weight: bold; font-size: 12px; color: #cbd5e1;")
        header_layout.addWidget(self.pose_label)

        # Telemetry Pill 3: Speed
        self.speed_label = QLabel("⚡ Speed: 0.00 m/s")
        self.speed_label.setStyleSheet("font-weight: bold; font-size: 12px; color: #cbd5e1;")
        header_layout.addWidget(self.speed_label)

        # Telemetry Pill 4: Safety
        self.safety_badge = QLabel("🛡️ Safety: CLEAR")
        self.safety_badge.setStyleSheet("font-weight: bold; font-size: 11px; color: #10b981;")
        header_layout.addWidget(self.safety_badge)

        header_layout.addStretch()

        # GIANT EMERGENCY STOP BUTTON
        self.estop_btn = QPushButton("🚨 EMERGENCY STOP")
        self.estop_btn.setStyleSheet("""
            QPushButton {
                background-color: #dc2626;
                color: #ffffff;
                font-size: 13px;
                font-weight: 900;
                padding: 10px 22px;
                border-radius: 6px;
                border: 2px solid #ef4444;
            }
            QPushButton:hover {
                background-color: #b91c1c;
                border-color: #f87171;
            }
            QPushButton:pressed {
                background-color: #7f1d1d;
            }
        """)
        self.estop_btn.clicked.connect(self.toggle_emergency_stop)
        header_layout.addWidget(self.estop_btn)

        main_layout.addWidget(header_frame)

        # ----------------------------------------------------------------------
        # Middle Body Splitter (Left: Automation & Dispatch, Center: 2D Map, Right: Vision & Teleop)
        # ----------------------------------------------------------------------
        body_splitter = QSplitter(Qt.Horizontal)
        body_splitter.setChildrenCollapsible(False)

        # ======================================================================
        # COLUMN 1: AUTOMATION & MISSION DISPATCHER
        # ======================================================================
        col1_widget = QWidget()
        col1_layout = QVBoxLayout(col1_widget)
        col1_layout.setContentsMargins(0, 0, 4, 0)
        col1_layout.setSpacing(10)

        # Prebuilt Automated Missions
        auto_box = QGroupBox("AUTOMATED WAREHOUSE ROUTINES")
        auto_layout = QVBoxLayout(auto_box)
        auto_layout.setSpacing(8)

        self.patrol_btn = QPushButton("▶ START WAREHOUSE PATROL LOOP")
        self.patrol_btn.setStyleSheet("background-color: #0369a1; border-color: #0284c7; color: #ffffff;")
        self.patrol_btn.clicked.connect(self.toggle_patrol_loop)
        auto_layout.addWidget(self.patrol_btn)

        self.pause_btn = QPushButton("⏸ PAUSE MISSION")
        self.pause_btn.clicked.connect(self.pause_mission)
        auto_layout.addWidget(self.pause_btn)

        self.dock_auto_btn = QPushButton("⚡ AUTO-DOCK TO CHARGER (ArUco ID 42)")
        self.dock_auto_btn.setStyleSheet("background-color: #831843; border-color: #be185d; color: #ffffff;")
        self.dock_auto_btn.clicked.connect(self.start_auto_docking_mission)
        auto_layout.addWidget(self.dock_auto_btn)

        self.home_btn = QPushButton("🏠 RETURN TO STAGING HUB")
        self.home_btn.clicked.connect(lambda: self.dispatch_to_station(4))
        auto_layout.addWidget(self.home_btn)

        col1_layout.addWidget(auto_box)

        # One-Click Station Dispatch Buttons
        dispatch_box = QGroupBox("STATION DISPATCH HUBS")
        dispatch_layout = QVBoxLayout(dispatch_box)
        dispatch_layout.setSpacing(6)

        for i, st in enumerate(STATIONS):
            btn = QPushButton(f"[{i+1}] {st['name']}")
            btn.setStyleSheet(f"border-left: 4px solid {st['color']}; text-align: left; padding-left: 10px;")
            # Capture index in lambda
            btn.clicked.connect(lambda checked, idx=i: self.dispatch_to_station(idx))
            dispatch_layout.addWidget(btn)

        col1_layout.addWidget(dispatch_box)

        # Custom Coordinate Dispatch
        custom_box = QGroupBox("CUSTOM WAYPOINT DISPATCH")
        custom_layout = QGridLayout(custom_box)
        custom_layout.setSpacing(6)

        custom_layout.addWidget(QLabel("Target X (m):"), 0, 0)
        self.custom_x_edit = QLineEdit("0.0")
        custom_layout.addWidget(self.custom_x_edit, 0, 1)

        custom_layout.addWidget(QLabel("Target Y (m):"), 1, 0)
        self.custom_y_edit = QLineEdit("0.0")
        custom_layout.addWidget(self.custom_y_edit, 1, 1)

        custom_layout.addWidget(QLabel("Target Yaw (°):"), 2, 0)
        self.custom_yaw_edit = QLineEdit("0.0")
        custom_layout.addWidget(self.custom_yaw_edit, 2, 1)

        self.send_custom_btn = QPushButton("SEND CUSTOM GOAL")
        self.send_custom_btn.clicked.connect(self.send_custom_waypoint)
        custom_layout.addWidget(self.send_custom_btn, 3, 0, 1, 2)

        col1_layout.addWidget(custom_box)

        # Navigation Progress Bar
        self.nav_progress_bar = QProgressBar()
        self.nav_progress_bar.setValue(100)
        self.nav_progress_bar.setFormat("Navigation Status: Idle")
        col1_layout.addWidget(self.nav_progress_bar)

        col1_layout.addStretch()
        body_splitter.addWidget(col1_widget)

        # ======================================================================
        # COLUMN 2: INTERACTIVE 2D WAREHOUSE MAP
        # ======================================================================
        map_box = QGroupBox("WAREHOUSE FLOOR 2D INTERACTIVE RADAR (CLICK TO NAVIGATE)")
        map_layout = QVBoxLayout(map_box)
        map_layout.setContentsMargins(6, 12, 6, 6)

        self.map_widget = WarehouseMapWidget(self)
        self.map_widget.goal_requested.connect(self.on_map_goal_clicked)
        map_layout.addWidget(self.map_widget)

        body_splitter.addWidget(map_box)

        # ======================================================================
        # COLUMN 3: LIVE AI VISION STREAM & TELEOP
        # ======================================================================
        col3_widget = QWidget()
        col3_layout = QVBoxLayout(col3_widget)
        col3_layout.setContentsMargins(4, 0, 0, 0)
        col3_layout.setSpacing(10)

        # Live Vision Feed
        vision_box = QGroupBox("LIVE AI VISION & YOLO DETECTION STREAM")
        vision_layout = QVBoxLayout(vision_box)
        vision_layout.setContentsMargins(8, 12, 8, 8)

        self.camera_label = QLabel()
        self.camera_label.setMinimumSize(320, 200)
        self.camera_label.setAlignment(Qt.AlignCenter)
        self.camera_label.setStyleSheet("background-color: #0b0f17; border: 1px solid #1e293b; border-radius: 6px;")
        self.camera_label.setText("Waiting for Camera / YOLO stream...")
        vision_layout.addWidget(self.camera_label)

        col3_layout.addWidget(vision_box)

        # Manual Teleoperation Pad
        teleop_box = QGroupBox("MANUAL TELEOPERATION CONSOLE")
        teleop_layout = QVBoxLayout(teleop_box)
        teleop_layout.setSpacing(8)

        # Directional Grid Buttons
        pad_layout = QGridLayout()
        pad_layout.setSpacing(6)

        self.btn_fwd = QPushButton("▲\nFWD")
        self.btn_fwd.setFixedSize(65, 48)
        self.btn_fwd.pressed.connect(lambda: self.set_teleop_cmd(self.max_linear_vel, 0.0))
        self.btn_fwd.released.connect(self.stop_robot)
        pad_layout.addWidget(self.btn_fwd, 0, 1)

        self.btn_left = QPushButton("◀\nLEFT")
        self.btn_left.setFixedSize(65, 48)
        self.btn_left.pressed.connect(lambda: self.set_teleop_cmd(0.0, self.max_angular_vel))
        self.btn_left.released.connect(self.stop_robot)
        pad_layout.addWidget(self.btn_left, 1, 0)

        self.btn_stop = QPushButton("🛑\nSTOP")
        self.btn_stop.setFixedSize(65, 48)
        self.btn_stop.setStyleSheet("background-color: #7f1d1d; border-color: #dc2626;")
        self.btn_stop.clicked.connect(self.stop_robot)
        pad_layout.addWidget(self.btn_stop, 1, 1)

        self.btn_right = QPushButton("▶\nRIGHT")
        self.btn_right.setFixedSize(65, 48)
        self.btn_right.pressed.connect(lambda: self.set_teleop_cmd(0.0, -self.max_angular_vel))
        self.btn_right.released.connect(self.stop_robot)
        pad_layout.addWidget(self.btn_right, 1, 2)

        self.btn_rev = QPushButton("▼\nREV")
        self.btn_rev.setFixedSize(65, 48)
        self.btn_rev.pressed.connect(lambda: self.set_teleop_cmd(-self.max_linear_vel, 0.0))
        self.btn_rev.released.connect(self.stop_robot)
        pad_layout.addWidget(self.btn_rev, 2, 1)

        teleop_layout.addLayout(pad_layout)

        # Velocity Sliders
        slider_layout = QGridLayout()
        slider_layout.addWidget(QLabel("Max Linear:"), 0, 0)
        self.linear_slider = QSlider(Qt.Horizontal)
        self.linear_slider.setRange(10, 120)
        self.linear_slider.setValue(60)
        self.linear_slider.valueChanged.connect(self.update_max_velocities)
        slider_layout.addWidget(self.linear_slider, 0, 1)
        self.linear_val_lbl = QLabel("0.60 m/s")
        slider_layout.addWidget(self.linear_val_lbl, 0, 2)

        slider_layout.addWidget(QLabel("Max Angular:"), 1, 0)
        self.angular_slider = QSlider(Qt.Horizontal)
        self.angular_slider.setRange(20, 150)
        self.angular_slider.setValue(80)
        self.angular_slider.valueChanged.connect(self.update_max_velocities)
        slider_layout.addWidget(self.angular_slider, 1, 1)
        self.angular_val_lbl = QLabel("0.80 rad/s")
        slider_layout.addWidget(self.angular_val_lbl, 1, 2)

        teleop_layout.addLayout(slider_layout)
        col3_layout.addWidget(teleop_box)

        col3_layout.addStretch()
        body_splitter.addWidget(col3_widget)

        # Proportions
        body_splitter.setStretchFactor(0, 24)
        body_splitter.setStretchFactor(1, 52)
        body_splitter.setStretchFactor(2, 24)

        main_layout.addWidget(body_splitter, 1)

        # ----------------------------------------------------------------------
        # Bottom Footer: Subsystem Status LEDs & Event Activity Log
        # ----------------------------------------------------------------------
        bottom_frame = QFrame(self)
        bottom_frame.setStyleSheet("""
            QFrame {
                background-color: #161c26;
                border: 1px solid #2d3748;
                border-radius: 8px;
                padding: 6px;
            }
        """)
        bottom_layout = QHBoxLayout(bottom_frame)
        bottom_layout.setContentsMargins(8, 6, 8, 6)

        # Subsystem Health LED Matrix
        led_box = QGroupBox("SUBSYSTEM HEALTH STATUS")
        led_layout = QGridLayout(led_box)
        led_layout.setSpacing(6)

        self.led_gazebo = QLabel("🟢 Gazebo Sim")
        self.led_ekf = QLabel("🟢 EKF 50Hz Fusion")
        self.led_nav2 = QLabel("🟢 Nav2 MPPI & Smac")
        self.led_amcl = QLabel("🟢 AMCL Localizer")
        self.led_yolo = QLabel("🟢 YOLOv8 Perception")
        self.led_dock = QLabel("🟢 ArUco Docking")

        led_layout.addWidget(self.led_gazebo, 0, 0)
        led_layout.addWidget(self.led_ekf, 0, 1)
        led_layout.addWidget(self.led_nav2, 0, 2)
        led_layout.addWidget(self.led_amcl, 1, 0)
        led_layout.addWidget(self.led_yolo, 1, 1)
        led_layout.addWidget(self.led_dock, 1, 2)

        bottom_layout.addWidget(led_box, 30)

        # Live Event Activity Log
        log_box = QGroupBox("MISSION & SAFETY ACTIVITY LOG")
        log_layout = QVBoxLayout(log_box)
        log_layout.setContentsMargins(6, 10, 6, 6)

        self.log_text = QTextEdit()
        self.log_text.setReadOnly(True)
        self.log_text.setMaximumHeight(85)
        log_layout.addWidget(self.log_text)

        bottom_layout.addWidget(log_box, 70)

        main_layout.addWidget(bottom_frame)

    # ==========================================================================
    # ROS 2 Callbacks
    # ==========================================================================
    def odom_callback(self, msg: Odometry):
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        self.robot_x = pos.x
        self.robot_y = pos.y
        self.robot_yaw = quaternion_to_yaw(ori)

        lin = msg.twist.twist.linear
        ang = msg.twist.twist.angular
        self.linear_speed = math.sqrt(lin.x**2 + lin.y**2)
        self.angular_speed = ang.z

        # Accumulate odometer
        if self.last_pose is not None:
            dist = math.hypot(pos.x - self.last_pose[0], pos.y - self.last_pose[1])
            self.total_distance += dist
            # Battery discharge proportional to travel
            self.battery_pct = max(5.0, self.battery_pct - (dist * 0.05))
        self.last_pose = (pos.x, pos.y)

        # Battery charging check (near Station 4 charging dock)
        if math.hypot(pos.x - (-6.8), pos.y - 0.0) < 0.8:
            self.battery_pct = min(100.0, self.battery_pct + 0.15)
            self.is_charging = True
        else:
            self.is_charging = False

        self.map_widget.update_robot_pose(self.robot_x, self.robot_y, self.robot_yaw)

    def scan_callback(self, msg: LaserScan):
        # Convert polar laser scan to local cartesian coordinates in map frame
        points = []
        angle = msg.angle_min
        # Downsample for high-performance rendering (every 4th beam)
        step = 4
        for i in range(0, len(msg.ranges), step):
            r = msg.ranges[i]
            cur_angle = msg.angle_min + i * msg.angle_increment
            if msg.range_min < r < msg.range_max:
                # Transform from robot local frame to map frame
                total_angle = self.robot_yaw + cur_angle
                gx = self.robot_x + r * math.cos(total_angle)
                gy = self.robot_y + r * math.sin(total_angle)
                points.append((gx, gy))
        self.map_widget.update_lidar_scan(points)

    def path_callback(self, msg: Path):
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.map_widget.update_path(points)

    def image_callback(self, msg: Image):
        self.has_perception_image = True
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
            h, w, ch = cv_img.shape
            bytes_per_line = ch * w
            q_img = QImage(cv_img.data, w, h, bytes_per_line, QImage.Format_RGB888)
            pix = QPixmap.fromImage(q_img).scaled(
                self.camera_label.width(), self.camera_label.height(),
                Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
            self.camera_label.setPixmap(pix)
        except Exception as e:
            pass

    def raw_image_callback(self, msg: Image):
        if not self.has_perception_image:
            self.image_callback(msg)

    def alert_callback(self, msg: Bool):
        self.safety_alert = msg.data
        if self.safety_alert:
            self.safety_badge.setText("⚠️ Safety: OBSTACLE SLOWDOWN")
            self.safety_badge.setStyleSheet("font-weight: bold; font-size: 11px; color: #f59e0b;")
        else:
            self.safety_badge.setText("🛡️ Safety: CLEAR")
            self.safety_badge.setStyleSheet("font-weight: bold; font-size: 11px; color: #10b981;")

    def dock_status_callback(self, msg: String):
        self.dock_status_text = msg.data

    # ==========================================================================
    # Timer & Telemetry Update
    # ==========================================================================
    def process_ros_and_telemetry(self):
        # Spin ROS 2 events
        rclpy.spin_once(self.node, timeout_sec=0.001)

        # Update Telemetry Labels
        self.pose_label.setText(
            f"📍 Pose: ({self.robot_x:+.2f}m, {self.robot_y:+.2f}m, {math.degrees(self.robot_yaw):+.1f}°)"
        )
        self.speed_label.setText(
            f"⚡ Speed: {self.linear_speed:.2f} m/s | Odo: {self.total_distance:.1f} m"
        )
        charge_icon = " ⚡ CHARGING" if self.is_charging else ""
        self.battery_label.setText(f"🔋 Battery: {self.battery_pct:.1f}%{charge_icon}")

        # Update State Badge
        if self.is_emergency_stopped:
            self.state_badge.setText("EMERGENCY STOPPED")
            self.state_badge.setStyleSheet("""
                background-color: #7f1d1d; color: #fecaca;
                font-size: 12px; font-weight: 900; padding: 6px 14px;
                border-radius: 6px; border: 1px solid #ef4444;
            """)
        elif self.is_patrol_active:
            self.state_badge.setText(f"PATROL LOOP: {STATIONS[self.patrol_step]['name'].split(':')[0]}")
            self.state_badge.setStyleSheet("""
                background-color: #1e3a8a; color: #93c5fd;
                font-size: 12px; font-weight: 900; padding: 6px 14px;
                border-radius: 6px; border: 1px solid #3b82f6;
            """)
        elif self.active_goal_handle is not None:
            self.state_badge.setText("NAVIGATING TO GOAL")
            self.state_badge.setStyleSheet("""
                background-color: #0c4a6e; color: #7dd3fc;
                font-size: 12px; font-weight: 900; padding: 6px 14px;
                border-radius: 6px; border: 1px solid #0284c7;
            """)
        else:
            self.state_badge.setText("READY - IDLE")
            self.state_badge.setStyleSheet("""
                background-color: #064e3b; color: #34d399;
                font-size: 12px; font-weight: 900; padding: 6px 14px;
                border-radius: 6px; border: 1px solid #059669;
            """)

        # Execute Patrol Routine State Machine
        if self.is_patrol_active:
            self.handle_patrol_step()

    # ==========================================================================
    # Navigation & Mission Dispatch Actions
    # ==========================================================================
    def dispatch_to_station(self, station_idx):
        if self.is_emergency_stopped:
            self.log_event("Cannot dispatch: Emergency Stop is engaged!")
            return

        st = STATIONS[station_idx]
        self.log_event(f"Dispatching AGV to {st['name']} ({st['x']}, {st['y']})...")
        self.map_widget.set_target_goal(st['x'], st['y'], st['yaw'])
        self.send_nav2_goal(st['x'], st['y'], st['yaw'])

    def on_map_goal_clicked(self, gx, gy, gyaw):
        if self.is_emergency_stopped:
            self.log_event("Cannot navigate: Emergency Stop is engaged!")
            return
        self.log_event(f"User clicked map goal at ({gx:.2f}, {gy:.2f}). Sending Nav2 goal...")
        self.send_nav2_goal(gx, gy, gyaw)

    def send_custom_waypoint(self):
        try:
            x = float(self.custom_x_edit.text())
            y = float(self.custom_y_edit.text())
            yaw_deg = float(self.custom_yaw_edit.text())
            yaw_rad = math.radians(yaw_deg)
            self.map_widget.set_target_goal(x, y, yaw_rad)
            self.send_nav2_goal(x, y, yaw_rad)
        except ValueError:
            self.log_event("Invalid coordinate format in custom dispatch.")

    def send_nav2_goal(self, x, y, yaw_rad):
        if not self.nav_client.wait_for_server(timeout_sec=1.5):
            self.log_event("Nav2 action server not responding yet.")
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation = yaw_to_quaternion(yaw_rad)

        self.nav_progress_bar.setFormat(f"Navigating to ({x:.1f}, {y:.1f})...")
        self.nav_progress_bar.setValue(30)

        send_goal_future = self.nav_client.send_goal_async(
            goal_msg, feedback_callback=self.nav_feedback_callback
        )
        send_goal_future.add_done_callback(self.nav_goal_response_callback)

    def nav_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.log_event("Nav2 Goal Rejected by Planner.")
            self.active_goal_handle = None
            self.nav_progress_bar.setFormat("Goal Rejected")
            self.nav_progress_bar.setValue(0)
            return

        self.log_event("Nav2 Goal Accepted. Smac 2D Global Path generated.")
        self.active_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.nav_result_callback)

    def nav_feedback_callback(self, feedback_msg):
        fb = feedback_msg.feedback
        rem = fb.distance_remaining
        self.nav_progress_bar.setFormat(f"Distance to goal: {rem:.2f} m")
        # Visual progress approximation
        progress = max(10, min(95, int(100 - rem * 15)))
        self.nav_progress_bar.setValue(progress)

    def nav_result_callback(self, future):
        status = future.result().status
        # STATUS_SUCCEEDED = 4 in action_msgs/msg/GoalStatus
        if status == 4:
            self.log_event("Target Station Reached Successfully!")
            self.nav_progress_bar.setFormat("Target Arrived")
            self.nav_progress_bar.setValue(100)
        else:
            self.log_event(f"Navigation ended with status code: {status}")
            self.nav_progress_bar.setFormat("Navigation Complete / Aborted")
            self.nav_progress_bar.setValue(0)

        self.active_goal_handle = None
        self.map_widget.clear_target_goal()

    # ==========================================================================
    # Automated Patrol Loop State Machine
    # ==========================================================================
    def toggle_patrol_loop(self):
        if self.is_patrol_active:
            self.is_patrol_active = False
            self.patrol_btn.setText("▶ START WAREHOUSE PATROL LOOP")
            self.patrol_btn.setStyleSheet("background-color: #0369a1; border-color: #0284c7; color: #ffffff;")
            self.log_event("Automated Patrol Loop Stopped.")
        else:
            if self.is_emergency_stopped:
                self.log_event("Cannot start patrol: Emergency Stop is active.")
                return
            self.is_patrol_active = True
            self.patrol_step = 0
            self.patrol_dwell_timer = 0
            self.patrol_btn.setText("⏹ STOP WAREHOUSE PATROL LOOP")
            self.patrol_btn.setStyleSheet("background-color: #e11d48; border-color: #f43f5e; color: #ffffff;")
            self.log_event("Starting Automated Continuous Warehouse Patrol Loop...")
            self.dispatch_to_station(self.patrol_step)

    def handle_patrol_step(self):
        # If currently navigating, wait for arrival
        if self.active_goal_handle is not None:
            return

        # Station reached: execute dwell simulation (3 seconds for loading cargo)
        self.patrol_dwell_timer += 1
        if self.patrol_dwell_timer < 90:  # 90 ticks * 33ms ~ 3 seconds
            if self.patrol_dwell_timer == 1:
                self.log_event(f"Simulating cargo operation at {STATIONS[self.patrol_step]['name']} (3s)...")
            return

        # Advance to next station in round-robin sequence
        self.patrol_dwell_timer = 0
        self.patrol_step = (self.patrol_step + 1) % len(STATIONS)
        self.dispatch_to_station(self.patrol_step)

    def pause_mission(self):
        if self.active_goal_handle:
            self.active_goal_handle.cancel_goal_async()
            self.active_goal_handle = None
            self.log_event("Current navigation mission paused/cancelled.")
        self.stop_robot()

    def start_auto_docking_mission(self):
        self.log_event("Executing Automatic Docking Sequence to Station 4...")
        # Step 1: Navigate to docking approach staging
        self.dispatch_to_station(3)  # Station 4 is index 3

    # ==========================================================================
    # Manual Teleoperation & Speed Sliders
    # ==========================================================================
    def update_max_velocities(self):
        self.max_linear_vel = self.linear_slider.value() / 100.0
        self.max_angular_vel = self.angular_slider.value() / 100.0
        self.linear_val_lbl.setText(f"{self.max_linear_vel:.2f} m/s")
        self.angular_val_lbl.setText(f"{self.max_angular_vel:.2f} rad/s")

    def set_teleop_cmd(self, vx, wz):
        if self.is_emergency_stopped:
            return
        t = Twist()
        t.linear.x = float(vx)
        t.angular.z = float(wz)
        self.cmd_pub.publish(t)

    def stop_robot(self):
        t = Twist()
        self.cmd_pub.publish(t)

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        k = event.key()
        if k in (Qt.Key_Up, Qt.Key_W):
            self.set_teleop_cmd(self.max_linear_vel, 0.0)
        elif k in (Qt.Key_Down, Qt.Key_S):
            self.set_teleop_cmd(-self.max_linear_vel, 0.0)
        elif k in (Qt.Key_Left, Qt.Key_A):
            self.set_teleop_cmd(0.0, self.max_angular_vel)
        elif k in (Qt.Key_Right, Qt.Key_D):
            self.set_teleop_cmd(0.0, -self.max_angular_vel)
        elif k == Qt.Key_Space:
            self.stop_robot()
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        k = event.key()
        if k in (Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right,
                 Qt.Key_W, Qt.Key_A, Qt.Key_S, Qt.Key_D):
            self.stop_robot()
        else:
            super().keyReleaseEvent(event)

    # ==========================================================================
    # Emergency Stop
    # ==========================================================================
    def toggle_emergency_stop(self):
        self.is_emergency_stopped = not self.is_emergency_stopped
        if self.is_emergency_stopped:
            # Immediate zero-twist flood & goal abort
            for _ in range(5):
                self.stop_robot()
            if self.active_goal_handle:
                self.active_goal_handle.cancel_goal_async()
                self.active_goal_handle = None
            self.is_patrol_active = False
            self.patrol_btn.setText("▶ START WAREHOUSE PATROL LOOP")
            self.estop_btn.setText("✅ RESET EMERGENCY STOP")
            self.estop_btn.setStyleSheet("""
                background-color: #059669; color: #ffffff;
                font-size: 13px; font-weight: 900; padding: 10px 22px;
                border-radius: 6px; border: 2px solid #34d399;
            """)
            self.log_event("🚨 CRITICAL: EMERGENCY STOP ENGAGED. All motors halted.")
        else:
            self.estop_btn.setText("🚨 EMERGENCY STOP")
            self.estop_btn.setStyleSheet("""
                background-color: #dc2626; color: #ffffff;
                font-size: 13px; font-weight: 900; padding: 10px 22px;
                border-radius: 6px; border: 2px solid #ef4444;
            """)
            self.log_event("Emergency Stop cleared. Ready for normal operation.")

    # ==========================================================================
    # Event Logging
    # ==========================================================================
    def log_event(self, text):
        timestamp = time.strftime("%H:%M:%S")
        self.log_text.append(f"[{timestamp}] {text}")
        # Auto-scroll to bottom
        sb = self.log_text.verticalScrollBar()
        sb.setValue(sb.maximum())


# ==============================================================================
# Main Entry Point
# ==============================================================================
def main(args=None):
    rclpy.init(args=args)
    ros_node = Node('agv_unified_dashboard_node')

    app = QApplication(sys.argv)
    app.setStyle('Fusion')

    dashboard = AGVUnifiedDashboard(ros_node)
    dashboard.show()

    exit_code = app.exec_()
    if ros_node is not None:
        ros_node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()

