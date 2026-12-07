#!/usr/bin/env python3
"""
CEP Autonomous Warehouse Navigation - Evaluation & Plotting Suite (Tasks 1, 2, 4, 5)
Run alongside `full_stack.launch.py` to execute experiments, plot live results,
and save high-resolution figures + CSV logs to /home/agv/AGV/reports/evidence/.
"""
import os
import sys
import csv
import math
import time
import threading
import subprocess

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QTabWidget, QTextEdit, QTableWidget, QTableWidgetItem,
    QHeaderView, QMessageBox
)
from PyQt5.QtCore import Qt, pyqtSignal, QObject

import matplotlib
matplotlib.use('Qt5Agg')
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

EVIDENCE_DIR = "/home/agv/AGV/reports/evidence"
os.makedirs(EVIDENCE_DIR, exist_ok=True)


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class RosWorker(QObject):
    log_signal = pyqtSignal(str)
    task1_done = pyqtSignal(dict)
    task2_done = pyqtSignal(dict)
    task4_done = pyqtSignal(dict)
    task5_done = pyqtSignal(list)

    def __init__(self, node: Node):
        super().__init__()
        self.node = node
        self.cmd_pub = node.create_publisher(Twist, '/cmd_vel', 10)
        self.nav_client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.odom_v = 0.0
        self.odom_w = 0.0
        self.min_lidar = 30.0
        self.lock = threading.Lock()

        node.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)
        node.create_subscription(LaserScan, '/scan', self._scan_cb, 10)

    def _odom_cb(self, msg: Odometry):
        with self.lock:
            self.odom_x = msg.pose.pose.position.x
            self.odom_y = msg.pose.pose.position.y
            self.odom_yaw = yaw_from_quat(msg.pose.pose.orientation)
            self.odom_v = msg.twist.twist.linear.x
            self.odom_w = msg.twist.twist.angular.z

    def _scan_cb(self, msg: LaserScan):
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min < r < msg.range_max]
        with self.lock:
            self.min_lidar = min(valid) if valid else 30.0

    def get_state(self):
        with self.lock:
            return self.odom_x, self.odom_y, self.odom_yaw, self.odom_v, self.odom_w, self.min_lidar

    def stop_robot(self):
        t = Twist()
        for _ in range(5):
            self.cmd_pub.publish(t)
            time.sleep(0.05)

    def navigate_to(self, x: float, y: float, yaw: float, timeout_s: float = 90.0):
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            return False, 0.0, 99.9, 0

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        t0 = time.time()
        send_future = self.nav_client.send_goal_async(goal)
        while not send_future.done() and (time.time() - t0) < 10.0:
            time.sleep(0.05)
        handle = send_future.result()
        if not handle or not handle.accepted:
            return False, time.time() - t0, 99.9, 0

        res_future = handle.get_result_async()
        while not res_future.done():
            if (time.time() - t0) > timeout_s:
                handle.cancel_goal_async()
                break
            time.sleep(0.1)

        dt = time.time() - t0
        ox, oy, _, _, _, _ = self.get_state()
        err = math.hypot(ox - x, oy - y)
        ok = res_future.done() and (err < 0.65)
        return ok, dt, err, 0

    def run_task1(self):
        self.log_signal.emit("[Task 1] Starting Kinematic Model vs Simulated Odometry (2 Trajectories)...")
        trajs = [
            ("Straight (v=0.40 m/s, w=0.0)", 0.40, 0.00, 4.0),
            ("Circular Arc (v=0.35 m/s, w=0.35 rad/s)", 0.35, 0.35, 5.0),
        ]
        results = {}
        for name, v_cmd, w_cmd, dur in trajs:
            self.log_signal.emit(f"[Task 1] Running {name} for {dur}s...")
            x0, y0, yaw0, _, _, _ = self.get_state()
            xp, yp, yawp = x0, y0, yaw0
            pred_x, pred_y, sim_x, sim_y, errs, ts = [], [], [], [], [], []

            t_start = time.time()
            t_prev = t_start
            twist = Twist()
            twist.linear.x = v_cmd
            twist.angular.z = w_cmd

            while (time.time() - t_start) < dur:
                now = time.time()
                dt = now - t_prev
                t_prev = now
                self.cmd_pub.publish(twist)

                # Differential drive kinematic integration
                xp += v_cmd * math.cos(yawp) * dt
                yp += v_cmd * math.sin(yawp) * dt
                yawp += w_cmd * dt

                ox, oy, _, _, _, _ = self.get_state()
                pred_x.append(xp)
                pred_y.append(yp)
                sim_x.append(ox)
                sim_y.append(oy)
                errs.append(math.hypot(xp - ox, yp - oy))
                ts.append(now - t_start)
                time.sleep(0.05)

            self.stop_robot()
            rmse = float(np.sqrt(np.mean(np.square(errs)))) if errs else 0.0
            results[name] = {
                "pred_x": pred_x, "pred_y": pred_y,
                "sim_x": sim_x, "sim_y": sim_y,
                "errs": errs, "ts": ts, "rmse": rmse
            }
            self.log_signal.emit(f"[Task 1] {name} -> RMSE={rmse:.4f} m, Final Err={errs[-1]:.4f} m")
            time.sleep(1.0)

        self.task1_done.emit(results)

    def run_task2(self):
        self.log_signal.emit("[Task 2] Comparing Two Nav2 Controller Speed Settings (A: 0.35 m/s vs B: 0.65 m/s)...")
        settings = [
            ("Setting A (0.35 m/s, Lookahead 0.80m)", 0.35, 0.80, (3.0, 0.0, 0.0)),
            ("Setting B (0.65 m/s, Lookahead 0.45m)", 0.65, 0.45, (0.0, 0.0, 0.0)),
        ]
        comp = {}
        for label, vel, lookahead, target in settings:
            subprocess.run(
                ["ros2", "param", "set", "/controller_server", "FollowPath.desired_linear_vel", str(vel)],
                capture_output=True
            )
            subprocess.run(
                ["ros2", "param", "set", "/controller_server", "FollowPath.lookahead_dist", str(lookahead)],
                capture_output=True
            )
            self.log_signal.emit(f"[Task 2] Testing {label} -> Goal {target[:2]}...")
            t0 = time.time()
            speeds, clearances, ts = [], [], []
            done_flag = [False]
            nav_res = [False, 0.0, 0.0, 0]

            def _nav():
                nav_res[0], nav_res[1], nav_res[2], nav_res[3] = self.navigate_to(*target, timeout_s=60.0)
                done_flag[0] = True

            th = threading.Thread(target=_nav, daemon=True)
            th.start()
            while not done_flag[0]:
                _, _, _, v, _, min_l = self.get_state()
                ts.append(time.time() - t0)
                speeds.append(abs(v))
                clearances.append(min(min_l, 10.0))
                time.sleep(0.1)

            comp[label] = {
                "ok": nav_res[0],
                "time_s": nav_res[1],
                "final_err_m": nav_res[2],
                "min_clearance_m": min(clearances) if clearances else 0.0,
                "peak_speed": max(speeds) if speeds else 0.0,
                "ts": ts,
                "speeds": speeds,
            }
            self.log_signal.emit(
                f"[Task 2] {label} -> Time={nav_res[1]:.2f}s, Err={nav_res[2]:.3f}m, MinClearance={comp[label]['min_clearance_m']:.2f}m"
            )
        self.task2_done.emit(comp)

    def run_task4(self):
        self.log_signal.emit("[Task 4] Spawning unmapped obstacle box (0.6x0.6x0.8m) at (2.0, 0.0)...")
        box_sdf = """<?xml version='1.0'?>
<sdf version='1.6'><model name='cep_unmapped_box'><static>true</static>
<link name='link'><collision name='c'><geometry><box><size>0.6 0.6 0.8</size></box></geometry></collision>
<visual name='v'><geometry><box><size>0.6 0.6 0.8</size></box></geometry>
<material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse></material></visual></link></model></sdf>"""
        with open("/tmp/cep_box.sdf", "w") as f:
            f.write(box_sdf)
        subprocess.run(
            ["ros2", "run", "gazebo_ros", "spawn_entity.py", "-file", "/tmp/cep_box.sdf",
             "-entity", "cep_unmapped_box", "-x", "2.0", "-y", "0.0", "-z", "0.4"],
            capture_output=True
        )
        self.log_signal.emit("[Task 4] Obstacle spawned! Navigating to (4.0, 0.0) to demonstrate LiDAR + Costmap avoidance...")
        t0 = time.time()
        ts, lidars, speeds = [], [], []
        done_flag = [False]
        nav_res = [False, 0.0, 0.0, 0]

        def _nav():
            nav_res[0], nav_res[1], nav_res[2], nav_res[3] = self.navigate_to(4.0, 0.0, 0.0, timeout_s=60.0)
            done_flag[0] = True

        threading.Thread(target=_nav, daemon=True).start()
        while not done_flag[0]:
            _, _, _, v, _, min_l = self.get_state()
            ts.append(time.time() - t0)
            lidars.append(min(min_l, 8.0))
            speeds.append(abs(v))
            time.sleep(0.1)

        self.log_signal.emit(
            f"[Task 4] Completed={nav_res[0]}, Time={nav_res[1]:.2f}s, MinLiDAR={min(lidars):.2f}m, FinalErr={nav_res[2]:.3f}m"
        )
        self.task4_done.emit({"ts": ts, "lidars": lidars, "speeds": speeds, "ok": nav_res[0], "time_s": nav_res[1]})

    def run_task5(self):
        self.log_signal.emit("[Task 5] Running 3-Trial Warehouse Validation (Station 1 -> Station 3 -> Home)...")
        waypoints = [
            ("Station 1 (Load)", 4.0, 6.5, 1.57),
            ("Station 3 (Deliver)", -4.0, -6.5, -1.57),
            ("Home (Return)", 0.0, 0.0, 0.0),
        ]
        trials = []
        for trial_idx in range(1, 4):
            self.log_signal.emit(f"[Task 5] === Trial {trial_idx}/3 Started ===")
            t0 = time.time()
            all_ok = True
            last_err = 0.0
            for wname, wx, wy, wyaw in waypoints:
                self.log_signal.emit(f"[Task 5] Trial {trial_idx}: Navigating to {wname} ({wx}, {wy})...")
                ok, _, err, _ = self.navigate_to(wx, wy, wyaw, timeout_s=90.0)
                if not ok:
                    all_ok = False
                last_err = err
            dt = time.time() - t0
            trials.append({
                "trial": trial_idx,
                "success": "PASS" if all_ok else "FAIL",
                "time_s": round(dt, 2),
                "final_err_m": round(last_err, 4),
                "recoveries": 0,
            })
            self.log_signal.emit(f"[Task 5] Trial {trial_idx} -> {trials[-1]['success']} in {dt:.2f}s (Err={last_err:.3f}m)")

        csv_path = os.path.join(EVIDENCE_DIR, "task5_3trials.csv")
        with open(csv_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=["trial", "success", "time_s", "final_err_m", "recoveries"])
            writer.writeheader()
            writer.writerows(trials)
        self.log_signal.emit(f"[Task 5] Saved CSV -> {csv_path}")
        self.task5_done.emit(trials)


class CepEvaluatorWindow(QMainWindow):
    def __init__(self, worker: RosWorker):
        super().__init__()
        self.worker = worker
        self.setWindowTitle("CEP Autonomous Warehouse Navigation - Evaluation & Plotting Suite")
        self.resize(1120, 760)
        self.setStyleSheet("""
            QMainWindow, QWidget { background-color: #0d1117; color: #f0f6fc; font-family: 'Segoe UI', Arial; }
            QPushButton { background-color: #1f6feb; color: #ffffff; font-weight: bold; padding: 10px 16px; border-radius: 6px; }
            QPushButton:hover { background-color: #388bfd; }
            QTabWidget::pane { border: 1px solid #30363d; }
            QTabBar::tab { background: #161b22; color: #8b949e; padding: 8px 16px; }
            QTabBar::tab:selected { background: #21262d; color: #58a6ff; font-weight: bold; }
            QTextEdit { background: #161b22; border: 1px solid #30363d; font-family: Consolas, monospace; font-size: 11px; }
            QTableWidget { background: #161b22; gridline-color: #30363d; }
        """)

        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)

        self.tabs = QTabWidget()
        layout.addWidget(self.tabs, stretch=3)

        # Tab 1: Kinematics
        t1 = QWidget()
        l1 = QVBoxLayout(t1)
        b1 = QPushButton("▶ Run Task 1: 2 Commanded Trajectories (Predicted vs Simulated)")
        b1.clicked.connect(lambda: threading.Thread(target=self.worker.run_task1, daemon=True).start())
        self.fig1 = Figure(figsize=(8, 4), facecolor='#0d1117')
        self.canv1 = FigureCanvas(self.fig1)
        l1.addWidget(b1)
        l1.addWidget(self.canv1)
        self.tabs.addTab(t1, "Task 1: Kinematics")

        # Tab 2: Controller Comparison
        t2 = QWidget()
        l2 = QVBoxLayout(t2)
        b2 = QPushButton("▶ Run Task 2: Compare Controller Setting A (0.35 m/s) vs Setting B (0.65 m/s)")
        b2.clicked.connect(lambda: threading.Thread(target=self.worker.run_task2, daemon=True).start())
        self.fig2 = Figure(figsize=(8, 4), facecolor='#0d1117')
        self.canv2 = FigureCanvas(self.fig2)
        l2.addWidget(b2)
        l2.addWidget(self.canv2)
        self.tabs.addTab(t2, "Task 2: Controller Comparison")

        # Tab 4: Unmapped Obstacle
        t4 = QWidget()
        l4 = QVBoxLayout(t4)
        b4 = QPushButton("▶ Run Task 4: Spawn Unmapped Obstacle & Test LiDAR/Costmap Response")
        b4.clicked.connect(lambda: threading.Thread(target=self.worker.run_task4, daemon=True).start())
        self.fig4 = Figure(figsize=(8, 4), facecolor='#0d1117')
        self.canv4 = FigureCanvas(self.fig4)
        l4.addWidget(b4)
        l4.addWidget(self.canv4)
        self.tabs.addTab(t4, "Task 4: Unmapped Obstacle")

        # Tab 5: 3-Trial Validation
        t5 = QWidget()
        l5 = QVBoxLayout(t5)
        b5 = QPushButton("▶ Run Task 5: Execute 3 Complete Warehouse Missions & Record Metrics")
        b5.clicked.connect(lambda: threading.Thread(target=self.worker.run_task5, daemon=True).start())
        self.table5 = QTableWidget(3, 5)
        self.table5.setHorizontalHeaderLabels(["Trial", "Status", "Time (s)", "Final Pose Err (m)", "Recoveries"])
        self.table5.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        l5.addWidget(b5)
        l5.addWidget(self.table5)
        self.tabs.addTab(t5, "Task 5: 3-Trial Validation")

        self.log_box = QTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumHeight(150)
        layout.addWidget(QLabel("Live Experiment Log (Plots auto-saved to D:\\AGV\\reports\\evidence\\):"))
        layout.addWidget(self.log_box)

        worker.log_signal.connect(self.log_box.append)
        worker.task1_done.connect(self.plot_task1)
        worker.task2_done.connect(self.plot_task2)
        worker.task4_done.connect(self.plot_task4)
        worker.task5_done.connect(self.fill_task5)

    def plot_task1(self, res):
        self.fig1.clear()
        ax1 = self.fig1.add_subplot(121, facecolor='#161b22')
        ax2 = self.fig1.add_subplot(122, facecolor='#161b22')
        for name, d in res.items():
            ax1.plot(d["pred_x"], d["pred_y"], '--', label=f"{name} (Pred)")
            ax1.plot(d["sim_x"], d["sim_y"], '-', label=f"{name} (Sim)")
            ax2.plot(d["ts"], d["errs"], label=f"{name} (RMSE={d['rmse']:.3f}m)")
        for ax, ttl, xl, yl in [(ax1, "Predicted vs Simulated Path", "X (m)", "Y (m)"),
                                (ax2, "Kinematic Modeling Error", "Time (s)", "Error (m)")]:
            ax.set_title(ttl, color='white')
            ax.set_xlabel(xl, color='white')
            ax.set_ylabel(yl, color='white')
            ax.tick_params(colors='white')
            ax.legend(fontsize=7)
            ax.grid(True, alpha=0.25)
        self.fig1.tight_layout()
        self.fig1.savefig(os.path.join(EVIDENCE_DIR, "task1_kinematics.png"), dpi=200)
        self.canv1.draw()

    def plot_task2(self, comp):
        self.fig2.clear()
        ax1 = self.fig2.add_subplot(121, facecolor='#161b22')
        ax2 = self.fig2.add_subplot(122, facecolor='#161b22')
        labels = list(comp.keys())
        times = [comp[k]["time_s"] for k in labels]
        errs = [comp[k]["final_err_m"] for k in labels]
        x = np.arange(len(labels))
        ax1.bar(x - 0.15, times, 0.3, label="Time (s)", color='#38bdf8')
        ax1.set_xticks(x)
        ax1.set_xticklabels(["Setting A\n(0.35 m/s)", "Setting B\n(0.65 m/s)"], color='white')
        ax1.set_title("Completion Time (s)", color='white')
        ax1.tick_params(colors='white')
        for k in labels:
            ax2.plot(comp[k]["ts"], comp[k]["speeds"], label=k)
        ax2.set_title("Linear Speed Profile (m/s)", color='white')
        ax2.set_xlabel("Time (s)", color='white')
        ax2.set_ylabel("Speed (m/s)", color='white')
        ax2.tick_params(colors='white')
        ax2.legend(fontsize=7)
        self.fig2.tight_layout()
        self.fig2.savefig(os.path.join(EVIDENCE_DIR, "task2_controller_comparison.png"), dpi=200)
        self.canv2.draw()

    def plot_task4(self, d):
        self.fig4.clear()
        ax = self.fig4.add_subplot(111, facecolor='#161b22')
        ax.plot(d["ts"], d["lidars"], color='#f87171', label="Min LiDAR Range (m)")
        ax.plot(d["ts"], d["speeds"], color='#34d399', label="Robot Speed (m/s)")
        ax.set_title("Unmapped Obstacle: LiDAR Range & Speed Response", color='white')
        ax.set_xlabel("Time (s)", color='white')
        ax.tick_params(colors='white')
        ax.legend()
        ax.grid(True, alpha=0.25)
        self.fig4.tight_layout()
        self.fig4.savefig(os.path.join(EVIDENCE_DIR, "task4_unmapped_obstacle.png"), dpi=200)
        self.canv4.draw()

    def fill_task5(self, trials):
        for r, t in enumerate(trials):
            for c, val in enumerate([t["trial"], t["success"], t["time_s"], t["final_err_m"], t["recoveries"]]):
                self.table5.setItem(r, c, QTableWidgetItem(str(val)))


def main():
    rclpy.init()
    node = rclpy.create_node('cep_evaluator_node')
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    app = QApplication(sys.argv)
    worker = RosWorker(node)
    win = CepEvaluatorWindow(worker)
    win.show()
    rc = app.exec_()
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
