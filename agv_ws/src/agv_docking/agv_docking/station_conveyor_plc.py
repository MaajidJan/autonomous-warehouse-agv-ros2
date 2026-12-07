#!/usr/bin/env python3
"""
Research-Backed Multi-AGV Zone-Reservation Traffic Manager & 8-Stage AS/RS Crane PLC:
  1. Directed One-Way Warehouse Traffic Ring:
     - Loaded Southbound Express Lane (x = +0.85)
     - Empty Northbound Return Lane  (x = -2.20)
     Eliminates head-on single-aisle deadlocks structurally.
  2. Mutual-Exclusion Zone Reservation Table (INBOUND_PORT, OUTBOUND_PORT):
     Priority rule: Loaded AGV > Earlier Wait Timestamp (anti-starvation) > ID Tie-Breaker (AGV1 > AGV2 > AGV3).
     Waiting shuttles hold at staging points until lock is released.
  3. Forward Safety Cone Proximity Yielding (1.45 m):
     Prevents rear-end or intersection collisions between AGV-1, AGV-2, and AGV-3.
  4. Accurate 8-Stage Orthogonal AS/RS High-Bay Stacker Crane:
     ALIGN_X -> ALIGN_Z -> EXTEND_SHELF -> LIFT_OFF_BEAM -> RETRACT_SHELF ->
     TRAVEL_CONVEYOR -> EXTEND_CONVEYOR -> RETRACT_HOME (zero rack beam clipping).
"""
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Int32
from geometry_msgs.msg import Pose2D
from gazebo_msgs.msg import ModelStates, EntityState
from gazebo_msgs.srv import SetEntityState

INBOUND_DOCK_XY = (3.85, 6.50)
OUTBOUND_DOCK_XY = (-3.85, -6.50)
INBOUND_SLOTS_X = [5.05, 6.15, 7.25]
INBOUND_Y = 6.50
OUTBOUND_ENTRY_X = -5.05
OUTBOUND_DISPATCH_X = -7.35
OUTBOUND_Y = -6.50
ROLLER_Z = 0.34
DOCK_TOLERANCE_M = 1.05
TRANSFER_DURATION_S = 1.5
BELT_SPEED_MPS = 0.90

SHELF_SLOTS = [
    (3.00, 3.60, 1.72),
    (5.00, 3.60, 2.72),
]

# Directed One-Way Traffic Ring Waypoints
LANE_NORTH_RETURN_X = -2.20
LANE_SOUTH_LOADED_X = 0.85

ROBOT_PRIORITY = {"AGV1": 1, "AGV2": 2, "AGV3": 3}


class ZoneReservationManager:
    """Mutex reservation table for shared conveyor ports with anti-starvation priority."""
    def __init__(self):
        self.owners = {"INBOUND_PORT": None, "OUTBOUND_PORT": None}
        self.waiters = {"INBOUND_PORT": {}, "OUTBOUND_PORT": {}}  # robot -> (req_time, is_loaded)

    def acquire(self, zone: str, robot: str, is_loaded: bool) -> bool:
        if self.owners[zone] == robot:
            self.waiters[zone].pop(robot, None)
            return True
        if robot not in self.waiters[zone]:
            self.waiters[zone][robot] = (time.time(), is_loaded)
        else:
            req_t, _ = self.waiters[zone][robot]
            self.waiters[zone][robot] = (req_t, is_loaded)

        if self.owners[zone] is None:
            # Select highest-priority waiter: Loaded > Earlier Arrival > Robot ID
            winner = min(
                self.waiters[zone].keys(),
                key=lambda r: (0 if self.waiters[zone][r][1] else 1, self.waiters[zone][r][0], ROBOT_PRIORITY.get(r, 99))
            )
            if winner == robot:
                self.owners[zone] = robot
                self.waiters[zone].pop(robot, None)
                return True
        return False

    def release(self, zone: str, robot: str):
        if self.owners[zone] == robot:
            self.owners[zone] = None
        self.waiters[zone].pop(robot, None)

    def force_owner(self, zone: str, robot: str):
        if self.owners[zone] is None:
            self.owners[zone] = robot

    def summary(self) -> str:
        in_o = self.owners["INBOUND_PORT"] or "FREE"
        out_o = self.owners["OUTBOUND_PORT"] or "FREE"
        return f"INBOUND:{in_o} | OUTBOUND:{out_o}"


class FleetShuttle:
    def __init__(self, robot_id: str, model_name: str, home_xy: tuple, speed: float = 0.95):
        self.id = robot_id
        self.model = model_name
        self.home_xy = home_xy
        self.x, self.y, self.yaw = home_xy[0], home_xy[1], 0.0
        self.speed = speed
        self.mode = "IDLE"      # IDLE, AUTO_LOOP, GOING_HOME
        self.phase = "IDLE"     # TO_IN_STAGE, WAIT_IN_LOCK, DOCK_IN, PICKING, TO_OUT_STAGE, WAIT_OUT_LOCK, DOCK_OUT, DROPPING, RETURNING
        self.paused = False
        self.waypoints = []
        self.wp_idx = 0
        self.pallet = None
        self.status_text = "IDLE"


class StationConveyorPLC(Node):
    def __init__(self):
        super().__init__('station_conveyor_plc')
        self.set_state_cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        self.traffic = ZoneReservationManager()

        # AGV-1 live pose from Gazebo
        self.agv1_x, self.agv1_y, self.agv1_yaw = 0.0, 0.0, 0.0
        self.has_agv1 = False
        self.agv1_pallet = None

        # Autonomous Fleet Shuttles (AGV-2 Cyan & AGV-3 Purple)
        self.shuttles = {
            "AGV2": FleetShuttle("AGV2", "agv_2_shuttle", (-2.20, -1.40), speed=0.95),
            "AGV3": FleetShuttle("AGV3", "agv_3_shuttle", (-2.20, 1.40), speed=0.90),
        }

        # 4 Pallets: 2 on Inbound Conveyor, 2 on High-Bay Shelf for 8-Stage AS/RS Crane
        self.pallets = [
            {"name": "transfer_pallet_1", "state": "INBOUND", "slot": 0, "x": 5.05, "y": INBOUND_Y, "z": ROLLER_Z},
            {"name": "transfer_pallet_2", "state": "INBOUND", "slot": 1, "x": 6.15, "y": INBOUND_Y, "z": ROLLER_Z},
            {"name": "transfer_pallet_3", "state": "SHELF",   "slot": 0, "x": 3.00, "y": 3.60,      "z": 1.72},
            {"name": "transfer_pallet_4", "state": "SHELF",   "slot": 1, "x": 5.00, "y": 3.60,      "z": 2.72},
        ]
        self.transfer_active = None
        self.completed_count = 0

        # 8-Stage Orthogonal AS/RS High-Bay Stacker Crane
        self.crane_x = 7.25
        self.crane_y = 4.85
        self.crane_z = 1.20
        self.crane_auto = True
        self.crane_state = "IDLE"
        self.crane_pallet = None
        self.crane_target_z = 1.20

        # Subscriptions
        self.create_subscription(ModelStates, '/gazebo/model_states', self._model_states_cb, 10)
        self.create_subscription(String, '/agv/cargo_cmd', self._agv1_cmd_cb, 10)
        self.create_subscription(String, '/asrs/cmd', self._asrs_cmd_cb, 10)
        self.create_subscription(String, '/agv2/cmd', lambda m: self._fleet_cmd_cb("AGV2", m), 10)
        self.create_subscription(String, '/agv3/cmd', lambda m: self._fleet_cmd_cb("AGV3", m), 10)
        self.create_subscription(String, '/fleet/cmd', lambda m: self._fleet_cmd_cb("ALL", m), 10)

        # Publishers
        self.cargo_status_pub = self.create_publisher(String, '/agv/cargo_status', 10)
        self.payload_mass_pub = self.create_publisher(Float32, '/agv/payload_mass', 10)
        self.lift_height_pub = self.create_publisher(Float32, '/agv/lift_height', 10)
        self.inbound_state_pub = self.create_publisher(String, '/station/inbound/state', 10)
        self.outbound_state_pub = self.create_publisher(String, '/station/outbound/state', 10)
        self.asrs_state_pub = self.create_publisher(String, '/asrs/state', 10)
        self.asrs_pose_pub = self.create_publisher(Pose2D, '/asrs/pose', 10)
        self.agv2_state_pub = self.create_publisher(String, '/agv2/state', 10)
        self.agv2_pose_pub = self.create_publisher(Pose2D, '/agv2/pose', 10)
        self.agv3_state_pub = self.create_publisher(String, '/agv3/state', 10)
        self.agv3_pose_pub = self.create_publisher(Pose2D, '/agv3/pose', 10)
        self.traffic_zones_pub = self.create_publisher(String, '/fleet/traffic_zones', 10)
        self.completed_pub = self.create_publisher(Int32, '/wms/completed_pallets', 10)

        self.create_timer(0.05, self._plc_tick)
        self.get_logger().info("Zone-Reservation 3-AGV Traffic Manager & 8-Stage AS/RS Crane PLC Ready.")

    def _model_states_cb(self, msg: ModelStates):
        for i, name in enumerate(msg.name):
            if name == 'warehouse_agv':
                p = msg.pose[i].position
                q = msg.pose[i].orientation
                self.agv1_x = p.x
                self.agv1_y = p.y
                self.agv1_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.has_agv1 = True
                break

    def _set_entity(self, name: str, x: float, y: float, z: float, yaw: float = 0.0):
        if not self.set_state_cli.service_is_ready():
            return
        req = SetEntityState.Request()
        st = EntityState()
        st.name = name
        st.reference_frame = 'world'
        st.pose.position.x = float(x)
        st.pose.position.y = float(y)
        st.pose.position.z = float(z)
        st.pose.orientation.z = math.sin(yaw / 2.0)
        st.pose.orientation.w = math.cos(yaw / 2.0)
        req.state = st
        self.set_state_cli.call_async(req)

    def _agv1_cmd_cb(self, msg: String):
        cmd = msg.data.strip().upper()
        if cmd in ("LOAD", "TRANSFER_TO_AGV", "CONFIRM_LIFT"):
            self._start_transfer("AGV1", "IN")
        elif cmd in ("UNLOAD", "TRANSFER_TO_OUTBOUND", "CONFIRM_DROP"):
            self._start_transfer("AGV1", "OUT")

    def _asrs_cmd_cb(self, msg: String):
        cmd = msg.data.strip().upper()
        if cmd == "RETRIEVE_NEXT":
            self._trigger_crane_retrieve()
        elif cmd == "AUTO_ON":
            self.crane_auto = True
        elif cmd == "AUTO_OFF":
            self.crane_auto = False

    def _fleet_cmd_cb(self, target: str, msg: String):
        cmd = msg.data.strip().upper()
        targets = list(self.shuttles.values()) if target == "ALL" else [self.shuttles[target]]
        for sh in targets:
            if cmd in ("START_LOOP", "START"):
                sh.paused = False
                sh.mode = "AUTO_LOOP"
                if sh.phase == "IDLE":
                    sh.phase = "TO_IN_STAGE"
                    sh.waypoints = [(LANE_NORTH_RETURN_X, sh.y), (LANE_NORTH_RETURN_X, 6.50), (1.80, 6.50)]
                    sh.wp_idx = 0
            elif cmd == "PAUSE":
                sh.paused = not sh.paused
            elif cmd == "HOME":
                sh.paused = False
                sh.mode = "GOING_HOME"
                self.traffic.release("INBOUND_PORT", sh.id)
                self.traffic.release("OUTBOUND_PORT", sh.id)
                sh.phase = "RETURNING"
                sh.waypoints = [(LANE_NORTH_RETURN_X, sh.y), sh.home_xy]
                sh.wp_idx = 0

    def _get_robot_pose(self, robot: str):
        if robot == "AGV1":
            return self.agv1_x, self.agv1_y, self.agv1_yaw
        sh = self.shuttles[robot]
        return sh.x, sh.y, sh.yaw

    def _start_transfer(self, robot: str, mode: str) -> bool:
        if self.transfer_active is not None:
            return False
        rx, ry, _ = self._get_robot_pose(robot)
        carried = self.agv1_pallet if robot == "AGV1" else self.shuttles[robot].pallet

        if mode == "IN":
            if carried is not None:
                return False
            if math.hypot(rx - INBOUND_DOCK_XY[0], ry - INBOUND_DOCK_XY[1]) > DOCK_TOLERANCE_M:
                return False
            front = next((p for p in self.pallets if p["state"] == "INBOUND" and p["slot"] == 0 and abs(p["x"] - INBOUND_SLOTS_X[0]) < 0.15), None)
            if front is None:
                return False
            front["state"] = "TRANSFERRING_IN"
            self.transfer_active = {"pallet": front, "robot": robot, "mode": "IN", "t0": time.time(), "start_xy": (front["x"], front["y"])}
            return True
        else:
            if carried is None:
                return False
            if math.hypot(rx - OUTBOUND_DOCK_XY[0], ry - OUTBOUND_DOCK_XY[1]) > DOCK_TOLERANCE_M:
                return False
            if robot == "AGV1":
                self.agv1_pallet = None
            else:
                self.shuttles[robot].pallet = None
            carried["state"] = "TRANSFERRING_OUT"
            self.transfer_active = {"pallet": carried, "robot": robot, "mode": "OUT", "t0": time.time(), "start_xy": (rx, ry)}
            return True

    def _advance_inbound_queue(self):
        inbound = [p for p in self.pallets if p["state"] == "INBOUND"]
        inbound.sort(key=lambda p: p["x"])
        for idx, p in enumerate(inbound):
            p["slot"] = idx

    def _trigger_crane_retrieve(self):
        if self.crane_state != "IDLE":
            return
        if sum(1 for p in self.pallets if p["state"] == "INBOUND") >= 3:
            return
        shelf_pal = next((p for p in self.pallets if p["state"] == "SHELF"), None)
        if shelf_pal is None:
            return
        self.crane_pallet = shelf_pal
        self.crane_target_z = shelf_pal["z"]
        self.crane_state = "ALIGN_X"
        self.get_logger().info(f"[AS/RS 8-STAGE] Aligning X={shelf_pal['x']:.2f}m, Z={shelf_pal['z']:.2f}m for {shelf_pal['name']}")

    def _step_crane_8stage(self, dt: float):
        if self.crane_state == "IDLE":
            if self.crane_auto and sum(1 for p in self.pallets if p["state"] == "INBOUND") < 2:
                self._trigger_crane_retrieve()
            return

        pal = self.crane_pallet
        if pal is None:
            self.crane_state = "IDLE"
            return

        def step_axis(cur, tgt, spd):
            d = tgt - cur
            if abs(d) <= spd * dt:
                return tgt, True
            return cur + math.copysign(spd * dt, d), False

        # Strict orthogonal 8-stage AS/RS kinematics (zero diagonal rack beam clipping!)
        if self.crane_state == "ALIGN_X":
            self.crane_x, ok = step_axis(self.crane_x, pal["x"], 2.4)
            if ok:
                self.crane_state = "ALIGN_Z"
        elif self.crane_state == "ALIGN_Z":
            self.crane_z, ok = step_axis(self.crane_z, self.crane_target_z - 0.04, 1.5)
            if ok:
                self.crane_state = "EXTEND_SHELF"
        elif self.crane_state == "EXTEND_SHELF":
            self.crane_y, ok = step_axis(self.crane_y, 3.60, 1.3)
            if ok:
                pal["state"] = "CRANE_CARRIED"
                self.crane_state = "LIFT_OFF_BEAM"
        elif self.crane_state == "LIFT_OFF_BEAM":
            self.crane_z, ok = step_axis(self.crane_z, self.crane_target_z + 0.10, 0.8)
            pal["z"] = self.crane_z + 0.04
            self._set_entity(pal["name"], pal["x"], pal["y"], pal["z"], 0.0)
            if ok:
                self.crane_state = "RETRACT_SHELF"
        elif self.crane_state == "RETRACT_SHELF":
            self.crane_y, ok = step_axis(self.crane_y, 4.85, 1.3)
            pal["y"] = self.crane_y
            self._set_entity(pal["name"], pal["x"], pal["y"], pal["z"], 0.0)
            if ok:
                self.crane_state = "TRAVEL_CONVEYOR"
        elif self.crane_state == "TRAVEL_CONVEYOR":
            self.crane_x, okx = step_axis(self.crane_x, INBOUND_SLOTS_X[-1], 2.4)
            self.crane_z, okz = step_axis(self.crane_z, ROLLER_Z + 0.10, 1.5)
            pal["x"], pal["y"], pal["z"] = self.crane_x, self.crane_y, self.crane_z
            self._set_entity(pal["name"], pal["x"], pal["y"], pal["z"], 0.0)
            if okx and okz:
                self.crane_state = "EXTEND_CONVEYOR"
        elif self.crane_state == "EXTEND_CONVEYOR":
            self.crane_y, oky = step_axis(self.crane_y, INBOUND_Y, 1.3)
            if oky:
                self.crane_z, okz = step_axis(self.crane_z, ROLLER_Z, 0.8)
            else:
                okz = False
            pal["x"], pal["y"], pal["z"] = self.crane_x, self.crane_y, self.crane_z
            self._set_entity(pal["name"], pal["x"], pal["y"], pal["z"], 0.0)
            if oky and okz:
                pal["state"] = "INBOUND"
                pal["x"], pal["y"], pal["z"] = INBOUND_SLOTS_X[-1], INBOUND_Y, ROLLER_Z
                self._set_entity(pal["name"], pal["x"], pal["y"], pal["z"], 0.0)
                self._advance_inbound_queue()
                self.crane_pallet = None
                self.crane_state = "RETRACT_HOME"
        elif self.crane_state == "RETRACT_HOME":
            self.crane_y, oky = step_axis(self.crane_y, 4.85, 1.5)
            self.crane_z, okz = step_axis(self.crane_z, 1.20, 1.4)
            if oky and okz:
                self.crane_state = "IDLE"

        self._set_entity("asrs_crane_mast", self.crane_x, 4.55, 0.0, 0.0)
        self._set_entity("asrs_crane_carriage", self.crane_x, self.crane_y, self.crane_z, 0.0)

    def _check_forward_peer_collision(self, sh: FleetShuttle, tx: float, ty: float) -> str:
        """Forward 1.45m safety cone check against ALL peer AGVs (AGV-1, AGV-2, AGV-3)."""
        dx_t, dy_t = tx - sh.x, ty - sh.y
        norm = max(1e-4, math.hypot(dx_t, dy_t))
        ux, uy = dx_t / norm, dy_t / norm

        peers = [("AGV1", self.agv1_x, self.agv1_y)] if self.has_agv1 else []
        for oid, other in self.shuttles.items():
            if oid != sh.id:
                peers.append((oid, other.x, other.y))

        for pid, px, py in peers:
            vx, vy = px - sh.x, py - sh.y
            dist = math.hypot(vx, vy)
            if dist < 1.45:
                fwd_proj = (vx * ux + vy * uy) / max(1e-4, dist)
                if fwd_proj > 0.25 or dist < 0.95:
                    return pid
        return ""

    def _step_shuttle(self, sh: FleetShuttle, dt: float):
        if sh.paused:
            sh.status_text = "PAUSED"
            return
        if sh.mode == "IDLE":
            sh.status_text = "IDLE"
            return

        # 1. Waypoint following with forward safety cone yielding
        if sh.phase in ("TO_IN_STAGE", "DOCK_IN", "TO_OUT_STAGE", "DOCK_OUT", "RETURNING"):
            if sh.wp_idx < len(sh.waypoints):
                tx, ty = sh.waypoints[sh.wp_idx]
                blocker = self._check_forward_peer_collision(sh, tx, ty)
                if blocker:
                    sh.status_text = f"YIELDING_TO_{blocker}"
                    return
                dx, dy = tx - sh.x, ty - sh.y
                dist = math.hypot(dx, dy)
                if dist < 0.08:
                    sh.x, sh.y = tx, ty
                    sh.wp_idx += 1
                else:
                    sh.yaw = math.atan2(dy, dx)
                    step = min(dist, sh.speed * dt)
                    sh.x += step * math.cos(sh.yaw)
                    sh.y += step * math.sin(sh.yaw)
                self._set_entity(sh.model, sh.x, sh.y, 0.0, sh.yaw)
                sh.status_text = sh.phase
                return

            # Reached end of current leg
            if sh.phase == "TO_IN_STAGE":
                sh.phase = "WAIT_IN_LOCK"
            elif sh.phase == "DOCK_IN":
                sh.yaw = 0.0
                self._set_entity(sh.model, sh.x, sh.y, 0.0, 0.0)
                if self._start_transfer(sh.id, "IN"):
                    sh.phase = "PICKING"
                    sh.status_text = "PICKING_PALLET"
                else:
                    sh.status_text = "WAIT_CONVEYOR_PALLET"
            elif sh.phase == "TO_OUT_STAGE":
                sh.phase = "WAIT_OUT_LOCK"
            elif sh.phase == "DOCK_OUT":
                sh.yaw = math.pi
                self._set_entity(sh.model, sh.x, sh.y, 0.0, math.pi)
                if self._start_transfer(sh.id, "OUT"):
                    sh.phase = "DROPPING"
                    sh.status_text = "DROPPING_PALLET"
                else:
                    sh.status_text = "WAIT_OUTBOUND_CLEAR"
            elif sh.phase == "RETURNING":
                sh.mode = "IDLE"
                sh.phase = "IDLE"
                sh.status_text = "IDLE"

        # 2. Zone-Lock Waiting States (Priority Queue: Loaded > Wait Time > ID)
        elif sh.phase == "WAIT_IN_LOCK":
            if self.traffic.acquire("INBOUND_PORT", sh.id, is_loaded=False):
                sh.phase = "DOCK_IN"
                sh.waypoints = [INBOUND_DOCK_XY]
                sh.wp_idx = 0
                sh.status_text = "LOCKED_INBOUND"
            else:
                sh.status_text = f"QUEUED_INBOUND (Lock:{self.traffic.owners['INBOUND_PORT']})"

        elif sh.phase == "PICKING":
            if sh.pallet is not None:
                self.traffic.release("INBOUND_PORT", sh.id)
                sh.phase = "TO_OUT_STAGE"
                # Directed One-Way Loaded Southbound Highway (x = +0.85)
                sh.waypoints = [(LANE_SOUTH_LOADED_X, 6.50), (LANE_SOUTH_LOADED_X, -6.50), (-1.80, -6.50)]
                sh.wp_idx = 0
                sh.status_text = "TRANSPORT_LOADED"

        elif sh.phase == "WAIT_OUT_LOCK":
            if self.traffic.acquire("OUTBOUND_PORT", sh.id, is_loaded=True):
                sh.phase = "DOCK_OUT"
                sh.waypoints = [OUTBOUND_DOCK_XY]
                sh.wp_idx = 0
                sh.status_text = "LOCKED_OUTBOUND"
            else:
                sh.status_text = f"QUEUED_OUTBOUND (Lock:{self.traffic.owners['OUTBOUND_PORT']})"

        elif sh.phase == "DROPPING":
            if sh.pallet is None and self.transfer_active is None:
                self.traffic.release("OUTBOUND_PORT", sh.id)
                if sh.mode == "AUTO_LOOP":
                    sh.phase = "TO_IN_STAGE"
                    # Directed One-Way Empty Northbound Return Highway (x = -2.20)
                    sh.waypoints = [(LANE_NORTH_RETURN_X, -6.50), (LANE_NORTH_RETURN_X, 6.50), (1.80, 6.50)]
                    sh.wp_idx = 0
                    sh.status_text = "RETURN_EMPTY"
                else:
                    sh.phase = "RETURNING"
                    sh.waypoints = [(LANE_NORTH_RETURN_X, -6.50), sh.home_xy]
                    sh.wp_idx = 0

    def _plc_tick(self):
        dt = 0.05

        # Auto-reserve/release ports for Nav2 AGV-1 based on physical proximity
        if self.has_agv1:
            if math.hypot(self.agv1_x - INBOUND_DOCK_XY[0], self.agv1_y - INBOUND_DOCK_XY[1]) < 1.35:
                self.traffic.force_owner("INBOUND_PORT", "AGV1")
            elif self.traffic.owners["INBOUND_PORT"] == "AGV1":
                self.traffic.release("INBOUND_PORT", "AGV1")

            if math.hypot(self.agv1_x - OUTBOUND_DOCK_XY[0], self.agv1_y - OUTBOUND_DOCK_XY[1]) < 1.35:
                self.traffic.force_owner("OUTBOUND_PORT", "AGV1")
            elif self.traffic.owners["OUTBOUND_PORT"] == "AGV1":
                self.traffic.release("OUTBOUND_PORT", "AGV1")

        # 1. Active conveyor <-> AGV roller transfer animation
        if self.transfer_active is not None:
            tr = self.transfer_active
            pal = tr["pallet"]
            alpha = min(1.0, (time.time() - tr["t0"]) / TRANSFER_DURATION_S)
            sx, sy = tr["start_xy"]
            rx, ry, ryaw = self._get_robot_pose(tr["robot"])
            if tr["mode"] == "IN":
                ex, ey, yaw = rx, ry, ryaw * alpha
            else:
                ex, ey, yaw = OUTBOUND_ENTRY_X, OUTBOUND_Y, ryaw * (1.0 - alpha)
            pal["x"] = sx + (ex - sx) * alpha
            pal["y"] = sy + (ey - sy) * alpha
            pal["z"] = ROLLER_Z
            self._set_entity(pal["name"], pal["x"], pal["y"], pal["z"], yaw)

            if alpha >= 1.0:
                self.transfer_active = None
                if tr["mode"] == "IN":
                    pal["state"] = f"CARRIED_{tr['robot']}"
                    if tr["robot"] == "AGV1":
                        self.agv1_pallet = pal
                    else:
                        self.shuttles[tr["robot"]].pallet = pal
                    self._advance_inbound_queue()
                else:
                    pal["state"] = "OUTBOUND_BELT"
                    self.completed_count += 1

        # 2. Keep carried pallets locked on AGV-1, AGV-2, AGV-3 decks
        if self.agv1_pallet is not None and self.has_agv1:
            p = self.agv1_pallet
            p["x"], p["y"], p["z"] = self.agv1_x, self.agv1_y, ROLLER_Z
            self._set_entity(p["name"], p["x"], p["y"], p["z"], self.agv1_yaw)
        for sh in self.shuttles.values():
            if sh.pallet is not None:
                p = sh.pallet
                p["x"], p["y"], p["z"] = sh.x, sh.y, ROLLER_Z
                self._set_entity(p["name"], p["x"], p["y"], p["z"], sh.yaw)

        # 3. Advance Inbound & Outbound Conveyor belts
        for p in self.pallets:
            if p["state"] == "INBOUND":
                target_x = INBOUND_SLOTS_X[min(p["slot"], len(INBOUND_SLOTS_X) - 1)]
                if abs(p["x"] - target_x) > 0.01:
                    step = min(abs(p["x"] - target_x), BELT_SPEED_MPS * dt)
                    p["x"] += -step if p["x"] > target_x else step
                    self._set_entity(p["name"], p["x"], INBOUND_Y, ROLLER_Z, 0.0)
            elif p["state"] == "OUTBOUND_BELT":
                if p["x"] > OUTBOUND_DISPATCH_X:
                    p["x"] = max(OUTBOUND_DISPATCH_X, p["x"] - BELT_SPEED_MPS * dt)
                    self._set_entity(p["name"], p["x"], OUTBOUND_Y, ROLLER_Z, 0.0)
                else:
                    used = {q["slot"] for q in self.pallets if q["state"] == "SHELF"}
                    slot = 0 if 0 not in used else 1
                    sx, sy, sz = SHELF_SLOTS[slot]
                    p["state"], p["slot"] = "SHELF", slot
                    p["x"], p["y"], p["z"] = sx, sy, sz
                    self._set_entity(p["name"], sx, sy, sz, 0.0)

        # 4. Step 8-Stage AS/RS Crane & Fleet Shuttles (AGV-2, AGV-3)
        self._step_crane_8stage(dt)
        for sh in self.shuttles.values():
            self._step_shuttle(sh, dt)

        # 5. Publish telemetry
        st, mass, lift = String(), Float32(), Float32()
        if self.transfer_active is not None and self.transfer_active["robot"] == "AGV1":
            st.data = "LIFTING" if self.transfer_active["mode"] == "IN" else "LOWERING"
            mass.data = 50.0 if self.transfer_active["mode"] == "IN" else 0.0
            lift.data = 0.08 if self.transfer_active["mode"] == "IN" else 0.04
        elif self.agv1_pallet is not None:
            st.data, mass.data, lift.data = "LOADED", 50.0, 0.08
        else:
            st.data, mass.data, lift.data = "IDLE", 0.0, 0.0
        self.cargo_status_pub.publish(st)
        self.payload_mass_pub.publish(mass)
        self.lift_height_pub.publish(lift)

        in_ready = any(p["state"] == "INBOUND" and p["slot"] == 0 and abs(p["x"] - INBOUND_SLOTS_X[0]) < 0.1 for p in self.pallets)
        self.inbound_state_pub.publish(String(data="READY_FOR_PICKUP" if in_ready else "FEEDING_NEXT"))
        out_busy = any(p["state"] == "OUTBOUND_BELT" and p["x"] > -5.8 for p in self.pallets)
        self.outbound_state_pub.publish(String(data="CLEARING_BELT" if out_busy else "READY_FOR_DROP"))

        self.asrs_state_pub.publish(String(data=self.crane_state))
        self.asrs_pose_pub.publish(Pose2D(x=float(self.crane_x), y=float(self.crane_y), theta=float(self.crane_z)))

        sh2, sh3 = self.shuttles["AGV2"], self.shuttles["AGV3"]
        self.agv2_state_pub.publish(String(data=sh2.status_text))
        self.agv2_pose_pub.publish(Pose2D(x=float(sh2.x), y=float(sh2.y), theta=float(sh2.yaw)))
        self.agv3_state_pub.publish(String(data=sh3.status_text))
        self.agv3_pose_pub.publish(Pose2D(x=float(sh3.x), y=float(sh3.y), theta=float(sh3.yaw)))
        self.traffic_zones_pub.publish(String(data=self.traffic.summary()))
        self.completed_pub.publish(Int32(data=self.completed_count))


def main(args=None):
    rclpy.init(args=args)
    node = StationConveyorPLC()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
