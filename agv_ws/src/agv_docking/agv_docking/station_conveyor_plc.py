#!/usr/bin/env python3
"""
Unified Multi-Machine Warehouse Automation PLC:
  1. Autonomous AS/RS High-Bay Stacker Crane (asrs_crane_mast + asrs_crane_carriage):
     Retrieves wrapped pallets directly off the North High-Bay Rack shelves and deposits
     them onto the Inbound Roller Conveyor.
  2. Inbound & Outbound Motorized Roller Conveyors:
     Advances queued pallets to the AGV transfer edge and carries dropped pallets away
     down the Outbound belt so ports never block.
  3. AGV-2 Autonomous Fleet Shuttle (agv_2_shuttle):
     Executes continuous pick-and-drop warehouse loops with real-time collision yielding
     against AGV-1 (warehouse_agv).
  4. AGV-1 Synchronized Roller Handshake (/agv/cargo_cmd: LOAD / UNLOAD).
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
TRANSFER_DURATION_S = 1.6
BELT_SPEED_MPS = 0.85

SHELF_SLOTS = [
    (3.00, 3.60, 1.72),
    (5.00, 3.60, 2.72),
]

AGV2_HOME = (-1.50, -1.40, 0.0)
AGV2_TO_INBOUND = [(-1.50, -1.40), (0.80, -1.40), (0.80, 6.50), (3.85, 6.50)]
AGV2_TO_OUTBOUND = [(0.80, 6.50), (0.80, -6.50), (-3.85, -6.50)]
AGV2_TO_HOME = [(0.80, -6.50), (0.80, -1.40), (-1.50, -1.40)]


class StationConveyorPLC(Node):
    def __init__(self):
        super().__init__('station_conveyor_plc')
        self.set_state_cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        # AGV-1 live pose from Gazebo
        self.agv1_x, self.agv1_y, self.agv1_yaw = 0.0, 0.0, 0.0
        self.has_agv1 = False

        # 4 Pallets: 2 staged on Inbound Conveyor, 2 staged on High-Bay Shelf for AS/RS Crane
        self.pallets = [
            {"name": "transfer_pallet_1", "state": "INBOUND", "slot": 0, "x": 5.05, "y": INBOUND_Y, "z": ROLLER_Z},
            {"name": "transfer_pallet_2", "state": "INBOUND", "slot": 1, "x": 6.15, "y": INBOUND_Y, "z": ROLLER_Z},
            {"name": "transfer_pallet_3", "state": "SHELF",   "slot": 0, "x": 3.00, "y": 3.60,      "z": 1.72},
            {"name": "transfer_pallet_4", "state": "SHELF",   "slot": 1, "x": 5.00, "y": 3.60,      "z": 2.72},
        ]
        self.agv1_pallet = None
        self.agv2_pallet = None
        self.transfer_active = None  # {pallet, robot, mode, t0, start_xy}
        self.completed_count = 0

        # AS/RS High-Bay Stacker Crane state
        self.crane_x = 7.25
        self.crane_y = 4.85
        self.crane_z = 1.20
        self.crane_auto = True
        self.crane_state = "IDLE"   # IDLE, TO_SHELF, PICK_SHELF, TO_CONVEYOR, PLACE_CONVEYOR
        self.crane_pallet = None

        # AGV-2 Fleet Shuttle state
        self.agv2_x, self.agv2_y, self.agv2_yaw = AGV2_HOME
        self.agv2_mode = "IDLE"     # IDLE, AUTO_LOOP, GOING_HOME
        self.agv2_phase = "IDLE"    # TO_INBOUND, PICKING, TO_OUTBOUND, DROPPING, RETURNING
        self.agv2_paused = False
        self.agv2_waypoints = []
        self.agv2_wp_idx = 0
        self.agv2_speed = 0.90

        # Subscriptions
        self.create_subscription(ModelStates, '/gazebo/model_states', self._model_states_cb, 10)
        self.create_subscription(String, '/agv/cargo_cmd', self._agv1_cmd_cb, 10)
        self.create_subscription(String, '/asrs/cmd', self._asrs_cmd_cb, 10)
        self.create_subscription(String, '/agv2/cmd', self._agv2_cmd_cb, 10)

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
        self.completed_pub = self.create_publisher(Int32, '/wms/completed_pallets', 10)

        # 20 Hz unified PLC tick (fast & lightweight)
        self.create_timer(0.05, self._plc_tick)
        self.get_logger().info("Unified Warehouse PLC Ready: AS/RS Crane + Conveyors + AGV-1 & AGV-2 Fleet.")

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
        elif cmd == "HOME":
            self.crane_auto = False
            self.crane_state = "IDLE"
            self.crane_pallet = None

    def _agv2_cmd_cb(self, msg: String):
        cmd = msg.data.strip().upper()
        if cmd in ("START_LOOP", "START"):
            self.agv2_paused = False
            self.agv2_mode = "AUTO_LOOP"
            if self.agv2_phase == "IDLE":
                self.agv2_phase = "TO_INBOUND"
                self.agv2_waypoints = list(AGV2_TO_INBOUND)
                self.agv2_wp_idx = 0
            self.get_logger().info("[FLEET] AGV-2 Auto-Loop STARTED.")
        elif cmd == "PAUSE":
            self.agv2_paused = not self.agv2_paused
            self.get_logger().info(f"[FLEET] AGV-2 Paused={self.agv2_paused}")
        elif cmd == "HOME":
            self.agv2_paused = False
            self.agv2_mode = "GOING_HOME"
            self.agv2_phase = "RETURNING"
            self.agv2_waypoints = list(AGV2_TO_HOME)
            self.agv2_wp_idx = 0
            self.get_logger().info("[FLEET] AGV-2 Returning to Standby Home.")

    def _start_transfer(self, robot: str, mode: str) -> bool:
        if self.transfer_active is not None:
            return False
        rx, ry = (self.agv1_x, self.agv1_y) if robot == "AGV1" else (self.agv2_x, self.agv2_y)
        carried = self.agv1_pallet if robot == "AGV1" else self.agv2_pallet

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
                self.agv2_pallet = None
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
        inbound_count = sum(1 for p in self.pallets if p["state"] == "INBOUND")
        if inbound_count >= 3:
            return
        shelf_pal = next((p for p in self.pallets if p["state"] == "SHELF"), None)
        if shelf_pal is None:
            return
        self.crane_pallet = shelf_pal
        self.crane_state = "TO_SHELF"
        self.get_logger().info(f"[AS/RS CRANE] Retrieving {shelf_pal['name']} from High-Bay Shelf ({shelf_pal['x']:.1f}, {shelf_pal['z']:.1f}m) -> Inbound Conveyor...")

    def _step_crane(self, dt: float):
        if self.crane_state == "IDLE":
            if self.crane_auto:
                inbound_count = sum(1 for p in self.pallets if p["state"] == "INBOUND")
                if inbound_count < 2:
                    self._trigger_crane_retrieve()
            return

        pal = self.crane_pallet
        if pal is None:
            self.crane_state = "IDLE"
            return

        def move_toward(cur, tgt, speed):
            diff = tgt - cur
            if abs(diff) <= speed * dt:
                return tgt, True
            return cur + math.copysign(speed * dt, diff), False

        if self.crane_state == "TO_SHELF":
            self.crane_x, dx_ok = move_toward(self.crane_x, pal["x"], 2.2)
            self.crane_z, dz_ok = move_toward(self.crane_z, pal["z"], 1.4)
            self.crane_y, dy_ok = move_toward(self.crane_y, 4.55, 1.2)
            if dx_ok and dz_ok and dy_ok:
                pal["state"] = "CRANE_CARRIED"
                self.crane_state = "TO_CONVEYOR"
        elif self.crane_state == "TO_CONVEYOR":
            self.crane_x, dx_ok = move_toward(self.crane_x, INBOUND_SLOTS_X[-1], 2.2)
            self.crane_z, dz_ok = move_toward(self.crane_z, ROLLER_Z, 1.4)
            self.crane_y, dy_ok = move_toward(self.crane_y, 5.90, 1.2)
            pal["x"], pal["y"], pal["z"] = self.crane_x, self.crane_y + 0.30, self.crane_z
            self._set_entity(pal["name"], pal["x"], pal["y"], pal["z"], 0.0)
            if dx_ok and dz_ok and dy_ok:
                pal["state"] = "INBOUND"
                pal["x"], pal["y"], pal["z"] = INBOUND_SLOTS_X[-1], INBOUND_Y, ROLLER_Z
                self._set_entity(pal["name"], pal["x"], pal["y"], pal["z"], 0.0)
                self._advance_inbound_queue()
                self.get_logger().info(f"[AS/RS CRANE] Placed {pal['name']} onto Inbound Conveyor! Advancing to AGV pickup edge.")
                self.crane_pallet = None
                self.crane_state = "RETRACT"
        elif self.crane_state == "RETRACT":
            self.crane_y, dy_ok = move_toward(self.crane_y, 4.85, 1.4)
            self.crane_z, dz_ok = move_toward(self.crane_z, 1.20, 1.4)
            if dy_ok and dz_ok:
                self.crane_state = "IDLE"

        self._set_entity("asrs_crane_mast", self.crane_x, 4.55, 0.0, 0.0)
        self._set_entity("asrs_crane_carriage", self.crane_x, self.crane_y, self.crane_z, 0.0)

    def _step_agv2(self, dt: float):
        if self.agv2_paused or self.agv2_mode == "IDLE":
            return
        # Collision-avoidance yield if AGV-1 is close
        if self.has_agv1 and math.hypot(self.agv2_x - self.agv1_x, self.agv2_y - self.agv1_y) < 1.45:
            return

        if self.agv2_phase in ("TO_INBOUND", "TO_OUTBOUND", "RETURNING"):
            if self.agv2_wp_idx < len(self.agv2_waypoints):
                tx, ty = self.agv2_waypoints[self.agv2_wp_idx]
                dx, dy = tx - self.agv2_x, ty - self.agv2_y
                dist = math.hypot(dx, dy)
                if dist < 0.08:
                    self.agv2_x, self.agv2_y = tx, ty
                    self.agv2_wp_idx += 1
                else:
                    self.agv2_yaw = math.atan2(dy, dx)
                    step = min(dist, self.agv2_speed * dt)
                    self.agv2_x += step * math.cos(self.agv2_yaw)
                    self.agv2_y += step * math.sin(self.agv2_yaw)
                self._set_entity("agv_2_shuttle", self.agv2_x, self.agv2_y, 0.0, self.agv2_yaw)
            else:
                if self.agv2_phase == "TO_INBOUND":
                    self.agv2_yaw = 0.0
                    self._set_entity("agv_2_shuttle", self.agv2_x, self.agv2_y, 0.0, 0.0)
                    if self._start_transfer("AGV2", "IN"):
                        self.agv2_phase = "PICKING"
                elif self.agv2_phase == "TO_OUTBOUND":
                    self.agv2_yaw = math.pi
                    self._set_entity("agv_2_shuttle", self.agv2_x, self.agv2_y, 0.0, math.pi)
                    if self._start_transfer("AGV2", "OUT"):
                        self.agv2_phase = "DROPPING"
                elif self.agv2_phase == "RETURNING":
                    self.agv2_mode = "IDLE"
                    self.agv2_phase = "IDLE"
        elif self.agv2_phase == "PICKING" and self.agv2_pallet is not None:
            self.agv2_phase = "TO_OUTBOUND"
            self.agv2_waypoints = list(AGV2_TO_OUTBOUND)
            self.agv2_wp_idx = 0
        elif self.agv2_phase == "DROPPING" and self.agv2_pallet is None and self.transfer_active is None:
            if self.agv2_mode == "AUTO_LOOP":
                self.agv2_phase = "TO_INBOUND"
                self.agv2_waypoints = [(0.80, -6.50), (0.80, 6.50), (3.85, 6.50)]
                self.agv2_wp_idx = 0
            else:
                self.agv2_phase = "RETURNING"
                self.agv2_waypoints = list(AGV2_TO_HOME)
                self.agv2_wp_idx = 0

    def _plc_tick(self):
        dt = 0.05

        # 1. Step active roller transfer (AGV-1 or AGV-2)
        if self.transfer_active is not None:
            tr = self.transfer_active
            pal = tr["pallet"]
            alpha = min(1.0, (time.time() - tr["t0"]) / TRANSFER_DURATION_S)
            sx, sy = tr["start_xy"]
            rx, ry, ryaw = (self.agv1_x, self.agv1_y, self.agv1_yaw) if tr["robot"] == "AGV1" else (self.agv2_x, self.agv2_y, self.agv2_yaw)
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
                        self.agv2_pallet = pal
                    self._advance_inbound_queue()
                else:
                    pal["state"] = "OUTBOUND_BELT"
                    self.completed_count += 1

        # 2. Keep carried pallets locked onto AGV-1 and AGV-2 roller decks
        if self.agv1_pallet is not None and self.has_agv1:
            p = self.agv1_pallet
            p["x"], p["y"], p["z"] = self.agv1_x, self.agv1_y, ROLLER_Z
            self._set_entity(p["name"], p["x"], p["y"], p["z"], self.agv1_yaw)
        if self.agv2_pallet is not None:
            p = self.agv2_pallet
            p["x"], p["y"], p["z"] = self.agv2_x, self.agv2_y, ROLLER_Z
            self._set_entity(p["name"], p["x"], p["y"], p["z"], self.agv2_yaw)

        # 3. Advance Inbound Conveyor & Outbound Conveyor belts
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
                    # Restock onto an open High-Bay Shelf slot for AS/RS Crane to pick next
                    used_slots = {q["slot"] for q in self.pallets if q["state"] == "SHELF"}
                    slot = 0 if 0 not in used_slots else 1
                    sx, sy, sz = SHELF_SLOTS[slot]
                    p["state"] = "SHELF"
                    p["slot"] = slot
                    p["x"], p["y"], p["z"] = sx, sy, sz
                    self._set_entity(p["name"], sx, sy, sz, 0.0)

        # 4. Step Autonomous AS/RS Stacker Crane & AGV-2 Fleet Shuttle
        self._step_crane(dt)
        self._step_agv2(dt)

        # 5. Publish all telemetry topics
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
        self.asrs_pose_pub.publish(Pose2D(x=float(self.crane_x), y=4.55, theta=float(self.crane_z)))

        agv2_lbl = "PAUSED" if self.agv2_paused else (
            "YIELDING_TO_AGV1" if (self.agv2_mode != "IDLE" and self.has_agv1 and math.hypot(self.agv2_x - self.agv1_x, self.agv2_y - self.agv1_y) < 1.45)
            else self.agv2_phase
        )
        self.agv2_state_pub.publish(String(data=agv2_lbl))
        self.agv2_pose_pub.publish(Pose2D(x=float(self.agv2_x), y=float(self.agv2_y), theta=float(self.agv2_yaw)))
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
