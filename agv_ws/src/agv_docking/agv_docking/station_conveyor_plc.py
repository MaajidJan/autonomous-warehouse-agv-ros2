#!/usr/bin/env python3
"""
Station Conveyor PLC & Synchronized AGV Roller-Transfer Controller
Implements a complete 2-subsystem automated warehouse material-handling cell:
  - Subsystem 1: Inbound Motorized Roller Conveyor (Station 1, x=4.65..7.75, y=6.50)
                 with a 3-pallet buffer queue that auto-advances the next pallet to the edge.
  - Subsystem 2: Outbound Motorized Roller Conveyor (Station 3, x=-7.75..-4.65, y=-6.50)
                 that receives transferred pallets and actively carries them down the belt
                 into the dispatch zone so the drop port NEVER blocks future missions.
  - Synchronized Handshake with AGV top roller deck via /agv/cargo_cmd (LOAD / UNLOAD)
    or /station/inbound/cmd and /station/outbound/cmd.
"""
import math
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Int32
from gazebo_msgs.msg import ModelStates, EntityState
from gazebo_msgs.srv import SetEntityState


INBOUND_DOCK_XY = (3.85, 6.50)
OUTBOUND_DOCK_XY = (-3.85, -6.50)

INBOUND_SLOTS_X = [5.05, 6.15, 7.25]   # Slot 0 = Transfer Edge, Slots 1..2 = Buffer Queue
INBOUND_Y = 6.50
OUTBOUND_ENTRY_X = -5.05
OUTBOUND_DISPATCH_X = -7.35
OUTBOUND_Y = -6.50
ROLLER_Z = 0.34
DOCK_TOLERANCE_M = 1.05
TRANSFER_DURATION_S = 2.0
BELT_SPEED_MPS = 0.65


class StationConveyorPLC(Node):
    def __init__(self):
        super().__init__('station_conveyor_plc')

        self.set_state_cli = self.create_client(SetEntityState, '/gazebo/set_entity_state')

        self.agv_x = 0.0
        self.agv_y = 0.0
        self.agv_yaw = 0.0
        self.has_agv_pose = False

        # Pallet queue state: each pallet has (name, state, x, y, z)
        self.pallets = [
            {"name": "transfer_pallet_1", "state": "INBOUND", "slot": 0, "x": 5.05, "y": INBOUND_Y, "z": ROLLER_Z},
            {"name": "transfer_pallet_2", "state": "INBOUND", "slot": 1, "x": 6.15, "y": INBOUND_Y, "z": ROLLER_Z},
            {"name": "transfer_pallet_3", "state": "INBOUND", "slot": 2, "x": 7.25, "y": INBOUND_Y, "z": ROLLER_Z},
        ]
        self.carried_pallet = None
        self.transfer_active = None  # dict: {pallet, mode, t0, start_xy, end_xy}
        self.completed_count = 0

        # Subscriptions
        self.create_subscription(ModelStates, '/gazebo/model_states', self._model_states_cb, 10)
        self.create_subscription(String, '/agv/cargo_cmd', self._cargo_cmd_cb, 10)
        self.create_subscription(String, '/station/inbound/cmd', self._cargo_cmd_cb, 10)
        self.create_subscription(String, '/station/outbound/cmd', self._cargo_cmd_cb, 10)

        # Publishers (compatible with Mission Control + new PLC telemetry)
        self.cargo_status_pub = self.create_publisher(String, '/agv/cargo_status', 10)
        self.payload_mass_pub = self.create_publisher(Float32, '/agv/payload_mass', 10)
        self.lift_height_pub = self.create_publisher(Float32, '/agv/lift_height', 10)
        self.inbound_state_pub = self.create_publisher(String, '/station/inbound/state', 10)
        self.outbound_state_pub = self.create_publisher(String, '/station/outbound/state', 10)
        self.completed_pub = self.create_publisher(Int32, '/wms/completed_pallets', 10)

        # 25 Hz PLC control loop
        self.create_timer(0.04, self._plc_tick)
        self.get_logger().info("Station Conveyor PLC & Roller-Transfer Controller Ready (3-pallet Inbound/Outbound loop).")

    def _model_states_cb(self, msg: ModelStates):
        for i, name in enumerate(msg.name):
            if name == 'warehouse_agv':
                p = msg.pose[i].position
                q = msg.pose[i].orientation
                self.agv_x = p.x
                self.agv_y = p.y
                self.agv_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.has_agv_pose = True
                break

    def _set_pallet_pose(self, name: str, x: float, y: float, z: float, yaw: float = 0.0):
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

    def _cargo_cmd_cb(self, msg: String):
        cmd = msg.data.strip().upper()
        if cmd in ("LOAD", "TRANSFER_TO_AGV", "CONFIRM_LIFT"):
            self._start_inbound_transfer()
        elif cmd in ("UNLOAD", "TRANSFER_TO_OUTBOUND", "CONFIRM_DROP"):
            self._start_outbound_transfer()

    def _start_inbound_transfer(self):
        if self.transfer_active is not None or self.carried_pallet is not None:
            return
        dist = math.hypot(self.agv_x - INBOUND_DOCK_XY[0], self.agv_y - INBOUND_DOCK_XY[1])
        if dist > DOCK_TOLERANCE_M:
            self.get_logger().warn(f"[PLC] Inbound transfer rejected: AGV is {dist:.2f}m from Inbound Dock.")
            return
        # Find pallet at front slot 0
        front = next((p for p in self.pallets if p["state"] == "INBOUND" and p["slot"] == 0), None)
        if front is None:
            self.get_logger().warn("[PLC] No pallet ready at Inbound transfer edge.")
            return
        front["state"] = "TRANSFERRING_IN"
        self.transfer_active = {
            "pallet": front,
            "mode": "IN",
            "t0": time.time(),
            "start_xy": (front["x"], front["y"]),
        }
        self.get_logger().info(f"[PLC] Handshake OK! Rolling {front['name']} from Inbound Conveyor -> AGV Roller Deck...")

    def _start_outbound_transfer(self):
        if self.transfer_active is not None or self.carried_pallet is None:
            return
        dist = math.hypot(self.agv_x - OUTBOUND_DOCK_XY[0], self.agv_y - OUTBOUND_DOCK_XY[1])
        if dist > DOCK_TOLERANCE_M:
            self.get_logger().warn(f"[PLC] Outbound transfer rejected: AGV is {dist:.2f}m from Outbound Dock.")
            return
        pal = self.carried_pallet
        self.carried_pallet = None
        pal["state"] = "TRANSFERRING_OUT"
        self.transfer_active = {
            "pallet": pal,
            "mode": "OUT",
            "t0": time.time(),
            "start_xy": (self.agv_x, self.agv_y),
        }
        self.get_logger().info(f"[PLC] Handshake OK! Rolling {pal['name']} from AGV Roller Deck -> Outbound Conveyor...")

    def _advance_inbound_queue(self):
        inbound = [p for p in self.pallets if p["state"] == "INBOUND"]
        inbound.sort(key=lambda p: p["x"])
        for idx, p in enumerate(inbound):
            p["slot"] = idx

    def _plc_tick(self):
        dt = 0.04

        # 1. Handle active conveyor <-> AGV roller transfer animation
        if self.transfer_active is not None:
            tr = self.transfer_active
            pal = tr["pallet"]
            alpha = min(1.0, (time.time() - tr["t0"]) / TRANSFER_DURATION_S)
            sx, sy = tr["start_xy"]
            if tr["mode"] == "IN":
                ex, ey = self.agv_x, self.agv_y
                yaw = self.agv_yaw * alpha
            else:
                ex, ey = OUTBOUND_ENTRY_X, OUTBOUND_Y
                yaw = self.agv_yaw * (1.0 - alpha)
            pal["x"] = sx + (ex - sx) * alpha
            pal["y"] = sy + (ey - sy) * alpha
            pal["z"] = ROLLER_Z
            self._set_pallet_pose(pal["name"], pal["x"], pal["y"], pal["z"], yaw)

            if alpha >= 1.0:
                self.transfer_active = None
                if tr["mode"] == "IN":
                    pal["state"] = "CARRIED"
                    self.carried_pallet = pal
                    self._advance_inbound_queue()
                    self.get_logger().info(f"[PLC] {pal['name']} LOCKED on AGV Roller Deck. Inbound queue advancing next pallet.")
                else:
                    pal["state"] = "OUTBOUND_BELT"
                    self.completed_count += 1
                    self.get_logger().info(f"[PLC] {pal['name']} received on Outbound Conveyor! Carrying down belt to clear drop port (Total delivered: {self.completed_count}).")

        # 2. Keep carried pallet locked smoothly onto the AGV top roller deck during transit
        if self.carried_pallet is not None and self.has_agv_pose:
            p = self.carried_pallet
            p["x"], p["y"], p["z"] = self.agv_x, self.agv_y, ROLLER_Z
            self._set_pallet_pose(p["name"], p["x"], p["y"], p["z"], self.agv_yaw)

        # 3. Advance queued pallets smoothly along Inbound Conveyor rollers to their target slot
        for p in self.pallets:
            if p["state"] == "INBOUND":
                target_x = INBOUND_SLOTS_X[min(p["slot"], len(INBOUND_SLOTS_X) - 1)]
                if abs(p["x"] - target_x) > 0.01:
                    step = min(abs(p["x"] - target_x), BELT_SPEED_MPS * dt)
                    p["x"] += -step if p["x"] > target_x else step
                    self._set_pallet_pose(p["name"], p["x"], INBOUND_Y, ROLLER_Z, 0.0)
            elif p["state"] == "OUTBOUND_BELT":
                # Actively pull delivered pallet away from transfer edge (-5.05 -> -7.35) so port stays 100% clear!
                if p["x"] > OUTBOUND_DISPATCH_X:
                    p["x"] = max(OUTBOUND_DISPATCH_X, p["x"] - BELT_SPEED_MPS * dt)
                    self._set_pallet_pose(p["name"], p["x"], OUTBOUND_Y, ROLLER_Z, 0.0)
                else:
                    # Recycle dispatched pallet back to end of Inbound Conveyor buffer for continuous multi-pallet ops
                    p["state"] = "INBOUND"
                    p["x"] = INBOUND_SLOTS_X[-1]
                    p["y"] = INBOUND_Y
                    p["slot"] = len([q for q in self.pallets if q["state"] == "INBOUND"]) - 1
                    self._advance_inbound_queue()
                    self._set_pallet_pose(p["name"], p["x"], p["y"], ROLLER_Z, 0.0)

        # 4. Publish status & telemetry
        st = String()
        mass = Float32()
        lift = Float32()
        if self.transfer_active is not None:
            st.data = "LIFTING" if self.transfer_active["mode"] == "IN" else "LOWERING"
            mass.data = 50.0 if self.transfer_active["mode"] == "IN" else 0.0
            lift.data = 0.08 if self.transfer_active["mode"] == "IN" else 0.04
        elif self.carried_pallet is not None:
            st.data = "LOADED"
            mass.data = 50.0
            lift.data = 0.08
        else:
            st.data = "IDLE"
            mass.data = 0.0
            lift.data = 0.0
        self.cargo_status_pub.publish(st)
        self.payload_mass_pub.publish(mass)
        self.lift_height_pub.publish(lift)

        in_ready = any(p["state"] == "INBOUND" and p["slot"] == 0 and abs(p["x"] - INBOUND_SLOTS_X[0]) < 0.05 for p in self.pallets)
        self.inbound_state_pub.publish(String(data="READY_FOR_PICKUP" if in_ready else "FEEDING_NEXT"))
        out_busy = any(p["state"] == "OUTBOUND_BELT" and p["x"] > -5.8 for p in self.pallets)
        self.outbound_state_pub.publish(String(data="CLEARING_BELT" if out_busy else "READY_FOR_DROP"))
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
