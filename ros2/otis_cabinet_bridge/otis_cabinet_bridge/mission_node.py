"""ROS 2 delivery mission: cabinet permission -> LAND -> release -> takeoff -> RTL."""
from __future__ import annotations

import json
import math
import time
from typing import Callable, Optional

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import ActuatorControl, ExtendedState, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .mission_state import (
    CabinetSnapshot,
    FlightSnapshot,
    MissionState,
    MissionStateMachine,
)


class DeliveryMissionNode(Node):
    def __init__(self) -> None:
        super().__init__("otis_delivery_mission")
        self.declare_parameter("status_topic", "/otis/cabinet/status_json")
        self.declare_parameter("ready_samples", 2)
        self.declare_parameter("ready_sample_interval_s", 0.2)
        self.declare_parameter("freshness_timeout_s", 2.0)
        self.declare_parameter("ground_altitude_m", 0.25)
        self.declare_parameter("ground_speed_mps", 0.4)
        self.declare_parameter("ground_hold_s", 3.0)
        self.declare_parameter("gripper_hold_s", 2.0)
        self.declare_parameter("takeoff_clear_altitude_m", 2.0)
        self.declare_parameter("clear_radius_m", 3.0)
        self.declare_parameter("takeoff_timeout_s", 30.0)
        self.declare_parameter("landing_timeout_s", 120.0)
        self.declare_parameter("rtl_timeout_s", 180.0)
        self.declare_parameter("gripper_topic", "/mavros/actuator_control")
        self.declare_parameter("gripper_ch7_open", 1.0)
        self.declare_parameter("gripper_ch8_open", 0.0)

        self.machine = MissionStateMachine(
            ready_samples=int(self.get_parameter("ready_samples").value),
            sample_interval_s=float(self.get_parameter("ready_sample_interval_s").value),
            takeoff_clear_altitude_m=float(self.get_parameter("takeoff_clear_altitude_m").value),
            clear_radius_m=float(self.get_parameter("clear_radius_m").value),
            freshness_timeout_s=float(self.get_parameter("freshness_timeout_s").value),
        )
        self.ground_altitude = float(self.get_parameter("ground_altitude_m").value)
        self.ground_speed = float(self.get_parameter("ground_speed_mps").value)
        self.ground_hold_s = float(self.get_parameter("ground_hold_s").value)
        self.gripper_hold_s = float(self.get_parameter("gripper_hold_s").value)
        self.takeoff_timeout_s = float(self.get_parameter("takeoff_timeout_s").value)
        self.landing_timeout_s = float(self.get_parameter("landing_timeout_s").value)
        self.rtl_timeout_s = float(self.get_parameter("rtl_timeout_s").value)
        self.gripper_open = (
            float(self.get_parameter("gripper_ch7_open").value),
            float(self.get_parameter("gripper_ch8_open").value),
        )

        self._start_requested = False
        self._phase_started = time.monotonic()
        self._ground_since: Optional[float] = None
        self._landing_xy: Optional[tuple[float, float]] = None
        self._pending_call = None
        self._expected_mode: Optional[str] = None
        self._last_status_log = 0.0
        self._status_pub = self.create_publisher(String, "/otis/delivery/status", 10)
        self._gripper_pub = self.create_publisher(
            ActuatorControl,
            str(self.get_parameter("gripper_topic").value),
            10,
        )

        status_topic = str(self.get_parameter("status_topic").value)
        self.create_subscription(String, status_topic, self._status_cb, 10)
        self.create_subscription(State, "/mavros/state", self._state_cb, 10)
        self.create_subscription(ExtendedState, "/mavros/extended_state", self._extended_cb, 10)
        self.create_subscription(PoseStamped, "/mavros/local_position/pose", self._pose_cb, 10)
        self.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", self._velocity_cb, 10)

        self._set_mode = self.create_client(SetMode, "/mavros/set_mode")
        self._arming = self.create_client(CommandBool, "/mavros/cmd/arming")
        self._takeoff = self.create_client(CommandTOL, "/mavros/cmd/takeoff")
        self._land = self.create_client(CommandTOL, "/mavros/cmd/land")
        self._cabinet_prepare = self.create_client(Trigger, "/otis/cabinet/prepare_landing")
        self._cabinet_clear = self.create_client(Trigger, "/otis/cabinet/clear_uav_controls")
        self._cabinet_unload = self.create_client(Trigger, "/otis/cabinet/notify_unload_complete")

        self.create_service(Trigger, "/otis/delivery/start", self._start_srv)
        self.create_service(Trigger, "/otis/delivery/abort", self._abort_srv)
        self._timer = self.create_timer(0.1, self._tick)
        self._cabinet = CabinetSnapshot(False, False, False, 0, 0.0)
        self._state = State()
        self._extended = ExtendedState()
        self._pose = PoseStamped()
        self._velocity = TwistStamped()
        self._last_pose_stamp = 0.0
        self._last_velocity_stamp = 0.0
        self.get_logger().info("delivery mission ready; call /otis/delivery/start only after bench checks")

    def _publish_status(self, message: str) -> None:
        msg = String()
        msg.data = json.dumps({"state": self.machine.state.name, "message": message}, ensure_ascii=False)
        self._status_pub.publish(msg)

    def _status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            regs = data.get("registers", {})
            now = time.monotonic()
            self._cabinet = CabinetSnapshot(
                bool(data.get("connected", False)),
                int(regs.get("40009", {}).get("value") or 0) == 1,
                int(regs.get("40003", {}).get("value") or 0) == 1,
                int(regs.get("40010", {}).get("value") or 0),
                now,
            )
            self.machine.update_cabinet(self._cabinet)
        except (TypeError, ValueError, json.JSONDecodeError) as exc:
            self.get_logger().warning(f"invalid cabinet status: {exc}")

    def _state_cb(self, msg: State) -> None:
        self._state = msg

    def _extended_cb(self, msg: ExtendedState) -> None:
        self._extended = msg

    def _pose_cb(self, msg: PoseStamped) -> None:
        self._pose = msg
        self._last_pose_stamp = time.monotonic()

    def _velocity_cb(self, msg: TwistStamped) -> None:
        self._velocity = msg
        self._last_velocity_stamp = time.monotonic()

    def _flight_snapshot(self) -> FlightSnapshot:
        now = time.monotonic()
        if self._landing_xy is None:
            horizontal = 0.0
        else:
            horizontal = math.hypot(
                self._pose.pose.position.x - self._landing_xy[0],
                self._pose.pose.position.y - self._landing_xy[1],
            )
        speed = math.sqrt(
            self._velocity.twist.linear.x ** 2
            + self._velocity.twist.linear.y ** 2
            + self._velocity.twist.linear.z ** 2
        )
        return FlightSnapshot(
            connected=bool(self._state.connected)
            and now - self._last_pose_stamp <= self.machine.freshness_timeout_s
            and now - self._last_velocity_stamp <= self.machine.freshness_timeout_s,
            armed=bool(self._state.armed),
            altitude_m=float(self._pose.pose.position.z),
            horizontal_distance_m=horizontal,
            vertical_speed_mps=speed,
            stamp=now,
        )

    def _start_srv(self, _request, response):
        if self.machine.state != MissionState.IDLE or self._start_requested:
            response.success = False
            response.message = f"mission is {self.machine.state.name}"
            return response
        if not self._cabinet.connected or not self._cabinet.standby:
            response.success = False
            response.message = "cabinet is not connected or 40009 standby is not 1"
            return response
        if self._cabinet.landing_ready:
            response.success = False
            response.message = "40003 is already 1; clear the previous mission before starting"
            return response
        if not self._state.connected:
            response.success = False
            response.message = "MAVROS is not connected to the flight controller"
            return response
        self._start_requested = True
        self._phase_started = time.monotonic()
        self._call_trigger(self._cabinet_clear, "clear cabinet edge registers", self._after_clear)
        response.success = True
        response.message = "mission accepted; waiting for cabinet landing permission"
        return response

    def _abort_srv(self, _request, response):
        self.machine.abort()
        self._start_requested = False
        self._expected_mode = None
        response.success = True
        response.message = "mission aborted; pilot must take over"
        return response

    def _call_trigger(self, client, label: str, done: Callable[[bool], None]) -> None:
        if not client.service_is_ready():
            self.get_logger().error(f"service unavailable: {label}")
            self.machine.abort()
            return
        future = client.call_async(Trigger.Request())
        self._pending_call = future
        future.add_done_callback(lambda f: self._trigger_done(f, label, done))

    def _trigger_done(self, future, label: str, done: Callable[[bool], None]) -> None:
        self._pending_call = None
        try:
            result = future.result()
            if not result.success:
                self.get_logger().error(f"{label} failed: {result.message}")
                self.machine.abort()
                return
            done(True)
        except Exception as exc:
            self.get_logger().error(f"{label} failed: {exc}")
            self.machine.abort()

    def _after_clear(self, _ok: bool) -> None:
        self._call_trigger(self._cabinet_prepare, "prepare cabinet landing", self._after_prepare)

    def _after_prepare(self, _ok: bool) -> None:
        self._phase_started = time.monotonic()
        self._publish_status("cabinet prepare request sent")

    def _request_mode(self, mode: str, done: Callable[[bool], None]) -> None:
        if not self._set_mode.service_is_ready():
            self.get_logger().error("/mavros/set_mode is unavailable")
            self.machine.abort()
            return
        req = SetMode.Request()
        req.base_mode = 0
        req.custom_mode = mode
        future = self._set_mode.call_async(req)
        self._pending_call = future
        self._expected_mode = mode
        future.add_done_callback(lambda f: self._mode_done(f, mode, done))

    def _mode_done(self, future, mode: str, done: Callable[[bool], None]) -> None:
        self._pending_call = None
        try:
            result = future.result()
            if not result.mode_sent:
                self.get_logger().error(f"MAVROS rejected mode request {mode}")
                self.machine.abort()
                return
            done(True)
        except Exception as exc:
            self.get_logger().error(f"mode request {mode} failed: {exc}")
            self.machine.abort()

    def _arm(self, value: bool, done: Callable[[bool], None]) -> None:
        if not self._arming.service_is_ready():
            self.machine.abort()
            return
        req = CommandBool.Request()
        req.value = value
        future = self._arming.call_async(req)
        self._pending_call = future
        future.add_done_callback(lambda f: self._arm_done(f, value, done))

    def _arm_done(self, future, value: bool, done: Callable[[bool], None]) -> None:
        self._pending_call = None
        try:
            result = future.result()
            if not result.success:
                self.get_logger().error(f"{('arm' if value else 'disarm')} rejected")
                self.machine.abort()
                return
            done(True)
        except Exception as exc:
            self.get_logger().error(f"arming call failed: {exc}")
            self.machine.abort()

    def _takeoff_command(self, done: Callable[[bool], None]) -> None:
        if not self._takeoff.service_is_ready():
            self.machine.abort()
            return
        req = CommandTOL.Request()
        req.min_pitch = 0.0
        req.yaw = 0.0
        req.latitude = 0.0
        req.longitude = 0.0
        req.altitude = float(self.machine.takeoff_clear_altitude_m)
        future = self._takeoff.call_async(req)
        self._pending_call = future
        future.add_done_callback(lambda f: self._takeoff_done(f, done))

    def _takeoff_done(self, future, done: Callable[[bool], None]) -> None:
        self._pending_call = None
        try:
            if not future.result().success:
                self.machine.abort()
                return
            done(True)
        except Exception:
            self.machine.abort()

    def _publish_gripper_open(self) -> None:
        msg = ActuatorControl()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.group_mix = 0
        controls = [0.0] * 8
        controls[6], controls[7] = self.gripper_open
        msg.controls = controls
        self._gripper_pub.publish(msg)

    def _tick(self) -> None:
        now = time.monotonic()
        self.machine.update_flight(self._flight_snapshot())
        self.machine.check(now)
        if self.machine.state == MissionState.ABORTED:
            self._publish_status("aborted; pilot takeover required")
            return
        if self._pending_call is not None:
            return
        state = self.machine.state
        if self._start_requested and state == MissionState.IDLE and self.machine.ready_confirmed:
            self.machine.start(now)
            self._request_mode("AUTO.LAND", self._after_land_mode_request)
            return
        if state == MissionState.LANDING and self._landed_stable(now):
            self._landing_xy = (self._pose.pose.position.x, self._pose.pose.position.y)
            self.machine.mark_landed_and_releasing()
            self._phase_started = now
            self._arm(False, self._after_disarm)
            return
        if state == MissionState.RELEASING:
            self._publish_gripper_open()
            if now - self._phase_started >= self.gripper_hold_s:
                self.machine.mark_gripper_released()
                self._arm(True, self._after_arm_for_takeoff)
            return
        if state == MissionState.CLEARING:
            if self.machine.can_notify_unload:
                self.machine.mark_notify_started()
                self._call_trigger(self._cabinet_unload, "notify unload complete", self._after_unload)
            elif now - self._phase_started > self.takeoff_timeout_s:
                self.machine.abort()
            return
        if state == MissionState.RTL and now - self._phase_started > self.rtl_timeout_s:
            self.machine.abort()

    def _after_land_mode_request(self, _ok: bool) -> None:
        self.machine.mark_land_mode_requested()
        self._phase_started = time.monotonic()
        self._publish_status("AUTO.LAND requested; waiting for landed state")

    def _after_disarm(self, _ok: bool) -> None:
        self._phase_started = time.monotonic()
        self._publish_status("disarmed; opening gripper")

    def _after_arm_for_takeoff(self, _ok: bool) -> None:
        self._takeoff_command(self._after_takeoff)

    def _after_takeoff(self, _ok: bool) -> None:
        self.machine.mark_takeoff_started()
        self._phase_started = time.monotonic()
        self._publish_status("takeoff requested; waiting for clear radius")

    def _after_unload(self, _ok: bool) -> None:
        self.machine.mark_notified()
        self._request_mode("AUTO.RTL", self._after_rtl_request)

    def _after_rtl_request(self, _ok: bool) -> None:
        self._phase_started = time.monotonic()
        self._publish_status("AUTO.RTL requested")

    def _landed_stable(self, now: float) -> bool:
        landed_state = getattr(ExtendedState, "LANDED_STATE_ON_GROUND", 3)
        speed = math.sqrt(
            self._velocity.twist.linear.x ** 2
            + self._velocity.twist.linear.y ** 2
            + self._velocity.twist.linear.z ** 2
        )
        stable = (
            self._extended.landed_state == landed_state
            and abs(self._pose.pose.position.z) <= self.ground_altitude
            and speed <= self.ground_speed
            and self._state.mode == "AUTO.LAND"
        )
        if stable:
            if self._ground_since is None:
                self._ground_since = now
            return now - self._ground_since >= self.ground_hold_s
        self._ground_since = None
        if self.machine.state == MissionState.LANDING and now - self._phase_started > self.landing_timeout_s:
            self.machine.abort()
        return False


def main(args=None):
    rclpy.init(args=args)
    node = DeliveryMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
