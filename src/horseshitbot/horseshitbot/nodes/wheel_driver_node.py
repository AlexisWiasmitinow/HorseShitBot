"""
Wheel Driver Node — subscribes to /cmd_vel, applies ramping, dispatches
to the active wheel backend (MKS steppers or ODrive), publishes
nav_msgs/Odometry, and exposes a service to switch backends at runtime.
"""

from __future__ import annotations

import math
import signal
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from horseshitbot_interfaces.srv import MksSetSpeed, SwitchBackend

from ..drivers.drive_transmission import DriveTransmission
from ..drivers.emergency_stop_state import (
    EmergencyStopPhase,
    EmergencyStopState,
    resolve_trigger_future,
)
from ..drivers.wheel_backend import WheelBackend
from ..drivers.mks_command_state import (
    MksCommandDispatcher,
    MksSpeedCommand,
    apply_velocity_watchdog,
)
from ..drivers.mks_wheel_backend import MksWheelBackend
from ..drivers.odrive_wheel_backend import ODriveWheelBackend
from ..drivers.wheel_kinematics import twist_to_wheel_speeds


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def _sign(x):
    if x > 0:
        return 1
    if x < 0:
        return -1
    return 0


def _ramp_toward(current, target, rate, dt):
    max_delta = max(0.0, rate) * dt
    delta = _clamp(target - current, -max_delta, max_delta)
    nxt = current + delta
    if abs(nxt) < 0.5:
        nxt = 0.0
    return nxt


def _request_clean_shutdown(signum, frame):
    raise KeyboardInterrupt


class WheelDriverNode(Node):
    def __init__(self):
        super().__init__("wheel_driver_node")

        # Declare parameters
        self.declare_parameter("wheel_backend", "mks")
        self.declare_parameter("id_left", 1)
        self.declare_parameter("id_right", 2)
        self.declare_parameter("invert_left_dir", False)
        self.declare_parameter("invert_right_dir", True)
        self.declare_parameter("max_speed_ms", 3.0)
        self.declare_parameter("wheel_acc_reg", 3)
        self.declare_parameter("update_hz", 50.0)
        self.declare_parameter("accel_rpm_s", 120.0)
        self.declare_parameter("decel_rpm_s", 80.0)
        self.declare_parameter("stop_decel_rpm_s", 500.0)
        self.declare_parameter("watchdog_sec", 0.2)
        self.declare_parameter("mks_request_timeout_sec", 1.5)
        self.declare_parameter("estop_release_timeout_sec", 2.0)
        self.declare_parameter("odrive_port", "/dev/odrive")
        self.declare_parameter("odrive_baud", 115200)
        self.declare_parameter("odrive_vel_limit", 100.0)
        self.declare_parameter("odrive_current_lim", 20.0)
        self.declare_parameter("odrive_vel_ramp_rate", 20.0)
        self.declare_parameter("odrive_vel_integrator_limit", 5.0)
        # Drive transmission and differential-drive geometry
        self.declare_parameter("motor_pulley_teeth", 16)
        self.declare_parameter("driven_pulley_teeth", 52)
        self.declare_parameter("meters_per_wheel_turn", 0.420)
        self.declare_parameter("wheel_separation", 0.40)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("publish_odom_tf", True)

        self._transmission = DriveTransmission(
            motor_pulley_teeth=self._p_int("motor_pulley_teeth"),
            driven_pulley_teeth=self._p_int("driven_pulley_teeth"),
            meters_per_wheel_turn=self._p_float("meters_per_wheel_turn"),
        )
        self._max_speed_ms = self._p_float("max_speed_ms")
        self._update_hz = self._p_float("update_hz")
        self._accel = self._p_float("accel_rpm_s")
        self._decel = self._p_float("decel_rpm_s")
        self._stop_decel = self._p_float("stop_decel_rpm_s")
        self._watchdog = self._p_float("watchdog_sec")

        self._lock = threading.Lock()
        self._desired_left = 0.0
        self._desired_right = 0.0
        self._actual_left = 0.0
        self._actual_right = 0.0
        self._last_cmd_ts = 0.0
        self._stop_fast = False
        self._estop = EmergencyStopState()
        self._estop_release_timeout = self._p_float("estop_release_timeout_sec")
        self._estop_release_future = None
        self._estop_release_token: int | None = None
        self._shutting_down = False

        # Odometry state (integrated from commanded RPM)
        self._wheel_sep = self._p_float("wheel_separation")
        self._odom_frame = self._p_str("odom_frame_id")
        self._base_frame = self._p_str("base_frame_id")
        self._publish_odom_tf = self._p_bool("publish_odom_tf")
        self._odom_x = 0.0
        self._odom_y = 0.0
        self._odom_theta = 0.0

        # MKS bus service client (used when backend == mks). Calls are
        # bounded and acknowledged asynchronously — see _mks_set_speed.
        self._mks_cli = self.create_client(MksSetSpeed, "/mks/set_speed")
        self._mks_failure_log_ts: dict[int, float] = {}
        self._mks_commands = MksCommandDispatcher(
            submit=self._submit_mks_command,
            service_is_ready=self._mks_cli.service_is_ready,
            on_failure=self._log_mks_failure,
            request_timeout_sec=self._p_float("mks_request_timeout_sec"),
            cancel_request=self._cancel_mks_request,
        )
        # Hardware-level emergency stop on the wheel motors. Bypasses the
        # MKS acc ramp — see mks_bus.emergency_stop / REG_EMERGENCY_STOP.
        self._mks_estop_cli = self.create_client(Trigger, "/mks/emergency_stop_wheels")
        # Fail-closed hardware recovery endpoint. The MKS enable-cycle is
        # disabled by default pending supervised installed-firmware validation.
        self._mks_release_estop_cli = self.create_client(
            Trigger, "/mks/release_emergency_stop_wheels"
        )
        # Active backend
        self._backend: WheelBackend | None = None
        self._backend_name = ""
        self._backend_error = ""
        self._backend_diag: dict = {}
        self._current_left: float | None = None
        self._current_right: float | None = None

        # Subscriptions and services
        self.create_subscription(Twist, "/cmd_vel", self._cb_cmd_vel, 10)
        self.create_service(SwitchBackend, "~/switch_backend", self._srv_switch)
        self.create_service(Trigger, "~/stop", self._srv_stop)
        self.create_service(Trigger, "~/stop_fast", self._srv_stop_fast)
        self.create_service(Trigger, "~/resume", self._srv_resume)

        # Status publisher
        self._status_pub = self.create_publisher(String, "/wheel_status", 10)
        self._odom_pub = self.create_publisher(Odometry, "/odom", 50)
        self._tf_broadcaster = TransformBroadcaster(self)

        # Activate initial backend
        backend_name = self.get_parameter("wheel_backend").get_parameter_value().string_value
        self._activate_backend(backend_name)

        # Control loop timer
        period = 1.0 / max(1.0, self._update_hz)
        self._last_tick = time.monotonic()
        self.create_timer(period, self._control_loop)

        # Slower diagnostics timer (temps, voltages) — every 5 s
        self.create_timer(5.0, self._diag_tick)

        # Motor current polling — every 1 s
        self.create_timer(1.0, self._current_tick)

        self.get_logger().info(f"Wheel driver started (backend={self._backend_name})")

    # ── helpers ───────────────────────────────────────────────────

    def _p_float(self, name):
        return self.get_parameter(name).get_parameter_value().double_value

    def _p_int(self, name):
        return self.get_parameter(name).get_parameter_value().integer_value

    def _p_bool(self, name):
        return self.get_parameter(name).get_parameter_value().bool_value

    def _p_str(self, name):
        return self.get_parameter(name).get_parameter_value().string_value

    def _mks_set_speed(self, motor_id: int, rpm: float, acc: int, invert: bool) -> bool:
        """
        Submit a bounded asynchronous speed command for the MKS backend.

        Each motor has at most one service call in flight and one pending
        command. Pending non-zero commands are replaced by the latest value;
        a pending zero is retained until it has been attempted.
        """
        rpm_i = int(round(float(rpm)))
        command = MksSpeedCommand(
            motor_id=int(motor_id),
            rpm=rpm_i,
            accel=0 if rpm_i == 0 else int(acc),
            invert_dir=bool(invert),
        )
        return self._mks_commands.offer(command)

    def _submit_mks_command(self, command: MksSpeedCommand, command_id: int):
        req = MksSetSpeed.Request()
        req.motor_id = command.motor_id
        req.rpm = float(command.rpm)
        req.accel = command.accel
        req.invert_dir = command.invert_dir
        req.command_id = command_id
        return self._mks_cli.call_async(req)

    def _cancel_mks_request(self, future) -> None:
        """Remove an expired request from rclpy's pending-future table."""
        try:
            self._mks_cli.remove_pending_request(future)
        finally:
            future.cancel()

    def _log_mks_failure(self, command: MksSpeedCommand, reason: str) -> None:
        now = time.monotonic()
        last_log = self._mks_failure_log_ts.get(command.key, 0.0)
        if now - last_log >= 1.0:
            self._mks_failure_log_ts[command.key] = now
            self.get_logger().warning(
                f"MKS speed command failed: motor={command.motor_id} "
                f"rpm={command.rpm}; retry pending ({reason})"
            )

    # ── backend management ───────────────────────────────────────

    def _activate_backend(self, name: str) -> tuple[bool, str]:
        if self._backend is not None:
            try:
                self._backend.emergency_stop()
                self._backend.disconnect()
            except Exception:
                pass
            self._backend = None

        name = name.lower().strip()
        try:
            if name == "odrive":
                self._backend = ODriveWheelBackend(
                    port=self._p_str("odrive_port"),
                    baudrate=self._p_int("odrive_baud"),
                    vel_limit=self._p_float("odrive_vel_limit"),
                    current_lim=self._p_float("odrive_current_lim"),
                    vel_ramp_rate=self._p_float("odrive_vel_ramp_rate"),
                    vel_integrator_limit=self._p_float("odrive_vel_integrator_limit"),
                    invert_left=self._p_bool("invert_left_dir"),
                    invert_right=self._p_bool("invert_right_dir"),
                )
            else:
                name = "mks"
                self._backend = MksWheelBackend(
                    set_speed_fn=self._mks_set_speed,
                    id_left=self._p_int("id_left"),
                    id_right=self._p_int("id_right"),
                    invert_left=self._p_bool("invert_left_dir"),
                    invert_right=self._p_bool("invert_right_dir"),
                    acc_reg=self._p_int("wheel_acc_reg"),
                )

            self._backend.connect()
            self._backend_name = name
            self._backend_error = ""
            self.get_logger().info(f"Backend activated: {name}")
            return True, f"switched to {name}"
        except Exception as e:
            self._backend = None
            self._backend_name = "none"
            self._backend_error = str(e)
            msg = f"Failed to activate {name}: {e}"
            self.get_logger().error(msg)
            return False, msg

    # ── callbacks ────────────────────────────────────────────────

    def _cb_cmd_vel(self, msg: Twist):
        command = twist_to_wheel_speeds(
            linear_m_s=msg.linear.x,
            angular_rad_s=msg.angular.z,
            wheel_separation_m=self._wheel_sep,
            meters_per_motor_turn=self._transmission.meters_per_motor_turn,
            max_wheel_speed_m_s=self._max_speed_ms,
        )

        velocity_allowed = self._estop.allows_velocity(
            command.left_rpm, command.right_rpm
        )
        with self._lock:
            if (
                not self._shutting_down
                and not self._stop_fast
                and velocity_allowed
            ):
                self._desired_left = command.left_rpm
                self._desired_right = command.right_rpm
                self._last_cmd_ts = time.monotonic()

    def _srv_switch(self, request, response):
        if self._estop.inhibited:
            response.success = False
            response.message = "backend switch inhibited while e-stop is active"
            return response
        ok, msg = self._activate_backend(request.backend)
        response.success = ok
        response.message = msg
        return response

    def _srv_stop(self, request, response):
        estop = self._estop.snapshot()
        self.get_logger().info(f"Stop service called (estop={estop.phase.value})")
        with self._lock:
            self._desired_left = 0.0
            self._desired_right = 0.0
            self._last_cmd_ts = time.monotonic()
            self._stop_fast = False
        response.success = not estop.inhibited
        response.message = (
            "stopped"
            if not estop.inhibited
            else "e-stop remains active; use the resume service"
        )
        return response

    def _srv_resume(self, request, response):
        """Begin an asynchronous, acknowledged e-stop release."""
        snapshot = self._estop.snapshot()
        if snapshot.phase is EmergencyStopPhase.CLEAR:
            response.success = True
            response.message = "e-stop release confirmed"
            return response
        if snapshot.phase is EmergencyStopPhase.RELEASING:
            response.success = False
            response.message = "e-stop release pending hardware acknowledgement"
            return response

        with self._lock:
            self._desired_left = 0.0
            self._desired_right = 0.0
            self._actual_left = 0.0
            self._actual_right = 0.0
            self._last_cmd_ts = time.monotonic()
            self._mks_commands.clear_success()

        token = self._estop.begin_release(
            time.monotonic(), self._estop_release_timeout
        )
        self._estop_release_token = token
        if token is None:
            response.success = True
            response.message = "e-stop release confirmed"
            return response

        if self._backend_name == "mks":
            if not self._mks_release_estop_cli.service_is_ready():
                self._estop.fail_release(
                    token, "hardware release service unavailable"
                )
                response.success = False
                response.message = "hardware release service unavailable"
                return response
            future = self._mks_release_estop_cli.call_async(Trigger.Request())
            self._estop_release_future = future
            future.add_done_callback(
                lambda completed, release_token=token: self._on_release_done(
                    release_token, completed
                )
            )
        else:
            self._finish_backend_release(token, hardware_confirmed=True)

        response.success = False
        response.message = "e-stop release pending hardware acknowledgement"
        return response

    def _on_release_done(self, token: int, future) -> None:
        if token != self._estop_release_token:
            return
        self._estop_release_future = None
        hardware_confirmed, reason = resolve_trigger_future(future)
        if not hardware_confirmed:
            if self._estop.fail_release(token, reason):
                self.get_logger().error(
                    f"E-stop release failed; motion remains inhibited: {reason}"
                )
                self._reinforce_hardware_estop()
            return
        self._finish_backend_release(token, hardware_confirmed=True)

    def _finish_backend_release(
        self, token: int, hardware_confirmed: bool
    ) -> None:
        if not hardware_confirmed:
            self._estop.fail_release(token, "hardware release not confirmed")
            return
        snapshot = self._estop.snapshot()
        if (
            snapshot.phase is not EmergencyStopPhase.RELEASING
            or snapshot.release_token != token
        ):
            return
        backend_ok = self._backend is not None and self._backend.resume()
        if not backend_ok:
            self._estop.fail_release(token, "backend resume failed")
            self._reinforce_hardware_estop()
            return
        if not self._estop.confirm_release(token):
            # A concurrent e-stop invalidated this release while the backend
            # was resuming. Reassert the stop before returning.
            self._backend.emergency_stop()
            return
        with self._lock:
            self._desired_left = 0.0
            self._desired_right = 0.0
            self._actual_left = 0.0
            self._actual_right = 0.0
            self._last_cmd_ts = time.monotonic()
            self._mks_commands.clear_success()
        self._estop_release_token = None
        self.get_logger().info("E-stop release confirmed; zero command retained")

    def _reinforce_hardware_estop(self) -> None:
        if self._mks_estop_cli.service_is_ready():
            self._mks_estop_cli.call_async(Trigger.Request())
        if self._backend:
            self._backend.emergency_stop()

    def _srv_stop_fast(self, request, response):
        # Hard e-stop sequence:
        #  1. Fire the hardware-level MKS REG_EMERGENCY_STOP (0xF7) on both
        #     wheel motors before anything else — this is the lowest-latency
        #     way to halt them, independent of any ROS ramp.
        #  2. Zero both desired AND actual so the next control-loop tick
        #     can't ramp from the old value and overwrite the 0.
        #  3. Have the backend re-send 0 via the normal path as a belt-and-
        #     suspenders measure.
        self._estop.activate()
        self._estop_release_token = None
        release_future = self._estop_release_future
        self._estop_release_future = None
        if release_future is not None:
            try:
                self._mks_release_estop_cli.remove_pending_request(release_future)
                release_future.cancel()
            except Exception:
                pass
        with self._lock:
            self._desired_left = 0.0
            self._desired_right = 0.0
            self._actual_left = 0.0
            self._actual_right = 0.0
            self._last_cmd_ts = time.monotonic()
            self._stop_fast = True
            # Force the next steady-state 0 to be transmitted (avoid dedup
            # swallowing it on the next control-loop tick).
            self._mks_commands.clear_success()
        self._reinforce_hardware_estop()
        resume_btn = self._resume_button_hint()
        self.get_logger().warn(
            f"E-STOP activated. Hold '{resume_btn}' for 1.5 s with neutral sticks "
            "or click Resume in the web UI."
        )
        response.success = True
        response.message = "emergency stop"
        return response

    def _resume_button_hint(self) -> str:
        """Best-effort hint of which gamepad button currently clears the e-stop."""
        try:
            from pathlib import Path
            import json
            cfg_path = Path.home() / ".config" / "horseshitbot" / "controller_config.json"
            if cfg_path.exists():
                cfg = json.loads(cfg_path.read_text())
                for btn, action in (cfg.get("buttons") or {}).items():
                    if action == "resume_estop":
                        return btn
        except Exception:
            pass
        return "RT"

    # ── diagnostics ────────────────────────────────────────────

    def _current_tick(self):
        if self._backend:
            try:
                self._current_left, self._current_right = self._backend.get_currents()
            except Exception:
                self._current_left = self._current_right = None
        else:
            self._current_left = self._current_right = None

    def _diag_tick(self):
        if self._backend:
            try:
                self._backend_diag = self._backend.get_diagnostics()
            except Exception:
                self._backend_diag = {}
        else:
            self._backend_diag = {}

    # ── control loop ─────────────────────────────────────────────

    def _control_loop(self):
        now = time.monotonic()
        self._mks_commands.expire_timeouts(now)
        if self._estop.expire(now):
            self._estop_release_token = None
            future = self._estop_release_future
            self._estop_release_future = None
            if future is not None:
                try:
                    self._mks_release_estop_cli.remove_pending_request(future)
                    future.cancel()
                except Exception:
                    pass
            self.get_logger().error(
                "E-stop release timed out; motion remains inhibited"
            )
            self._reinforce_hardware_estop()
        dt = now - self._last_tick
        self._last_tick = now

        estop = self._estop.snapshot()
        with self._lock:
            stop_fast = (
                self._stop_fast or self._shutting_down or estop.inhibited
            )
            age = now - self._last_cmd_ts
            desired_left, desired_right, expired = apply_velocity_watchdog(
                self._desired_left,
                self._desired_right,
                age,
                self._watchdog,
                inhibited=stop_fast,
            )
            if expired:
                self._desired_left = desired_left
                self._desired_right = desired_right
            dl = desired_left
            dr = desired_right

        if stop_fast:
            # E-stop: bypass the ramp entirely so we don't gradually decelerate.
            # _actual was already zeroed in _srv_stop_fast; keep it pinned at 0
            # until the e-stop is cleared by acknowledged release.
            self._actual_left = 0.0
            self._actual_right = 0.0
        elif dl == 0.0 and dr == 0.0:
            # Joystick released (or watchdog tripped): snap _actual to 0 in
            # one tick. _mks_set_speed sends acc=0 with rpm=0 so the MKS
            # controller stops immediately (see MKS manual §6.5 stop command).
            self._actual_left = 0.0
            self._actual_right = 0.0
        else:
            # Passthrough: no ROS-side ramp. During spot rotation both wheels
            # were stepping every 20 ms (2×50 Hz Modbus writes), flooding the
            # single-threaded mks_bus_node and causing multi-second lag. The
            # motor's wheel_acc_reg (255) already smooths each step in ~96 ms.
            self._actual_left = dl
            self._actual_right = dr

        if self._backend:
            try:
                self._backend.send_velocity(self._actual_left, self._actual_right)
            except Exception:
                pass

        # Odometry integration from actual (ramped) RPM
        self._update_odometry(self._actual_left, self._actual_right, dt)

        if stop_fast and self._actual_left == 0.0 and self._actual_right == 0.0:
            with self._lock:
                self._stop_fast = False

        import json
        payload = {
            "backend": self._backend_name,
            "left_rpm": round(self._actual_left, 1),
            "right_rpm": round(self._actual_right, 1),
            "meters_per_motor_turn": self._transmission.meters_per_motor_turn,
            "max_speed_ms": self._max_speed_ms,
            "stopping": stop_fast,
            "estopped": estop.inhibited,
            "estop_state": estop.phase.value,
            "estop_release_pending": (
                estop.phase is EmergencyStopPhase.RELEASING
            ),
            "estop_release_error": estop.error,
            "error": self._backend_error,
        }
        if self._current_left is not None:
            payload["current_left"] = round(self._current_left, 2)
        if self._current_right is not None:
            payload["current_right"] = round(self._current_right, 2)
        if self._backend_diag:
            payload["diag"] = self._backend_diag
        status = json.dumps(payload)
        msg = String()
        msg.data = status
        self._status_pub.publish(msg)

    def shutdown(self, timeout_sec: float = 1.5) -> bool:
        """Best-effort acknowledged zero command during normal shutdown."""
        with self._lock:
            self._shutting_down = True
            self._desired_left = 0.0
            self._desired_right = 0.0
            self._actual_left = 0.0
            self._actual_right = 0.0

        if self._backend_name != "mks" or not self._backend:
            if self._backend:
                self._backend.stop()
            return True

        motor_ids = [self._p_int("id_left"), self._p_int("id_right")]
        if not rclpy.ok():
            try:
                self._backend.stop()
            except Exception as exc:
                self.get_logger().warning(
                    f"ROS context unavailable; backend stop failed: {exc}"
                )
            return False

        deadline = time.monotonic() + max(0.0, timeout_sec)
        while time.monotonic() < deadline:
            self._backend.send_velocity(0.0, 0.0)
            if self._mks_commands.is_stopped(motor_ids):
                return True
            if not rclpy.ok():
                break
            rclpy.spin_once(self, timeout_sec=0.02)

        self.get_logger().warning(
            "Timed out waiting for acknowledged zero-speed wheel commands"
        )
        return False

    def _update_odometry(self, left_rpm: float, right_rpm: float, dt: float):
        """Integrate commanded motor RPMs into odometry and publish."""
        v_linear, v_angular = self._transmission.motor_rpms_to_twist(
            left_rpm, right_rpm, self._wheel_sep
        )

        self._odom_theta += v_angular * dt
        self._odom_x += v_linear * math.cos(self._odom_theta) * dt
        self._odom_y += v_linear * math.sin(self._odom_theta) * dt

        now = self.get_clock().now().to_msg()

        # Quaternion from yaw
        cy = math.cos(self._odom_theta * 0.5)
        sy = math.sin(self._odom_theta * 0.5)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = self._odom_x
        odom.pose.pose.position.y = self._odom_y
        odom.pose.pose.orientation.z = sy
        odom.pose.pose.orientation.w = cy
        odom.twist.twist.linear.x = v_linear
        odom.twist.twist.angular.z = v_angular
        self._odom_pub.publish(odom)

        if self._publish_odom_tf:
            tf = TransformStamped()
            tf.header.stamp = now
            tf.header.frame_id = self._odom_frame
            tf.child_frame_id = self._base_frame
            tf.transform.translation.x = self._odom_x
            tf.transform.translation.y = self._odom_y
            tf.transform.rotation.z = sy
            tf.transform.rotation.w = cy
            self._tf_broadcaster.sendTransform(tf)


def main(args=None):
    # Keep the ROS context alive while KeyboardInterrupt runs the bounded
    # acknowledged-stop sequence below. ROS shutdown happens afterward.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    previous_sigterm = signal.signal(signal.SIGTERM, _request_clean_shutdown)
    node = WheelDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.shutdown()
        except Exception as exc:
            node.get_logger().warning(f"Wheel shutdown stop failed: {exc}")
        if node._backend:
            try:
                node._backend.disconnect()
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        signal.signal(signal.SIGTERM, previous_sigterm)
