"""
Web Dashboard Node — runs a FastAPI server alongside an rclpy node,
providing a REST + WebSocket API for live status, parameter tuning,
and robot control from a browser.
"""

from __future__ import annotations

import asyncio
import subprocess
from typing import Optional
import json
import os
import shutil
import tarfile
import tempfile
import threading
import time
from datetime import datetime
from io import BytesIO
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSReliabilityPolicy,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
)
from std_msgs.msg import String, Float32

from horseshitbot_interfaces.msg import ActuatorState as ActuatorStateMsg
from horseshitbot_interfaces.srv import MksMoveTurns, MksSetCurrent, ActuatorCommand, SwitchBackend
from std_srvs.srv import Trigger

try:
    from nav_msgs.msg import Odometry as RosOdometry
    from sensor_msgs.msg import Image as RosImage, Imu as RosImu
    _HAS_SENSOR_MSGS = True
except ImportError:
    _HAS_SENSOR_MSGS = False

try:
    from sensor_msgs.msg import BatteryState as RosBatteryState
    _HAS_BATTERY_MSG = True
except ImportError:
    _HAS_BATTERY_MSG = False

try:
    import cv2
    _HAS_CV2 = True
except ImportError:
    _HAS_CV2 = False

try:
    import uvicorn
    from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
    from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, StreamingResponse
    from fastapi.staticfiles import StaticFiles
    from pydantic import BaseModel

    _HAS_FASTAPI = True
except ImportError:
    _HAS_FASTAPI = False

from ..drivers import network_manager as netmgr
from ..drivers import bluetooth_helper as bth
from ..drivers.gamepad_safety import (
    CONTROLLER_CONFIG_VERSION,
    PreviewEventBuffer,
    config_migration_required,
    find_repo_controller_config,
)
from ..web.assets import AssetVersions
from ..web.telemetry import (
    battery_percent_from_fraction,
    battery_percent_from_json,
    battery_view,
    camera_status,
    imu_orientation_available,
    telemetry_health as telemetry_health_for_value,
)

# Browsers would otherwise keep running a cached app.js after a rebuild;
# "no-cache" still lets them revalidate cheaply with the ETag.
_REVALIDATE_HEADERS = {"Cache-Control": "no-cache"}

if _HAS_FASTAPI:
    class _RevalidatingStaticFiles(StaticFiles):
        def file_response(self, *args, **kwargs):
            response = super().file_response(*args, **kwargs)
            response.headers.update(_REVALIDATE_HEADERS)
            return response


def _read_thermal_zones() -> list[dict]:
    """Read all thermal zones from sysfs (Jetson / any Linux board)."""
    zones = []
    thermal_base = Path("/sys/class/thermal")
    if not thermal_base.is_dir():
        return zones
    for zdir in sorted(thermal_base.iterdir()):
        if not zdir.name.startswith("thermal_zone"):
            continue
        try:
            zone_type = (zdir / "type").read_text().strip()
            temp_mc = int((zdir / "temp").read_text().strip())
            temp_c = temp_mc / 1000.0
        except Exception:
            continue
        zones.append({"zone": zdir.name, "type": zone_type, "temp_c": round(temp_c, 1)})
    return zones


def _read_cpu_times() -> tuple[int, int] | None:
    """Return (total_ticks, idle_ticks) from /proc/stat."""
    try:
        first_line = Path("/proc/stat").read_text().splitlines()[0]
        fields = [int(value) for value in first_line.split()[1:]]
        if len(fields) < 4:
            return None
        idle = fields[3] + (fields[4] if len(fields) > 4 else 0)
        return sum(fields), idle
    except Exception:
        return None


def _read_memory_gb() -> tuple[float | None, float | None]:
    """Return used and total RAM in GiB from /proc/meminfo."""
    values: dict[str, int] = {}
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            key, raw = line.split(":", 1)
            values[key] = int(raw.strip().split()[0])
    except Exception:
        return None, None

    total_kb = values.get("MemTotal")
    available_kb = values.get("MemAvailable")
    if total_kb is None:
        return None, None
    if available_kb is None:
        available_kb = (
            values.get("MemFree", 0)
            + values.get("Buffers", 0)
            + values.get("Cached", 0)
        )

    used_kb = max(0, total_kb - available_kb)
    divisor = 1024.0 * 1024.0
    return used_kb / divisor, total_kb / divisor


def _read_gpu_percent() -> float | None:
    """Read Jetson GPU utilisation from known sysfs locations.

    Jetson commonly exposes a value in the range 0..1000, where 1000 is 100%.
    Some kernels expose 0..100 instead.
    """
    candidates = [
        Path("/sys/devices/gpu.0/load"),
        Path("/sys/devices/platform/17000000.gpu/load"),
        Path("/sys/class/devfreq/17000000.gpu/load"),
    ]

    for base in (Path("/sys/devices/platform"), Path("/sys/class/devfreq")):
        if not base.is_dir():
            continue
        try:
            candidates.extend(base.glob("*gpu*/load"))
            candidates.extend(base.glob("*gpu*/device/load"))
        except Exception:
            pass

    seen: set[str] = set()
    for candidate in candidates:
        key = str(candidate)
        if key in seen:
            continue
        seen.add(key)
        try:
            raw = float(candidate.read_text().strip())
        except Exception:
            continue

        if raw < 0:
            continue
        percent = raw / 10.0 if raw > 100.0 else raw
        return round(max(0.0, min(100.0, percent)), 1)

    return None


def _read_uptime_seconds() -> float | None:
    try:
        return float(Path("/proc/uptime").read_text().split()[0])
    except Exception:
        return None


class _SystemMetricsSampler:
    """Stateful CPU sampler plus stateless memory/storage/GPU readers."""

    def __init__(self):
        self._previous_cpu = _read_cpu_times()

    def sample(self) -> dict:
        current_cpu = _read_cpu_times()
        cpu_percent = None

        if self._previous_cpu is not None and current_cpu is not None:
            total_delta = current_cpu[0] - self._previous_cpu[0]
            idle_delta = current_cpu[1] - self._previous_cpu[1]
            if total_delta > 0:
                cpu_percent = 100.0 * (1.0 - idle_delta / total_delta)
                cpu_percent = round(max(0.0, min(100.0, cpu_percent)), 1)

        if current_cpu is not None:
            self._previous_cpu = current_cpu

        memory_used_gb, memory_total_gb = _read_memory_gb()

        try:
            disk = shutil.disk_usage("/")
            storage_used_gb = disk.used / (1024.0 ** 3)
            storage_total_gb = disk.total / (1024.0 ** 3)
            storage_free_gb = disk.free / (1024.0 ** 3)
        except Exception:
            storage_used_gb = None
            storage_total_gb = None
            storage_free_gb = None

        gpu_percent = _read_gpu_percent()

        return {
            "sampled_at": time.time(),
            "cpu_percent": cpu_percent,
            "gpu_percent": gpu_percent,
            "gpu_available": gpu_percent is not None,
            "memory_used_gb": (
                round(memory_used_gb, 2)
                if memory_used_gb is not None
                else None
            ),
            "memory_total_gb": (
                round(memory_total_gb, 2)
                if memory_total_gb is not None
                else None
            ),
            "storage_used_gb": (
                round(storage_used_gb, 2)
                if storage_used_gb is not None
                else None
            ),
            "storage_total_gb": (
                round(storage_total_gb, 2)
                if storage_total_gb is not None
                else None
            ),
            "storage_free_gb": (
                round(storage_free_gb, 2)
                if storage_free_gb is not None
                else None
            ),
            "uptime_sec": _read_uptime_seconds(),
        }




STATIC_DIR = Path(__file__).parent.parent / "web" / "static"

_CONFIG_DIR = Path.home() / ".config" / "horseshitbot"
_CONFIG_FILE = _CONFIG_DIR / "controller_config.json"

def _find_repo_config() -> Path | None:
    """Walk up from __file__ to find the git repo root, then return the
    source config path.  Works whether running from source or install/."""
    return find_repo_controller_config(Path(__file__))

_REPO_CONFIG_FILE = _find_repo_config()

DEFAULT_BUTTON_MAP = {
    "A": "perception_bag_recording",
    "B": "mapping_bag_recording",
    "X": "stop_actuators",
    "Y": "stop_wheels",
    "LB": "lift_up",
    "RB": "brush",
    "LT": "lift_down",
    "RT": "resume_estop",
    "L3": "none",
    "R3": "e_stop",
    "D-Pad Up": "bin_door",
    "D-Pad Down": "none",
    "D-Pad Left": "toggle_camera_preview",
    "D-Pad Right": "toggle_lidar_preview",
    "Options": "none",
    "Menu": "reference_all",
    "Logo": "toggle_controls",
}

AVAILABLE_ACTIONS = {
    "e_stop": "E-STOP (fast stop)",
    "resume_estop": "Resume E-STOP (hold 1.5 s)",
    "stop_wheels": "Stop wheels (gentle)",
    "stop_actuators": "Stop all actuators",
    "brush": "Brush deploy (hold)",
    "bin_door": "Bin door open (hold)",
    "lift_up": "Lift up (hold)",
    "lift_down": "Lift down (hold)",
    "reference_all": "Reference all actuators",
    "perception_bag_recording": "Perception bag recording",
    "mapping_bag_recording": "Mapping bag recording",
    "toggle_camera_preview": "Toggle camera web preview",
    "toggle_lidar_preview": "Toggle LiDAR web preview",
    "toggle_controls": "Toggle TFT controls",
    "none": "Unassigned",
}

_RECORDER_PROFILES = {
    "perception": {
        "node_name": "perception_recorder",
        "topics_file": "perception_bag_topics.json",
    },
    "mapping": {
        "node_name": "mapping_recorder",
        "topics_file": "mapping_bag_topics.json",
    },
}

BUTTON_NAMES = [
    "A", "B", "X", "Y",
    "LB", "RB", "LT", "RT",
    "L3", "R3",
    "D-Pad Up", "D-Pad Down", "D-Pad Left", "D-Pad Right",
    "Options", "Menu", "Logo",
]

AXIS_INFO = {
    "L Stick": "Drive (fwd/back + turn)",
    "R Stick": "Not assigned",
}


class ParamUpdate(BaseModel):
    params: dict


class ControllerConfigUpdate(BaseModel):
    buttons: dict[str, str]


class ControllerDefaultsReset(BaseModel):
    confirmed: bool = False


class WifiConnectBody(BaseModel):
    ssid: str
    password: str = ""
    iface: str = ""


class StaticIpBody(BaseModel):
    ip: str
    prefix: int = 24
    gateway: str = ""
    dns: str = ""


class DhcpServerBody(BaseModel):
    enabled: bool
    range_start: str = ""
    range_end: str = ""
    lease_time: str = "12h"


class ApModeBody(BaseModel):
    enabled: bool
    ssid: str = "HorseShitBot"
    password: str = ""
    band: str = "bg"
    channel: int = 0


def _load_config() -> dict:
    if _CONFIG_FILE.exists():
        try:
            with open(_CONFIG_FILE) as f:
                return json.load(f)
        except Exception:
            pass
    return {
        "version": CONTROLLER_CONFIG_VERSION,
        "buttons": dict(DEFAULT_BUTTON_MAP),
    }


def _save_config(cfg: dict) -> None:
    _CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    cfg = dict(cfg)
    cfg["version"] = CONTROLLER_CONFIG_VERSION
    with open(_CONFIG_FILE, "w") as f:
        json.dump(cfg, f, indent=2)


_DEPTH_MIN_MM = 200   # 0.2 m — closer is clipped
_DEPTH_MAX_MM = 3000  # 3.0 m — farther is clipped


class _RosBridge:
    """Thin glue between rclpy subscriptions and the FastAPI async world."""

    def __init__(self, ros_node: Node):
        self.node = ros_node
        self._lock = threading.Lock()
        self._state: dict = {
            "wheel_status": {},
            "mks_bus": {},
            "lift": {},
            "brush": {},
            "bin_door": {},
            "perception_recorder": {},
            "mapping_recorder": {},
            "gamepad": {},
            "network": [],
            "thermals": [],
            "system_metrics": {},
            "battery": {},
            "lidar": {},
            "lidar_points": [],
            "imu": {},
            "odom": {},
        }
        self._ws_clients: list[WebSocket] = []
        self._preview_events = PreviewEventBuffer()

        self._frame_lock = threading.Lock()
        self._color_frame: np.ndarray | None = None
        self._depth_frame: np.ndarray | None = None
        # time.monotonic() of the last successfully decoded frame per stream.
        self._color_received_at: float | None = None
        self._depth_received_at: float | None = None

        self._start_network_poller()
        self._start_thermal_poller()
        self._start_system_metrics_poller()

        ros_node.create_subscription(String, "/wheel_status", self._cb_wheel, 10)
        ros_node.create_subscription(String, "/mks_bus/status", self._cb_mks_bus, 10)
        ros_node.create_subscription(ActuatorStateMsg, "/lift/state", lambda m: self._cb_actuator("lift", m), 10)
        ros_node.create_subscription(ActuatorStateMsg, "/brush/state", lambda m: self._cb_actuator("brush", m), 10)
        ros_node.create_subscription(ActuatorStateMsg, "/bin_door/state", lambda m: self._cb_actuator("bin_door", m), 10)
        ros_node.create_subscription(String, "/perception_recorder/status",
                                     lambda m: self._cb_bag_recorder("perception_recorder", m), 10)
        ros_node.create_subscription(String, "/mapping_recorder/status",
                                     lambda m: self._cb_bag_recorder("mapping_recorder", m), 10)
        ros_node.create_subscription(String, "/gamepad/status", self._cb_gamepad, 10)
        ros_node.create_subscription(
            String,
            "/gamepad/preview_command",
            self._cb_preview_command,
            10,
        )

        # Optional robot-power inputs. These subscriptions are harmless when
        # no battery/Modbus node is publishing yet.
        ros_node.create_subscription(Float32, "/battery/voltage", self._cb_battery_voltage, 10)
        ros_node.create_subscription(String, "/battery/status_json", self._cb_battery_json, 10)
        if _HAS_BATTERY_MSG:
            ros_node.create_subscription(
                RosBatteryState,
                "/battery/status",
                self._cb_battery_state,
                10,
            )

        ros_node.create_subscription(String, "/lidar/status", self._cb_lidar_status, 10)
        ros_node.create_subscription(String, "/lidar/points", self._cb_lidar_points, 10)

        if _HAS_SENSOR_MSGS:
            qos_be = QoSProfile(
                reliability=QoSReliabilityPolicy.BEST_EFFORT,
                durability=QoSDurabilityPolicy.VOLATILE,
                history=QoSHistoryPolicy.KEEP_LAST, depth=1,
            )
            qos_rel = QoSProfile(
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.VOLATILE,
                history=QoSHistoryPolicy.KEEP_LAST, depth=1,
            )
            ros_node.create_subscription(
                RosImu, "/imu/data_raw", self._cb_imu, qos_be
            )
            ros_node.create_subscription(
                RosOdometry, "/odom", self._cb_odom, qos_rel
            )
            for qos in (qos_be, qos_rel):
                ros_node.create_subscription(RosImage, "/camera/color/image_raw", self._cb_color, qos)
                ros_node.create_subscription(RosImage, "/camera/aligned_depth_to_color/image_raw", self._cb_depth, qos)

    def _start_network_poller(self):
        def _loop():
            while True:
                try:
                    ifaces = [i.to_dict() for i in netmgr.get_interfaces()]
                except Exception:
                    ifaces = []
                with self._lock:
                    self._state["network"] = ifaces
                time.sleep(10)
        t = threading.Thread(target=_loop, daemon=True)
        t.start()

    def _start_thermal_poller(self):
        def _loop():
            while True:
                try:
                    zones = _read_thermal_zones()
                except Exception:
                    zones = []
                with self._lock:
                    self._state["thermals"] = zones
                time.sleep(5)
        t = threading.Thread(target=_loop, daemon=True)
        t.start()

    def _start_system_metrics_poller(self):
        """Collect host metrics without blocking ROS callbacks or FastAPI."""
        sampler = _SystemMetricsSampler()

        def _loop():
            while True:
                try:
                    metrics = sampler.sample()
                except Exception as exc:
                    metrics = {
                        "sampled_at": time.time(),
                        "error": str(exc),
                    }

                with self._lock:
                    self._state["system_metrics"] = metrics

                time.sleep(1.0)

        t = threading.Thread(target=_loop, daemon=True)
        t.start()


    def _cb_wheel(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            data = {"raw": msg.data}
        data["_received_at"] = time.time()
        with self._lock:
            self._state["wheel_status"] = data

    def _cb_mks_bus(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            data = {"raw": msg.data}
        data["_received_at"] = time.time()
        with self._lock:
            self._state["mks_bus"] = data

    def _cb_actuator(self, name: str, msg: ActuatorStateMsg):
        data = {
            "state": int(msg.state),
            "is_referenced": msg.is_referenced,
            "direction": msg.direction,
            "speed_rpm": msg.speed_rpm,
            "error_message": msg.error_message,
        }
        with self._lock:
            self._state[name] = data

    def _cb_bag_recorder(self, key: str, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            data = {"raw": msg.data}

        data["_received_at"] = time.time()

        with self._lock:
            self._state[key] = data

    def _cb_gamepad(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            data = {"raw": msg.data}
        with self._lock:
            self._state["gamepad"] = data

    def _cb_preview_command(self, msg: String):
        with self._lock:
            event = self._preview_events.publish(msg.data)
        if event is None:
            self.node.get_logger().warning(
                f"Ignoring unknown preview command: {msg.data}"
            )

    def preview_cursor(self) -> int:
        with self._lock:
            return self._preview_events.cursor

    def preview_events_after(self, cursor: int) -> list[dict[str, object]]:
        with self._lock:
            return self._preview_events.after(cursor)

    def _merge_battery(self, update: dict):
        with self._lock:
            current = dict(self._state.get("battery", {}))
            current.update(update)
            current["updated_at"] = time.time()
            self._state["battery"] = current

    def _cb_battery_voltage(self, msg: Float32):
        self._merge_battery({
            "voltage": float(msg.data),
            "source": "/battery/voltage",
        })

    def _cb_battery_json(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            data = {"raw": msg.data}

        if isinstance(data, dict) and ("percentage" in data or "percent" in data):
            data["percent"] = battery_percent_from_json(data)

        data.setdefault("source", "/battery/status_json")
        self._merge_battery(data)

    def _cb_battery_state(self, msg):
        data = {
            "source": "/battery/status",
            "voltage": (
                float(msg.voltage)
                if np.isfinite(float(msg.voltage))
                else None
            ),
            "current": (
                float(msg.current)
                if np.isfinite(float(msg.current))
                else None
            ),
            "temperature": (
                float(msg.temperature)
                if np.isfinite(float(msg.temperature))
                else None
            ),
            "percent": battery_percent_from_fraction(msg.percentage),
            "present": bool(msg.present),
            "power_supply_status": int(msg.power_supply_status),
            "power_supply_health": int(msg.power_supply_health),
        }
        self._merge_battery(data)

    def _cb_lidar_status(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            data = {"raw": msg.data}
        data["_received_at"] = time.time()
        with self._lock:
            self._state["lidar"] = data

    def _cb_lidar_points(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            data = []
        with self._lock:
            self._state["lidar_points"] = data

    def _cb_imu(self, msg: RosImu):
        data = {
            "frame_id": msg.header.frame_id,
            "angular_velocity": {
                "x": float(msg.angular_velocity.x),
                "y": float(msg.angular_velocity.y),
                "z": float(msg.angular_velocity.z),
            },
            "linear_acceleration": {
                "x": float(msg.linear_acceleration.x),
                "y": float(msg.linear_acceleration.y),
                "z": float(msg.linear_acceleration.z),
            },
            "orientation_available": imu_orientation_available(
                msg.orientation_covariance
            ),
            "_received_at": time.time(),
        }
        if data["orientation_available"]:
            data["orientation"] = {
                "x": float(msg.orientation.x),
                "y": float(msg.orientation.y),
                "z": float(msg.orientation.z),
                "w": float(msg.orientation.w),
            }
        with self._lock:
            self._state["imu"] = data

    def _cb_odom(self, msg: RosOdometry):
        data = {
            "frame_id": msg.header.frame_id,
            "child_frame_id": msg.child_frame_id,
            "position": {
                "x": float(msg.pose.pose.position.x),
                "y": float(msg.pose.pose.position.y),
            },
            "linear_velocity_m_s": float(msg.twist.twist.linear.x),
            "angular_velocity_rad_s": float(msg.twist.twist.angular.z),
            "_received_at": time.time(),
        }
        with self._lock:
            self._state["odom"] = data

    def _cb_color(self, msg: RosImage):
        try:
            frame = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            with self._frame_lock:
                self._color_frame = frame
                self._color_received_at = time.monotonic()
        except Exception:
            pass

    def _cb_depth(self, msg: RosImage):
        try:
            depth = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            with self._frame_lock:
                self._depth_received_at = time.monotonic()
            invalid = depth == 0
            clamped = np.clip(depth.astype(np.float32), _DEPTH_MIN_MM, _DEPTH_MAX_MM)
            depth_8u = ((clamped - _DEPTH_MIN_MM) * (255.0 / (_DEPTH_MAX_MM - _DEPTH_MIN_MM))).astype(np.uint8)
            if _HAS_CV2:
                colorized = cv2.applyColorMap(depth_8u, cv2.COLORMAP_TURBO)
                colorized[invalid] = 0
                colorized = cv2.cvtColor(colorized, cv2.COLOR_BGR2RGB)
            else:
                depth_8u[invalid] = 0
                colorized = np.stack([depth_8u, depth_8u, depth_8u], axis=-1)
            with self._frame_lock:
                self._depth_frame = colorized
        except Exception:
            pass

    def get_color_frame(self) -> np.ndarray | None:
        with self._frame_lock:
            return self._color_frame.copy() if self._color_frame is not None else None

    def get_depth_frame(self) -> np.ndarray | None:
        with self._frame_lock:
            return self._depth_frame.copy() if self._depth_frame is not None else None

    def camera_status(self) -> dict:
        with self._frame_lock:
            color_at, depth_at = self._color_received_at, self._depth_received_at
        return camera_status(time.monotonic(), color_at, depth_at)

    def battery_status(self) -> dict:
        with self._lock:
            battery = dict(self._state.get("battery", {}))
        return battery_view(battery, time.time())

    def snapshot(self) -> dict:
        with self._lock:
            data = dict(self._state)
        now = time.time()
        telemetry_health = {}
        for key in ("wheel_status", "mks_bus", "lidar", "imu", "odom"):
            value = dict(data.get(key) or {})
            health = telemetry_health_for_value(key, value, now)
            value["_health"] = health
            data[key] = value
            telemetry_health[key] = health
        data["telemetry_health"] = telemetry_health
        data["camera"] = self.camera_status()
        data["battery"] = self.battery_status()
        return data





class WebDashboardNode(Node):
    def __init__(self):
        super().__init__("web_dashboard_node")

        self.declare_parameter("host", "0.0.0.0")
        self.declare_parameter("port", 8080)
        self.declare_parameter("bag_output_dir", "~/rosbags")

        self._host = self.get_parameter("host").get_parameter_value().string_value
        self._port = self.get_parameter("port").get_parameter_value().integer_value
        self._bag_dir = Path(os.path.expanduser(
            self.get_parameter("bag_output_dir").get_parameter_value().string_value
        ))

        if not _HAS_FASTAPI:
            self.get_logger().error("fastapi/uvicorn not installed — dashboard disabled")
            return

        self._bridge = _RosBridge(self)

        self._rec_clients: dict[str, dict] = {}
        for profile, info in _RECORDER_PROFILES.items():
            node_name = info["node_name"]
            self._rec_clients[profile] = {
                "start": self.create_client(Trigger, f"/{node_name}/start_recording"),
                "stop": self.create_client(Trigger, f"/{node_name}/stop_recording"),
                "topics_file": _CONFIG_DIR / info["topics_file"],
            }
        self._lidar_start_cli = self.create_client(Trigger, "/lidar_node/start_scan")
        self._lidar_stop_cli = self.create_client(Trigger, "/lidar_node/stop_scan")
        self._mks_move_cli = self.create_client(MksMoveTurns, "/mks/move_turns")
        self._mks_current_cli = self.create_client(MksSetCurrent, "/mks/set_current")
        self._mks_save_defaults_cli = self.create_client(Trigger, "/mks/save_current_defaults")
        self._mks_scan_cli = self.create_client(Trigger, "/mks/scan")
        # Generic per-action service clients, created lazily by /api/command/...
        self._action_clis: dict[str, object] = {}
        # Pre-create wheel_driver_node clients so the first Resume / E-Stop
        # click from the web UI doesn't lose the race with ROS discovery.
        for _name in (
            "/wheel_driver_node/stop",
            "/wheel_driver_node/stop_fast",
            "/wheel_driver_node/resume",
        ):
            self._action_clis[_name] = self.create_client(Trigger, _name)
        self._config_pub = self.create_publisher(String, "/gamepad/config", 10)

        self._app = self._build_app()

        self._server_thread = threading.Thread(target=self._run_server, daemon=True)
        self._server_thread.start()

        self.get_logger().info(f"Web dashboard at http://{self._host}:{self._port}")

    def _get_or_create_action_client(self, srv_name: str, action: str):
        """Lazily create (and cache) a service client for a per-node action."""
        cached = self._action_clis.get(srv_name)
        if cached is not None:
            return cached
        if action in ("stop", "stop_fast", "resume", "reference"):
            srv_type = Trigger
        elif action in ("open", "close"):
            srv_type = ActuatorCommand
        else:
            return None
        try:
            cli = self.create_client(srv_type, srv_name)
        except Exception as exc:
            self.get_logger().error(f"create_client({srv_name}) failed: {exc}")
            return None
        self._action_clis[srv_name] = cli
        return cli

    def _build_app(self) -> FastAPI:
        app = FastAPI(title="HorseShitBot Dashboard")

        if STATIC_DIR.exists():
            app.mount("/static", _RevalidatingStaticFiles(directory=str(STATIC_DIR)), name="static")

        bridge = self._bridge
        ros_node = self

        @app.exception_handler(Exception)
        async def _global_exception_handler(request: Request, exc: Exception):
            return JSONResponse(
                {"success": False, "message": f"Internal error: {exc}"},
                status_code=500,
            )

        assets = AssetVersions(STATIC_DIR)

        @app.get("/")
        async def index():
            if (STATIC_DIR / "index.html").exists():
                return HTMLResponse(assets.render_index(), headers=_REVALIDATE_HEADERS)
            return {"message": "HorseShitBot Dashboard — no index.html found"}

        @app.get("/api/frontend-version")
        async def frontend_version():
            return {
                "version": assets.frontend_version(),
                "assets": assets.asset_versions(),
            }

        @app.get("/api/status")
        async def status():
            return bridge.snapshot()

        @app.get("/api/thermals")
        async def thermals():
            with bridge._lock:
                return bridge._state.get("thermals", [])

        @app.get("/api/system-health")
        async def system_health():
            """Current Jetson/Linux host metrics used by the dashboard."""
            with bridge._lock:
                return dict(bridge._state.get("system_metrics", {}))

        @app.get("/api/power-status")
        async def power_status():
            """Battery state (percent is 0..100) plus drive-bus values the wheel backend reports."""
            battery = bridge.battery_status()
            with bridge._lock:
                wheel = dict(bridge._state.get("wheel_status", {}))

            diag = wheel.get("diag") or {}
            return {
                "battery": battery,
                "battery_available": battery["available"],
                "drive_bus_voltage": diag.get("vbus"),
                "left_motor_current": wheel.get("current_left"),
                "right_motor_current": wheel.get("current_right"),
                "note": (
                    "Battery percentage comes from /battery/status and "
                    "/battery/status_json. Drive-bus voltage and motor "
                    "currents are only reported by the ODrive backend."
                ),
            }

        @app.get("/api/controller-config")
        async def get_controller_config():
            cfg = _load_config()
            saved = _CONFIG_FILE.exists()
            return {
                "buttons": cfg.get("buttons", DEFAULT_BUTTON_MAP),
                "available_actions": AVAILABLE_ACTIONS,
                "button_names": BUTTON_NAMES,
                "axes": AXIS_INFO,
                "defaults": DEFAULT_BUTTON_MAP,
                "config_version": cfg.get("version"),
                "current_config_version": CONTROLLER_CONFIG_VERSION,
                "migration_required": config_migration_required(cfg, saved=saved),
            }

        @app.put("/api/controller-config")
        async def set_controller_config(body: ControllerConfigUpdate):
            valid_actions = set(AVAILABLE_ACTIONS.keys())
            valid_buttons = set(BUTTON_NAMES)

            cleaned = {}
            for btn, action in body.buttons.items():
                if btn not in valid_buttons:
                    continue
                if action not in valid_actions:
                    action = "none"
                cleaned[btn] = action

            for btn in BUTTON_NAMES:
                if btn not in cleaned:
                    cleaned[btn] = DEFAULT_BUTTON_MAP.get(btn, "none")

            cfg = {
                "version": CONTROLLER_CONFIG_VERSION,
                "buttons": cleaned,
            }
            _save_config(cfg)

            msg = String()
            msg.data = json.dumps(cfg)
            ros_node._config_pub.publish(msg)

            return {"success": True, "buttons": cleaned}

        @app.put("/api/controller-config/reset")
        async def reset_controller_config(body: ControllerDefaultsReset):
            if not body.confirmed:
                return JSONResponse(
                    status_code=400,
                    content={
                        "success": False,
                        "message": "Explicit confirmation is required",
                    },
                )

            cleaned = dict(DEFAULT_BUTTON_MAP)
            cfg = {
                "version": CONTROLLER_CONFIG_VERSION,
                "buttons": cleaned,
            }
            _save_config(cfg)

            msg = String()
            msg.data = json.dumps(cfg)
            ros_node._config_pub.publish(msg)
            return {
                "success": True,
                "buttons": cleaned,
                "config_version": CONTROLLER_CONFIG_VERSION,
            }

        @app.put("/api/controller-config/defaults")
        async def save_controller_defaults(body: ControllerConfigUpdate):
            if _REPO_CONFIG_FILE is None:
                ros_node.get_logger().error("Cannot find repo root (no .git found)")
                return {"success": False, "message": "Cannot find repo root — is this a git checkout?"}

            valid_actions = set(AVAILABLE_ACTIONS.keys())
            valid_buttons = set(BUTTON_NAMES)

            cleaned = {}
            for btn, action in body.buttons.items():
                if btn not in valid_buttons:
                    continue
                if action not in valid_actions:
                    action = "none"
                cleaned[btn] = action

            for btn in BUTTON_NAMES:
                if btn not in cleaned:
                    cleaned[btn] = DEFAULT_BUTTON_MAP.get(btn, "none")

            cfg = {
                "version": CONTROLLER_CONFIG_VERSION,
                "buttons": cleaned,
            }
            try:
                _REPO_CONFIG_FILE.parent.mkdir(parents=True, exist_ok=True)
                with open(_REPO_CONFIG_FILE, "w") as f:
                    json.dump(cfg, f, indent=2)
                    f.write("\n")
                ros_node.get_logger().info(f"Saved repo defaults to {_REPO_CONFIG_FILE}")
                return {"success": True, "path": str(_REPO_CONFIG_FILE)}
            except Exception as e:
                ros_node.get_logger().error(f"Failed to save repo defaults: {e}")
                return {"success": False, "message": str(e)}

        @app.get("/api/params/{node_name}")
        async def get_params(node_name: str):
            return {"node": node_name, "note": "Use ros2 param list/get for now"}

        @app.put("/api/params/{node_name}")
        async def set_params(node_name: str, body: ParamUpdate):
            return {"node": node_name, "updated": list(body.params.keys()), "note": "Parameter update via rcl_interfaces pending"}

        @app.post("/api/command/{node_name}/{action}")
        async def command(node_name: str, action: str):
            # Trigger-style actions take no payload.
            trigger_actions = {"stop", "stop_fast", "resume", "reference"}
            # ActuatorCommand actions: open/close (speed_override=0 -> use node default).
            actuator_actions = {"open", "close"}
            if action not in trigger_actions and action not in actuator_actions:
                return {"success": False, "message": f"unknown action: {action}"}

            srv_name = f"/{node_name}/{action}"
            cli = ros_node._get_or_create_action_client(srv_name, action)
            if cli is None:
                return {"success": False, "message": f"could not create client for {srv_name}"}
            if not cli.service_is_ready():
                return {"success": False, "message": f"{srv_name} not available"}

            if action in trigger_actions:
                future = cli.call_async(Trigger.Request())
                deadline = time.monotonic() + 3.0
                while not future.done() and time.monotonic() < deadline:
                    await asyncio.sleep(0.02)
                if not future.done():
                    return JSONResponse(
                        {
                            "success": False,
                            "confirmed": False,
                            "pending": action == "resume",
                            "message": f"{srv_name} acknowledgement timed out",
                        },
                        status_code=504,
                    )
                try:
                    result = future.result()
                except Exception as exc:
                    return JSONResponse(
                        {
                            "success": False,
                            "confirmed": False,
                            "pending": False,
                            "message": str(exc),
                        },
                        status_code=500,
                    )
                success = bool(getattr(result, "success", False))
                message = getattr(result, "message", "")
                pending = (
                    action == "resume"
                    and not success
                    and "pending" in message.lower()
                )
                return JSONResponse(
                    {
                        "success": success,
                        "confirmed": success and action == "resume",
                        "pending": pending,
                        "message": message,
                    },
                    status_code=202 if pending else 200 if success else 409,
                )
            else:
                req = ActuatorCommand.Request()
                req.command = action
                req.speed_override = 0.0
                cli.call_async(req)
            return {"success": True, "message": f"called {srv_name}"}

        async def _call_recorder_trigger(profile: str, action: str):
            clients = ros_node._rec_clients.get(profile)
            if not clients:
                return JSONResponse(
                    {"success": False, "message": f"unknown profile: {profile}"},
                    status_code=404,
                )

            client = clients[action]
            if not client.service_is_ready():
                return JSONResponse(
                    {
                        "success": False,
                        "message": f"{profile} recorder {action} service not available",
                    },
                    status_code=503,
                )

            future = client.call_async(Trigger.Request())
            deadline = time.monotonic() + 8.0

            while not future.done() and time.monotonic() < deadline:
                await asyncio.sleep(0.05)

            if not future.done():
                return JSONResponse(
                    {
                        "success": False,
                        "message": f"{profile} recorder {action} timed out",
                    },
                    status_code=504,
                )

            try:
                result = future.result()
            except Exception as exc:
                return JSONResponse(
                    {"success": False, "message": str(exc)},
                    status_code=500,
                )

            success = bool(getattr(result, "success", False))
            message = getattr(result, "message", "") or (
                f"{profile} recorder {action} completed"
                if success
                else f"{profile} recorder rejected {action}"
            )

            status_code = 200 if success else 409
            return JSONResponse(
                {"success": success, "message": message},
                status_code=status_code,
            )

        @app.post("/api/recording/{profile}/start")
        async def start_recording(profile: str):
            return await _call_recorder_trigger(profile, "start")

        @app.post("/api/recording/{profile}/stop")
        async def stop_recording(profile: str):
            return await _call_recorder_trigger(profile, "stop")

        # ── Lidar ──────────────────────────────────────────────────

        @app.post("/api/lidar/start")
        async def lidar_start():
            if not ros_node._lidar_start_cli.service_is_ready():
                return {"success": False, "message": "lidar_node not available"}
            ros_node._lidar_start_cli.call_async(Trigger.Request())
            return {"success": True, "message": "start_scan called"}

        @app.post("/api/lidar/stop")
        async def lidar_stop():
            if not ros_node._lidar_stop_cli.service_is_ready():
                return {"success": False, "message": "lidar_node not available"}
            ros_node._lidar_stop_cli.call_async(Trigger.Request())
            return {"success": True, "message": "stop_scan called"}

        # ── Motor jog ──────────────────────────────────────────────

        @app.post("/api/mks/move_turns")
        async def mks_move_turns(body: dict):
            motor_id = body.get("motor_id")
            turns = body.get("turns")
            if motor_id is None or turns is None:
                return {"success": False, "message": "motor_id and turns required"}
            if not ros_node._mks_move_cli.service_is_ready():
                return {"success": False, "message": "MKS bus node not available"}
            req = MksMoveTurns.Request()
            req.motor_id = int(motor_id)
            req.turns = float(turns)
            req.speed_rpm = int(body.get("speed_rpm", 300))
            req.accel = int(body.get("accel", 3))
            req.invert_dir = bool(body.get("invert_dir", False))
            ros_node._mks_move_cli.call_async(req)
            return {"success": True, "message": f"motor {motor_id}: moving {turns} turns"}

        @app.post("/api/mks/set_current")
        async def mks_set_current(body: dict):
            motor_id = body.get("motor_id")
            if motor_id is None:
                return {"success": False, "message": "motor_id required"}
            if not ros_node._mks_current_cli.service_is_ready():
                return {"success": False, "message": "MKS bus node not available"}
            req = MksSetCurrent.Request()
            req.motor_id = int(motor_id)
            req.run_current_ma = int(body.get("run_current_ma", 0))
            req.hold_current_pct = int(body.get("hold_current_pct", 0))
            ros_node._mks_current_cli.call_async(req)
            return {"success": True, "message": f"motor {motor_id}: current update sent"}

        @app.post("/api/mks/save_current_defaults")
        async def mks_save_defaults():
            if not ros_node._mks_save_defaults_cli.service_is_ready():
                return {"success": False, "message": "MKS bus node not available"}
            ros_node._mks_save_defaults_cli.call_async(Trigger.Request())
            return {"success": True, "message": "saving current values as defaults"}

        @app.post("/api/mks/scan")
        async def mks_scan():
            """Trigger a manual scan of all configured motors. Fire-and-forget;
            the result is published on /mks_bus/status and shown in the
            Hardware card on the dashboard."""
            if not ros_node._mks_scan_cli.service_is_ready():
                return {"success": False, "message": "MKS bus node not available"}
            ros_node._mks_scan_cli.call_async(Trigger.Request())
            return {"success": True, "message": "scan started"}

        @app.get("/api/bag-topics/{profile}")
        async def get_bag_topics(profile: str):
            """Return available/selected topics from the bag recorder status."""
            state_key = _RECORDER_PROFILES.get(profile, {}).get("node_name", "")
            with bridge._lock:
                rec = bridge._state.get(state_key, {})
            return {
                "available_topics": rec.get("available_topics", {}),
                "selected_topics": rec.get("selected_topics", []),
                "topic_groups": rec.get("topic_groups", {}),
                "recording": rec.get("recording", False),
            }

        @app.put("/api/bag-topics/{profile}")
        async def set_bag_topics(profile: str, body: dict):
            """Save selected topics to config file (bag recorder polls it)."""
            clients = ros_node._rec_clients.get(profile)
            if not clients:
                return JSONResponse({"error": f"unknown profile: {profile}"}, status_code=400)
            topics = body.get("topics", [])
            if not isinstance(topics, list) or not topics:
                return JSONResponse({"error": "topics must be a non-empty list"}, status_code=400)
            try:
                topics_file = clients["topics_file"]
                topics_file.parent.mkdir(parents=True, exist_ok=True)
                topics_file.write_text(json.dumps(topics, indent=2))
                ros_node.get_logger().info(f"Bag topics [{profile}] saved: {topics}")
                return {"success": True, "topics": topics}
            except Exception as e:
                return JSONResponse({"error": str(e)}, status_code=500)

        # ── Bag management ────────────────────────────────────────

        def _dir_size(p: Path) -> int:
            """Total bytes of all files under *p*."""
            if p.is_file():
                return p.stat().st_size
            return sum(f.stat().st_size for f in p.rglob("*") if f.is_file())

        @app.get("/api/bags")
        async def list_bags():
            bag_dir = ros_node._bag_dir
            if not bag_dir.is_dir():
                bag_dir.mkdir(parents=True, exist_ok=True)

            disk = shutil.disk_usage(str(bag_dir))

            bags = []
            for entry in sorted(bag_dir.iterdir(), reverse=True):
                if not entry.is_dir():
                    continue
                try:
                    size = _dir_size(entry)
                    mtime = max(f.stat().st_mtime for f in entry.rglob("*") if f.is_file())
                    files = [f.name for f in entry.iterdir() if f.is_file()]
                    bags.append({
                        "name": entry.name,
                        "size_bytes": size,
                        "modified": datetime.fromtimestamp(mtime).isoformat(),
                        "files": files,
                    })
                except Exception:
                    continue

            total = sum(b["size_bytes"] for b in bags)
            return {
                "bags": bags,
                "total_bytes": total,
                "disk_total": disk.total,
                "disk_used": disk.used,
                "disk_free": disk.free,
            }

        @app.get("/api/bags/{bag_name}/download")
        async def download_bag(bag_name: str):
            bag_path = ros_node._bag_dir / bag_name
            if not bag_path.is_dir() or ".." in bag_name:
                return JSONResponse({"error": "not found"}, status_code=404)

            all_files = [f for f in bag_path.iterdir() if f.is_file()]

            # Single file: serve directly (fast, no overhead)
            if len(all_files) == 1:
                f = all_files[0]
                return FileResponse(str(f), media_type="application/octet-stream", filename=f.name)

            # Multiple files: stream as uncompressed tar (no RAM spike)
            def _tar_stream():
                read_size = 1024 * 1024  # 1 MB chunks
                r_fd, w_fd = os.pipe()
                r_file = os.fdopen(r_fd, "rb")

                def _writer():
                    with os.fdopen(w_fd, "wb") as wf:
                        with tarfile.open(fileobj=wf, mode="w|") as tar:
                            tar.add(str(bag_path), arcname=bag_name)

                writer_thread = threading.Thread(target=_writer, daemon=True)
                writer_thread.start()
                try:
                    while True:
                        chunk = r_file.read(read_size)
                        if not chunk:
                            break
                        yield chunk
                finally:
                    r_file.close()
                    writer_thread.join(timeout=5)

            filename = f"{bag_name}.tar"
            return StreamingResponse(
                _tar_stream(),
                media_type="application/x-tar",
                headers={"Content-Disposition": f'attachment; filename="{filename}"'},
            )

        @app.delete("/api/bags/{bag_name}")
        async def delete_bag(bag_name: str):
            bag_path = ros_node._bag_dir / bag_name
            if not bag_path.is_dir() or ".." in bag_name:
                return JSONResponse({"error": "not found"}, status_code=404)
            try:
                shutil.rmtree(bag_path)
                ros_node.get_logger().info(f"Deleted bag: {bag_path}")
                return {"success": True}
            except Exception as e:
                ros_node.get_logger().error(f"Failed to delete bag {bag_path}: {e}")
                return JSONResponse({"error": str(e)}, status_code=500)

        # ── Network management ─────────────────────────────────────

        def _run_in_thread(fn, *args):
            """Run a blocking function in a thread so we don't stall the event loop."""
            loop = asyncio.get_event_loop()
            return loop.run_in_executor(None, fn, *args)

        @app.get("/api/network")
        async def get_network():
            ifaces = await _run_in_thread(netmgr.get_interfaces)
            return {"interfaces": [i.to_dict() for i in ifaces]}

        @app.get("/api/network/wifi/scan")
        async def wifi_scan(iface: str = ""):
            networks = await _run_in_thread(netmgr.wifi_scan, iface)
            return {"networks": [n.to_dict() for n in networks]}

        @app.post("/api/network/wifi/connect")
        async def wifi_connect(body: WifiConnectBody):
            return await _run_in_thread(
                netmgr.wifi_connect, body.ssid, body.password, body.iface
            )

        @app.post("/api/network/wifi/disconnect")
        async def wifi_disconnect(body: dict):
            iface = body.get("iface", "")
            if not iface:
                return JSONResponse({"success": False, "message": "iface required"}, status_code=400)
            return await _run_in_thread(netmgr.wifi_disconnect, iface)

        @app.put("/api/network/interface/{iface}/static")
        async def set_static_ip(iface: str, body: StaticIpBody):
            try:
                return await _run_in_thread(
                    netmgr.set_static, iface, body.ip, body.prefix, body.gateway, body.dns
                )
            except Exception as e:
                return JSONResponse(
                    {"success": False, "message": f"Failed to set static IP: {e}"},
                    status_code=500,
                )

        @app.put("/api/network/interface/{iface}/dhcp")
        async def set_dhcp_ip(iface: str):
            try:
                return await _run_in_thread(netmgr.set_dhcp, iface)
            except Exception as e:
                return JSONResponse(
                    {"success": False, "message": f"Failed to set DHCP: {e}"},
                    status_code=500,
                )

        @app.put("/api/network/interface/{iface}/dhcp-server")
        async def set_dhcp_server(iface: str, body: DhcpServerBody):
            if body.enabled:
                if not body.range_start or not body.range_end:
                    return JSONResponse(
                        {"success": False, "message": "range_start and range_end required"},
                        status_code=400,
                    )
                try:
                    return await _run_in_thread(
                        netmgr.enable_dhcp_server,
                        iface, body.range_start, body.range_end, body.lease_time,
                    )
                except Exception as e:
                    return JSONResponse(
                        {"success": False, "message": f"Failed to enable DHCP server: {e}"},
                        status_code=500,
                    )
            else:
                try:
                    return await _run_in_thread(netmgr.disable_dhcp_server, iface)
                except Exception as e:
                    return JSONResponse(
                        {"success": False, "message": f"Failed to disable DHCP server: {e}"},
                        status_code=500,
                    )

        @app.put("/api/network/interface/{iface}/ap")
        async def set_ap_mode(iface: str, body: ApModeBody):
            if body.enabled:
                if not body.ssid:
                    return JSONResponse(
                        {"success": False, "message": "SSID is required"},
                        status_code=400,
                    )
                if body.password and len(body.password) < 8:
                    return JSONResponse(
                        {"success": False, "message": "Password must be at least 8 characters"},
                        status_code=400,
                    )
                return await _run_in_thread(
                    netmgr.enable_ap, iface,
                    body.ssid, body.password, body.band, body.channel,
                )
            else:
                return await _run_in_thread(netmgr.disable_ap, iface)

        # ── Bluetooth ─────────────────────────────────────────────

        @app.post("/api/bluetooth/reconnect")
        async def bluetooth_reconnect(body: dict = {}):
            mac = body.get("mac", "")
            result = await _run_in_thread(bth.reconnect_gamepad, mac)
            if not result.get("success") and result.get("message") == "No paired gamepad found":
                return JSONResponse(result, status_code=404)
            return result

        @app.post("/api/bluetooth/disconnect")
        async def bluetooth_disconnect(body: dict = {}):
            mac = body.get("mac", "")
            if not mac:
                gp = await _run_in_thread(bth.get_last_connected_gamepad)
                if not gp:
                    return JSONResponse(
                        {"success": False, "message": "No paired gamepad found"},
                        status_code=404,
                    )
                mac = gp["mac"]

            def _disconnect():
                try:
                    proc = subprocess.run(
                        ["bluetoothctl", "disconnect", mac],
                        capture_output=True,
                        text=True,
                        timeout=15,
                    )
                    combined = f"{proc.stdout}\n{proc.stderr}".strip()
                    lowered = combined.lower()
                    success = (
                        proc.returncode == 0
                        or "successful" in lowered
                        or "disconnected" in lowered
                        or "not connected" in lowered
                    )
                    return {
                        "success": bool(success),
                        "mac": mac,
                        "message": combined or ("Disconnected" if success else "Disconnect failed"),
                    }
                except Exception as exc:
                    return {"success": False, "mac": mac, "message": str(exc)}

            return await _run_in_thread(_disconnect)

        @app.get("/api/bluetooth/gamepad")
        async def bluetooth_gamepad():
            gp = await _run_in_thread(bth.get_last_connected_gamepad)
            if not gp:
                return {"found": False}
            battery = gp.get("battery")
            if battery is None:
                battery = await _run_in_thread(bth.get_battery_level, gp["mac"])
            return {
                "found": True,
                "mac": gp["mac"],
                "name": gp["name"],
                "connected": gp["connected"],
                "battery": battery,
            }

        # ── MJPEG camera stream ───────────────────────────────────

        def _mjpeg_gen(get_frame, fps: int, quality: int, width: Optional[int]):
            """Yield JPEG frames as multipart chunks."""
            import time as _time
            interval = 1.0 / max(1, min(30, fps))
            encode_params = [cv2.IMWRITE_JPEG_QUALITY, quality] if _HAS_CV2 else []

            while True:
                frame = get_frame()
                if frame is None:
                    _time.sleep(interval)
                    continue

                if width and _HAS_CV2 and frame.shape[1] != width:
                    h = int(frame.shape[0] * width / frame.shape[1])
                    frame = cv2.resize(frame, (width, h))

                if _HAS_CV2:
                    frame_bgr = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                    ok, buf = cv2.imencode(".jpg", frame_bgr, encode_params)
                    if not ok:
                        _time.sleep(interval)
                        continue
                    jpg = buf.tobytes()
                else:
                    from PIL import Image as PilImage
                    pil_img = PilImage.fromarray(frame)
                    bio = BytesIO()
                    pil_img.save(bio, format="JPEG", quality=quality)
                    jpg = bio.getvalue()

                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    b"Content-Length: " + str(len(jpg)).encode() + b"\r\n"
                    b"\r\n" + jpg + b"\r\n"
                )
                _time.sleep(interval)

        @app.get("/api/stream/color")
        async def stream_color(fps: int = 10, quality: int = 50, width: Optional[int] = None):
            return StreamingResponse(
                _mjpeg_gen(bridge.get_color_frame, fps, quality, width),
                media_type="multipart/x-mixed-replace; boundary=frame",
            )

        @app.get("/api/stream/depth")
        async def stream_depth(fps: int = 10, quality: int = 50, width: Optional[int] = None):
            return StreamingResponse(
                _mjpeg_gen(bridge.get_depth_frame, fps, quality, width),
                media_type="multipart/x-mixed-replace; boundary=frame",
            )

        @app.websocket("/ws")
        async def websocket_endpoint(ws: WebSocket):
            await ws.accept()
            # A newly connected browser starts at the current cursor so old
            # button presses are never replayed after a reconnect.
            preview_cursor = bridge.preview_cursor()
            try:
                while True:
                    data = bridge.snapshot()
                    preview_events = bridge.preview_events_after(preview_cursor)
                    if preview_events:
                        data["preview_commands"] = preview_events
                        preview_cursor = int(preview_events[-1]["sequence"])
                    await ws.send_json(data)
                    await asyncio.sleep(0.1)
            except WebSocketDisconnect:
                pass

        return app

    def _run_server(self):
        uvicorn.run(self._app, host=self._host, port=self._port, log_level="warning")


def main(args=None):
    rclpy.init(args=args)
    node = WebDashboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
