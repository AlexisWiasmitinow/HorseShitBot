"""Static safety regressions for the Jetson container deployment."""

from __future__ import annotations

import re
import json
import hashlib
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parents[1]
DOCKER_DIR = ROOT / "docker" / "jetson-runtime"


class JetsonContainerConfigTest(unittest.TestCase):
    def setUp(self):
        self.base = yaml.safe_load((DOCKER_DIR / "compose.yaml").read_text())
        self.hardware = yaml.safe_load(
            (DOCKER_DIR / "compose.hardware.yaml").read_text()
        )
        self.service = self.base["services"]["robot"]
        self.hardware_service = self.hardware["services"]["robot"]

    def test_validation_is_safe_default(self):
        environment = self.service["environment"]
        self.assertEqual(environment["ROBOT_MODE"], "${ROBOT_MODE:-validate}")
        self.assertEqual(
            environment["ALLOW_HARDWARE_RUNTIME"],
            "${ALLOW_HARDWARE_RUNTIME:-no}",
        )
        self.assertEqual(self.service["restart"], "no")
        self.assertTrue(self.service["read_only"])
        self.assertIn("ALL", self.service["cap_drop"])
        self.assertNotIn("privileged", self.service)
        self.assertNotIn("devices", self.service)

    def test_hardware_override_maps_one_named_mks_bus(self):
        devices = self.hardware_service["devices"]
        mks = [entry for entry in devices if "/dev/mksbus" in entry]
        self.assertEqual(len(mks), 1)
        self.assertNotIn("/dev:/dev", "\n".join(self.hardware_service["volumes"]))
        self.assertNotIn("restart", self.hardware_service)

    def test_persistent_targets_are_explicit(self):
        mounts = "\n".join(self.hardware_service["volumes"])
        for target in (
            "/home/hsb/rosbags",
            "/home/hsb/log",
            "/home/hsb/models",
            "/data/calibration",
            "/home/hsb/.config/horseshitbot",
            "/run/lock/horseshitbot",
        ):
            self.assertIn(target, mounts)

    def test_jetson_and_ros_versions_are_declared(self):
        dockerfile = (DOCKER_DIR / "Dockerfile").read_text()
        self.assertIn("nvcr.io/nvidia/l4t-base:r36.4.0", dockerfile)
        self.assertIn("ARG ROS_DISTRO=humble", dockerfile)
        self.assertIn("ros-${ROS_DISTRO}-realsense2-camera", dockerfile)
        self.assertIn("ros-${ROS_DISTRO}-rosbag2-storage-mcap", dockerfile)
        self.assertIn("--base-paths src", dockerfile)
        self.assertIn("FROM runtime AS test", dockerfile)

    def test_entrypoint_requires_operator_gate_and_lock(self):
        entrypoint = (DOCKER_DIR / "entrypoint.sh").read_text()
        self.assertIn('ALLOW_HARDWARE_RUNTIME:-no}" != "yes"', entrypoint)
        self.assertIn("flock -n 9", entrypoint)
        self.assertIn("Battery monitoring requires the shared MKS", entrypoint)
        self.assertIn("exec ros2 launch horseshitbot robot_launch.py", entrypoint)
        self.assertNotRegex(entrypoint, r"\bkill\b")

    def test_host_launcher_refuses_duplicate_stack(self):
        launcher = (DOCKER_DIR / "run.sh").read_text()
        self.assertIn("Refusing startup: a host HorseShitBot ROS stack is active", launcher)
        self.assertIn("--confirm-safe-stop", launcher)
        self.assertNotRegex(launcher, r"\bkill(?:all)?\b")
        self.assertNotIn("systemctl stop", launcher)

    def test_templates_do_not_contain_secret_assignments(self):
        text = "\n".join(
            path.read_text()
            for path in DOCKER_DIR.iterdir()
            if path.is_file()
        )
        secret_assignment = re.compile(
            r"(?im)^(?:password|token|secret|api_key)\s*=\s*\S+"
        )
        self.assertIsNone(secret_assignment.search(text))

    def test_portable_model_artifact_is_checksum_verified(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            source = root / "export"
            models = root / "models"
            source.mkdir()
            payload = b"portable-onnx-placeholder"
            (source / "model.onnx").write_bytes(payload)
            (source / "manifest.json").write_text(json.dumps({
                "artifact_id": "test-model-v1",
                "format": "onnx",
                "model_file": "model.onnx",
                "source_commit": "abc123",
                "dataset_version": "dataset-v1",
            }))
            checksum_lines = []
            for name in ("manifest.json", "model.onnx"):
                digest = hashlib.sha256((source / name).read_bytes()).hexdigest()
                checksum_lines.append(f"{digest}  {name}")
            (source / "SHA256SUMS").write_text("\n".join(checksum_lines) + "\n")

            environment = dict(os.environ, MODEL_DIR=str(models))
            subprocess.run(
                [str(DOCKER_DIR / "import-model-artifact.sh"), str(source)],
                check=True,
                capture_output=True,
                text=True,
                env=environment,
            )
            imported = models / "artifacts" / "test-model-v1"
            self.assertEqual((imported / "model.onnx").read_bytes(), payload)
            self.assertTrue((imported / "IMPORTED_MODEL_SHA256").is_file())


if __name__ == "__main__":
    unittest.main()
