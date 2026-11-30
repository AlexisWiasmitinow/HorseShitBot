"""Offline regression tests for controller defaults and E-STOP Resume gating."""

import ast
import json
import sys
import tempfile
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
PACKAGE_ROOT = REPO_ROOT / "src" / "horseshitbot"
sys.path.insert(0, str(PACKAGE_ROOT))

from horseshitbot.drivers.gamepad_safety import (  # noqa: E402
    CONTROLLER_CONFIG_VERSION,
    PreviewEventBuffer,
    RecorderToggleTracker,
    ResumeHoldGate,
    config_migration_required,
    find_repo_controller_config,
)


EXPECTED_DEFAULTS = {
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


def _literal_assignment(path: Path, name: str):
    tree = ast.parse(path.read_text())
    for node in tree.body:
        if isinstance(node, ast.AnnAssign) and getattr(node.target, "id", None) == name:
            return ast.literal_eval(node.value)
        if isinstance(node, ast.Assign):
            if any(getattr(target, "id", None) == name for target in node.targets):
                return ast.literal_eval(node.value)
    raise AssertionError(f"{name} not found in {path}")


def _active_status():
    return {
        "estopped": True,
        "estop_state": "active",
        "estop_release_pending": False,
    }


class ResumeHoldGateTest(unittest.TestCase):
    def test_requires_continuous_full_hold_and_fresh_active_status(self):
        gate = ResumeHoldGate()
        gate.press(10.0)
        self.assertFalse(gate.evaluate(
            11.49, sticks_neutral=True,
            wheel_status=_active_status(), wheel_status_at=11.4,
        ).ready)
        self.assertTrue(gate.evaluate(
            11.5, sticks_neutral=True,
            wheel_status=_active_status(), wheel_status_at=11.4,
        ).ready)
        self.assertFalse(gate.evaluate(
            12.0, sticks_neutral=True,
            wheel_status=_active_status(), wheel_status_at=11.9,
        ).ready)

    def test_release_before_threshold_cancels(self):
        gate = ResumeHoldGate()
        gate.press(2.0)
        gate.cancel()
        self.assertFalse(gate.evaluate(
            4.0, sticks_neutral=True,
            wheel_status=_active_status(), wheel_status_at=3.9,
        ).ready)

    def test_non_neutral_rejection_requires_new_hold(self):
        gate = ResumeHoldGate()
        gate.press(1.0)
        decision = gate.evaluate(
            2.5, sticks_neutral=False,
            wheel_status=_active_status(), wheel_status_at=2.4,
        )
        self.assertFalse(decision.ready)
        self.assertIn("neutral", decision.reason)
        self.assertFalse(gate.evaluate(
            3.0, sticks_neutral=True,
            wheel_status=_active_status(), wheel_status_at=2.9,
        ).ready)

    def test_missing_stale_or_unverified_status_fails_closed(self):
        cases = [
            (None, None, "unavailable"),
            (_active_status(), 0.0, "stale"),
            ({"estopped": False, "estop_state": "clear"}, 1.5, "not active"),
            ({"estopped": True, "estop_state": "releasing"}, 1.5, "not active"),
            ({
                "estopped": True,
                "estop_state": "active",
                "estop_release_pending": True,
            }, 1.5, "pending"),
        ]
        for status, status_at, reason in cases:
            with self.subTest(reason=reason):
                gate = ResumeHoldGate()
                gate.press(0.0)
                decision = gate.evaluate(
                    1.5, sticks_neutral=True,
                    wheel_status=status, wheel_status_at=status_at,
                )
                self.assertFalse(decision.ready)
                self.assertIn(reason, decision.reason)


class ControllerConfigTest(unittest.TestCase):
    def test_defaults_match_in_both_nodes_and_repository_config(self):
        gamepad = _literal_assignment(
            PACKAGE_ROOT / "horseshitbot" / "nodes" / "gamepad_teleop_node.py",
            "DEFAULT_BUTTON_MAP",
        )
        dashboard = _literal_assignment(
            PACKAGE_ROOT / "horseshitbot" / "nodes" / "web_dashboard_node.py",
            "DEFAULT_BUTTON_MAP",
        )
        gamepad_actions = _literal_assignment(
            PACKAGE_ROOT / "horseshitbot" / "nodes" / "gamepad_teleop_node.py",
            "AVAILABLE_ACTIONS",
        )
        dashboard_actions = _literal_assignment(
            PACKAGE_ROOT / "horseshitbot" / "nodes" / "web_dashboard_node.py",
            "AVAILABLE_ACTIONS",
        )
        repo_cfg = json.loads(
            (PACKAGE_ROOT / "config" / "controller_config.json").read_text()
        )
        self.assertEqual(gamepad, EXPECTED_DEFAULTS)
        self.assertEqual(dashboard, EXPECTED_DEFAULTS)
        self.assertEqual(repo_cfg["buttons"], EXPECTED_DEFAULTS)
        self.assertEqual(repo_cfg["version"], CONTROLLER_CONFIG_VERSION)
        self.assertIn("resume_estop", gamepad_actions)
        self.assertIn("resume_estop", dashboard_actions)
        self.assertIn("toggle_camera_preview", gamepad_actions)
        self.assertIn("toggle_lidar_preview", dashboard_actions)

    def test_r3_is_only_default_estop_and_no_dpad_resume(self):
        self.assertEqual(
            [button for button, action in EXPECTED_DEFAULTS.items() if action == "e_stop"],
            ["R3"],
        )
        self.assertEqual(EXPECTED_DEFAULTS["RT"], "resume_estop")
        self.assertEqual(EXPECTED_DEFAULTS["Y"], "stop_wheels")
        self.assertEqual(EXPECTED_DEFAULTS["L3"], "none")
        self.assertEqual(EXPECTED_DEFAULTS["Options"], "none")
        self.assertEqual(
            EXPECTED_DEFAULTS["D-Pad Left"], "toggle_camera_preview"
        )
        self.assertEqual(
            EXPECTED_DEFAULTS["D-Pad Right"], "toggle_lidar_preview"
        )

    def test_legacy_saved_mapping_requires_explicit_migration(self):
        legacy = {"buttons": {"Options": "e_stop"}}
        current = {"version": CONTROLLER_CONFIG_VERSION, "buttons": EXPECTED_DEFAULTS}
        self.assertTrue(config_migration_required(legacy, saved=True))
        self.assertFalse(config_migration_required(current, saved=True))
        self.assertFalse(config_migration_required(legacy, saved=False))

    def test_linked_worktree_git_file_is_supported(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / ".git").write_text("gitdir: /tmp/example\n")
            source = root / "src" / "horseshitbot"
            source.mkdir(parents=True)
            expected = source / "config" / "controller_config.json"
            found = find_repo_controller_config(source / "horseshitbot" / "node.py")
            self.assertEqual(found, expected)

    def test_dashboard_reset_requires_confirmation_and_persists(self):
        app_js = (
            PACKAGE_ROOT / "horseshitbot" / "web" / "static" / "app.js"
        ).read_text()
        dashboard_node = (
            PACKAGE_ROOT / "horseshitbot" / "nodes" / "web_dashboard_node.py"
        ).read_text()
        self.assertIn("window.confirm(", app_js)
        self.assertIn('/api/controller-config/reset', app_js)
        self.assertIn("if not body.confirmed:", dashboard_node)
        self.assertIn("_save_config(cfg)", dashboard_node)
        self.assertIn("ros_node._config_pub.publish(msg)", dashboard_node)

    def test_gentle_stop_cannot_dispatch_resume(self):
        node_source = (
            PACKAGE_ROOT / "horseshitbot" / "nodes" / "gamepad_teleop_node.py"
        ).read_text()
        tree = ast.parse(node_source)
        execute_press = next(
            node for node in ast.walk(tree)
            if isinstance(node, ast.FunctionDef) and node.name == "_execute_press"
        )
        segment = ast.get_source_segment(node_source, execute_press)
        self.assertIn("self._call_trigger(self._stop_cli)", segment)
        self.assertNotIn("_resume_cli if", segment)


class RecorderToggleTrackerTest(unittest.TestCase):
    def test_a_starts_then_stops_perception(self):
        state = RecorderToggleTracker()
        state.update_status("perception", False)
        self.assertTrue(state.begin_toggle("perception"))
        state.acknowledge("perception", True)
        self.assertTrue(state.pending("perception"))
        self.assertTrue(state.update_status("perception", True))
        self.assertFalse(state.begin_toggle("perception"))
        state.acknowledge("perception", True)
        self.assertTrue(state.update_status("perception", False))

    def test_b_starts_then_stops_mapping_independently(self):
        state = RecorderToggleTracker()
        state.update_status("perception", True)
        state.update_status("mapping", False)
        self.assertTrue(state.begin_toggle("mapping"))
        self.assertIsNone(state.pending("perception"))
        self.assertTrue(state.recording("perception"))
        state.acknowledge("mapping", True)
        state.update_status("mapping", True)
        self.assertFalse(state.begin_toggle("mapping"))

    def test_dashboard_status_resynchronizes_next_toggle(self):
        state = RecorderToggleTracker()
        state.update_status("perception", False)
        state.update_status("perception", True)
        self.assertFalse(state.begin_toggle("perception"))

    def test_failure_does_not_change_actual_state(self):
        state = RecorderToggleTracker()
        state.update_status("mapping", False)
        self.assertTrue(state.begin_toggle("mapping"))
        state.acknowledge("mapping", False)
        self.assertFalse(state.recording("mapping"))
        self.assertIsNone(state.pending("mapping"))
        self.assertTrue(state.begin_toggle("mapping"))

    def test_pending_request_blocks_repeated_presses_until_status_confirms(self):
        state = RecorderToggleTracker()
        state.update_status("perception", False)
        self.assertTrue(state.begin_toggle("perception"))
        self.assertIsNone(state.begin_toggle("perception"))
        state.acknowledge("perception", True)
        self.assertIsNone(state.begin_toggle("perception"))
        state.update_status("perception", True)
        self.assertFalse(state.begin_toggle("perception"))

    def test_unknown_status_fails_closed(self):
        self.assertIsNone(
            RecorderToggleTracker().begin_toggle("perception")
        )


class PreviewEventBufferTest(unittest.TestCase):
    def test_camera_and_lidar_are_edge_events(self):
        events = PreviewEventBuffer()
        cursor = events.cursor
        events.publish("toggle_camera_preview")
        events.publish("toggle_lidar_preview")
        self.assertEqual(
            [event["action"] for event in events.after(cursor)],
            ["toggle_camera_preview", "toggle_lidar_preview"],
        )

    def test_gamepad_dispatch_is_once_per_physical_edge(self):
        source = (
            PACKAGE_ROOT / "horseshitbot" / "nodes" / "gamepad_teleop_node.py"
        ).read_text()
        tree = ast.parse(source)
        handle_event = next(
            node for node in ast.walk(tree)
            if isinstance(node, ast.FunctionDef) and node.name == "_handle_event"
        )
        axis_button = next(
            node for node in ast.walk(tree)
            if isinstance(node, ast.FunctionDef) and node.name == "_axis_button"
        )
        key_segment = ast.get_source_segment(source, handle_event)
        axis_segment = ast.get_source_segment(source, axis_button)
        self.assertIn("if event.value == 1:", key_segment)
        self.assertIn("elif event.value == 0:", key_segment)
        self.assertNotIn("event.value == 2", key_segment)
        self.assertIn("new_btn != prev_btn", axis_segment)

    def test_reconnect_cursor_does_not_replay_old_events(self):
        events = PreviewEventBuffer()
        events.publish("toggle_camera_preview")
        reconnect_cursor = events.cursor
        self.assertEqual(events.after(reconnect_cursor), [])
        events.publish("toggle_lidar_preview")
        self.assertEqual(
            [event["action"] for event in events.after(reconnect_cursor)],
            ["toggle_lidar_preview"],
        )

    def test_preview_actions_do_not_dispatch_recording_or_sensor_services(self):
        gamepad_source = (
            PACKAGE_ROOT / "horseshitbot" / "nodes" / "gamepad_teleop_node.py"
        ).read_text()
        app_js = (
            PACKAGE_ROOT / "horseshitbot" / "web" / "static" / "app.js"
        ).read_text()
        tree = ast.parse(gamepad_source)
        execute_press = next(
            node for node in ast.walk(tree)
            if isinstance(node, ast.FunctionDef) and node.name == "_execute_press"
        )
        segment = ast.get_source_segment(gamepad_source, execute_press)
        self.assertIn("self._preview_command_pub.publish(msg)", segment)
        self.assertNotIn("_percep_start_cli", segment)
        self.assertNotIn("_map_start_cli", segment)
        lidar_section = app_js[
            app_js.index("function startLidar()"):
            app_js.index("function drawLidar()")
        ]
        self.assertNotIn("/api/lidar/start", lidar_section)
        self.assertNotIn("/api/lidar/stop", lidar_section)


if __name__ == "__main__":
    unittest.main()
