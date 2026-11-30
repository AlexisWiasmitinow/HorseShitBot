"""Hardware-independent safety helpers for gamepad E-STOP recovery."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Mapping


CONTROLLER_CONFIG_VERSION = 2
RESUME_HOLD_SECONDS = 1.5
WHEEL_STATUS_MAX_AGE_SECONDS = 1.0


def find_repo_controller_config(start: Path) -> Path | None:
    """Find source controller config in a normal or linked Git worktree."""
    resolved = start.resolve()
    roots = (resolved, *resolved.parents)
    for root in roots:
        source_dir = root / "src" / "horseshitbot"
        if (root / ".git").exists() and source_dir.is_dir():
            return source_dir / "config" / "controller_config.json"
    return None


def config_migration_required(config: Mapping[str, object], *, saved: bool) -> bool:
    """Legacy saved mappings stay active until the user explicitly saves/resets."""
    return saved and config.get("version") != CONTROLLER_CONFIG_VERSION


@dataclass(frozen=True)
class ResumeDecision:
    ready: bool
    reason: str = ""


class ResumeHoldGate:
    """One-shot 1.5 s hold gate with neutral-input and status freshness checks."""

    def __init__(
        self,
        hold_seconds: float = RESUME_HOLD_SECONDS,
        max_status_age: float = WHEEL_STATUS_MAX_AGE_SECONDS,
    ):
        self.hold_seconds = hold_seconds
        self.max_status_age = max_status_age
        self._started_at: float | None = None
        self._consumed = False

    @property
    def active(self) -> bool:
        return self._started_at is not None and not self._consumed

    def press(self, now: float) -> None:
        if self._started_at is None:
            self._started_at = now
            self._consumed = False

    def cancel(self) -> None:
        self._started_at = None
        self._consumed = False

    def evaluate(
        self,
        now: float,
        *,
        sticks_neutral: bool,
        wheel_status: Mapping[str, object] | None,
        wheel_status_at: float | None,
    ) -> ResumeDecision:
        if self._started_at is None or self._consumed:
            return ResumeDecision(False)
        if now - self._started_at < self.hold_seconds:
            return ResumeDecision(False)

        # Consume at the threshold even on rejection. This prevents a stale or
        # non-neutral hold from unexpectedly firing later; release and re-hold.
        self._consumed = True
        if not sticks_neutral:
            return ResumeDecision(False, "joysticks are not neutral")
        if wheel_status is None or wheel_status_at is None:
            return ResumeDecision(False, "wheel status is unavailable")
        age = now - wheel_status_at
        if age < 0 or age > self.max_status_age:
            return ResumeDecision(False, "wheel status is stale")
        if not bool(wheel_status.get("estopped", False)):
            return ResumeDecision(False, "wheel E-STOP is not active")
        if wheel_status.get("estop_state") != "active":
            return ResumeDecision(False, "wheel E-STOP state is not active")
        if bool(wheel_status.get("estop_release_pending", False)):
            return ResumeDecision(False, "wheel E-STOP release is already pending")
        return ResumeDecision(True)
