from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class GateConfig:
    status_timeout_ns: int
    localization_timeout_ns: int
    tf_timeout_ns: int
    active_state: int = 3
    healthy_state: int = 0
    localization_mode: int = 1


@dataclass(frozen=True)
class GateInputs:
    now_ns: int
    status_received_ns: int | None = None
    localization_received_ns: int | None = None
    tf_stamp_ns: int | None = None
    map_received_ns: int | None = None
    lifecycle_state: int | None = None
    health: int | None = None
    mode: int | None = None


@dataclass(frozen=True)
class GateDecision:
    motion_allowed: bool
    reason: str


class SafetyGate:
    """Pure fail-closed decision logic used by the ROS supervisor and tests."""

    def __init__(self, config: GateConfig):
        self.config = config

    @staticmethod
    def _fresh(now_ns: int, stamp_ns: int | None, timeout_ns: int) -> bool:
        return stamp_ns is not None and 0 <= now_ns - stamp_ns <= timeout_ns

    def evaluate(self, value: GateInputs) -> GateDecision:
        if not self._fresh(value.now_ns, value.status_received_ns, self.config.status_timeout_ns):
            return GateDecision(False, "slam_status_missing_or_stale")
        if value.lifecycle_state != self.config.active_state:
            return GateDecision(False, "slam_not_active")
        if value.mode != self.config.localization_mode:
            return GateDecision(False, "not_in_localization_mode")
        if value.health != self.config.healthy_state:
            return GateDecision(False, "localization_unhealthy")
        if not self._fresh(value.now_ns, value.localization_received_ns, self.config.localization_timeout_ns):
            return GateDecision(False, "localization_pose_missing_or_stale")
        if not self._fresh(value.now_ns, value.tf_stamp_ns, self.config.tf_timeout_ns):
            return GateDecision(False, "canonical_tf_missing_or_stale")
        if value.map_received_ns is None:
            return GateDecision(False, "map_missing_or_invalid")
        return GateDecision(True, "ready")


class TransformWatchdog:
    """Expire cached TF even when ROS time pauses; only new stamps renew it."""

    def __init__(self, timeout_ns: int):
        self.timeout_ns = timeout_ns
        self._ros_now = None
        self._stamp = None
        self._received = None

    def observe(self, ros_now_ns: int, stamp_ns: int, steady_ns: int) -> int | None:
        rewound = self._ros_now is not None and ros_now_ns < self._ros_now
        self._ros_now = ros_now_ns
        if rewound or ros_now_ns <= 0 or stamp_ns <= 0:
            self._stamp = self._received = None
            return None
        if abs(ros_now_ns - stamp_ns) > self.timeout_ns:
            self._received = None
            return None
        if self._stamp is not None and stamp_ns < self._stamp:
            self._received = None
            return None
        if self._stamp is None or stamp_ns > self._stamp:
            self._stamp, self._received = stamp_ns, steady_ns
        if not SafetyGate._fresh(steady_ns, self._received, self.timeout_ns):
            return None
        return self._received
