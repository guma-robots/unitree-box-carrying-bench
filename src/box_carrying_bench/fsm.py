"""7-state finite state machine scaffold for autonomous humanoid box-carrying benchmarks."""

from __future__ import annotations

import math
from enum import Enum
from typing import Any, Dict, FrozenSet, List


class BoxCarryState(str, Enum):
    APPROACH = "approach"
    ALIGN = "align"
    GRASP = "grasp"
    LIFT = "lift"
    CARRY = "carry"
    PLACE = "place"
    SAFE_ABORT = "safe_abort"


ALLOWED_TRANSITIONS: Dict[BoxCarryState, FrozenSet[BoxCarryState]] = {
    BoxCarryState.APPROACH: frozenset({BoxCarryState.APPROACH, BoxCarryState.ALIGN, BoxCarryState.SAFE_ABORT}),
    BoxCarryState.ALIGN: frozenset({BoxCarryState.ALIGN, BoxCarryState.GRASP, BoxCarryState.SAFE_ABORT}),
    BoxCarryState.GRASP: frozenset({BoxCarryState.GRASP, BoxCarryState.LIFT, BoxCarryState.SAFE_ABORT}),
    BoxCarryState.LIFT: frozenset({BoxCarryState.LIFT, BoxCarryState.CARRY, BoxCarryState.SAFE_ABORT}),
    BoxCarryState.CARRY: frozenset({BoxCarryState.CARRY, BoxCarryState.PLACE, BoxCarryState.SAFE_ABORT}),
    BoxCarryState.PLACE: frozenset({BoxCarryState.PLACE, BoxCarryState.APPROACH, BoxCarryState.SAFE_ABORT}),
    BoxCarryState.SAFE_ABORT: frozenset({BoxCarryState.SAFE_ABORT}),
}


def _is_finite_real(val: Any) -> bool:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return False
    try:
        return math.isfinite(float(val))
    except (OverflowError, ValueError, TypeError):
        return False


class BoxCarryFSM:
    """Deterministic 7-state FSM where SAFE_ABORT is unconditionally reachable from any state."""

    def __init__(self, max_tilt_grav_z: float = -0.50) -> None:
        if not _is_finite_real(max_tilt_grav_z) or float(max_tilt_grav_z) < -1.0 or float(max_tilt_grav_z) >= -0.2:
            raise ValueError("max_tilt_grav_z must be finite in [-1.0, -0.2)")
        self.max_tilt_grav_z = float(max_tilt_grav_z)
        self.state = BoxCarryState.APPROACH
        self.history: List[str] = [self.state.value]

    def abort(self, reason: str = "operator_abort") -> Dict[str, Any]:
        """Reverse/abort action is NEVER gated: always transitions to SAFE_ABORT."""
        self.state = BoxCarryState.SAFE_ABORT
        self.history.append(self.state.value)
        return {"state": self.state.value, "transitioned": True, "reason": str(reason)}

    def transition(self, target: Any, torso_grav_z: float = -0.95) -> Dict[str, Any]:
        if isinstance(target, BoxCarryState):
            next_state = target
        elif isinstance(target, str):
            try:
                next_state = BoxCarryState(target)
            except ValueError:
                return {"state": self.state.value, "transitioned": False, "error": f"Unknown state {target!r}"}
        else:
            return {"state": self.state.value, "transitioned": False, "error": f"Invalid state type {type(target).__name__}"}

        if next_state == BoxCarryState.SAFE_ABORT:
            return self.abort("explicit_safe_abort")

        if not _is_finite_real(torso_grav_z) or float(torso_grav_z) < -1.0 or float(torso_grav_z) > 1.0:
            self.abort("invalid_torso_grav_z")
            return {"state": self.state.value, "transitioned": False, "error": f"Invalid normalized torso_grav_z={torso_grav_z!r}; forced SAFE_ABORT"}

        if float(torso_grav_z) > self.max_tilt_grav_z:
            self.abort("tilt_limit_exceeded")
            return {"state": self.state.value, "transitioned": False, "error": f"Torso tilt {torso_grav_z} exceeds stability threshold {self.max_tilt_grav_z}; forced SAFE_ABORT"}

        if next_state not in ALLOWED_TRANSITIONS[self.state]:
            return {
                "state": self.state.value,
                "transitioned": False,
                "error": f"Illegal transition {self.state.value} -> {next_state.value}",
            }

        self.state = next_state
        self.history.append(self.state.value)
        return {"state": self.state.value, "transitioned": True}
