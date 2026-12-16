from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import List, Tuple


class MissionState(str, Enum):
    WAIT_READY = "WAIT_READY"
    SET_GUIDED = "SET_GUIDED"
    ARMING = "ARMING"
    TAKEOFF = "TAKEOFF"
    PLANNING = "PLANNING"
    FOLLOWING = "FOLLOWING"
    BLOCKED = "BLOCKED"
    HOLD = "HOLD"
    LANDING = "LANDING"
    DONE = "DONE"
    FAILSAFE = "FAILSAFE"


S = MissionState
ACTIVE = {S.WAIT_READY, S.SET_GUIDED, S.ARMING, S.TAKEOFF, S.PLANNING,
          S.FOLLOWING, S.BLOCKED, S.HOLD}

TRANSITIONS = {
    S.WAIT_READY: {S.SET_GUIDED},
    S.SET_GUIDED: {S.ARMING},
    S.ARMING: {S.TAKEOFF},
    S.TAKEOFF: {S.PLANNING},
    S.PLANNING: {S.FOLLOWING},
    S.FOLLOWING: {S.BLOCKED, S.HOLD, S.PLANNING},
    S.BLOCKED: {S.FOLLOWING},
    S.HOLD: {S.PLANNING, S.LANDING},
    S.LANDING: {S.DONE},
    S.FAILSAFE: {S.LANDING, S.DONE},
    S.DONE: set(),
}
for _s in ACTIVE:
    TRANSITIONS[_s] = TRANSITIONS[_s] | {S.FAILSAFE}


class TransitionError(RuntimeError):
    pass


@dataclass
class StateMachine:
    state: MissionState = S.WAIT_READY
    failsafe_triggered: bool = False
    history: List[Tuple[float, str, str, str]] = field(default_factory=list)

    def can(self, new: MissionState) -> bool:
        return new in TRANSITIONS[self.state]

    def transition(self, new: MissionState, now: float = 0.0, reason: str = "") -> None:
        if not self.can(new):
            raise TransitionError(f"Недопустимий перехід {self.state.value} -> {new.value}")
        self.history.append((now, self.state.value, new.value, reason))
        if new == S.FAILSAFE:
            self.failsafe_triggered = True
        self.state = new

    @property
    def finished(self) -> bool:
        return self.state == S.DONE

    @property
    def active(self) -> bool:
        return self.state in ACTIVE
