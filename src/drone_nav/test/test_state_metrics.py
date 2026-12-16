import csv

import pytest

from drone_nav.core.metrics import CSV_FIELDS, MetricsCollector, append_csv
from drone_nav.core.state_machine import MissionState as S
from drone_nav.core.state_machine import StateMachine, TransitionError


def test_nominal_mission_sequence():
    sm = StateMachine()
    for st in [S.SET_GUIDED, S.ARMING, S.TAKEOFF, S.PLANNING, S.FOLLOWING, S.BLOCKED,
               S.FOLLOWING, S.HOLD, S.PLANNING, S.FOLLOWING, S.HOLD, S.LANDING, S.DONE]:
        sm.transition(st)
    assert sm.finished and not sm.failsafe_triggered
    assert len(sm.history) == 13


def test_invalid_transition_rejected():
    sm = StateMachine()
    with pytest.raises(TransitionError):
        sm.transition(S.FOLLOWING)
    sm2 = StateMachine(state=S.DONE)
    with pytest.raises(TransitionError):
        sm2.transition(S.FAILSAFE)


@pytest.mark.parametrize("state", [S.WAIT_READY, S.TAKEOFF, S.PLANNING, S.FOLLOWING,
                                   S.BLOCKED, S.HOLD])
def test_failsafe_from_any_active_state(state):
    sm = StateMachine(state=state)
    sm.transition(S.FAILSAFE, reason="test")
    assert sm.failsafe_triggered and not sm.active
    sm.transition(S.LANDING)
    sm.transition(S.DONE)
    assert sm.finished


def test_metrics_distance_and_min_range():
    m = MetricsCollector(min_step=0.01)
    for x in [0, 1, 1.001, 2]:
        m.add_position(x, 0)
    assert m.traveled == pytest.approx(2.0, abs=0.002)
    for r in [None, 2.0, 0.8, 1.5]:
        m.add_range(r)
    assert m.min_distance == 0.8


def test_metrics_summary():
    m = MetricsCollector()
    m.start(10.0)
    m.add_plan({"found": True, "length_m": 5.0, "time_ms": 10, "expanded": 100,
                "straight": 3, "diagonal": 4, "turns": 2})
    m.add_plan({"found": True, "replan": True, "length_m": 6.0, "time_ms": 5, "expanded": 50})
    m.add_plan({"found": False, "time_ms": 1})
    m.add_waypoint(0.1)
    m.add_waypoint(0.3)
    m.stop(70.5)
    s = m.summary(True, {"experiment": "x"})
    assert s["planned_length_m"] == 5.0
    assert s["planning_time_ms"] == 15
    assert s["expanded_cells"] == 150
    assert s["replans"] == 1
    assert s["mission_time_s"] == 60.5
    assert s["mean_wp_error_m"] == pytest.approx(0.2)
    assert s["max_wp_error_m"] == 0.3
    assert s["success"] is True and s["experiment"] == "x"


def test_metrics_summary_empty():
    s = MetricsCollector().summary(False)
    assert s["mission_time_s"] is None and s["mean_wp_error_m"] is None
    assert s["success"] is False


def test_append_csv(tmp_path):
    path = tmp_path / "sub" / "exp.csv"
    append_csv(str(path), {"experiment": "a", "success": True})
    append_csv(str(path), {"experiment": "b", "success": False, "junk": 1})
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    assert [r["experiment"] for r in rows] == ["a", "b"]
    assert list(rows[0].keys()) == CSV_FIELDS
