#!/usr/bin/env python3
"""runmode (走行モードの遷移判定) の単体テスト。ROS も車両も不要。

    cd /ws && colcon test --packages-select runmode_publisher --event-handlers console_direct+ && colcon test-result --verbose
"""

from pathlib import Path

import pytest

from runmode_publisher.runmode import (
    PARKING, PARKING_END, RUN, RunModeConfig, RunModeMachine, inside, load_parking_zones)

ZONE = [[-1.0, -1.0], [0.0, -1.0], [0.0, -0.5], [-1.0, -0.5]]
OUTSIDE = (2.0, 0.0)
IN_ZONE = (-0.5, -0.75)


def machine(parking_time=180.0):
    return RunModeMachine(RunModeConfig(parking_time=parking_time), ZONE)


def started(t0=0.0, parking_time=180.0):
    sm = machine(parking_time)
    sm.update_odom(0.5, t0)
    assert sm.t_start == t0
    return sm


def test_starts_in_run():
    assert machine().mode == RUN


def test_timer_does_not_start_before_moving():
    """置いたまま (実速 0) なら何秒たっても PARKING にならない。"""
    sm = machine(parking_time=10.0)
    for t in range(0, 100):
        sm.update_odom(0.05, float(t))
        assert sm.update(float(t), OUTSIDE) is None
    assert sm.mode == RUN and sm.t_start is None


def test_timer_starts_on_first_motion_only():
    sm = started(t0=5.0)
    sm.update_odom(0.5, 50.0)
    assert sm.t_start == 5.0


def test_backward_motion_also_starts_timer():
    sm = machine()
    sm.update_odom(-0.3, 1.0)
    assert sm.t_start == 1.0


def test_parking_after_parking_time():
    sm = started(t0=2.0)
    assert sm.update(181.9, OUTSIDE) is None
    assert sm.mode == RUN
    assert sm.update(182.0, OUTSIDE) == PARKING
    assert sm.mode == PARKING
    # 変化は一度だけ返す
    assert sm.update(182.1, OUTSIDE) is None


def test_zone_ignored_during_run():
    """RUN 中にゾーンを通過しても PARKING_END にならない (スタート直後にくぼみの横を通る)。"""
    sm = started()
    assert sm.update(10.0, IN_ZONE) is None
    assert sm.mode == RUN


def test_parking_end_when_entering_zone():
    sm = started()
    sm.update(180.0, OUTSIDE)
    assert sm.update(181.0, OUTSIDE) is None
    assert sm.update(182.0, IN_ZONE) == PARKING_END


def test_parking_waits_for_pose():
    """TF が取れない間は判定しない。"""
    sm = started()
    sm.update(180.0, None)
    assert sm.update(181.0, None) is None
    assert sm.mode == PARKING


def test_parking_end_is_latched():
    """一度 PARKING_END になったら、ゾーンを出ても戻らない。"""
    sm = started()
    sm.update(180.0, OUTSIDE)
    sm.update(181.0, IN_ZONE)
    for t in (182.0, 500.0):
        assert sm.update(t, OUTSIDE) is None
        assert sm.mode == PARKING_END


def test_inside():
    assert inside(ZONE, *IN_ZONE)
    assert not inside(ZONE, *OUTSIDE)
    assert not inside(ZONE, -0.5, -0.4)


def test_invalid_config():
    with pytest.raises(ValueError):
        RunModeMachine(RunModeConfig(parking_time=0.0), ZONE)


def test_shipped_parking_zones():
    """同梱の parking_zones.yaml は 3 つのくぼみを持ち、どれも互いに重ならない。"""
    zones = load_parking_zones(str(Path(__file__).parents[1] / "config" / "parking_zones.yaml"))
    assert sorted(zones) == ["center", "east", "west"]
    for name, poly in zones.items():
        cx = sum(p[0] for p in poly) / len(poly)
        cy = sum(p[1] for p in poly) / len(poly)
        others = [n for n, p in zones.items() if inside(p, cx, cy)]
        assert others == [name]


def test_remaining_counts_down_to_zero():
    sm = started(t0=2.0)
    assert machine().remaining(10.0) is None
    assert sm.remaining(2.0) == 180.0
    assert sm.remaining(122.0) == 60.0
    assert sm.remaining(182.0) == 0.0
    assert sm.remaining(500.0) == 0.0
