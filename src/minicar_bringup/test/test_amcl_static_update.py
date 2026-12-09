"""amcl_static_update の判定 (止まっている間だけ、周期ごとに、回数上限まで照合を頼む)。"""
import pytest

from minicar_bringup.amcl_static_update import StaticUpdateConfig, StaticUpdatePolicy


def _run(policy, speeds, dt=0.05):
    """(時刻, 速度) を流して、照合を頼んだ時刻を返す。"""
    asked = []
    for i, v in enumerate(speeds):
        t = i * dt
        policy.update_speed(v, t)
        if policy.should_request(t):
            asked.append(round(t, 3))
    return asked


def test_走行中は頼まない():
    p = StaticUpdatePolicy(StaticUpdateConfig())
    assert _run(p, [1.0] * 100) == []


def test_止まってstill_time後から周期ごとに上限まで():
    p = StaticUpdatePolicy(StaticUpdateConfig(still_time=0.2, period=0.1, max_updates_per_stop=5))
    asked = _run(p, [0.0] * 100)
    assert asked == [0.2, 0.3, 0.4, 0.5, 0.6]


def test_動いたら数え直して次の停止でまた頼む():
    p = StaticUpdatePolicy(StaticUpdateConfig(still_time=0.2, period=0.1, max_updates_per_stop=3))
    speeds = [0.0] * 20 + [1.0] * 10 + [0.0] * 20      # 0〜1 s 停止、1〜1.5 s 走行、1.5 s〜 停止
    asked = _run(p, speeds)
    assert asked == [0.2, 0.3, 0.4, 1.7, 1.8, 1.9]


def test_上限0なら止まっている間ずっと():
    p = StaticUpdatePolicy(StaticUpdateConfig(still_time=0.0, period=0.1, max_updates_per_stop=0))
    assert len(_run(p, [0.0] * 41)) == 21


def test_後退中は止まっていない扱い():
    p = StaticUpdatePolicy(StaticUpdateConfig(speed_zero=0.05))
    assert _run(p, [-0.4] * 40) == []


def test_不正な設定は弾く():
    with pytest.raises(ValueError):
        StaticUpdatePolicy(StaticUpdateConfig(period=0.0))
