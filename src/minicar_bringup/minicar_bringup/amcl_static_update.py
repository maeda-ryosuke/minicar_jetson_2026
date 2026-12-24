"""止まっている間に AMCL へスキャン照合させる判定部分。ROS に依存しないので単体テストできる。

AMCL (nav2_amcl) は update_min_d / update_min_a だけ動くまで照合しない。止まっている間は
何秒待っても位置を直さない。そこで止まっている間だけ request_nomotion_update を呼ぶ。

1 回の停止で呼ぶ回数には上限を置く。動きのない照合を続けるとリサンプリングのたびに
粒子が同じ点へ寄り、広がりがなくなる (広がりがないまま発進すると、横のずれを方位を
振って直そうとして方位が往復する。20261204_08 / 20261208_03 の発進時)。
"""

from dataclasses import dataclass
from typing import Optional


@dataclass
class StaticUpdateConfig:
    # 実速度の絶対値がこれ未満なら止まっている [m/s]
    speed_zero: float = 0.05
    # 止まっている状態がこれだけ続いたら照合を始める [s]
    still_time: float = 0.2
    # 照合を頼む周期 [s]
    period: float = 0.1
    # 1 回の停止で頼む回数の上限。0 なら上限なし
    max_updates_per_stop: int = 20

    def validate(self) -> None:
        if not (self.speed_zero > 0.0 and self.still_time >= 0.0 and self.period > 0.0
                and self.max_updates_per_stop >= 0):
            raise ValueError(
                f"speed_zero / period > 0, still_time >= 0, max_updates_per_stop >= 0 であること: {self}")


class StaticUpdatePolicy:
    """時刻 t [s] は呼び出し側が渡す。"""

    def __init__(self, cfg: StaticUpdateConfig):
        cfg.validate()
        self.cfg = cfg
        self._still_since: Optional[float] = None
        self._last_request: Optional[float] = None
        self.count = 0          # この停止で頼んだ回数
        self._respread_done = False   # この停止で粒子を散らし直したか

    def update_speed(self, v: float, t: float) -> None:
        if abs(v) < self.cfg.speed_zero:
            if self._still_since is None:
                self._still_since = t
        else:
            # 動いたら次の停止に備えて数え直す
            self._still_since = None
            self._last_request = None
            self.count = 0
            self._respread_done = False

    def _still(self, t: float) -> bool:
        # 1e-9 は時刻の足し引きの端数で境界がぶれないため
        return self._still_since is not None and t - self._still_since >= self.cfg.still_time - 1e-9

    def should_respread(self, t: float) -> bool:
        """止まったと判定した最初の 1 回だけ True (粒子を散らし直す)。照合より先に呼ぶ。"""
        if not self._still(t) or self._respread_done:
            return False
        self._respread_done = True
        return True

    def mark_respread(self) -> None:
        """この停止ではもう散らした (起動時の /initialpose) ことにする。"""
        self._respread_done = True

    def should_request(self, t: float) -> bool:
        """周期的に呼ぶ。True なら今 request_nomotion_update を呼ぶ (呼んだものとして数える)。"""
        c = self.cfg
        if not self._still(t):
            return False
        if c.max_updates_per_stop and self.count >= c.max_updates_per_stop:
            return False
        if self._last_request is not None and t - self._last_request < c.period * 0.999:
            return False
        self._last_request = t
        self.count += 1
        return True
