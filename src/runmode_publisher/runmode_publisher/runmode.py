"""走行モードの遷移判定。ROS に依存しないので、そのまま単体テストできる。

    RUN --(残り時間が 0)--> PARKING --(駐車ゾーンに入った)--> PARKING_END

残り時間は走り出した瞬間に parking_time から数え始める。

PARKING_END に入ったら二度と出ない (駐車ゾーンでスタックしても出たくないため)。

SAFETY (スタック時の後退) は段階 5 で足す。今は定数だけ置いてある。

時刻 t [s] は呼び出し側が渡す (ROS の clock でも、bag の時刻でもよい)。
"""

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import yaml

RUN = "RUN"
SAFETY = "SAFETY"
PARKING = "PARKING"
PARKING_END = "PARKING_END"
MODES = (RUN, SAFETY, PARKING, PARKING_END)


@dataclass
class RunModeConfig:
    # 走り出してから PARKING に切り替えるまでの時間 [s]。
    parking_time: float = 180.0
    # /odom の実速度がこれを超えた瞬間を「走り出した」とする [m/s]。
    # stall_stop の arm_speed と同じ考え方。置いた直後やプロポで待っている間は数えない。
    arm_speed: float = 0.2

    def validate(self) -> None:
        if not (self.parking_time > 0.0 and self.arm_speed > 0.0):
            raise ValueError(f"parking_time / arm_speed > 0 であること: {self}")


def inside(polygon: Sequence[Sequence[float]], x: float, y: float) -> bool:
    """点 (x, y) が多角形の内側か (レイキャスティング)。"""
    result = False
    n = len(polygon)
    for i in range(n):
        x1, y1 = polygon[i]
        x2, y2 = polygon[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            result = not result
    return result


def load_parking_zones(path: str) -> dict:
    """parking_zones.yaml を読み、{名前: [[x, y], ...]} を返す。"""
    with open(path, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    zones = {}
    for z in data.get("parking_zones", []):
        poly = [[float(x), float(y)] for x, y in z["polygon"]]
        if len(poly) < 3:
            raise ValueError(f"駐車ゾーン {z['name']} の polygon は 3 点以上: {poly}")
        zones[str(z["name"])] = poly
    if not zones:
        raise ValueError(f"{path} に parking_zones が 1 つも無い")
    return zones


class RunModeMachine:
    def __init__(self, cfg: RunModeConfig, parking_zone: List[List[float]]):
        cfg.validate()
        self.cfg = cfg
        self.zone = parking_zone
        self.mode = RUN
        self.t_start: Optional[float] = None   # 走り出した時刻

    def update_odom(self, v: float, t: float) -> None:
        if self.t_start is None and abs(v) >= self.cfg.arm_speed:
            self.t_start = t

    def remaining(self, t: float) -> Optional[float]:
        """PARKING までの残り時間 [s] (0 未満にはしない)。まだ走り出していなければ None。"""
        if self.t_start is None:
            return None
        return max(0.0, self.cfg.parking_time - (t - self.t_start))

    def update(self, t: float, pose: Optional[Tuple[float, float]]) -> Optional[str]:
        """周期的に呼ぶ。pose は map 座標の (x, y)、TF が取れなければ None。

        モードが変わったら新しいモードを、変わらなければ None を返す。
        """
        if self.mode == RUN:
            # 残り時間が 0 になった周期で PARKING。SAFETY (後退中) でも同じく切り替える予定。
            if self.remaining(t) == 0.0:
                return self._set(PARKING)
        elif self.mode == PARKING:
            if pose is not None and inside(self.zone, *pose):
                return self._set(PARKING_END)
        return None

    def _set(self, mode: str) -> str:
        self.mode = mode
        return mode
