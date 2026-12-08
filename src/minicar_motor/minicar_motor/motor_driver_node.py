#!/usr/bin/env python3
"""モータドライバ (実機) — 指令チェーンの出口。docs/LIDDER_MAPII.PNG の "Motor Driver"。

    [mppi/nav2] --/cmd_vel_raw--> [safety_node] --/cmd_vel--> [motor_driver] --PWM--> 車両

Twist を舵角とスロットルへ変換し、PCA9685 の PWM として出す。変換そのものは
motor_driver_core.py (ROS 非依存)、PWM の書き込みは pwm_backend.py が持つ。
このファイルは購読・時間・状態遷移・publish だけを持つ。

責務は 4 つ。

  1. 変換        Twist -> delta -> 正規化指令 -> PWM カウント
  2. ウォッチドッグ  指令が途切れたら中立を出し続ける
  3. アーミング   起動直後は中立を出し、ESC が中立を検出できるようにする
  4. 後退シーケンス ESC が後退に入るための 中立->中立->後退 (FaBo 準拠)
  5. 速度 PI     前進中は /odom の実速度でスロットルを補正する (speed_control: "pi")
                 "pid" は同じ PI に実速度の微分項を足したもの (A/B 比較用)
                 speed_brake: true なら、指令より速すぎるときに ESC のブレーキを出す

5 が無いと、同じカウントでも負荷 (コーナー・つなぎ目・電池) で速度が変わり、
止まっても出力が増えないので動き出せない (2026-10-16 の実走 bag で確認)。
制御則は motor_driver_core.SpeedController。

なぜ safety_node と分けるか: あちらは「車両運動の安全」(加速度制限・
スタック脱出・上流の死活監視) を見ていて、制御方式に依存しない。
こちらは「アクチュエータの物理」(サーボの可動端、ESC のアーミングと
後退シーケンス、PWM の範囲) を見ていて、車体のハードに依存する。
混ぜると、制御を差し替えるたびにハード固有の知識を作り直すことになる。

=== 2, 3 と終了時の中立は FaBo には無い。こちらで足したもの ===

FaBo の実走 Notebook はウォッチドッグもタイムアウトもデストラクタも持たず、
Stop ボタンでスロットルだけ中立へ戻す (ステアは切ったまま)。推論スレッドが
例外で死ぬと PWM は最後の値を保持し続ける。自律走行では上流が落ちることを
前提にしないといけないので、次をすべてこちら側で持つ:

    起動直後の中立出力 / cmd_timeout / NaN で中立 / 終了時 finally で中立
    / 停止時に舵をスルーレート制限つきで中央へ戻す

舵を中央へ戻すのは、切ったまま保持するとサーボがタイヤの復元力に対して
ストールし続けて発熱するため。

=== 物理的な最後の砦はソフトではない ===

FaBo の基板は RC サーボマルチプレクサ (Pololu 2806) でプロポ手動と AI を
切り替える。**プロポ側が AI モードでないと、このノードが何を出しても車は
動かない。** 逆に言えば、暴走したらプロポで切れば止まる。初通電のときは
必ずプロポを手元に置くこと。

起動は launch から:  ros2 launch minicar_raceline raceline.launch.py
単体で上げるときは minicar_motor/config の YAML と JSON、および
minicar_bringup の vehicle_params.yaml のパスを --ros-args で渡す。
"""

import json
import math

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64, Float64MultiArray

from minicar_motor.motor_driver_core import (
    MotorConfig, MotorDriverCore, SpeedBrake, SpeedController,
)
from minicar_motor.pwm_backend import make_backend

REVERSE_MODES = ("brake_neutral_reverse", "neutral_neutral_reverse", "direct", "disabled")
SPEED_CONTROL_MODES = ("off", "pi", "pid")

# /motor/speed_ctrl の state 列
SC_INACTIVE = 0.0     # off、または停止・後退中で PI を使っていない
SC_ACTIVE = 1.0       # PI (pid なら PID) で補正している
SC_ODOM_STALE = -1.0  # pi / pid なのに /odom が来ていない。u_ff だけで出している
SC_ODOM_LOST = -2.0   # pi / pid で /odom が odom_lost_stop 以上途絶えた。中立で止めている
SC_BRAKE = 2.0        # speed_brake で、速すぎるのでブレーキ (u_out < 0) を出している


class MotorDriverNode(Node):
    def __init__(self):
        super().__init__("motor_driver")

        self.declare_parameter("rate", 50.0)
        self.declare_parameter("cmd_topic", "/cmd_vel")
        # 車両諸元は minicar_bringup の YAML。**必須**。既定を持たせないのは、
        # 決め打ちにすると「別の諸元で走らせているつもりで既定を読んでいた」に
        # 気付けないため (minicar_ftg / minicar_mppi と同じ作法)。
        self.declare_parameter("vehicle_params_file", "")
        self.declare_parameter("cmd_timeout", 0.3)
        self.declare_parameter("arm_neutral_duration", 2.0)
        self.declare_parameter("steer_slew_rate_max", 10.0)
        self.declare_parameter("reverse_mode", "brake_neutral_reverse")
        # FaBo の time.sleep(0.1) に合わせる。中立を 2 回挟むので合計 0.2s。
        self.declare_parameter("neutral_gap_duration", 0.1)
        # brake_neutral_reverse で 1 回目に出す後退信号 (ESC はブレーキと受け取る) の長さ。
        self.declare_parameter("reverse_brake_duration", 0.2)

        self.declare_parameter("backend", "dryrun")
        self.declare_parameter("steering_channel", 0)
        self.declare_parameter("throttle_channel", 1)
        # Orin Nano は 7 (FaBo の notebooks/17_run.ipynb の board_settings)。
        # Nano=1, NX/Xavier=8。実機で i2cdetect -y -r 7 に 0x40 が出るか確認する。
        self.declare_parameter("i2c_bus", 7)
        self.declare_parameter("i2c_address", 0x40)
        # FaBo の実走 Notebook は 60Hz。50 と取り違えると、カウントは
        # デューティ比なのでパルス幅が一様に 1.2 倍ずれる。
        self.declare_parameter("pwm_freq_hz", 60.0)

        # 校正値 (PCA9685 の 12bit カウント)。FaBo の 01_find_pwm.ipynb が
        # 書き出す JSON をそのまま置く。形を変えないのは、実機で測った
        # ファイルを変換せずにコピーできるようにするため。
        self.declare_parameter("pwm_params_file", "")
        self.declare_parameter("v_eps", 0.05)
        self.declare_parameter("count_min", 0)
        self.declare_parameter("count_max", 4095)

        # ROS パラメータは配列の配列を持てないので x と y を別配列で受け、
        # ここで対にする。長さ違いと非単調は MotorConfig 側で落ちる。
        self.declare_parameter("steer_map_delta_rad", [-0.42, 0.0, 0.42])
        self.declare_parameter("steer_map_u", [-0.8, 0.0, 0.8])
        self.declare_parameter("throttle_map_v_mps", [-1.0, -0.001, 0.0, 0.001, 2.0])
        self.declare_parameter("throttle_map_u", [-0.5, -0.10, 0.0, 0.10, 0.5])

        # 速度 PI。既定は off (従来どおりのオープンループ)。値の根拠は
        # motor_driver_params.yaml。/odom は off でも購読し、/motor/speed_ctrl
        # に実速度を流す (off と pi を同じ bag で比べられるように)。
        self.declare_parameter("speed_control", "off")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("odom_timeout", 0.2)
        self.declare_parameter("odom_lost_stop", 1.0)
        self.declare_parameter("speed_meas_tau", 0.05)
        self.declare_parameter("speed_kp", 0.15)
        self.declare_parameter("speed_ki", 0.6)
        self.declare_parameter("speed_i_min", -0.4)
        self.declare_parameter("speed_i_max", 0.3)
        self.declare_parameter("speed_u_max", 0.8)
        self.declare_parameter("speed_u_min", 0.0)
        # 微分項。speed_control: "pid" のときだけ使う ("pi" では kd を 0 にして渡す)。
        self.declare_parameter("speed_kd", 0.0)
        self.declare_parameter("speed_d_tau", 0.2)
        # 速すぎるときのブレーキ。pi / pid のときだけ効く (/odom の実速度を使うため)。
        # 値の根拠は motor_driver_params.yaml。
        self.declare_parameter("speed_brake", False)
        self.declare_parameter("brake_e_on", 0.3)
        self.declare_parameter("brake_e_off", 0.1)
        self.declare_parameter("brake_u_start", 0.05)
        self.declare_parameter("brake_kb", 0.2)
        self.declare_parameter("brake_u_max", 0.25)
        self.declare_parameter("brake_v_min", 0.5)
        self.declare_parameter("brake_t_max", 1.5)

        vp_path = str(self.get_parameter("vehicle_params_file").value)
        if not vp_path:
            raise ValueError(
                "vehicle_params_file に車両諸元 YAML のパスを指定してください "
                "(minicar_bringup/config/vehicle_params.yaml)")
        with open(vp_path) as f:
            vp = yaml.safe_load(f)
        pwm_path = str(self.get_parameter("pwm_params_file").value)
        if not pwm_path:
            raise ValueError(
                "pwm_params_file に PWM 校正 JSON のパスを指定してください "
                "(FaBo の notebooks/01_find_pwm.ipynb が書き出すファイル)")
        with open(pwm_path) as f:
            pwm = json.load(f)
        motor_kw = {
            "steer_map": self._pairs("steer_map_delta_rad", "steer_map_u"),
            "throttle_map": self._pairs("throttle_map_v_mps", "throttle_map_u"),
            "v_eps": float(self.get_parameter("v_eps").value),
            "count_min": int(self.get_parameter("count_min").value),
            "count_max": int(self.get_parameter("count_max").value),
        }
        self.cfg = MotorConfig.from_yaml(vp, motor_kw, pwm)
        self.core = MotorDriverCore(self.cfg)

        self.reverse_mode = str(self.get_parameter("reverse_mode").value)
        if self.reverse_mode not in REVERSE_MODES:
            raise ValueError(
                f"reverse_mode は {REVERSE_MODES} のいずれか: {self.reverse_mode!r}")

        # 綴りを間違えたら落とす。黙って off に落ちると「PI で走っているつもり」になる。
        self.speed_mode = str(self.get_parameter("speed_control").value)
        if self.speed_mode not in SPEED_CONTROL_MODES:
            raise ValueError(
                f"speed_control は {SPEED_CONTROL_MODES} のいずれか: {self.speed_mode!r}")
        # pi では speed_kd を読まない。yaml に kd を書いたままでも pi は今までと同じ出力。
        self.speed = SpeedController(
            kp=float(self.get_parameter("speed_kp").value),
            ki=float(self.get_parameter("speed_ki").value),
            i_min=float(self.get_parameter("speed_i_min").value),
            i_max=float(self.get_parameter("speed_i_max").value),
            u_max=float(self.get_parameter("speed_u_max").value),
            u_min=float(self.get_parameter("speed_u_min").value),
            kd=(float(self.get_parameter("speed_kd").value)
                if self.speed_mode == "pid" else 0.0),
            d_tau=float(self.get_parameter("speed_d_tau").value),
        )
        # off では /odom を制御に使わないので、ブレーキも使わない。
        self.brake = None
        if bool(self.get_parameter("speed_brake").value):
            if self.speed_mode == "off":
                self.get_logger().warn(
                    "speed_brake: true だが speed_control: off。ブレーキは /odom の実速度で"
                    "かけるので、off では使わない")
            else:
                g = lambda n: float(self.get_parameter(n).value)  # noqa: E731
                self.brake = SpeedBrake(
                    e_on=g("brake_e_on"), e_off=g("brake_e_off"),
                    u_start=g("brake_u_start"), kb=g("brake_kb"),
                    u_max=g("brake_u_max"), v_min=g("brake_v_min"),
                    t_max=g("brake_t_max"))
        self.odom_timeout = float(self.get_parameter("odom_timeout").value)
        self.odom_lost_stop = float(self.get_parameter("odom_lost_stop").value)
        self.meas_tau = float(self.get_parameter("speed_meas_tau").value)
        if self.odom_timeout <= 0.0 or self.meas_tau < 0.0:
            raise ValueError(
                f"odom_timeout > 0, speed_meas_tau >= 0 であること: "
                f"{self.odom_timeout}, {self.meas_tau}")
        if 0.0 < self.odom_lost_stop < self.odom_timeout:
            raise ValueError(
                f"odom_lost_stop は 0 (無効) か odom_timeout 以上であること: "
                f"{self.odom_lost_stop} < {self.odom_timeout}")

        self.dt = 1.0 / float(self.get_parameter("rate").value)
        self.timeout = float(self.get_parameter("cmd_timeout").value)
        self.arm_duration = float(self.get_parameter("arm_neutral_duration").value)
        self.slew_max = float(self.get_parameter("steer_slew_rate_max").value)
        self.gap_duration = float(self.get_parameter("neutral_gap_duration").value)
        self.brake_duration = float(self.get_parameter("reverse_brake_duration").value)
        self.ch_steer = int(self.get_parameter("steering_channel").value)
        self.ch_throttle = int(self.get_parameter("throttle_channel").value)

        self.backend = make_backend(
            self.get_parameter("backend").value,
            bus=int(self.get_parameter("i2c_bus").value),
            address=int(self.get_parameter("i2c_address").value),
            freq_hz=float(self.get_parameter("pwm_freq_hz").value),
            # PCA9685 を開いた瞬間の出力。スロットルの中立にしておく。
            # 前進値で開くと、ノードの中立出力が始まる前に車が動き出す。
            initial_value=self.cfg.throttle_stop,
            logger=self.get_logger(),
        )

        self._cmd = None            # 直近に受けた (v, omega)
        self._cmd_time = None
        self._delta = 0.0           # 実際にサーボへ送っている舵角[rad]
        self._armed = False
        self._start_time = self.get_clock().now()
        self._rev_state = "idle"    # "idle" / "gap1" / ("brake") / "gap2" / "engaged"
        self._rev_until = None
        self._v_meas = None         # /odom の前進速度 (LPF 後) [m/s]
        self._odom_time = None      # 受信時刻。header.stamp は micro-ROS の時刻同期に
                                    # 依存するので使わない

        self.create_subscription(
            Twist, self.get_parameter("cmd_topic").value, self.on_cmd, 10)
        # sensor_data (best effort) は reliable / best effort どちらの publisher とも
        # つながる。micro-ROS の publisher が best effort でも黙って届かなくならない。
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self.on_odom,
            qos_profile_sensor_data)
        self.pub_delta = self.create_publisher(Float64, "/motor/steer_angle", 10)
        self.pub_u = self.create_publisher(
            Float64MultiArray, "/motor/cmd_normalized", 10)
        self.pub_count = self.create_publisher(
            Float64MultiArray, "/motor/pwm_count", 10)
        # [v_cmd, v_meas, u_ff, u_p, u_i, u_out, state, u_d]。v_meas が無いときは NaN。
        # u_d は pid で足した列。既存の解析スクリプトの列番号を変えないよう末尾に置く。
        self.pub_speed = self.create_publisher(
            Float64MultiArray, "/motor/speed_ctrl", 10)
        self.create_timer(self.dt, self.on_timer)

        c = self.cfg
        self.get_logger().info(
            f"motor_driver started. {self.get_parameter('cmd_topic').value} -> "
            f"backend={self.backend.name} (ch steer={self.ch_steer} "
            f"throttle={self.ch_throttle})  reverse_mode={self.reverse_mode}  "
            f"delta_max={c.delta_max:.3f}rad "
            f"v={c.v_min:+.1f}..{c.v_max:+.1f}m/s"
        )
        self.get_logger().info(
            f"PWM 校正 ({pwm_path}, {self.get_parameter('pwm_freq_hz').value}Hz): "
            f"steer {c.steer_left}/{c.steer_center}/{c.steer_right} "
            f"throttle {c.throttle_back}/{c.throttle_stop}/{c.throttle_front} "
            f"(left/center/right, back/stop/front)"
        )
        s = self.speed
        self.get_logger().info(
            f"speed_control={self.speed_mode} "
            f"({self.get_parameter('odom_topic').value}, "
            f"kp={s.kp} ki={s.ki} kd={s.kd} (d_tau={s.d_tau}) "
            f"i={s.i_min:+.2f}..{s.i_max:+.2f} "
            f"u={s.u_min}..{s.u_max} -> カウント "
            f"{self.core.to_count(s.u_min, 'throttle')}..{self.core.to_count(s.u_max, 'throttle')})"
        )
        b = self.brake
        if b is not None:
            self.get_logger().info(
                f"speed_brake=on (実速度が指令より {b.e_on} m/s 速いと入り、{b.e_off} m/s で抜ける。"
                f"u={-b.u_start:+.2f}..{-b.u_max:+.2f} -> カウント "
                f"{self.core.to_count(-b.u_start, 'throttle')}.."
                f"{self.core.to_count(-b.u_max, 'throttle')}、"
                f"v_meas < {b.v_min} m/s ではかけない、1 回最大 {b.t_max}s)")
        else:
            self.get_logger().info("speed_brake=off")
        if self.backend.name == "dryrun":
            self.get_logger().warn(
                "backend=dryrun。PWM は出力していない。実機で走らせるには "
                "backend:=fabo_pca9685 を指定すること")
        self.get_logger().warn(
            "校正マップは未校正の暫定値。実測値へ差し替えるまでは車輪を浮かせるか、"
            "即時に電源を切れる状態で低速確認すること "
            "(minicar_motor/config の pwm_params.json と "
            "motor_driver_params.yaml の警告を参照)")

    # ------------------------------------------------------------------
    def _pairs(self, x_name: str, y_name: str) -> list:
        xs = list(self.get_parameter(x_name).value)
        ys = list(self.get_parameter(y_name).value)
        if len(xs) != len(ys):
            raise ValueError(
                f"{x_name} と {y_name} は同じ長さであること: {len(xs)} != {len(ys)}")
        return [[float(a), float(b)] for a, b in zip(xs, ys)]

    def on_cmd(self, msg: Twist) -> None:
        self._cmd = (msg.linear.x, msg.angular.z)
        self._cmd_time = self.get_clock().now()

    def on_odom(self, msg: Odometry) -> None:
        """実速度を 1 次 LPF に通して保持する。

        /odom (micro-ROS、車輪エンコーダ) は約 37Hz、分解能 0.026 m/s の階段状。
        LPF は量子化の段差で P 項がばたつかない程度 (既定 0.05s) に留める。
        遅らせすぎるとつなぎ目で止まったことに気付くのが遅れる。
        """
        v = float(msg.twist.twist.linear.x)
        now = self.get_clock().now()
        if not math.isfinite(v):
            return
        if self._v_meas is None or self._odom_time is None:
            self._v_meas = v
        else:
            dt = (now - self._odom_time).nanoseconds * 1e-9
            if dt > self.odom_timeout:
                self._v_meas = v          # 途絶明けは古い値を引きずらない
            elif dt > 0.0:
                a = dt / (self.meas_tau + dt)
                self._v_meas += a * (v - self._v_meas)
        self._odom_time = now

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------
    def _slew(self, target: float) -> float:
        """舵角の変化率を制限する。サーボ機構の保護が目的。

        車両運動としての制限ではないので、既定値はサーボの実力と同程度に
        取ってある (制御を鈍らせない)。効いてほしいのは、NaN からの復帰や
        中立割り込みからの復帰で指令が瞬間的に飛ぶ場面。
        """
        step = self.slew_max * self.dt
        return float(np.clip(target, self._delta - step, self._delta + step))

    def _write(self, delta: float, u_t: float) -> None:
        """舵角とスロットルを PWM カウントとして書き、同じ値を debug へ流す。

        publish する値は「実際に書いた値」であること。変換の途中の値を
        publish すると、steer_debug との突き合わせで嘘をつく。
        """
        self._delta = delta
        u_s = self.core.steer_to_u(delta)
        c_s = self.core.to_count(u_s, "steer")
        c_t = self.core.to_count(u_t, "throttle")

        self.backend.set_count(self.ch_steer, c_s)
        self.backend.set_count(self.ch_throttle, c_t)

        self.pub_delta.publish(Float64(data=float(delta)))
        self.pub_u.publish(Float64MultiArray(data=[float(u_s), float(u_t)]))
        self.pub_count.publish(Float64MultiArray(data=[float(c_s), float(c_t)]))

    def neutral(self, center_steer: bool = True, state: float = SC_INACTIVE) -> None:
        """スロットルを中立にする。停止経路はすべてここを通る。

        中立を「出す」のであって「出すのを止める」のではない。サーボと ESC は
        最後のパルスをラッチし続けるので、publish を止めても車は走り続ける
        (safety_node.stop() と同じ理由。あちらは Twist、ここは PWM)。

        舵は既定でスルーレート制限つきで中央へ戻す。停止中に舵を切ったまま
        保持すると、サーボがタイヤの復元力に対してストールし続けて発熱する。
        後退シーケンスの中立ギャップだけは切り返しの舵を保持したいので
        center_steer=False で呼ぶ。
        """
        delta = self._slew(0.0) if center_steer else self._delta
        self._write(delta, 0.0)
        # 中立を挟んだので、次の後退要求はシーケンスをやり直す。
        self._rev_state = "idle"
        # 積分も捨てる。止まっている間に溜めた分で、再開した瞬間に飛び出さない。
        self.speed.reset()
        self._reset_brake()
        self._publish_speed(0.0, 0.0, None, state)

    def _reset_brake(self) -> None:
        if self.brake is not None:
            self.brake.reset()

    # ------------------------------------------------------------------
    def _throttle_u(self, v_cmd: float) -> float:
        """速度指令 -> 正規化スロットル。後退シーケンスをここで踏む。

        既定の "brake_neutral_reverse" は

            中立 (gap) -> 後退信号 (brake_duration) -> 中立 (gap) -> 後退

        と、後退信号を 2 回出す (ダブルタップ)。実機の ESC は前進のあとの
        1 回目の後退信号をブレーキとして受け取り、中立を挟んだ 2 回目で
        初めて後退する。2026-11-03 に車輪を浮かせて確認した: 前進 -> 後退 は
        止まるだけ、続けてもう一度後退を送ると下がった。
        neutral_neutral_reverse のままだと 1 回目の後退信号がずっとブレーキで、
        stall_stop_node の後退 (1.5s) が丸ごとブレーキになっていた。
        前進していないときに 1 回目で後退が始まる ESC でも、brake_duration だけ
        少し下がって中立に戻り、また下がるだけなので害はない。

        "neutral_neutral_reverse" は **FaBo の実装をそのまま写したもの**。
        01_find_pwm.ipynb の set_back / check_back が後退へ入るとき

            set_channel_value(THROTTLE_CH, pwm_stop); time.sleep(0.1)
            set_channel_value(THROTTLE_CH, pwm_stop); time.sleep(0.1)
            set_channel_value(THROTTLE_CH, pwm_back)

        という順を踏んでいる。中立を 2 回挟んでから後退値を出す。
        TT-02 系の ESC は前進から直接後退へ行けず、一度中立を認識させる
        必要があるため。素通しすると**ブレーキがかかるだけで下がらず**、
        safety_node のスタック脱出 (recovery_speed を負にして出す) が
        無言で効かなくなる。ログにも異常が出ないので発見が遅れる。

        FaBo は「ブレーキとして逆方向信号を送る」段を持たない。以前ここに
        あった brake 段はこちらの推測で一度削除したが、上のとおり実機で
        必要と分かったので brake_neutral_reverse として戻した。
        """
        if v_cmd >= -self.cfg.v_eps:
            # 前進または停止。次の後退要求に備えて状態を戻す。
            # [-v_eps, 0) の小さな負指令は 0 に丸める。素通しすると後退シーケンスを
            # 踏まずに負の u が ESC へ出て、意図しないブレーキになる。
            self._rev_state = "idle"
            return self.core.throttle_to_u(max(v_cmd, 0.0))

        if self.reverse_mode == "disabled":
            self.get_logger().warn(
                f"後退指令 v={v_cmd:+.2f} を却下 (reverse_mode=disabled)",
                throttle_duration_sec=1.0)
            return self.core.throttle_to_u(0.0)

        if self.reverse_mode == "direct":
            return self.core.throttle_to_u(v_cmd)

        # --- brake_neutral_reverse / neutral_neutral_reverse ---
        tap = self.reverse_mode == "brake_neutral_reverse"
        now = self._now_s()
        if self._rev_state == "idle":
            self._rev_state = "gap1"
            self._rev_until = now + self.gap_duration
            seq = (f"中立 {self.gap_duration:.2f}s -> 後退 (ブレーキ) "
                   f"{self.brake_duration:.2f}s -> 中立 {self.gap_duration:.2f}s -> 後退"
                   if tap else f"中立 {self.gap_duration:.2f}s x2 -> 後退")
            self.get_logger().info(f"後退シーケンス開始 (v={v_cmd:+.2f}): {seq}")

        if self._rev_state == "gap1":
            if now < self._rev_until:
                return 0.0
            if tap:
                self._rev_state = "brake"
                self._rev_until = now + self.brake_duration
            else:
                self._rev_state = "gap2"
                self._rev_until = now + self.gap_duration

        if self._rev_state == "brake":
            if now < self._rev_until:
                return self.core.throttle_to_u(v_cmd)
            self._rev_state = "gap2"
            self._rev_until = now + self.gap_duration

        if self._rev_state == "gap2":
            if now < self._rev_until:
                return 0.0
            self._rev_state = "engaged"
            self.get_logger().info("後退シーケンス完了。後退指令を通す")

        return self.core.throttle_to_u(v_cmd)

    # ------------------------------------------------------------------
    def _odom_fresh(self) -> bool:
        if self._v_meas is None or self._odom_time is None:
            return False
        age = (self.get_clock().now() - self._odom_time).nanoseconds * 1e-9
        return age <= self.odom_timeout

    def _odom_lost(self) -> float:
        """pi / pid で、一度は来ていた /odom が odom_lost_stop 以上途絶えていれば、その秒数。

        /odom と /imu は同じ micro-ROS (M5Stack) から来るので、/odom が止まると
        EKF の odom->base_link も AMCL も止まる。MPPI は止まった姿勢を見たまま
        指令を出し続けるので、ここで止めないと車は目隠しで走る
        (2026-10-23 の実走で 2 回とも micro-ROS が途中で止まり、その後
        舵いっぱい・throttle_map だけで 80〜255 秒走り続けた)。

        起動から一度も来ていないときは対象外 (従来どおり throttle_map で出す)。
        車輪を浮かせたベンチを M5Stack なしで回せるように。
        """
        if (self.speed_mode == "off" or self.odom_lost_stop <= 0.0
                or self._odom_time is None):
            return 0.0
        age = (self.get_clock().now() - self._odom_time).nanoseconds * 1e-9
        return age if age > self.odom_lost_stop else 0.0

    def _speed_feedback(self, v_cmd: float, u_ff: float) -> float:
        """前進中だけ PI で u_ff を補正する。使えないときは u_ff をそのまま返す。

        PI を使わない場面 (off / 停止 / 後退 / 後退シーケンス中 / /odom 途絶) では
        積分を捨てる。溜めたまま次の前進に持ち越すと、再開した瞬間に飛び出す。
        """
        forward = v_cmd > self.cfg.v_eps and self._rev_state == "idle"
        if self.speed_mode == "off" or not forward:
            self.speed.reset()
            self._reset_brake()
            self._publish_speed(v_cmd, u_ff, None, SC_INACTIVE)
            return u_ff
        if not self._odom_fresh():
            # 実速度が分からないのでブレーキもかけない (惰性で落とす従来の動き)。
            self.speed.reset()
            self._reset_brake()
            self.get_logger().warn(
                f"{self.get_parameter('odom_topic').value} が "
                f"{self.odom_timeout}s 以上来ない。速度 PI を止めて throttle_map だけで出力",
                throttle_duration_sec=1.0)
            self._publish_speed(v_cmd, u_ff, None, SC_ODOM_STALE)
            return u_ff
        # 速すぎるときはブレーキ。前進出力から中立を挟まずに入り、抜けたら
        # 下の PI の前進出力 (>= u_min) へ直接戻る (ダブルタップ式 ESC で後退に入らない)。
        if self.brake is not None:
            u_b = self.brake.update(v_cmd, self._v_meas, self.dt)
            if u_b is not None:
                # ブレーキ中は積分を捨てる。抜けた瞬間に溜めた分で飛び出さない。
                self.speed.reset()
                self._publish_speed(v_cmd, u_ff, None, SC_BRAKE, u_out=u_b)
                return u_b
        out = self.speed.update(v_cmd, self._v_meas, u_ff, self.dt)
        self._publish_speed(v_cmd, u_ff, out, SC_ACTIVE)
        return out.u

    def _publish_speed(self, v_cmd: float, u_ff: float, out, state: float,
                       u_out: float | None = None) -> None:
        v_meas = self._v_meas if self._v_meas is not None else math.nan
        if out is None:
            data = [v_cmd, v_meas, u_ff, 0.0, 0.0,
                    u_ff if u_out is None else u_out, state, 0.0]
        else:
            data = [v_cmd, v_meas, out.u_ff, out.u_p, out.u_i, out.u, state, out.u_d]
        self.pub_speed.publish(Float64MultiArray(data=[float(x) for x in data]))

    # ------------------------------------------------------------------
    def on_timer(self) -> None:
        now = self.get_clock().now()

        # 1. アーミング。ESC が中立を検出できるまでスロットルを通さない。
        if not self._armed:
            if (now - self._start_time).nanoseconds * 1e-9 >= self.arm_duration:
                self._armed = True
                self.get_logger().info(
                    f"アーミング完了 ({self.arm_duration:.1f}s の中立出力)。指令を通す")
            else:
                self.neutral()
                return

        # 2. ウォッチドッグ。上流が落ちても、解が出なくても、ここで止まる。
        if self._cmd is None or self._cmd_time is None:
            self.neutral()
            return
        age = (now - self._cmd_time).nanoseconds * 1e-9
        if age > self.timeout:
            self.neutral()
            self.get_logger().warn(
                f"cmd stale ({age:.2f}s > {self.timeout}s)。中立を出力",
                throttle_duration_sec=1.0)
            return

        # 2b. /odom 途絶。自己位置も止まっているので走らせない。戻れば再開する。
        lost = self._odom_lost()
        if lost > 0.0:
            self.neutral(state=SC_ODOM_LOST)
            self.get_logger().error(
                f"{self.get_parameter('odom_topic').value} が {lost:.1f}s 来ない "
                f"(> odom_lost_stop {self.odom_lost_stop}s)。自己位置も止まっているので"
                f"中立で停止。micro_ros_agent と M5Stack を確認 (agent 起動後に M5Stack をリセット)",
                throttle_duration_sec=1.0)
            return

        # 3. 変換。
        v, omega = self._cmd
        out = self.core.convert(v, omega, self._delta)
        if not out.valid:
            self.neutral()
            self.get_logger().error(
                f"/cmd_vel に有限でない値 (v={v} omega={omega})。中立を出力",
                throttle_duration_sec=1.0)
            return

        # 4. 出力。舵はスルーレート制限、スロットルは後退シーケンス経由。
        #    中立ギャップ中だけは舵を保持する (切り返しの舵を崩さない)。
        #    前進中はスロットルを速度 PI で補正する。
        u_t = self._throttle_u(out.v_cmd)
        u_t = self._speed_feedback(out.v_cmd, u_t)
        # 後退シーケンスのブレーキ段も、中立ギャップと同じく舵を保持する。
        in_gap = self._rev_state in ("gap1", "brake", "gap2")
        delta = self._delta if in_gap else self._slew(out.delta_rad)
        self._write(delta, u_t)

        v_meas = f"{self._v_meas:+.2f}" if self._v_meas is not None else "  n/a"
        self.get_logger().info(
            f"v={out.v_cmd:+.2f} (実測 {v_meas}) delta={np.degrees(delta):+6.2f}deg "
            f"(飽和 {abs(delta) / self.cfg.delta_max * 100:3.0f}%) "
            f"u=[{self.core.steer_to_u(delta):+.2f}, {u_t:+.2f}] "
            f"u_i={self.speed.u_i:+.3f} rev={self._rev_state}",
            throttle_duration_sec=1.0)


def main() -> None:
    rclpy.init()
    node = MotorDriverNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # 落ちるときこそ中立を書く。ESC は最後のパルスを保持するので、
        # 書かずに終わると走ったまま誰も止められなくなる。
        try:
            node.neutral()
        except Exception:
            pass
        try:
            node.backend.close()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
