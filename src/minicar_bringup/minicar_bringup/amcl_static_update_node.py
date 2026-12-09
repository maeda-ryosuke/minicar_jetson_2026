#!/usr/bin/env python3
"""起動時と停止中に AMCL の位置を直させるノード。

    [amcl] --/amcl_pose--> [amcl_static_update_node] --/initialpose--> [amcl]
                                   ^                 --request_nomotion_update--> [amcl]
                        /odom (車輪エンコーダ)

1. 起動時: AMCL の initial_pose パラメータは共分散 0 で粒子を 1 点に置く。実際の置き位置は
   毎回 7〜31 cm・数度ずれていて (2026-12 の bag 4 本を停止中のスキャンで照合)、粒子が 1 点の
   まま発進すると、方位を ±7〜14° 振りながら横のずれを直す (1 つ目のヘアピン手前の蛇行)。
   そこで AMCL が動き出したら、同じ姿勢を共分散付きで /initialpose に出し直す。
   /amcl_pose の共分散が広がったら受け付けられたとみなし、広がらなければ出し直す。
2. 停止中: /odom の速度が still_time 以上ほぼ 0 なら request_nomotion_update を周期的に呼ぶ
   (AMCL は動かないと照合しない)。起動直後の待ち時間と、衝突して止まったとき
   (stall_stop が後退に入るまでの間) の両方がこれに当たる。1 回の停止での回数に上限がある。
"""

import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_srvs.srv import Empty

from minicar_bringup.amcl_static_update import StaticUpdateConfig, StaticUpdatePolicy


class AmclStaticUpdateNode(Node):
    def __init__(self):
        super().__init__("amcl_static_update_node")
        p = self.declare_parameter
        p("initial_x", 0.0)
        p("initial_y", 0.0)
        p("initial_yaw", 0.0)
        p("initial_std_xy", 0.2)        # [m]   /initialpose の標準偏差
        p("initial_std_yaw_deg", 6.0)   # [deg]
        # /amcl_pose の共分散がこれ以上になったら /initialpose が受け付けられたとみなす
        # (位置の標準偏差 [m])。粒子が 1 点のときは 0。
        p("accept_std_xy", 0.03)
        p("resend_period", 1.0)         # [s] 受け付けられなければ出し直す周期
        p("odom_topic", "/odom")
        d = StaticUpdateConfig()
        p("speed_zero", d.speed_zero)
        p("still_time", d.still_time)
        p("update_period", d.period)
        p("max_updates_per_stop", d.max_updates_per_stop)
        g = lambda n: self.get_parameter(n).value  # noqa: E731

        self.policy = StaticUpdatePolicy(StaticUpdateConfig(
            speed_zero=float(g("speed_zero")), still_time=float(g("still_time")),
            period=float(g("update_period")), max_updates_per_stop=int(g("max_updates_per_stop"))))

        self.amcl_active = False
        self.initialized = False
        self.last_sent = None
        self.pending = None
        self.v = None

        self.pub_init = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 1)
        # nav2_amcl の /amcl_pose は transient local
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(
            Odometry, g("odom_topic"), self.on_odom, qos_profile_sensor_data)
        self.cli = self.create_client(Empty, "/request_nomotion_update")
        self.create_timer(min(float(g("update_period")), 0.1), self.tick)

        self.get_logger().info(
            f"起動時に ({g('initial_x')}, {g('initial_y')}, {g('initial_yaw')}) を "
            f"σ {g('initial_std_xy')} m / {g('initial_std_yaw_deg')}° で /initialpose に出す。"
            f"{g('odom_topic')} が {self.policy.cfg.still_time}s 以上 {self.policy.cfg.speed_zero} m/s 未満なら "
            f"{self.policy.cfg.period}s ごとに照合 (1 回の停止で最大 {self.policy.cfg.max_updates_per_stop} 回)")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg: Odometry) -> None:
        v = float(msg.twist.twist.linear.x)
        if math.isfinite(v):
            self.v = v
            self.policy.update_speed(v, self._now())

    def on_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self.amcl_active = True
        if self.initialized or self.last_sent is None:
            return
        c = msg.pose.covariance
        std = math.sqrt(max(c[0], c[7], 0.0))
        if std >= float(self.get_parameter("accept_std_xy").value):
            self.initialized = True
            p = msg.pose.pose
            self.get_logger().info(
                f"/initialpose が受け付けられた (位置 σ {std:.3f} m, 推定 "
                f"{p.position.x:+.3f}, {p.position.y:+.3f})。停止中の照合を開始")

    def send_initial_pose(self) -> None:
        g = lambda n: float(self.get_parameter(n).value)  # noqa: E731
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x = g("initial_x")
        m.pose.pose.position.y = g("initial_y")
        yaw = g("initial_yaw")
        m.pose.pose.orientation.z = math.sin(yaw / 2)
        m.pose.pose.orientation.w = math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = g("initial_std_xy") ** 2
        cov[35] = math.radians(g("initial_std_yaw_deg")) ** 2
        m.pose.covariance = cov
        self.pub_init.publish(m)
        self.last_sent = self._now()
        self.get_logger().info("/initialpose を送った")

    def tick(self) -> None:
        now = self._now()
        if not self.initialized:
            # AMCL が active になり (/amcl_pose が出たら)、/initialpose を送る。
            # 受け付けられるまで resend_period ごとに出し直す
            if self.amcl_active and (
                    self.last_sent is None
                    or now - self.last_sent >= float(self.get_parameter("resend_period").value)):
                self.send_initial_pose()
            return
        if self.pending is not None and not self.pending.done():
            return
        if self.policy.should_request(now) and self.cli.service_is_ready():
            self.pending = self.cli.call_async(Empty.Request())


def main() -> None:
    rclpy.init()
    node = AmclStaticUpdateNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
