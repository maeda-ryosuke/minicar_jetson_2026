#!/usr/bin/env python3
"""走行モードを /run_mode (std_msgs/String) に出す。

    /odom (走り出した瞬間) ──┐
    TF map -> base_link ────┴─> [runmode_publisher] --/run_mode--> (各ノードが購読)

    RUN --(残り時間が 0)--> PARKING --(駐車ゾーンに入った)--> PARKING_END

判定の中身は runmode.py。

/run_mode は TRANSIENT_LOCAL なので、あとから起動したノードや ros2 topic echo にも
今のモードが届く。加えて rate で出し続けるので bag にも残る。

どのくぼみに停めるかは当日まで分からないので、parking_spot で選ぶ (既定は空で、
指定し忘れたら起動時に落とす)。くぼみの多角形は parking_zones.yaml。
判定に使う点は base_link の原点。車体がはみ出さないよう、多角形はくぼみより
手前 (奥側) に縮めて描く。

    ros2 launch runmode_publisher runmode_publisher.launch.py parking_spot:=spot2
"""

import math

import rclpy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from runmode_publisher.runmode import (
    PARKING, PARKING_END, RunModeConfig, RunModeMachine, load_parking_zones)


class RunModePublisher(Node):
    def __init__(self):
        super().__init__("runmode_publisher")

        self.declare_parameter("parking_zones_yaml", "")
        # 当日決める。空なら起動時に落とす (別のくぼみに停めるつもりで既定のくぼみに
        # 向かっていた、に気付けないため)。
        self.declare_parameter("parking_spot", "")
        defaults = RunModeConfig()
        self.declare_parameter("parking_time", defaults.parking_time)
        self.declare_parameter("arm_speed", defaults.arm_speed)
        self.declare_parameter("rate", 10.0)
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("run_mode_topic", "/run_mode")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")

        zones_yaml = str(self.get_parameter("parking_zones_yaml").value)
        if not zones_yaml:
            raise ValueError("parking_zones_yaml に駐車ゾーン定義 YAML のパスを指定してください")
        self.zones = load_parking_zones(zones_yaml)
        self.spot = str(self.get_parameter("parking_spot").value)
        if self.spot not in self.zones:
            raise ValueError(
                f"parking_spot に {sorted(self.zones)} のどれかを指定してください "
                f"(指定値: '{self.spot}')")

        self.sm = RunModeMachine(
            RunModeConfig(
                parking_time=float(self.get_parameter("parking_time").value),
                arm_speed=float(self.get_parameter("arm_speed").value)),
            self.zones[self.spot])
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self._last_report = None   # 残り時間ログの最後の区切り

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # motor_driver / stall_stop と同じく sensor_data (best effort)。
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self.on_odom,
            qos_profile_sensor_data)
        self.pub = self.create_publisher(
            String, self.get_parameter("run_mode_topic").value,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_markers = self.create_publisher(
            MarkerArray, "/runmode_publisher/markers", 1)

        self.pub.publish(String(data=self.sm.mode))
        self.create_timer(1.0 / float(self.get_parameter("rate").value), self.on_timer)
        self.create_timer(1.0, self.publish_markers)

        self.get_logger().info(
            f"runmode_publisher started. 駐車先 {self.spot} / 走り出して "
            f"{self.sm.cfg.parking_time:.0f}s で PARKING "
            f"(実速 {self.sm.cfg.arm_speed} m/s を超えた時点から数える)")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg: Odometry) -> None:
        started = self.sm.t_start is not None
        self.sm.update_odom(float(msg.twist.twist.linear.x), self._now())
        if not started and self.sm.t_start is not None:
            self.get_logger().info(
                f"走り出した。{self.sm.cfg.parking_time:.0f}s 後に PARKING へ切り替える")

    def _pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time(), timeout=Duration(seconds=0.0))
        except TransformException as e:
            if self.sm.mode == PARKING:
                self.get_logger().warn(
                    f"TF {self.map_frame}->{self.base_frame} が取れず駐車判定できない: {e}",
                    throttle_duration_sec=2.0)
            return None
        return (tf.transform.translation.x, tf.transform.translation.y)

    def on_timer(self) -> None:
        t = self._now()
        pose = self._pose()
        changed = self.sm.update(t, pose)
        self.pub.publish(String(data=self.sm.mode))

        if changed == PARKING:
            self.get_logger().error(      # 目立たせたいので error レベル
                f"[RUN_MODE] 残り時間 0 -> PARKING (駐車先 {self.spot})")
        elif changed == PARKING_END:
            self.get_logger().error(
                f"[RUN_MODE] 駐車ゾーン {self.spot} に入った "
                f"(x={pose[0]:.2f}, y={pose[1]:.2f}) -> PARKING_END")

        # 残り時間のログ。30s ごと、最後の 10s は 1s ごと。
        rem = self.sm.remaining(t)
        if self.sm.mode == RUN and rem is not None:
            mark = ("s", math.ceil(rem)) if rem <= 10.0 else ("m", math.ceil(rem / 30.0))
            if mark != self._last_report:
                self._last_report = mark
                self.get_logger().info(f"PARKING まで残り {math.ceil(rem)}s")

    def publish_markers(self) -> None:
        """くぼみの多角形を RViz に出す。選んだくぼみは緑、他は灰色。"""
        arr = MarkerArray()
        for i, (name, poly) in enumerate(sorted(self.zones.items())):
            chosen = name == self.spot
            line = Marker()
            line.header.frame_id = self.map_frame
            line.ns = "parking_zones"
            line.id = 2 * i
            line.type = Marker.LINE_STRIP
            line.scale.x = 0.03
            line.color.r, line.color.g, line.color.b = (0.0, 1.0, 0.2) if chosen else (0.6, 0.6, 0.6)
            line.color.a = 1.0
            line.pose.orientation.w = 1.0
            line.points = [Point(x=x, y=y) for x, y in poly + poly[:1]]
            text = Marker()
            text.header.frame_id = self.map_frame
            text.ns = "parking_zone_names"
            text.id = 2 * i + 1
            text.type = Marker.TEXT_VIEW_FACING
            text.scale.z = 0.15
            text.color.r, text.color.g, text.color.b, text.color.a = 1.0, 1.0, 1.0, 1.0
            text.pose.position.x = sum(p[0] for p in poly) / len(poly)
            text.pose.position.y = sum(p[1] for p in poly) / len(poly)
            text.pose.orientation.w = 1.0
            text.text = f"{name}{' [' + self.sm.mode + ']' if chosen else ''}"
            arr.markers += [line, text]
        self.pub_markers.publish(arr)


def main() -> None:
    rclpy.init()
    node = RunModePublisher()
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
