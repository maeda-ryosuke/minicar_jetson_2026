"""runmode_publisher ノードだけを起動する(実機)。

    ros2 launch runmode_publisher runmode_publisher.launch.py parking_spot:=center
    ros2 launch runmode_publisher runmode_publisher.launch.py parking_spot:=east parking_time:=10.0

parking_spot は parking_zones.yaml の name (west / center / east)。既定は空で、
指定し忘れたら起動時に落とす。
parking_zones_yaml はファイル名だけなら runmode_publisher/config/ の下、"/" を含めば
そのパスとして読む。parking_time は空なら params_file の値。
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _config():
    return Path(get_package_share_directory("runmode_publisher")) / "config"


def _resolve(value):
    """ファイル名だけなら config/ の下を探す。存在しなければ起動時に落とす。"""
    if "/" not in value:
        value = str(_config() / value)
    if not Path(value).is_file():
        raise FileNotFoundError(f"見つからない: {value}")
    return value


def _node(context):
    lc = lambda name: LaunchConfiguration(name).perform(context).strip()  # noqa: E731
    overrides = {
        "parking_zones_yaml": _resolve(lc("parking_zones_yaml")),
        "parking_spot": lc("parking_spot"),
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
    }
    if lc("parking_time"):
        overrides["parking_time"] = float(lc("parking_time"))
    return [Node(
        package="runmode_publisher",
        executable="runmode_publisher",
        name="runmode_publisher",
        output="screen",
        parameters=[_resolve(lc("params_file")), overrides],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("params_file", default_value="runmode_params.yaml"),
        DeclareLaunchArgument("parking_zones_yaml", default_value="parking_zones.yaml"),
        DeclareLaunchArgument("parking_spot", default_value=""),
        DeclareLaunchArgument("parking_time", default_value=""),
        OpaqueFunction(function=_node),
    ])
