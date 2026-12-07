"""同一コンテナのTG30(生/scan)、静的TF、任意でD455を起動する。

SLAM用のscanフィルタはslam_*.launch.pyが起動する。bagには生/scanだけを残し、
再生時にフィルタ条件を変えられるようにするため。

compose はコンテナ起動時にこの launch を立ち上げない。race*.launch.py /
perception.launch.py が with_sensors:=true(既定)で一緒に起動するか、単独で起動する。

    ros2 launch minicar_bringup sensors.launch.py                                  # TG30 のみ
    ros2 launch minicar_bringup sensors.launch.py enable_camera:=true              # TG30 + D455
    ros2 launch minicar_bringup sensors.launch.py enable_lidar:=false enable_camera:=true  # D455 のみ
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_file = Path(get_package_share_directory('minicar_scan')) / 'launch/tg30.launch.py'
    d455_launch_file = (
        Path(get_package_share_directory('minicar_realsense')) / 'launch/d455.launch.py'
    )
    return LaunchDescription([
        # TG30 を繋いでいない PC などで D455 だけ使うときに false。
        DeclareLaunchArgument('enable_lidar', default_value='true'),
        # D455未接続でもLiDAR系を起動できるよう既定は無効。
        DeclareLaunchArgument('enable_camera', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_file)),
            condition=IfCondition(LaunchConfiguration('enable_lidar')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(d455_launch_file)),
            condition=IfCondition(LaunchConfiguration('enable_camera')),
        ),
    ])
