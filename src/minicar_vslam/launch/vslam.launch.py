"""Isaac ROS cuVSLAM を起動し、map -> odom -> base_link を出す(D455 のステレオIR + IMU)。

    D455 (/camera/infra1,2, /camera/imu) --> [visual_slam_node] --> TF map -> odom -> base_link
                                                                 /visual_slam/tracking/odometry

前提(この launch の外で起動済み):
  * D455 と取付TF。この launch の with_camera:=true で一緒に起動するか、
    sensors.launch.py enable_camera:=true で起動しておく。
  * TF の出し元が重ならないよう、ホストの robot_localization(odom -> base_link)と
    SLAM Toolbox / AMCL(map -> odom)は止めておく。

地図作成と、保存した地図での自己位置推定:

    # 地図作成。map_dir を指定すると、Ctrl-C で終了したときにそこへ保存する。
    ros2 launch minicar_vslam vslam.launch.py with_camera:=true map_dir:=/maps/vslam/track_v1
    # 起動中に保存する場合
    ros2 service call /visual_slam/save_map \\
      isaac_ros_visual_slam_interfaces/srv/FilePath "{file_path: /maps/vslam/track_v1}"

    # 自己位置推定。起動時に map_dir の地図で、地図の原点(地図作成を始めた位置)付近を探す。
    # 見つからなければ RViz の 2D Pose Estimate(/initialpose)で位置を与える。
    ros2 launch minicar_vslam vslam.launch.py with_camera:=true mode:=localization \\
      map_dir:=/maps/vslam/track_v1

    # カメラを手で持って試すとき(車体の平面拘束を外す)
    ros2 launch minicar_vslam vslam.launch.py with_camera:=true ground_constraint:=false

パラメータは vslam_params_file(既定 config/vslam_params.yaml)。compose が src の config を
マウントしているので、yaml を直して launch を再起動すれば docker build なしで反映される。
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

MODES = ("mapping", "localization")


def _share(package):
    return Path(get_package_share_directory(package))


def _is_true(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ("true", "1")


def _visual_slam(context):
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in MODES:
        # 綴り間違いで意図しないモードのまま進まないよう、起動時に落とす。
        raise ValueError(f"mode は {list(MODES)} のどれか: {mode!r}")
    map_dir = LaunchConfiguration("map_dir").perform(context)

    overrides = {
        "use_sim_time": _is_true(context, "use_sim_time"),
        "enable_ground_constraint_in_odometry": _is_true(context, "ground_constraint"),
    }
    if mode == "mapping":
        # 空なら保存しない(save_map サービスで保存する)。
        overrides["save_map_folder_path"] = map_dir
    else:
        if not map_dir:
            raise ValueError("mode:=localization には map_dir:=<保存した地図のディレクトリ> が必要")
        if not Path(map_dir).is_dir():
            raise ValueError(f"map_dir が見つからない: {map_dir}")
        overrides["load_map_folder_path"] = map_dir
        overrides["localize_on_startup"] = True

    visual_slam = ComposableNode(
        name="visual_slam_node",
        package="isaac_ros_visual_slam",
        plugin="nvidia::isaac_ros::visual_slam::VisualSlamNode",
        parameters=[LaunchConfiguration("vslam_params_file").perform(context), overrides],
        remappings=[
            ("visual_slam/image_0", LaunchConfiguration("left_image")),
            ("visual_slam/camera_info_0", LaunchConfiguration("left_camera_info")),
            ("visual_slam/image_1", LaunchConfiguration("right_image")),
            ("visual_slam/camera_info_1", LaunchConfiguration("right_camera_info")),
            ("visual_slam/imu", LaunchConfiguration("imu")),
            # RViz の 2D Pose Estimate で、自己位置推定の位置のヒントを与える。
            ("visual_slam/initial_pose", "/initialpose"),
        ],
    )
    return [ComposableNodeContainer(
        name="visual_slam_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container",
        composable_node_descriptions=[visual_slam],
        output="screen",
        # Ctrl-C 後、終了時の地図保存(save_map_folder_path)が終わるまで SIGTERM を待つ(既定 5 秒)。
        sigterm_timeout="60",
    )]


def generate_launch_description():
    config = _share("minicar_vslam") / "config"

    args = [
        ("use_sim_time", "false"),
        ("mode", "mapping"),
        # mapping: 終了時の保存先(空なら保存しない)。localization: 読み込む地図。
        ("map_dir", ""),
        ("vslam_params_file", str(config / "vslam_params.yaml")),
        # 車載は true(平面に拘束)。カメラを手で持って試すときは false。
        ("ground_constraint", "true"),
        # D455 もこの launch で起動する(sensors.launch.py で起動済みなら false のまま)。
        ("with_camera", "false"),
        ("mount_params_file",
         str(_share("minicar_realsense") / "config" / "camera_mount.yaml")),
        # 入力トピック(realsense-ros の名前のまま)。
        ("left_image", "/camera/infra1/image_rect_raw"),
        ("left_camera_info", "/camera/infra1/camera_info"),
        ("right_image", "/camera/infra2/image_rect_raw"),
        ("right_camera_info", "/camera/infra2/camera_info"),
        ("imu", "/camera/imu"),
    ]

    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default) for name, default in args],

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(_share("minicar_realsense") / "launch" / "d455.launch.py")),
            launch_arguments={
                "mount_params_file": LaunchConfiguration("mount_params_file"),
            }.items(),
            condition=IfCondition(LaunchConfiguration("with_camera")),
        ),
        OpaqueFunction(function=_visual_slam),
    ])
