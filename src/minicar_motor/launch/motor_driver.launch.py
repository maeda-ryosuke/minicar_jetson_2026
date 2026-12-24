"""motor_driver を単体で起動する（実機）。MOTOR_BENCH.md 1-2 の ros2 run と同じ引数。

    [safety_node / motor_bench] --/cmd_vel--> [motor_driver] --PWM--> 車両

    ros2 launch minicar_motor motor_driver.launch.py

    # PWM を出さずに変換だけ確かめる
    ros2 launch minicar_motor motor_driver.launch.py backend:=dryrun

    # スロットルマップを一時的に上書きする（ros2 run の -p と同じ）
    ros2 launch minicar_motor motor_driver.launch.py \
        throttle_map_u:="[-0.5,-0.10,0.0,0.25,0.25,0.375,0.50,0.625]"

    # 速度 PI を切って従来のオープンループで比べる（既定は yaml の値）
    ros2 launch minicar_motor motor_driver.launch.py speed_control:=off

    # PI に微分項を足した PID で走らせる（kd は yaml の speed_kd）
    ros2 launch minicar_motor motor_driver.launch.py speed_control:=pid

    # cmd_vel の速度が下がっている間ブレーキをかける（強さは yaml の brake_u）
    ros2 launch minicar_motor motor_driver.launch.py speed_brake:=true

raceline.launch.py と違い、backend の既定は fabo_pca9685（実機で PWM を出す）。
単体で上げる用途はベンチと実走だけなので。**車輪を浮かせてから起動する。**

raceline.launch.py も motor_driver を起動するので、同時に動かさないこと
（/cmd_vel の購読と PCA9685 への書き込みが二重になる）。

throttle_map_u は空（既定）なら motor_driver_params.yaml の値を使う。
yaml の throttle_map_v_mps と同じ長さ（今は 8 点）で渡すこと。違えばノードが起動時に落ちる。
それ以外の配列パラメータは launch 引数にしていない。必要なときは
MOTOR_BENCH.md 1-2 の ros2 run に -p を足して起動する。
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _parse_float_list(name: str, text: str) -> list:
    """"[-1.0, 0.0, 1.0]" を float のリストにする。整数が混じっても double 配列で渡す。"""
    value = yaml.safe_load(text)
    if not isinstance(value, list) or not value:
        raise ValueError(f"{name} は [a, b, ...] の形で渡すこと: {text!r}")
    return [float(v) for v in value]


def _driver_node(context):
    sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)

    overrides = {
        "vehicle_params_file": LaunchConfiguration("vehicle_params_file"),
        "pwm_params_file": LaunchConfiguration("pwm_params_file"),
        "backend": LaunchConfiguration("backend"),
        "use_sim_time": sim_time,
    }
    throttle_u = LaunchConfiguration("throttle_map_u").perform(context).strip()
    if throttle_u:
        overrides["throttle_map_u"] = _parse_float_list("throttle_map_u", throttle_u)
    speed_control = LaunchConfiguration("speed_control").perform(context).strip()
    if speed_control:
        overrides["speed_control"] = speed_control
    speed_brake = LaunchConfiguration("speed_brake").perform(context).strip().lower()
    if speed_brake:
        if speed_brake not in ("true", "false"):
            raise ValueError(f"speed_brake は true / false: {speed_brake!r}")
        overrides["speed_brake"] = speed_brake == "true"

    return [
        Node(
            package="minicar_motor",
            executable="motor_driver_node",
            name="motor_driver",
            output="screen",
            parameters=[
                LaunchConfiguration("motor_params_file"),
                overrides,
            ],
        ),
    ]


def generate_launch_description():
    motor_share = Path(get_package_share_directory("minicar_motor"))
    # 車両諸元は minicar_bringup が唯一の出所。ここへ値を写さない。
    vehicle = str(Path(get_package_share_directory("minicar_bringup"))
                  / "config/vehicle_params.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("vehicle_params_file", default_value=vehicle),
        DeclareLaunchArgument(
            "motor_params_file",
            default_value=str(motor_share / "config" / "motor_driver_params.yaml")),
        DeclareLaunchArgument(
            "pwm_params_file",
            default_value=str(motor_share / "config" / "pwm_params.json")),
        # 綴りを間違えると起動時に落ちる（黙って dryrun へ落ちない）。
        DeclareLaunchArgument("backend", default_value="fabo_pca9685"),
        # 空なら yaml の値。例: "[-1.0,-1.0,0.0,1.0,1.0]"
        DeclareLaunchArgument("throttle_map_u", default_value=""),
        # 空なら yaml の値。"off" / "pi" / "pid"（速度制御の A/B 比較用）
        DeclareLaunchArgument("speed_control", default_value=""),
        # 空なら yaml の値。"true" / "false"（cmd_vel が下がっている間のブレーキ）
        DeclareLaunchArgument("speed_brake", default_value=""),

        OpaqueFunction(function=_driver_node),
    ])
