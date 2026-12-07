"""cuVSLAM の設定が D455 ドライバの出力と minicar の TF 構成に合っていることを静的に検証する。"""
import ast
from pathlib import Path

import yaml


PACKAGE = Path(__file__).parents[1]
REALSENSE = PACKAGE.parent / 'minicar_realsense'


def _parameters(path):
    document = yaml.safe_load(path.read_text(encoding='utf-8'))
    return document['/**']['ros__parameters']


def _launch_arguments():
    """vslam.launch.py の args リスト(引数名 -> 既定値)を、launch を import せずに読む。"""
    tree = ast.parse((PACKAGE / 'launch' / 'vslam.launch.py').read_text(encoding='utf-8'))
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and getattr(node.targets[0], 'id', None) == 'args':
            pairs = {}
            for item in node.value.elts:
                name, default = item.elts
                pairs[name.value] = default.value if isinstance(default, ast.Constant) else None
            return pairs
    raise AssertionError('args が見つからない')


def test_frames_match_minicar_tf_tree():
    params = _parameters(PACKAGE / 'config' / 'vslam_params.yaml')
    assert params['map_frame'] == 'map'
    assert params['odom_frame'] == 'odom'
    assert params['base_frame'] == 'base_link'
    assert params['publish_map_to_odom_tf'] is True
    assert params['publish_odom_to_base_tf'] is True
    assert params['camera_optical_frames'] == [
        'camera_infra1_optical_frame', 'camera_infra2_optical_frame']
    assert params['imu_frame'] == 'camera_gyro_optical_frame'


def test_inputs_match_d455_driver():
    params = _parameters(PACKAGE / 'config' / 'vslam_params.yaml')
    d455 = _parameters(REALSENSE / 'config' / 'd455.yaml')
    assert params['num_cameras'] == 2
    assert params['rectified_images'] is True
    assert params['enable_imu_fusion'] is True
    # ドライバの IMU レートと cuVSLAM の IMU 周波数をそろえる。
    assert params['calibration_frequency'] == float(d455['gyro_fps'])
    # 画像の間隔のずれを、少なくとも 1 周期(90 Hz で約 11 ms)は許容する。
    fps = int(d455['depth_module.profile'].split('x')[2])
    assert params['image_jitter_threshold_ms'] > 1000.0 / fps


def test_launch_subscribes_realsense_topics():
    args = _launch_arguments()
    assert args['mode'] == 'mapping'
    assert args['map_dir'] == ''
    assert args['with_camera'] == 'false'
    assert args['ground_constraint'] == 'true'
    assert args['left_image'] == '/camera/infra1/image_rect_raw'
    assert args['left_camera_info'] == '/camera/infra1/camera_info'
    assert args['right_image'] == '/camera/infra2/image_rect_raw'
    assert args['right_camera_info'] == '/camera/infra2/camera_info'
    assert args['imu'] == '/camera/imu'
