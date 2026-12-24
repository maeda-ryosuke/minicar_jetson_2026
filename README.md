# jetson_humble

Jetson実機上でTG30 LiDAR、ROS 2 Humble、SLAM Toolbox、Nav2 MPPI、
RealSense D455ドライバ、Isaac ROS cuVSLAMを動かすDocker環境。
ベースはIsaac ROS 3.2のROS 2 Humbleイメージで、同じDockerfile / composeのまま
Jetson(arm64)でもNVIDIA GPU付きのPC(amd64)でもbuildできる(「cuVSLAM」の節)。
Gazebo、`robot_localization`はコンテナに含めない。PCでbagを再生する`replay`イメージは
画面表示用のパッケージを足したもの(§11)。

このディレクトリは自己完結しており、`minicar_gazebo/`を参照しない。

## パッケージ構成

`src/` 以下は colcon でビルドできる `ament_python` パッケージ(主なもの)。

| パッケージ | 内容 |
| --- | --- |
| `minicar_scan` | TG30起動・設定・静的TF、SLAM用scanフィルタ |
| `minicar_realsense` | D455ドライバと取付静的TF |
| `minicar_vslam` | Isaac ROS cuVSLAMの起動launch・設定・RViz設定 |
| `minicar_ftg` | FTG目標点生成と設定 |
| `minicar_mppi` | MPPIノード、ROS非依存コア、設定、オフラインテスト |
| `minicar_safety` | 指令監視・制限・停止・復帰と設定 |
| `minicar_bringup` | 統合launch、SLAM設定、共有車両諸元 |
| `minicar_nav2` | Nav2 MPPI設定とレースライン走行系の統合launch |
| `minicar_raceline` | CSVレースライン、FollowPath送信、ラップ管理 |
| `minicar_motor` | Twistから舵角・速度・PCA9685 PWMへの変換 |

Docker内では外部パッケージ `ydlidar_ros2_driver` と `realsense-ros` を、`src/` とは別の
ワークスペース `/opt/ext_ws` に取得してビルドする。
YDLidar-SDK・librealsense・ドライバのコミットはDockerfileで固定している。
`tg30_publisher/` は実行時・ビルド時とも不要。

Docker build 時に `src/` を `/ws/src` へコピーして `colcon build` し、シェル起動時に
`/opt/ext_ws/install` と `/ws/install` を読み込む。Dockerfileは重い層(ベースイメージ・apt・
SDK・外部ドライバ)を先に、`src/` を最後に置いているので、`src/` だけを変えた再ビルドは
自作パッケージのビルドだけで済む。コード・設定を変更したら
`docker compose up -d --build` で再ビルド・コンテナ再作成する。
地図は `/maps`、rosbag は `/bags` に書き出し、ホストに保持する。

実機でのbag記録は「10. 実機でbagを記録する」、PCでの再生は「11. PCでbag再生してmappingを検証する」を参照。

ROS 2 Humble と依存関係がある環境では、このディレクトリで
`source /opt/ros/humble/setup.bash && colcon build`、
`source install/setup.bash` によりDockerなしでも使用できる。
センサ起動には別途、Dockerfileと同じSDK・ドライバの導入が必要。

個別ノードは `ros2 run minicar_scan scan_filter_node` などで起動する。
FTG・MPPI・safetyの単独起動時は、共有車両諸元を明示する:

```bash
ros2 run minicar_mppi mppi_node --ros-args \
  --params-file "$(ros2 pkg prefix --share minicar_mppi)/config/mppi_params.yaml" \
  -p vehicle_params_file:="$(ros2 pkg prefix --share minicar_bringup)/config/vehicle_params.yaml"
```

統合launchでは車両諸元を自動で渡す。`vehicle_params_file:=/absolute/path/file.yaml`
で上書きできる。`use_sim_time` の既定値は `false`。
MPPIはFTGをimportせず、`PointStamped` トピックで目標点を受け取る。
SLAM用の `/scan_filtered`、FTGの `/ftg/scan_filtered` と
MPPIが障害物判定に使う生の `/scan` は区別する。

## D455ドライバ

D455のドライバ(`realsense2_camera`)とIsaac ROS cuVSLAMは、どちらもこの`jetson`コンテナで動かす。
Isaac ROS 3.2のRealSense要件に合わせ、次の組み合わせに固定している。

| 項目 | バージョン |
| --- | --- |
| D455ファームウェア | 5.13.0.50 |
| librealsense (RSUSB backend, CUDAなし) | 2.55.1 |
| realsense-ros | 4.51.1-isaac (`NVIDIA-ISAAC-ROS/realsense-ros`) |

publishするトピックはrealsense-rosの名前のまま(remapしない)。

| トピック | 内容 |
| --- | --- |
| `/camera/infra1/image_rect_raw`, `/camera/infra1/camera_info` | 左IR 640x360 90 Hz |
| `/camera/infra2/image_rect_raw`, `/camera/infra2/camera_info` | 右IR 640x360 90 Hz |
| `/camera/imu` | gyro/accel統合 200 Hz |

### 1. D455取付TFを設定

`src/minicar_realsense/config/camera_mount.yaml`に、実測した
`base_link -> camera_link`の並進[m]とroll/pitch/yaw[rad]を設定する。
測定後に`configured: true`へ変更する(configはコンテナにマウント済みなので再buildは不要)。
全要素ゼロのidentityや未設定状態では、誤った`base_link`オドメトリを防ぐためlaunchがエラー終了する。

### 2. 接続とファームウェアを確認

D455をUSB 3.xポートへ接続する。ホストで`lsusb -t`を実行し、D455(`uvcvideo`)の行が
`5000M`以上であること。`480M`ならUSB 2.0で繋がっており、帯域が足りない
(USB 3対応と明記されたケーブルに替える。充電用のType-Cケーブルの多くはUSB 2.0のみ)。

```bash
docker compose exec jetson bash -c "rs-enumerate-devices -s"     # Firmware Version を確認
# 5.13.0.50 でなければ更新する
docker compose exec jetson bash -c "rs-fw-update -f /maps/Signed_Image_UVC_5_13_0_50.bin"
```

公式推奨に従い、ホストのカーネル受信バッファを増やしておく。

```bash
sudo sysctl -w net.core.rmem_max=2147483647 net.core.rmem_default=2147483647
```

### 3. D455を起動

```bash
# TG30 + D455
docker compose exec jetson bash -c "ros2 launch minicar_bringup sensors.launch.py enable_camera:=true"
# D455 だけ(TG30 を繋いでいない PC など)
docker compose exec jetson bash -c "ros2 launch minicar_bringup sensors.launch.py enable_lidar:=false enable_camera:=true"

docker compose exec jetson bash -c "ros2 topic hz /camera/infra1/image_rect_raw"
docker compose exec jetson bash -c "ros2 topic hz /camera/imu"
docker compose exec jetson bash -c "ros2 run tf2_ros tf2_echo base_link camera_infra1_optical_frame"
```

左右IRは約90 Hz、IMUは約200 Hzが目安。

### 4. 露光

IRの露光は自動にせず、コースの明るい場所に合わせて`src/minicar_realsense/config/d455.yaml`で固定している
(露光4500 us、ゲイン16。2026-12-23のbag 2本で自動露光が選んだ最短値による)。
暗い場所は自動露光のときより暗く写る。照明が変わったら値を見直す。

```bash
docker compose exec jetson bash -c "ros2 param get /camera/camera depth_module.enable_auto_exposure"  # False
docker compose exec jetson bash -c "ros2 param get /camera/camera depth_module.exposure"              # 4500
docker compose exec jetson bash -c "ros2 topic echo --once /camera/infra1/metadata"                   # actual_exposure が約4500、auto_exposure が 0
```

暗すぎるときは、起動したままゲインから調整し(明るい場所の白飛びとノイズは増える)、決めた値をyamlに書く。
露光は90 Hzの1フレーム(約11.1 ms)より短くする。

```bash
docker compose exec jetson bash -c "ros2 param set /camera/camera depth_module.gain 32"
```

## cuVSLAM

`minicar_vslam`パッケージの`vslam.launch.py`がIsaac ROS cuVSLAM(`isaac_ros_visual_slam`)を起動し、
D455のステレオIR + IMUから`map -> odom -> base_link`をpublishする。
設定は`src/minicar_vslam/config/vslam_params.yaml`(コンテナにマウント済み)。
地図はコンテナ内`/maps/vslam/<名前>`(ホストの`maps/vslam/`)に保存する。

cuVSLAMを使うときは、TFの出し元が重ならないよう次を止めておく。

- ホストの`robot_localization`(`odom -> base_link`)
- SLAM Toolbox / AMCL(`map -> odom`)。race系・perceptionのlaunchとは同時に起動しない

### 必要なもの

- NVIDIA GPUと`nvidia`ランタイム(composeが`runtime: nvidia`を指定する)
  - Jetson: JetPack 6.2 (R36.4.3)。`docker info | grep -i runtime`に`nvidia`が出ること
  - PC: Ubuntu 22.04、ドライバ560以上、`nvidia-container-toolkit`。ホストで`nvidia-smi`が動くこと
    (カーネル更新後に`nvidia-smi`が失敗する場合は、そのカーネル用の
    `linux-modules-nvidia-<版>-<カーネル>`を入れて再起動する)
- `nvcr.io`からIsaac ROSのベースイメージ(10 GB超)をpullできること
- D455がUSB 3.xで接続され、取付TFを設定済みであること(上の「D455ドライバ」)

### 地図作成と自己位置推定

```bash
docker compose up -d --build jetson

# 地図作成(D455 も一緒に起動)。Ctrl-C で終了すると map_dir に保存する。
docker compose exec jetson bash -c "ros2 launch minicar_vslam vslam.launch.py \
  with_camera:=true map_dir:=/maps/vslam/track_v1"
# 起動中に保存する場合
docker compose exec jetson bash -c "ros2 service call /visual_slam/save_map \
  isaac_ros_visual_slam_interfaces/srv/FilePath '{file_path: /maps/vslam/track_v1}'"

# 自己位置推定。地図の原点(地図作成を始めた位置)付近から探す。
docker compose exec jetson bash -c "ros2 launch minicar_vslam vslam.launch.py \
  with_camera:=true mode:=localization map_dir:=/maps/vslam/track_v1"
```

D455を`sensors.launch.py`で起動済みなら`with_camera:=true`を外す。
カメラを手で持って試すときは`ground_constraint:=false`を付ける(車載では平面に拘束する)。
起動時に位置が見つからなければ、RVizの2D Pose Estimate(`/initialpose`)で位置を与える。

確認:

```bash
docker compose exec jetson bash -c "ros2 topic hz /visual_slam/tracking/odometry"
docker compose exec jetson bash -c "ros2 topic echo /visual_slam/status --once"
docker compose exec jetson bash -c "ros2 run tf2_ros tf2_echo map base_link"
```

### PCで表示する

`replay`コンテナのRViz2を、`jetson`コンテナと同じDomainで開く。
PCで試すときは、LAN上の実機と混ざらないよう`ROS_LOCALHOST_ONLY=1`をexportしてから
`jetson`を起動する(`replay`も`ROS_LOCALHOST_ONLY=1`)。

```bash
export ROS_LOCALHOST_ONLY=1
docker compose up -d jetson
xhost +local:
docker compose --profile replay up -d replay
docker compose exec -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} replay bash -c \
  "rviz2 -d \$(ros2 pkg prefix --share minicar_vslam)/rviz/vslam.rviz"
```

## 既存TG30構成の責務

以下は`jetson`サービスで従来のTG30 + SLAM Toolboxを使う場合の構成であり、
cuVSLAM(`vslam.launch.py`)とは同時に起動しない。ROS 2通信はDockerのhost networkを使う。
TFのpublisherは次の1箇所ずつにする。

```text
map ──> odom ──> base_link ──> laser_frame
  SLAM      host側             コンテナ側
 Toolbox   robot_localization   static TF
```

- Jetsonホスト
  - 既存の`robot_localization`をネイティブ実行する。
  - `/odometry/filtered`と動的TF `odom -> base_link`をpublishする。
  - `/imu/data`とIMUのセンサTFをpublishする。
- Dockerコンテナ
  - TG30から`/scan`をpublishし、`base_link -> laser_frame`の静的TFを配信する。
  - ホストの`/odometry/filtered`、`/imu/data`、`/tf`、`/tf_static`をsubscribeする。
  - SLAM Toolboxを起動したときだけ`map -> odom`をpublishする。
  - `robot_localization`や`odom -> base_link`の変換を起動しない。

## 1. ホストのDDS設定を確認

コンテナは、Composeを実行したシェルの設定を引き継ぐ。ホスト側ROS 2と同じ値を
exportしてからbuild・起動する。未設定時の既定値はDomain ID `0`、Fast DDS、
`ROS_LOCALHOST_ONLY=0`。

```bash
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
echo "ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}"

# 以下は例。ホストで別の値を使用している場合は、その値へ置き換える。
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
```

ホストがCyclone DDSを明示使用している場合は、次のように合わせる。イメージには
Fast DDSとCyclone DDSの両方をインストールしてある。

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

D455の画像とcuVSLAMは同じ`jetson`コンテナ内で受け渡すため、RMWの違いの影響は受けない。
Isaac ROSのベースイメージの既定もFast DDS(`rmw_fastrtps_cpp`)。

### ホストのノードのデータがコンテナに届かない場合(SHMの権限)

ホストとコンテナが同じFast DDSでも、`ros2 topic list`には見えるのに
`ros2 topic echo`で何も届かないことがある。host network + host IPCのため
Fast DDSは同一ホストと判定してSHMを使うが、コンテナ(root)が作った受信用SHMに
ホストの一般ユーザーのプロセスが書き込めず、データが黙って捨てられる。
micro-ROS Agentの`/imu`、`/odom`や`robot_localization`の`/odometry/filtered`、`/tf`が該当する。

切り分け: コンテナ内で次の2つを比べ、後者だけ届けばこの問題。

```bash
ros2 topic echo /imu sensor_msgs/msg/Imu
FASTRTPS_DEFAULT_PROFILES_FILE=/etc/minicar/fastdds_udp_only.xml \
  ros2 topic echo /imu sensor_msgs/msg/Imu --no-daemon
```

対策: ホスト側のROS 2ノードだけUDP専用にする。コンテナ(root)同士はSHMのまま使える。Jetsonホストの`~/.bashrc`末尾に追記する(パスはcloneした場所に合わせる)。

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/workspace/workspace_2026/minicar_jetson_2026/docker/fastdds_udp_only.xml
```

SSHセッションを開き直し、`ros2 daemon stop`の後にmicro-ROS Agent、`robot_localization`を
再起動する。systemd等で起動する場合は`.bashrc`が読まれないため、`Environment=`にも同じ値を書く。

## 2. Buildと起動

buildしたマシンに合わせて、Isaac ROS 3.2のベースイメージ(Jetsonはaarch64、PCはx86_64)が
自動で選ばれる。初回はベースイメージのpullとlibrealsenseのbuildに時間がかかる。
TG30をUSB接続し、旧`tg30_publisher`とホスト側の同じLiDAR静的TFを停止しておく。
コンテナはホストの`/dev`をそのまま見る。TG30のポートは`src/minicar_scan/config/TG30.yaml`の
`port`(既定`/dev/ttyUSB0`)。異なる場合は`/dev/serial/by-id/実際のデバイス名`などに書き換えて再buildする。

```bash
cd <リポジトリのルート>
docker compose config
docker compose build
docker compose up -d
docker compose exec jetson bash
```

コンテナは起動時に何も立ち上げない(センサが繋がっていなくても起動できる)。
TG30(生の`/scan`)と静的TFは`sensors.launch.py`が起動する。`race.launch.py` /
`race_zone.launch.py` / `perception.launch.py`は既定(`with_sensors:=true`)でこれも一緒に起動するので、
そのまま実行すればよい。センサだけ先に確かめるときは単独で起動し、その後のlaunchには
`with_sensors:=false`を付ける(二重に起動するとTG30のシリアルポートを取り合う)。
SLAM用scanフィルタ(`/scan_filtered`)は`slam_mapping.launch.py`/`slam_localization.launch.py`が起動する。
`privileged`や別のLiDAR/GUIコンテナは使用しない。

```bash
docker compose exec jetson bash -c "ros2 launch minicar_bringup sensors.launch.py"
# 別の端末で
docker compose exec jetson ros2 topic hz /scan
docker compose exec jetson ros2 topic echo /scan --once --qos-reliability best_effort
docker compose exec jetson ros2 run tf2_ros tf2_echo base_link laser_frame
```

目安は約10 Hz、`frame_id: laser_frame`、有効な距離データの継続受信。
TG30の設定は`src/minicar_scan/config/TG30.yaml`、取付TFは同ディレクトリの
`lidar_tf.yaml`。現在の設定は`base_link`基準でx=0.332 m、yaw=+78度（反時計回り）。
変更後は`docker compose up -d --build`で反映する。

ポートを開けない場合はドライバのログを確認する。ドライバが終了すると静的TFを含む
launch全体が終了する(race系では MPPI・モータも止まる)。USBを抜き差ししてもコンテナの再作成は不要で、
launchを起動し直せばよい。停止には以下の`down`を使う。

コンテナを止める場合:

```bash
docker compose down
```

## 3. ARM64と依存関係を確認

コンテナ内で実行する。

```bash
uname -m                         # aarch64(PC では x86_64)
dpkg --print-architecture        # arm64(PC では amd64)
ros2 pkg prefix isaac_ros_visual_slam
ros2 pkg prefix slam_toolbox
ros2 pkg prefix nav2_map_server
ros2 pkg prefix teleop_twist_keyboard
ros2 pkg prefix ydlidar_ros2_driver
python3 -c "import numpy, scipy, yaml"

# 何も表示せず終了コード1なら、Gazeboは入っていない。
command -v gz
```

## 4. ホストROS 2との疎通確認

Jetsonホストで`robot_localization`とセンサノードを起動してから、コンテナ内で
次を実行する。環境変数を変えて再起動した場合は、古いROS 2 daemonを停止する。

```bash
ros2 daemon stop
ros2 topic list
ros2 topic echo --once /odometry/filtered
ros2 topic echo --once /tf
ros2 topic echo /tf_static --qos-durability transient_local --once
ros2 run tf2_ros tf2_echo odom base_link
```

`/odometry/filtered`が見えても`tf2_echo odom base_link`が失敗する場合、ホスト側
`robot_localization`の`publish_tf`、`odom_frame`、`base_link_frame`を確認する。
コンテナ側で`odom -> base_link`を追加して回避するとTFが重複するため行わない。

SLAMにはさらに、`/scan`の`header.frame_id`から`base_link`までのTFが必要。

```bash
ros2 topic echo --once /scan | grep frame_id
ros2 topic info /tf -v
ros2 topic info /tf_static -v
```

トピックが見えない場合は、ホストとコンテナの設定を比較する。

```bash
env | grep -E '^(ROS_DOMAIN_ID|RMW_IMPLEMENTATION|ROS_LOCALHOST_ONLY)='
```

ホスト側でも同じコマンドを実行し、値を合わせてからComposeを再作成する。

## 5. SLAMで地図を作る

SLAM Toolboxは`/odometry/filtered`トピックを自己位置として直接使わず、scanの時刻における
`odom -> base_link` TFを参照する。最初にホストのEKFとコンテナのセンサを起動し、
次の入力が揃っていることを確認する。

```bash
docker compose exec jetson ros2 topic hz /scan
docker compose exec jetson ros2 topic echo /scan --once \
  --qos-reliability best_effort
docker compose exec jetson ros2 topic echo /odometry/filtered --once
docker compose exec jetson ros2 run tf2_ros tf2_echo odom base_link
docker compose exec jetson ros2 run tf2_ros tf2_echo base_link laser_frame
```

`/scan`は約10 Hzで、scanとodomの`header.stamp`が同じ実時間系であることを
確認する。`/tf`のpublisherも調べ、`odom -> base_link`を出す
`robot_localization`が1つだけであることを確認する。

```bash
docker compose exec jetson ros2 topic info /tf -v
```

端末1でmappingを起動する。scanフィルタ(`/scan` -> `/scan_filtered`)も同時に起動する。

```bash
cd <リポジトリのルート>
docker compose exec jetson bash -c \
  "ros2 launch minicar_bringup slam_mapping.launch.py"
```

フィルタ条件を変える場合は`scan_params_file:=/absolute/path/file.yaml`を渡す
(`slam_localization.launch.py`も同じ引数を持つ)。

通常は`enable_interactive_mode=false`で動作する。RVizからpose graphを手動修正する
場合に限り、`interactive_mode:=true`を付けて起動する。独自パラメータを試す場合は
絶対パスを`slam_params_file:=...`へ渡せる。

別端末でTFを確認する。

```bash
docker compose exec jetson bash -c \
  "ros2 run tf2_ros tf2_echo map odom"
docker compose exec jetson bash -c \
  "ros2 topic info /tf -v"
```

期待するTFは、SLAM Toolboxによる`map -> odom`と、ホスト側
`robot_localization`による`odom -> base_link`。後者のpublisherが複数ある場合は
SLAMを続行せず、重複しているpublisherを停止する。

非常停止できる状態で手動操作し、0.2～0.3 m/s程度でコースを複数周する。
急旋回、車輪の空転、停止中に車体を持ち上げて移動する操作は避ける。最後は開始地点
付近まで戻り、ループ閉じ込み後にRViz上で次を確認する。

- 同じ壁が二重に描かれていない。
- ループ閉じ込み時に地図や`map -> odom`が誤った位置へ飛んでいない。
- `/scan_filtered`が地図上の壁と重なる。

地図が安定したら、車両を停止したまま同じbasenameで占有地図とpose graphを保存する。
以下では正本名を`track_v1`とする。

```bash
docker compose exec jetson bash -c \
  "ros2 run nav2_map_server map_saver_cli -f /maps/track_v1"
docker compose exec jetson bash -c \
  "ros2 service call /slam_toolbox/serialize_map \
   slam_toolbox/srv/SerializePoseGraph \"{filename: '/maps/track_v1'}\""

ls -lh maps/track_v1.pgm maps/track_v1.yaml \
  maps/track_v1.posegraph maps/track_v1.data
```

成果物はComposeのvolumeを通してホストのリポジトリ内`maps/`へ残る。
`track_v1.pgm`と`track_v1.yaml`は表示・将来のmap server用、
`track_v1.posegraph`と`track_v1.data`はSLAM Toolbox Localization用である。
Localizationの正本は後者2つなので必ず対で保管する。

## 6. 保存した地図で再局在化する

mappingプロセスを停止してからLocalizationを起動する。同時に起動すると双方が
`map -> odom`をpublishするため禁止する。`posegraph_file`には拡張子を付けない。

```bash
cd <リポジトリのルート>
docker compose exec jetson bash -c \
  "ros2 launch minicar_bringup slam_localization.launch.py \
   posegraph_file:=/maps/track_v1"
```

任意位置から開始するときは、同じROS Domainに接続したRVizでFixed Frameを`map`にし、
地図上のおおよその車両位置と前方向を「2D Pose Estimate」で指定する。この操作は
`geometry_msgs/msg/PoseWithCovarianceStamped`を`/initialpose`へpublishする。指定後は
車両を低速で短距離動かし、scan matchingが収束するまで自動制御を開始しない。

```bash
docker compose exec jetson ros2 topic echo /slam_toolbox/pose
docker compose exec jetson ros2 run tf2_ros tf2_echo map odom
docker compose exec jetson ros2 run tf2_ros tf2_echo map base_link
docker compose exec jetson ros2 topic info /tf -v
```

RVizでscanと保存地図が重なり、静止中の`map -> base_link`が発散せず、
`map -> odom`のpublisherがSLAM Toolboxだけであることを確認してから制御系を起動する。
位置が収束しない場合は走行を開始せず、より正確な`/initialpose`を与え直す。

レースラインCSVは、この確認を終えた固定版pose graphの`map`座標で作成する。地図を
作り直した場合、同名で安易に上書きせず版を上げ、レースラインも再整合させる。

## 7. キーボード操作

`teleop_twist_keyboard`は`/cmd_vel`を直接publishする。実機走行系がこのトピックを
受けることと、非常停止手段を確認してから使用する。

```bash
docker compose exec jetson bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## 8. Nav2 MPPI + Race Line

外部のEKFとSLAM Toolboxを起動し、`/odometry/filtered`と
`map -> odom -> base_link`が得られることを確認してから起動する。
既定の`backend:=dryrun`ではPWMを出さず、変換結果だけを確認できる。

```bash
docker compose exec jetson bash -c \
  "ros2 launch minicar_nav2 raceline_mppi.launch.py \
   raceline_file:=/maps/raceline.csv"
```

車輪を浮かせ、PWMと速度・操舵マップを校正した後だけ実機出力を有効にする。

```bash
docker compose exec jetson bash -c \
  "ros2 launch minicar_nav2 raceline_mppi.launch.py \
   raceline_file:=/maps/raceline.csv backend:=fabo_pca9685"
```

データフロー:

```text
Race Line CSV -> raceline_manager --FollowPath--> Nav2 MPPI
                                                    | /cmd_vel_raw
/scan, /imu/data -----------------------------> safety_node
                                                    | /cmd_vel
                                              motor_driver -> PWM

/odometry/filtered ---------------------------> Nav2 MPPI
map -> odom -> base_link ----------------------> Nav2 MPPI / raceline_manager
```

Nav2のローカルCostmapは`odom`座標系の空グリッドで、障害物レイヤと
Costmap系Criticは無効。障害物回避を追加するときは両方を同時に設定する。
旧`minicar_bringup mppi.launch.py`とは`/cmd_vel_raw`が競合するため同時起動しない。

## 9. 旧 FTG + 自作MPPI

> **警告:** 現在の車両・操舵・速度パラメータはシミュレーション由来の初期値で、
> 実機校正済みではない。最初にオフラインテストを実行し、その後は車輪を浮かせるか、
> 即時に非常停止できる状態で低速確認する。無人走行から開始しない。

オフラインテスト:

```bash
docker compose exec jetson bash -c "cd /ws && colcon test --packages-select minicar_mppi --event-handlers console_direct+ && colcon test-result --verbose"
```

実機パラメータを`src/minicar_bringup/config/vehicle_params.yaml`と
`src/minicar_mppi/config/mppi_params.yaml`へ反映後、
FTG + MPPI + safety chainを起動する。

```bash
docker compose exec jetson bash -c \
  "ros2 launch minicar_bringup mppi.launch.py"
```

データフロー:

```text
/scan ──> FTG ──> /ftg/target_point ──> MPPI ──> /cmd_vel_raw
                                                        │
/scan, /imu/data ────────────────────────────────> safety_node ──> /cmd_vel
/odometry/filtered ──────────────────────────────> MPPI
```

MPPI launchは`robot_localization`やTF publisherを起動しない。

## 10. 実機でbagを記録する

PCでscan_filterとSLAM Toolboxのパラメータを変えて再生できるよう、フィルタ前の生データと
オドメトリを記録する。scanフィルタはSLAMのlaunch側で起動するため、SLAMを起動しなければ
`/scan_filtered`は出ない(再生時に条件ごとに作り直す)。

### 1. ホスト側を起動する

初回のみ、「1. ホストのDDS設定を確認」のSHM対策(`FASTRTPS_DEFAULT_PROFILES_FILE`)を
`~/.bashrc`へ入れておく。入っていないとホスト側のトピックが0件のbagになる。

Jetsonホストで、別々の端末から起動する(デバイス名は環境に合わせる)。

```bash
echo $FASTRTPS_DEFAULT_PROFILES_FILE   # 空でないこと
# マイコン(エンコーダ・IMU)
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0
# EKF(odom -> base_link) と base_link -> imu_link
ros2 launch kalmanfilter ekf.launch.py
```

### 2. コンテナでセンサを起動し、入力を確認する

```bash
cd ~/workspace/workspace_2026/minicar_jetson_2026
docker compose up -d
docker compose exec jetson bash -c "ros2 launch minicar_bringup sensors.launch.py"
# 別の端末で
docker compose exec jetson ros2 topic hz /scan
docker compose exec jetson ros2 topic hz /imu
docker compose exec jetson ros2 topic hz /odometry/filtered
docker compose exec jetson ros2 run tf2_ros tf2_echo odom base_link
docker compose exec jetson ros2 run tf2_ros tf2_echo base_link laser_frame
```

`/scan`は約10 Hz。`/imu`と`/odometry/filtered`が0 Hz、または`tf2_echo odom base_link`が
解決しない場合は記録しない。ホスト側で値が出ているのにコンテナで0 Hzなら、SHM対策が
効いていない(SSHセッションの開き直しとホストノードの再起動を確認する)。

### 3. 記録する

車両を開始地点に置いた状態で記録を始め、数秒静止してから走らせる。

```bash
docker compose exec jetson ros2 bag record -a -o /bags/$(date +%Y%m%d_%H%M%S)
```

保存先はコンテナ内の`/bags`(ホストの`bags/`)。`./bags`はコンテナ内の`/ws/bags`になり
ホストに残らない。D455を起動している(`enable_camera:=true`)ときは画像でbagが肥大化するため、
`-x '/camera/.*'`を付けて除外する。

走行は「5. SLAMで地図を作る」と同じ条件にする(0.2～0.3 m/s、複数周、最後は開始地点付近へ
戻る)。停止して数秒待ってから`Ctrl+C`で記録を終える。`Ctrl+C`で止めないと
metadataが書かれず、再生できないbagになる。

### 4. 記録内容を確認する

```bash
docker compose exec jetson ros2 bag info /bags/<bag>
```

`/scan`、`/tf`、`/odometry/filtered`、`/imu`の`Count`が0でないこと。
`/tf_static`には`base_link -> laser_frame`(コンテナ)と`base_link -> imu_link`(ホスト)が入る。
1つでも0なら、手順2の確認からやり直す。

### 5. PCへ転送する

bagはホストの`bags/`に保存され、`.gitignore`で除外されているためGitでは運ばない。
PCから取得する。

```bash
rsync -av jetson@<jetsonのIP>:~/workspace/workspace_2026/minicar_jetson_2026/bags/<bag> \
  ~/Docker/jetson_humble/bags/
```

コンテナ内で作成したファイルはroot所有になる。Jetson側で削除するときは`sudo`が必要。

## 11. PCでbag再生して検証する

センサの無いPC(x86_64でも可)で、Jetsonで記録したbagからscan_filter・SLAM Toolbox・AMCL・Nav2を
パラメータを変えて検証する。`replay`イメージは実機用の`base`ステージにRViz2を足したもので、
実機コンテナと同じパッケージが入っている。`replay`サービスは`/dev/ttyUSB0`を要求せず、センサも起動しない。
実機graphと混ざらないよう、Domain ID `42`(`REPLAY_ROS_DOMAIN_ID`で変更可)かつ
localhost限定で動く。

```bash
cd ~/Docker/jetson_humble
docker compose --profile replay build replay
docker compose --profile replay up -d replay
xhost +local:   # RViz2 の画面をホストへ出す(ログインごとに1回)
```

- `src/`を変えたら`replay`もビルドし直す(`base`の上に作るため)。
- `docker compose exec replay ros2 ...`のように直接実行するとROS環境が読まれない。
  `bash -c "..."`で包む(`BASH_ENV`で`setup.bash`を読む)。

条件ごとのパラメータは`replay_params/`(コンテナ内`/replay_params`)に置く。
既定値からコピーして編集する。

```bash
docker compose exec replay bash -c \
  'cp $(ros2 pkg prefix --share minicar_scan)/config/scan_filter_params.yaml /replay_params/scan_r3.yaml &&
   cp $(ros2 pkg prefix --share minicar_bringup)/config/slam_toolbox_mapping.yaml /replay_params/slam_r3.yaml'
```

端末1で実機と同じ`slam_mapping.launch.py`を`use_sim_time:=true`で起動する(scanフィルタも
同時に起動する)。条件を変えるたびに起動し直す(地図は引き継がない)。

```bash
docker compose exec replay bash -c "ros2 launch minicar_bringup slam_mapping.launch.py use_sim_time:=true \
  scan_params_file:=/replay_params/scan_r3.yaml \
  slam_params_file:=/replay_params/slam_r3.yaml"
```

端末2でbagを再生する。`--clock`と`use_sim_time:=true`は必ず対で使う。
`/scan_filtered`入りの古いbagでも混ざらないよう、トピックを明示する。

```bash
docker compose exec replay bash -c "ros2 bag play /bags/<bag> --clock \
  --topics /scan /tf /tf_static /odom /imu /odometry/filtered"
```

再生が終わったら、条件名を付けて保存する。

```bash
docker compose exec replay bash -c "ros2 run nav2_map_server map_saver_cli -f /maps/<bag>_r3"
docker compose exec replay bash -c "ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph \"{filename: '/maps/<bag>_r3'}\""
```

- scan_filterの`range_max`とslam_toolboxの`max_laser_range`は対で変える。
- scan_filterの起動ログ`first scan: N -> M beams ...`で、FOVと距離ゲートが効いているか確認できる。
- 終了は`docker compose --profile replay down`。

### AMCLをRViz2で見る

端末1でAMCL、端末2でRViz2(再生より先に起動する)、端末3でbagを再生する。
初期姿勢は`maps/track_v1.md`の開始姿勢(10/06の走行の例)。

```bash
docker compose exec replay bash -c "ros2 launch minicar_bringup slam_localization_amcl.launch.py \
  use_sim_time:=true initial_x:=-0.09 initial_y:=0.02 initial_yaw:=-0.0122"
docker compose exec replay bash -c "rviz2 -d /tools/bag_analysis/amcl_compare.rviz --ros-args -p use_sim_time:=true"
docker compose exec replay bash -c "ros2 bag play /bags/20261006_localization_fast --clock \
  --topics /scan /tf /tf_static /odometry/filtered"
```

- パラメータを変えるときは`replay_params/`へamcl.yamlをコピーし、`amcl_params_file:=/replay_params/<名前>.yaml`。
  再生し直すとsim timeが戻るので、AMCLも毎回起動し直す。
- `/tf`に走行時の`map -> odom`が入ったbag(202610101840など)は、再生に`--remap /tf:=/tf_bag`を付け、
  `python3 /tools/slam_sweep/tf_relay.py --raceline /maps/raceline.csv`で`odom -> base_link`だけを`/tf`へ中継する。
- Nav2 MPPIもbagで動かせるが開ループ(`cmd_vel`を出してもbagのロボットは動かない)。
  センサ・モータのドライバはハードが無いので動かない。
- RViz2の設定は`/tools`(読み取り専用)にあるので、変更を保存するときは`/replay_params`へ別名で保存する。
- AMD(Mesa)では地図表示で`indexed_8bit_image ... GLSL link result`のエラーが出るが、地図は表示される。
