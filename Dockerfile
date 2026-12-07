# ベースは Isaac ROS 3.2 の ROS 2 Humble イメージ(CUDA・VPI・NITROS 入り)。cuVSLAM に必要。
# BuildKit が自動で入れる TARGETARCH で、PC(amd64)と Jetson(arm64)のイメージを選ぶので、
# どちらのマシンでも同じ Dockerfile / compose のまま build できる。
# タグは isaac_ros_common release-3.2 の build_image_layers.sh が組み立てる名前
# (<platform>-ros2_humble_<Dockerfile の md5>)。NGC 上にあることを確認済み。
ARG ISAAC_ROS_TAG_AMD64=x86_64-ros2_humble_f247dd1051869171c3fc53bb35f6b907
ARG ISAAC_ROS_TAG_ARM64=aarch64-ros2_humble_4c0c55dddd2bbcc3e8d5f9753bee634c
ARG TARGETARCH
# アプリ部分(src のビルド)を載せる土台。jetson は deps、replay は deps-replay(compose が指定)。
ARG APP_BASE=deps

# レイヤーの順番: 変更が少なく重いもの(ベース・apt・SDK・外部ドライバのビルド)を先に、
# src を最後に置く。src を直して build し直しても、最後の自作パッケージのビルドだけで済む。
#   deps        : apt / YDLidar SDK / librealsense / cuVSLAM / 外部ドライバ(/opt/ext_ws)
#   deps-replay : deps + replay 用の RViz プラグインとフォント
#   base        : APP_BASE + 自作パッケージ(/ws)。jetson サービスが使う
#   replay      : base と同じ(APP_BASE=deps-replay で build する)
FROM nvcr.io/nvidia/isaac/ros:${ISAAC_ROS_TAG_AMD64} AS isaac-amd64
FROM nvcr.io/nvidia/isaac/ros:${ISAAC_ROS_TAG_ARM64} AS isaac-arm64
FROM isaac-${TARGETARCH} AS deps

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# Isaac のベースに入っている yarn の apt リポジトリは署名鍵が古く、apt-get update が
# エラー(NO_PUBKEY 62D54FD4003F6525)で止まる。yarn は使わないので外す。
RUN rm -f /etc/apt/sources.list.d/yarn.list

# Gazebo / robot_localization はコンテナへ入れず、
# ホスト上のセンサ・オドメトリ推定ノードと ROS 2 DDS で通信する。
# Isaac のイメージに入っているパッケージも、使うものはここに明示しておく。
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        python3-numpy \
        python3-scipy \
        python3-yaml \
        python3-colcon-common-extensions \
        python3-pytest \
        ros-humble-ament-index-python \
        ros-humble-geometry-msgs \
        ros-humble-launch-ros \
        ros-humble-nav-msgs \
        ros-humble-nav2-controller \
        ros-humble-nav2-lifecycle-manager \
        ros-humble-nav2-map-server \
        ros-humble-nav2-mppi-controller \
        ros-humble-nav2-msgs \
        ros-humble-rclpy \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-rmw-fastrtps-cpp \
        ros-humble-sensor-msgs \
        ros-humble-slam-toolbox \
        ros-humble-teleop-twist-keyboard \
        ros-humble-tf2-ros \
        ros-humble-tf2-tools \
        ros-humble-visualization-msgs && \
    rm -rf /var/lib/apt/lists/*

# SDK と humble ドライバをコミット固定で取得する。
# ベースに含まれるビルドツールを明示。既存ROS依存のキャッシュと分離する。
RUN apt-get update && \
    apt-get install -y --no-install-recommends git cmake build-essential && \
    rm -rf /var/lib/apt/lists/*
ARG YDLIDAR_SDK_COMMIT=01cdda4f2b36dff2a706d0535c64228d863c7411
ARG YDLIDAR_DRIVER_COMMIT=4ef70d3f32a85704ade0be54b214f3763b1ab3e8
RUN git init /opt/YDLidar-SDK && \
    git -C /opt/YDLidar-SDK remote add origin https://github.com/YDLIDAR/YDLidar-SDK.git && \
    git -C /opt/YDLidar-SDK fetch --depth 1 origin ${YDLIDAR_SDK_COMMIT} && \
    git -C /opt/YDLidar-SDK checkout --detach FETCH_HEAD && \
    cmake -S /opt/YDLidar-SDK -B /opt/YDLidar-SDK/build && \
    cmake --build /opt/YDLidar-SDK/build -j2 && \
    cmake --install /opt/YDLidar-SDK/build && ldconfig

# minicar_motor の backend:=fabo_pca9685 用。FaBo の notebooks/98_setting.ipynb と
# 同じライブラリ。既存の ROS パッケージのレイヤーをキャッシュのまま残すため別の RUN にする。
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        i2c-tools \
        python3-pip \
        python3-smbus && \
    rm -rf /var/lib/apt/lists/* && \
    pip3 install --no-cache-dir \
        git+https://github.com/FaBoPlatform/FaBoPWM-PCA9685-Python@jupyterlab

# D455 ドライバ。別コンテナの Isaac ROS 3.2 cuVSLAM が要求する組み合わせ
# (librealsense 2.55.1 + realsense-ros 4.51.1-isaac、FW 5.13.0.50)に固定する。
# Isaac ROS の Dockerfile.realsense と同じく RSUSB backend でビルドし、
# カーネルパッチや udev なしで /dev/bus/usb 経由で D455 を扱う。
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        libeigen3-dev \
        libssl-dev \
        libudev-dev \
        libusb-1.0-0-dev \
        pkg-config \
        ros-humble-cv-bridge \
        ros-humble-diagnostic-updater \
        ros-humble-image-transport \
        ros-humble-rosbag2-storage-mcap && \
    rm -rf /var/lib/apt/lists/*
ARG LIBREALSENSE_VERSION=v2.55.1
ARG REALSENSE_ROS_COMMIT=c04f43308c00a6f495f14a47cc84cc293047cdff
ARG REALSENSE_BUILD_JOBS=4
RUN git clone --depth 1 --branch ${LIBREALSENSE_VERSION} \
        https://github.com/IntelRealSense/librealsense.git /opt/librealsense && \
    cmake -S /opt/librealsense -B /opt/librealsense/build \
        -DCMAKE_BUILD_TYPE=Release \
        -DFORCE_RSUSB_BACKEND=ON \
        -DBUILD_WITH_CUDA=OFF \
        -DBUILD_EXAMPLES=ON \
        -DBUILD_GRAPHICAL_EXAMPLES=OFF \
        -DBUILD_GLSL_EXTENSIONS=OFF \
        -DBUILD_PYTHON_BINDINGS=OFF \
        -DBUILD_UNIT_TESTS=OFF \
        -DCHECK_FOR_UPDATES=OFF && \
    cmake --build /opt/librealsense/build -j${REALSENSE_BUILD_JOBS} && \
    cmake --install /opt/librealsense/build && ldconfig && \
    rm -rf /opt/librealsense/build

# slam_localization_amcl.launch.py 用。保存済み地図(pgm)に対する粒子フィルタの自己位置推定。
# 上の apt レイヤーと librealsense のビルドをキャッシュのまま残すため別の RUN にする。
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-humble-nav2-amcl && \
    rm -rf /var/lib/apt/lists/*

# cuVSLAM(minicar_vslam の vslam.launch.py 用)。Isaac の apt リポジトリはベースで設定済み。
# 上のレイヤーをキャッシュのまま残すため別の RUN にする。
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-humble-isaac-ros-visual-slam && \
    rm -rf /var/lib/apt/lists/*

# 外部ドライバ(C++)は src と別のワークスペース /opt/ext_ws でビルドする。
# src を変えても、ここはキャッシュのまま再ビルドされない。
WORKDIR /opt/ext_ws
RUN git init src/ydlidar_ros2_driver && \
    git -C src/ydlidar_ros2_driver remote add origin https://github.com/YDLIDAR/ydlidar_ros2_driver.git && \
    git -C src/ydlidar_ros2_driver fetch --depth 1 origin ${YDLIDAR_DRIVER_COMMIT} && \
    git -C src/ydlidar_ros2_driver checkout --detach FETCH_HEAD
# realsense2_description は xacro 依存で、ドライバ起動には不要なので除外する。
RUN git init src/realsense-ros && \
    git -C src/realsense-ros remote add origin https://github.com/NVIDIA-ISAAC-ROS/realsense-ros.git && \
    git -C src/realsense-ros fetch --depth 1 origin ${REALSENSE_ROS_COMMIT} && \
    git -C src/realsense-ros checkout --detach FETCH_HEAD && \
    rm -rf src/realsense-ros/realsense2_description
RUN source /opt/ros/humble/setup.bash && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    rm -rf build log

# PC のリプレイ用(compose の replay サービス)。bag を再生して rviz2 で見る。
# fonts-noto-cjk は rviz2 の表示名などの日本語を表示するため。
# src より前に置き、src を変えても再インストールしない。
FROM deps AS deps-replay
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        ros-humble-rviz2 \
        ros-humble-nav2-rviz-plugins \
        fonts-noto-cjk && \
    rm -rf /var/lib/apt/lists/*

# ここから下がアプリ部分。変更の少ない設定ファイルを先に、src を最後に置く。
FROM ${APP_BASE} AS base
# docker compose exec の対話シェルでも ROS 2 コマンドをそのまま使えるようにする。
# 非対話 bash は compose の BASH_ENV で同じ setup.bash を読む。
COPY docker/ros_setup.bash /etc/minicar/ros_setup.bash
COPY docker/entrypoint.bash /etc/minicar/entrypoint.bash
# ホスト→コンテナのSHM切り分け用(README「ホストのDDS設定を確認」)。
COPY docker/fastdds_udp_only.xml /etc/minicar/fastdds_udp_only.xml
RUN echo 'source /etc/minicar/ros_setup.bash' >> /root/.bashrc

WORKDIR /ws
COPY src /ws/src
RUN source /opt/ros/humble/setup.bash && \
    source /opt/ext_ws/install/local_setup.bash && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
# BASH_ENV は /ws/install ができてから有効にする(ビルド中の RUN で読まれないように)。
ENV BASH_ENV=/etc/minicar/ros_setup.bash
ENV DEBIAN_FRONTEND=
ENTRYPOINT ["/bin/bash", "/etc/minicar/entrypoint.bash"]
CMD ["bash"]

# replay サービス用の名前。中身は base と同じで、compose が APP_BASE=deps-replay を渡す。
FROM base AS replay
