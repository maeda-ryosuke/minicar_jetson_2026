# 対話・非対話シェルの両方で ROS とアプリケーションを有効にする。
source /opt/ros/humble/setup.bash
# 外部ドライバ(ydlidar_ros2_driver, realsense-ros)。Dockerfile の /opt/ext_ws。
source /opt/ext_ws/install/local_setup.bash
source /ws/install/local_setup.bash
