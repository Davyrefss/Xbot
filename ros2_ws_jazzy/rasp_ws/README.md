# 编译驱动包

colcon build --symlink-install --packages-select ydlidar_ros2_driver \
  --cmake-clean-cache \
  --cmake-args "-Dydlidar_sdk_DIR=/home/davyrefss/ydlidar_sdk_install/lib/cmake/ydlidar_sdk/ydlidar_sdkConfig.cmake"

