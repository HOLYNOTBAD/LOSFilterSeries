#!/usr/bin/env bash
# 启动相机、检测与 S2 滤波；需先编译工作空间，并由外部提供 IMU 数据。
# 修改参数区后直接运行；后台任务通过同目录 kill.sh 停止。
set -e
set +m

####################### 参数区 #######################
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd -- "$SCRIPT_DIR/.." && pwd)"
PID_FILE="$SCRIPT_DIR/.filter.pids"
ROS_SETUP="/opt/ros/noetic/setup.bash"
CAMERA_PARAM_FILE="$WORKSPACE_DIR/src/detection_common/camera_driver/config/camera/camera_params_usb_imx577_30degree.yaml"
ENGINE_FILE="$WORKSPACE_DIR/src/detection_common/yolo/weights/balloon_640x480_orinnx.engine"
# RK3588：改为 target_detection_yolo_rknn.launch，并将 ENGINE_FILE 指向 .rknn。
DETECTION_LAUNCH="target_detection_yolo_real.launch"
FILTER_CONFIG="$WORKSPACE_DIR/src/dc_s2ekf/config/bbox_filter.yaml"
IMU_TOPIC="/mavros/imu/data"
POSE_TOPIC="/mavros/local_position/pose"

####################### 环境变量区 #######################
source "$ROS_SETUP"
source "$WORKSPACE_DIR/devel/setup.bash"

####################### 通用函数区 #######################
start() {
  setsid "$@" < /dev/null &
  printf '%s\n' "$!" >> "$PID_FILE"
}

####################### 启动区 #######################
start roscore
# 同步加载相机参数，完成后再启动读取这些参数的节点。
roslaunch --wait camera_driver load_camera_param.launch \
  camera_param_file:="$CAMERA_PARAM_FILE"
start roslaunch --wait camera_driver parallel_mjpeg_camera.launch
start roslaunch --wait target_detection_yolo "$DETECTION_LAUNCH" \
  engine_file:="$ENGINE_FILE" output_bbox_topic:=/tracker/bbox_raw
start roslaunch --wait dc_s2ekf bbox_s2_delay_ekf.launch \
  config_file:="$FILTER_CONFIG" input_topic:=/tracker/bbox_raw \
  output_topic:=/tracker/bbox imu_topic:="$IMU_TOPIC" pose_topic:="$POSE_TOPIC"
