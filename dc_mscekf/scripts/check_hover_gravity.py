#!/usr/bin/env python3
"""用 Gazebo 悬停记录核对 MAVROS IMU 比力与 ENU 重力符号。"""

import argparse
import json
import math

import numpy as np
import rosbag
from genpy import Time
from tf.transformations import quaternion_matrix


IMU_TOPIC = "/mavros/imu/data"
MODEL_TOPIC = "/gazebo/model_states"
GRAVITY = 9.80665  # m/s²


def check_window(bag, start, end):
    if not (math.isfinite(start) and math.isfinite(end) and 0 <= start < end):
        raise ValueError("时间窗须满足 0 ≤ start < end 且端点有限")
    if start < bag.get_start_time() or end > bag.get_end_time():
        raise ValueError("时间窗超出 bag 记录范围")

    specific_force = []
    speeds = []
    heights = []
    imu_times = []
    truth_times = []
    for topic, msg, receipt in bag.read_messages(
            topics=[IMU_TOPIC, MODEL_TOPIC], start_time=Time.from_sec(start),
            end_time=Time.from_sec(end)):
        if topic == MODEL_TOPIC:
            if "holydrone" not in msg.name:
                continue
            index = msg.name.index("holydrone")
            velocity = msg.twist[index].linear
            speed = np.linalg.norm([velocity.x, velocity.y, velocity.z])
            height = msg.pose[index].position.z
            if not (np.isfinite(speed) and np.isfinite(height)):
                raise ValueError("Gazebo 机体真值含非有限数")
            speeds.append(speed)
            heights.append(height)
            truth_times.append(receipt.to_sec())
        else:
            if msg.orientation_covariance[0] == -1 or msg.linear_acceleration_covariance[0] == -1:
                raise ValueError("IMU 报告缺少姿态或加速度")
            q = msg.orientation
            quat = np.array([q.x, q.y, q.z, q.w])
            f = msg.linear_acceleration
            force = np.array([f.x, f.y, f.z])
            if not (np.isfinite(quat).all() and np.linalg.norm(quat) > 1e-8
                    and np.isfinite(force).all()):
                raise ValueError("IMU 四元数或比力无效")
            specific_force.append(quaternion_matrix(quat)[:3, :3] @ force)
            imu_times.append(receipt.to_sec())

    if len(specific_force) < 2 or len(speeds) < 2:
        raise ValueError("所选时间窗需要至少两帧 IMU 和两帧 Gazebo 机体真值")
    accel = np.array(specific_force) - [0, 0, GRAVITY]
    return {
        "bag_window_s": [start, end],
        "imu_receipt_span_s": [imu_times[0], imu_times[-1]],
        "gazebo_receipt_span_s": [truth_times[0], truth_times[-1]],
        "imu_samples": len(accel),
        "gazebo_samples": len(speeds),
        "gazebo_height_range_m": [min(heights), max(heights)],
        "gazebo_speed_max_m_s": max(speeds),
        "world_specific_force_z_mean_m_s2": float(np.mean(specific_force, axis=0)[2]),
        "world_accel_mean_m_s2": accel.mean(axis=0).tolist(),
        "world_accel_rms_norm_m_s2": float(np.sqrt(np.mean(np.sum(accel ** 2, axis=1)))),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", help="含 MAVROS IMU 和 Gazebo 模型真值的 ROS1 bag")
    parser.add_argument("start", type=float, help="悬停段起始 bag 时间（秒）")
    parser.add_argument("end", type=float, help="悬停段结束 bag 时间（秒）")
    args = parser.parse_args()
    try:
        with rosbag.Bag(args.bag) as bag:
            result = check_window(bag, args.start, args.end)
    except (OSError, ValueError, rosbag.ROSBagException) as exc:
        parser.exit(1, f"{exc}\n")
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
