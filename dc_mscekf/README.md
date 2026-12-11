# dc_mscekf：MSC Stage C 延迟补偿球体切边 EKF

从 [LosDreamer](https://github.com/HOLYNOTBAD/LosDreamer/tree/07fd8ece8a8b6c339a30b86cea88a4279d624fbe/src/dc_mscekf_offline_v1) 的 `src/dc_mscekf_offline_v1`（提交 `07fd8ec`）整理而来，默认配置为 **MSC C（4c）**：MSC 径向/切向耦合 + 本机加速度 + 物理半径后验。与同仓库的 [dc_s2ekf](../dc_s2ekf) 并列，是其后继算法。

输入检测框与带时间戳的 MAVROS IMU → 回到图像采样时刻 → 世界系 MSC 传播 → 四条球体切边更新 → 传播到当前时刻 → 输出方位、框、ROI 和状态诊断。

## 目录

| 路径 | 内容 |
| --- | --- |
| `src/filter/` | 滤波核心库 `dc_mscekf_core`：针孔相机、球体四边观测模型、MSC EKF |
| `src/node/` | ROS 节点 `bbox_msc_delay_ekf_node`（节点库 `dc_mscekf_node_lib`） |
| `config/msc_stage_c.yaml` | 默认配置（MSC C） |
| `config/msc_stage_a.yaml`、`msc_stage_b.yaml` | 消融对照：4a 关闭耦合/本机加速度/尺寸估计；4b 仅开启耦合 |
| `launch/bbox_msc_delay_ekf.launch` | 启动入口 |
| `scripts/` | `check_hover_gravity.py`（核对 IMU 比力与 ENU 重力符号）、`calibrate_edge_noise.py`（统计检测边噪声） |
| `test/` | 21 项 gtest；`test/legacy/` 内置旧 S2 滤波器，仅用于与 v1 的传播一致性测试 |
| `doc/` | Stage C 效果测试记录（2026-12-06） |

## 状态与更新

名义状态为 ENU 中的单位方位 `b`、切向速度 `u`、`eta = ṙ/r`、`lambda = log(R/r)`、`delta = log R`；误差状态为 `[theta1,theta2,u1,u2,eta,lambda,delta]`，`r = exp(delta-lambda)`。姿态只出现在世界系与相机系的转换中。

- 传播（[msc_filter.cpp](src/filter/msc_filter.cpp)）：子步不超过 5 ms，`Du/dt = -2 eta u - a_perp/r`、`eta_dot = |u|²-eta²-a_r/r`、`lambda_dot = -eta`。方位用球面指数映射，速度与切平面基用最短弧平行输运；协方差用含球面曲率项的连续误差 F、Euler 转移与连续白加速度 Q。
- 观测（[sphere_edge_model.cpp](src/filter/sphere_edge_model.cpp)）：针孔球体四边闭式模型与截断分类。未截断边为等式观测；截断边仅在预测违反不等式时参与更新；同轴两边噪声相关，Joseph 形式更新。TRACKING 软降权，COAST 对等式边硬门限，连续一致候选可重捕获。
- 生命周期：初始化后不按时间重置；`sqrt(lambda_max(P_theta)) > lost_bearing_std_rad` 判 LOST，重初始化保留 `delta` 均值和方差；`~reset_trial` 清空滤波器及姿态、加速度历史。

| 配置 | MSC 耦合 | 本机加速度 | 估计物理尺寸 |
| --- | --- | --- | --- |
| `msc_stage_a.yaml` | 关闭 | 关闭 | 关闭 |
| `msc_stage_b.yaml` | 开启 | 关闭 | 关闭 |
| `msc_stage_c.yaml`（默认） | 开启 | 开启 | 开启 |

## 接口

| 接口 | 含义 |
| --- | --- |
| `/tracker/bbox_raw`（输入） | 使用首个检测框；允许越界，裁到图像后分类 |
| `/mavros/imu/data`（输入） | `a_W=R_WB f_B+(0,0,-9.80665)`，默认 20 Hz 一阶低通 |
| `/camera/*` 参数 | `img_width/img_height/fx/fy/cx/cy/R_cam_body`，可选 `time_offset`；只支持针孔模型 |
| `/offline/dc_s2ekf/bbox` | 未钳位的投影框；不可投影/LOST/IMU 过期时为空 |
| `/offline/dc_s2ekf/internal_bearing` | 当前时刻相机光学系单位方位，含画外方向；无效时为 NaN |
| `/offline/dc_s2ekf/bbox_roi_prediction*` | ROI 预测（单帧与序列），按预测协方差扩展 |
| `/offline/dc_s2ekf/msc_state` | JSON 状态、有效性、eta/lambda/delta/r、P 对角、NIS 等 |
| `/offline/dc_s2ekf/timing` | 时序诊断 |
| `~reset_trial`（服务） | 清空本 trial 状态与传感器历史 |

话题沿用 `/offline/dc_s2ekf/*` 以兼容 LosDreamer 的数据导出；输出框话题可用 launch 参数 `output_topic` 改名。

## 构建与运行

依赖：ROS Noetic、Eigen3、Boost，以及提供 `BoundingBox/BoundingBoxes/BoundingBoxSequence/TimedBoundingBox` 的 `swarm_msgs`（与 dc_s2ekf 相同）；launch 默认通过 `camera_driver` 加载相机参数。

```bash
source /opt/ros/noetic/setup.bash
catkin_make --pkg dc_mscekf
catkin_make run_tests_dc_mscekf && catkin_test_results build/test_results/dc_mscekf
source devel/setup.bash

# 在线
roslaunch dc_mscekf bbox_msc_delay_ekf.launch
# 离线：rosbag play 使用 clock 选项回放，同时
roslaunch dc_mscekf bbox_msc_delay_ekf.launch use_sim_time:=true
```

常用 launch 参数：`config_file`（换 stage a/b 做消融）、`camera_param_file`、`load_camera_params:=false`（相机参数已由别处加载时）、`input_topic`、`output_topic`、`imu_topic`、`output_rate_hz`。

## 效果与局限

2026-12-06 在三条 Gazebo 记录上的完全可见段（方位误差，°）：

| 记录 | v1 robust RMSE / P95 | MSC C RMSE / P95 |
| --- | ---: | ---: |
| 12-01-08-36-48 | 0.5373 / 1.1088 | **0.2964 / 0.6502** |
| 12-01-07-13-08 | 0.7420 / 1.1166 | **0.4245 / 0.9539** |
| 11-30-07-25-55 | 0.5832 / 1.2607 | 0.7010 / 1.3279 |

两条 12 月 1 日记录上 RMSE 约降至 v1 的 55–57%；11 月 30 日记录 RMSE 比 v1 高 20.2%，未通过全部数据的回归门限。部分可见、1 s 长断检（有效率 48%）和尺度估计仍有局限。完整对照见 [doc/STAGE_C_EVALUATION_20261206.md](doc/STAGE_C_EVALUATION_20261206.md)。

## 与 LosDreamer 原包的差异

- 包名 `dc_mscekf_offline_v1` → `dc_mscekf`，命名空间与头文件目录同步改名；可执行文件改为 `bbox_msc_delay_ekf_node`，节点名 `dc_mscekf`。滤波算法与参数未改动。
- 默认配置由 stage a 改为 stage c；launch 新增 `use_sim_time`（默认 false）与 `load_camera_params` 参数。
- 去掉直接调用回调的回放程序（`offline_replay`、`*_replay`）及依赖 LosDreamer 工作区的脚本与历史 `validation/` 数据；NN 参数提供器保留在 LosDreamer 的 `dc_mscekf_offline_nn_v1`。
- 测试原本依赖 `dc_s2ekf_offline_v1` 包，现将其 S2 滤波器复制到 `test/legacy/`，包可独立构建。
