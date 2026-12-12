# dc_s2ekf：S² 视线方向滤波

在单位球面 S² 上估计视线方向，结合对数尺寸滤波，对视觉检测框进行滤波、延迟补偿和 ROI 预测。

检测框与姿态 / IMU 数据 → 图像时刻的观测处理 → 方位与尺寸滤波 → 当前时刻的检测框及 ROI 预测。

## 代码结构

| 路径 | 职责 |
| --- | --- |
| [src/filter/s2_filter.cpp](src/filter/s2_filter.cpp) | 球面方位滤波 |
| [src/filter/log_size_filter.cpp](src/filter/log_size_filter.cpp) | 对数尺寸滤波 |
| [src/filter/camera_model.cpp](src/filter/camera_model.cpp) | 像素、方位与检测框之间的转换 |
| [src/node/bbox_filter_node.cpp](src/node/bbox_filter_node.cpp) | ROS 输入、时间处理及结果发布 |
| [config/bbox_filter.yaml](config/bbox_filter.yaml) | 节点与滤波参数 |
| [launch/bbox_s2_delay_ekf.launch](launch/bbox_s2_delay_ekf.launch) | 滤波节点入口 |
| [launch/live_filter_eval.launch](launch/live_filter_eval.launch) | 实时评估入口 |

## 输入与输出

节点接收检测框、姿态和 IMU 数据，并读取 `/camera` 下的相机参数。默认检测框输入为 `/tracker/bbox_raw`，滤波框输出为 `/tracker/bbox`；另提供 ROI 预测及预测序列。

相机参数需要在启动前加载，滤波节点的 launch 文件本身不加载相机配置。输入输出话题及滤波设置见 launch 与 YAML 文件。
