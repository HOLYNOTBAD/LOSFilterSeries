# LOSFilterSeries

面向视觉观测的视线方向（Line of Sight，LOS）滤波算法集合，提供方位估计、检测延迟补偿、检测框滤波和感兴趣区域（ROI）预测的 ROS 1 实现。

检测框与带时间戳的姿态 / IMU 数据 → 时间对齐与滤波 → 当前时刻的方位、检测框和 ROI 预测。

## 滤波算法

| 功能包 | 方法与功能 | 说明 |
| --- | --- | --- |
| [dc_s2ekf](src/dc_s2ekf/) | 单位球面 S² 上的方位滤波，配合对数尺寸滤波、延迟补偿和 ROI 预测 | [包说明](src/dc_s2ekf/README.md) |
| [dc_mscekf](src/dc_mscekf/) | 修正球坐标（MSC）滤波，结合球体切边观测、观测平台加速度和物理尺寸估计 | [包说明](src/dc_mscekf/README.md) |

## 仓库结构

现有功能包位于工作空间的 `src/` 目录：

```text
LOSFilterSeries/
├── README.md
├── _scripts/                     # filter_start.sh / kill.sh
└── src/
    ├── dc_s2ekf/
    ├── dc_mscekf/
    └── detection_common/
        ├── camera_driver/
        ├── target_detection_yolo/
        ├── yolo/
        ├── yolo_rknn/
        └── swarm_msgs/
```

`detection_common` 负责相机图像、YOLO 检测和检测框消息；滤波包消费其输出。

NVIDIA 平台使用 `yolo`；RK3588 使用 [yolo_rknn](src/detection_common/yolo_rknn/README.md)。
通过构建参数 `-DYOLO_BACKEND=TENSORRT`（默认）或 `-DYOLO_BACKEND=RKNN` 选择后端，
检测节点、话题和滤波接口保持一致。未选择的后端不查找 CUDA/TensorRT 或 RKNN SDK。

各功能包内部按以下目录组织：

- `src/filter/`、`include/`：滤波与几何模型。
- `src/node/`：输入数据处理和结果发布。
- `config/`、`launch/`：参数配置与节点入口。
- `scripts/`：数据检查与评估工具。
- `src/dc_mscekf/test/`：几何模型、状态传播与传感器历史的测试。
- `src/detection_common/README.md`：相机、检测器和消息包的运行说明。

## 使用范围

本仓库聚焦视觉状态估计与预测。算法行为由相机模型、时间戳、观测质量和所选配置共同决定；具体接口与使用方式见各功能包说明。

MSC 提供 A、B、C 三组配置用于比较不同模型项，默认使用 C。已有评估显示不同数据上的表现存在差异，详见 [效果与局限](src/dc_mscekf/README.md#效果与局限)。
