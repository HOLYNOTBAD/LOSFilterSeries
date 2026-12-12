# detection_common

通用视觉输入包，为 LOS 滤波节点提供图像、检测框和相机参数。

| 包 | 作用 |
| --- | --- |
| `camera_driver` | 通过并行 MJPEG V4L2 节点发布图像和相机信息 |
| `yolo` | TensorRT/CUDA YOLO 推理库 |
| `yolo_rknn` | RK3588 NPU YOLO 推理库，接口与 `yolo` 对应 |
| `target_detection_yolo` | 将图像转换为检测框，并发布调试图像、ROI 和检测状态 |
| `swarm_msgs` | 检测框、预测框序列和评估位置消息 |

典型数据流：

```text
camera_driver → /camera/image_raw → target_detection_yolo → /tracker/bbox_raw → LOS filter
```

## 启动

在工作空间根目录构建后：

```bash
source devel/setup.bash
roslaunch camera_driver parallel_mjpeg_camera.launch
roslaunch target_detection_yolo target_detection_yolo_real.launch
```

TensorRT 后端需要 CUDA、TensorRT、OpenCV 和实际的 engine 文件；仓库中的旧 engine 为 Git LFS 指针，不能直接推理。
RK3588 后端需要 RKNN Runtime、OpenCV 和 `.rknn`，构建与转换见 [yolo_rknn](yolo_rknn/README.md)。
相机标定文件位于
`camera_driver/config/camera/`，检测参数位于 `target_detection_yolo/config/`。

这些包只负责图像采集、视觉检测和消息发布，不包含飞行控制接口。
