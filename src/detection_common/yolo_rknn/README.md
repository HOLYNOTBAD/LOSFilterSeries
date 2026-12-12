# yolo_rknn

RK3588 上的 YOLOv5 检测库。输入为 `CV_8UC3` BGR 图像，输出为相对于输入图像的
`rect / confidence / class_id`。支持全图、ROI、图块及非连续 OpenCV 视图；空图返回空结果。
构造函数、`detect()`、`platformName()` 与 `yolo` 对应，命名空间为 `yolo_rknn`。
同一实例串行执行推理，析构时释放上下文，异常路径释放已获取的输出。

图像 → 居中等比例缩放并填充 114 → RGB → RKNN 内置 /255 归一化 →
YOLOv5 解码输出 → 置信度筛选与分类别 NMS → 坐标还原、取整、裁剪。

置信度为 objectness × 最大类别概率；保留原后端 objectness ≥ 0.1 的预筛选规则。
构造函数默认置信度阈值和 NMS IoU 阈值均为 0.3。
NMS 在网络坐标中执行，之后映射回传入图像；ROI 的原图偏移由上层策略处理。

`target_detection_yolo` 继续负责图像订阅、TRACK_LR / TRACK_HR / REACQUIRE_HR、
预测 ROI、调试图像、状态及检测框发布；切换后端不改这些逻辑、消息或话题名称。
两种后端的预处理插值、数值精度和候选排序存在差异，不承诺检测结果逐位一致。
原 CUDA 插件最多原子写入 1000 个候选；本实现处理全部有效候选再 NMS，因此极密集场景也可能不同。

## 模型约定

使用本包导出的静态模型：单输入 `[1,3,480,640]`，RGB /255；单输出
`[1,18900,6]`，每行为 `cx,cy,w,h,objectness,class_probability`，不包含 NMS。
库可读取其他静态输入尺寸和类别数，但不接受原始三检测头、YOLOv8 或带 NMS 的输出。
解码保留在模型图内，CPU 只做筛选/NMS；后续性能优化需以板端测量为依据。

`models/best_640x480.onnx` 来自用户提供的 YOLOv5n `best.pt`；
`best_640x480.json` 记录权重哈希、导出版本、类别及 ONNX 对照误差。
RKNN 转换结果及验证数据记录在同名 `.rknn.json` 中。

## 构建与运行

在 RK3588 Linux / ROS Noetic 工作空间根目录执行；先安装 OpenCV 4，以及与板端 NPU
驱动兼容的 RKNN Runtime。这里使用 Toolkit2 2.3.2 转换，建议先配套使用同版本 Runtime。
`RKNN_ROOT` 指向包含 `include/rknn_api.h` 和 `lib/librknnrt.so` 的 SDK 目录。
Runtime 与驱动由板卡系统提供，本包不附带或替换驱动。

```bash
source /opt/ros/noetic/setup.bash
catkin_make -DYOLO_BACKEND=RKNN -DRKNN_ROOT=/path/to/rknn-runtime
source devel/setup.bash
rosrun yolo_rknn yolo_rknn_image \
  src/detection_common/yolo_rknn/models/best_640x480.rknn /path/to/image.jpg
roslaunch target_detection_yolo target_detection_yolo_rknn.launch
```

SDK 库目录需要在动态链接器搜索路径中，例如配置 `LD_LIBRARY_PATH`。
`yolo_rknn_image` 输出 `class_id confidence x y width height`，用于板端单图检查。
自定义模型可通过 launch 参数 `model_file:=/path/to/model.rknn` 指定。

统一启动时，修改 `_scripts/filter_start.sh` 参数区：

```bash
ENGINE_FILE="$WORKSPACE_DIR/src/detection_common/yolo_rknn/models/best_640x480.rknn"
DETECTION_LAUNCH="target_detection_yolo_rknn.launch"
```

然后运行 `bash _scripts/filter_start.sh`，停止用 `bash _scripts/kill.sh`。
相机、标定与 IMU / 姿态输入要求沿用现有配置。
同一源码可用 `-DYOLO_BACKEND=TENSORRT` 切回 NVIDIA；切换平台建议使用独立工作空间，
避免复用另一平台的 build/devel 或遗留安装文件。两个后端包都会被 catkin 发现，未选中的包只导出空包元数据。

## 重建模型

仅加载可信 `.pt`。导出使用 Python 3.10 与 YOLOv5 v7.0，不修改原始权重：

```bash
git clone --branch v7.0 --depth 1 https://github.com/ultralytics/yolov5.git /tmp/yolov5
python3.10 -m venv /tmp/yolo-export
source /tmp/yolo-export/bin/activate
pip install -r src/detection_common/yolo_rknn/tools/requirements-export.txt
python src/detection_common/yolo_rknn/tools/export_model.py /path/to/best.pt \
  src/detection_common/yolo_rknn/models/best_640x480.onnx --yolov5-root /tmp/yolov5
```

Linux x86_64 上另建 Python 3.11 转换环境，避免与 ROS Python 依赖混用：

```bash
python3.11 -m venv /tmp/rknn-convert
source /tmp/rknn-convert/bin/activate
pip install torch==2.4.0 --index-url https://download.pytorch.org/whl/cpu
pip install -r src/detection_common/yolo_rknn/tools/requirements-convert.txt
python src/detection_common/yolo_rknn/tools/convert_rknn.py \
  src/detection_common/yolo_rknn/models/best_640x480.onnx \
  src/detection_common/yolo_rknn/models/best_640x480.rknn
```

默认 FP16，不需要训练数据；INT8 可传 `--dataset calibration.txt`，但需另外验证实际场景精度。
转换器检查 ONNX 哈希，并用零值、灰色及固定随机输入比较 RKNN PC 模拟器与 ONNX 输出。
模拟器检查不能替代真实图像评估、板端兼容性与帧率测试。

## 验证

```bash
catkin_make run_tests_yolo_rknn
catkin_test_results build/test_results/yolo_rknn
```

预处理/后处理测试覆盖非连续 ROI、颜色顺序、NMS、阈值、坐标还原、裁剪与无效数值。
Runtime 测试使用 `test/runtime_mock.cpp` 检查接口和资源生命周期，不执行神经网络。
该替身不得作为板端 Runtime 使用。实际验证范围见 [VALIDATION.md](VALIDATION.md)。

参考：[RKNN-Toolkit2](https://github.com/airockchip/rknn-toolkit2/tree/v2.3.2)、
[YOLOv5 v7.0](https://github.com/ultralytics/yolov5/tree/v7.0)。
