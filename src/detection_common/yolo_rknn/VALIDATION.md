# 验证记录（2026-12-12）

## 模型

- 原始 `best.pt` 的 SHA256 见 [模型元数据](models/best_640x480.json)。
- 与原 `yolo/weights/weights/best_640x480.wts` 对照：349 个同名张量形状和数值完全一致；
  `.wts` 另有 `model.24.anchor_grid`、`model.24.strides` 两个导出附加条目。
- 使用 YOLOv5 v7.0、PyTorch 2.2.2 导出 640×480 静态 ONNX；单类别，保留模型标签 `ballon`。
- ONNX checker 通过；固定随机输入与 PyTorch 比较，最大绝对误差 0.00061035，
  容差 `rtol=1e-3, atol=2e-3`。
- Linux x86_64、Python 3.11、RKNN-Toolkit2 2.3.2 生成 RK3588 FP16 模型，约 4.7 MiB；
  未重新训练，未做 INT8 量化。

RKNN PC 模拟器与 ONNX Runtime 1.19.2 对照（全部 18,900 个候选，NMS 前）：

| 输入 | 框分量最大绝对误差 / 网络像素 | 概率最大绝对误差 |
| --- | ---: | ---: |
| 全零 | 1.61099 | 0.00007045 |
| 灰色 114 | 2.75696 | 0.00012469 |
| 固定随机图像 | 0.72778 | 0.00007236 |

坐标/尺寸容差为 `rtol=0.01, atol=2.0`，概率容差为 `rtol=0.01, atol=0.02`，均通过。
这是转换数值检查，不是实际检测精度或召回率评估。具体哈希及误差保存在
[RKNN 元数据](models/best_640x480.rknn.json)，下载回本地后已复核 SHA256。

## C++ 与 ROS

- Ubuntu 20.04 x86_64、ROS Noetic、OpenCV 4.2、GCC 9.4。
- `yolo_detector.cpp`、`postprocess.cpp`、单图工具通过 `-Wall -Wextra -Werror` 编译语法检查。
- 工作空间全部 7 个包在 `YOLO_BACKEND=RKNN` 分支构建通过；未查找 CUDA。
  该主机没有 RK3588 NPU，链接的是测试专用接口替身，**不是板端 SDK 构建/推理通过**。
- 8 个独立 gtest 用例通过 catkin 入口执行，覆盖分类别 NMS、置信度、坐标恢复/裁剪、
  无效数值、非连续 ROI、RGB、空图、重复推理、无效参数和异常路径资源释放。
  catkin 汇总器重复统计 testsuites/testsuite 节点显示 16，实际独立用例为 8。
- RKNN API 兼容检查使用官方 v2.3.2 头文件；测试接口替身只用于主机验证，不随运行库部署。
- 独立 build/devel 目录下，`YOLO_BACKEND=TENSORRT`、`YOLO_PLATFORM=RTX5080`
  使用主机实际 CUDA/TensorRT 完成全部 7 个包构建，确认原后端编译链路仍然可用；未执行 TensorRT 图像推理。
- RKNN launch 的参数展开通过，保留 `/camera/image_raw`、`/tracker/bbox_raw`、状态/ROI/调试图像话题。
- Shell 语法、Python 语法、package.xml / launch XML、Git 差异格式检查通过。

## 尚未验证

- RK3588 ARM64 上的真实 Runtime 链接、驱动兼容性、模型加载与 NPU 推理。
- 实际相机图像上的精度、端到端延迟、帧率和长期稳定性。
- TensorRT 与 RKNN 在同一实际图像数据集上的检测框对照。

下一步在板端使用配套 Runtime 构建，先运行 `yolo_rknn_image` 单图，再接相机与现有检测节点。
主机测试的 `test-sdk/librknnrt.so` 不能复制到板端或用于真实检测。
