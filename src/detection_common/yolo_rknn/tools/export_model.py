#!/usr/bin/env python3
"""Export a trusted YOLOv5 checkpoint to decoded, static ONNX (no NMS)."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("weights", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--yolov5-root", type=Path, required=True)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--width", type=int, default=640)
    args = parser.parse_args()
    sys.path.insert(0, str(args.yolov5_root.resolve()))
    import numpy as np
    import onnx
    import onnxruntime as ort
    import torch
    from models.yolo import Detect, DetectionModel

    # .pt 使用 pickle；只加载用户提供、可信来源的训练权重。
    checkpoint = torch.load(str(args.weights), map_location="cpu", weights_only=False)
    model = checkpoint.get("ema") or checkpoint["model"]
    if not isinstance(model, DetectionModel) or type(model.model[-1]) is not Detect:
        raise ValueError("Expected a YOLOv5 detection checkpoint")
    model = model.float().eval().fuse()
    head = model.model[-1]
    stride = int(model.stride.max())
    if min(args.height, args.width) <= 0 or args.height % stride or args.width % stride:
        raise ValueError(f"Input dimensions must be positive multiples of {stride}")
    head.inplace = False
    head.dynamic = False
    head.export = True
    torch.set_num_threads(2)
    torch.manual_seed(0)
    sample = torch.rand(1, 3, args.height, args.width)
    with torch.no_grad():
        reference = model(sample)[0].numpy()
        model(sample)  # 固定网格；导出静态计算图。
        args.output.parent.mkdir(parents=True, exist_ok=True)
        torch.onnx.export(model, sample, str(args.output), opset_version=12,
                          input_names=["images"], output_names=["predictions"],
                          do_constant_folding=True)
    graph = onnx.load(str(args.output))
    onnx.checker.check_model(graph)
    session = ort.InferenceSession(str(args.output), providers=["CPUExecutionProvider"])
    actual = session.run(None, {"images": sample.numpy()})[0]
    if actual.shape != reference.shape or actual.ndim != 3 or actual.shape[2] != head.nc + 5:
        raise ValueError("Unexpected decoded YOLOv5 output shape")
    np.testing.assert_allclose(actual, reference, rtol=1e-3, atol=2e-3)
    revision = subprocess.check_output(
        ["git", "-C", str(args.yolov5_root), "rev-parse", "HEAD"], text=True).strip()
    metadata = {
        "checkpoint_sha256": hashlib.sha256(args.weights.read_bytes()).hexdigest(),
        "onnx_sha256": hashlib.sha256(args.output.read_bytes()).hexdigest(),
        "yolov5_revision": revision,
        "input_shape": [1, 3, args.height, args.width],
        "output_shape": list(actual.shape),
        "output_format": "cx,cy,w,h,objectness,class_probabilities; no NMS",
        "names": model.names, "normalization": "RGB / 255",
        "torch_version": torch.__version__, "onnx_version": onnx.__version__,
        "onnxruntime_version": ort.__version__,
        "onnx_max_abs_error": float(np.max(np.abs(actual - reference))),
    }
    args.output.with_suffix(".json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(json.dumps(metadata, indent=2))


if __name__ == "__main__":
    main()
