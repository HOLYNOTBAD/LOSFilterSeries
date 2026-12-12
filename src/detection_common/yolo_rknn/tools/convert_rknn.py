#!/usr/bin/env python3
"""Convert the ONNX produced by export_model.py using RKNN-Toolkit2 on Linux."""
import argparse
import hashlib
import json
from importlib.metadata import version
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("onnx", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--dataset", type=Path,
                        help="Enable INT8; text file listing representative calibration images")
    args = parser.parse_args()
    from rknn.api import RKNN
    import numpy as np
    import onnxruntime as ort
    metadata = json.loads(args.onnx.with_suffix(".json").read_text())
    if metadata["onnx_sha256"] != hashlib.sha256(args.onnx.read_bytes()).hexdigest():
        raise ValueError("ONNX does not match its export metadata")
    rknn = RKNN(verbose=False)

    def check(result, operation):
        if result != 0:
            raise RuntimeError(f"{operation} failed: {result}")

    try:
        check(rknn.config(target_platform="rk3588", mean_values=[[0, 0, 0]],
                          std_values=[[255, 255, 255]]), "config")
        check(rknn.load_onnx(model=str(args.onnx)), "load_onnx")
        check(rknn.build(do_quantization=args.dataset is not None,
                         dataset=str(args.dataset) if args.dataset else None), "build")
        args.output.parent.mkdir(parents=True, exist_ok=True)
        check(rknn.export_rknn(str(args.output)), "export_rknn")
        # PC 模拟器验证转换后的输出；它不替代开发板精度和速度测试。
        check(rknn.init_runtime(), "init simulator")
        session = ort.InferenceSession(str(args.onnx), providers=["CPUExecutionProvider"])
        _, _, height, width = metadata["input_shape"]
        rng = np.random.default_rng(0)
        samples = [np.zeros((1, height, width, 3), dtype=np.uint8),
                   np.full((1, height, width, 3), 114, dtype=np.uint8),
                   rng.integers(0, 256, (1, height, width, 3), dtype=np.uint8)]
        errors = []
        for image in samples:
            expected = session.run(None, {"images": image.transpose(0, 3, 1, 2).astype(np.float32) / 255})[0]
            outputs = rknn.inference(inputs=[image], data_format=["nhwc"])
            if outputs is None or len(outputs) != 1 or outputs[0].shape != expected.shape:
                raise RuntimeError("Unexpected RKNN simulator output")
            actual = outputs[0]
            np.testing.assert_allclose(actual[..., :4], expected[..., :4], rtol=0.01, atol=2.0)
            np.testing.assert_allclose(actual[..., 4:], expected[..., 4:], rtol=0.01, atol=0.02)
            errors.append({"box_max_abs_error": float(np.max(np.abs(actual[..., :4] - expected[..., :4]))),
                           "score_max_abs_error": float(np.max(np.abs(actual[..., 4:] - expected[..., 4:])))})
        metadata.update(target="rk3588", rknn_toolkit2=version("rknn-toolkit2"),
                        precision="INT8" if args.dataset else "FP16",
                        simulator_validation=errors,
                        rknn_sha256=hashlib.sha256(args.output.read_bytes()).hexdigest())
        args.output.with_suffix(".rknn.json").write_text(json.dumps(metadata, indent=2) + "\n")
        print(json.dumps(metadata, indent=2))
    finally:
        rknn.release()


if __name__ == "__main__":
    main()
