import _path  # noqa: F401
import json
import time
from pathlib import Path

import numpy as np
import onnxruntime as ort
import torch
from onnxruntime.quantization import QuantType, quantize_dynamic

import config as cfg
from core.model import build_model


def benchmark_fn(fn, warmup: int = 5, runs: int = 25):
    for _ in range(warmup):
        fn()
    times_ms = []
    for _ in range(runs):
        t0 = time.perf_counter()
        fn()
        times_ms.append((time.perf_counter() - t0) * 1000.0)
    mean_ms = float(np.mean(times_ms))
    std_ms = float(np.std(times_ms))
    return {
        "mean_ms": round(mean_ms, 2),
        "std_ms": round(std_ms, 2),
        "fps": round(1000.0 / max(mean_ms, 1e-6), 2),
    }


def main() -> None:
    device_cpu = torch.device("cpu")
    ckpt_path = cfg.OUTPUT_DIR / "best_model.pth"
    onnx_fp32_path = cfg.OUTPUT_DIR / "med_detector_fp32.onnx"
    onnx_int8_path = cfg.OUTPUT_DIR / "med_detector_int8.onnx"

    ckpt = torch.load(ckpt_path, map_location=device_cpu)
    model = build_model(
        model_name=ckpt.get("model_name", cfg.MODEL_NAME),
        num_classes=cfg.NUM_CLASSES,
        image_size=tuple(ckpt.get("image_size", cfg.IMAGE_SIZE)),
        pretrained=False,
    ).to(device_cpu)
    model.load_state_dict(ckpt["model_state_dict"])
    model.eval()

    dummy_input = torch.randn(1, 3, 640, 640, dtype=torch.float32)

    print("1/3 Exportando para ONNX (FP32)...")
    torch.onnx.export(
        model,
        (dummy_input,),
        str(onnx_fp32_path),
        opset_version=17,
        input_names=["images"],
        output_names=["boxes", "labels", "scores"],
        dynamic_axes={
            "images": {0: "batch", 2: "height", 3: "width"},
            "boxes": {0: "num_detections"},
            "labels": {0: "num_detections"},
            "scores": {0: "num_detections"},
        },
        dynamo=False,  # Exportador TorchScript clássico (mais estável para Faster R-CNN)
    )

    print("2/3 Aplicando Quantização Dinâmica (INT8 em MatMul/Gemm)...")
    quantize_dynamic(
        model_input=str(onnx_fp32_path),
        model_output=str(onnx_int8_path),
        op_types_to_quantize=["MatMul", "Gemm"],
        weight_type=QuantType.QUInt8,
    )

    print("3/3 Rodando Benchmark de Latência em CPU...")
    with torch.no_grad():
        pt_stats = benchmark_fn(lambda: model([dummy_input[0]]))

    ort_fp32 = ort.InferenceSession(str(onnx_fp32_path), providers=["CPUExecutionProvider"])
    ort_int8 = ort.InferenceSession(str(onnx_int8_path), providers=["CPUExecutionProvider"])
    np_input = {"images": dummy_input.numpy()}

    fp32_stats = benchmark_fn(lambda: ort_fp32.run(None, np_input))
    int8_stats = benchmark_fn(lambda: ort_int8.run(None, np_input))

    report = {
        "pytorch_fp32_cpu": {
            **pt_stats,
            "size_mb": round(ckpt_path.stat().st_size / (1024 * 1024), 2),
        },
        "onnx_fp32_cpu": {
            **fp32_stats,
            "size_mb": round(onnx_fp32_path.stat().st_size / (1024 * 1024), 2),
        },
        "onnx_int8_cpu": {
            **int8_stats,
            "size_mb": round(onnx_int8_path.stat().st_size / (1024 * 1024), 2),
        },
    }

    out_json = cfg.OUTPUT_DIR / "benchmark_latency.json"
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)

    print("\nResumo do Benchmark (CPU):")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()