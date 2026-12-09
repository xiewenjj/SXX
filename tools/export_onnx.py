from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path


def export_model(weights: Path, output: Path, imgsz: int, device: str, opset: int) -> Path:
    from ultralytics import YOLO

    model = YOLO(str(weights))
    exported = model.export(
        format="onnx",
        imgsz=imgsz,
        opset=opset,
        simplify=False,
        dynamic=False,
        device=device,
    )
    exported_path = Path(exported)
    output.parent.mkdir(parents=True, exist_ok=True)
    if exported_path.resolve() != output.resolve():
        shutil.copy2(exported_path, output)

    names = model.names
    if isinstance(names, list):
        names = {str(i): name for i, name in enumerate(names)}
    sidecar = output.with_suffix(output.suffix + ".json")
    sidecar.write_text(
        json.dumps(
            {
                "task": "segment",
                "imgsz": imgsz,
                "names": {str(k): str(v) for k, v in names.items()},
                "source_weights": str(weights.resolve()),
            },
            ensure_ascii=False,
            indent=2,
        ),
        encoding="utf-8",
    )
    return output


def main() -> None:
    parser = argparse.ArgumentParser(description="Export a trained YOLOv8-Seg model to ONNX for the C++ runtime.")
    parser.add_argument("--weights", required=True, type=Path, help="Path to best.pt")
    parser.add_argument("--output", required=True, type=Path, help="Output .onnx path")
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--device", default="cpu", help="cpu or CUDA device such as 0")
    parser.add_argument("--opset", type=int, default=17)
    args = parser.parse_args()
    if not args.weights.is_file():
        parser.error(f"weights file not found: {args.weights}")
    if args.output.suffix.lower() != ".onnx":
        parser.error("--output must end with .onnx")
    result = export_model(args.weights, args.output, args.imgsz, args.device, args.opset)
    print(f"ONNX: {result}")
    print(f"Metadata: {result.with_suffix(result.suffix + '.json')}")


if __name__ == "__main__":
    main()
