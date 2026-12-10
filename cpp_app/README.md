# SXX Windows C++/Qt + ONNX Runtime migration

The portable Windows package uses the C++/Qt application as the main interface and a bundled Python tools sidecar for existing Ultralytics workflows.

## Main application
- Single-image, multi-image and recursive folder queues.
- YOLOv8-Seg ONNX inference with CPU and CUDA Execution Provider selection.
- Confidence/NMS and image enhancement controls.
- Instance masks, bounding boxes, defect pixel-area statistics and preliminary grade.
- Camera preview/capture through OpenCV VideoCapture.
- Batch progress, per-image failure logging, result table, annotated-image export and CSV report.
- Portable settings and mutable output under the data directory beside the executable.

## Python tools sidecar
The bundled SXXTools application provides:
- The original full-feature Python desktop workbench remains accessible from the C++ window as a compatibility entry while numerical and workflow parity are validated.
- The original full-feature Python desktop workbench remains available from the C++ window as a compatibility entry while numerical and workflow parity are validated.
- LabelMe JSON to YOLOv8-Seg conversion, including Scab as a separate class.
- YOLOv8-Seg training with CPU or NVIDIA GPU selection.
- Trained .pt to ONNX export with a matching .onnx.json class metadata file.
- Model evaluation with box/mask mAP and pixel precision/recall/IoU/Dice.
- Training weights, logs, cache and evaluation output under the application data directory.

## Package layout
- GuavaDefectInspectorCpp.exe: primary UI and ONNX inference.
- tools/SXXTools.exe and its runtime files: training, dataset conversion and evaluation.
- data/models, data/datasets, data/output and data/captures: portable writable locations.

## Model files
Export ONNX from a trained .pt model with tools/export_onnx.py. Keep the generated .onnx.json class sidecar next to the ONNX file. Scab remains its own class; Healthy and fruit normalize to guava.

## GPU and CPU (lightweight build)
The C++ binary uses ONNX Runtime DirectML for local GPU inference on compatible DirectX 12 devices, including supported NVIDIA GPUs. CPU inference remains available and is used automatically if DirectML cannot initialize. The lightweight Python sidecar uses CPU PyTorch for local training; NVIDIA GPU training is submitted to a private Kaggle GPU kernel from the SXX training UI. The Kaggle token is supplied to the current process environment and is not passed in command-line arguments or stored in the portable application directory.

## Validation notes
CI verifies Python imports, unit tests, native compilation and package contents. A successful build does not replace on-device validation with the user's actual ONNX model, NVIDIA driver, CUDA runtime and camera hardware. Numerical parity of C++ segmentation post-processing against the Python reference still requires a real-image regression set.
