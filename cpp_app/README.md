# C++ / Qt + ONNX Runtime 迁移工程

本目录是 SXX 的渐进式 C++ 迁移入口。现有 Python / PySide6 程序、Ultralytics 训练、LabelMe 数据集转换和模型评估脚本均保留。

## 当前阶段（阶段 2：单张 YOLOv8-Seg 推理）

- Qt 6 Widgets 桌面窗口和图片预览。
- ONNX Runtime C++ Session 加载。
- CPU 推理；CUDA 构建可用时尝试 NVIDIA GPU，初始化失败自动回退 CPU。
- YOLOv8 letterbox 预处理、RGB/NCHW 输入张量。
- 解析 YOLOv8-Seg 检测输出和 mask prototype 输出。
- 按类别执行 NMS，重建实例掩膜并映射回原图。
- 显示检测框、类别、置信度和掩膜像素数。
- 通过 `.onnx.json` sidecar 读取模型类别名称，防止类别 ID 顺序猜测。

**尚未迁移完成**：果体掩膜裁剪、缺陷像素去重、面积统计、品质分级、批量检测、相机、报告、完整训练/转换/评估界面桥接。根目录 Python 程序仍是当前完整功能入口。

## 导出模型

在原 Python 环境中执行：

```powershell
python tools/export_onnx.py --weights "你的模型目录/best.pt" --output "models/guava_best.onnx" --imgsz 640 --device cpu
```

脚本同时生成 `models/guava_best.onnx.json`，其中保存类别 ID 与名称。把 ONNX 和同名 JSON 放在一起，再在 C++ 程序中选择 ONNX 文件。若训练机器具备兼容 NVIDIA GPU，可将导出设备改为 `--device 0`；导出设备不决定最终部署推理设备。

## Windows 构建环境

需要 Visual Studio 2022（C++ Desktop workload）、CMake 3.24+、Qt 6.5+（MSVC 64-bit）、OpenCV 4.8+（MSVC 64-bit）和 ONNX Runtime C++ SDK。

设置 `ONNXRUNTIME_ROOT`，指向解压后的 ONNX Runtime SDK 根目录（含 `include/`、`lib/`）。

CPU 构建：

```powershell
cmake -S cpp_app -B build/cpp -A x64 -DONNXRUNTIME_ROOT="D:/SDK/onnxruntime-win-x64" -DCMAKE_TOOLCHAIN_FILE="C:/vcpkg/scripts/buildsystems/vcpkg.cmake"
cmake --build build/cpp --config Release
```

CUDA 构建使用 ONNX Runtime GPU SDK，并安装与其版本匹配的 NVIDIA CUDA/cuDNN 运行库：

```powershell
cmake -S cpp_app -B build/cpp-cuda -A x64 -DONNXRUNTIME_ROOT="D:/SDK/onnxruntime-win-x64-gpu" -DGUAVA_ENABLE_CUDA=ON -DCMAKE_TOOLCHAIN_FILE="C:/vcpkg/scripts/buildsystems/vcpkg.cmake"
cmake --build build/cpp-cuda --config Release
```

CPU 版本不依赖 NVIDIA 显卡；GPU 运行时不可用时会回退 CPU。

## 迁移验收顺序

1. 使用与旧 Python 程序相同的 `best.pt` 导出 ONNX。
2. 对同一批图像对比 PyTorch 与 ONNX 的类别、置信度、框和掩膜。
3. 接入果体掩膜裁剪、缺陷像素去重、面积量化和分级。
4. 再迁移批量检测、相机、报告以及训练/数据转换/评估任务入口。
5. 新旧结果回归测试通过后，才把 C++ 程序设为默认启动入口。

迁移验收前不要删除根目录 Python 启动入口。
