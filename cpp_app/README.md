# C++ / Qt + ONNX Runtime 迁移工程

本目录是 SXX 的渐进式 C++ 迁移入口。现有 Python / PySide6 程序、Ultralytics 训练、LabelMe 数据集转换和模型评估脚本均保留。

## 当前阶段（阶段 1）

- Qt 6 Widgets 桌面窗口。
- 图片文件打开与预览。
- ONNX Runtime C++ Session 加载。
- 读取并显示 ONNX 输入/输出节点及张量形状。
- CPU Execution Provider 默认可用。
- NVIDIA CUDA Execution Provider 可通过构建选项启用。

**当前还不是完整检测程序**：YOLOv8-Seg 预处理、输出张量解码、NMS、实例掩膜重建、果体裁剪、面积统计、分级、批量任务、相机、报告以及 Python 训练/转换/评估界面桥接尚未迁移。完整功能继续由仓库根目录 Python 程序提供。

## Windows 构建环境

需要 Visual Studio 2022（C++ Desktop workload）、CMake 3.24+、Qt 6.5+（MSVC 64-bit）、OpenCV 4.8+（MSVC 64-bit）和 ONNX Runtime C++ SDK（CPU 或 GPU 发行包）。

设置环境变量或 CMake 参数 ONNXRUNTIME_ROOT，指向解压后的 ONNX Runtime SDK 根目录（其下应有 include/、lib/）。

CPU 构建：

\`\`\`powershell
cmake -S cpp_app -B build/cpp -A x64 -DONNXRUNTIME_ROOT="D:/SDK/onnxruntime-win-x64"
cmake --build build/cpp --config Release
\`\`\`

CUDA 构建（需使用 ONNX Runtime GPU SDK，并安装匹配的 NVIDIA CUDA/cuDNN 运行库）：

\`\`\`powershell
cmake -S cpp_app -B build/cpp-cuda -A x64 -DONNXRUNTIME_ROOT="D:/SDK/onnxruntime-win-x64-gpu" -DGUAVA_ENABLE_CUDA=ON
cmake --build build/cpp-cuda --config Release
\`\`\`

CPU 版本不依赖 NVIDIA 显卡。CUDA 版本后续还需加入 Provider 可用性检测和 CPU 自动回退。

## 迁移验收顺序

1. 将同一份 best.pt 导出为 YOLOv8-Seg ONNX，固定输入尺寸和导出参数。
2. 用同一批图片对比 PyTorch 与 ONNX 的类别、置信度、框和掩膜。
3. 接入 C++ 后处理，验证 Scab 独立类别、Healthy/fruit 映射、掩膜面积和分级一致。
4. 再迁移批量检测、相机、数据集转换/评估入口、训练任务管理和报告导出。
5. 只有新旧结果通过回归测试后，才把 C++ 程序设为默认启动入口。

不要删除根目录 Python 启动入口，直到迁移验收完成。

## 导出 ONNX 模型

在现有 Python 环境中执行：

```powershell
python tools/export_onnx.py --weights runs/segment/guava_yolov8_seg/weights/best.pt --output models/guava_best.onnx --imgsz 640 --device cpu
```

若训练电脑具备兼容的 NVIDIA GPU，可将 `--device cpu` 改为 `--device 0`。脚本会同时生成 `guava_best.onnx.json`，保存模型实际类别名称和 ID 顺序，供 C++ 推理端使用。请勿手工重排类别 ID。
