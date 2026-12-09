# C++ / Qt + ONNX Runtime 迁移工程

本目录是 SXX 的渐进式 C++ 迁移入口。现有 Python / PySide6 程序、Ultralytics 训练、LabelMe 数据集转换和模型评估脚本均保留。

## 当前实现（阶段 2：单张 YOLOv8-Seg 推理与基础量化）

- Qt 6 Widgets 桌面窗口、图片预览和 Unicode 路径读取。
- ONNX Runtime C++ Session 加载；CPU 可用，CUDA 构建尝试 NVIDIA GPU，失败自动回退 CPU。
- YOLOv8 letterbox、RGB/NCHW 输入和原 Python 默认图像增强（灰世界颜色校正、双边滤波、LAB/HSV CLAHE）。
- YOLOv8-Seg 检测输出解析、按类别 NMS、mask prototype 解码及原图尺寸掩膜重建。
- 类别名从同名 `.onnx.json` 读取；Scab 仍是独立类别，Healthy/Fruit/Guava 归一到 guava。
- 果体实例选择；未检出果体时使用与旧 Python 逻辑相同的 GrabCut 轮廓兜底并提示人工复核。
- 缺陷掩膜裁剪到果体、按置信度处理重叠像素、分类型像素面积、缺陷占比和初始品质等级。
- UI 可调整置信度、NMS IoU、图像增强、颜色校正和高光抑制；参数保存在用户配置中。
- 显示框、掩膜、类别置信度、果体面积、各缺陷面积及等级。

**尚未完成**：批量图片/文件夹检测、相机采集、完整结果列表、CSV/报告导出、训练/数据集转换/评估任务管理入口和正式安装包。根目录 Python 程序仍是当前完整功能入口。

## 导出模型

在原 Python 环境中执行：

```powershell
python tools/export_onnx.py --weights "你的模型目录/best.pt" --output "models/guava_best.onnx" --imgsz 640 --device cpu
```

脚本同时生成 `models/guava_best.onnx.json`，其中保存类别 ID 与名称。把 ONNX 和同名 JSON 放在一起，再在 C++ 程序中选择 ONNX 文件。导出设备不决定最终部署推理设备。

## Windows 构建环境

需要 Visual Studio 2022（C++ Desktop workload）、CMake 3.24+、Qt 6.5+（MSVC 64-bit）、OpenCV 4.8+（MSVC 64-bit）和 ONNX Runtime C++ SDK。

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

## 验收要求

在同一份 `best.pt` 和相同图片上，与 Python 版本逐项对比类别、置信度、检测框、掩膜、果体/缺陷像素面积和分级。掩膜后处理目前是 C++ 对 Ultralytics 导出输出的实现，尚未通过真实模型数据完成数值一致性验收；验收通过前不要替换原 Python 启动入口。
