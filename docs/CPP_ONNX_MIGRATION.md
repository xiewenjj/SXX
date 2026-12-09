# C++ / Qt + ONNX Runtime 迁移计划

## 不可回退的功能约束

迁移期间继续保留 Python + Ultralytics 训练、LabelMe 转 YOLOv8-Seg、模型评估、原 Python GUI 和现有配置/数据目录。C++ 主程序逐步接管推理和桌面交互，不在第一阶段删除旧模块。

## 阶段划分

| 阶段 | 内容 | 验收条件 |
|---|---|---|
| 1 | Qt 工程、ONNX Runtime CPU/CUDA Session、模型输入输出检查 | Windows x64 可构建；CPU 可加载 ONNX |
| 2 | YOLOv8-Seg 预处理、输出解析、NMS、mask prototype 解码 | 同图新旧模型类别/置信度/掩膜可对照 |
| 3 | 果体掩膜裁剪、缺陷面积、分级、标注图 | 与 Python 结果按像素/面积容差回归一致 |
| 4 | 批量图片、异步任务、相机、结果列表和 CSV 报告 | 原有检测功能逐项验收 |
| 5 | Python 训练/数据转换/评估桥接，独立打包与安装 | 训练、转换、评估入口仍可用；CPU/GPU 包分别测试 |

## 迁移原则

- CPU 是基础能力，不要求 NVIDIA 显卡。
- CUDA 是可选加速能力，不能成为 CPU 启动的前置条件。
- 训练仍使用 Python + Ultralytics，不重造训练框架。
- 模型类别必须从模型配置/元数据读取或由明确的类别文件提供，不允许依赖硬编码顺序。
- Scab 保持独立类别；Healthy 按已确认规则映射到 fruit/guava。
- 每阶段保留旧版 Python 入口，直到新程序通过回归测试。
