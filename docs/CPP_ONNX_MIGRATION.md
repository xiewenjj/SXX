# C++ / Qt + ONNX Runtime 迁移计划

## 不可回退的功能约束

迁移期间继续保留 Python + Ultralytics 训练、LabelMe 转 YOLOv8-Seg、模型评估、原 Python GUI 和现有配置/数据目录。C++ 主程序逐步接管推理和桌面交互，不在第一阶段删除旧模块。

## 阶段进度

| 阶段 | 内容 | 当前状态 |
|---|---|---|
| 1 | Qt 工程、ONNX Runtime Session、Windows CPU 构建链路 | 代码已写，CI 正在验证 |
| 2 | YOLOv8-Seg 预处理、输出解析、NMS、mask 解码 | 已实现，待真实模型数值回归 |
| 3 | 果体掩膜、缺陷裁剪、像素面积和等级 | 已实现初版，待与 Python 逐图对照 |
| 4 | 批量检测、相机、结果列表和报告导出 | 未开始 |
| 5 | Python 训练/数据转换/评估桥接、安装包和 GPU 发行包 | 未开始 |

## 迁移原则

- CPU 是基础能力，不要求 NVIDIA 显卡。
- CUDA 是可选加速能力，CUDA 初始化失败时回退 CPU。
- 训练仍使用 Python + Ultralytics，不重造训练框架。
- 类别名称从模型 sidecar 读取，不依赖硬编码类别顺序。
- Scab 保持独立类别；Healthy/Fruit 映射到 guava。
- 每阶段保留旧版 Python 入口，直到新程序通过回归测试。
- 不把“代码已写”描述为“运行已验证”；必须以 Windows CI 和真实模型/图片回归结果为准。
