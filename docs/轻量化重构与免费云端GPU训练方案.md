# SXX 轻量化重构与免费云端 GPU 训练方案

## 目标与不可妥协项

- 保留现有 SXX 的数据集导入/转换、LabelMe 多边形、类别映射、YOLOv8-Seg 训练、模型评估/导出、单图/批量/相机检测、掩膜/框标注、面积统计、品质分级、CSV 报告等工作流。
- 本地检测保留 CPU 与 NVIDIA GPU 两条路径；GPU 检测使用精简 ONNX Runtime CUDA Provider，不捆绑 PyTorch CUDA。
- 本地 CPU 训练保留；NVIDIA GPU 训练优先使用 Kaggle 免费 Notebook GPU。
- 安装程序的应用代码和运行时目标 < 1 GiB（1024 MiB）。用户导入的数据集、训练权重、检测图片和输出是用户数据，必须单独计量；若要求这些任意大小的数据也永远包含在同一目录且目录总大小 < 1 GiB，则在逻辑上无法保证。默认仍放在 SXX 可移动数据目录，允许用户改位置。
- 不能以假按钮、空实现或删除旧功能的方式宣称功能保留。每项功能必须通过验收测试。

## 免费 GPU 训练后端：Kaggle Notebook

### 用户体验

1. 用户在 SXX 的“训练”页面选择“本地 CPU”或“免费云端 NVIDIA GPU（Kaggle）”。
2. 首次使用时，SXX 提示用户登录/注册 Kaggle、在 Kaggle 账户页面生成 API Token，并在 SXX 的凭据设置中导入 token。凭据不得写入日志、仓库、配置明文或训练包。
3. 用户选择本地 YOLO 数据集、模型权重、epochs、imgsz、batch、workers、patience 等参数。
4. SXX 在提交前显示数据集名称、文件数量、大小、类别清单和上传目的地；用户确认后，将数据集打包并上传为 Kaggle 私有数据集（默认 private）。
5. SXX 生成固定版本的 Kaggle Notebook 训练任务，选择可用的免费 GPU 加速器。若 GPU 不可用、排队或额度不足，显示真实状态，不自动转成付费资源。
6. SXX 轮询任务状态，显示排队、启动、训练轮次、指标、日志和中断状态。Notebook 必须按 epoch 保存 last/best 权重与恢复检查点。
7. 任务结束后下载训练产物、results.csv、训练曲线和评估摘要，校验 SHA-256，再保存到用户指定的 SXX 数据目录。
8. 断线后可根据 Kaggle Kernel/Notebook 标识重新查询任务；重复点击不得重复创建训练任务。用户可取消任务；取消/超时/额度耗尽要给出明确错误原因。
9. 下载完成后，用户可在本地直接评估、导出 ONNX，并用本地 CPU 或 NVIDIA GPU 推理。

### 免费资源限制

Kaggle 官方文档说明可免费申请单张 NVIDIA P100，但免费 GPU 供给有限，繁忙时需要排队；资源配额与可用性受平台限制。SXX 不承诺固定 GPU 型号、固定时长、无排队或无限训练。
参考：https://www.kaggle.com/docs/notebooks

### 凭据和数据安全

- Kaggle API Token 只保存在当前 Windows 用户的系统凭据存储（优先 Windows Credential Manager/DPAPI），不保存到仓库或可移植目录。
- 每次云训练前显示上传确认；默认创建 private 数据集，不将数据公开。
- 上传数据包含图片、标签、data.yaml 和训练所需权重；不上传检测结果目录、无关文件、用户桌面文件。
- 支持取消、删除远程数据集/Notebook（需用户确认）；提供数据保留说明。
- 不允许将 token 写入命令行参数、日志、异常栈或 GitHub Actions artifact。
- 上传失败、训练失败、配额不足、网络中断、产物缺失、校验失败都必须有明确错误提示和重试策略。

## 本地轻量化架构

### 主应用

- Qt/C++ 主程序继续作为统一入口。
- OpenCV 只保留实际使用的 core、imgproc、imgcodecs、videoio、photo、dnn 模块；构建时验证相机功能。
- ONNX Runtime CPU 为基础运行时；CUDA Provider 作为独立可选部署组件，只保留推理需要的 CUDA/cuDNN 依赖，禁止将 PyTorch CUDA 依赖带入本地安装包。
- 不重复打包 Qt、OpenCV、ONNX、VC Runtime DLL；构建后按 SHA-256 检查重复文件。
- 图像批处理、相机采集和推理必须放在 worker thread，不能阻塞 UI 消息循环。

### Python 兼容工作台与工具

- 不再把完整 PyTorch CUDA 环境打包进 Windows 安装包。
- 数据集转换、评估、导出及云端任务控制拆成轻量 Python 工具层；只安装实际需要的依赖，避免 PySide6/Qt WebEngine、重复 OpenCV、Polars 等未使用大型依赖。
- 对用户要求保留的原 Python 工作台功能，先建立功能清单和回归样例，再决定以 Qt 原生界面迁移还是作为轻量兼容工具调用；未完成等价实现前不得删除旧入口或宣称迁移完成。
- 本地 CPU 训练若仍依赖 PyTorch/Ultralytics，必须按 CPU wheel 独立打包并实测体积；如果 CPU wheel 使 1 GiB 预算超标，优先研究轻量 CPU 训练运行环境的按需安装/用户指定 Python 运行时，但不得把 GPU/CPU 功能假装为已内置。

## 体积预算与构建门禁

应用代码与运行时预算（目标值，最终以构建实测为准）：

| 组成 | 预算 |
|---|---:|
| Qt Widgets 最小运行时 | 120 MiB |
| OpenCV 精简运行时 | 90 MiB |
| ONNX Runtime CPU | 25 MiB |
| ONNX Runtime CUDA Provider 及必要依赖 | 300 MiB |
| SXX 主程序、工具层、云端适配器 | 80 MiB |
| VC Runtime、系统兼容文件及其他 | 80 MiB |
| 预留空间 | 250 MiB |
| 总预算 | 945 MiB |

以上是预算上限规划，不是已验证的构建结果。CUDA DLL 大小随版本组合变化，若实际超出预算必须重新测量和调整，不能删掉 GPU 推理能力后仍称功能不变。

GitHub Actions 必须：
- 输出完整目录总字节数、MiB、最大文件清单、重复 DLL 清单、组件分类清单。
- 若应用运行时目录 >= 1 GiB，直接使构建失败，不只输出 warning。
- 对 CPU ONNX 推理、CUDA Provider 可加载/不可用时 CPU fallback、相机启动、批量标注、数据集转换、评估/导出、云任务状态解析做自动化测试。
- 至少用真实小样本数据跑一次端到端分割回归，验证框、掩膜、面积和等级输出；不能只用 --help 冒充功能测试。
- 记录 Python 与 C++ 参考实现的数值差异；未通过阈值前不替换参考实现。

## 实施阶段

1. 建立完整功能基线：盘点 Python 工作台和 C++ 主程序所有入口、参数、输出格式；冻结样例数据和预期结果。
2. 先重构打包：移除本地 PyTorch CUDA 及重复 DLL，精简 Qt/OpenCV/ONNX 部署，构建尺寸门禁。
3. 实现 Kaggle 适配器：凭据管理、私有数据集上传、Notebook 创建/执行/状态轮询/取消/产物下载/哈希校验。
4. 将云端训练接入 SXX 训练页面，并实现网络失败、额度不足、排队、恢复和取消状态。
5. 保留并验收本地 CPU 训练；保留本地 CPU/GPU ONNX 推理。
6. 完成功能回归、体积审计、Windows 真机验证后才发布 Release。

## 当前状态

本文件是重构设计基线。创建该文件不代表 Kaggle 集成、1 GiB 构建或所有功能验收已经完成。所有阶段均需真实提交、构建和测试记录。


## 实施进度更新（2026-12-10）

### 已提交的第一阶段代码

- 新增 `app/cloud/kaggle_backend.py`：Kaggle CLI 封装、当前 API Token（`KAGGLE_API_TOKEN`）和旧式 username/key 凭据支持、私有数据集上传、脚本型 GPU Kernel 创建、状态轮询、训练产物下载及 SHA-256 校验。
- 上传前复制到临时暂存目录，不直接改写用户原始数据集；拒绝符号链接；数据集使用 `other` 许可并说明原作者保留权利，不自动套用 CC0。
- 支持将用户选择的本地 `.pt` 初始权重一起上传到私有数据集。
- 新增 `cloud-train` helper 命令，并在 C++/Qt 训练设备选项中加入“免费云端 GPU (Kaggle)”；用户名和 API Token 由界面输入，Token 仅传入当前 helper 进程环境，不写入命令行参数或软件目录。
- 新增 Windows 自动测试工作流，覆盖凭据参数隔离、私有数据上传、原始数据集不被改写、用户权重上传、任务状态和模型产物校验。
- 旧版体积巨大的 Windows 打包工作流已对 `rewrite/**` 分支跳过，避免在轻量化重构阶段重复构建已知超标的 CUDA PyTorch 包。

### 自动测试情况

截至本次进度记录，云训练适配器和 helper 命令的 Windows CI 已有成功记录；最新一次针对体积门禁改动的测试仍在运行。成功的适配器单元测试不等于已使用真实 Kaggle 账号完成端到端训练。

### 尚未完成

- Kaggle 真实账号上传、GPU 分配、训练和产物下载验收。
- 训练任务断线恢复、取消/清理远端私有数据集。
- 凭据持久化（当前每次云训练都需要重新输入 Token）。
- 本地 C++/Qt + ONNX 推理的 CPU/GPU 端到端回归。
- 本地 CPU 训练环境体积优化。
- 最终 Windows 便携目录 < 1 GiB 的实际构建与体积报告。

**重要：目前没有声称已达到 1 GiB。** 旧构建中的 CUDA PyTorch 和 CUDA 推理依赖仍是主要体积风险。下一阶段必须先用实际 Windows 构建验证新的 GPU 推理运行时方案，再设置“目录达到或超过 1 GiB 就构建失败”的硬门禁。


## 本地 NVIDIA GPU 推理的轻量部署调整

为避免将 CUDA Toolkit、cuDNN、cuBLAS 等大型运行时全部塞入安装目录，轻量版优先评估 **ONNX Runtime DirectML Execution Provider** 作为本地 GPU 推理后端：

- DirectML 通过 DirectX 12 使用 NVIDIA GPU，也兼容部分 AMD/Intel GPU；ONNX Runtime 文档列出 NVIDIA Kepler（GTX 600 系列）及更新显卡作为兼容设备。
- DirectML 要求 Windows 10 版本 1903 或更新版本，以及兼容 DirectX 12 的设备/驱动。
- 用户仍可选择 CPU 推理；GPU 初始化失败或不兼容时自动回退 CPU。
- DirectML 与 CUDA 的性能可能不同，必须使用用户实际模型和图片做速度、掩膜、面积及分级回归测试，不能预先承诺性能相同。
- DirectML 当前处于维护阶段；微软/ONNX Runtime 对较新的 Windows 部署推荐 Windows ML。第一版优先用 DirectML C++ API验证兼容性；后续若 WinML 部署更稳定且体积更合适，再评估替换。
- 该方案不代表 GPU 训练转为本地；NVIDIA GPU 训练仍走 Kaggle 免费云端，CPU 训练仍保留本地。

参考：
- ONNX Runtime DirectML 支持设备与要求：https://onnxruntime.ai/docs/execution-providers/DirectML-ExecutionProvider.html
- ONNX Runtime Windows 部署建议：https://onnxruntime.ai/docs/get-started/with-windows.html
- DirectML NuGet 包（1.24.4，包页列出的下载大小约 11.88 MB）：https://www.nuget.org/packages/Microsoft.ML.OnnxRuntime.DirectML/1.24.4

这是当前优先验证的轻量 GPU 推理路线，只有真实 Windows 构建和模型回归通过后，才会替换旧 CUDA 部署。
