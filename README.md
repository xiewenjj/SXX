# 基于深度学习的番石榴表皮缺陷检测系统

**Windows 桌面端 | Python + PySide6 + OpenCV + PyTorch + Ultralytics YOLOv8-Seg**

本项目依据《基于深度学习的番石榴表皮缺陷检测系统设计》毕业设计任务书搭建，包含 Windows 桌面软件、YOLOv8-Seg 训练入口、LabelMe/COCO/VOC 数据集转换工具、批量检测、模型评估与 GitHub Actions 云端 Windows 编译流程。

> **重要说明**：任务书附件没有包含番石榴图像数据集、像素级标注或训练好的模型权重。因此本项目交付的是可运行的软件与完整训练/评估工程，不会伪造训练结果或检测准确率。要进行真实缺陷识别，需要先按本文的数据规范准备标注数据并训练出 `best.pt`，再在软件中加载该权重。

## 一、对应任务书的功能

| 任务书要求 | 本项目实现 |
|---|---|
| 图像采集与数据集构建 | 支持 USB 摄像头实时预览与拍照导入、图片/文件夹导入、采集规范、VOC/COCO 转 YOLO-Seg 工具 |
| 图像降噪、色彩校正、反光抑制 | OpenCV 灰度世界轻量色彩校正、双边滤波、LAB-CLAHE、HSV 饱和度增强、高亮反光区域修复；反光抑制可选 |
| 随机翻转、缩放、亮度扰动 | 训练参数启用水平/垂直翻转、尺度扰动、HSV 亮度/色彩增强 |
| YOLOv8-Seg 实例分割 | 使用 YOLOv8n-Seg 预训练权重微调，类别包括果体与五种缺陷 |
| 果实区域提取 | `guava` 实例掩码；模型未给出果体时提供传统轮廓兜底并显示警告 |
| 五类表皮缺陷识别与像素级分割 | 黑斑、病斑、疮痂病、日烧、花柱端腐病分割掩码 |
| 缺陷面积及占比 | 缺陷掩码裁剪到果体掩码内，统计像素面积和占果体投影面积比例 |
| 外观品质分级 | 一级完好果、二级轻微缺陷果、三级严重缺陷果；按缺陷占比和类别权重计算 |
| 图片上传、批量检测、结果可视化 | PySide6 Windows GUI，支持多图和文件夹批量检测，显示原图/预处理/标注/掩码 |
| 模型训练和测试 | 软件内训练入口；CLI 训练脚本；Precision、Recall、mAP、像素 IoU/Dice、推理速度评估 |
| 演示与结果提交 | CSV 报告、标注图、果体掩码、缺陷掩码自动保存 |
| Windows 云端编译 | `.github/workflows/build-windows.yml`，GitHub Actions 自动生成 Windows x64 压缩包 |

### 当前算法的适用边界

- 默认每张输入图片按**单个主要番石榴**进行品质分级；如图片中有多个果实，当前取面积最大的果体实例。建议采集时单果居中拍摄。
- 分割模型需要同时标注 `guava` 果体掩码和缺陷掩码。仅标缺陷、不标果体，会触发传统视觉轮廓兜底，结果会带警告，不建议用于正式实验数据。
- 计算的“果皮面积”是二维图像中的果体可见投影像素面积，不是三维真实表面积；占比适合固定相机、固定光源和统一摆放规范下的外观比较。
- 分级默认值不是任务书规定的行业标准，必须用人工复核的标准样本校准后再写入最终论文和答辩结果。

## 二、Windows 环境安装

建议使用 **Windows 10/11 64 位、Python 3.11 x64**。首次安装需联网下载 Python 依赖。

1. 安装 Python 3.11，并勾选 `Add Python to PATH`。
2. 解压项目后，双击 `install_windows.bat`。安装脚本会先安装 CPU 版 PyTorch 与 torchvision，再安装界面和视觉依赖。
3. 安装完成后，双击 `run_windows.bat` 启动。
4. 在软件中点“加载模型权重”，选择训练输出目录中的 `best.pt`。
5. 导入单张图片或文件夹，点击“开始检测”。

也可以手动执行：

```powershell
py -3.11 -m venv .venv
.venv\Scripts\activate
python -m pip install --upgrade pip
python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
python -m pip install -r requirements.txt
python -m app.main
```

## 三、数据集类别和标注规范

类别 ID 固定如下，不要在标注软件和 `data.yaml` 中调换顺序：

| ID | 类别名 | 含义 |
|---:|---|---|
| 0 | `guava` | 完整可见的番石榴果体区域（LabelMe 的 `Healthy` / `fruit` 均映射到此类） |
| 1 | `disease_spot` | 病斑 / 炭疽 |
| 2 | `scab` | 疮痂病（独立类别，不合并到病斑） |
| 3 | `sunburn` | 日烧 |
| 4 | `blossom_end_rot` | 花柱端腐病 |
| 5 | `black_spot` | 黑斑 |

推荐目录结构：

```text
datasets/guava/
├─ images/
│  ├─ train/
│  ├─ val/
│  └─ test/
├─ labels/
│  ├─ train/
│  ├─ val/
│  └─ test/
└─ data.yaml
```

每张图像对应一个同名 `.txt` 文件；每个实例一行：

```text
class_id x1 y1 x2 y2 x3 y3 ...
```

多边形坐标按图像宽高归一化到 0～1。务必为每个果实画一个 `guava` 多边形；对病斑、疮痂病、日烧、花柱端腐病和黑斑分别画出缺陷区域。无缺陷果也应标注果体掩码，并保留空标签文件。

数据采集建议覆盖不同光照、摆放角度、果皮干湿状态；采用简易暗箱/遮光罩、固定相机距离和漫射光源，避免自然光变化。训练/验证/测试集建议按**果实个体或采集批次**划分，不要将同一颗果实的相邻照片同时放进训练集和测试集，以免评估结果虚高。

更多标注细节见 [`docs/数据集制作与训练.md`](docs/数据集制作与训练.md)。

## 四、LabelMe / VOC / COCO 数据集转换\n\n### LabelMe JSON（本项目数据集）\n\n软件主界面点击“生成训练数据集”，添加一个或多个已解压的原始标注文件夹，选择输出目录，设置验证集和测试集比例后点击生成。程序递归扫描 JSON，按同目录文件名匹配图片；JSON 中 imagePath 指向旧目录时，会尝试按文件名在 JSON 同目录恢复匹配。保留 polygon 顶点并归一化，不把标注转换为矩形框。\n\n类别映射固定为：`fruit`、`Healthy` → `guava`；`anthracnose` → `disease_spot`；`Scab` → `scab`（单独类别）；`sunburn` → `sunburn`；`Styler end root` → `blossom_end_rot`；`black spot` / `black_spot` → `black_spot`。生成 `images/`、`labels/`、`data.yaml` 和 `conversion_report.json`。也可命令行执行：\n\n```powershell\npython tools/convert_labelme.py --sources D:\\guava\\annotations --output datasets\\guava --val-ratio 0.2 --test-ratio 0.1\n```\n\n请先解压 ZIP，再选择解压后的文件夹。\n\n### VOC / COCO 数据集转换

### COCO 实例分割 JSON

```powershell
python tools/convert_dataset.py --format coco --json D:\guava\annotations\instances_train.json --images D:\guava\images --output datasets\guava --val-ratio 0.2
```

COCO 的 polygon segmentation 可直接转换；RLE 需要安装 `pycocotools`。转换器会按类别名称映射到上述固定类别 ID，未识别类别会跳过。

### Pascal VOC XML

```powershell
python tools/convert_dataset.py --format voc --annotations D:\guava\Annotations --images D:\guava\JPEGImages --output datasets\guava --val-ratio 0.2
```

**注意**：标准 Pascal VOC XML 通常只含矩形框，不含像素级掩码。转换器会将矩形框转成矩形多边形作为近似标签，这不等同于真实缺陷边缘标注。若要满足高质量实例分割，应优先使用 COCO polygon 或重新绘制像素级多边形。

## 五、模型训练

### 软件界面训练

启动软件后点击“训练模型”，选择 `data.yaml`，默认基模型为 `yolov8n-seg.pt`，默认 100 epochs、640 图像尺寸。首次使用会联网下载官方预训练权重。训练结束后自动尝试加载 `best.pt`。

### 命令行训练

```powershell
python tools/train_model.py --data datasets/guava/data.yaml --weights yolov8n-seg.pt --epochs 100 --imgsz 640 --device 0
```

无 NVIDIA GPU 时可使用 `--device cpu`，但训练速度会明显降低。训练增强包含翻转、缩放和 HSV 亮度/色彩扰动。训练输出默认在 `runs/segment/guava_yolov8_seg/weights/best.pt`。

## 六、检测结果与品质分级

对每张图片，模型先获取果体实例掩码，再将五类缺陷掩码限制在果体区域内。对同类掩码取并集；不同缺陷类发生重叠时，按预测置信度优先分配像素，避免同一像素重复计入缺陷面积。

- 果体像素面积：`A_fruit`
- 缺陷像素面积：`A_defect = Σ A_class`
- 缺陷面积占比：`R = A_defect / A_fruit × 100%`
- 加权缺陷占比：`Rw = Σ(A_class × W_class) / A_fruit × 100%`

默认权重：黑斑 1.0、病斑 1.2、疮痂病 1.2、日烧 1.1、花柱端腐病 1.5。初始分级规则：

| 等级 | 初始加权缺陷占比 | 名称 |
|---|---:|---|
| 一级 | ≤ 1.0% | 一级完好果 |
| 二级 | ＞ 1.0% 且 ≤ 5.0% | 二级轻微缺陷果 |
| 三级 | ＞ 5.0% | 三级严重缺陷果 |

可以在“检测设置”中调整两级阈值和类别权重。以上数值只是软件默认的工程初始参数，须依据实际标注样本、人工分级结果和对比实验确定最终阈值；不应直接声称其为国家或行业分级标准。

每批检测会在软件目录 `data/output/检测结果_时间戳/` 下保存带类别、置信度、矩形框和分割轮廓的检测标注图，以及果体掩码、缺陷掩码；训练权重、训练日志、配置与 Ultralytics/PyTorch 缓存也放在软件目录 `data/` 下。数据集转换默认输出到 `data/datasets/guava/`，验证集和测试集比例默认 20% / 10%，训练集自动占剩余 70%。请将软件解压到具有写入权限的普通文件夹中，不建议放在 `C:\\Program Files`。在软件中点击“导出检测报告”可以导出 CSV。

## 七、模型评估

点击“模型评估”，选择数据集 `data.yaml`。系统使用 test 划分（若未设置 test 则使用 val），输出：

- Precision、Recall、mAP@0.5、mAP@0.5:0.95（检测框与实例分割）
- 像素级 Precision、Recall、IoU、Dice（整体及各类别）
- 单张平均推理耗时和图像处理速度

也可执行：

```powershell
python tools/evaluate_model.py --weights models/best.pt --data datasets/guava/data.yaml --imgsz 640 --output model_metrics.json
```

测试集必须有人工多边形真值标签，否则像素级 IoU/Dice 不具备有效参考意义。推理速度应同时记录硬件、CPU/GPU、图像尺寸和软件版本。

### Mask R-CNN、U-Net++ 对比基线

项目另提供两种对比模型的训练与像素级评估脚本，复用同一套 YOLO 多边形标注，确保数据划分和类别定义一致：

```powershell
# Mask R-CNN 实例分割
python tools/train_baselines.py --model maskrcnn --data datasets/guava/data.yaml --epochs 80 --imgsz 512 --batch 2 --device 0
python tools/evaluate_baselines.py --weights runs/baselines/maskrcnn/best.pth --data datasets/guava/data.yaml --device 0

# U-Net++ 语义分割
python tools/train_baselines.py --model unetpp --data datasets/guava/data.yaml --epochs 80 --imgsz 512 --batch 4 --device 0
python tools/evaluate_baselines.py --weights runs/baselines/unetpp/best.pth --data datasets/guava/data.yaml --device 0
```

Mask R-CNN 和 U-Net++ 的脚本输出各类别与整体像素 Precision、Recall、IoU、Dice 和推理速度。U-Net++ 是语义分割网络，不直接产生实例检测框，因此它的指标不能与 YOLOv8-Seg 的检测 mAP 直接画等号；论文对比应同时列出共同的像素级指标，并单独列出 YOLO/Mask R-CNN 可获得的检测指标。Mask R-CNN 基线默认不下载预训练骨干权重；增加 `--pretrained-backbone` 可尝试使用 torchvision 预训练骨干网络（需联网）。

## 八、GitHub 云端编译 Windows 版本

仓库已配置 `.github/workflows/build-windows.yml`，在 GitHub 托管的 Windows Runner 上执行测试并用 PyInstaller 生成 Windows x64 便携目录，然后压缩为 ZIP。当前工作流采用 GitHub Actions 官方 checkout、setup-python 和 upload-artifact 动作。

1. 在 GitHub 新建一个空仓库。
2. 将本项目解压后，把**项目根目录中的所有文件**上传到仓库根目录（要能看到 `.github/workflows/build-windows.yml`）。也可用 Git：

```powershell
git init
git add .
git commit -m "Initial Guava Defect Inspector"
git branch -M main
git remote add origin https://github.com/你的用户名/你的仓库名.git
git push -u origin main
```

3. 打开仓库的 **Actions** 页面，选择 `Build Windows Desktop App`，点击 `Run workflow`。
4. 构建成功后，在该次 Workflow 页面底部的 **Artifacts** 下载 `GuavaDefectInspector-Windows-x64`。
5. 解压 ZIP，运行 `GuavaDefectInspector.exe`。
6. 发布正式版本时推送版本标签，例如 `git tag v1.0.0`、`git push origin v1.0.0`；工作流会自动创建 GitHub Release 并附上 Windows ZIP。

此工作流只编译软件，不会自动训练模型，也不会将个人数据集或 `best.pt` 放进仓库。推荐将大型训练权重保存在本机或受控模型存储中，使用软件界面手动加载。

## 九、测试

```powershell
python -m pip install -r requirements-dev.txt
python -m pytest -q
```

## 十、第三方许可说明

本项目使用 Ultralytics YOLOv8。Ultralytics 官方说明：学术课程项目和可公开完整源代码的开源项目可在 AGPL-3.0 条件下使用；若希望以闭源方式分发、用于商业产品或私有部署，应先确认是否需要 Enterprise License。发布时应同时遵守 PyTorch、OpenCV、Qt/PySide6 等依赖的各自许可。

## C++ / Qt + ONNX Runtime 迁移版（开发中）

已新增独立的 `cpp_app/` 工程和迁移验收计划，原 Python 程序仍是当前完整功能版本。C++ 工程目前处于第一阶段：Qt 窗口、图片预览、ONNX Runtime Session 加载及输入/输出形状检查。YOLOv8-Seg 后处理、面积量化、分级、批量检测和 Python 训练/转换/评估桥接尚未完成。

- 迁移计划：[`docs/CPP_ONNX_MIGRATION.md`](docs/CPP_ONNX_MIGRATION.md)
- C++ 工程构建说明：[`cpp_app/README.md`](cpp_app/README.md)
- YOLOv8-Seg ONNX 导出脚本：`tools/export_onnx.py`

迁移验收前请继续使用根目录原 Python 启动入口，不要删除原有训练、数据转换和模型评估功能。


## C++ / Qt + ONNX Runtime 迁移版（开发分支）

已在 `migration/cpp-qt-onnx` 分支加入 C++/Qt 主程序和单张 YOLOv8-Seg ONNX 推理、掩膜解码、初步面积统计与等级计算。原 Python 主程序、Ultralytics 训练、LabelMe 转换和评估功能均保留。C++ 版本尚未完成批量检测、相机、报告导出和真实模型逐图回归，不应替换当前 Python 完整版。

- [C++ 工程构建与模型导出说明](cpp_app/README.md)
- [迁移阶段与验收要求](docs/CPP_ONNX_MIGRATION.md)
