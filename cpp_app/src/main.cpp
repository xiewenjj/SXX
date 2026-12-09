#include "onnx_session.h"
#include <QApplication>
#include <QComboBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFile>
#include <QImage>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPixmap>
#include <QPushButton>
#include <QTextEdit>
#include <QVBoxLayout>
#include <QWidget>
#include <QDir>
#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QSettings>
#include <QFile>
#include <exception>
#include <memory>
#include <vector>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

static cv::Mat readImageUnicode(const QString& path)
{
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) return {};
    const QByteArray bytes = file.readAll();
    std::vector<uchar> buffer(bytes.begin(), bytes.end());
    return cv::imdecode(buffer, cv::IMREAD_COLOR);
}

class MainWindow final : public QMainWindow {
public:
    MainWindow() {
        setWindowTitle(QStringLiteral("番石榴表皮缺陷检测系统 - C++ / Qt"));
        resize(1180, 760);
        auto* central = new QWidget(this);
        auto* root = new QVBoxLayout(central);
        auto* toolbar = new QHBoxLayout();
        auto* openImage = new QPushButton(QStringLiteral("打开图片"));
        auto* openModel = new QPushButton(QStringLiteral("加载 ONNX 模型"));
        auto* run = new QPushButton(QStringLiteral("开始检测"));
        confidence_ = new QDoubleSpinBox();
        confidence_->setRange(0.01, 0.99);
        confidence_->setSingleStep(0.05);
        confidence_->setDecimals(2);
        confidence_->setPrefix(QStringLiteral("置信度 "));
        iou_ = new QDoubleSpinBox();
        iou_->setRange(0.10, 0.90);
        iou_->setSingleStep(0.05);
        iou_->setDecimals(2);
        iou_->setPrefix(QStringLiteral("NMS "));
        preprocess_ = new QCheckBox(QStringLiteral("图像增强"));
        preprocess_->setChecked(true);
        colorCorrection_ = new QCheckBox(QStringLiteral("颜色校正"));
        colorCorrection_->setChecked(true);
        suppressHighlights_ = new QCheckBox(QStringLiteral("抑制高光"));
        provider_ = new QComboBox();
        provider_->addItem(QStringLiteral("CPU 推理"), QStringLiteral("cpu"));
        provider_->addItem(QStringLiteral("NVIDIA GPU（CUDA）"), QStringLiteral("cuda"));
        toolbar->addWidget(openImage);
        toolbar->addWidget(openModel);
        toolbar->addWidget(run);
        toolbar->addWidget(confidence_);
        toolbar->addWidget(iou_);
        toolbar->addWidget(preprocess_);
        toolbar->addWidget(colorCorrection_);
        toolbar->addWidget(suppressHighlights_);
        toolbar->addWidget(new QLabel(QStringLiteral("运行设备：")));
        toolbar->addWidget(provider_);
        toolbar->addStretch(1);
        root->addLayout(toolbar);
        QSettings saved(QStringLiteral("SXX"), QStringLiteral("GuavaDefectInspector"));
        confidence_->setValue(saved.value(QStringLiteral("confidence"), 0.25).toDouble());
        iou_->setValue(saved.value(QStringLiteral("nms_iou"), 0.45).toDouble());
        preprocess_->setChecked(saved.value(QStringLiteral("preprocess"), true).toBool());
        colorCorrection_->setChecked(saved.value(QStringLiteral("color_correction"), true).toBool());
        suppressHighlights_->setChecked(saved.value(QStringLiteral("suppress_highlights"), false).toBool());

        image_ = new QLabel(QStringLiteral("先加载 ONNX 模型，再打开图片并开始检测。"));
        image_->setAlignment(Qt::AlignCenter);
        image_->setMinimumSize(600, 420);
        image_->setStyleSheet("QLabel{background:#f4f6f8;border:1px solid #d6dce3;color:#657181;}");
        root->addWidget(image_, 1);
        status_ = new QTextEdit();
        status_->setReadOnly(true);
        status_->setMaximumHeight(190);
        status_->setPlainText(QStringLiteral("当前阶段：单张 YOLOv8-Seg ONNX 推理。CPU 为基础运行方式，CUDA 需要 GPU 版 ONNX Runtime。"));
        root->addWidget(status_);
        setCentralWidget(central);

        connect(openImage, &QPushButton::clicked, this, [this] { chooseImage(); });
        connect(openModel, &QPushButton::clicked, this, [this] { chooseModel(); });
        connect(run, &QPushButton::clicked, this, [this] { runInference(); });
    }

private:
    void chooseImage() {
        const auto path = QFileDialog::getOpenFileName(this, QStringLiteral("选择检测图片"), QString(),
            QStringLiteral("图像文件 (*.jpg *.jpeg *.png *.bmp *.tif *.tiff *.webp)"));
        if (path.isEmpty()) return;
        imagePath_ = path;
        cv::Mat bgr = readImageUnicode(path);
        if (bgr.empty()) {
            QMessageBox::warning(this, QStringLiteral("图片读取失败"), QStringLiteral("OpenCV 无法读取该图片。"));
            return;
        }
        showMat(bgr);
        status_->append(QStringLiteral("已载入：") + QFileInfo(path).fileName()
                        + QStringLiteral("（%1 × %2）").arg(bgr.cols).arg(bgr.rows));
    }

    void chooseModel() {
        const auto path = QFileDialog::getOpenFileName(this, QStringLiteral("选择 ONNX 模型"), QString(),
            QStringLiteral("ONNX 模型 (*.onnx)"));
        if (path.isEmpty()) return;
        try {
            const auto device = provider_->currentData().toString() == "cuda"
                ? OnnxSession::Provider::Cuda : OnnxSession::Provider::Cpu;
            if (!session_) session_ = std::make_unique<OnnxSession>();
            session_->load(path.toStdWString(), device);
            modelPath_ = path;
            loadClassNames(path);
            status_->append(QStringLiteral("\n模型：") + QFileInfo(path).fileName());
            for (const auto& line : session_->describe()) status_->append(QString::fromStdString(line));
            status_->append(QStringLiteral("类别数：%1").arg(classNames_.size()));
        } catch (const std::exception& ex) {
            QMessageBox::critical(this, QStringLiteral("ONNX 模型加载失败"), QString::fromLocal8Bit(ex.what()));
            status_->append(QStringLiteral("加载失败：") + QString::fromLocal8Bit(ex.what()));
        }
    }

    void loadClassNames(const QString& modelPath) {
        classNames_.clear();
        const QString sidecar = modelPath + QStringLiteral(".json");
        QFile file(sidecar);
        if (!file.open(QIODevice::ReadOnly)) {
            status_->append(QStringLiteral("未找到模型类别配置文件：") + sidecar
                            + QStringLiteral("。推理仍可运行，但结果将显示 class_ID。"));
            return;
        }
        const auto doc = QJsonDocument::fromJson(file.readAll());
        const auto names = doc.object().value(QStringLiteral("names")).toObject();
        for (int i = 0; i < names.size(); ++i) {
            const QString key = QString::number(i);
            if (names.contains(key)) classNames_.push_back(names.value(key).toString().toStdString());
        }
    }

    void runInference() {
        if (!session_ || !session_->isLoaded()) {
            QMessageBox::information(this, QStringLiteral("提示"), QStringLiteral("请先加载 ONNX 模型。"));
            return;
        }
        if (imagePath_.isEmpty()) {
            QMessageBox::information(this, QStringLiteral("提示"), QStringLiteral("请先打开一张图片。"));
            return;
        }
        try {
            cv::Mat bgr = readImageUnicode(imagePath_);
            QSettings saved(QStringLiteral("SXX"), QStringLiteral("GuavaDefectInspector"));
            saved.setValue(QStringLiteral("confidence"), confidence_->value());
            saved.setValue(QStringLiteral("nms_iou"), iou_->value());
            saved.setValue(QStringLiteral("preprocess"), preprocess_->isChecked());
            saved.setValue(QStringLiteral("color_correction"), colorCorrection_->isChecked());
            saved.setValue(QStringLiteral("suppress_highlights"), suppressHighlights_->isChecked());
            const auto result = session_->predict(bgr, static_cast<float>(confidence_->value()),
                static_cast<float>(iou_->value()), classNames_, preprocess_->isChecked(),
                colorCorrection_->isChecked(), suppressHighlights_->isChecked());
            showMat(result.annotated);
            status_->append(QStringLiteral("检测完成：%1 个实例").arg(result.detections.size()));
            for (const auto& detection : result.detections) {
                const QString name = detection.classId >= 0 && detection.classId < static_cast<int>(classNames_.size())
                    ? QString::fromStdString(classNames_[static_cast<size_t>(detection.classId)])
                    : QStringLiteral("class_%1").arg(detection.classId);
                status_->append(QStringLiteral("%1  置信度 %2  掩膜像素 %3")
                    .arg(name).arg(detection.confidence, 0, 'f', 3)
                    .arg(cv::countNonZero(detection.mask)));
            }
            if (result.fruitArea > 0) {
                status_->append(QStringLiteral("果体面积：%1 px").arg(result.fruitArea));
                status_->append(QStringLiteral("缺陷面积：%1 px").arg(cv::countNonZero(result.defectMask)));
                status_->append(QStringLiteral("缺陷占比：%1%  加权占比：%2%")
                    .arg(result.rawDefectPercent, 0, 'f', 3)
                    .arg(result.weightedDefectPercent, 0, 'f', 3));
                status_->append(QStringLiteral("品质等级：") + QString::fromStdString(result.gradeName));
                const std::map<std::string, QString> display = {
                    {"black_spot", QStringLiteral("黑斑")},
                    {"disease_spot", QStringLiteral("病斑/炭疽")},
                    {"scab", QStringLiteral("疮痂病")},
                    {"sunburn", QStringLiteral("日烧")},
                    {"blossom_end_rot", QStringLiteral("花柱端腐病")}
                };
                for (const auto& item : result.defectAreaByClass) {
                    status_->append(display.at(item.first) + QStringLiteral("：%1 px").arg(item.second));
                }
            }
            for (const auto& warning : result.warnings)
                status_->append(QStringLiteral("注意：") + QString::fromStdString(warning));
            if (result.detections.empty())
                status_->append(QStringLiteral("未检出模型目标；如果仍能看到果体面积，说明使用了传统视觉兜底，请人工复核。"));
        } catch (const std::exception& ex) {
            QMessageBox::critical(this, QStringLiteral("检测失败"), QString::fromLocal8Bit(ex.what()));
            status_->append(QStringLiteral("推理错误：") + QString::fromLocal8Bit(ex.what()));
        }
    }

    void showMat(const cv::Mat& bgr) {
        cv::Mat rgb;
        cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
        QImage qimage(rgb.data, rgb.cols, rgb.rows, static_cast<int>(rgb.step), QImage::Format_RGB888);
        image_->setPixmap(QPixmap::fromImage(qimage.copy()).scaled(
            image_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    }

    QLabel* image_ = nullptr;
    QTextEdit* status_ = nullptr;
    QComboBox* provider_ = nullptr;
    QDoubleSpinBox* confidence_ = nullptr;
    QDoubleSpinBox* iou_ = nullptr;
    QCheckBox* preprocess_ = nullptr;
    QCheckBox* colorCorrection_ = nullptr;
    QCheckBox* suppressHighlights_ = nullptr;
    QString imagePath_;
    QString modelPath_;
    std::vector<std::string> classNames_;
    std::unique_ptr<OnnxSession> session_;
};

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    MainWindow window;
    window.show();
    return app.exec();
}
