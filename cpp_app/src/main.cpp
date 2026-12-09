#include "onnx_session.h"
#include <QApplication>
#include <QComboBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPixmap>
#include <QPushButton>
#include <QTextEdit>
#include <QVBoxLayout>
#include <QWidget>
#include <exception>
#include <memory>

class MainWindow final : public QMainWindow {
public:
    MainWindow() {
        setWindowTitle(QStringLiteral("Guava Defect Inspector - C++ / Qt"));
        resize(1180, 760);
        auto* central = new QWidget(this);
        auto* root = new QVBoxLayout(central);
        auto* toolbar = new QHBoxLayout();
        auto* openImage = new QPushButton(QStringLiteral("打开图片"));
        auto* openModel = new QPushButton(QStringLiteral("加载 ONNX 模型"));
        provider_ = new QComboBox();
        provider_->addItem(QStringLiteral("CPU 推理"), QStringLiteral("cpu"));
        provider_->addItem(QStringLiteral("NVIDIA GPU（需 CUDA 版运行时）"), QStringLiteral("cuda"));
        toolbar->addWidget(openImage); toolbar->addWidget(openModel);
        toolbar->addWidget(new QLabel(QStringLiteral("运行设备：")));
        toolbar->addWidget(provider_); toolbar->addStretch(1); root->addLayout(toolbar);
        image_ = new QLabel(QStringLiteral("请打开图片。当前阶段用于验证 C++ 图像窗口与 ONNX 模型加载。"));
        image_->setAlignment(Qt::AlignCenter); image_->setMinimumSize(600, 420);
        image_->setStyleSheet("QLabel{background:#f4f6f8;border:1px solid #d6dce3;color:#657181;}");
        root->addWidget(image_, 1);
        status_ = new QTextEdit(); status_->setReadOnly(true); status_->setMaximumHeight(170);
        status_->setPlainText(QStringLiteral("迁移阶段 1：Qt 窗口与 ONNX Runtime 模型加载接口。\\n"
            "YOLOv8-Seg 掩膜解码、面积计算和品质分级尚未迁移；完整功能仍由旧版 Python 程序提供。"));
        root->addWidget(status_); setCentralWidget(central);
        connect(openImage, &QPushButton::clicked, this, [this] { chooseImage(); });
        connect(openModel, &QPushButton::clicked, this, [this] { chooseModel(); });
    }
private:
    void chooseImage() {
        const auto path = QFileDialog::getOpenFileName(this, QStringLiteral("选择检测图片"), QString(),
            QStringLiteral("图像文件 (*.jpg *.jpeg *.png *.bmp *.tif *.tiff *.webp)"));
        if (path.isEmpty()) return;
        QPixmap pixmap(path);
        if (pixmap.isNull()) { QMessageBox::warning(this, QStringLiteral("图片读取失败"), QStringLiteral("无法读取该图片文件。")); return; }
        image_->setPixmap(pixmap.scaled(image_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
        status_->append(QStringLiteral("已载入图片：") + QFileInfo(path).fileName());
    }
    void chooseModel() {
        const auto path = QFileDialog::getOpenFileName(this, QStringLiteral("选择 ONNX 模型"), QString(),
            QStringLiteral("ONNX 模型 (*.onnx)"));
        if (path.isEmpty()) return;
        try {
            const auto device = provider_->currentData().toString() == "cuda" ? OnnxSession::Provider::Cuda : OnnxSession::Provider::Cpu;
            if (!session_) session_ = std::make_unique<OnnxSession>();
            session_->load(path.toStdWString(), device);
            status_->append(QStringLiteral("\\n模型：") + QFileInfo(path).fileName());
            for (const auto& line : session_->describe()) status_->append(QString::fromStdString(line));
        } catch (const std::exception& ex) {
            QMessageBox::critical(this, QStringLiteral("ONNX 模型加载失败"), QString::fromLocal8Bit(ex.what()));
            status_->append(QStringLiteral("加载失败：") + QString::fromLocal8Bit(ex.what()));
        }
    }
    QLabel* image_ = nullptr;
    QTextEdit* status_ = nullptr;
    QComboBox* provider_ = nullptr;
    std::unique_ptr<OnnxSession> session_;
};

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    MainWindow window; window.show();
    return app.exec();
}
