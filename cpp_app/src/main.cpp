#include "onnx_session.h"

#include <QApplication>
#include <QAbstractItemView>
#include <QCloseEvent>
#include <QDirIterator>
#include <QJsonDocument>
#include <QJsonObject>
#include <QListWidgetItem>
#include <QList>
#include <QPixmap>
#include <QResizeEvent>
#include <QTableWidgetItem>
#include <QTextCursor>
#include <QStringList>
#include <QComboBox>
#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QImage>
#include <QInputDialog>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QProcess>
#include <QProcessEnvironment>
#include <QLineEdit>
#include <QRegularExpression>
#include <QPointer>
#include <QPushButton>
#include <QProgressBar>
#include <QScrollArea>
#include <QSettings>
#include <QSpinBox>
#include <QSplitter>
#include <QTableWidget>
#include <QTextEdit>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>
#include <QDialog>
#include <QDialogButtonBox>
#include <QListWidget>
#include <QCheckBox>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <memory>
#include <vector>
#include <map>
#include <exception>
#include <stdexcept>

namespace {
const QStringList IMAGE_FILTERS = {"*.jpg", "*.jpeg", "*.png", "*.bmp", "*.tif", "*.tiff", "*.webp"};

cv::Mat readImageUnicode(const QString& path) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) return {};
    const QByteArray bytes = file.readAll();
    std::vector<uchar> buffer(bytes.begin(), bytes.end());
    return cv::imdecode(buffer, cv::IMREAD_COLOR);
}

bool writeImageUnicode(const QString& path, const cv::Mat& image) {
    if (image.empty()) return false;
    std::vector<uchar> bytes;
    const QString suffix = QFileInfo(path).suffix().toLower();
    const std::string ext = suffix.isEmpty() ? ".jpg" : ("." + suffix.toStdString());
    if (!cv::imencode(ext, image, bytes)) return false;
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly)) return false;
    return file.write(reinterpret_cast<const char*>(bytes.data()), static_cast<qint64>(bytes.size())) ==
           static_cast<qint64>(bytes.size());
}

QString csvCell(const QString& value) {
    QString escaped = value;
    escaped.replace("\"", "\"\"");
    return "\"" + escaped + "\"";
}

QString displayClass(const std::string& key) {
    static const std::map<std::string, QString> names = {
        {"black_spot", QStringLiteral("黑斑")},
        {"disease_spot", QStringLiteral("病斑/炭疽")},
        {"scab", QStringLiteral("疮痂病")},
        {"sunburn", QStringLiteral("日烧")},
        {"blossom_end_rot", QStringLiteral("花柱端腐病")}
    };
    const auto it = names.find(key);
    return it == names.end() ? QString::fromStdString(key) : it->second;
}
}

struct SavedResult {
    QString path;
    SegmentationResult result;
    QString annotatedPath;
};

class MainWindow final : public QMainWindow {
public:
    MainWindow() {
        setWindowTitle(QStringLiteral("番石榴表皮缺陷检测系统"));
        resize(1380, 860);
        appDir_ = QCoreApplication::applicationDirPath();
        dataDir_ = appDir_ + "/data";
        outputDir_ = dataDir_ + "/output";
        QDir().mkpath(outputDir_ + "/annotated");
        QDir().mkpath(dataDir_ + "/captures");
        QDir().mkpath(dataDir_ + "/models");
        settings_ = std::make_unique<QSettings>(dataDir_ + "/app.ini", QSettings::IniFormat);
        buildUi();
        restoreSettings();
        cameraTimer_.setInterval(40);
        connect(&cameraTimer_, &QTimer::timeout, this, [this] { updateCameraFrame(); });
    }

    ~MainWindow() override {
        cameraTimer_.stop();
        if (camera_.isOpened()) camera_.release();
    }

private:
    void buildUi() {
        auto* central = new QWidget(this);
        auto* root = new QVBoxLayout(central);
        auto* toolbar = new QHBoxLayout();
        auto* addFiles = new QPushButton(QStringLiteral("添加图片"));
        auto* addFolder = new QPushButton(QStringLiteral("添加文件夹"));
        auto* loadModel = new QPushButton(QStringLiteral("加载 ONNX 模型"));
        auto* detect = new QPushButton(QStringLiteral("开始批量检测"));
        auto* cameraToggle = new QPushButton(QStringLiteral("打开摄像头"));
        auto* capture = new QPushButton(QStringLiteral("拍照加入队列"));
        auto* report = new QPushButton(QStringLiteral("导出 CSV 报告"));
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
        provider_->addItem(QStringLiteral("NVIDIA GPU（DirectML）"), QStringLiteral("dml"));
        const QList<QWidget*> toolbarControls = {addFiles, addFolder, loadModel, detect,
            cameraToggle, capture, report, confidence_, iou_, preprocess_,
            colorCorrection_, suppressHighlights_, provider_};
        for (QWidget* w : toolbarControls) toolbar->addWidget(w);
        toolbar->addStretch(1);
        root->addLayout(toolbar);

        auto* tools = new QHBoxLayout();
        auto* convert = new QPushButton(QStringLiteral("数据集转换"));
        auto* train = new QPushButton(QStringLiteral("训练模型"));
        auto* evaluate = new QPushButton(QStringLiteral("模型评估"));
        auto* exportOnnx = new QPushButton(QStringLiteral("导出 ONNX"));
        auto* legacy = new QPushButton(QStringLiteral("完整功能工作台"));
        auto* exportImages = new QPushButton(QStringLiteral("导出标注图"));
        auto* clear = new QPushButton(QStringLiteral("清空队列"));
        tools->addWidget(convert); tools->addWidget(train); tools->addWidget(evaluate);
        legacy->setToolTip(QStringLiteral("打开原有 Python 完整工作台，保留原版检测设置、分级规则、训练与数据管理功能。"));
        tools->addWidget(exportOnnx); tools->addWidget(legacy); tools->addWidget(exportImages); tools->addWidget(clear); tools->addStretch(1);
        root->addLayout(tools);

        auto* split = new QSplitter(Qt::Horizontal, central);
        queue_ = new QListWidget(split);
        queue_->setMinimumWidth(260);
        auto* right = new QWidget(split);
        auto* rightLayout = new QVBoxLayout(right);
        auto* previews = new QSplitter(Qt::Horizontal, right);
        originalView_ = new QLabel(QStringLiteral("原始图像"));
        annotatedView_ = new QLabel(QStringLiteral("检测标注图"));
        for (QLabel* label : {originalView_, annotatedView_}) {
            label->setAlignment(Qt::AlignCenter);
            label->setMinimumSize(320, 250);
            label->setStyleSheet("QLabel{background:#f4f6f8;border:1px solid #d6dce3;color:#657181;}");
        }
        previews->addWidget(originalView_);
        previews->addWidget(annotatedView_);
        rightLayout->addWidget(previews, 3);

        table_ = new QTableWidget(0, 7, right);
        table_->setHorizontalHeaderLabels({QStringLiteral("文件名"), QStringLiteral("检测模式"),
            QStringLiteral("果皮面积(px)"), QStringLiteral("缺陷面积(px)"),
            QStringLiteral("缺陷占比(%)"), QStringLiteral("加权占比(%)"), QStringLiteral("品质等级")});
        table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        table_->setSelectionBehavior(QAbstractItemView::SelectRows);
        table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
        rightLayout->addWidget(table_, 2);
        split->addWidget(queue_);
        split->addWidget(right);
        split->setStretchFactor(1, 1);
        root->addWidget(split, 1);

        progress_ = new QProgressBar();
        progress_->setRange(0, 100);
        root->addWidget(progress_);
        log_ = new QTextEdit();
        log_->setReadOnly(true);
        log_->setMaximumHeight(110);
        root->addWidget(log_);
        setCentralWidget(central);

        connect(addFiles, &QPushButton::clicked, this, [this] { addImages(); });
        connect(addFolder, &QPushButton::clicked, this, [this] { addFolderImages(); });
        connect(loadModel, &QPushButton::clicked, this, [this] { chooseModel(); });
        connect(detect, &QPushButton::clicked, this, [this] { startBatch(); });
        connect(cameraToggle, &QPushButton::clicked, this, [this, cameraToggle] { toggleCamera(cameraToggle); });
        connect(capture, &QPushButton::clicked, this, [this] { captureFrame(); });
        connect(report, &QPushButton::clicked, this, [this] { exportCsv(); });
        connect(convert, &QPushButton::clicked, this, [this] { openConversion(); });
        connect(train, &QPushButton::clicked, this, [this] { openTraining(); });
        connect(evaluate, &QPushButton::clicked, this, [this] { openEvaluation(); });
        connect(exportOnnx, &QPushButton::clicked, this, [this] { openExport(); });
        connect(legacy, &QPushButton::clicked, this, [this] { runHelper({"gui"}, QStringLiteral("原版完整功能工作台")); });
        connect(exportImages, &QPushButton::clicked, this, [this] { exportAnnotatedImages(); });
        connect(clear, &QPushButton::clicked, this, [this] {
            if (batchRunning_) return;
            queue_->clear(); results_.clear(); table_->setRowCount(0); progress_->setValue(0);
        });
        connect(queue_, &QListWidget::currentRowChanged, this, [this](int row) {
            if (row < 0) return;
            const int resultIndex = queue_->item(row)->data(Qt::UserRole + 1).toInt();
            if (resultIndex >= 0 && resultIndex < static_cast<int>(results_.size()))
                showResult(results_[static_cast<size_t>(resultIndex)]);
            else
                showOriginal(queue_->item(row)->data(Qt::UserRole).toString());
        });
        log_->append(QStringLiteral("数据、模型缓存、训练输出和检测结果默认保存在软件目录 data 文件夹。"));
    }

    void restoreSettings() {
        confidence_->setValue(settings_->value("confidence", 0.25).toDouble());
        iou_->setValue(settings_->value("nms_iou", 0.45).toDouble());
        preprocess_->setChecked(settings_->value("preprocess", true).toBool());
        colorCorrection_->setChecked(settings_->value("color_correction", true).toBool());
        suppressHighlights_->setChecked(settings_->value("suppress_highlights", false).toBool());
        modelPath_ = settings_->value("model_path").toString();
    }

    void saveSettings() {
        settings_->setValue("confidence", confidence_->value());
        settings_->setValue("nms_iou", iou_->value());
        settings_->setValue("preprocess", preprocess_->isChecked());
        settings_->setValue("color_correction", colorCorrection_->isChecked());
        settings_->setValue("suppress_highlights", suppressHighlights_->isChecked());
        settings_->setValue("model_path", modelPath_);
        settings_->sync();
    }

    void addImages() {
        const QStringList paths = QFileDialog::getOpenFileNames(this, QStringLiteral("选择检测图片"),
            QString(), QStringLiteral("图像文件 (*.jpg *.jpeg *.png *.bmp *.tif *.tiff *.webp)"));
        addPaths(paths);
    }

    void addFolderImages() {
        const QString folder = QFileDialog::getExistingDirectory(this, QStringLiteral("选择图片文件夹"));
        if (folder.isEmpty()) return;
        QStringList paths;
        QDirIterator it(folder, IMAGE_FILTERS, QDir::Files, QDirIterator::Subdirectories);
        while (it.hasNext()) paths.push_back(it.next());
        addPaths(paths);
    }

    void addPaths(QStringList paths) {
        paths.removeDuplicates();
        for (const QString& path : paths) {
            if (path.isEmpty()) continue;
            bool exists = false;
            for (int i = 0; i < queue_->count(); ++i)
                if (queue_->item(i)->data(Qt::UserRole).toString() == path) { exists = true; break; }
            if (exists) continue;
            auto* item = new QListWidgetItem(QFileInfo(path).fileName(), queue_);
            item->setToolTip(path);
            item->setData(Qt::UserRole, path);
            item->setData(Qt::UserRole + 1, -1);
        }
        log_->append(QStringLiteral("队列图片数量：%1").arg(queue_->count()));
    }

    void showOriginal(const QString& path) {
        const cv::Mat image = readImageUnicode(path);
        if (!image.empty()) showMat(originalView_, image);
    }

    void chooseModel() {
        const QString path = QFileDialog::getOpenFileName(this, QStringLiteral("选择 ONNX 模型"),
            modelPath_, QStringLiteral("ONNX 模型 (*.onnx)"));
        if (path.isEmpty()) return;
        try {
            const auto provider = provider_->currentData().toString() == "dml"
                ? OnnxSession::Provider::DirectML : OnnxSession::Provider::Cpu;
            auto candidate = std::make_unique<OnnxSession>();
            candidate->load(path.toStdWString(), provider);
            session_ = std::move(candidate);
            modelPath_ = path;
            loadClassNames(path);
            saveSettings();
            log_->append(QStringLiteral("模型已加载：") + path);
            for (const auto& line : session_->describe()) log_->append(QString::fromStdString(line));
            log_->append(QStringLiteral("类别数：%1").arg(classNames_.size()));
        } catch (const std::exception& ex) {
            QMessageBox::critical(this, QStringLiteral("模型加载失败"), QString::fromLocal8Bit(ex.what()));
            log_->append(QStringLiteral("加载失败：") + QString::fromLocal8Bit(ex.what()));
        }
    }

    void loadClassNames(const QString& modelPath) {
        classNames_.clear();
        QFile file(modelPath + QStringLiteral(".json"));
        if (!file.open(QIODevice::ReadOnly)) {
            log_->append(QStringLiteral("未找到模型类别配置文件（模型旁需放置 .onnx.json）。"));
            return;
        }
        const auto doc = QJsonDocument::fromJson(file.readAll());
        const auto names = doc.object().value(QStringLiteral("names")).toObject();
        for (int i = 0; i < names.size(); ++i) {
            const QString key = QString::number(i);
            if (names.contains(key)) classNames_.push_back(names.value(key).toString().toStdString());
        }
    }

    void startBatch() {
        if (!session_ || !session_->isLoaded()) {
            QMessageBox::information(this, QStringLiteral("提示"), QStringLiteral("请先加载 ONNX 模型。"));
            return;
        }
        if (queue_->count() == 0) {
            QMessageBox::information(this, QStringLiteral("提示"), QStringLiteral("请先添加图片或文件夹。"));
            return;
        }
        if (batchRunning_) return;
        saveSettings();
        batchRunning_ = true;
        batchIndex_ = 0;
        batchErrors_ = 0;
        progress_->setRange(0, queue_->count());
        progress_->setValue(0);
        log_->append(QStringLiteral("开始批量检测，共 %1 张。").arg(queue_->count()));
        QTimer::singleShot(0, this, [this] { processNext(); });
    }

    void processNext() {
        if (!batchRunning_) return;
        if (batchIndex_ >= queue_->count()) {
            batchRunning_ = false;
            log_->append(QStringLiteral("批量检测结束：成功 %1，失败 %2。")
                .arg(results_.size()).arg(batchErrors_));
            return;
        }
        const QString path = queue_->item(batchIndex_)->data(Qt::UserRole).toString();
        if (!runOne(path)) ++batchErrors_;
        ++batchIndex_;
        progress_->setValue(batchIndex_);
        QTimer::singleShot(0, this, [this] { processNext(); });
    }

    bool runOne(const QString& path) {
        try {
            const cv::Mat bgr = readImageUnicode(path);
            if (bgr.empty()) throw std::runtime_error("无法读取图像");
            const auto result = session_->predict(bgr, static_cast<float>(confidence_->value()),
                static_cast<float>(iou_->value()), classNames_, preprocess_->isChecked(),
                colorCorrection_->isChecked(), suppressHighlights_->isChecked());
            const QString base = QFileInfo(path).completeBaseName();
            const QString output = outputDir_ + "/annotated/" + base + "_" +
                QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz") + ".jpg";
            if (!writeImageUnicode(output, result.annotated))
                throw std::runtime_error("标注图保存失败");
            SavedResult saved{path, result, output};
            results_.push_back(saved);
            if (batchIndex_ >= 0 && batchIndex_ < queue_->count())
                queue_->item(batchIndex_)->setData(Qt::UserRole + 1, static_cast<int>(results_.size()) - 1);
            appendResultRow(saved);
            showResult(saved);
            log_->append(QStringLiteral("完成：%1 | %2 | 缺陷占比 %3%")
                .arg(QFileInfo(path).fileName(), QString::fromStdString(result.gradeName))
                .arg(result.rawDefectPercent, 0, 'f', 3));
            for (const auto& warning : result.warnings)
                log_->append(QStringLiteral("注意：") + QString::fromStdString(warning));
            return true;
        } catch (const std::exception& ex) {
            log_->append(QStringLiteral("检测失败：%1 | %2")
                .arg(QFileInfo(path).fileName(), QString::fromLocal8Bit(ex.what())));
            return false;
        }
    }

    void appendResultRow(const SavedResult& saved) {
        const auto& r = saved.result;
        const int row = table_->rowCount();
        table_->insertRow(row);
        const QStringList values = {
            QFileInfo(saved.path).fileName(), QStringLiteral("YOLOv8-Seg ONNX"),
            QString::number(r.fruitArea), QString::number(cv::countNonZero(r.defectMask)),
            QString::number(r.rawDefectPercent, 'f', 4),
            QString::number(r.weightedDefectPercent, 'f', 4),
            QString::fromStdString(r.gradeName)
        };
        for (int col = 0; col < values.size(); ++col)
            table_->setItem(row, col, new QTableWidgetItem(values[col]));
        table_->selectRow(row);
    }

    void showResult(const SavedResult& saved) {
        const cv::Mat original = readImageUnicode(saved.path);
        if (!original.empty()) showMat(originalView_, original);
        showMat(annotatedView_, saved.result.annotated);
    }

    void showMat(QLabel* label, const cv::Mat& bgr) {
        if (bgr.empty()) return;
        cv::Mat rgb;
        cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
        QImage image(rgb.data, rgb.cols, rgb.rows, static_cast<int>(rgb.step), QImage::Format_RGB888);
        label->setPixmap(QPixmap::fromImage(image.copy()).scaled(
            label->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
    }

    void exportCsv() {
        if (results_.empty()) {
            QMessageBox::information(this, QStringLiteral("提示"), QStringLiteral("当前没有可导出的检测结果。"));
            return;
        }
        const QString defaultPath = outputDir_ + "/番石榴缺陷检测报告_" +
            QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss") + ".csv";
        const QString path = QFileDialog::getSaveFileName(this, QStringLiteral("导出检测报告"),
            defaultPath, QStringLiteral("CSV 文件 (*.csv)"));
        if (path.isEmpty()) return;
        const QString relativeReport = QDir(dataDir_).relativeFilePath(path);
        if (relativeReport == ".." || relativeReport.startsWith("../") || QDir::isAbsolutePath(relativeReport)) {
            QMessageBox::warning(this, QStringLiteral("保存位置限制"),
                QStringLiteral("检测报告必须保存在软件目录 data 文件夹内。"));
            return;
        }
        QStringList lines;
        QStringList header = {QStringLiteral("文件名"), QStringLiteral("检测模式"),
            QStringLiteral("果皮面积_px"), QStringLiteral("缺陷总面积_px"),
            QStringLiteral("缺陷面积占比_%"), QStringLiteral("加权缺陷占比_%"), QStringLiteral("品质等级")};
        for (const auto& item : std::map<std::string, QString>{
            {"black_spot", QStringLiteral("黑斑")}, {"disease_spot", QStringLiteral("病斑")}, {"scab", QStringLiteral("疮痂病")},
            {"sunburn", QStringLiteral("日烧")}, {"blossom_end_rot", QStringLiteral("花柱端腐病")}}) {
            header << item.second + QStringLiteral("面积_px")
                   << item.second + QStringLiteral("占果皮_%")
                   << item.second + QStringLiteral("置信度");
        }
        lines << header.join(",");
        for (const auto& saved : results_) {
            const auto& r = saved.result;
            QStringList row = {QFileInfo(saved.path).fileName(), QStringLiteral("YOLOv8-Seg ONNX"),
                QString::number(r.fruitArea), QString::number(cv::countNonZero(r.defectMask)),
                QString::number(r.rawDefectPercent, 'f', 4),
                QString::number(r.weightedDefectPercent, 'f', 4), QString::fromStdString(r.gradeName)};
            std::map<std::string, double> confidenceByClass;
            for (const auto& detection : r.detections)
                confidenceByClass[detection.canonicalClass] = std::max(confidenceByClass[detection.canonicalClass], static_cast<double>(detection.confidence));
            for (const auto& item : std::map<std::string, QString>{
                {"black_spot", QStringLiteral("黑斑")}, {"disease_spot", QStringLiteral("病斑")}, {"scab", QStringLiteral("疮痂病")},
                {"sunburn", QStringLiteral("日烧")}, {"blossom_end_rot", QStringLiteral("花柱端腐病")}}) {
                const int area = r.defectAreaByClass.count(item.first) ? r.defectAreaByClass.at(item.first) : 0;
                row << QString::number(area)
                    << QString::number(r.fruitArea > 0 ? area * 100.0 / r.fruitArea : 0.0, 'f', 4)
                    << QString::number(confidenceByClass[item.first], 'f', 4);
            }
            for (QString& cell : row) cell = csvCell(cell);
            lines << row.join(",");
        }
        QFile file(path);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            QMessageBox::critical(this, QStringLiteral("导出失败"), QStringLiteral("无法写入 CSV 文件。"));
            return;
        }
        file.write(QByteArray::fromHex("efbbbf"));
        file.write(lines.join("\r\n").toUtf8());
        log_->append(QStringLiteral("CSV 报告已导出：") + path);
    }

    void exportAnnotatedImages() {
        if (results_.empty()) {
            QMessageBox::information(this, QStringLiteral("提示"), QStringLiteral("当前没有可导出的标注图。"));
            return;
        }
        const QString folder = QFileDialog::getExistingDirectory(this, QStringLiteral("选择标注图导出目录"), outputDir_);
        if (folder.isEmpty()) return;
        const QString relativeFolder = QDir(dataDir_).relativeFilePath(folder);
        if (relativeFolder == ".." || relativeFolder.startsWith("../") || QDir::isAbsolutePath(relativeFolder)) {
            QMessageBox::warning(this, QStringLiteral("保存位置限制"),
                QStringLiteral("标注图只能导出到软件目录 data 文件夹内。"));
            return;
        }
        int copied = 0;
        for (const auto& item : results_) {
            const QString name = QFileInfo(item.annotatedPath).fileName();
            if (QFile::copy(item.annotatedPath, folder + "/" + name)) ++copied;
        }
        QMessageBox::information(this, QStringLiteral("导出完成"), QStringLiteral("已导出 %1 张标注图。").arg(copied));
    }

    void toggleCamera(QPushButton* button) {
        if (camera_.isOpened()) {
            cameraTimer_.stop();
            camera_.release();
            button->setText(QStringLiteral("打开摄像头"));
            log_->append(QStringLiteral("摄像头已关闭。"));
            return;
        }
        if (!camera_.open(0, cv::CAP_DSHOW)) {
            QMessageBox::warning(this, QStringLiteral("摄像头"), QStringLiteral("无法打开默认摄像头，请检查设备连接。"));
            return;
        }
        camera_.set(cv::CAP_PROP_FRAME_WIDTH, 1280);
        camera_.set(cv::CAP_PROP_FRAME_HEIGHT, 720);
        button->setText(QStringLiteral("关闭摄像头"));
        cameraTimer_.start();
        log_->append(QStringLiteral("摄像头已启动，点击“拍照加入队列”可保存并检测。"));
    }

    void updateCameraFrame() {
        if (!camera_.isOpened()) return;
        cv::Mat frame;
        if (camera_.read(frame) && !frame.empty()) {
            cameraFrame_ = frame;
            showMat(originalView_, frame);
        }
    }

    void captureFrame() {
        if (cameraFrame_.empty()) {
            QMessageBox::information(this, QStringLiteral("摄像头"), QStringLiteral("请先打开摄像头并等待画面。"));
            return;
        }
        const QString path = dataDir_ + "/captures/capture_" +
            QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss_zzz") + ".jpg";
        if (!writeImageUnicode(path, cameraFrame_)) {
            QMessageBox::warning(this, QStringLiteral("拍照失败"), QStringLiteral("无法保存当前画面。"));
            return;
        }
        addPaths({path});
        log_->append(QStringLiteral("摄像头图像已保存：") + path);
    }

    QString helperPath() const {
        return appDir_ + "/tools/SXXTools.exe";
    }

    bool runHelper(const QStringList& args, const QString& title, const QProcessEnvironment& environment = QProcessEnvironment::systemEnvironment()) {
        if (helperProcess_ && helperProcess_->state() != QProcess::NotRunning) {
            QMessageBox::information(this, QStringLiteral("任务正在运行"),
                QStringLiteral("已有训练、转换或评估任务在运行，请等待当前任务结束。"));
            return false;
        }
        const QString executable = helperPath();
        if (!QFile::exists(executable)) {
            QMessageBox::critical(this, QStringLiteral("功能组件缺失"),
                QStringLiteral("未找到 Python 功能组件：\\n%1\\n请使用完整安装包，不要只复制主程序 EXE。").arg(executable));
            return false;
        }
        auto* dialog = new QDialog(this);
        dialog->setAttribute(Qt::WA_DeleteOnClose);
        dialog->setWindowTitle(title);
        dialog->resize(760, 500);
        auto* layout = new QVBoxLayout(dialog);
        auto* output = new QTextEdit(dialog);
        output->setReadOnly(true);
        auto* close = new QPushButton(QStringLiteral("后台运行"), dialog);
        layout->addWidget(output, 1);
        layout->addWidget(close);
        auto* process = new QProcess(this);
        helperDialog_ = dialog;
        helperProcess_ = process;
        QPointer<QTextEdit> outputGuard(output);
        QPointer<QPushButton> closeGuard(close);
        process->setProgram(executable);
        process->setArguments(args);
        process->setProcessEnvironment(environment);
        process->setWorkingDirectory(appDir_);
        process->setProcessChannelMode(QProcess::MergedChannels);
        connect(process, &QProcess::readyRead, this, [this, process, outputGuard] {
            const QString chunk = QString::fromLocal8Bit(process->readAll());
            if (outputGuard) {
                outputGuard->moveCursor(QTextCursor::End);
                outputGuard->insertPlainText(chunk);
                outputGuard->moveCursor(QTextCursor::End);
            } else {
                log_->append(chunk.trimmed());
            }
        });
        connect(process, qOverload<int, QProcess::ExitStatus>(&QProcess::finished),
            this, [this, process, outputGuard, closeGuard](int code, QProcess::ExitStatus status) {
                const QString message = status == QProcess::NormalExit && code == 0
                    ? QStringLiteral("操作完成。") : QStringLiteral("操作失败，退出代码：%1").arg(code);
                if (outputGuard) outputGuard->append(message);
                log_->append(message);
                if (closeGuard) {
                    closeGuard->setText(QStringLiteral("关闭"));
                    closeGuard->setEnabled(true);
                }
                process->deleteLater();
            });
        connect(process, &QProcess::errorOccurred, this,
            [this, outputGuard, closeGuard](QProcess::ProcessError) {
                const QString message = QStringLiteral("功能组件启动失败，请检查安装包。");
                if (outputGuard) outputGuard->append(message);
                log_->append(message);
                if (closeGuard) {
                    closeGuard->setText(QStringLiteral("关闭"));
                    closeGuard->setEnabled(true);
                }
            });
        connect(close, &QPushButton::clicked, dialog, &QDialog::close);
        process->start();
        dialog->show();
        return true;
    }

    void openConversion() {
        QStringList sources;
        while (true) {
            const QString folder = QFileDialog::getExistingDirectory(this, QStringLiteral("选择 LabelMe 标注文件夹"));
            if (folder.isEmpty()) break;
            if (!sources.contains(folder)) sources << folder;
            const auto answer = QMessageBox::question(this, QStringLiteral("继续添加"),
                QStringLiteral("已选择 %1 个文件夹，是否继续添加？").arg(sources.size()),
                QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
            if (answer != QMessageBox::Yes) break;
        }
        if (sources.isEmpty()) return;
        const QString output = QFileDialog::getExistingDirectory(this, QStringLiteral("选择数据集保存目录"),
            dataDir_ + "/datasets/guava");
        if (output.isEmpty()) return;
        const QString relativeOutput = QDir(dataDir_).relativeFilePath(output);
        if (relativeOutput == ".." || relativeOutput.startsWith("../") || QDir::isAbsolutePath(relativeOutput)) {
            QMessageBox::warning(this, QStringLiteral("保存位置限制"),
                QStringLiteral("数据集必须保存在软件目录 data 文件夹内。"));
            return;
        }
        bool ok = false;
        const double val = QInputDialog::getDouble(this, QStringLiteral("数据集划分"),
            QStringLiteral("验证集比例（%）"), 20, 0, 80, 0, &ok);
        if (!ok) return;
        const double test = QInputDialog::getDouble(this, QStringLiteral("数据集划分"),
            QStringLiteral("测试集比例（%）"), 10, 0, 80, 0, &ok);
        if (!ok || val + test >= 100) {
            QMessageBox::warning(this, QStringLiteral("比例错误"), QStringLiteral("验证集和测试集比例之和必须小于 100%。"));
            return;
        }
        QStringList args = {"convert", "--sources"};
        args.append(sources);
        args << "--output" << output << "--val-ratio" << QString::number(val / 100.0)
             << "--test-ratio" << QString::number(test / 100.0);
        runHelper(args, QStringLiteral("LabelMe 转 YOLOv8-Seg 数据集"));
    }

    void openTraining() {
        const QString data = QFileDialog::getOpenFileName(this, QStringLiteral("选择数据集 data.yaml"),
            dataDir_ + "/datasets", QStringLiteral("YAML (*.yaml *.yml)"));
        if (data.isEmpty()) return;
        const QString weights = QFileDialog::getOpenFileName(this, QStringLiteral("选择预训练权重"),
            dataDir_, QStringLiteral("YOLO 权重 (*.pt);;全部文件 (*.*)"));
        bool ok = false;
        const int epochs = QInputDialog::getInt(this, QStringLiteral("训练参数"), QStringLiteral("训练轮数"),
            100, 1, 1000, 1, &ok);
        if (!ok) return;
        const int imageSize = QInputDialog::getInt(this, QStringLiteral("训练参数"), QStringLiteral("训练图像尺寸"),
            640, 320, 1280, 32, &ok);
        if (!ok) return;
        const QString device = QInputDialog::getItem(this, QStringLiteral("训练设备"), QStringLiteral("设备"),
            {QStringLiteral("自动选择"), QStringLiteral("CPU"), QStringLiteral("免费云端 GPU (Kaggle)")}, 0, false, &ok);
        if (!ok) return;
        if (device.startsWith(QStringLiteral("免费云端"))) {
            const QString username = QInputDialog::getText(this, QStringLiteral("Kaggle 账号"),
                QStringLiteral("Kaggle 用户名（用于创建私有训练任务）"), QLineEdit::Normal, QString(), &ok).trimmed().toLower();
            if (!ok || username.isEmpty()) return;
            const QString token = QInputDialog::getText(this, QStringLiteral("Kaggle API Token"),
                QStringLiteral("输入 Kaggle API Token。仅本次任务使用，不会写入软件目录。"), QLineEdit::Password, QString(), &ok);
            if (!ok || token.isEmpty()) return;
            const auto uploadConsent = QMessageBox::question(
                this, QStringLiteral("确认上传训练数据"),
                QStringLiteral("即将把所选 data.yaml 对应的数据集上传到你的 Kaggle 私有数据集，并在 Kaggle GPU 环境中训练。\\n\\n请确认数据集不含不应上传的个人信息或保密资料。此操作不会自动启用付费计算资源。是否继续？"),
                QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
            if (uploadConsent != QMessageBox::Yes) return;
            QString slugUser = username;
            slugUser.replace(QRegularExpression(QStringLiteral("[^a-z0-9_-]")), QStringLiteral("-"));
            const QString stamp = QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMddhhmmss"));
            const QString job = QStringLiteral("sxx-guava-") + stamp;
            QStringList args = {"cloud-train", "--data", data, "--username", slugUser,
                "--dataset-slug", slugUser + "/sxx-data-" + stamp,
                "--kernel-slug", slugUser + "/" + job,
                "--weights", weights.isEmpty() ? "yolov8n-seg.pt" : weights,
                "--epochs", QString::number(epochs), "--imgsz", QString::number(imageSize),
                "--batch", "-1", "--workers", "2", "--patience", "30",
                "--work-dir", dataDir_ + "/cloud_jobs/" + job,
                "--output", dataDir_ + "/models/cloud_training"};
            QProcessEnvironment environment = QProcessEnvironment::systemEnvironment();
            environment.insert(QStringLiteral("KAGGLE_API_TOKEN"), token);
            runHelper(args, QStringLiteral("免费 Kaggle GPU 训练"), environment);
            return;
        }
        const QString deviceArg = device == "CPU" ? "cpu" : "";
        QStringList args = {"train", "--data", data, "--weights",
            weights.isEmpty() ? "yolov8n-seg.pt" : weights,
            "--epochs", QString::number(epochs), "--imgsz", QString::number(imageSize),
            "--device", deviceArg, "--output", outputDir_ + "/training_runs"};
        runHelper(args, QStringLiteral("YOLOv8-Seg 模型训练"));
    }

    void openExport() {
        const QString weights = QFileDialog::getOpenFileName(this, QStringLiteral("选择训练完成的 best.pt"),
            outputDir_ + "/training_runs", QStringLiteral("YOLO 权重 (*.pt)"));
        if (weights.isEmpty()) return;
        const QString suggested = dataDir_ + "/models/" + QFileInfo(weights).completeBaseName() + ".onnx";
        const QString output = QFileDialog::getSaveFileName(this, QStringLiteral("保存 ONNX 模型"),
            suggested, QStringLiteral("ONNX 模型 (*.onnx)"));
        if (output.isEmpty()) return;
        const QString relativeModel = QDir(dataDir_).relativeFilePath(output);
        if (relativeModel == ".." || relativeModel.startsWith("../") || QDir::isAbsolutePath(relativeModel)) {
            QMessageBox::warning(this, QStringLiteral("保存位置限制"),
                QStringLiteral("ONNX 模型必须保存在软件目录 data 文件夹内。"));
            return;
        }
        bool ok = false;
        const int imageSize = QInputDialog::getInt(this, QStringLiteral("导出参数"),
            QStringLiteral("模型输入尺寸"), 640, 320, 1280, 32, &ok);
        if (!ok) return;
        QStringList args = {"export", "--weights", weights, "--output", output,
            "--imgsz", QString::number(imageSize), "--device", "cpu"};
        log_->append(QStringLiteral("ONNX 模型及类别配置将保存到：") + output);
        runHelper(args, QStringLiteral("导出 ONNX 模型"));
    }

    void openEvaluation() {
        const QString weights = QFileDialog::getOpenFileName(this, QStringLiteral("选择待评估模型权重"),
            dataDir_, QStringLiteral("YOLO 权重 (*.pt)"));
        if (weights.isEmpty()) return;
        const QString data = QFileDialog::getOpenFileName(this, QStringLiteral("选择数据集 data.yaml"),
            dataDir_ + "/datasets", QStringLiteral("YAML (*.yaml *.yml)"));
        if (data.isEmpty()) return;
        bool ok = false;
        const int imageSize = QInputDialog::getInt(this, QStringLiteral("评估参数"),
            QStringLiteral("评估图像尺寸"), 640, 320, 1280, 32, &ok);
        if (!ok) return;
        const QString output = outputDir_ + "/model_metrics_" +
            QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss") + ".json";
        QStringList args = {"evaluate", "--weights", weights, "--data", data,
            "--imgsz", QString::number(imageSize), "--output", output};
        log_->append(QStringLiteral("评估结果将保存到：") + output);
        runHelper(args, QStringLiteral("模型评估"));
    }

    void resizeEvent(QResizeEvent* event) override {
        QMainWindow::resizeEvent(event);
        if (!results_.empty()) showResult(results_.back());
    }

    void closeEvent(QCloseEvent* event) override {
        saveSettings();
        cameraTimer_.stop();
        if (camera_.isOpened()) camera_.release();
        QMainWindow::closeEvent(event);
    }

    QString appDir_, dataDir_, outputDir_, modelPath_;
    std::unique_ptr<QSettings> settings_;
    QLabel *originalView_ = nullptr, *annotatedView_ = nullptr;
    QListWidget* queue_ = nullptr;
    QTableWidget* table_ = nullptr;
    QTextEdit* log_ = nullptr;
    QProgressBar* progress_ = nullptr;
    QComboBox* provider_ = nullptr;
    QDoubleSpinBox *confidence_ = nullptr, *iou_ = nullptr;
    QCheckBox *preprocess_ = nullptr, *colorCorrection_ = nullptr, *suppressHighlights_ = nullptr;
    std::unique_ptr<OnnxSession> session_;
    std::vector<std::string> classNames_;
    std::vector<SavedResult> results_;
    cv::VideoCapture camera_;
    cv::Mat cameraFrame_;
    QTimer cameraTimer_;
    QPointer<QDialog> helperDialog_;
    QPointer<QProcess> helperProcess_;
    bool batchRunning_ = false;
    int batchIndex_ = 0;
    int batchErrors_ = 0;
};

int main(int argc, char* argv[]) {
    QApplication app(argc, argv);
    app.setApplicationName(QStringLiteral("番石榴表皮缺陷检测系统"));
    app.setOrganizationName(QStringLiteral("SXX"));
    MainWindow window;
    window.show();
    return app.exec();
}
