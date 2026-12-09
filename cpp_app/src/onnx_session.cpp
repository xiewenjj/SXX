#include "onnx_session.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <opencv2/imgproc.hpp>
#include <opencv2/dnn.hpp>

#ifdef GUAVA_ENABLE_CUDA
#include <cuda_provider_factory.h>
#endif

namespace {
struct LetterboxInfo {
    float scale = 1.0f;
    int left = 0;
    int top = 0;
    int resizedWidth = 0;
    int resizedHeight = 0;
};

LetterboxInfo makeLetterbox(const cv::Mat& source, cv::Mat& output, int width, int height)
{
    const float scale = std::min(static_cast<float>(width) / source.cols,
                                 static_cast<float>(height) / source.rows);
    const int newWidth = std::max(1, static_cast<int>(std::round(source.cols * scale)));
    const int newHeight = std::max(1, static_cast<int>(std::round(source.rows * scale)));
    cv::Mat resized;
    cv::resize(source, resized, cv::Size(newWidth, newHeight), 0, 0, cv::INTER_LINEAR);
    const int left = (width - newWidth) / 2;
    const int right = width - newWidth - left;
    const int top = (height - newHeight) / 2;
    const int bottom = height - newHeight - top;
    cv::copyMakeBorder(resized, output, top, bottom, left, right,
                       cv::BORDER_CONSTANT, cv::Scalar(114, 114, 114));
    return {scale, left, top, newWidth, newHeight};
}

inline float sigmoid(float value)
{
    if (value >= 0.0f) {
        const float z = std::exp(-value);
        return 1.0f / (1.0f + z);
    }
    const float z = std::exp(value);
    return z / (1.0f + z);
}
}

OnnxSession::OnnxSession() : env_(ORT_LOGGING_LEVEL_WARNING, "GuavaDefectInspector") {}

void OnnxSession::load(const std::wstring& modelPath, Provider provider)
{
    session_.reset();
    auto createCpuSession = [&]() {
        Ort::SessionOptions options;
        options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        options.SetIntraOpNumThreads(0);
        options.SetInterOpNumThreads(1);
        session_ = std::make_unique<Ort::Session>(env_, modelPath.c_str(), options);
        activeProvider_ = "CPU";
    };

    if (provider == Provider::Cuda) {
#ifdef GUAVA_ENABLE_CUDA
        try {
            Ort::SessionOptions options;
            options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
            options.SetIntraOpNumThreads(0);
            options.SetInterOpNumThreads(1);
            OrtSessionOptionsAppendExecutionProvider_CUDA(options, 0);
            session_ = std::make_unique<Ort::Session>(env_, modelPath.c_str(), options);
            activeProvider_ = "NVIDIA CUDA";
        } catch (const std::exception&) {
            createCpuSession();
            activeProvider_ = "CPU（CUDA 初始化失敗，已自動回退）";
        }
#else
        createCpuSession();
        activeProvider_ = "CPU（当前构建未包含 CUDA，已自动回退）";
#endif
    } else {
        createCpuSession();
    }

    if (session_->GetInputCount() != 1 || session_->GetOutputCount() < 2) {
        session_.reset();
        throw std::runtime_error("模型结构不符合 YOLOv8-Seg 导出格式：需要 1 个输入和至少 2 个输出。");
    }
    auto inputShape = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    if (inputShape.size() != 4) {
        session_.reset();
        throw std::runtime_error("ONNX 输入必须是 NCHW 四维张量。");
    }
    if (inputShape[2] > 0) inputHeight_ = static_cast<int>(inputShape[2]);
    if (inputShape[3] > 0) inputWidth_ = static_cast<int>(inputShape[3]);
    if (inputShape[0] > 0 && inputShape[0] != 1) {
        session_.reset();
        throw std::runtime_error("当前 C++ 推理阶段只支持 batch=1 的 ONNX 模型。");
    }
}

bool OnnxSession::isLoaded() const noexcept
{
    return static_cast<bool>(session_);
}

std::vector<std::string> OnnxSession::describe() const
{
    if (!session_) return {"尚未加载 ONNX 模型。"};
    std::vector<std::string> lines;
    Ort::AllocatorWithDefaultOptions allocator;
    lines.emplace_back("ONNX 模型已加载，实际运行设备：" + activeProvider_);
    lines.emplace_back("输入节点数：" + std::to_string(session_->GetInputCount()));
    for (size_t i = 0; i < session_->GetInputCount(); ++i) {
        auto name = session_->GetInputNameAllocated(i, allocator);
        auto shape = session_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
        std::ostringstream line;
        line << "输入 " << i << "：" << name.get() << " [";
        for (size_t j = 0; j < shape.size(); ++j) { if (j) line << ", "; line << shape[j]; }
        line << "]";
        lines.push_back(line.str());
    }
    lines.emplace_back("输出节点数：" + std::to_string(session_->GetOutputCount()));
    for (size_t i = 0; i < session_->GetOutputCount(); ++i) {
        auto name = session_->GetOutputNameAllocated(i, allocator);
        auto shape = session_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
        std::ostringstream line;
        line << "输出 " << i << "：" << name.get() << " [";
        for (size_t j = 0; j < shape.size(); ++j) { if (j) line << ", "; line << shape[j]; }
        line << "]";
        lines.push_back(line.str());
    }
    return lines;
}

SegmentationResult OnnxSession::predict(const cv::Mat& bgr, float confidence,
                                         float nmsIou, const std::vector<std::string>& classNames)
{
    if (!session_) throw std::runtime_error("请先加载 ONNX 模型。");
    if (bgr.empty() || bgr.type() != CV_8UC3) {
        throw std::runtime_error("输入图片为空或不是 8 位 BGR 三通道图像。");
    }

    cv::Mat letterboxed;
    const LetterboxInfo lb = makeLetterbox(bgr, letterboxed, inputWidth_, inputHeight_);
    const int plane = inputWidth_ * inputHeight_;
    std::vector<float> inputTensor(3 * plane);
    for (int y = 0; y < inputHeight_; ++y) {
        const auto* row = letterboxed.ptr<cv::Vec3b>(y);
        for (int x = 0; x < inputWidth_; ++x) {
            const int offset = y * inputWidth_ + x;
            inputTensor[offset] = row[x][2] / 255.0f;
            inputTensor[plane + offset] = row[x][1] / 255.0f;
            inputTensor[2 * plane + offset] = row[x][0] / 255.0f;
        }
    }

    const std::array<int64_t, 4> inputShape{1, 3, inputHeight_, inputWidth_};
    auto memoryInfo = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    auto input = Ort::Value::CreateTensor<float>(memoryInfo, inputTensor.data(), inputTensor.size(),
                                                  inputShape.data(), inputShape.size());

    Ort::AllocatorWithDefaultOptions allocator;
    std::vector<Ort::AllocatedStringPtr> inputNameOwners;
    std::vector<const char*> inputNames;
    for (size_t i = 0; i < session_->GetInputCount(); ++i) {
        inputNameOwners.push_back(session_->GetInputNameAllocated(i, allocator));
        inputNames.push_back(inputNameOwners.back().get());
    }
    std::vector<Ort::AllocatedStringPtr> outputNameOwners;
    std::vector<const char*> outputNames;
    for (size_t i = 0; i < session_->GetOutputCount(); ++i) {
        outputNameOwners.push_back(session_->GetOutputNameAllocated(i, allocator));
        outputNames.push_back(outputNameOwners.back().get());
    }

    auto outputs = session_->Run(Ort::RunOptions{nullptr}, inputNames.data(), &input, 1,
                                 outputNames.data(), outputNames.size());
    int detIndex = -1;
    int protoIndex = -1;
    std::vector<int64_t> detShape;
    std::vector<int64_t> protoShape;
    for (size_t i = 0; i < outputs.size(); ++i) {
        if (!outputs[i].IsTensor()) continue;
        auto shape = outputs[i].GetTensorTypeAndShapeInfo().GetShape();
        if (shape.size() == 3 && shape[0] == 1) {
            detIndex = static_cast<int>(i);
            detShape = shape;
        } else if (shape.size() == 4 && shape[0] == 1) {
            protoIndex = static_cast<int>(i);
            protoShape = shape;
        }
    }
    if (detIndex < 0 || protoIndex < 0) {
        throw std::runtime_error("无法识别 YOLOv8-Seg 输出张量。请使用默认非 NMS 的 Ultralytics segmentation ONNX 导出格式。");
    }

    const int64_t d1 = detShape[1];
    const int64_t d2 = detShape[2];
    const int64_t protoChannels = protoShape[1];
    const int protoHeight = static_cast<int>(protoShape[2]);
    const int protoWidth = static_cast<int>(protoShape[3]);
    const bool channelsFirst = d1 < d2;
    const int64_t attributes = channelsFirst ? d1 : d2;
    const int64_t anchors = channelsFirst ? d2 : d1;
    const int classCount = static_cast<int>(attributes - 4 - protoChannels);
    if (classCount <= 0 || classCount > 1000 || protoChannels <= 0) {
        throw std::runtime_error("YOLOv8-Seg 输出维度异常：无法计算类别数和掩膜系数。");
    }
    if (!classNames.empty() && static_cast<int>(classNames.size()) != classCount) {
        throw std::runtime_error("类别配置文件中的类别数量与 ONNX 输出不一致。");
    }

    const float* det = outputs[detIndex].GetTensorData<float>();
    const float* proto = outputs[protoIndex].GetTensorData<float>();
    auto valueAt = [&](int64_t anchor, int64_t attribute) -> float {
        return channelsFirst ? det[attribute * anchors + anchor]
                             : det[anchor * attributes + attribute];
    };

    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    std::vector<int> classIds;
    std::vector<std::vector<float>> coefficients;
    for (int64_t a = 0; a < anchors; ++a) {
        int bestClass = -1;
        float bestScore = 0.0f;
        for (int c = 0; c < classCount; ++c) {
            const float score = valueAt(a, 4 + c);
            if (score > bestScore) { bestScore = score; bestClass = c; }
        }
        if (bestScore < confidence) continue;

        const float cx = valueAt(a, 0);
        const float cy = valueAt(a, 1);
        const float width = valueAt(a, 2);
        const float height = valueAt(a, 3);
        const int x1 = static_cast<int>(std::round(cx - width * 0.5f));
        const int y1 = static_cast<int>(std::round(cy - height * 0.5f));
        const int x2 = static_cast<int>(std::round(cx + width * 0.5f));
        const int y2 = static_cast<int>(std::round(cy + height * 0.5f));
        cv::Rect box(x1, y1, std::max(0, x2 - x1), std::max(0, y2 - y1));
        box &= cv::Rect(0, 0, inputWidth_, inputHeight_);
        if (box.area() <= 0) continue;

        boxes.push_back(box);
        scores.push_back(bestScore);
        classIds.push_back(bestClass);
        std::vector<float> coeff(static_cast<size_t>(protoChannels));
        for (int k = 0; k < protoChannels; ++k) coeff[k] = valueAt(a, 4 + classCount + k);
        coefficients.push_back(std::move(coeff));
    }

    std::vector<int> keep;
    for (int classId = 0; classId < classCount; ++classId) {
        std::vector<cv::Rect> classBoxes;
        std::vector<float> classScores;
        std::vector<int> originalIndices;
        for (size_t i = 0; i < boxes.size(); ++i) {
            if (classIds[i] == classId) {
                classBoxes.push_back(boxes[i]);
                classScores.push_back(scores[i]);
                originalIndices.push_back(static_cast<int>(i));
            }
        }
        std::vector<int> classKeep;
        cv::dnn::NMSBoxes(classBoxes, classScores, confidence, nmsIou, classKeep);
        for (const int localIndex : classKeep) keep.push_back(originalIndices[static_cast<size_t>(localIndex)]);
    }
    SegmentationResult result;
    result.inputWidth = inputWidth_;
    result.inputHeight = inputHeight_;
    result.annotated = bgr.clone();

    for (const int index : keep) {
        cv::Mat logits(protoHeight, protoWidth, CV_32F, cv::Scalar(0));
        for (int k = 0; k < protoChannels; ++k) {
            const float weight = coefficients[index][static_cast<size_t>(k)];
            const float* channel = proto + static_cast<size_t>(k) * protoHeight * protoWidth;
            for (int p = 0; p < protoHeight * protoWidth; ++p) {
                logits.ptr<float>()[p] += weight * channel[p];
            }
        }

        cv::Mat probability(protoHeight, protoWidth, CV_32F);
        for (int y = 0; y < protoHeight; ++y) {
            auto* dst = probability.ptr<float>(y);
            const auto* src = logits.ptr<float>(y);
            for (int x = 0; x < protoWidth; ++x) dst[x] = sigmoid(src[x]);
        }
        cv::Mat maskInput;
        cv::resize(probability, maskInput, cv::Size(inputWidth_, inputHeight_), 0, 0, cv::INTER_LINEAR);
        cv::Mat binary;
        cv::compare(maskInput, 0.5, binary, cv::CMP_GT);
        const cv::Rect box = boxes[index];
        cv::Mat boxMask = cv::Mat::zeros(binary.size(), CV_8UC1);
        binary(box).copyTo(boxMask(box));

        const cv::Rect content(lb.left, lb.top, lb.resizedWidth, lb.resizedHeight);
        cv::Mat unpadded = boxMask(content);
        cv::Mat originalMask;
        cv::resize(unpadded, originalMask, bgr.size(), 0, 0, cv::INTER_NEAREST);

        const int x1 = std::clamp(static_cast<int>(std::floor((box.x - lb.left) / lb.scale)), 0, bgr.cols - 1);
        const int y1 = std::clamp(static_cast<int>(std::floor((box.y - lb.top) / lb.scale)), 0, bgr.rows - 1);
        const int x2 = std::clamp(static_cast<int>(std::ceil((box.x + box.width - lb.left) / lb.scale)), 0, bgr.cols);
        const int y2 = std::clamp(static_cast<int>(std::ceil((box.y + box.height - lb.top) / lb.scale)), 0, bgr.rows);
        cv::Rect originalBox(x1, y1, std::max(0, x2 - x1), std::max(0, y2 - y1));
        originalBox &= cv::Rect(0, 0, bgr.cols, bgr.rows);
        if (originalBox.area() <= 0) continue;

        SegmentationDetection detection;
        detection.classId = classIds[index];
        detection.confidence = scores[index];
        detection.box = originalBox;
        detection.mask = originalMask;
        result.detections.push_back(std::move(detection));
    }

    const std::vector<cv::Scalar> palette = {
        cv::Scalar(30, 30, 230), cv::Scalar(0, 180, 255), cv::Scalar(210, 60, 180),
        cv::Scalar(0, 165, 255), cv::Scalar(0, 220, 220), cv::Scalar(80, 200, 80)
    };
    cv::Mat overlay = result.annotated.clone();
    for (const auto& detection : result.detections) {
        const cv::Scalar color = palette[static_cast<size_t>(std::max(0, detection.classId)) % palette.size()];
        overlay.setTo(color, detection.mask);
        cv::rectangle(result.annotated, detection.box, color, 2);
        const std::string label = (detection.classId >= 0 && detection.classId < static_cast<int>(classNames.size())
            ? classNames[static_cast<size_t>(detection.classId)] : ("class_" + std::to_string(detection.classId)))
            + " " + cv::format("%.2f", detection.confidence);
        const int y = std::max(18, detection.box.y);
        cv::putText(result.annotated, label, cv::Point(detection.box.x, y - 5),
                    cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv::LINE_AA);
    }
    cv::addWeighted(overlay, 0.28, result.annotated, 0.72, 0, result.annotated);
    return result;
}
