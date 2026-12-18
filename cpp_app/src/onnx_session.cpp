#include "onnx_session.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <cctype>
#include <opencv2/imgproc.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/photo.hpp>
#ifdef GUAVA_ENABLE_DML
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <dxgi1_2.h>
#include <wrl/client.h>
#endif
#ifdef GUAVA_ENABLE_DML
#include <dml_provider_factory.h>
#endif


namespace {
#ifdef GUAVA_ENABLE_DML
int findNvidiaAdapterIndex()
{
    Microsoft::WRL::ComPtr<IDXGIFactory1> factory;
    if (FAILED(CreateDXGIFactory1(IID_PPV_ARGS(&factory)))) return -1;
    for (UINT index = 0;; ++index) {
        Microsoft::WRL::ComPtr<IDXGIAdapter1> adapter;
        const HRESULT result = factory->EnumAdapters1(index, &adapter);
        if (result == DXGI_ERROR_NOT_FOUND) break;
        if (FAILED(result)) continue;
        DXGI_ADAPTER_DESC1 description{};
        if (SUCCEEDED(adapter->GetDesc1(&description)) &&
            description.VendorId == 0x10DE &&
            (description.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) == 0) {
            return static_cast<int>(index);
        }
    }
    return -1;
}
#endif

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

cv::Mat preprocessBgr(const cv::Mat& input, bool useColorCorrection, bool suppressHighlights)
{
    cv::Mat out = input.clone();
    if (suppressHighlights) {
        cv::Mat hsv, highlight, inpainted;
        cv::cvtColor(out, hsv, cv::COLOR_BGR2HSV);
        cv::inRange(hsv, cv::Scalar(0, 0, 242), cv::Scalar(180, 65, 255), highlight);
        if (cv::countNonZero(highlight) > 0) {
            cv::inpaint(out, highlight, inpainted, 3, cv::INPAINT_TELEA);
            out = inpainted;
        }
    }
    if (useColorCorrection) {
        const cv::Scalar means = cv::mean(out);
        const double target = (means[0] + means[1] + means[2]) / 3.0;
        double gains[3];
        for (int c = 0; c < 3; ++c)
            gains[c] = std::clamp(target / std::max(means[c], 1.0), 0.85, 1.15);
        for (int y = 0; y < out.rows; ++y) {
            auto* row = out.ptr<cv::Vec3b>(y);
            for (int x = 0; x < out.cols; ++x) {
                for (int c = 0; c < 3; ++c)
                    row[x][c] = cv::saturate_cast<unsigned char>(row[x][c] * gains[c]);
            }
        }
    }
    cv::bilateralFilter(out, out, 7, 45, 45);

    cv::Mat lab;
    cv::cvtColor(out, lab, cv::COLOR_BGR2Lab);
    std::vector<cv::Mat> labChannels;
    cv::split(lab, labChannels);
    auto claheL = cv::createCLAHE(2.0, cv::Size(8, 8));
    claheL->apply(labChannels[0], labChannels[0]);
    cv::merge(labChannels, lab);
    cv::cvtColor(lab, out, cv::COLOR_Lab2BGR);

    cv::Mat hsv;
    cv::cvtColor(out, hsv, cv::COLOR_BGR2HSV);
    std::vector<cv::Mat> hsvChannels;
    cv::split(hsv, hsvChannels);
    auto claheS = cv::createCLAHE(1.3, cv::Size(8, 8));
    claheS->apply(hsvChannels[1], hsvChannels[1]);
    cv::merge(hsvChannels, hsv);
    cv::cvtColor(hsv, out, cv::COLOR_HSV2BGR);
    return out;
}

std::string canonicalClass(std::string name)
{
    std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) {
        if (c == ' ' || c == '-') return '_';
        return static_cast<char>(std::tolower(c));
    });
    if (name == "fruit" || name == "healthy" || name == "guava" ||
        name == "番石榴" || name == "果实" || name == "水果") return "guava";
    if (name == "blackspot" || name == "black_spot" || name == "黑斑") return "black_spot";
    if (name == "anthracnose" || name == "disease_spot" || name == "lesion" ||
        name == "病斑" || name == "病害斑") return "disease_spot";
    if (name == "scab" || name == "疮痂" || name == "疮痂病") return "scab";
    if (name == "sunburn" || name == "日烧" || name == "日灼") return "sunburn";
    if (name == "styler_end_root" || name == "stylar_end_rot" ||
        name == "stylar_end_root" || name == "blossom_end_rot" ||
        name == "blossom_end_rot_disease" ||
        name == "花柱端腐病" || name == "蒂腐") return "blossom_end_rot";
    return name;
}

cv::Mat cleanBinaryMask(const cv::Mat& source)
{
    cv::Mat binary;
    cv::compare(source, 0, binary, cv::CMP_GT);
    auto removeSmall = [](const cv::Mat& input) {
        cv::Mat labels, stats, centroids;
        const int count = cv::connectedComponentsWithStats(input, labels, stats, centroids, 8, CV_32S);
        cv::Mat filtered = cv::Mat::zeros(input.size(), CV_8UC1);
        for (int i = 1; i < count; ++i) {
            if (stats.at<int>(i, cv::CC_STAT_AREA) >= 3) {
                filtered.setTo(255, labels == i);
            }
        }
        return filtered;
    };
    binary = removeSmall(binary);
    if (cv::countNonZero(binary) > 0) {
        cv::morphologyEx(binary, binary, cv::MORPH_CLOSE,
                         cv::Mat::ones(3, 3, CV_8UC1));
        binary = removeSmall(binary);
    }
    return binary;
}

cv::Mat fallbackFruitMask(const cv::Mat& image)
{
    const int h = image.rows;
    const int w = image.cols;
    const double scale = std::min(1.0, 900.0 / static_cast<double>(std::max(h, w)));
    cv::Mat scaledImage;
    if (scale < 1.0) cv::resize(image, scaledImage, cv::Size(std::max(1, static_cast<int>(w * scale)),
                                                        std::max(1, static_cast<int>(h * scale))));
    else scaledImage = image.clone();
    const int sh = scaledImage.rows, sw = scaledImage.cols;
    cv::Mat gcMask = cv::Mat::zeros(sh, sw, CV_8UC1);
    cv::Rect rect(std::max(1, static_cast<int>(sw * 0.08)),
                  std::max(1, static_cast<int>(sh * 0.08)),
                  std::max(2, static_cast<int>(sw * 0.84)),
                  std::max(2, static_cast<int>(sh * 0.84)));
    rect = rect & cv::Rect(0, 0, sw, sh);
    if (rect.width < 2 || rect.height < 2) return cv::Mat::zeros(h, w, CV_8UC1);
    cv::Mat bgd = cv::Mat::zeros(1, 65, CV_64F);
    cv::Mat fgd = cv::Mat::zeros(1, 65, CV_64F);
    try {
        cv::grabCut(scaledImage, gcMask, rect, bgd, fgd, 3, cv::GC_INIT_WITH_RECT);
        cv::Mat mask = (gcMask == cv::GC_FGD) | (gcMask == cv::GC_PR_FGD);
        mask.convertTo(mask, CV_8UC1, 255);
        cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, cv::Mat::ones(9, 9, CV_8UC1));
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        if (!contours.empty()) {
            const auto best = std::max_element(contours.begin(), contours.end(),
                [](const auto& a, const auto& b) { return cv::contourArea(a) < cv::contourArea(b); });
            mask.setTo(0);
            cv::drawContours(mask, std::vector<std::vector<cv::Point>>{*best}, 0, 255, cv::FILLED);
        }
        if (scale < 1.0) cv::resize(mask, mask, cv::Size(w, h), 0, 0, cv::INTER_NEAREST);
        return mask;
    } catch (const cv::Exception&) {
        return cv::Mat::zeros(h, w, CV_8UC1);
    }
}
}

OnnxSession::OnnxSession() : env_(ORT_LOGGING_LEVEL_WARNING, "GuavaDefectInspector") {}

void OnnxSession::load(const std::wstring& modelPath, Provider provider)
{
    session_.reset();
    auto createCpuSession = [&]() {
        Ort::SessionOptions options;
        options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        options.SetIntraOpNumThreads(std::max(1u, std::min(4u, std::thread::hardware_concurrency())));
        options.SetInterOpNumThreads(1);
        session_ = std::make_unique<Ort::Session>(env_, modelPath.c_str(), options);
        activeProvider_ = "CPU";
    };

    if (provider == Provider::DirectML) {
#ifdef GUAVA_ENABLE_DML
        try {
            Ort::SessionOptions options;
            options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
            options.SetIntraOpNumThreads(std::max(1u, std::min(4u, std::thread::hardware_concurrency())));
            options.SetInterOpNumThreads(1);
            options.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
            options.DisableMemPattern();
            const int nvidiaAdapter = findNvidiaAdapterIndex();
            if (nvidiaAdapter < 0) throw std::runtime_error("未检测到兼容的 NVIDIA DirectX 12 显卡。");
            const OrtApi& ortApi = Ort::GetApi();
            const OrtDmlApi* dmlApi = nullptr;
            Ort::ThrowOnError(ortApi.GetExecutionProviderApi(
                "DML", ORT_API_VERSION, reinterpret_cast<const void**>(&dmlApi)));
            if (!dmlApi) throw std::runtime_error("ONNX Runtime DirectML provider is unavailable.");
            Ort::ThrowOnError(dmlApi->SessionOptionsAppendExecutionProvider_DML(options, nvidiaAdapter));
            session_ = std::make_unique<Ort::Session>(env_, modelPath.c_str(), options);
            activeProvider_ = "DirectML GPU（DirectX 12 / NVIDIA）";
        } catch (const std::exception&) {
            createCpuSession();
            activeProvider_ = "CPU（DirectML 初始化失败，已自动回退）";
        }
#else
        createCpuSession();
        activeProvider_ = "CPU（当前构建未包含 DirectML，已自动回退）";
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
                                         float nmsIou, const std::vector<std::string>& classNames,
                                         bool doPreprocess, bool useColorCorrection, bool suppressHighlights)
{
    if (!session_) throw std::runtime_error("请先加载 ONNX 模型。");
    if (bgr.empty() || bgr.type() != CV_8UC3) {
        throw std::runtime_error("输入图片为空或不是 8 位 BGR 三通道图像。");
    }

    cv::Mat modelImage = doPreprocess ? preprocessBgr(bgr, useColorCorrection, suppressHighlights) : bgr;
    cv::Mat letterboxed;
    const LetterboxInfo lb = makeLetterbox(modelImage, letterboxed, inputWidth_, inputHeight_);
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

    const std::vector<std::string> defectClasses = {
        "black_spot", "disease_spot", "scab", "sunburn", "blossom_end_rot"
    };
    std::map<std::string, cv::Mat> perClassMasks;
    for (const auto& key : defectClasses) {
        perClassMasks.emplace(key, cv::Mat::zeros(bgr.size(), CV_8UC1));
        result.defectAreaByClass[key] = 0;
    }

    for (const int index : keep) {
        cv::Mat logits(protoHeight, protoWidth, CV_32F, cv::Scalar(0));
        for (int k = 0; k < protoChannels; ++k) {
            const float weight = coefficients[index][static_cast<size_t>(k)];
            const float* channel = proto + static_cast<size_t>(k) * protoHeight * protoWidth;
            for (int p = 0; p < protoHeight * protoWidth; ++p)
                logits.ptr<float>()[p] += weight * channel[p];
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
        cv::Mat originalMask;
        cv::resize(boxMask(content), originalMask, bgr.size(), 0, 0, cv::INTER_NEAREST);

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
        detection.mask = cleanBinaryMask(originalMask);
        const std::string rawName = detection.classId >= 0 && detection.classId < static_cast<int>(classNames.size())
            ? classNames[static_cast<size_t>(detection.classId)] : ("class_" + std::to_string(detection.classId));
        detection.canonicalClass = canonicalClass(rawName);
        result.detections.push_back(std::move(detection));
    }

    result.fruitMask = cv::Mat::zeros(bgr.size(), CV_8UC1);
    cv::Rect fruitBox;
    bool hasFruit = false;
    int largestFruitArea = 0;
    for (const auto& detection : result.detections) {
        if (detection.canonicalClass != "guava") continue;
        const int area = cv::countNonZero(detection.mask);
        if (area > largestFruitArea) {
            largestFruitArea = area;
            result.fruitMask = detection.mask.clone();
            fruitBox = detection.box;
            hasFruit = true;
        }
    }
    if (!hasFruit) {
        result.fruitMask = fallbackFruitMask(modelImage);
        result.warnings.emplace_back("模型未检出 guava/番石榴 类，已尝试 GrabCut 轮廓兜底；请人工复核。");
    }
    result.fruitArea = cv::countNonZero(result.fruitMask);

    if (result.fruitArea > 0) {
        std::vector<size_t> defectOrder;
        for (size_t i = 0; i < result.detections.size(); ++i) {
            if (perClassMasks.count(result.detections[i].canonicalClass)) defectOrder.push_back(i);
        }
        std::sort(defectOrder.begin(), defectOrder.end(), [&](size_t a, size_t b) {
            return result.detections[a].confidence > result.detections[b].confidence;
        });
        cv::Mat alreadyUsed = cv::Mat::zeros(bgr.size(), CV_8UC1);
        for (const size_t i : defectOrder) {
            const auto& detection = result.detections[i];
            cv::Mat clipped;
            cv::bitwise_and(detection.mask, result.fruitMask, clipped);
            clipped = cleanBinaryMask(clipped);
            cv::Mat notUsed, uniqueMask;
            cv::bitwise_not(alreadyUsed, notUsed);
            cv::bitwise_and(clipped, notUsed, uniqueMask);
            cv::bitwise_or(perClassMasks[detection.canonicalClass],
                           uniqueMask, perClassMasks[detection.canonicalClass]);
            cv::bitwise_or(alreadyUsed, uniqueMask, alreadyUsed);
        }

        result.defectMask = cv::Mat::zeros(bgr.size(), CV_8UC1);
        double weightedArea = 0.0;
        const std::map<std::string, double> weights = {
            {"black_spot", 1.0}, {"disease_spot", 1.2}, {"scab", 1.2},
            {"sunburn", 1.1}, {"blossom_end_rot", 1.5}
        };
        for (const auto& key : defectClasses) {
            const int area = cv::countNonZero(perClassMasks[key]);
            result.defectAreaByClass[key] = area;
            weightedArea += area * weights.at(key);
            cv::bitwise_or(result.defectMask, perClassMasks[key], result.defectMask);
        }
        const double totalDefectArea = cv::countNonZero(result.defectMask);
        result.rawDefectPercent = totalDefectArea / result.fruitArea * 100.0;
        result.weightedDefectPercent = weightedArea / result.fruitArea * 100.0;
        if (totalDefectArea <= 0.0) {
            // No predicted defect mask is not proof of a healthy fruit.
            // Fail closed and require manual review instead of false Grade 1.
            result.grade = 0;
            result.gradeName = "待人工复核";
            result.warnings.emplace_back("模型未检出任何缺陷掩膜，不能据此判定为一级完好果。请核对可见异常、类别映射、置信度和训练标注。");
        } else if (result.weightedDefectPercent <= 1.0) {
            result.grade = 1; result.gradeName = "一级完好果";
        } else if (result.weightedDefectPercent <= 5.0) {
            result.grade = 2; result.gradeName = "二级轻微缺陷果";
        } else {
            result.grade = 3; result.gradeName = "三级严重缺陷果";
        }
    } else {
        result.warnings.emplace_back("未能定位番石榴果体，暂不计算面积和等级。");
        result.defectMask = cv::Mat::zeros(bgr.size(), CV_8UC1);
    }
    result.defectMasks = perClassMasks;

    const std::map<std::string, cv::Scalar> colors = {
        {"black_spot", cv::Scalar(30, 30, 230)}, {"scab", cv::Scalar(0, 180, 255)},
        {"disease_spot", cv::Scalar(210, 60, 180)}, {"sunburn", cv::Scalar(0, 165, 255)},
        {"blossom_end_rot", cv::Scalar(0, 220, 220)}
    };
    std::vector<std::vector<cv::Point>> fruitContours;
    cv::findContours(result.fruitMask.clone(), fruitContours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    cv::drawContours(result.annotated, fruitContours, -1, cv::Scalar(245, 245, 245), 2);
    cv::Mat overlay = result.annotated.clone();
    for (const auto& item : perClassMasks) {
        if (cv::countNonZero(item.second) == 0) continue;
        overlay.setTo(colors.at(item.first), item.second);
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(item.second.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        cv::drawContours(result.annotated, contours, -1, colors.at(item.first), 2);
    }
    cv::addWeighted(overlay, 0.28, result.annotated, 0.72, 0, result.annotated);

    for (const auto& detection : result.detections) {
        cv::Scalar color(245, 245, 245);
        if (colors.count(detection.canonicalClass)) color = colors.at(detection.canonicalClass);
        cv::rectangle(result.annotated, detection.box, color, 2);
        const std::string label = (detection.classId >= 0 && detection.classId < static_cast<int>(classNames.size())
            ? classNames[static_cast<size_t>(detection.classId)] : ("class_" + std::to_string(detection.classId)))
            + " " + cv::format("%.2f", detection.confidence);
        const int y = std::max(18, detection.box.y);
        cv::putText(result.annotated, label, cv::Point(detection.box.x, y - 5),
                    cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv::LINE_AA);
    }
    if (result.grade > 0) {
        const std::string summary = result.gradeName + " | " + cv::format("%.2f%%", result.rawDefectPercent);
        cv::putText(result.annotated, summary, cv::Point(14, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(20, 20, 20), 3, cv::LINE_AA);
        cv::putText(result.annotated, summary, cv::Point(14, 30),
                    cv::FONT_HERSHEY_SIMPLEX, 0.75, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
    }
    return result;
}
