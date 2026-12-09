#pragma once
#include <memory>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include <onnxruntime_cxx_api.h>

struct SegmentationDetection {
    int classId = -1;
    float confidence = 0.0f;
    cv::Rect box;
    cv::Mat mask; // CV_8UC1, original image dimensions
};

struct SegmentationResult {
    cv::Mat annotated;
    std::vector<SegmentationDetection> detections;
    int inputWidth = 0;
    int inputHeight = 0;
};

class OnnxSession final {
public:
    enum class Provider { Cpu, Cuda };
    OnnxSession();
    void load(const std::wstring& modelPath, Provider provider);
    bool isLoaded() const noexcept;
    std::vector<std::string> describe() const;
    SegmentationResult predict(const cv::Mat& bgr, float confidence,
                               float nmsIou, const std::vector<std::string>& classNames);
private:
    Ort::Env env_;
    std::unique_ptr<Ort::Session> session_;
    int inputWidth_ = 640;
    int inputHeight_ = 640;
    std::string activeProvider_ = "CPU";
};
