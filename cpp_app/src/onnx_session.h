#pragma once
#include <memory>
#include <map>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include <onnxruntime_cxx_api.h>

struct SegmentationDetection {
    int classId = -1;
    float confidence = 0.0f;
    cv::Rect box;
    cv::Mat mask;
    std::string canonicalClass;
};

struct SegmentationResult {
    cv::Mat annotated;
    cv::Mat fruitMask;
    cv::Mat defectMask;
    std::map<std::string, cv::Mat> defectMasks;
    std::map<std::string, int> defectAreaByClass;
    std::vector<SegmentationDetection> detections;
    std::vector<std::string> warnings;
    int fruitArea = 0;
    int grade = 0;
    std::string gradeName;
    double rawDefectPercent = 0.0;
    double weightedDefectPercent = 0.0;
    int inputWidth = 0;
    int inputHeight = 0;
};

class OnnxSession final {
public:
    enum class Provider { Cpu, DirectML };
    OnnxSession();
    void load(const std::wstring& modelPath, Provider provider);
    bool isLoaded() const noexcept;
    std::vector<std::string> describe() const;
    SegmentationResult predict(const cv::Mat& bgr, float confidence,
                               float nmsIou, const std::vector<std::string>& classNames,
                               bool doPreprocess = true, bool useColorCorrection = true,
                               bool suppressHighlights = false);
private:
    Ort::Env env_;
    std::unique_ptr<Ort::Session> session_;
    int inputWidth_ = 640;
    int inputHeight_ = 640;
    std::string activeProvider_ = "CPU";
};
