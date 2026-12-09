#include "onnx_session.h"
#include <sstream>
#include <stdexcept>
#ifdef GUAVA_ENABLE_CUDA
#include <cuda_provider_factory.h>
#endif

OnnxSession::OnnxSession() : env_(ORT_LOGGING_LEVEL_WARNING, "GuavaDefectInspector"), options_()
{
    options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    options_.SetIntraOpNumThreads(0);
    options_.SetInterOpNumThreads(1);
}

void OnnxSession::load(const std::wstring& modelPath, Provider provider)
{
    session_.reset();
    if (provider == Provider::Cuda) {
#ifdef GUAVA_ENABLE_CUDA
        OrtSessionOptionsAppendExecutionProvider_CUDA(options_, 0);
#else
        throw std::runtime_error("This build has no CUDA Execution Provider. Rebuild with GUAVA_ENABLE_CUDA=ON and the ONNX Runtime GPU SDK.");
#endif
    }
    session_ = std::make_unique<Ort::Session>(env_, modelPath.c_str(), options_);
}

bool OnnxSession::isLoaded() const noexcept { return static_cast<bool>(session_); }

std::vector<std::string> OnnxSession::describe() const
{
    if (!session_) return {"No ONNX model loaded."};
    std::vector<std::string> lines;
    Ort::AllocatorWithDefaultOptions allocator;
    lines.emplace_back("ONNX model loaded.");
    lines.emplace_back("Input nodes: " + std::to_string(session_->GetInputCount()));
    for (size_t i = 0; i < session_->GetInputCount(); ++i) {
        auto name = session_->GetInputNameAllocated(i, allocator);
        auto shape = session_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
        std::ostringstream s; s << "Input " << i << ": " << name.get() << " [";
        for (size_t j = 0; j < shape.size(); ++j) { if (j) s << ", "; s << shape[j]; }
        s << "]"; lines.push_back(s.str());
    }
    lines.emplace_back("Output nodes: " + std::to_string(session_->GetOutputCount()));
    for (size_t i = 0; i < session_->GetOutputCount(); ++i) {
        auto name = session_->GetOutputNameAllocated(i, allocator);
        auto shape = session_->GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
        std::ostringstream s; s << "Output " << i << ": " << name.get() << " [";
        for (size_t j = 0; j < shape.size(); ++j) { if (j) s << ", "; s << shape[j]; }
        s << "]"; lines.push_back(s.str());
    }
    return lines;
}
