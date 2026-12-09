#pragma once
#include <memory>
#include <string>
#include <vector>
#include <onnxruntime_cxx_api.h>

class OnnxSession final {
public:
    enum class Provider { Cpu, Cuda };
    OnnxSession();
    void load(const std::wstring& modelPath, Provider provider);
    bool isLoaded() const noexcept;
    std::vector<std::string> describe() const;
private:
    Ort::Env env_;
    Ort::SessionOptions options_;
    std::unique_ptr<Ort::Session> session_;
};
