#pragma once

#include <string>
#include <vector>
#include <memory>

#include <opencv2/opencv.hpp>
#ifdef DETECTOR_HAS_ONNXRUNTIME
#include <onnxruntime_cxx_api.h>
#endif
#ifdef DETECTOR_HAS_OPENVINO
#include <openvino/openvino.hpp>
#endif

#include "detector/detector.hpp"

namespace rm_auto_aim
{
struct LetterboxInfo
{
    float scale;
    int pad_x;
    int pad_y;
};

class YoloDetector
{
public:
    YoloDetector(
        const std::string& model_path,
        float conf_threshold = 0.25f,// 置信度阈值
        float iou_threshold = 0.45f, // iou阈值，判断重叠
        const std::string& backend = "onnxruntime",
        const std::string& openvino_device = "CPU"
    );

    std::vector<BaseLight> detect(
        const cv::Mat& image,
        const Detector& shape_detector
    );

private:
    enum class Backend
    {
        OnnxRuntime,
        OpenVINO
    };

    Backend backend_ = Backend::OnnxRuntime;

#ifdef DETECTOR_HAS_ONNXRUNTIME
    Ort::Env env_;
    Ort::SessionOptions session_options_;
    std::unique_ptr<Ort::Session> session_;
#endif

#ifdef DETECTOR_HAS_OPENVINO
    std::unique_ptr<ov::Core> ov_core_;
    std::unique_ptr<ov::CompiledModel> ov_compiled_model_;
    std::unique_ptr<ov::InferRequest> ov_infer_request_;
#endif

    float conf_threshold_;
    float iou_threshold_;
    int input_width_ = 640;
    int input_height_ = 640;
    std::string input_name_;
    std::string output_name_;

    cv::Mat preprocess(
        const cv::Mat& image,
        LetterboxInfo& info
    );

    std::vector<float> inference(
        cv::Mat& blob
    );

    std::vector<BaseLight> postprocess(
        const std::vector<float>& output,
        const cv::Size& original_size,
        const LetterboxInfo& info,
        const cv::Mat& image,
        const Detector& shape_detector
    );
};
}
