#include "detector/yolo_detector.hpp"

#include <stdexcept>
#include <iostream>

namespace rm_auto_aim
{
YoloDetector::YoloDetector(const std::string& model_path,
        float conf_threshold = 0.25f,
        float iou_threshold = 0.45f): 
    env_(ORT_LOGGING_LEVEL_WARNING, "YoloDetector"),
    conf_threshold_(conf_threshold),
    iou_threshold_(iou_threshold)
{
    session_options_.SetIntraOpNumThreads(2);
    session_options_.SetGraphOptimizationLevel(
        GraphOptimizationLevel::ORT_ENABLE_ALL
    );
    session_ = std::make_unique<Ort::Session>(
        env_,
        model_path.c_str(),
        session_options_
    );
}

cv::Mat YoloDetector::preprocess(
    const cv::Mat& image
)
{
    cv::Mat resized;

    cv::resize(
        image,
        resized,
        cv::Size(input_width_, input_height_)
    );

    return resized;
}

std::vector<Detection> YoloDetector::postprocess(
    const std::vector<Ort::Value>& outputs,
    const cv::Size& original_size
)
{
    return {};
}

std::vector<Detection> YoloDetector::detect(
    const cv::Mat& image
)
{
    if (!session_)
        throw std::runtime_error("YOLO model not loaded");

    if (image.empty())
        return {};

    cv::Mat input = preprocess(image);


    return {};
}

}