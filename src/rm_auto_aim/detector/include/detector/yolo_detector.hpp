#pragma once

#include <string>
#include <vector>
#include <memory>

#include <opencv2/opencv.hpp>
#include <onnxruntime_cxx_api.h>

namespace rm_auto_aim
{
struct Detection
{
    int class_id;

    float confidence;

    cv::Rect2f bbox;
};


class YoloDetector
{
public:
    YoloDetector(
        const std::string& model_path,
        float conf_threshold = 0.25f,
        float iou_threshold = 0.45f
    );

    std::vector<Detection> detect(
        const cv::Mat& image
    );

private:

    Ort::Env env_;
    Ort::SessionOptions session_options_;
    std::unique_ptr<Ort::Session> session_;

    float conf_threshold_;
    float iou_threshold_;
    int input_width_ = 640;

    int input_height_ = 640;

    cv::Mat preprocess(
        const cv::Mat& image
    );

    std::vector<Detection> postprocess(
        const std::vector<Ort::Value>& outputs,
        const cv::Size& original_size
    );
};
}