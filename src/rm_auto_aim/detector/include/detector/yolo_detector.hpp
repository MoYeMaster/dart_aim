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
    cv::Point2f center;
    std::vector<cv::Point2f> corners;
};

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
        float iou_threshold = 0.45f  // iou阈值，判断重叠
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
    std::string input_name_;
    std::string output_name_;

    cv::Mat preprocess(
        const cv::Mat& image,
        LetterboxInfo& info
    );

    std::vector<Ort::Value> inference(
        cv::Mat& blob
    );

    std::vector<Detection> postprocess(
        const std::vector<Ort::Value>& outputs,
        const cv::Size& original_size,
        const LetterboxInfo& info
    );
};
}