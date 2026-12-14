#include "detector/yolo_detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace rm_auto_aim
{
YoloDetector::YoloDetector(const std::string& model_path,
        float conf_threshold,
        float iou_threshold):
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
    Ort::AllocatorWithDefaultOptions allocator;

    auto input_name =
        session_->GetInputNameAllocated(0, allocator);

    auto output_name =
        session_->GetOutputNameAllocated(0, allocator);

    input_name_ = input_name.get();
    output_name_ = output_name.get();
    std::cout << "[YOLO] Model loaded: "
              << model_path << std::endl;
}

cv::Mat YoloDetector::preprocess(
    const cv::Mat& image,
    LetterboxInfo& info)
{
    const float scale = std::min(
        static_cast<float>(input_width_) / image.cols,
        static_cast<float>(input_height_) / image.rows
    );
    const int new_width = std::round(image.cols * scale);
    const int new_height = std::round(image.rows * scale);
    const int pad_x = (input_width_ - new_width) / 2;
    const int pad_y = (input_height_ - new_height) / 2;
    info = {scale, pad_x, pad_y};

    cv::Mat resized;
    cv::resize(
        image,
        resized,
        cv::Size(new_width, new_height)
    );
    cv::Mat padded;

    cv::copyMakeBorder(
        resized,
        padded,
        pad_y,
        input_height_ - new_height - pad_y,
        pad_x,
        input_width_ - new_width - pad_x,
        cv::BORDER_CONSTANT,
        cv::Scalar(114, 114, 114)
    );

    cv::Mat blob;
    cv::dnn::blobFromImage(
        padded,
        blob,
        1.0 / 255.0,
        cv::Size(input_width_, input_height_),
        cv::Scalar(),
        true,
        false,
        CV_32F
    );
    return blob;
}

std::vector<Ort::Value> YoloDetector::inference(
    cv::Mat& blob
)
{
    //create onnx tensor
    std::array<int64_t, 4> input_shape = {
        1, 3, input_height_, input_width_
    };

    auto memory_info =
        Ort::MemoryInfo::CreateCpu(
            OrtArenaAllocator,
            OrtMemTypeDefault
    );

    auto input_tensor =
        Ort::Value::CreateTensor<float>(
            memory_info,
            blob.ptr<float>(),
            blob.total(),
            input_shape.data(),
            input_shape.size()
    );
    //onnx Runtime
    const char* input_names[] = {
        input_name_.c_str()
    };

    const char* output_names[] = {
        output_name_.c_str()
    };

    return session_->Run(
        Ort::RunOptions{nullptr},
        input_names,
        &input_tensor,
        1,
        output_names,
        1
    );
}

std::vector<Detection> YoloDetector::postprocess(
    const std::vector<Ort::Value>& outputs,
    const cv::Size& original_size,
    const LetterboxInfo& info
)
{
    std::vector<Detection> detections;
    auto outputs_info = outputs[0].GetTensorTypeAndShapeInfo();
    auto shape = outputs_info.GetShape();
    const float* data = outputs[0].GetTensorData<float>();
    int num_detections = shape[1];

    //analysis
    for (int i = 0;i < num_detections;i++)
    {
        const float* row = data + i * 6;
        float x1 = row[0];
        float y1 = row[1];
        float x2 = row[2];
        float y2 = row[3];
        float confidence = row[4];
        int class_id = static_cast<int>(
            std::round(row[5])
        );

        if (class_id != 0)
            continue;
        if (confidence < conf_threshold_)
            continue;

        x1 = (x1 - info.pad_x) / info.scale;
        y1 = (y1 - info.pad_y) / info.scale;
        x2 = (x2 - info.pad_x) / info.scale;
        y2 = (y2 - info.pad_y) / info.scale;

        x1 = std::clamp(x1, 0.0f, static_cast<float>(original_size.width));
        y1 = std::clamp(y1, 0.0f, static_cast<float>(original_size.height));
        x2 = std::clamp(x2, 0.0f, static_cast<float>(original_size.width));
        y2 = std::clamp(y2, 0.0f, static_cast<float>(original_size.height));
        if (x2 <= x1 || y2 <= y1)
            continue;

        Detection detection;
        detection.class_id = class_id;
        detection.confidence = confidence;
        detection.bbox = cv::Rect2f(x1, y1, x2 - x1, y2 - y1);
        detection.center = cv::Point2f((x1 + x2) / 2.0f, (y1 + y2) / 2.0f);
        detection.corners = {
            cv::Point2f(x1, y1),
            cv::Point2f(x2, y1),
            cv::Point2f(x2, y2),
            cv::Point2f(x1, y2)
        };
        detections.push_back(detection);
    }
    return detections;

}

std::vector<Detection> YoloDetector::detect(
    const cv::Mat& image
)
{
    std::vector<Detection> detections;
    if (!session_)
        throw std::runtime_error("YOLO model not loaded");

    if (image.empty())
        return detections;

    LetterboxInfo info{};
    cv::Mat blob = preprocess(image, info);
    auto outputs = inference(blob);
    return postprocess(outputs, image.size(), info);
}

}