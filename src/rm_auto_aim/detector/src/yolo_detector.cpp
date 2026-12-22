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
        float iou_threshold,
        const std::string& backend,
        const std::string& openvino_device):
#ifdef DETECTOR_HAS_ONNXRUNTIME
    env_(ORT_LOGGING_LEVEL_WARNING, "YoloDetector"),
#endif
    conf_threshold_(conf_threshold),
    iou_threshold_(iou_threshold)
{
    if (backend == "onnxruntime")
    {
#ifdef DETECTOR_HAS_ONNXRUNTIME
        backend_ = Backend::OnnxRuntime;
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
        std::cout << "[YOLO] Model loaded (ONNX Runtime): "
                  << model_path << std::endl;
#else
        throw std::runtime_error(
            "ONNX Runtime backend requested but detector was built without ONNX Runtime support");
#endif
    }
    else if (backend == "openvino")
    {
#ifdef DETECTOR_HAS_OPENVINO
        backend_ = Backend::OpenVINO;
        ov_core_ = std::make_unique<ov::Core>();
        auto model = ov_core_->read_model(model_path);
        input_width_ = static_cast<int>(
            model->input().get_partial_shape()[3].get_length());
        input_height_ = static_cast<int>(
            model->input().get_partial_shape()[2].get_length());
        ov_compiled_model_ = std::make_unique<ov::CompiledModel>(
            ov_core_->compile_model(model, openvino_device));
        ov_infer_request_ = std::make_unique<ov::InferRequest>(
            ov_compiled_model_->create_infer_request());
        std::cout << "[YOLO] Model loaded (OpenVINO, device=" << openvino_device
                  << "): " << model_path << std::endl;
#else
        throw std::runtime_error(
            "OpenVINO backend requested but detector was built without OpenVINO support");
#endif
    }
    else
    {
        throw std::runtime_error(
            "Unknown YOLO backend: " + backend + " (expected 'onnxruntime' or 'openvino')");
    }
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

std::vector<float> YoloDetector::inference(
    cv::Mat& blob
)
{
    if (backend_ == Backend::OpenVINO)
    {
#ifdef DETECTOR_HAS_OPENVINO
        ov::Tensor input_tensor = ov_infer_request_->get_input_tensor();
        const size_t input_size = blob.total();
        std::copy(
            blob.ptr<float>(), blob.ptr<float>() + input_size,
            input_tensor.data<float>());
        ov_infer_request_->infer();
        const ov::Tensor output_tensor = ov_infer_request_->get_output_tensor();
        const size_t output_size = output_tensor.get_size();
        const float* output_ptr = output_tensor.data<const float>();
        return std::vector<float>(output_ptr, output_ptr + output_size);
#else
        throw std::runtime_error("OpenVINO backend not available");
#endif
    }

    //create onnx tensor
#ifdef DETECTOR_HAS_ONNXRUNTIME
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

    auto outputs = session_->Run(
        Ort::RunOptions{nullptr},
        input_names,
        &input_tensor,
        1,
        output_names,
        1
    );
    const float* output_ptr = outputs[0].GetTensorData<float>();
    const size_t output_size = outputs[0].GetTensorTypeAndShapeInfo().GetElementCount();
    return std::vector<float>(output_ptr, output_ptr + output_size);
#else
    throw std::runtime_error(
        "ONNX Runtime backend not available in this build");
#endif
}

std::vector<BaseLight> YoloDetector::postprocess(
    const std::vector<float>& output,
    const cv::Size& original_size,
    const LetterboxInfo& info,
    const cv::Mat& image,
    const Detector& shape_detector
)
{
    std::vector<BaseLight> detections;
    // Output shape is [1, N, 6]: x1, y1, x2, y2, confidence, class_id.
    const size_t output_rows = output.size() / 6;
    const float* data = output.data();
    const int num_detections = static_cast<int>(output_rows);

    struct Candidate
    {
        float x1, y1, x2, y2, confidence;
    };
    std::vector<Candidate> candidates;
    candidates.reserve(static_cast<size_t>(num_detections));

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

        candidates.push_back({x1, y1, x2, y2, confidence});
    }

    std::sort(
        candidates.begin(), candidates.end(),
        [](const Candidate& lhs, const Candidate& rhs) {
            return lhs.confidence > rhs.confidence;
        });

    auto iou = [](const Candidate& a, const Candidate& b) {
        const float inter_x1 = std::max(a.x1, b.x1);
        const float inter_y1 = std::max(a.y1, b.y1);
        const float inter_x2 = std::min(a.x2, b.x2);
        const float inter_y2 = std::min(a.y2, b.y2);
        const float inter_area =
            std::max(0.0f, inter_x2 - inter_x1) * std::max(0.0f, inter_y2 - inter_y1);
        const float area_a = (a.x2 - a.x1) * (a.y2 - a.y1);
        const float area_b = (b.x2 - b.x1) * (b.y2 - b.y1);
        const float union_area = area_a + area_b - inter_area;
        return union_area > 0.0f ? inter_area / union_area : 0.0f;
    };

    //过滤
    std::vector<Candidate> kept;
    kept.reserve(candidates.size());
    for (const auto& candidate : candidates)
    {
        bool suppressed = false;
        for (const auto& existing : kept)
        {
            if (iou(candidate, existing) > iou_threshold_)
            {
                suppressed = true;
                break;
            }
        }
        if (!suppressed)
            kept.push_back(candidate);
    }

    for (const auto& candidate : kept)
    {
        const float x1 = candidate.x1;
        const float y1 = candidate.y1;
        const float x2 = candidate.x2;
        const float y2 = candidate.y2;
        const float confidence = candidate.confidence;
        const cv::Rect2f bbox(x1, y1, x2 - x1, y2 - y1);
        BaseLight detection;
        detection.bbox = bbox;
        detection.confidence = confidence;

        const int roi_x = static_cast<int>(std::floor(x1));
        const int roi_y = static_cast<int>(std::floor(y1));
        const cv::Rect roi(
            roi_x,
            roi_y,
            static_cast<int>(std::ceil(x2)) - roi_x,
            static_cast<int>(std::ceil(y2)) - roi_y
        );
        const cv::Rect safe_roi = roi & cv::Rect(0, 0, image.cols, image.rows);
        const auto shapes =
            (safe_roi.width > 0 && safe_roi.height > 0)
                ? shape_detector.detect(image(safe_roi))
                : std::vector<BaseLight>{};
        if (!shapes.empty())
        {
            const cv::Point2f offset(
                static_cast<float>(safe_roi.x), static_cast<float>(safe_roi.y));
            detection.ellipse = shapes.front().ellipse;
            detection.ellipse.center += offset;
        }
        else
        {
            detection.ellipse = cv::RotatedRect(
                cv::Point2f((x1 + x2) / 2.0f, (y1 + y2) / 2.0f),
                cv::Size2f(bbox.width, bbox.height),
                0.0f
            );
        }
        detection.center = detection.ellipse.center;
        detections.push_back(detection);
    }
    return detections;

}

std::vector<BaseLight> YoloDetector::detect(
    const cv::Mat& image,
    const Detector& shape_detector
)
{
    std::vector<BaseLight> detections;
#ifdef DETECTOR_HAS_ONNXRUNTIME
    if (backend_ == Backend::OnnxRuntime && !session_)
        throw std::runtime_error("YOLO model not loaded");
#endif

    if (image.empty())
        return detections;

    LetterboxInfo info{};
    cv::Mat blob = preprocess(image, info);
    std::vector<float> output = inference(blob);
    return postprocess(output, image.size(), info, image, shape_detector);
}

}
