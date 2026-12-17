#include "ed_sensor_integration/kinect/segmodules/sam_seg_module.h"
#include "ed/kinect/labels.h"

#include <filesystem>
#include <utility>
#include <sam_onnx_ros/segmentation.hpp>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <yolo_onnx_ros/detection.hpp>
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdio>
#include <limits>
#include <optional>

namespace
{

std::string toLower(std::string str)
{
    std::transform(str.begin(), str.end(), str.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return str;
}

YOLO::Backend parseYoloBackend(const std::string& backend_str)
{
    const std::string normalized = toLower(backend_str);
    if (normalized == "tensorrt")
    {
        ROS_INFO("Using TensorRT backend for YOLO inference.");
        return YOLO::Backend::kTensorRT;
    }
    if (normalized == "onnx" || normalized == "onnxruntime")
        ROS_INFO("Using ONNX backend for YOLO inference.");
    else
        ROS_WARN("Unsupported YOLO backend '%s'. Defaulting to ONNX.", backend_str.c_str());
    return YOLO::Backend::kOnnx;
}

SEG::Backend parseSamBackend(const std::string& backend_str)
{
    const std::string normalized = toLower(backend_str);
    if (normalized == "tensorrt")
    {
        ROS_INFO("Using SpeedSAM (TensorRT) backend for SAM inference.");
        return SEG::Backend::kSpeedSam;
    }
    if (normalized == "onnx" || normalized == "onnxruntime")
        ROS_INFO("Using ONNX backend for SAM inference.");
    else
        ROS_WARN("Unsupported SAM backend '%s'. Defaulting to ONNX.", backend_str.c_str());
    return SEG::Backend::kOnnx;
}

}  // namespace

struct SamSegPipeline::Impl
{
    YoloWrapper yoloWrapper;
    LabelMap label_map;  // Empty: the labels of the model are used as they are
    DL_INIT_PARAM yolo_params;
    std::filesystem::path yolo_model_path;

    SamWrapper samWrapper;
    SEG::DL_INIT_PARAM sam_encoder_params;
    SEG::DL_INIT_PARAM sam_decoder_params;
    SEG::DL_RESULT sam_res;
    std::vector<SEG::DL_RESULT> resSam;
};

SamSegPipeline::SamSegPipeline() : pimpl_(std::make_unique<Impl>()), is_initialized_(false) {}

SamSegPipeline::~SamSegPipeline() = default;

void SamSegPipeline::initialize(tue::Configuration& config)
{
    if (is_initialized_.load(std::memory_order_acquire))
        return;

    ////////////////////////// YOLO INITIALIZATION //////////////////////////////////////
    std::string yolo_model;
    config.value("yolo_model", yolo_model);
    pimpl_->yolo_model_path = yolo_model;

    YOLO::Backend yolo_backend = YOLO::Backend::kOnnx;
    std::string yolo_backend_str;
    if (config.value("yolo_backend", yolo_backend_str, tue::config::OPTIONAL))
        yolo_backend = parseYoloBackend(yolo_backend_str);

    std::optional<float> yolo_confidence_threshold;
    double threshold;
    if (config.value("yolo_confidence_threshold", threshold, tue::config::OPTIONAL))
        yolo_confidence_threshold = static_cast<float>(threshold);

    std::tie(pimpl_->yoloWrapper, pimpl_->yolo_params) = Initialize(yolo_model, yolo_backend, yolo_confidence_threshold);

    if (pimpl_->yoloWrapper.classes.empty())
        ROS_WARN("YOLO model '%s' provides no class names: detections will have no type", yolo_model.c_str());

    ////////////////////////// LABEL MAP //////////////////////////////////////
    std::string label_map_file;
    if (config.value("label_map", label_map_file, tue::config::OPTIONAL))
    {
        std::string error;
        if (pimpl_->label_map.load(label_map_file, error))
        {
            std::string unmatched;
            std::size_t n_unmatched = 0;
            for (const std::string& label : pimpl_->yoloWrapper.classes)
            {
                if (pimpl_->label_map.lookup(label).kind == LabelTarget::NONE)
                {
                    unmatched += (n_unmatched++ ? ", " : "") + label;
                }
            }
            ROS_INFO("Label map '%s': %zu labels; %zu of the model's %zu labels match the object list. No type for: %s",
                     label_map_file.c_str(), pimpl_->label_map.size(),
                     pimpl_->yoloWrapper.classes.size() - n_unmatched, pimpl_->yoloWrapper.classes.size(),
                     unmatched.empty() ? "-" : unmatched.c_str());
        }
        else
        {
            ROS_ERROR("No label map: %s. Using the labels of the model as they are.", error.c_str());
        }
    }

    ////////////////////////// SAM INITIALIZATION //////////////////////////////////////
    std::string sam_encoder, sam_decoder;
    config.value("sam_encoder", sam_encoder);
    config.value("sam_decoder", sam_decoder);

    SEG::Backend sam_backend = SEG::Backend::kOnnx;
    std::string sam_backend_str;
    if (config.value("sam_backend", sam_backend_str, tue::config::OPTIONAL))
        sam_backend = parseSamBackend(sam_backend_str);

    std::tie(pimpl_->samWrapper, pimpl_->sam_encoder_params, pimpl_->sam_decoder_params, pimpl_->sam_res, pimpl_->resSam) = Initialize(sam_encoder, sam_decoder, sam_backend);

    // Publish initialized model state to readers in process().
    is_initialized_.store(true, std::memory_order_release);
}

SegmentationResult SamSegPipeline::process(const cv::Mat& img, const cv::Mat& depth_image, bool verbose)
{
    if (!is_initialized_.load(std::memory_order_acquire)) {
        ROS_WARN_THROTTLE(1.0, "SamSegPipeline is currently initializing in the background. Skipping frame...");
        SegmentationResult loading;
        loading.error = "the segmentation models are still loading";
        return loading;
    }
    try
    {
        return segment(img, depth_image, verbose);
    }
    catch (const std::exception& e)  // a model that fails (e.g. out of GPU memory) says so: no masks is not "nothing"
    {
        ROS_ERROR_STREAM_THROTTLE(1.0, "SamSegPipeline: the segmentation failed: " << e.what());  // each frame fails
        SegmentationResult failed;
        failed.error = std::string("the segmentation failed: ") + e.what();
        return failed;
    }
}

SegmentationResult SamSegPipeline::segment(const cv::Mat& img, const cv::Mat& depth_image, bool verbose)
{
    SegmentationResult seg_result;

    // Total pipeline timing
    auto pipeline_start = std::chrono::high_resolution_clock::now();

    ////////////////////////// YOLO INFERENCE //////////////////////////////////////
    auto yolo_infer_start = std::chrono::high_resolution_clock::now();

    std::vector<DL_RESULT> resYolo;
    resYolo = Detector(pimpl_->yoloWrapper, img);

    auto yolo_infer_end = std::chrono::high_resolution_clock::now();

    ////////////////////////// SAM INFERENCE //////////////////////////////////////
    pimpl_->sam_res.boxes.clear();
    pimpl_->resSam.clear();

    for (const auto& result : resYolo)
    {
        std::string yolo_class;
        if (!pimpl_->yoloWrapper.classes.empty() && result.classId >= 0 &&
            static_cast<size_t>(result.classId) < pimpl_->yoloWrapper.classes.size())
            yolo_class = pimpl_->yoloWrapper.classes[result.classId];

        // Translate the label into the object list: drop people and furniture, and give other detections the
        // object or category they are (no type when the label matches nothing)
        std::string type = yolo_class;
        if (!pimpl_->label_map.empty())
        {
            const LabelTarget target = pimpl_->label_map.lookup(yolo_class);
            if (target.kind == LabelTarget::DROP)
            {
                ROS_DEBUG("Dropping box for '%s' (label map)", yolo_class.c_str());
                continue;
            }
            type = target.name;
        }

        // Filter out boxes with no valid depth points within the target volume frustum
        if (!depth_image.empty())
        {
            // Compute intersection of the YOLO box with image bounds
            int x0 = std::max(0, result.box.x);
            int y0 = std::max(0, result.box.y);
            int x1 = std::min(depth_image.cols, result.box.x + result.box.width);
            int y1 = std::min(depth_image.rows, result.box.y + result.box.height);

            if (x1 <= x0 || y1 <= y0)
            {
                // Box lies entirely outside the depth image — reject
                ROS_WARN("Pre-filtering box for '%s' (entirely outside depth image bounds)", yolo_class.c_str());
                continue;
            }

            int w = x1 - x0;
            int h = y1 - y0;

            cv::Mat box_depth = depth_image(cv::Rect(x0, y0, w, h));
            // Count pixels that are positive and finite (non-zero, non-NaN, non-inf) — at least 30% of
            // the visible portion must have valid depth; lower threshold if too aggressive
            cv::Mat valid_mask = (box_depth > 0.0f) & (box_depth < std::numeric_limits<float>::infinity());
            if (cv::countNonZero(valid_mask) < 0.3 * w * h)
            {
                ROS_WARN("Pre-filtering box for '%s' (less than 30%% depth points within frustum volume)", yolo_class.c_str());
                continue;
            }
        }

        pimpl_->sam_res.boxes.push_back(result.box);
        seg_result.labels.push_back(type);
        seg_result.confidences.push_back(result.confidence);
        ROS_DEBUG("Confidence: %f", result.confidence);
        ROS_DEBUG("Class: %s, type: %s", yolo_class.c_str(), type.c_str());
        ROS_DEBUG("Class ID: %d", result.classId);
    }

    auto sam_infer_start = std::chrono::high_resolution_clock::now();

    SegmentAnything(pimpl_->samWrapper, pimpl_->sam_encoder_params, pimpl_->sam_decoder_params, img, pimpl_->resSam, pimpl_->sam_res);

    auto sam_infer_end = std::chrono::high_resolution_clock::now();

    auto pipeline_end = std::chrono::high_resolution_clock::now();

    // Compute latency measurements if requested
    if (verbose)
    {
        seg_result.latency.yolo_init_ms = 0.0;
        seg_result.latency.yolo_infer_ms = std::chrono::duration<double, std::milli>(yolo_infer_end - yolo_infer_start).count();
        seg_result.latency.sam_init_ms = 0.0;
        seg_result.latency.sam_infer_ms = std::chrono::duration<double, std::milli>(sam_infer_end - sam_infer_start).count();
        seg_result.latency.total_pipeline_ms = std::chrono::duration<double, std::milli>(pipeline_end - pipeline_start).count();

        ROS_WARN("\n=== Segmentation Pipeline Latency ===\n");
        ROS_WARN("  YOLO model:      %s", pimpl_->yolo_model_path.string().c_str());
        ROS_WARN("  YOLO infer:     %7.2f ms (%zu bboxs)\n", seg_result.latency.yolo_infer_ms, resYolo.size());
        ROS_WARN("  SAM infer:      %7.2f ms (%zu masks)\n", seg_result.latency.sam_infer_ms, pimpl_->resSam.empty() ? 0 : pimpl_->resSam.front().masks.size());
        ROS_WARN("  Total pipeline: %7.2f ms\n", seg_result.latency.total_pipeline_ms);
    }

    if (!pimpl_->resSam.empty())
    {
        seg_result.masks = std::move(pimpl_->resSam.front().masks);
    }
    seg_result.boxes = std::move(pimpl_->sam_res.boxes);


    // Verify 1:1 alignment between masks and labels.
    // Normally guaranteed because SAM processes boxes sequentially and pushes one mask per box.
    // If SAM failed for any box it pushes an empty placeholder (see sam_onnx_ros/src/utils.cpp),
    // so sizes should always match. If they don't, we cannot know which label belongs to which
    // mask — discard labels for this frame so objects are still detected but not mislabeled.
    if (seg_result.masks.size() != seg_result.labels.size())
    {
        ROS_WARN("SAM produced %zu masks for %zu YOLO boxes — alignment broken, discarding labels this frame",
                 seg_result.masks.size(), seg_result.labels.size());
        seg_result.labels.clear();
        seg_result.confidences.clear();
    }

    return seg_result;
}


void overlayMasksOnImage_(cv::Mat& rgb, const std::vector<cv::Mat>& masks)
{
    // Define colors in BGR format for OpenCV (high contrast)
    std::vector<cv::Scalar> colors = {
        cv::Scalar(0, 0, 255),     // Red
        cv::Scalar(0, 255, 0),     // Green
        cv::Scalar(255, 0, 0),     // Blue
        cv::Scalar(0, 255, 255),   // Yellow
        cv::Scalar(255, 0, 255),   // Magenta
        cv::Scalar(255, 255, 0),   // Cyan
        cv::Scalar(128, 0, 128),   // Purple
        cv::Scalar(0, 128, 128)    // Brown
    };

    // Create a copy for the overlay (preserves original for contours)
    cv::Mat overlay = rgb.clone();

    for (size_t i = 0; i < masks.size(); i++)
    {
        // Get a working copy of the mask
        cv::Mat working_mask = masks[i].clone();

        // Check if mask needs resizing
        if (working_mask.rows != rgb.rows || working_mask.cols != rgb.cols)
            cv::resize(working_mask, working_mask, rgb.size(), 0, 0, cv::INTER_NEAREST);

        // Ensure the mask is binary (values 0 or 255)
        if (cv::countNonZero((working_mask > 0) & (working_mask < 255)) > 0)
            cv::threshold(working_mask, working_mask, 127, 255, cv::THRESH_BINARY);

        // Use a different color for each mask
        cv::Scalar color = colors[i % colors.size()];

        // Create the colored overlay with this mask's specific color
        cv::Mat colorMask = cv::Mat::zeros(rgb.size(), CV_8UC3);
        colorMask.setTo(color, working_mask);

        // Add this mask's overlay to the combined overlay
        cv::addWeighted(overlay, 1.0, colorMask, 0.2, 0, overlay);

        // Find contours of the mask - use CHAIN_APPROX_NONE for most accurate contours
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(working_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

        // Draw double contours for better visibility (outer black, inner colored)
        cv::drawContours(rgb, contours, -1, cv::Scalar(0, 0, 0), 2); // Outer black border
        cv::drawContours(rgb, contours, -1, color, 1); // Inner colored line
    }

    // Apply the semi-transparent overlay with all masks
    cv::addWeighted(rgb, 0.7, overlay, 0.3, 0, rgb);
}
