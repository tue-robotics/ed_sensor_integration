#pragma once

#include <opencv2/core.hpp>

#include <geolib/datatypes.h>
#include <ros/publisher.h>
#include <tue/config/configuration.h>

#include "ed/kinect/entity_update.h"

#include <atomic>
#include <memory>
#include <string>
#include <utility>
#include <vector>

/**
 * @brief Latency measurements for the segmentation pipeline subsystems.
 *        All times are in milliseconds.
 */
struct SegmentationLatency
{
    double yolo_init_ms = 0.0;    // YOLO model initialization time
    double yolo_infer_ms = 0.0;   // YOLO inference time
    double sam_init_ms = 0.0;     // SAM model initialization time
    double sam_infer_ms = 0.0;    // SAM inference time
    double total_pipeline_ms = 0.0; // Total pipeline time
};

/**
 * @brief Result of the segmentation pipeline containing masks, bounding boxes,
 *        and YOLO classification info for each detected object.
 */
struct SegmentationResult
{
    std::vector<cv::Mat> masks;
    std::vector<cv::Rect> boxes;
    std::vector<std::string> labels;      // Type per detection: object or category of the object list (label_map), or
                                          // the YOLO class name without a label map; empty when it matches nothing
    std::vector<float> confidences;       // YOLO confidence per detection
    SegmentationLatency latency;          // Timing measurements (populated when verbose=true)
    std::string error;                    // Why nothing could be segmented, e.g. "the segmentation models are still
                                          // loading"; empty when the models ran (then no masks means nothing seen)
};

/**
 * @brief Segmentation pipeline class that maintains YOLO and SAM models state.
 *        This prevents initializing heavy models iteratively on every frame.
 */
class SamSegPipeline
{
public:
    SamSegPipeline();
    ~SamSegPipeline();

    /**
     * @brief Initialize the YOLO and SAM models from configuration.
     * @param config Configuration containing model paths, and optionally 'yolo_confidence_threshold' and
     *        'label_map' (the translation of the model's labels into the object list, see labels.h). Example:
     *
     *            yolo_model: .../yolo26m/yolo26m.trt
     *            yolo_confidence_threshold: 0.4
     *            label_map: ~/.ros/detector_label_map.yaml
     *
     *        With a label map it logs how many labels of the model match the object list, e.g. "Label map '...': 59
     *        labels; 14 of the model's 80 labels match the object list. No type for: bicycle, car, ..."
     */
    void initialize(tue::Configuration& config);

    /**
     * @brief Process the input image and generate segmentation masks.
     * @param img The input RGB image to segment.
     * @param depth_image Optionally, the filtered depth image to ignore bounding boxes outside our point cloud frustum.
     * @param verbose If true, measure and populate latency timings ('verbose' of the rgbd plugin's segmenter
     *        configuration, passed on by Updater and Segmenter).
     * @return SegmentationResult The generated masks, bounding boxes, labels, and confidences. Detections whose label
     *         the label map drops (people, furniture) are not segmented. Before initialize() has finished, or when a
     *         model throws (e.g. out of GPU memory): no masks, and `error` says why.
     */
    SegmentationResult process(const cv::Mat& img, const cv::Mat& depth_image = cv::Mat(), bool verbose = false);

private:
    //! The detection and segmentation of one image, by models that are loaded; may throw what the models throw
    SegmentationResult segment(const cv::Mat& img, const cv::Mat& depth_image, bool verbose);

    struct Impl;
    std::unique_ptr<Impl> pimpl_;
    std::atomic<bool> is_initialized_;
};

/**
 * @brief Overlay segmentation masks on the RGB image for visualization purposes.
 *
 * @param rgb The RGB image to overlay masks on.
 * @param masks The segmentation masks to overlay.
 */
void overlayMasksOnImage_(cv::Mat& rgb, const std::vector<cv::Mat>& masks);
