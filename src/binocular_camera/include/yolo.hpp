#ifndef BINOCULAR_CAMERA_YOLOCUDA_HPP
#define BINOCULAR_CAMERA_YOLOCUDA_HPP

#include "common.hpp"

#include <numeric>
#include <string>
#include <vector>
#include <NvInfer.h>
#include <opencv2/opencv.hpp>
#include <opencv2/core/cuda_stream_accessor.hpp>

#include "frecord.hpp"


class YOLO {
public:
    explicit YOLO(const std::string& engine_file_path);
    ~YOLO();

private:
    const cv::Size srcSize_ = cv::Size(1200, 1920);
    const cv::Size inferSize_ = cv::Size(640, 640);
    struct RoiState {
        bool     has_detection = false;
        cv::Rect bbox;
        cv::Rect crop_rect;
    };

    int                          num_bindings;
    int                          num_inputs = 0;
    int                          num_outputs = 0;
    std::vector<det::Binding>    input_bindings;
    std::vector<det::Binding>    output_bindings;
    std::vector<void*>           host_ptrs;
    std::vector<void*>           device_ptrs;
    nvinfer1::ICudaEngine*       engine  = nullptr;
    nvinfer1::IRuntime*          runtime = nullptr;
    nvinfer1::IExecutionContext* context = nullptr;
    cudaStream_t                 stream_ = nullptr;
    cv::cuda::Stream             cv_stream_;
    Logger                       gLogger{nvinfer1::ILogger::Severity::kERROR};

    cv::cuda::GpuMat             inferMat_;
    cv::cuda::GpuMat             cropSrcView_;
    cv::cuda::GpuMat             letteredMat_;
    cv::cuda::GpuMat             resizedMat_;
    cv::cuda::GpuMat             preprocessTempMat_;
    cv::cuda::GpuMat             resizedRoiView_;
    cv::cuda::GpuMat             letterboxRoiView_;
    std::vector<cv::cuda::GpuMat> chw_rgb_;
    det::PreParam                pparam_;
    RoiState                     roi_state_;
    int                          num_labels_ = 1;
    float                        score_thres_ = 0.70f;
    float                        iou_thres_ = 0.45f;
    inline static bool           debug_draw_ = false;

public:
    std::vector<det::Object> detectBall(const cv::cuda::GpuMat& image, bool enableCrop);
    void getDetections(const cv::cuda::GpuMat& image, std::vector<cv::Rect>& results, int maxCount, bool enableCrop);
    cv::Rect getCropRect() const;
    void downloadLetteredMat(cv::Mat& output);
    static void enableDebugDraw(bool v) { debug_draw_ = v; }


private:
    void preprocess(const cv::cuda::GpuMat& srcImg, bool enableCrop);
    bool cropAndRoi(const cv::cuda::GpuMat& srcImg);
    void letterbox(const cv::cuda::GpuMat& srcImg);
    void blobInGpu(const cv::cuda::GpuMat& srcImg);
    void infer();
    std::vector<det::Object> postprocessBall();
    void drawDetectionsOnLetteredMat(const std::vector<cv::Rect>& lettered_bboxes,
                                     int best_idx);
    float computeIoU(const cv::Rect& a, const cv::Rect& b) const;
    std::vector<int> nms(const std::vector<cv::Rect>& bboxes,
                         const std::vector<float>& scores,
                         float iou_threshold) const;
};

#endif //BINOCULAR_CAMERA_YOLOCUDA_HPP
