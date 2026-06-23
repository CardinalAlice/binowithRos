#ifndef BINOCULAR_CAMERA_YAW_CALIBRATOR_HPP
#define BINOCULAR_CAMERA_YAW_CALIBRATOR_HPP

#include <atomic>
#include <vector>
#include <opencv2/core/types.hpp>

class DepthCal;

class YawCalibrator {
public:
    explicit YawCalibrator(float initial_yaw_deg = 29.7f);

    float getYawDeg() const { return camera_yaw_deg_; }
    void setYawDeg(float deg) { camera_yaw_deg_ = deg; }

    std::atomic<bool>& calibrationEnabled() { return calibration_enabled_; }

    bool calibrateStep(DepthCal& depth,
                       const std::vector<cv::Rect>& left_rects,
                       const std::vector<cv::Rect>& right_rects);

private:
    void resetOnAbort(const char* reason);

    float camera_yaw_deg_;
    int   iteration_count_ = 0;
    int   failure_count_ = 0;
    std::atomic<bool> calibration_enabled_{false};
    static constexpr int kMaxIterations = 3;
    static constexpr int kMaxFailures = 10;
};

#endif
