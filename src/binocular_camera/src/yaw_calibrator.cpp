#include <algorithm>
#include <cmath>
#include <iostream>

#include "yaw_calibrator.hpp"
#include "depth_calculating.hpp"

YawCalibrator::YawCalibrator(float initial_yaw_deg)
    : camera_yaw_deg_(initial_yaw_deg) {}

void YawCalibrator::resetOnAbort(const char* reason) {
    std::cerr << "[Warning] Yaw calibration aborted: " << reason
              << " for " << kMaxFailures << " consecutive frames" << std::endl;
    iteration_count_ = 0;
    failure_count_ = 0;
    calibration_enabled_ = false;
}

bool YawCalibrator::calibrateStep(DepthCal& depth,
                                  const std::vector<cv::Rect>& left_rects,
                                  const std::vector<cv::Rect>& right_rects) {
    if (!calibration_enabled_.load()) return false;

    if (left_rects.size() < 2 || right_rects.size() < 2) {
        ++failure_count_;
        if (failure_count_ >= kMaxFailures) {
            resetOnAbort("insufficient rects");
            return true;
        }
        return false;
    }

    if (iteration_count_ == 0) {
        std::cout << "[YawCalib] Start calibration, current yaw = "
                  << camera_yaw_deg_ << " deg" << std::endl;
    }

    auto sortByArea = [](const cv::Rect& a, const cv::Rect& b) {
        return a.area() > b.area();
    };

    std::vector<cv::Rect> left_sorted(left_rects.begin(), left_rects.begin() + 2);
    std::sort(left_sorted.begin(), left_sorted.end(), sortByArea);
    cv::Rect near_left  = left_sorted[0];
    cv::Rect far_left   = left_sorted[1];

    std::vector<cv::Rect> right_sorted(right_rects.begin(), right_rects.begin() + 2);
    std::sort(right_sorted.begin(), right_sorted.end(), sortByArea);
    cv::Rect near_right = right_sorted[0];
    cv::Rect far_right  = right_sorted[1];

    float x1, y1, z1, x2, y2, z2;
    if (!depth.computeWorldCoords(
            cv::Rect2f(near_left), cv::Rect2f(near_right), x1, y1, z1) ||
        !depth.computeWorldCoords(
            cv::Rect2f(far_left), cv::Rect2f(far_right), x2, y2, z2)) {
        ++failure_count_;
        if (failure_count_ >= kMaxFailures) {
            resetOnAbort("triangulation failed");
            return true;
        }
        return false;
    }

    failure_count_ = 0;

    float delta = std::atan2(y1 - y2, z2 - z1);
    float delta_deg = delta * 180.0f / static_cast<float>(M_PI);
    if (std::abs(delta_deg) > 1.0f) {
        std::cerr << "[Warning] Yaw correction delta exceeds 1 deg: "
                  << delta_deg << " deg" << std::endl;
    }
    camera_yaw_deg_ += delta_deg;
    ++iteration_count_;

    if (iteration_count_ >= kMaxIterations) {
        std::cout << "[YawCalib] Calibration done, new yaw = "
                  << camera_yaw_deg_ << " deg" << std::endl;
        iteration_count_ = 0;
        failure_count_ = 0;
        calibration_enabled_ = false;
        return true;
    }
    return false;
}
