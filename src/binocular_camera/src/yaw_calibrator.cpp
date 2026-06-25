#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>

#include "yaw_calibrator.hpp"
#include "depth_calculating.hpp"

YawCalibrator::YawCalibrator(float initial_yaw_deg)
    : camera_yaw_deg_(initial_yaw_deg) {}

void YawCalibrator::resetOnAbort(const char* reason) {
    std::cerr << "[Warning] Yaw calibration aborted: " << reason
              << " for " << kMaxFailures << " consecutive frames" << std::endl;
    iteration_count_ = 0;
    failure_count_ = 0;
    yaw_samples_.clear();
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

    // 以左图置信度最高的两个框为基准，先在右图中做高度匹配，再在匹配的候选中做面积匹配
    struct MatchedPair {
        cv::Rect left;
        cv::Rect right;
    };
    std::vector<MatchedPair> pairs;
    std::vector<bool> right_used(right_rects.size(), false);
    constexpr float kHeightThresh = 0.1f;
    for (int i = 0; i < 2; ++i) {
        const cv::Rect& lr = left_rects[i];
        // Stage 1: 高度匹配 — 筛选高度相近的候选框
        std::vector<size_t> candidates;
        float min_hd = std::numeric_limits<float>::max();
        for (size_t j = 0; j < right_rects.size(); ++j) {
            if (right_used[j]) continue;
            float hd = std::abs(lr.height - right_rects[j].height) /
                       static_cast<float>(std::max(lr.height, right_rects[j].height));
            if (hd < min_hd) min_hd = hd;
            if (hd < kHeightThresh) candidates.push_back(j);
        }
        if (candidates.empty()) {
            for (size_t j = 0; j < right_rects.size(); ++j) {
                if (right_used[j]) continue;
                float hd = std::abs(lr.height - right_rects[j].height) /
                           static_cast<float>(std::max(lr.height, right_rects[j].height));
                if (hd <= min_hd + 1e-6f) candidates.push_back(j);
            }
        }
        // Stage 2: 面积匹配 — 在高度候选框中选面积最接近的
        int best_idx = static_cast<int>(candidates[0]);
        float best_ad = std::numeric_limits<float>::max();
        for (size_t j : candidates) {
            const cv::Rect& rr = right_rects[j];
            float ad = std::abs(lr.area() - rr.area()) /
                       static_cast<float>(std::max(lr.area(), rr.area()));
            if (ad < best_ad) {
                best_ad = ad;
                best_idx = static_cast<int>(j);
            }
        }
        right_used[best_idx] = true;
        pairs.push_back({lr, right_rects[best_idx]});
    }

    auto sortByArea = [](const MatchedPair& a, const MatchedPair& b) {
        return a.left.area() > b.left.area();
    };
    std::sort(pairs.begin(), pairs.end(), sortByArea);
    cv::Rect near_left  = pairs[0].left;
    cv::Rect near_right = pairs[0].right;
    cv::Rect far_left   = pairs[1].left;
    cv::Rect far_right  = pairs[1].right;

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
    yaw_samples_.push_back(camera_yaw_deg_);
    ++iteration_count_;

    if (std::abs(delta_deg) < kConvergenceThreshDeg ||
        iteration_count_ >= kMaxIterations) {
        float sum = 0.0f;
        for (float s : yaw_samples_) sum += s;
        camera_yaw_deg_ = sum / static_cast<float>(yaw_samples_.size());
        std::cout << "[YawCalib] Calibration done after " << iteration_count_
                  << " iterations, averaged yaw = "
                  << camera_yaw_deg_ << " deg" << std::endl;
        iteration_count_ = 0;
        failure_count_ = 0;
        yaw_samples_.clear();
        calibration_enabled_ = false;
        return true;
    }
    return false;
}
