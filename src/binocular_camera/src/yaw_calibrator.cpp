#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

#include "yaw_calibrator.hpp"
#include "depth_calculating.hpp"

YawCalibrator::YawCalibrator(float initial_yaw_deg)
    : camera_yaw_deg_(initial_yaw_deg) {}

void YawCalibrator::setLogDir(const std::string& dir) {
    log_dir_ = dir;
    std::filesystem::create_directories(log_dir_);

    // 创建 FIFO（已存在则忽略）
    fifo_path_ = log_dir_ + "/calib_yaw_fifo";
    if (mkfifo(fifo_path_.c_str(), 0666) != 0 && errno != EEXIST) {
        std::cerr << "[YawCalib] Warning: Failed to create FIFO: "
                  << fifo_path_ << ": " << std::strerror(errno) << std::endl;
    }

    const auto now = std::chrono::system_clock::now();
    const auto tt = std::chrono::system_clock::to_time_t(now);
    std::tm local_tm{};
    localtime_r(&tt, &local_tm);

    std::ostringstream oss;
    oss << log_dir_ << "/yaw_calib_"
        << std::put_time(&local_tm, "%Y%m%d_%H%M%S") << ".log";

    log_file_.open(oss.str(), std::ios::out | std::ios::app);
    if (!log_file_.is_open()) {
        std::cerr << "[YawCalib] Warning: Failed to open log file: "
                  << oss.str() << std::endl;
    }
}

void YawCalibrator::log(const std::string& msg) const {
    // 写日志文件
    if (log_file_.is_open()) {
        log_file_ << msg << std::endl;
    }

    // 非阻塞写 FIFO — 没人读则静默丢弃
    if (!fifo_path_.empty()) {
        int fd = open(fifo_path_.c_str(), O_WRONLY | O_NONBLOCK);
        if (fd >= 0) {
            std::string line = msg + "\n";
            write(fd, line.c_str(), line.size());
            close(fd);
        }
    }
}

bool YawCalibrator::loadYaw(const std::string& filepath) {
    calib_file_path_ = filepath;
    std::ifstream ifs(filepath);
    if (!ifs.is_open()) {
        {
            std::ostringstream oss;
            oss << "[YawCalib] No calibration file, using default yaw = "
                << camera_yaw_deg_ << " deg";
            log(oss.str());
        }
        return false;
    }
    float val;
    if (!(ifs >> val)) {
        {
            std::ostringstream oss;
            oss << "[Warning] Failed to parse yaw calibration file, "
                   "using default yaw = "
                << camera_yaw_deg_ << " deg";
            log(oss.str());
        }
        return false;
    }
    camera_yaw_deg_ = val;
    {
        std::ostringstream oss;
        oss << "[YawCalib] Loaded yaw from file: " << val << " deg";
        log(oss.str());
    }
    return true;
}

void YawCalibrator::saveYaw() const {
    if (calib_file_path_.empty()) { return; }
    std::ofstream ofs(calib_file_path_);
    if (!ofs.is_open()) {
        {
            std::ostringstream oss;
            oss << "[Warning] Failed to save yaw to " << calib_file_path_;
            log(oss.str());
        }
        return;
    }
    ofs << camera_yaw_deg_ << std::endl;
    {
        std::ostringstream oss;
        oss << "[YawCalib] Saved yaw to file: " << camera_yaw_deg_ << " deg";
        log(oss.str());
    }
}

// ---- private helpers -------------------------------------------------------

void YawCalibrator::resetOnAbort(const char* reason) {
    {
        std::ostringstream oss;
        oss << "[Warning] Yaw calibration aborted: " << reason
            << " for " << kMaxFailures << " consecutive frames";
        log(oss.str());
    }
    calibration_round_ = 0;
    failure_count_ = 0;
    total_frames_ = 0;
    delta_samples_.clear();
    calibration_enabled_ = false;
}

bool YawCalibrator::matchDetections(
        const std::vector<cv::Rect>& left_rects,
        const std::vector<cv::Rect>& right_rects,
        MatchedPair& near_pair,
        MatchedPair& far_pair) const {
    if (left_rects.size() < 2 || right_rects.size() < 2) return false;

    // 以左图置信度最高的两个框为基准，先在右图中做高度匹配，再在候选中做面积匹配
    constexpr float kHeightThresh = 0.1f;
    std::vector<MatchedPair> pairs;
    std::vector<bool> right_used(right_rects.size(), false);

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

    // 按左框面积降序 → 面积大者为近球对
    std::sort(pairs.begin(), pairs.end(),
              [](const MatchedPair& a, const MatchedPair& b) {
                  return a.left.area() > b.left.area();
              });
    near_pair = pairs[0];
    far_pair  = pairs[1];
    return true;
}

bool YawCalibrator::computeDeltaDeg(DepthCal& depth,
                                    const MatchedPair& near_pair,
                                    const MatchedPair& far_pair,
                                    float& delta_deg) const {
    float x1, y1, z1, x2, y2, z2;
    if (!depth.computeWorldCoords(
            cv::Rect2f(near_pair.left), cv::Rect2f(near_pair.right),
            x1, y1, z1) ||
        !depth.computeWorldCoords(
            cv::Rect2f(far_pair.left), cv::Rect2f(far_pair.right),
            x2, y2, z2)) {
        return false;
    }

    float delta = std::atan2(y1 - y2, z2 - z1);
    delta_deg = delta * 180.0f / static_cast<float>(M_PI);
    return true;
}

// ---- public interface ------------------------------------------------------

bool YawCalibrator::calibrateStep(DepthCal& depth,
                                  const std::vector<cv::Rect>& left_rects,
                                  const std::vector<cv::Rect>& right_rects) {
    if (!calibration_enabled_.load()) return false;

    ++total_frames_;
    if (total_frames_ > kMaxTotalFrames) {
        resetOnAbort("total frame timeout");
        return true;
    }

    if (calibration_round_ == 0 && delta_samples_.empty()) {
        std::ostringstream oss;
        oss << "[YawCalib] Start calibration, current yaw = "
            << camera_yaw_deg_ << " deg";
        log(oss.str());
    }
    if (delta_samples_.empty()) {
        std::ostringstream oss;
        oss << "[YawCalib] Round " << (calibration_round_ + 1)
            << "/" << kMaxRounds;
        log(oss.str());
    }

    MatchedPair near_pair, far_pair;
    if (!matchDetections(left_rects, right_rects, near_pair, far_pair)) {
        ++failure_count_;
        if (failure_count_ >= kMaxFailures) {
            resetOnAbort("insufficient rects");
            return true;
        }
        return false;
    }

    float delta_deg;
    if (!computeDeltaDeg(depth, near_pair, far_pair, delta_deg)) {
        ++failure_count_;
        if (failure_count_ >= kMaxFailures) {
            resetOnAbort("triangulation failed");
            return true;
        }
        return false;
    }

    failure_count_ = 0;

    if (delta_deg > kMaxDeltaPerStepDeg) {
        {
            std::ostringstream oss;
            oss << "[Warning] Yaw correction delta clamped: "
                << delta_deg << " -> " << kMaxDeltaPerStepDeg << " deg";
            log(oss.str());
        }
        delta_deg = kMaxDeltaPerStepDeg;
    } else if (delta_deg < -kMaxDeltaPerStepDeg) {
        {
            std::ostringstream oss;
            oss << "[Warning] Yaw correction delta clamped: "
                << delta_deg << " -> -" << kMaxDeltaPerStepDeg << " deg";
            log(oss.str());
        }
        delta_deg = -kMaxDeltaPerStepDeg;
    }
    delta_samples_.push_back(delta_deg);

    if (delta_samples_.size() >= static_cast<size_t>(kFramesPerRound)) {
        float sum = 0.0f;
        for (float d : delta_samples_) sum += d;
        float avg_delta = sum / static_cast<float>(delta_samples_.size());
        camera_yaw_deg_ += avg_delta;

        {
            std::ostringstream oss;
            oss << "[YawCalib] Round " << (calibration_round_ + 1)
                << " done, avg delta = " << avg_delta
                << " deg, new yaw = " << camera_yaw_deg_ << " deg";
            log(oss.str());
        }

        delta_samples_.clear();
        ++calibration_round_;

        if (std::abs(avg_delta) < kConvergenceThreshDeg ||
            calibration_round_ >= kMaxRounds) {
            {
                std::ostringstream oss;
                oss << "[YawCalib] Calibration done after "
                    << calibration_round_ << " rounds, final yaw = "
                    << camera_yaw_deg_ << " deg";
                log(oss.str());
            }
            saveYaw();
            calibration_round_ = 0;
            failure_count_ = 0;
            total_frames_ = 0;
            delta_samples_.clear();
            calibration_enabled_ = false;
            return true;
        }
    }
    return false;
}
