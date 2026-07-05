#ifndef BINOCULAR_CAMERA_YAW_CALIBRATOR_HPP
#define BINOCULAR_CAMERA_YAW_CALIBRATOR_HPP

#include <atomic>
#include <fstream>
#include <string>
#include <vector>
#include <opencv2/core/types.hpp>

class DepthCal;

class YawCalibrator {
public:
    explicit YawCalibrator(float initial_yaw_deg = 29.7f);

    float getYawDeg() const { return camera_yaw_deg_; }

    bool loadYaw(const std::string& filepath);

    void setLogDir(const std::string& dir);

    std::atomic<bool>& calibrationEnabled() { return calibration_enabled_; }

    bool calibrateStep(DepthCal& depth,
                       const std::vector<cv::Rect>& left_rects,
                       const std::vector<cv::Rect>& right_rects);

private:
    struct MatchedPair {
        cv::Rect left;
        cv::Rect right;
    };

    void setYawDeg(float deg) { camera_yaw_deg_ = deg; }
    void saveYaw() const;
    void resetOnAbort(const char* reason);
    void log(const std::string& msg) const;

    bool matchDetections(const std::vector<cv::Rect>& left_rects,
                         const std::vector<cv::Rect>& right_rects,
                         MatchedPair& near_pair,
                         MatchedPair& far_pair) const;

    bool computeDeltaDeg(DepthCal& depth,
                         const MatchedPair& near_pair,
                         const MatchedPair& far_pair,
                         float& delta_deg) const;

    std::string calib_file_path_;  // set by loadYaw()
    std::string log_dir_;
    std::string fifo_path_;
    mutable std::ofstream log_file_;
    float camera_yaw_deg_;
    int   calibration_round_ = 0;
    int   failure_count_ = 0;
    int   total_frames_ = 0;
    std::vector<float> delta_samples_;
    std::atomic<bool> calibration_enabled_{false};
    static constexpr int kFramesPerRound = 5;
    static constexpr int kMaxRounds = 3;
    static constexpr int kMaxFailures = 10;
    static constexpr int kMaxTotalFrames = 200;
    static constexpr float kConvergenceThreshDeg = 0.05f;
    static constexpr float kMaxDeltaPerStepDeg = 1.0f;
};

#endif
