// //
// //相机坐标系变换到世界坐标系
// // Created by jiange on 2026/3/12.
// //

// #ifndef BINOCULAR_CAMERA_COORDINATE_TRANSFORMATION_H
// #define BINOCULAR_CAMERA_COORDINATE_TRANSFORMATION_H

// #define _USE_MATH_DEFINES
// #include <string>
// #include <iostream>
// #include <vector>
// #include <deque>
// #include <cmath>
// #include <stdexcept>
// #include "frecord.hpp"

// class TransformationCalculator {

// public:
//     explicit TransformationCalculator();
//     ~TransformationCalculator();
//     // 添加新的数据点
//     void addData(float x, float y, float z, uint64_t t, float yaw, bool is_volleyball);
//     //线形插值计算最新点
//     int calculateLatestData(float x, float y, float z, float yaw, uint64_t t);
//     // 清除所有数据
//     void clear();

//     struct DataPoint {
//         float x, y, z;
//         uint64_t t;
//         DataPoint(float x, float y, float z, uint64_t t) : x(x), y(y), z(z), t(t) {}
//     };

//     struct LidarPoint{
//         float x, y, z, yaw;
//         uint64_t t;
//         LidarPoint(float x, float y, float z, float yaw, uint64_t t) : x(x), y(y), z(z), yaw(yaw), t(t) {}
//     };

//     Recorder recorder6;
//     std::deque<DataPoint> VolleyballdataBuffer;
//     std::deque<LidarPoint> CoordinateDataBuffer;
//     DataPoint TransformedData;
// };

// #endif
// //BINOCULAR_CAMERA_COORDINATE_TRANSFORMATION_H
//
// Created by jiange on 2026/3/12.
//

//
//相机坐标系变换到世界坐标系
// Created by jiange on 2026/3/12.
//

// #ifndef BINOCULAR_CAMERA_COORDINATE_TRANSFORMATION_HPP
// #define BINOCULAR_CAMERA_COORDINATE_TRANSFORMATION_HPP

// #define _USE_MATH_DEFINES
// #include <string>
// #include <iostream>
// #include <vector>
// #include <deque>
// #include <cmath>
// #include <stdexcept>
// #include "frecord.hpp"
// #include <mutex>

// class TransformationCalculator {
// public:
//     explicit TransformationCalculator();
//     ~TransformationCalculator();
    
//     struct CoordinateData {
//         float x;
//         float y;
//         float yaw;
//         uint64_t timestamp;
//         CoordinateData(float x_ = 0.0f, float y_ = 0.0f, float yaw_ = 0.0f, uint64_t ts_ = 0ULL)
//             : x(x_), y(y_), yaw(yaw_), timestamp(ts_) {}
//     };
//     void addData(float x, float y, float yaw, uint64_t t);
//     void calculateTransform(DataInThreads& externalData);
//     void clear();

//     void assignXYZAndTimestampToExternalData(DataInThreads& externalData);


//     void getCoordinateData(DataInThreads& externalData);

//     static float degreesToRadians(float degrees);
    
//     struct CameraDataPoint {
//         float x, y, z;
//         uint64_t timestamp;
//         CameraDataPoint(float x_, float y_, float z_, uint64_t ts_)
//         : x(x_), y(y_), z(z_), timestamp(ts_) {}
//     };
    
//     CoordinateData coordinateData;
//     CameraDataPoint transformedData;
// private:

//     mutable std::mutex mtx;

// };



// #endif //BINOCULAR_CAMERA_COORDINATE_TRANSFORMATION_HPP
//
//相机坐标系变换到世界坐标系
// Created by jiange on 2026/3/12.
//

#ifndef BINOCULAR_CAMERA_COORDINATE_TRANSFORMATION_HPP
#define BINOCULAR_CAMERA_COORDINATE_TRANSFORMATION_HPP

#define _USE_MATH_DEFINES
#include <string>
#include <iostream>
#include <vector>
#include <deque>
#include <cmath>
#include <stdexcept>
#include "frecord.hpp"
#include <mutex>

class TransformationCalculator {
public:
    explicit TransformationCalculator();
    ~TransformationCalculator();

    void addData(float x, float y, float z, uint64_t t);
    bool calculateTransform();
    void clear();

    void assignXYZAndTimestampToExternalData(DataInThreads& externalData);

    struct CoordinateData {
        float x;
        float y;
        float yaw;
        float pitch;
        float roll;
        uint64_t timestamp;
        CoordinateData(float x_ = 0.0f, float y_ = 0.0f, float yaw_ = 0.0f, float pitch_ = 0.0f, float roll_ = 0.0f, uint64_t ts_ = 0ULL)
            : x(x_), y(y_), yaw(yaw_), pitch(pitch_), roll(roll_), timestamp(ts_) {}
    };

    struct CameraDataPoint {
        float x, y, z;
        uint64_t timestamp;
        CameraDataPoint(float x_, float y_, float z_, uint64_t ts_)
            : x(x_), y(y_), z(z_), timestamp(ts_) {}
    };
    
    CameraDataPoint changeFromCamera(float x, float y, float z, float pitch, float roll);
    void add(float x, float y, float yaw, float pitch, float roll, uint64_t timestamp);
    void print() const;
    bool findClosest(uint64_t target_t, CoordinateData& result) const;
    bool calculateTransform_ONEPOINT(float voll_x, float voll_y, float voll_z, uint64_t voll_t);

    CoordinateData getCoordinateData() const;

private:
    static float degreesToRadians(float degrees);


    std::deque<CameraDataPoint> volleyballDataBuffer;
    std::deque<CoordinateData> coordinateDataBuffer;
    CoordinateData coordinateData;
    CameraDataPoint transformedData;


    mutable std::mutex mtx;
    static const size_t MAX_SIZE = 64;
    const float camera_pitch = 28.6;   //初始俯仰角
    const double ball_radius = 105; // 球的半径，单位mm

    const double MoveToCenter_x = -470;
    const double MoveToCenter_y = 433;   
    const double MoveToCenter_z = -118; //相机光心到底盘中点地面的偏移量
};



#endif //BINOCULAR_CAMERA_COORDINATE_TRANSFORMATION_HPP