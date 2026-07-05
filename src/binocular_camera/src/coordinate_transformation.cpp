// //
// // Created by jiange on 2026/3/12.
// //

// #include "coordinate_transformation.hpp"

// TransformationCalculator:: TransformationCalculator():TransformedData(0,0,0,0),recorder6("coordinate_transformation")
// {;}

// TransformationCalculator:: ~TransformationCalculator()
// {
//     this->clear();
// }

// void TransformationCalculator::addData(float x, float y, float z, uint64_t t, float yaw, bool is_volleyball){

//     if(is_volleyball){
//         this->VolleyballdataBuffer.push_back(DataPoint(x, y, z, t));
//         if (this->VolleyballdataBuffer.size() > 1) {
//             this->VolleyballdataBuffer.pop_front();
//         }
//     }
//     else{
//         this->CoordinateDataBuffer.push_back(LidarPoint(x, y, z, yaw, t));
//         // auto it = CoordinateDataBuffer.end();
//         // it--;
//         //         std::cout << it->t << std::endl;
//         if (this->CoordinateDataBuffer.size() > 100) {
//             this->CoordinateDataBuffer.pop_front();
//         }
//     }

// }

// //
// int TransformationCalculator::calculateLatestData(float x, float y, float z, float yaw, uint64_t t) {
//     if (this->VolleyballdataBuffer.empty()|| this->CoordinateDataBuffer.empty() ) {
//         addData(x, y, z, yaw, t, true);
//         return 1;
//     }
//     // 取最接近的1个点
//     auto it = this->CoordinateDataBuffer.end();
//     it--;
//     // auto it2 = this->VolleyballdataBuffer.end();
//     // it2--;
//     // int i=0;
//     // do
//     // {
        
//     //     if(it == CoordinateDataBuffer.begin()){
//     //         addData(x, y, z, yaw, t, true);   
//     //         std::cout << "777_" << it->t << std::endl;       
//     //         return 2;
//     //     }
//     //     it--;
//     //     i++;
//     //     std::cout << "999_" << it->t << std::endl;
//     // } while (it->t > t&&i<=6);
//         // std::cout << "666_" << t<< std::endl;

//     // float proportion = ( it->t - it2->t ) / t - it2->t;
//     float jiaodu = it->yaw * M_PI/180; 
           
//     recorder6.PushToRecord(it->t,"timestamp");
//     recorder6.PushToRecord(it->x,"x");
//     recorder6.PushToRecord(it->y,"y");
//     recorder6.PushToRecord(it->z,"z");

//     recorder6.PrintToFile();  

//     // this->TransformedData = DataPoint(it->x + (it2->x + (x - it2->x)*proportion)*cos(jiaodu) - (it2->y + (y - it2->y)*proportion)*sin(jiaodu),
//     //                                   it->y + (it2->x + (x - it2->x)*proportion)*sin(jiaodu) + (it2->y + (y - it2->y)*proportion)*cos(jiaodu),
//     //                                   it2->z + (z - it2->z)*proportion,
//     //                                   it->t);
//         this->TransformedData = DataPoint(it->x + x * cos(jiaodu) - z * sin(jiaodu),
//                                       y,
//                                       it->y + x * sin(jiaodu) + z * cos(jiaodu) ,
//                                       t);
//     addData(x, y, z, yaw, t, true);
//     return 3;
// }

// void TransformationCalculator:: clear() {
//     this->VolleyballdataBuffer.clear();
//     this->CoordinateDataBuffer.clear();
//     this->TransformedData = DataPoint(0,0,0,0);
// }
//
// Created by jiange on 2026/3/12.
//

// #include "coordinate_transformation.hpp"

// TransformationCalculator::TransformationCalculator()
//     : coordinateData(0.0f, 0.0f, 0.0f, 0ULL)
//     , transformedData(0.0f, 0.0f, 0.0f, 0ULL)
// {
// }

// TransformationCalculator::~TransformationCalculator() {
//     clear();
// }

// float TransformationCalculator::degreesToRadians(float degrees) {
//     return degrees * static_cast<float>(M_PI) / 180.0f;
// }

// // void TransformationCalculator::addData(float x, float y, float z, uint64_t t) {
// //     std::lock_guard<std::mutex> lock(mtx);
// //     volleyballDataBuffer.emplace_back(x, y, z, t);
// //     if (volleyballDataBuffer.size() > 2) {
// //         volleyballDataBuffer.pop_front();
// //     }
// // }

// void TransformationCalculator::addData(float x, float y, float yaw, uint64_t t) {
//     std::lock_guard<std::mutex> lock(mtx);
//     coordinateData = CoordinateData(x, y, yaw, t);
// }

// // bool TransformationCalculator::calculateTransform(CoordinateData& coordinatedata) {
// //     std::lock_guard<std::mutex> lock(mtx);

// //     if (volleyballDataBuffer.size() < 2) {
// //         std::cout << "缓冲区数据不足（至少需要2个点），无法计算" << std::endl;
// //         return false;
// //     }

// //     const CameraDataPoint& point1 = volleyballDataBuffer.front();
// //     const CameraDataPoint& point2 = volleyballDataBuffer.back();
// //     const CoordinateData& target = coordinatedata;
// //     const uint64_t t_target = target.timestamp;
// //     const float target_yaw_deg = target.yaw;

// //     const float t_delta = static_cast<float>(point2.timestamp - point1.timestamp);
// //     if (t_delta < 0.0001f) {
// //         std::cout << "两个数据点时间戳相同，无法计算" << std::endl;
// //         return false;
// //     }

// //     float ratio = static_cast<float>(t_target - point1.timestamp) / t_delta;
// //     const float target_yaw = degreesToRadians(target_yaw_deg);

// //     float interp_x = point1.x + (point2.x - point1.x) * ratio;
// //     float interp_y = point1.y + (point2.y - point1.y) * ratio;
// //     float interp_z = point1.z + (point2.z - point1.z) * ratio;

// //     float world_x = target.x + interp_x * cos(target_yaw) - interp_z * sin(target_yaw);
// //     float world_z = target.y + interp_x * sin(target_yaw) + interp_z * cos(target_yaw);
// //     float world_y = interp_y;

// //     transformedData = CameraDataPoint(world_x, world_y, world_z, t_target);


// //     return true;
// // }


// void TransformationCalculator::calculateTransform(DataInThreads& externalData) {
//     std::lock_guard<std::mutex> lock(mtx);

//     const uint64_t t_target = externalData.left_timestamp;
//     const float target_yaw_deg = externalData.coordinate_yaw;

//     const float target_yaw = degreesToRadians(target_yaw_deg);

//     float world_x = externalData.coordinate_x + externalData.x * cos(target_yaw) - externalData.z * sin(target_yaw);
//     float world_z = externalData.coordinate_y + externalData.x * sin(target_yaw) + externalData.z * cos(target_yaw);
//     float world_y = externalData.y;

//     transformedData = CameraDataPoint(world_x, world_y, world_z, t_target);
// }



// void TransformationCalculator::getCoordinateData(DataInThreads& externalData){
//     std::lock_guard<std::mutex> lock(mtx);
//     externalData.coordinate_x = coordinateData.x;
//     externalData.coordinate_y = coordinateData.y;
//     externalData.coordinate_yaw = coordinateData.yaw;
//     externalData.coordinate_t = coordinateData.timestamp;
// }

// // 核心修改：仅赋值xyz和timestamp，不触碰其他参数
// void TransformationCalculator::assignXYZAndTimestampToExternalData(DataInThreads& externalData) {
//     std::lock_guard<std::mutex> lock(mtx);
//     externalData.x = transformedData.x;
//     externalData.y = transformedData.y;
//     externalData.z = transformedData.z;
//     externalData.left_timestamp = transformedData.timestamp;
// }

// void TransformationCalculator::clear() {
//     coordinateData = CoordinateData(0.0f, 0.0f, 0.0f, 0ULL);
//     transformedData = CameraDataPoint(0.0f, 0.0f, 0.0f, 0ULL);
// }
//
// Created by jiange on 2026/3/12.
//

#include "coordinate_transformation.hpp"

TransformationCalculator::TransformationCalculator()
    : coordinateData(0.0f, 0.0f, 0.0f, 0ULL)
    , transformedData(0.0f, 0.0f, 0.0f, 0ULL)
{
}

TransformationCalculator::~TransformationCalculator() {
    clear();
}

float TransformationCalculator::degreesToRadians(float degrees) {
    return degrees * static_cast<float>(M_PI) / 180.0f;
}

void TransformationCalculator::addData(float x, float y, float z, uint64_t t) {
    // std::lock_guard<std::mutex> lock(mtx);
    volleyballDataBuffer.emplace_back(x, y, z, t);
    if (volleyballDataBuffer.size() > 2) {
        volleyballDataBuffer.pop_front();
    }
}

// bool TransformationCalculator::calculateTransform() {
//     if (volleyballDataBuffer.size() < 2) {
//         std::cerr << "缓冲区数据不足（至少需要2个点），无法计算" << std::endl;
//         return false;
//     }
//
//     const CameraDataPoint& point1 = volleyballDataBuffer.front();
//     const CameraDataPoint& point2 = volleyballDataBuffer.back();
//     const CoordinateData& target = coordinateData;
//     const uint64_t t_target = target.timestamp;
//     const float target_yaw_deg = target.yaw;
//
//     const float t_delta = static_cast<float>(point2.timestamp - point1.timestamp);
//     if (t_delta < 0.0001f) {
//         std::cerr << "两个数据点时间戳相同，无法计算" << std::endl;
//         return false;
//     }
//
//     float ratio = static_cast<float>(t_target - point1.timestamp) / t_delta;
//     const float target_yaw = degreesToRadians(target_yaw_deg);
//
//     float interp_x = point1.x + (point2.x - point1.x) * ratio;
//     float interp_y = point1.y + (point2.y - point1.y) * ratio;
//     float interp_z = point1.z + (point2.z - point1.z) * ratio;
//
//     float world_x = target.x + interp_x * cos(target_yaw) - interp_z * sin(target_yaw);
//     float world_z = target.y + interp_x * sin(target_yaw) + interp_z * cos(target_yaw);
//     float world_y = interp_y;
//
//     transformedData = CameraDataPoint(world_x, world_y, world_z, t_target);
//
//
//     return true;
// }

TransformationCalculator::CameraDataPoint TransformationCalculator::changeFromCamera(float x, float y, float z, float pitch, float roll){
    float cam_pitch = degreesToRadians( camera_pitch + pitch );
    float DisToOrigin = std::sqrt(x * x + y * y + z * z);
    const float center_x = x + ball_radius * x / DisToOrigin;
    const float center_y = y + ball_radius * y / DisToOrigin;
    const float center_z = z + ball_radius * z / DisToOrigin;
    // float DisToCenter = std::sqrt(center_x * center_x + center_y * center_y + center_z * center_z);
    float ori_x = center_x;
    float ori_y = cos(cam_pitch) * center_y + sin(cam_pitch) * center_z;
    float ori_z = - sin(cam_pitch) * center_y + cos(cam_pitch) * center_z;
    
    float voll_y = cos(roll) * ori_y + sin(roll) * ori_x;
    float voll_x = -sin(roll) * ori_y + cos(roll) * ori_x;

    return CameraDataPoint(voll_x + MoveToCenter_x, voll_y + MoveToCenter_y, ori_z + MoveToCenter_z, 666);
    // return CameraDataPoint(ori_x + MoveToCenter_x, ori_y + MoveToCenter_y, ori_z + MoveToCenter_z, 666);
}

bool TransformationCalculator::calculateTransform_ONEPOINT(float voll_x, float voll_y, float voll_z, uint64_t voll_t) {

    const uint64_t t_target = voll_t;
    if (findClosest(t_target, coordinateData))
    {
        const CoordinateData& target = coordinateData;
        const float target_yaw = degreesToRadians(target.yaw);
        const float target_roll = degreesToRadians(target.roll);

        // const CameraDataPoint hajizhen = changeFromCamera(voll_x, voll_y, voll_z, target.pitch, target_roll);

        float world_x = target.x + voll_x * cos(target_yaw) - voll_z * sin(target_yaw);
        float world_z = target.y + voll_x * sin(target_yaw) + voll_z * cos(target_yaw);
        float world_y = voll_y;
        
        // std::cout << "(" << hajizhen.x << ", " << hajizhen.y << ", " << hajizhen.z << ")" << std::endl;
        // std::cout <<  target.timestamp << "," << t_target  << std::endl;
        // std::cout << "(" << target.yaw << ", " << target.pitch << ", " << target.roll << ")" << std::endl;
        
        transformedData = CameraDataPoint(world_x, world_y, world_z, t_target);
        return true;
    }
    // std::cout << "无定位系统数据" << std::endl;
    return false;
}

void TransformationCalculator::add(float x, float y, float yaw, float pitch, float roll, uint64_t timestamp) {
    std::lock_guard<std::mutex> lock(mtx);
    if (coordinateDataBuffer.size() == MAX_SIZE) {
        coordinateDataBuffer.pop_front();                 // 移除最老数据
    }
    coordinateDataBuffer.emplace_back(x, y, yaw, pitch, roll, timestamp);
}

bool TransformationCalculator::findClosest(uint64_t target_t, CoordinateData& result) const {
    std::lock_guard<std::mutex> lock(mtx);
    if (coordinateDataBuffer.empty()) {
        return false;
    }

    auto it = std::min_element(coordinateDataBuffer.begin(), coordinateDataBuffer.end(),
        [target_t](const CoordinateData& a, const CoordinateData& b) {
            uint64_t diffA = (a.timestamp > target_t) ? (a.timestamp - target_t) : (target_t - a.timestamp);
            uint64_t diffB = (b.timestamp > target_t) ? (b.timestamp - target_t) : (target_t - b.timestamp);
            return diffA < diffB;
        });

    result = *it;
    return true;
}

void TransformationCalculator::print() const {
    for (const auto& d : coordinateDataBuffer) {
        std::cout << "timestamp=" << d.timestamp
                  << " (x=" << d.x << ", y=" << d.y << ", yaw=" << d.yaw << ", pitch=" << d.pitch << ", roll=" << d.roll << ")\n";
    }
}

TransformationCalculator::CoordinateData TransformationCalculator::getCoordinateData() const {
    return coordinateData;
}

// 核心修改：仅赋值xyz和timestamp，不触碰其他参数
void TransformationCalculator::assignXYZAndTimestampToExternalData(DataInThreads& externalData) {
    externalData.x = transformedData.x;
    externalData.y = transformedData.y;
    externalData.z = transformedData.z;
    externalData.left_timestamp = transformedData.timestamp;
}

void TransformationCalculator::clear() {
    volleyballDataBuffer.clear();
    coordinateData = CoordinateData(0.0f, 0.0f, 0.0f, 0ULL);
    transformedData = CameraDataPoint(0.0f, 0.0f, 0.0f, 0ULL);
}