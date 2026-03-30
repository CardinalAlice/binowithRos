#ifndef NODE_HPP_
#define NODE_HPP_

#include <chrono>
#include <iostream>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include "tf2_ros/buffer.h"
#include <tf2/exceptions.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <fstream>
#include <iomanip>
#include <sstream>

#include "base_interfaces/msg/forprediction.hpp"
#include "base_interfaces/msg/lidar_data.hpp"
#include "coordinate_transformation.hpp"

class BinocularCameraNode : public rclcpp::Node
{
public:
    BinocularCameraNode() : Node("binocular_camera")
    {
        //初始化发布者
        publisher_ = this->create_publisher<base_interfaces::msg::Forprediction>("topic_binoCam", 10);
    }

    void publish_ball_info(uint64_t t, float x, float y, float z, float vx, float vy, float vz)
    {

        auto binoCam = base_interfaces::msg::Forprediction();
        binoCam.t = t;
        binoCam.x = x;
        binoCam.y = y;
        binoCam.z = z;
        binoCam.vx = vx;
        binoCam.vy = vy;
        binoCam.vz = vz;
        RCLCPP_INFO(this->get_logger(), "Publishing binoCam: t=%llu, x=%.2f, y=%.2f, z=%.2f, vx=%.2f, vy=%.2f, vz=%.2f",
                    binoCam.t, binoCam.x, binoCam.y, binoCam.z, binoCam.vx, binoCam.vy, binoCam.vz);
        publisher_ -> publish(binoCam);
    }
private:
    rclcpp::Publisher<base_interfaces::msg::Forprediction>::SharedPtr publisher_;
};

class BINO_Subscriber : public rclcpp::Node {
public:
    struct LidarData_{
        float x;
        float y;
        float z;
        float roll;
        float pitch;
        float yaw;
        uint64_t t;
    };

    BINO_Subscriber(TransformationCalculator& transObj)
        : Node("BINO_Subscriber"), transform_(transObj)
        {
            auto now = std::chrono::system_clock::now();
            auto time_t_now = std::chrono::system_clock::to_time_t(now);
            std::tm local_time = *std::localtime(&time_t_now);

            std::ostringstream filename_stream;
            filename_stream << "/home/pswaction/Action/CameraCode/binowithRos/record/"
                        << "lidar_data_" 
                        << std::put_time(&local_time, "%Y%m%d_%H%M%S") 
                        << ".csv";
        
            std::string filename = filename_stream.str();

            csv_file_.open(filename, std::ios::out | std::ios::app);

            if (!csv_file_.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "无法创建或打开 CSV 文件: %s", filename.c_str());
            } 
            else {
            RCLCPP_INFO(this->get_logger(), "成功创建数据文件: %s", filename.c_str());
            // 写入CSV表头
            csv_file_ << "x,y,z,roll,pitch,yaw,t\n"; 
            }

            subscription_ = this->create_subscription<base_interfaces::msg::LidarData>(
                "/lidar_data", 10, [this](const base_interfaces::msg::LidarData::SharedPtr LidarData) {
                    this->timeCallback(LidarData);
                }
            );
    }

    ~BINO_Subscriber() {
        if (csv_file_.is_open()) {
            csv_file_.close();
            RCLCPP_INFO(this->get_logger(), "CSV 文件已保存并关闭");
        }
    }

<<<<<<< Updated upstream
    bool popTimestamp(LidarData_ & LidarData){
        std::lock_guard<std::mutex> lock(mtx_);
        if(!coordinates_.empty()){
            LidarData = coordinates_.front();
            // std::cout << LidarData.x << "," << LidarData.y << "," << LidarData.z << "," << LidarData.roll << "," << LidarData.pitch << "," << LidarData.yaw << "," << LidarData.t << std::endl;
            coordinates_.clear();
            return true;
        }
        return false;
    }

private:
    void timeCallback(const base_interfaces::msg::LidarData::SharedPtr LidarData)
    {
        pushTimestamp(LidarData);
    }
    void pushTimestamp(const base_interfaces::msg::LidarData::SharedPtr msg){
        std::lock_guard<std::mutex> lock(mtx_);
        LidarData_ lidardata = {msg->x, msg->y, msg->z, msg->roll, msg->pitch, msg->yaw, msg->t};
        if (csv_file_.is_open()) {
                csv_file_ << lidardata.x << ","
                        << lidardata.y << ","
                        << lidardata.z << ","
                        << lidardata.roll << ","
                        << lidardata.pitch << ","
                        << lidardata.yaw << ","
                        << lidardata.t << "\n";
        }
        coordinates_.clear();
        coordinates_.push_back(lidardata);
=======
private:
    void timeCallback(const base_interfaces::msg::LidarData::SharedPtr LidarData)
    {
        transform_.addData(LidarData->x, LidarData->y, LidarData->yaw, LidarData->t);
        if (csv_file_.is_open()) {
                    csv_file_ << LidarData->x << ","
                            << LidarData->y << ","
                            << LidarData->yaw << ","
                            << LidarData->t << "\n";
        }
>>>>>>> Stashed changes
    }

    std::fstream csv_file_;
    rclcpp::Subscription<base_interfaces::msg::LidarData>::SharedPtr subscription_;

    TransformationCalculator& transform_;

};
#endif