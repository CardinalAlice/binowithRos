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
#include <fstream>
#include <iomanip>
#include <sstream>
#include "coordinate_transformation.hpp"


#include "base_interfaces/msg/forprediction.hpp"
#include "base_interfaces/msg/pos_data.hpp"

class BinocularCameraNode : public rclcpp::Node
{
public:
    BinocularCameraNode() : Node("binocular_camera")
    {
        auto now = std::chrono::system_clock::now();
        auto time_t_now = std::chrono::system_clock::to_time_t(now);
        std::tm local_time = *std::localtime(&time_t_now);

        std::ostringstream filename_stream_ros;
        filename_stream_ros << "/home/action/code/2026_Volleyball_PC/record/bicamera_data_push/"
                        << "bi_data_" 
                        << std::put_time(&local_time, "%Y%m%d_%H%M%S") 
                        << ".csv";
        
            std::string filename_ros = filename_stream_ros.str();

            csv_file_out.open(filename_ros, std::ios::out | std::ios::app);

            if (!csv_file_out.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "无法创建或打开 CSV 文件: %s", filename_ros.c_str());
            } 
            else {
            RCLCPP_INFO(this->get_logger(), "成功创建数据文件: %s", filename_ros.c_str());
            // 写入CSV表头
            csv_file_out << "t,x,y,z,vx,vy,vz\n"; 
            }

        std::ostringstream filename_stream_record;
        filename_stream_record << "/home/action/code/2026_Volleyball_PC/record/bicamera_data_withzero/"
                        << "bi_data_" 
                        << std::put_time(&local_time, "%Y%m%d_%H%M%S") 
                        << ".csv";
        
            std::string filename_record = filename_stream_record.str();

            csv_file_record.open(filename_record, std::ios::out | std::ios::app);

            if (!csv_file_record.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "无法创建或打开 CSV 文件: %s", filename_record.c_str());
            } 
            else {
            RCLCPP_INFO(this->get_logger(), "成功创建数据文件: %s", filename_record.c_str());
            // 写入CSV表头
            csv_file_record << "t,x,y,z,vx,vy,vz\n"; 
            }

        //初始化发布者
        publisher_ = this->create_publisher<base_interfaces::msg::Forprediction>("topic_binoCam", 10);
    }

    ~BinocularCameraNode() {
        if (csv_file_out.is_open()) {
            csv_file_out.close();
            RCLCPP_INFO(this->get_logger(), "CSV_ros 文件已保存并关闭");
        }
        if (csv_file_record.is_open()) {
            csv_file_record.close();
            RCLCPP_INFO(this->get_logger(), "CSV_record 文件已保存并关闭");
        }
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
        if (csv_file_out.is_open()) {
                csv_file_out << binoCam.t << ","
                            << binoCam.x << ","
                            << binoCam.y << ","
                            << binoCam.z << ","
                            << binoCam.vx << ","
                            << binoCam.vy << ","
                            << binoCam.vz << "\n";
            }
        // RCLCPP_INFO(this->get_logger(), "Publishing binoCam: t=%llu, x=%.2f, y=%.2f, z=%.2f, vx=%.2f, vy=%.2f, vz=%.2f",
        //             binoCam.t, binoCam.x, binoCam.y, binoCam.z, binoCam.vx, binoCam.vy, binoCam.vz);
        publisher_ -> publish(binoCam);
    }

    void record_ball_info(uint64_t t, float x, float y, float z, float vx, float vy, float vz)
    {
        if (csv_file_record.is_open()) {
                csv_file_record << t << ","
                                << x << ","
                                << y << ","
                                << z << ","
                                << vx << ","
                                << vy << ","
                                << vz << "\n";
            }
    }
private:
    rclcpp::Publisher<base_interfaces::msg::Forprediction>::SharedPtr publisher_;
    std::fstream csv_file_out;
    std::fstream csv_file_record;
};

class BINO_Subscriber : public rclcpp::Node {
public:
    struct ppsData_{
        float x;
        float y;
        float yaw;
        uint64_t t;
    };

    BINO_Subscriber(TransformationCalculator& transformObj)
        : Node("BINO_Subscriber"), transform_(transformObj)
        {
            auto now = std::chrono::system_clock::now();
            auto time_t_now = std::chrono::system_clock::to_time_t(now);
            std::tm local_time = *std::localtime(&time_t_now);

            std::ostringstream filename_stream;
            filename_stream << "/home/action/code/2026_Volleyball_PC/record/lidar_data_pop/"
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
            csv_file_ << "x,y,yaw,accz,t\n"; 
            }

            subscription_ = this->create_subscription<base_interfaces::msg::PosData>(
                "pps_data", 10, [this](const base_interfaces::msg::PosData::SharedPtr PosData) {
                    this->timeCallback(PosData);
                }
            );
    }

    ~BINO_Subscriber() {
        if (csv_file_.is_open()) {
            csv_file_.close();
            RCLCPP_INFO(this->get_logger(), "CSV 文件已保存并关闭");
        }
    }


private:
    void timeCallback(const base_interfaces::msg::PosData::SharedPtr msg)
    {
        transform_.add(msg->x, msg->y, msg->yaw, msg->accz, msg->w3, msg->stamps);
        if (csv_file_.is_open()) {
                csv_file_ << msg->x << ","
                            << msg->y << ","
                            << msg->yaw << ","
                            << msg->accz << ","
                            << msg->w3 << ","
                            << msg->stamps << "\n";
            }
    }

    std::fstream csv_file_;
    rclcpp::Subscription<base_interfaces::msg::PosData>::SharedPtr subscription_;
    TransformationCalculator& transform_;
    

};
#endif