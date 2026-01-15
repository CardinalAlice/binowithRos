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

#include "base_interfaces/msg/forprediction.hpp"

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

#endif