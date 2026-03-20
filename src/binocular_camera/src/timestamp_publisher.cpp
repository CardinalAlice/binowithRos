#include "rclcpp/rclcpp.hpp"
#include "base_interfaces/msg/lidar_data.hpp"

#include <chrono>

using namespace std::chrono_literals;

class Publisher : public rclcpp::Node
{
  public:
    Publisher()
    : Node("publisher"), count_(0)
    {
      // 3-1.创建发布方；
      publisher_ = this->create_publisher<base_interfaces::msg::LidarData>("/lidar_data", 10);
      // 3-2.创建定时器；
      timer_ = this->create_wall_timer(5ms, [&](){this->timer_callback();});
    }

  private:
    void timer_callback()
    {
      // 3-3.组织消息并发布。
      auto now = std::chrono::high_resolution_clock::now();
      auto duration = now.time_since_epoch();
      uint64_t t = std::chrono::duration_cast<std::chrono::microseconds>(duration).count();

      auto LidarData = base_interfaces::msg::LidarData();
      LidarData.x = 0;
      LidarData.y = 0;
      LidarData.z = 0;
      LidarData.roll = 0;
      LidarData.pitch = 0;
      LidarData.yaw = 30;
      LidarData.t = t;

      publisher_->publish(LidarData);
    }
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<base_interfaces::msg::LidarData>::SharedPtr publisher_;
    size_t count_;
};

int main(int argc, char * argv[])
{
  // 2.初始化 ROS2 客户端；
  rclcpp::init(argc, argv);
  // 4.调用spin函数，并传入节点对象指针。
  rclcpp::spin(std::make_shared<Publisher>());
  // 5.释放资源；
  rclcpp::shutdown();
  return 0;
}