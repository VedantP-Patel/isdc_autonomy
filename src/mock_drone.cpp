#include <chrono>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"

using namespace std::chrono_literals;

class MockDrone : public rclcpp::Node {
public:
  MockDrone() : Node("mock_drone") {
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped & msg) {
        vx_ = msg.twist.linear.x;
        vy_ = msg.twist.linear.y;
        vz_ = msg.twist.linear.z;
      });

    timer_ = this->create_wall_timer(20ms, [this]() {
      const double dt = 0.02;  // 50 Hz
      x_ += vx_ * dt;
      y_ += vy_ * dt;
      z_ = std::max(0.0, z_ + vz_ * dt);  // Ground floor at z = 0

      auto odom = nav_msgs::msg::Odometry();
      odom.header.stamp = this->now();
      odom.header.frame_id = "odom";
      odom.pose.pose.position.x = x_;
      odom.pose.pose.position.y = y_;
      odom.pose.pose.position.z = z_;
      odom_pub_->publish(odom);
    });
  }

private:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  double x_ = 0.0, y_ = 0.0, z_ = 0.0;
  double vx_ = 0.0, vy_ = 0.0, vz_ = 0.0;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MockDrone>());
  rclcpp::shutdown();
  return 0;
}
