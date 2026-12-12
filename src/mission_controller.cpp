#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"

using namespace std::chrono_literals;

enum class MissionState { TAKEOFF, FLY_TO_WAYPOINT, HOVER, LAND };

struct Waypoint {
  double x;
  double y;
  double z;
};

enum class FailsafeLevel {
    NONE,
    FREEZE,
    HOVER,
    EMERGENCY_LAND
};

class MissionController : public rclcpp::Node {
public:
  MissionController() : Node("mission_controller"), state_(MissionState::TAKEOFF) {
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        current_x_ = msg.pose.pose.position.x;
        current_y_ = msg.pose.pose.position.y;
        current_z_ = msg.pose.pose.position.z;

        // Extract yaw from quaternion [I don't understand 4D now (pending)]
        const auto & q = msg.pose.pose.orientation;
        double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
        double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        current_yaw_ = std::atan2(siny_cosp, cosy_cosp);

        last_odom_time_ = this->now();
        received_first_odom_ = true;
        // has_odom_ = true;
      });

    // Dynamic Variables (We can change mid Flight like a Boss!) (How that's {italic}'ahhhhhhh') 
    this->declare_parameter("kp", 1.2);
    this->declare_parameter("kp_yaw", 1.5);
    this->declare_parameter("max_speed", 1.0);
    this->declare_parameter("max_yaw_rate", 1.0);
    this->declare_parameter("takeoff_alt", 2.0);
    this->declare_parameter("hover_duration", 3.0);

    // 20 Hz control loop (50 ms)
    timer_ = this->create_wall_timer(50ms, std::bind(&MissionController::control_loop, this));
  }

private:
  // Keeps angle errors within [-pi, +pi] so the drone always takes the shortest turn {I said I don't know}
  double normalize_angle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
  }

  void control_loop() {
    if (!received_first_odom_) return;

    double odom_age = (this->now() - last_odom_time_).seconds();

    auto cmd = geometry_msgs::msg::TwistStamped();
    cmd.header.stamp = this->now();
    cmd.header.frame_id = "odom";

    if (odom_age < 0.5)
    {
      failsafe_level_ = FailsafeLevel::NONE;
    }
      else if (odom_age < 1.0)
    {
      failsafe_level_ = FailsafeLevel::FREEZE;
    }
      else if (odom_age < 3.0)
    {
      failsafe_level_ = FailsafeLevel::HOVER;
    }
    else
    {
      failsafe_level_ = FailsafeLevel::EMERGENCY_LAND;
    }

    // NEW Watch-Dog

    switch(failsafe_level_)
    {
      case FailsafeLevel::NONE:
          break;

      case FailsafeLevel::FREEZE:
          cmd.twist.linear.x = 0.0;
          cmd.twist.linear.y = 0.0;
          cmd.twist.linear.z = 0.0;
          cmd.twist.angular.z = 0.0;

          cmd_pub_->publish(cmd);
          return;

      case FailsafeLevel::HOVER:

          cmd.twist.linear.x = 0.0;
          cmd.twist.linear.y = 0.0;
          cmd.twist.linear.z = 0.0;
          cmd.twist.angular.z = 0.0;

          RCLCPP_WARN_THROTTLE(
              this->get_logger(),
              *this->get_clock(),
              1000,
              "Odometry stale. Hovering...");

          cmd_pub_->publish(cmd);
          return;

      case FailsafeLevel::EMERGENCY_LAND:

          state_ = MissionState::LAND;
          failsafe_land_ = true;
          break;
    }

    /* Watch Dog
    if (!has_odom_ && state_ != MissionState::LAND) {
      if ((this->now() - last_odom_time_).seconds() > 3.0) {
        RCLCPP_WARN(this->get_logger(), "odom disconnected! Emergency landing...");
        failsafe_land_ = true;
        state_ = MissionState::LAND;
      } else {
        state_ = MissionState::HOVER;
      }
    }
    */

    double kp = this->get_parameter("kp").as_double();
    double kp_yaw = this->get_parameter("kp_yaw").as_double();
    double max_speed = this->get_parameter("max_speed").as_double();
    double max_yaw_rate = this->get_parameter("max_yaw_rate").as_double();
    double takeoff_alt = this->get_parameter("takeoff_alt").as_double();
    double hover_duration = this->get_parameter("hover_duration").as_double();


    if (state_ == MissionState::TAKEOFF) {
      double error_z = takeoff_alt - current_z_;
      cmd.twist.linear.z = std::clamp(kp * error_z, -max_speed, max_speed);

      if (std::abs(error_z) < 0.1) {
        RCLCPP_INFO(this->get_logger(), "Reached %.1fm! Switching to FLY_TO_WAYPOINT.", takeoff_alt);
        state_ = MissionState::FLY_TO_WAYPOINT;
      }
    } 
    else if (state_ == MissionState::FLY_TO_WAYPOINT) {
      if (current_wp_idx_ >= waypoints_.size()) {
        state_ = MissionState::LAND;
        cmd_pub_->publish(cmd);
        return;
      }

      double target_x = waypoints_[current_wp_idx_].x;
      double target_y = waypoints_[current_wp_idx_].y;
      double target_z = waypoints_[current_wp_idx_].z;

      double error_x = target_x - current_x_;
      double error_y = target_y - current_y_;
      double error_z = target_z - current_z_;

      // Point the nose toward the waypoint
      double target_yaw = std::atan2(error_y, error_x);
      double yaw_error = normalize_angle(target_yaw - current_yaw_);

      cmd.twist.linear.x = std::clamp(kp * error_x, -max_speed, max_speed);
      cmd.twist.linear.y = std::clamp(kp * error_y, -max_speed, max_speed);
      cmd.twist.linear.z = std::clamp(kp * error_z, -max_speed, max_speed);
      cmd.twist.angular.z = std::clamp(kp_yaw * yaw_error, -max_yaw_rate, max_yaw_rate);

      if (std::abs(error_x) < 0.1 && std::abs(error_y) < 0.1 && std::abs(error_z) < 0.1) {
        hover_start_time_ = this->now();
        RCLCPP_INFO(
          this->get_logger(),
          "Reached waypoint %zu (%.1f, %.1f, %.1f) at yaw %.2f rad. Hovering...",
          current_wp_idx_, target_x, target_y, target_z, current_yaw_);
        state_ = MissionState::HOVER;
      }
    }
    else if (state_ == MissionState::HOVER) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Hovering at (%.2f, %.2f, %.2f), yaw: %.2f rad...",
        current_x_, current_y_, current_z_, current_yaw_);

      cmd.twist.linear.x = 0.0;
      cmd.twist.linear.y = 0.0;
      cmd.twist.linear.z = 0.0;
      cmd.twist.angular.z = 0.0;

      /*if (!has_odom_) {
        cmd_pub_->publish(cmd);
        return;
      } */

      /*if (failsafe_land_) {
        state_ = MissionState::FLY_TO_WAYPOINT;
        failsafe_land_ = false;
        return;
      } */

      if ((this->now() - hover_start_time_).seconds() >= hover_duration) {
        current_wp_idx_++;
        if (current_wp_idx_ >= waypoints_.size()) {
          RCLCPP_INFO(this->get_logger(), "All waypoints complete! Switching to LAND.");
          state_ = MissionState::LAND;
        } else {
          state_ = MissionState::FLY_TO_WAYPOINT;
        }
      }
    }
    else if (state_ == MissionState::LAND) {
      double error_z = 0.0 - current_z_;

      cmd.twist.linear.x = 0.0;
      cmd.twist.linear.y = 0.0;
      cmd.twist.angular.z = 0.0;
      cmd.twist.linear.z = std::clamp(kp * error_z, -max_speed, 0.0);
      
      // Manual calculate vertical position for failsafe mode 
      if (failsafe_land_) {
        current_z_ += cmd.twist.linear.z * 0.05;
      }
      
      if (current_z_ < 0.1){
        failsafe_land_ = false;

        RCLCPP_INFO(this->get_logger(), "Landed! Mission Complete.");
        cmd.twist.linear.z = 0.0;
        timer_->cancel();
      }
    }

    // has_odom_ = false;
    cmd_pub_->publish(cmd);
  }

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Time hover_start_time_;
  
  // Old Watch Dog Parameters
  rclcpp::Time last_odom_time_;
  bool failsafe_land_ = false;

  MissionState state_;
  std::vector<Waypoint> waypoints_ = {
    {5.0, 0.0, 2.0},
    {5.0, 3.0, 2.0},
    {0.0, 3.0, 2.0},
    {0.0, 0.0, 2.0}
  };
  size_t current_wp_idx_ = 0;

  double current_x_ = 0.0, current_y_ = 0.0, current_z_ = 0.0, current_yaw_ = 0.0;
  // bool has_odom_ = false;

  // New Watch-Dog
  FailsafeLevel failsafe_level_ = FailsafeLevel::NONE;

  bool received_first_odom_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionController>());
  rclcpp::shutdown();
  return 0;
}
