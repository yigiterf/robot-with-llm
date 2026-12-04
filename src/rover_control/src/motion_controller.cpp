#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

using json = nlohmann::json;
using namespace std::chrono_literals;

enum class ControlState {
  IDLE,
  MOVING_DISTANCE,
  TURNING_ANGLE,
  GO_TO_ALIGN,
  GO_TO_DRIVE
};

class MotionController : public rclcpp::Node {
public:
  MotionController() : Node("motion_controller") {
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    status_pub_ = this->create_publisher<std_msgs::msg::String>("/rover/status", 10);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          this->odom_callback(msg);
        });

    command_sub_ = this->create_subscription<std_msgs::msg::String>(
        "/rover/command", 10,
        [this](const std_msgs::msg::String::SharedPtr msg) {
          this->command_callback(msg);
        });

    // 50 ms periyot = 20 Hz kontrol dongusu
    control_timer_ = this->create_wall_timer(
        50ms, [this]() { this->control_loop(); });

    RCLCPP_INFO(this->get_logger(), "MotionController baslatildi. /rover/command dinleniyor...");
  }

private:
  // Odometri verisi
  bool has_odom_{false};
  double current_x_{0.0};
  double current_y_{0.0};
  double current_yaw_{0.0};

  // Gorev ve hedef degiskenleri
  ControlState state_{ControlState::IDLE};
  double start_x_{0.0};
  double start_y_{0.0};
  double target_distance_{0.0};
  double target_yaw_{0.0};
  double goal_x_{0.0};
  double goal_y_{0.0};

  // Kontrol parametreleri
  static constexpr double kMaxLinearSpeed = 0.55;
  static constexpr double kMinLinearSpeed = 0.08;
  static constexpr double kMaxAngularSpeed = 1.20;
  static constexpr double kMinAngularSpeed = 0.18;
  static constexpr double kDistanceTolerance = 0.04;  // 4 cm
  static constexpr double kAngleTolerance = 0.035;    // ~2 derece

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  // Acilari [-pi, pi] araligina sikistirir (350 derece donme hatasini onler)
  static double normalize_angle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  // Hizi alt ve ust sinirlar arasinda tutar
  static double clamp_speed(double value, double min_abs, double max_abs) {
    if (std::abs(value) < min_abs) {
      return (value >= 0.0) ? min_abs : -min_abs;
    }
    return std::clamp(value, -max_abs, max_abs);
  }

  void publish_status(const std::string &status_text) {
    std_msgs::msg::String msg;
    msg.data = status_text;
    status_pub_->publish(msg);
  }

  void stop_robot() {
    geometry_msgs::msg::Twist stop_msg;  // Varsayilan tum alanlar 0.0'dir
    cmd_vel_pub_->publish(stop_msg);
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_x_ = msg->pose.pose.position.x;
    current_y_ = msg->pose.pose.position.y;

    // Quaternion -> Euler (Roll, Pitch, Yaw) donusumu
    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll = 0.0;
    double pitch = 0.0;
    m.getRPY(roll, pitch, current_yaw_);

    has_odom_ = true;
  }

  void command_callback(const std_msgs::msg::String::SharedPtr msg) {
    if (!has_odom_) {
      RCLCPP_WARN(this->get_logger(), "Henuz /odom verisi gelmedi, komut reddedildi.");
      publish_status("ERROR: no_odom");
      return;
    }

    try {
      const json j = json::parse(msg->data);
      const std::string cmd = j.at("cmd").get<std::string>();

      if (cmd == "stop") {
        state_ = ControlState::IDLE;
        stop_robot();
        RCLCPP_INFO(this->get_logger(), "Komut: STOP");
        publish_status("STOPPED");
      } else if (cmd == "move") {
        target_distance_ = j.at("distance").get<double>();
        start_x_ = current_x_;
        start_y_ = current_y_;
        state_ = ControlState::MOVING_DISTANCE;
        RCLCPP_INFO(this->get_logger(), "Komut: MOVE %.2f m", target_distance_);
        publish_status("EXECUTING: move");
      } else if (cmd == "turn") {
        const double angle_deg = j.at("angle").get<double>();
        const double angle_rad = angle_deg * M_PI / 180.0;
        target_yaw_ = normalize_angle(current_yaw_ + angle_rad);
        state_ = ControlState::TURNING_ANGLE;
        RCLCPP_INFO(this->get_logger(), "Komut: TURN %.1f deg", angle_deg);
        publish_status("EXECUTING: turn");
      } else if (cmd == "go_to") {
        goal_x_ = j.at("x").get<double>();
        goal_y_ = j.at("y").get<double>();
        state_ = ControlState::GO_TO_ALIGN;
        RCLCPP_INFO(this->get_logger(), "Komut: GO_TO (%.2f, %.2f)", goal_x_, goal_y_);
        publish_status("EXECUTING: go_to");
      } else {
        RCLCPP_WARN(this->get_logger(), "Bilinmeyen komut: %s", cmd.c_str());
        publish_status("ERROR: unknown_cmd");
      }
    } catch (const json::exception &e) {
      RCLCPP_ERROR(this->get_logger(), "JSON ayristirma hatasi: %s", e.what());
      publish_status("ERROR: invalid_json");
    }
  }

  void control_loop() {
    if (!has_odom_ || state_ == ControlState::IDLE) {
      return;
    }

    geometry_msgs::msg::Twist cmd;

    if (state_ == ControlState::MOVING_DISTANCE) {
      const double dx = current_x_ - start_x_;
      const double dy = current_y_ - start_y_;
      const double traveled = std::hypot(dx, dy);
      const double remaining = std::abs(target_distance_) - traveled;

      if (remaining <= kDistanceTolerance) {
        stop_robot();
        state_ = ControlState::IDLE;
        RCLCPP_INFO(this->get_logger(), "MOVE tamamlandi.");
        publish_status("COMPLETED: move");
        return;
      }

      const double direction = (target_distance_ >= 0.0) ? 1.0 : -1.0;
      const double raw_speed = direction * (1.2 * remaining);
      cmd.linear.x = clamp_speed(raw_speed, kMinLinearSpeed, kMaxLinearSpeed);
      cmd_vel_pub_->publish(cmd);

    } else if (state_ == ControlState::TURNING_ANGLE) {
      const double yaw_error = normalize_angle(target_yaw_ - current_yaw_);

      if (std::abs(yaw_error) <= kAngleTolerance) {
        stop_robot();
        state_ = ControlState::IDLE;
        RCLCPP_INFO(this->get_logger(), "TURN tamamlandi.");
        publish_status("COMPLETED: turn");
        return;
      }

      const double raw_angular = 1.8 * yaw_error;
      cmd.angular.z = clamp_speed(raw_angular, kMinAngularSpeed, kMaxAngularSpeed);
      cmd_vel_pub_->publish(cmd);

    } else if (state_ == ControlState::GO_TO_ALIGN) {
      const double dx = goal_x_ - current_x_;
      const double dy = goal_y_ - current_y_;
      const double desired_yaw = std::atan2(dy, dx);
      const double yaw_error = normalize_angle(desired_yaw - current_yaw_);

      if (std::abs(yaw_error) <= kAngleTolerance) {
        stop_robot();
        state_ = ControlState::GO_TO_DRIVE;
        return;
      }

      const double raw_angular = 1.8 * yaw_error;
      cmd.angular.z = clamp_speed(raw_angular, kMinAngularSpeed, kMaxAngularSpeed);
      cmd_vel_pub_->publish(cmd);

    } else if (state_ == ControlState::GO_TO_DRIVE) {
      const double dx = goal_x_ - current_x_;
      const double dy = goal_y_ - current_y_;
      const double dist_error = std::hypot(dx, dy);

      if (dist_error <= kDistanceTolerance) {
        stop_robot();
        state_ = ControlState::IDLE;
        RCLCPP_INFO(this->get_logger(), "GO_TO hedefine ulasildi.");
        publish_status("COMPLETED: go_to");
        return;
      }

      const double desired_yaw = std::atan2(dy, dx);
      const double yaw_error = normalize_angle(desired_yaw - current_yaw_);

      // Yoldan cok saparsa tekrar durup aciyi duzelt
      if (std::abs(yaw_error) > 0.35) {
        stop_robot();
        state_ = ControlState::GO_TO_ALIGN;
        return;
      }

      const double raw_linear = 1.0 * dist_error;
      cmd.linear.x = clamp_speed(raw_linear, kMinLinearSpeed, kMaxLinearSpeed);
      cmd.angular.z = std::clamp(1.5 * yaw_error, -kMaxAngularSpeed, kMaxAngularSpeed);
      cmd_vel_pub_->publish(cmd);
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MotionController>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
