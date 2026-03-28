// Copyright 2022 Chen Jun

#include "armor_tracker/tracker_node.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>

namespace rm_auto_aim {

namespace {
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

double calcYawDeg(const Eigen::Vector3d &direction) {
  return std::atan2(direction.y(), direction.x()) * kRadToDeg;
}

double calcPitchDeg(const Eigen::Vector3d &direction) {
  return std::atan2(direction.z(),
                    std::sqrt(direction.x() * direction.x() +
                              direction.y() * direction.y())) *
         kRadToDeg;
}
} // namespace

ArmorTrackerNode::ArmorTrackerNode(const rclcpp::NodeOptions &options)
    : Node("armor_tracker", options), dt_(0.0) {
  RCLCPP_INFO(this->get_logger(), "Starting TrackerNode!");

  max_armor_distance_ = this->declare_parameter("max_armor_distance", 2.0);
  const double max_match_distance =
      this->declare_parameter("tracker.max_match_distance", 0.2);
  tracker_ = std::make_unique<Tracker>(max_match_distance);
  tracker_->tracking_thres =
      this->declare_parameter("tracker.tracking_thres", 2);
  lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 0.5);

  auto f = [this](const Eigen::VectorXd &x) {
    Eigen::VectorXd x_new = x;
    x_new(0) += x(1) * dt_;
    x_new(2) += x(3) * dt_;
    x_new(4) += x(5) * dt_;
    return x_new;
  };
  auto j_f = [this](const Eigen::VectorXd &) {
    Eigen::MatrixXd f(6, 6);
    f << 1, dt_, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 1, dt_, 0, 0, 0, 0, 0, 1,
        0, 0, 0, 0, 0, 0, 1, dt_, 0, 0, 0, 0, 0, 1;
    return f;
  };
  auto h = [](const Eigen::VectorXd &x) {
    Eigen::VectorXd z(3);
    z << x(0), x(2), x(4);
    return z;
  };
  auto j_h = [](const Eigen::VectorXd &) {
    Eigen::MatrixXd h(3, 6);
    h << 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0;
    return h;
  };
  const double process_noise =
      this->declare_parameter("ekf.sigma2_q_xyz_max", 0.05);
  auto u_q = [this, process_noise](const Eigen::VectorXd &) {
    Eigen::MatrixXd q = Eigen::MatrixXd::Zero(6, 6);
    const double t = std::max(dt_, 1e-3);
    const double q_pos = std::pow(t, 4) / 4.0 * process_noise;
    const double q_cross = std::pow(t, 3) / 2.0 * process_noise;
    const double q_vel = std::pow(t, 2) * process_noise;
    q(0, 0) = q(2, 2) = q(4, 4) = q_pos;
    q(1, 1) = q(3, 3) = q(5, 5) = q_vel;
    q(0, 1) = q(2, 3) = q(4, 5) = q_cross;
    q(1, 0) = q(3, 2) = q(5, 4) = q_cross;
    return q;
  };
  const double measurement_noise =
      this->declare_parameter("ekf.r_xyz_factor", 0.01);
  auto u_r = [measurement_noise](const Eigen::VectorXd &) {
    Eigen::MatrixXd r = Eigen::MatrixXd::Identity(3, 3) * measurement_noise;
    return r;
  };
  Eigen::DiagonalMatrix<double, 6> p0;
  p0.setIdentity();
  tracker_->ekf = ExtendedKalmanFilter{f, h, j_f, j_h, u_q, u_r, p0};

  reset_tracker_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/tracker/reset",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        tracker_->tracker_state = Tracker::LOST;
        response->success = true;
        RCLCPP_INFO(this->get_logger(), "Tracker reset!");
      });

  armors_sub_ = this->create_subscription<auto_aim_interfaces::msg::Armors>(
      "/detector/armors", rclcpp::SensorDataQoS(),
      std::bind(&ArmorTrackerNode::armorsCallback, this, std::placeholders::_1));

  info_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerInfo>(
      "/tracker/info", 10);
  target_pub_ = this->create_publisher<auto_aim_interfaces::msg::Target>(
      "/tracker/target", rclcpp::SensorDataQoS());

  position_marker_.ns = "tracked_target";
  position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  position_marker_.scale.x = position_marker_.scale.y =
      position_marker_.scale.z = 0.08;
  position_marker_.color.a = 1.0;
  position_marker_.color.g = 1.0;

  linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  linear_v_marker_.ns = "target_velocity";
  linear_v_marker_.scale.x = 0.03;
  linear_v_marker_.scale.y = 0.05;
  linear_v_marker_.color.a = 1.0;
  linear_v_marker_.color.r = 1.0;
  linear_v_marker_.color.g = 1.0;

  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/tracker/marker", 10);
}

void ArmorTrackerNode::armorsCallback(
    const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg) {
  armors_msg->armors.erase(
      std::remove_if(armors_msg->armors.begin(), armors_msg->armors.end(),
                     [this](const auto_aim_interfaces::msg::Armor &armor) {
                       return Eigen::Vector3d(armor.pose.position.x,
                                              armor.pose.position.y,
                                              armor.pose.position.z)
                                  .norm() > max_armor_distance_;
                     }),
      armors_msg->armors.end());

  auto_aim_interfaces::msg::TrackerInfo info_msg;
  auto_aim_interfaces::msg::Target target_msg;
  const rclcpp::Time time = armors_msg->header.stamp;
  target_msg.header = armors_msg->header;

  if (tracker_->tracker_state == Tracker::LOST) {
    tracker_->init(armors_msg);
    target_msg.tracking = false;
  } else {
    dt_ = (time - last_time_).seconds();
    dt_ = dt_ > 1e-4 ? dt_ : 1e-2;
    tracker_->lost_thres = static_cast<int>(lost_time_thres_ / dt_);
    tracker_->update(armors_msg);

    info_msg.position_diff = tracker_->info_position_diff;
    info_msg.position.x = tracker_->measurement(0);
    info_msg.position.y = tracker_->measurement(1);
    info_msg.position.z = tracker_->measurement(2);
    info_msg.yaw = 0.0;
    info_pub_->publish(info_msg);

    if (tracker_->tracker_state == Tracker::TRACKING ||
        tracker_->tracker_state == Tracker::TEMP_LOST) {
      const auto &state = tracker_->target_state;
      const Eigen::Vector3d direction(state(0), state(2), state(4));

      target_msg.tracking = true;
      target_msg.id = "cylinder";
      target_msg.armors_num = 1;
      target_msg.position.x = state(0);
      target_msg.velocity.x = state(1);
      target_msg.position.y = state(2);
      target_msg.velocity.y = state(3);
      target_msg.position.z = state(4);
      target_msg.velocity.z = state(5);
      target_msg.pre_yaw = calcYawDeg(direction);
      target_msg.pre_pitch = calcPitchDeg(direction);
      target_msg.aim_x = state(0);
      target_msg.aim_y = state(2);
      target_msg.aim_z = state(4);
      target_msg.fire = 0.0;
      target_msg.flag_spin_mov = false;
    }
  }

  last_time_ = time;
  target_pub_->publish(target_msg);
  publishMarkers(target_msg);
}

void ArmorTrackerNode::publishMarkers(
    const auto_aim_interfaces::msg::Target &target_msg) {
  position_marker_.header = target_msg.header;
  linear_v_marker_.header = target_msg.header;

  visualization_msgs::msg::MarkerArray marker_array;
  if (target_msg.tracking) {
    position_marker_.action = visualization_msgs::msg::Marker::ADD;
    position_marker_.pose.position = target_msg.position;

    linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    linear_v_marker_.points.clear();
    linear_v_marker_.points.emplace_back(target_msg.position);
    geometry_msgs::msg::Point arrow_end = target_msg.position;
    arrow_end.x += target_msg.velocity.x;
    arrow_end.y += target_msg.velocity.y;
    arrow_end.z += target_msg.velocity.z;
    linear_v_marker_.points.emplace_back(arrow_end);
  } else {
    position_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    linear_v_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
  }

  marker_array.markers.emplace_back(position_marker_);
  marker_array.markers.emplace_back(linear_v_marker_);
  marker_pub_->publish(marker_array);
}

} // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorTrackerNode)
