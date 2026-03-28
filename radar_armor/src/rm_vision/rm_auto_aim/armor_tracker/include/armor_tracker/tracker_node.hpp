// Copyright 2022 Chen Jun

#ifndef ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_
#define ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <memory>

#include "armor_tracker/tracker.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "auto_aim_interfaces/msg/tracker_info.hpp"

namespace rm_auto_aim {

class ArmorTrackerNode : public rclcpp::Node {
public:
  explicit ArmorTrackerNode(const rclcpp::NodeOptions &options);

private:
  void armorsCallback(
      const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg);
  void publishMarkers(const auto_aim_interfaces::msg::Target &target_msg);

  rclcpp::Time last_time_;
  double dt_;
  double lost_time_thres_;
  double max_armor_distance_;

  std::unique_ptr<Tracker> tracker_;

  rclcpp::Subscription<auto_aim_interfaces::msg::Armors>::SharedPtr armors_sub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr target_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::TrackerInfo>::SharedPtr info_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_tracker_srv_;

  visualization_msgs::msg::Marker position_marker_;
  visualization_msgs::msg::Marker linear_v_marker_;
};

} // namespace rm_auto_aim

#endif // ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_
