// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#include "armor_detector/detector_node.hpp"

#include <cv_bridge/cv_bridge.h>
#include <image_transport/image_transport.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <rcpputils/filesystem_helper.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/qos.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace std::chrono_literals;

namespace rm_auto_aim {

namespace {
geometry_msgs::msg::Point makeDirectionPoint(const Armor &target,
                                             const cv::Point2f &cam_center,
                                             const cv::Point2f &focal_length) {
  geometry_msgs::msg::Point point;
  if (focal_length.x <= 0.0F || focal_length.y <= 0.0F) {
    point.x = 1.0;
    point.y = 0.0;
    point.z = 0.0;
    return point;
  }

  const double x = 1.0;
  const double y = (cam_center.x - target.center.x) / focal_length.x;
  const double z = (cam_center.y - target.center.y) / focal_length.y;
  const double norm = std::sqrt(x * x + y * y + z * z);

  point.x = x / norm;
  point.y = y / norm;
  point.z = z / norm;
  return point;
}
} // namespace

ArmorDetectorNode::ArmorDetectorNode(const rclcpp::NodeOptions &options)
    : Node("armor_detector", options), is_aim_task_(true) {
  RCLCPP_INFO(this->get_logger(), "Starting DetectorNode!");

  detector_ = initDetector();

  armors_pub_ = this->create_publisher<auto_aim_interfaces::msg::Armors>(
      "/detector/armors", rclcpp::SensorDataQoS());

  armor_marker_.ns = "targets";
  armor_marker_.action = visualization_msgs::msg::Marker::ADD;
  armor_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  armor_marker_.scale.x = 0.08;
  armor_marker_.scale.y = 0.08;
  armor_marker_.scale.z = 0.08;
  armor_marker_.color.a = 1.0;
  armor_marker_.color.g = 0.5;
  armor_marker_.color.b = 1.0;
  armor_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

  text_marker_.ns = "target_label";
  text_marker_.action = visualization_msgs::msg::Marker::ADD;
  text_marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  text_marker_.scale.z = 0.1;
  text_marker_.color.a = 1.0;
  text_marker_.color.r = 1.0;
  text_marker_.color.g = 1.0;
  text_marker_.color.b = 1.0;
  text_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/detector/marker", 10);

  debug_ = this->declare_parameter("debug", false);
  if (debug_) {
    createDebugPublishers();
  }

  algorithm_time_pub_ =
      this->create_publisher<std_msgs::msg::Float64>("algorithm_time", 10);

  debug_param_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
  debug_cb_handle_ = debug_param_sub_->add_parameter_callback(
      "debug", [this](const rclcpp::Parameter &p) {
        debug_ = p.as_bool();
        debug_ ? createDebugPublishers() : destroyDebugPublishers();
      });

  cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera_info", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info) {
        cam_center_ = cv::Point2f(camera_info->k[2], camera_info->k[5]);
        focal_length_ = cv::Point2f(camera_info->k[0], camera_info->k[4]);
        cam_info_ = std::make_shared<sensor_msgs::msg::CameraInfo>(*camera_info);
        cam_info_sub_.reset();
      });

  img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/image_raw", rclcpp::SensorDataQoS(rclcpp::KeepLast(1)),
      std::bind(&ArmorDetectorNode::imageCallback, this, std::placeholders::_1));

  task_sub_ = this->create_subscription<global_interface::msg::SerialTask>(
      "/serial_task", rclcpp::SensorDataQoS(),
      std::bind(&ArmorDetectorNode::taskCallback, this, std::placeholders::_1));

  save_count_ = 0;
  atomic_save_flag_.store(false);
  save_flag_ = this->declare_parameter("save_flag", false);
  save_path_ = this->declare_parameter<std::string>("save_path", "/tmp/rm_vision/");
  capture_save_timer_ = this->create_wall_timer(
      500ms, [this]() -> void { atomic_save_flag_.store(true); });
}

void ArmorDetectorNode::taskCallback(
    const global_interface::msg::SerialTask task_msg) {
  is_aim_task_ = task_msg.mode == 0;
}

void ArmorDetectorNode::imageCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr img_msg) {
  if (!is_aim_task_) {
    return;
  }

  const auto targets = detectArmors(img_msg);
  armors_msg_.header = armor_marker_.header = text_marker_.header = img_msg->header;
  armors_msg_.armors.clear();
  marker_array_.markers.clear();
  armor_marker_.id = 0;
  text_marker_.id = 0;

  for (const auto &target : targets) {
    auto_aim_interfaces::msg::Armor armor_msg;
    armor_msg.type = "cylinder";
    armor_msg.number = "cylinder";
    armor_msg.distance_to_image_center =
        static_cast<float>(cv::norm(target.center - cam_center_));
    armor_msg.pose.position = makeDirectionPoint(target, cam_center_, focal_length_);
    armor_msg.pose.orientation.w = 1.0;

    armors_msg_.armors.emplace_back(armor_msg);

    armor_marker_.id++;
    armor_marker_.pose = armor_msg.pose;
    text_marker_.id++;
    text_marker_.pose.position = armor_msg.pose.position;
    text_marker_.pose.position.z += 0.1;
    text_marker_.text = "cylinder";
    marker_array_.markers.emplace_back(armor_marker_);
    marker_array_.markers.emplace_back(text_marker_);
  }

  armors_pub_->publish(armors_msg_);
  publishMarkers();
}

std::unique_ptr<Detector> ArmorDetectorNode::initDetector() {
  rcl_interfaces::msg::ParameterDescriptor param_desc;
  param_desc.integer_range.resize(1);
  param_desc.integer_range[0].step = 1;
  param_desc.integer_range[0].from_value = 0;
  param_desc.integer_range[0].to_value = 255;
  int binary_thres = declare_parameter("binary_thres", 160, param_desc);

  param_desc.description = "0-RED, 1-BLUE";
  param_desc.integer_range[0].from_value = 0;
  param_desc.integer_range[0].to_value = 1;
  auto detect_color = declare_parameter("detect_color", RED, param_desc);

  Detector::LightParams l_params = {
      .min_ratio = declare_parameter("light.min_ratio", 0.25),
      .max_ratio = declare_parameter("light.max_ratio", 0.85),
      .min_area = declare_parameter("light.min_area", 60.0),
      .max_area = declare_parameter("light.max_area", 5000.0),
      .max_angle = declare_parameter("light.max_angle", 35.0),
      .min_fill_ratio = declare_parameter("light.min_fill_ratio", 0.55),
      .red_min_ratio = declare_parameter("light.red_min_ratio", 1.15),
      .red_color_diff = declare_parameter("light.red_color_diff", 35.0)};

  const int min_row_light_count =
      declare_parameter<int>("target.min_row_light_count", 2);
  const int max_row_light_count =
      declare_parameter<int>("target.max_row_light_count", 4);
  const int min_cluster_light_count =
      declare_parameter<int>("target.min_cluster_light_count", 4);
  const int max_cluster_light_count =
      declare_parameter<int>("target.max_cluster_light_count", 8);
  const double min_row_separation =
      declare_parameter("target.min_row_separation", 10.0);
  const double max_row_center_offset =
      declare_parameter("target.max_row_center_offset", 110.0);
  const double max_light_y_std_ratio =
      declare_parameter("target.max_light_y_std_ratio", 0.6);
  const double min_row_width_ratio =
      declare_parameter("target.min_row_width_ratio", 1.5);
  const double max_row_width_ratio =
      declare_parameter("target.max_row_width_ratio", 7.0);
  const double max_row_width_diff_ratio =
      declare_parameter("target.max_row_width_diff_ratio", 0.55);
  const double min_row_separation_ratio =
      declare_parameter("target.min_row_separation_ratio", 1.2);
  const double max_row_separation_ratio =
      declare_parameter("target.max_row_separation_ratio", 5.2);
  const double min_bbox_ratio =
      declare_parameter("target.min_bbox_ratio", 0.7);
  const double max_bbox_ratio =
      declare_parameter("target.max_bbox_ratio", 3.6);
  const double max_cluster_gap_ratio =
      declare_parameter("target.max_cluster_gap_ratio", 6.0);
  Detector::ArmorParams a_params = {
      .min_row_light_count = min_row_light_count,
      .max_row_light_count = max_row_light_count,
      .min_cluster_light_count = min_cluster_light_count,
      .max_cluster_light_count = max_cluster_light_count,
      .min_row_separation = min_row_separation,
      .max_row_center_offset = max_row_center_offset,
      .max_light_y_std_ratio = max_light_y_std_ratio,
      .min_row_width_ratio = min_row_width_ratio,
      .max_row_width_ratio = max_row_width_ratio,
      .max_row_width_diff_ratio = max_row_width_diff_ratio,
      .min_row_separation_ratio = min_row_separation_ratio,
      .max_row_separation_ratio = max_row_separation_ratio,
      .min_bbox_ratio = min_bbox_ratio,
      .max_bbox_ratio = max_bbox_ratio,
      .max_cluster_gap_ratio = max_cluster_gap_ratio};

  return std::make_unique<Detector>(binary_thres, detect_color, l_params,
                                    a_params);
}

void ArmorDetectorNode::saveCaptures(const cv::Mat &copy) {
  if (!atomic_save_flag_.load() || !save_flag_) {
    return;
  }

  if (!rcpputils::fs::exists(save_path_)) {
    rcpputils::fs::create_directories(save_path_);
  }

  const auto img_name = save_path_ + std::to_string(save_count_++) + ".jpg";
  cv::Mat save_img;
  cv::cvtColor(copy, save_img, cv::COLOR_BGR2RGB);
  cv::imwrite(img_name, save_img);
  atomic_save_flag_.store(false);
}

std::vector<Armor> ArmorDetectorNode::detectArmors(
    const sensor_msgs::msg::Image::ConstSharedPtr &img_msg) {
  auto img = cv_bridge::toCvShare(img_msg, "rgb8")->image;

  detector_->binary_thres = get_parameter("binary_thres").as_int();
  detector_->detect_color = get_parameter("detect_color").as_int();

  cv::Mat copy;
  img.copyTo(copy);
  auto targets = detector_->detect(img);
  if (!targets.empty()) {
    saveCaptures(copy);
  }

  const auto final_time = this->now();
  const auto latency = (final_time - img_msg->header.stamp).seconds() * 1000.0;
  algorithm_time_msg.data = latency;
  algorithm_time_pub_->publish(algorithm_time_msg);

  if (debug_) {
    binary_img_pub_.publish(
        cv_bridge::CvImage(img_msg->header, "mono8", detector_->binary_img)
            .toImageMsg());

    std::sort(detector_->debug_lights.data.begin(),
              detector_->debug_lights.data.end(),
              [](const auto &l1, const auto &l2) {
                return l1.center_x < l2.center_x;
              });
    std::sort(detector_->debug_armors.data.begin(),
              detector_->debug_armors.data.end(),
              [](const auto &a1, const auto &a2) {
                return a1.center_x < a2.center_x;
              });

    lights_data_pub_->publish(detector_->debug_lights);
    armors_data_pub_->publish(detector_->debug_armors);

    detector_->drawResults(img);
    cv::circle(img, cam_center_, 5, cv::Scalar(255, 0, 0), 2);

    std::stringstream latency_ss;
    latency_ss << "Latency: " << std::fixed << std::setprecision(2) << latency
               << "ms";
    cv::putText(img, latency_ss.str(), cv::Point(10, 30),
                cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
    result_img_pub_.publish(
        cv_bridge::CvImage(img_msg->header, "rgb8", img).toImageMsg());
  }

  return targets;
}

void ArmorDetectorNode::createDebugPublishers() {
  lights_data_pub_ =
      this->create_publisher<auto_aim_interfaces::msg::DebugLights>(
          "/detector/debug_lights", 10);
  armors_data_pub_ =
      this->create_publisher<auto_aim_interfaces::msg::DebugArmors>(
          "/detector/debug_armors", 10);

  binary_img_pub_ =
      image_transport::create_publisher(this, "/detector/binary_img");
  number_img_pub_ =
      image_transport::create_publisher(this, "/detector/number_img");
  result_img_pub_ =
      image_transport::create_publisher(this, "/detector/result_img");
}

void ArmorDetectorNode::destroyDebugPublishers() {
  lights_data_pub_.reset();
  armors_data_pub_.reset();
  binary_img_pub_.shutdown();
  number_img_pub_.shutdown();
  result_img_pub_.shutdown();
}

void ArmorDetectorNode::publishMarkers() {
  using Marker = visualization_msgs::msg::Marker;
  armor_marker_.action = armors_msg_.armors.empty() ? Marker::DELETE : Marker::ADD;
  marker_array_.markers.emplace_back(armor_marker_);
  marker_pub_->publish(marker_array_);
}

} // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorDetectorNode)
