// Copyright 2022 Chen Jun
// Licensed under the MIT License.

#ifndef ARMOR_DETECTOR__DETECTOR_HPP_
#define ARMOR_DETECTOR__DETECTOR_HPP_

#include <rclcpp/rclcpp.hpp>

// OpenCV
#include <opencv2/core.hpp>
#include <opencv2/core/types.hpp>

// STD
#include <cmath>
#include <string>
#include <vector>

#include "armor_detector/armor.hpp"
#include "armor_detector/light_corner_corrector.hpp"
#include "armor_detector/number_classifier.hpp"
#include "auto_aim_interfaces/msg/debug_armors.hpp"
#include "auto_aim_interfaces/msg/debug_lights.hpp"

namespace rm_auto_aim {
class Detector {
public:
  struct LightParams {
    // short side / long side
    double min_ratio;
    double max_ratio;
    double min_area;
    double max_area;
    double max_angle;
    double min_fill_ratio;
    double red_min_ratio;
    double red_color_diff;
  };

  struct ArmorParams {
    int min_row_light_count;
    int max_row_light_count;
    int min_cluster_light_count;
    int max_cluster_light_count;
    double min_row_separation;
    double max_row_center_offset;
    double max_light_y_std_ratio;
    double min_row_width_ratio;
    double max_row_width_ratio;
    double max_row_width_diff_ratio;
    double min_row_separation_ratio;
    double max_row_separation_ratio;
    double min_bbox_ratio;
    double max_bbox_ratio;
    double max_cluster_gap_ratio;
  };

  Detector(const int &bin_thres, const int &color, const LightParams &l,
           const ArmorParams &a);

  std::vector<Armor> detect(const cv::Mat &input);

  cv::Mat preprocessImage(const cv::Mat &input);
  std::vector<Light> findLights(const cv::Mat &rbg_img,
                                const cv::Mat &binary_img);
  std::vector<Armor> matchLights(const std::vector<Light> &lights);

  // For debug usage
  cv::Mat getAllNumbersImage();
  void drawResults(cv::Mat &img);

  int binary_thres;
  int detect_color;
  LightParams l;
  ArmorParams a;

  std::unique_ptr<NumberClassifier> classifier;
  std::unique_ptr<LightCornerCorrector> corner_corrector;

  // Debug msgs
  cv::Mat binary_img;
  cv::Mat gray_img_;
  auto_aim_interfaces::msg::DebugLights debug_lights;
  auto_aim_interfaces::msg::DebugArmors debug_armors;

private:
  bool isLight(const Light &possible_light);
  std::vector<std::vector<Light>> clusterLights(
      const std::vector<Light> &lights) const;
  bool splitLights(const std::vector<Light> &lights, std::vector<Light> &upper,
                   std::vector<Light> &lower) const;
  bool validateRows(const std::vector<Light> &upper,
                    const std::vector<Light> &lower) const;
  Armor buildTarget(const std::vector<Light> &upper,
                    const std::vector<Light> &lower) const;

  std::vector<Light> lights_;
  std::vector<Armor> armors_;
};

} // namespace rm_auto_aim

#endif // ARMOR_DETECTOR__DETECTOR_HPP_
