// Copyright (c) 2022 ChenJun
// Licensed under the MIT License.

#include "armor_detector/detector.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <queue>
#include <vector>

#include "auto_aim_interfaces/msg/debug_armor.hpp"
#include "auto_aim_interfaces/msg/debug_light.hpp"

namespace rm_auto_aim {

namespace {
cv::Point2f meanPoint(const std::vector<Light> &lights) {
  cv::Point2f sum(0.F, 0.F);
  for (const auto &light : lights) {
    sum += light.center;
  }
  return sum * (1.F / static_cast<float>(lights.size()));
}

double meanLength(const std::vector<Light> &lights) {
  if (lights.empty()) {
    return 0.0;
  }
  double sum = 0.0;
  for (const auto &light : lights) {
    sum += std::max(light.length, light.width);
  }
  return sum / static_cast<double>(lights.size());
}

double centerSpanWidth(const std::vector<Light> &lights) {
  if (lights.empty()) {
    return 0.0;
  }
  auto minmax_x = std::minmax_element(
      lights.begin(), lights.end(),
      [](const Light &lhs, const Light &rhs) { return lhs.center.x < rhs.center.x; });
  const double extra_left =
      std::max((*minmax_x.first).length, (*minmax_x.first).width) * 0.5;
  const double extra_right =
      std::max((*minmax_x.second).length, (*minmax_x.second).width) * 0.5;
  return ((*minmax_x.second).center.x + extra_right) -
         ((*minmax_x.first).center.x - extra_left);
}

double rowYStd(const std::vector<Light> &lights) {
  if (lights.empty()) {
    return 0.0;
  }
  const auto center = meanPoint(lights);
  double sum = 0.0;
  for (const auto &light : lights) {
    const double diff = light.center.y - center.y;
    sum += diff * diff;
  }
  return std::sqrt(sum / static_cast<double>(lights.size()));
}

bool sortByX(const Light &lhs, const Light &rhs) {
  return lhs.center.x < rhs.center.x;
}
} // namespace

Detector::Detector(const int &bin_thres, const int &color, const LightParams &l,
                   const ArmorParams &a)
    : binary_thres(bin_thres), detect_color(color), l(l), a(a) {}

std::vector<Armor> Detector::detect(const cv::Mat &input) {
  binary_img = preprocessImage(input);
  lights_ = findLights(input, binary_img);
  armors_ = matchLights(lights_);
  return armors_;
}

cv::Mat Detector::preprocessImage(const cv::Mat &rgb_img) {
  cv::cvtColor(rgb_img, gray_img_, cv::COLOR_RGB2GRAY);

  std::vector<cv::Mat> channels;
  cv::split(rgb_img, channels); // rgb8: R,G,B
  cv::Mat red_diff;
  cv::subtract(channels[0], channels[2], red_diff);

  cv::Mat color_mask;
  cv::threshold(red_diff, color_mask, l.red_color_diff, 255, cv::THRESH_BINARY);

  cv::Mat bright_mask;
  cv::threshold(gray_img_, bright_mask, binary_thres, 255, cv::THRESH_BINARY);

  cv::bitwise_and(color_mask, bright_mask, binary_img);

  const cv::Mat kernel =
      cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
  cv::morphologyEx(binary_img, binary_img, cv::MORPH_CLOSE, kernel);
  cv::morphologyEx(binary_img, binary_img, cv::MORPH_OPEN, kernel);
  cv::dilate(binary_img, binary_img, kernel, cv::Point(-1, -1), 1);
  return binary_img;
}

std::vector<Light> Detector::findLights(const cv::Mat &rgb_img,
                                        const cv::Mat &binary) {
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  std::vector<Light> lights;
  debug_lights.data.clear();

  for (const auto &contour : contours) {
    if (contour.size() < 4) {
      continue;
    }

    const double contour_area = cv::contourArea(contour);
    if (contour_area < l.min_area || contour_area > l.max_area) {
      continue;
    }

    const auto rect = cv::minAreaRect(contour);
    const auto bound = rect.boundingRect();
    if (bound.x < 0 || bound.y < 0 || bound.x + bound.width > rgb_img.cols ||
        bound.y + bound.height > rgb_img.rows) {
      continue;
    }

    const double bound_area = static_cast<double>(bound.area());
    if (bound_area <= 1.0) {
      continue;
    }

    Light light(rect);
    const double fill_ratio = contour_area / bound_area;
    if (fill_ratio < l.min_fill_ratio) {
      auto_aim_interfaces::msg::DebugLight light_data;
      light_data.center_x = static_cast<int>(light.center.x);
      light_data.ratio = static_cast<float>(std::min(light.length, light.width) /
                                            std::max(light.length, light.width));
      light_data.angle = light.tilt_angle;
      light_data.is_light = false;
      debug_lights.data.emplace_back(light_data);
      continue;
    }

    if (!isLight(light)) {
      continue;
    }

    const auto roi = rgb_img(bound);
    cv::Scalar mean_rgb = cv::mean(roi, binary(bound));
    const double red_mean = mean_rgb[0];
    const double blue_mean = mean_rgb[2];
    if (red_mean < blue_mean * l.red_min_ratio ||
        red_mean - blue_mean < l.red_color_diff) {
      continue;
    }

    light.color = RED;
    lights.emplace_back(light);
  }

  std::sort(lights.begin(), lights.end(),
            [](const Light &lhs, const Light &rhs) {
              return lhs.center.x < rhs.center.x;
            });
  return lights;
}

bool Detector::isLight(const Light &light) {
  const double long_side = std::max(light.length, light.width);
  const double short_side = std::min(light.length, light.width);
  const float ratio =
      long_side > 1e-3 ? static_cast<float>(short_side / long_side) : 0.F;
  const bool ratio_ok = l.min_ratio < ratio && ratio < l.max_ratio;
  const bool angle_ok = light.tilt_angle < l.max_angle;
  const bool is_light = ratio_ok && angle_ok;

  auto_aim_interfaces::msg::DebugLight light_data;
  light_data.center_x = static_cast<int>(light.center.x);
  light_data.ratio = ratio;
  light_data.angle = light.tilt_angle;
  light_data.is_light = is_light;
  debug_lights.data.emplace_back(light_data);

  return is_light;
}

std::vector<std::vector<Light>>
Detector::clusterLights(const std::vector<Light> &lights) const {
  std::vector<std::vector<Light>> clusters;
  if (lights.empty()) {
    return clusters;
  }

  const double avg_size = meanLength(lights);
  const double max_gap = std::max(avg_size * a.max_cluster_gap_ratio, 1.0);
  std::vector<bool> visited(lights.size(), false);

  for (size_t i = 0; i < lights.size(); ++i) {
    if (visited[i]) {
      continue;
    }

    std::vector<Light> cluster;
    std::queue<size_t> pending;
    pending.push(i);
    visited[i] = true;

    while (!pending.empty()) {
      const size_t index = pending.front();
      pending.pop();
      cluster.emplace_back(lights[index]);

      for (size_t j = 0; j < lights.size(); ++j) {
        if (visited[j]) {
          continue;
        }
        const auto delta = lights[index].center - lights[j].center;
        const double dx = std::abs(delta.x);
        const double dy = std::abs(delta.y);
        if (dx < max_gap && dy < max_gap) {
          visited[j] = true;
          pending.push(j);
        }
      }
    }

    if (cluster.size() >= static_cast<size_t>(a.min_cluster_light_count) &&
        cluster.size() <= static_cast<size_t>(a.max_cluster_light_count)) {
      std::sort(cluster.begin(), cluster.end(), sortByX);
      clusters.emplace_back(cluster);
    }
  }

  return clusters;
}

bool Detector::splitLights(const std::vector<Light> &lights,
                           std::vector<Light> &upper,
                           std::vector<Light> &lower) const {
  if (lights.size() < static_cast<size_t>(a.min_cluster_light_count)) {
    return false;
  }

  std::vector<Light> sorted = lights;
  std::sort(sorted.begin(), sorted.end(),
            [](const Light &lhs, const Light &rhs) {
              return lhs.center.y < rhs.center.y;
            });

  size_t split_index = 0;
  float max_gap = 0.F;
  for (size_t i = 0; i + 1 < sorted.size(); ++i) {
    const float gap = sorted[i + 1].center.y - sorted[i].center.y;
    if (gap > max_gap) {
      max_gap = gap;
      split_index = i;
    }
  }

  if (max_gap < a.min_row_separation) {
    return false;
  }

  upper.assign(sorted.begin(), std::next(sorted.begin(), split_index + 1));
  lower.assign(std::next(sorted.begin(), split_index + 1), sorted.end());
  std::sort(upper.begin(), upper.end(), sortByX);
  std::sort(lower.begin(), lower.end(), sortByX);

  if (upper.size() < static_cast<size_t>(a.min_row_light_count) ||
      lower.size() < static_cast<size_t>(a.min_row_light_count) ||
      upper.size() > static_cast<size_t>(a.max_row_light_count) ||
      lower.size() > static_cast<size_t>(a.max_row_light_count)) {
    return false;
  }

  return validateRows(upper, lower);
}

bool Detector::validateRows(const std::vector<Light> &upper,
                            const std::vector<Light> &lower) const {
  const double upper_mean_len = meanLength(upper);
  const double lower_mean_len = meanLength(lower);
  const double avg_len = (upper_mean_len + lower_mean_len) * 0.5;
  if (avg_len <= 1.0) {
    return false;
  }

  const double upper_std = rowYStd(upper);
  const double lower_std = rowYStd(lower);
  if (upper_std > avg_len * a.max_light_y_std_ratio ||
      lower_std > avg_len * a.max_light_y_std_ratio) {
    return false;
  }

  const double upper_width = centerSpanWidth(upper);
  const double lower_width = centerSpanWidth(lower);
  const double width_ratio = std::max(upper_width, lower_width) / avg_len;
  if (width_ratio < a.min_row_width_ratio || width_ratio > a.max_row_width_ratio) {
    return false;
  }

  const double max_row_width = std::max(upper_width, lower_width);
  if (max_row_width <= 1.0) {
    return false;
  }
  const double row_width_diff_ratio =
      std::abs(upper_width - lower_width) / max_row_width;
  const size_t count_diff =
      upper.size() > lower.size() ? upper.size() - lower.size() : lower.size() - upper.size();
  const double width_diff_limit =
      count_diff == 0 ? a.max_row_width_diff_ratio : a.max_row_width_diff_ratio + 0.25;
  if (row_width_diff_ratio > width_diff_limit) {
    return false;
  }

  const auto upper_center = meanPoint(upper);
  const auto lower_center = meanPoint(lower);
  const double row_sep = std::abs(lower_center.y - upper_center.y);
  const double row_sep_ratio = row_sep / avg_len;
  if (row_sep_ratio < a.min_row_separation_ratio ||
      row_sep_ratio > a.max_row_separation_ratio) {
    return false;
  }

  const double max_center_offset =
      std::max(a.max_row_center_offset, avg_len * 1.8);
  if (std::abs(upper_center.x - lower_center.x) > max_center_offset) {
    return false;
  }

  std::vector<cv::Point2f> points;
  points.reserve(upper.size() + lower.size());
  for (const auto &light : upper) {
    points.emplace_back(light.center);
  }
  for (const auto &light : lower) {
    points.emplace_back(light.center);
  }
  const auto bbox = cv::boundingRect(points);
  if (bbox.height <= 1) {
    return false;
  }
  const double bbox_ratio = static_cast<double>(bbox.width) / bbox.height;
  if (bbox_ratio < a.min_bbox_ratio || bbox_ratio > a.max_bbox_ratio + 0.8) {
    return false;
  }

  const double bbox_fill =
      static_cast<double>(upper.size() + lower.size()) * avg_len * avg_len /
      static_cast<double>(std::max(bbox.area(), 1));
  if (bbox_fill < 0.08) {
    return false;
  }

  return true;
}

Armor Detector::buildTarget(const std::vector<Light> &upper,
                            const std::vector<Light> &lower) const {
  Armor target;
  target.type = ArmorType::SMALL;
  target.number = "cylinder";
  target.classfication_result = "cylinder";
  target.confidence = 1.0F;
  target.upper_lights = upper;
  target.lower_lights = lower;
  target.top_center = meanPoint(upper);
  target.bottom_center = meanPoint(lower);
  target.center = (target.top_center + target.bottom_center) * 0.5F;

  std::vector<cv::Point2f> points;
  points.reserve(upper.size() + lower.size());
  for (const auto &light : upper) {
    points.emplace_back(light.center);
  }
  for (const auto &light : lower) {
    points.emplace_back(light.center);
  }
  target.bounding_rect = cv::boundingRect(points);
  target.center.x = target.bounding_rect.x + target.bounding_rect.width * 0.5F;
  target.center.y =
      (target.top_center.y + target.bottom_center.y) * 0.5F;
  return target;
}

std::vector<Armor> Detector::matchLights(const std::vector<Light> &lights) {
  std::vector<Armor> armors;
  debug_armors.data.clear();

  const auto clusters = clusterLights(lights);
  for (const auto &cluster : clusters) {
    std::vector<Light> upper;
    std::vector<Light> lower;
    if (!splitLights(cluster, upper, lower)) {
      continue;
    }

    const auto target = buildTarget(upper, lower);
    armors.emplace_back(target);

    auto_aim_interfaces::msg::DebugArmor armor_data;
    armor_data.type = "cylinder";
    armor_data.center_x = static_cast<int>(target.center.x);
    armor_data.light_ratio = static_cast<float>(
        std::min(upper.size(), lower.size())) /
                             static_cast<float>(std::max(upper.size(), lower.size()));
    armor_data.center_distance =
        cv::norm(target.top_center - target.bottom_center);
    armor_data.angle = static_cast<float>(
        std::atan2(target.bottom_center.y - target.top_center.y,
                   target.bottom_center.x - target.top_center.x) *
        180.0 / CV_PI);
    debug_armors.data.emplace_back(armor_data);
  }

  if (armors.size() > 1) {
    std::sort(armors.begin(), armors.end(),
              [](const Armor &lhs, const Armor &rhs) {
                return lhs.bounding_rect.area() > rhs.bounding_rect.area();
              });
    armors.resize(1);
  }

  return armors;
}

cv::Mat Detector::getAllNumbersImage() {
  return cv::Mat(cv::Size(20, 28), CV_8UC1);
}

void Detector::drawResults(cv::Mat &img) {
  for (const auto &light : lights_) {
    cv::circle(img, light.center, 4, cv::Scalar(255, 255, 255), 1);
    cv::ellipse(img, light, cv::Scalar(255, 255, 0), 1);
  }

  for (const auto &armor : armors_) {
    cv::rectangle(img, armor.bounding_rect, cv::Scalar(0, 255, 0), 2);
    cv::circle(img, armor.top_center, 5, cv::Scalar(0, 255, 255), 2);
    cv::circle(img, armor.bottom_center, 5, cv::Scalar(255, 255, 0), 2);
    cv::circle(img, armor.center, 6, cv::Scalar(0, 0, 255), 2);
    cv::putText(img, armor.classfication_result,
                armor.bounding_rect.tl() + cv::Point(0, -8),
                cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);
  }
}

} // namespace rm_auto_aim
