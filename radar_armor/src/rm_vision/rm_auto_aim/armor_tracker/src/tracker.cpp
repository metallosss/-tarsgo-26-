// Copyright 2022 Chen Jun

#include "armor_tracker/tracker.hpp"

#include <cfloat>

#include <rclcpp/logger.hpp>

namespace rm_auto_aim {

Tracker::Tracker(double max_match_distance)
    : tracker_state(LOST), info_position_diff(0.0),
      measurement(Eigen::VectorXd::Zero(3)),
      target_state(Eigen::VectorXd::Zero(6)),
      max_match_distance_(max_match_distance), detect_count_(0),
      lost_count_(0) {}

Eigen::Vector3d Tracker::getPosition(const Armor &armor) const {
  return Eigen::Vector3d(armor.pose.position.x, armor.pose.position.y,
                         armor.pose.position.z);
}

Eigen::Vector3d Tracker::getPositionFromState(const Eigen::VectorXd &x) const {
  return Eigen::Vector3d(x(0), x(2), x(4));
}

void Tracker::init(const Armors::SharedPtr &armors_msg) {
  if (armors_msg->armors.empty()) {
    return;
  }

  double min_distance = DBL_MAX;
  tracked_armor = armors_msg->armors.front();
  for (const auto &armor : armors_msg->armors) {
    if (armor.distance_to_image_center < min_distance) {
      min_distance = armor.distance_to_image_center;
      tracked_armor = armor;
    }
  }

  initEKF(tracked_armor);
  tracker_state = DETECTING;
  detect_count_ = 0;
  lost_count_ = 0;
}

void Tracker::update(const Armors::SharedPtr &armors_msg) {
  const Eigen::VectorXd prediction = ekf.predict();
  target_state = prediction;
  bool matched = false;

  if (!armors_msg->armors.empty()) {
    const auto predicted_position = getPositionFromState(prediction);
    double min_position_diff = DBL_MAX;
    Armor best_armor;

    for (const auto &armor : armors_msg->armors) {
      const double position_diff =
          (predicted_position - getPosition(armor)).norm();
      if (position_diff < min_position_diff) {
        min_position_diff = position_diff;
        best_armor = armor;
      }
    }

    info_position_diff = min_position_diff;
    if (min_position_diff < max_match_distance_) {
      tracked_armor = best_armor;
      const auto position = getPosition(best_armor);
      measurement << position.x(), position.y(), position.z();
      target_state = ekf.update(measurement);
      matched = true;
    }
  }

  if (tracker_state == DETECTING) {
    if (matched) {
      ++detect_count_;
      if (detect_count_ > tracking_thres) {
        detect_count_ = 0;
        tracker_state = TRACKING;
      }
    } else {
      detect_count_ = 0;
      tracker_state = LOST;
    }
  } else if (tracker_state == TRACKING) {
    if (!matched) {
      tracker_state = TEMP_LOST;
      lost_count_ = 1;
    }
  } else if (tracker_state == TEMP_LOST) {
    if (matched) {
      tracker_state = TRACKING;
      lost_count_ = 0;
    } else {
      ++lost_count_;
      if (lost_count_ > lost_thres) {
        lost_count_ = 0;
        tracker_state = LOST;
      }
    }
  }
}

void Tracker::initEKF(const Armor &a) {
  const auto position = getPosition(a);
  target_state = Eigen::VectorXd::Zero(6);
  target_state << position.x(), 0.0, position.y(), 0.0, position.z(), 0.0;
  ekf.setState(target_state);
}

} // namespace rm_auto_aim
