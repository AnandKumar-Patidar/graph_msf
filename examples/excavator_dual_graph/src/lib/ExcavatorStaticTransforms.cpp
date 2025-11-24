/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

// Implementation
#include "excavator_dual_graph/ExcavatorStaticTransforms.h"

// ROS
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// Workspace
#include "graph_msf_ros/util/conversions.h"

namespace excavator_se {

ExcavatorStaticTransforms::ExcavatorStaticTransforms(std::shared_ptr<rclcpp::Node> nodePtr)
    : graph_msf::StaticTransformsTf(nodePtr) {
  std::cout << YELLOW_START << "StaticTransformsTf" << GREEN_START << " Initializing static transforms..." << COLOR_END << std::endl;
}

void ExcavatorStaticTransforms::findTransformations() {
  // Print to console --------------------------
  std::cout << YELLOW_START << "StaticTransformsTf" << COLOR_END << " Looking up transforms in TF-tree.";
  std::cout << YELLOW_START << "StaticTransformsTf" << COLOR_END << " Transforms between the following frames are required:" << std::endl;
  std::cout << YELLOW_START << "StaticTransformsTf" << COLOR_END << " " << lidarFrame_ << ", " << leftGnssFrame_ << ", " << rightGnssFrame_
            << ", " << cabinFrame_ << ", " << imuFrame_ << ", " << baseLinkFrame_ << std::endl;
  std::cout << YELLOW_START << "StaticTransformsTf" << COLOR_END << " Waiting for up to 100 seconds until they arrive..." << std::endl;

  // Temporary variable
  geometry_msgs::msg::TransformStamped transform;

  // Look up transforms ----------------------------
  // Sleep before subscribing
  rclcpp::sleep_for(std::chrono::milliseconds(100));

  try {
    // Imu to Cabin Link ---
    transform = tf_buffer_->lookupTransform(imuFrame_, cabinFrame_, tf2::TimePointZero, tf2::durationFromSec(100.0));
    // I_Cabin
    tf2::Transform tf2_transform;
    tf2::fromMsg(transform.transform, tf2_transform);
    graph_msf::tf2ToMatrix4(tf2_transform, lv_T_frame1_frame2(imuFrame_, cabinFrame_));
    std::cout << YELLOW_START << "ExcavatorEstimator" << COLOR_END
              << " Translation I_Cabin: " << rv_T_frame1_frame2(imuFrame_, cabinFrame_).block<3, 1>(0, 3) << std::endl;
    // Cabin_I
    lv_T_frame1_frame2(cabinFrame_, imuFrame_) = rv_T_frame1_frame2(imuFrame_, cabinFrame_).inverse();

    // Imu to Base Link ---
    transform = tf_buffer_->lookupTransform(imuFrame_, baseLinkFrame_, tf2::TimePointZero, tf2::durationFromSec(1.0));
    // I_Base
    tf2::fromMsg(transform.transform, tf2_transform);
    graph_msf::tf2ToMatrix4(tf2_transform, lv_T_frame1_frame2(imuFrame_, baseLinkFrame_));
    std::cout << YELLOW_START << "ExcavatorEstimator" << COLOR_END
              << " Translation I_Base: " << rv_T_frame1_frame2(imuFrame_, baseLinkFrame_).block<3, 1>(0, 3) << std::endl;
    // Base_I
    lv_T_frame1_frame2(baseLinkFrame_, imuFrame_) = rv_T_frame1_frame2(imuFrame_, baseLinkFrame_).inverse();

    // Imu to LiDAR Link ---
    std::cout << YELLOW_START << "StaticTransformsTf" << COLOR_END << " Waiting for transform for 10 seconds.";
    transform = tf_buffer_->lookupTransform(imuFrame_, lidarFrame_, tf2::TimePointZero, tf2::durationFromSec(1.0));
    // I_Lidar
    tf2::fromMsg(transform.transform, tf2_transform);
    graph_msf::tf2ToMatrix4(tf2_transform, lv_T_frame1_frame2(imuFrame_, lidarFrame_));
    std::cout << YELLOW_START << "ExcavatorEstimator" << COLOR_END
              << " Translation I_Lidar: " << rv_T_frame1_frame2(imuFrame_, lidarFrame_).block<3, 1>(0, 3) << std::endl;
    // Lidar_I
    lv_T_frame1_frame2(lidarFrame_, imuFrame_) = rv_T_frame1_frame2(imuFrame_, lidarFrame_).inverse();

    // Imu to GNSS Left Link ---
    transform = tf_buffer_->lookupTransform(imuFrame_, leftGnssFrame_, tf2::TimePointZero, tf2::durationFromSec(1.0));
    // I_GnssL
    tf2::fromMsg(transform.transform, tf2_transform);
    graph_msf::tf2ToMatrix4(tf2_transform, lv_T_frame1_frame2(imuFrame_, leftGnssFrame_));
    std::cout << YELLOW_START << "ExcavatorEstimator" << COLOR_END
              << " Translation I_GnssL: " << rv_T_frame1_frame2(imuFrame_, leftGnssFrame_).block<3, 1>(0, 3) << std::endl;
    // GnssL_I
    lv_T_frame1_frame2(leftGnssFrame_, imuFrame_) = rv_T_frame1_frame2(imuFrame_, leftGnssFrame_).inverse();

    // Imu to GNSS Right Link ---
    transform = tf_buffer_->lookupTransform(imuFrame_, rightGnssFrame_, tf2::TimePointZero, tf2::durationFromSec(1.0));
    // I_GnssR
    tf2::fromMsg(transform.transform, tf2_transform);
    graph_msf::tf2ToMatrix4(tf2_transform, lv_T_frame1_frame2(imuFrame_, rightGnssFrame_));
    std::cout << YELLOW_START << "ExcavatorEstimator" << COLOR_END
              << " Translation I_GnssR: " << rv_T_frame1_frame2(imuFrame_, rightGnssFrame_).block<3, 1>(0, 3) << std::endl;
    // GnssR_I
    lv_T_frame1_frame2(rightGnssFrame_, imuFrame_) = rv_T_frame1_frame2(imuFrame_, rightGnssFrame_).inverse();

    std::cout << YELLOW_START << "StaticTransformsTf" << GREEN_START << " Transforms looked up successfully." << COLOR_END << std::endl;
  } catch (const tf2::TransformException& ex) {
    std::cerr << "Transform lookup failed: " << ex.what() << std::endl;
  }
}

}  // namespace excavator_se
