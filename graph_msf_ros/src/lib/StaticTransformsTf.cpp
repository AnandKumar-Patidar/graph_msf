/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

// Implementation
#include "graph_msf_ros/extrinsics/StaticTransformsTf.h"

// ROS
#include <rclcpp/rclcpp.hpp>

// Workspace
#include "graph_msf_ros/util/conversions.h"

namespace graph_msf {

StaticTransformsTf::StaticTransformsTf(std::shared_ptr<rclcpp::Node> node) {
  std::cout << YELLOW_START << "StaticTransformsTf" << GREEN_START << " Initializing static transforms..." << COLOR_END << std::endl;
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
}

}  // namespace graph_msf
