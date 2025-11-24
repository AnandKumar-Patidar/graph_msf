/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

// ROS
#include <rclcpp/rclcpp.hpp>
// Local packages
#include "excavator_dual_graph/ExcavatorEstimator.h"

// Main node entry point
int main(int argc, char** argv) {
  // ROS related
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("excavator_dual_graph");

  // Create Instance
  excavator_se::ExcavatorEstimator excavatorEstimator(node);
  
  // Use multi-threaded executor
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  rclcpp::shutdown();
  return 0;
}