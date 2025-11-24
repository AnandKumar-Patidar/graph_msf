/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#ifndef CompslamSeRos_H
#define CompslamSeRos_H

// std
#include <chrono>
#include <memory>

// ROS
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <builtin_interfaces/msg/time.hpp>

// Workspace
#include "graph_msf/GraphMsfInterface.h"

namespace graph_msf {

class GraphMsfRos : public GraphMsfInterface {
 public:
  GraphMsfRos() {}

 protected:
  // Functions that need implementation
  virtual void initializePublishers_(std::shared_ptr<rclcpp::Node>& nodePtr) = 0;
  virtual void initializeSubscribers_(std::shared_ptr<rclcpp::Node>& nodePtr) = 0;

  // Commodity Functions to be shared
  static void addToPathMsg(std::shared_ptr<nav_msgs::msg::Path> pathPtr, const std::string& frameName, const builtin_interfaces::msg::Time& stamp, const Eigen::Vector3d& t,
                           const int maxBufferLength);
  static void addToOdometryMsg(std::shared_ptr<nav_msgs::msg::Odometry> msgPtr, const std::string& fixedFrame, const std::string& movingFrame,
                               const builtin_interfaces::msg::Time& stamp, const Eigen::Matrix4d& T, const Eigen::Vector3d& W_v_W_F,
                               const Eigen::Vector3d& W_w_W_F);
  long secondsSinceStart_();

  // Time
  std::chrono::time_point<std::chrono::high_resolution_clock> startTime_;
  std::chrono::time_point<std::chrono::high_resolution_clock> currentTime_;
};
}  // namespace graph_msf
#endif  // end M545ESTIMATORGRAPH_H
