/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

// Implementation
#include "graph_msf_ros/GraphMsfRos.h"

// ROS
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

// Workspace
#include "graph_msf_ros/util/conversions.h"

namespace graph_msf {

void GraphMsfRos::addToPathMsg(std::shared_ptr<nav_msgs::msg::Path> pathPtr, const std::string& frameName, const builtin_interfaces::msg::Time& stamp, const Eigen::Vector3d& t,
                               const int maxBufferLength) {
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frameName;
  pose.header.stamp = stamp;
  pose.pose.position.x = t(0);
  pose.pose.position.y = t(1);
  pose.pose.position.z = t(2);
  pathPtr->header.frame_id = frameName;
  pathPtr->header.stamp = stamp;
  pathPtr->poses.push_back(pose);
  if (pathPtr->poses.size() > static_cast<size_t>(maxBufferLength)) {
    pathPtr->poses.erase(pathPtr->poses.begin());
  }
}

void GraphMsfRos::addToOdometryMsg(std::shared_ptr<nav_msgs::msg::Odometry> msgPtr, const std::string& fixedFrame, const std::string& movingFrame,
                                   const builtin_interfaces::msg::Time& stamp, const Eigen::Matrix4d& T, const Eigen::Vector3d& W_v_W_F,
                                   const Eigen::Vector3d& W_w_W_F) {
  msgPtr->header.frame_id = fixedFrame;
  msgPtr->child_frame_id = movingFrame;
  msgPtr->header.stamp = stamp;
  
  // Convert Eigen matrix to pose
  Eigen::Quaterniond q(T.block<3, 3>(0, 0));
  msgPtr->pose.pose.position.x = T(0, 3);
  msgPtr->pose.pose.position.y = T(1, 3);
  msgPtr->pose.pose.position.z = T(2, 3);
  msgPtr->pose.pose.orientation.x = q.x();
  msgPtr->pose.pose.orientation.y = q.y();
  msgPtr->pose.pose.orientation.z = q.z();
  msgPtr->pose.pose.orientation.w = q.w();
  
  msgPtr->twist.twist.linear.x = W_v_W_F(0);
  msgPtr->twist.twist.linear.y = W_v_W_F(1);
  msgPtr->twist.twist.linear.z = W_v_W_F(2);
  msgPtr->twist.twist.angular.x = W_w_W_F(0);
  msgPtr->twist.twist.angular.y = W_w_W_F(1);
  msgPtr->twist.twist.angular.z = W_w_W_F(2);
}

long GraphMsfRos::secondsSinceStart_() {
  return std::chrono::duration_cast<std::chrono::seconds>(currentTime_ - startTime_).count();
}

}  // namespace graph_msf