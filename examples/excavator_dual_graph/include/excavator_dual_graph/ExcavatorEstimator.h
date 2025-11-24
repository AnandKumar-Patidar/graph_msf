/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

#ifndef EXCAVATORESTIMATOR_H
#define EXCAVATORESTIMATOR_H

// std
#include <chrono>

// ROS
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <rclcpp/rclcpp.hpp>

// Workspace
#include "excavator_dual_graph/ExcavatorStaticTransforms.h"
#include "graph_msf/gnss/GnssHandler.h"
#include "graph_msf/measurements/UnaryMeasurement6D.h"
#include "graph_msf_ros/GraphMsfRos.h"

// Defined Macros
#define ROS_QUEUE_SIZE 100
#define NUM_GNSS_CALLBACKS_UNTIL_START 20  // 0

namespace excavator_se {

class ExcavatorEstimator : public graph_msf::GraphMsfRos {
 public:
  ExcavatorEstimator(std::shared_ptr<rclcpp::Node> nodePtr);

 private:
  // Publish State
  void publishState_(const double imuTimeK, const Eigen::Matrix4d& T_W_O, const Eigen::Matrix4d& T_O_Ik, const Eigen::Vector3d& Ic_v_W_Ic,
                     const Eigen::Vector3d& I_w_W_I) override;

  // Parameter Reading Commodity Function
  void readParams_(std::shared_ptr<rclcpp::Node> node);

  void initializePublishers_(std::shared_ptr<rclcpp::Node>& nodePtr) override;

  void initializeSubscribers_(std::shared_ptr<rclcpp::Node>& nodePtr) override;

  void initializeMessages_(std::shared_ptr<rclcpp::Node>& nodePtr);

  // GNSS Handler
  std::shared_ptr<graph_msf::GnssHandler> gnssHandlerPtr_;

  // Time
  std::chrono::time_point<std::chrono::high_resolution_clock> startTime_;
  std::chrono::time_point<std::chrono::high_resolution_clock> currentTime_;

  // Config -------------------------------------

  // Rates
  double lidarRate_ = 5.0;
  double gnssLeftRate_ = 20.0;
  double gnssRightRate_ = 20.0;

  // Noise
  Eigen::Matrix<double, 6, 1> poseBetweenNoise_;
  Eigen::Matrix<double, 6, 1> poseUnaryNoise_;
  double gnssPositionUnaryNoise_ = 1.0;  // in [m]
  double gnssHeadingUnaryNoise_ = 1.0;   // in [rad]

  /// Flags
  bool usingLioFlag_ = true;

  // ROS Related stuff ----------------------------

  // Callbacks
  void imuCallback_(const sensor_msgs::msg::Imu::SharedPtr imuPtr);
  void lidarOdometryCallback_(const nav_msgs::msg::Odometry::SharedPtr lidar_odom_ptr);
  void gnssCallback_(const sensor_msgs::msg::NavSatFix::ConstSharedPtr& leftGnssPtr, const sensor_msgs::msg::NavSatFix::ConstSharedPtr& rightGnssPtr);

  // Node
  std::shared_ptr<rclcpp::Node> node_;

  // Subscribers
  // Instances
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr subImu_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subLidarOdometry_;
  message_filters::Subscriber<sensor_msgs::msg::NavSatFix> subGnssLeft_;
  message_filters::Subscriber<sensor_msgs::msg::NavSatFix> subGnssRight_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  // GNSS Sync Policy
  typedef message_filters::sync_policies::ExactTime<sensor_msgs::msg::NavSatFix, sensor_msgs::msg::NavSatFix> GnssExactSyncPolicy;
  std::shared_ptr<message_filters::Synchronizer<GnssExactSyncPolicy>> gnssExactSyncPtr_;  // ROS Exact Sync Policy Message Filter

  // Publishers
  // Odometry
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubEstOdomImu_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubEstMapImu_;
  // Path
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubEstOdomImuPath_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubEstMapImuPath_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubMeasMapGnssLPath_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubMeasMapGnssRPath_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubMeasMapLidarPath_;
  // TF
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Messages
  // Odometry
  std::shared_ptr<nav_msgs::msg::Odometry> odomImuMsgPtr_;
  std::shared_ptr<nav_msgs::msg::Odometry> mapImuMsgPtr_;
  // Path
  std::shared_ptr<nav_msgs::msg::Path> estOdomImuPathPtr_;
  std::shared_ptr<nav_msgs::msg::Path> estMapImuPathPtr_;
  std::shared_ptr<nav_msgs::msg::Path> measMapLeftGnssPathPtr_;
  std::shared_ptr<nav_msgs::msg::Path> measMapRightGnssPathPtr_;
  std::shared_ptr<nav_msgs::msg::Path> measMapLidarPathPtr_;
};
}  // namespace excavator_se
#endif  // end M545ESTIMATORGRAPH_H
