/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

// Implementation
#include "excavator_dual_graph/ExcavatorEstimator.h"

// Project
#include "excavator_dual_graph/ExcavatorStaticTransforms.h"

// Workspace
#include "graph_msf/measurements/BinaryMeasurement6D.h"
#include "graph_msf/measurements/UnaryMeasurement1D.h"
#include "graph_msf/measurements/UnaryMeasurement3D.h"
#include "graph_msf/measurements/UnaryMeasurement6D.h"
#include "graph_msf_ros/util/conversions.h"

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace excavator_se {

ExcavatorEstimator::ExcavatorEstimator(std::shared_ptr<rclcpp::Node> nodePtr) : node_(nodePtr) {
  std::cout << YELLOW_START << "ExcavatorEstimator" << GREEN_START << " Setting up." << COLOR_END << std::endl;

  // Configurations ----------------------------
  graphConfigPtr_ = std::make_shared<graph_msf::GraphConfig>();
  staticTransformsPtr_ = std::make_shared<ExcavatorStaticTransforms>(nodePtr);
  gnssHandlerPtr_ = std::make_shared<graph_msf::GnssHandler>();

  // Get ROS params and set extrinsics
  readParams_(node_);
  staticTransformsPtr_->findTransformations();

  if (not graph_msf::GraphMsfInterface::setup_()) {
    throw std::runtime_error("ExcavatorEstimator could not be initialized");
  }

  // Publishers ----------------------------
  initializePublishers_(nodePtr);

  // Subscribers ----------------------------
  initializeSubscribers_(nodePtr);

  // Messages ----------------------------
  initializeMessages_(nodePtr);

  std::cout << YELLOW_START << "ExcavatorEstimator" << GREEN_START << " Set up successfully." << COLOR_END << std::endl;
}

void ExcavatorEstimator::initializePublishers_(std::shared_ptr<rclcpp::Node>& nodePtr) {
  // Odometry
  pubEstOdomImu_ = nodePtr->create_publisher<nav_msgs::msg::Odometry>("/graph_msf/odometry_odom_imu", ROS_QUEUE_SIZE);
  pubEstMapImu_ = nodePtr->create_publisher<nav_msgs::msg::Odometry>("/graph_msf/odometry_map_imu", ROS_QUEUE_SIZE);
  // Paths
  pubEstOdomImuPath_ = nodePtr->create_publisher<nav_msgs::msg::Path>("/graph_msf/est_path_odom_imu", ROS_QUEUE_SIZE);
  pubEstMapImuPath_ = nodePtr->create_publisher<nav_msgs::msg::Path>("/graph_msf/est_path_map_imu", ROS_QUEUE_SIZE);
  pubMeasMapGnssLPath_ = nodePtr->create_publisher<nav_msgs::msg::Path>("/graph_msf/meas_path_map_gnssL", ROS_QUEUE_SIZE);
  pubMeasMapGnssRPath_ = nodePtr->create_publisher<nav_msgs::msg::Path>("/graph_msf/meas_path_map_gnssR", ROS_QUEUE_SIZE);
  pubMeasMapLidarPath_ = nodePtr->create_publisher<nav_msgs::msg::Path>("/graph_msf/meas_path_map_Lidar", ROS_QUEUE_SIZE);
}

void ExcavatorEstimator::initializeSubscribers_(std::shared_ptr<rclcpp::Node>& nodePtr) {
  // Imu
  subImu_ = nodePtr->create_subscription<sensor_msgs::msg::Imu>(
      "/imu_topic", ROS_QUEUE_SIZE,
      std::bind(&ExcavatorEstimator::imuCallback_, this, std::placeholders::_1));
  std::cout << YELLOW_START << "ExcavatorEstimator" << COLOR_END << " Initialized IMU subscriber." << std::endl;

  // LiDAR Odometry
  subLidarOdometry_ = nodePtr->create_subscription<nav_msgs::msg::Odometry>(
      "/lidar_odometry_topic", ROS_QUEUE_SIZE,
      std::bind(&ExcavatorEstimator::lidarOdometryCallback_, this, std::placeholders::_1));
  std::cout << YELLOW_START << "ExcavatorEstimator" << COLOR_END << " Initialized LiDAR Odometry subscriber." << std::endl;

  // GNSS
  if (graphConfigPtr_->usingGnssFlag) {
    subGnssLeft_.subscribe(nodePtr, "/gnss_topic_1");
    subGnssRight_.subscribe(nodePtr, "/gnss_topic_2");
    gnssExactSyncPtr_ = std::make_shared<message_filters::Synchronizer<GnssExactSyncPolicy>>(
        GnssExactSyncPolicy(ROS_QUEUE_SIZE), subGnssLeft_, subGnssRight_);
    gnssExactSyncPtr_->registerCallback(std::bind(&ExcavatorEstimator::gnssCallback_, this, std::placeholders::_1, std::placeholders::_2));
    std::cout << YELLOW_START << "ExcavatorEstimator" << COLOR_END << " Initialized GNSS subscriber (for both GNSS topics)." << std::endl;
  } else {
    std::cout << YELLOW_START << "ExcavatorEstimator" << GREEN_START
              << " GNSS usage is set to false. Hence, lidar unary factors will be activated after graph initialization." << COLOR_END
              << std::endl;
  }
}

void ExcavatorEstimator::initializeMessages_(std::shared_ptr<rclcpp::Node>& nodePtr) {
  // Odometry
  odomImuMsgPtr_ = std::make_shared<nav_msgs::msg::Odometry>();
  mapImuMsgPtr_ = std::make_shared<nav_msgs::msg::Odometry>();
  // Path
  estOdomImuPathPtr_ = std::make_shared<nav_msgs::msg::Path>();
  estMapImuPathPtr_ = std::make_shared<nav_msgs::msg::Path>();
  measMapLeftGnssPathPtr_ = std::make_shared<nav_msgs::msg::Path>();
  measMapRightGnssPathPtr_ = std::make_shared<nav_msgs::msg::Path>();
  measMapLidarPathPtr_ = std::make_shared<nav_msgs::msg::Path>();
}

void ExcavatorEstimator::imuCallback_(const sensor_msgs::msg::Imu::SharedPtr imuMsgPtr) {
  static bool firstCallbackFlag__ = true;
  if (firstCallbackFlag__) {
    firstCallbackFlag__ = false;
  }
  Eigen::Vector3d linearAcc(imuMsgPtr->linear_acceleration.x, imuMsgPtr->linear_acceleration.y, imuMsgPtr->linear_acceleration.z);
  Eigen::Vector3d angularVel(imuMsgPtr->angular_velocity.x, imuMsgPtr->angular_velocity.y, imuMsgPtr->angular_velocity.z);
  double timestamp = imuMsgPtr->header.stamp.sec + imuMsgPtr->header.stamp.nanosec * 1e-9;
  graph_msf::GraphMsfInterface::addImuMeasurementAndPublishState_(linearAcc, angularVel, timestamp);
}

void ExcavatorEstimator::lidarOdometryCallback_(const nav_msgs::msg::Odometry::SharedPtr odomLidarPtr) {
  // Static members
  static int odometryCallbackCounter__ = -1;
  static std::shared_ptr<graph_msf::UnaryMeasurement6D> odometryKm1Ptr__;

  // Counter
  ++odometryCallbackCounter__;

  Eigen::Matrix4d compslam_T_Wl_Lk;
  graph_msf::odomMsgToEigen(*odomLidarPtr, compslam_T_Wl_Lk);

  // Transform to IMU frame
  double timeK = odomLidarPtr->header.stamp.sec + odomLidarPtr->header.stamp.nanosec * 1e-9;

  // Measurement
  std::shared_ptr<graph_msf::UnaryMeasurement6D> odometryKPtr;
  // Create pseudo unary factors
  if (graphConfigPtr_->usingGnssFlag) {
    odometryKPtr = std::make_unique<graph_msf::UnaryMeasurement6D>(
        "Lidar 6D", dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getLidarFrame(), int(lidarRate_), timeK,
        compslam_T_Wl_Lk, poseUnaryNoise_);
    if (odometryCallbackCounter__ > 0) {
      graph_msf::GraphMsfInterface::addDualOdometryMeasurement_(*odometryKm1Ptr__, *odometryKPtr, poseBetweenNoise_);
    }
  } else {  // real unary factors
    odometryKPtr = std::make_unique<graph_msf::UnaryMeasurement6D>(
        "Lidar 6D", dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getLidarFrame(), int(lidarRate_), timeK,
        compslam_T_Wl_Lk, poseUnaryNoise_);
    graph_msf::GraphMsfInterface::addUnaryPoseMeasurement_(*odometryKPtr);
  }

  if (!areYawAndPositionInited_() && (!graphConfigPtr_->usingGnssFlag || secondsSinceStart_() > 15)) {
    std::cout << YELLOW_START << "ExcavatorEstimator" << GREEN_START
              << " LiDAR odometry callback is setting global cabin yaw to 0, as it was not set so far." << COLOR_END << std::endl;
    graph_msf::GraphMsfInterface::initYawAndPosition_(
        compslam_T_Wl_Lk, dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getLidarFrame());
  }

  // Wrap up iteration
  odometryKm1Ptr__ = odometryKPtr;

  // Add to path message
  rclcpp::Time stamp(odomLidarPtr->header.stamp.sec, odomLidarPtr->header.stamp.nanosec, RCL_ROS_TIME);
  builtin_interfaces::msg::Time stamp_msg;
  stamp_msg.sec = odomLidarPtr->header.stamp.sec;
  stamp_msg.nanosec = odomLidarPtr->header.stamp.nanosec;
  addToPathMsg(measMapLidarPathPtr_, dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getMapFrame(),
               stamp_msg, compslam_T_Wl_Lk.block<3, 1>(0, 3), graphConfigPtr_->imuBufferLength * 4);

  // Publish Path
  pubMeasMapLidarPath_->publish(*measMapLidarPathPtr_);
}

void ExcavatorEstimator::gnssCallback_(const sensor_msgs::msg::NavSatFix::ConstSharedPtr& leftGnssMsgPtr,
                                       const sensor_msgs::msg::NavSatFix::ConstSharedPtr& rightGnssMsgPtr) {
  // Static method variables
  static Eigen::Vector3d accumulatedLeftCoordinates__(0.0, 0.0, 0.0);
  static Eigen::Vector3d accumulatedRightCoordinates__(0.0, 0.0, 0.0);
  static Eigen::Vector3d W_t_W_GnssL_km1__, W_t_W_GnssR_km1__;
  static int gnssCallbackCounter__ = 0;

  // Start
  ++gnssCallbackCounter__;
  Eigen::Vector3d leftGnssCoord = Eigen::Vector3d(leftGnssMsgPtr->latitude, leftGnssMsgPtr->longitude, leftGnssMsgPtr->altitude);
  Eigen::Vector3d rightGnssCoord = Eigen::Vector3d(rightGnssMsgPtr->latitude, rightGnssMsgPtr->longitude, rightGnssMsgPtr->altitude);
  Eigen::Vector3d estCovarianceXYZ(leftGnssMsgPtr->position_covariance[0], leftGnssMsgPtr->position_covariance[4],
                                   leftGnssMsgPtr->position_covariance[8]);
  if (!graphConfigPtr_->usingGnssFlag) {
    RCLCPP_WARN(node_->get_logger(), "Received GNSS message, but usage is set to false.");
    graph_msf::GraphMsfInterface::activateFallbackGraph();
    return;
  } else if (gnssCallbackCounter__ < NUM_GNSS_CALLBACKS_UNTIL_START + 1) {
    // Wait until measurements got accumulated
    accumulatedLeftCoordinates__ += leftGnssCoord;
    accumulatedRightCoordinates__ += rightGnssCoord;
    if (!(gnssCallbackCounter__ % 10)) {
      std::cout << YELLOW_START << "ExcavatorEstimator" << COLOR_END << " NOT ENOUGH GNSS MESSAGES ARRIVED!" << std::endl;
    }
    return;
  } else if (gnssCallbackCounter__ == NUM_GNSS_CALLBACKS_UNTIL_START + 1) {
    gnssHandlerPtr_->initHandler(accumulatedLeftCoordinates__ / NUM_GNSS_CALLBACKS_UNTIL_START,
                                 accumulatedRightCoordinates__ / NUM_GNSS_CALLBACKS_UNTIL_START);
  }

  // Convert to cartesian coordinates
  Eigen::Vector3d W_t_W_GnssL, W_t_W_GnssR;
  gnssHandlerPtr_->convertNavSatToPositions(leftGnssCoord, rightGnssCoord, W_t_W_GnssL, W_t_W_GnssR);
  double yaw_W_C = gnssHandlerPtr_->computeYaw(W_t_W_GnssL, W_t_W_GnssR);

  // Initialization
  if (gnssCallbackCounter__ == NUM_GNSS_CALLBACKS_UNTIL_START + 1) {
    if (not graph_msf::GraphMsfInterface::initYawAndPosition_(
            yaw_W_C, dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getCabinFrame(), W_t_W_GnssL,
            dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getLeftGnssFrame())) {
      // Decrease counter if not successfully initialized
      --gnssCallbackCounter__;
    }
  } else {
    double timestamp = leftGnssMsgPtr->header.stamp.sec + leftGnssMsgPtr->header.stamp.nanosec * 1e-9;
    graph_msf::UnaryMeasurement1D meas_yaw_W_C("Gnss yaw",
                                               dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getCabinFrame(),
                                               int(gnssLeftRate_), timestamp, yaw_W_C, gnssHeadingUnaryNoise_);
    graph_msf::GraphMsfInterface::addGnssHeadingMeasurement_(meas_yaw_W_C);
    graph_msf::UnaryMeasurement3D meas_W_t_W_GnssL(
        "Gnss left", dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getLeftGnssFrame(), gnssLeftRate_,
        timestamp, W_t_W_GnssL,
        Eigen::Vector3d(gnssPositionUnaryNoise_, gnssPositionUnaryNoise_, gnssPositionUnaryNoise_));
    graph_msf::GraphMsfInterface::addDualGnssPositionMeasurement_(meas_W_t_W_GnssL, W_t_W_GnssL_km1__, estCovarianceXYZ);
    graph_msf::UnaryMeasurement3D meas_W_t_W_GnssR(
        "Gnss right", dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getRightGnssFrame(), gnssRightRate_,
        timestamp, W_t_W_GnssR,
        Eigen::Vector3d(gnssPositionUnaryNoise_, gnssPositionUnaryNoise_, gnssPositionUnaryNoise_));
    graph_msf::GraphMsfInterface::addDualGnssPositionMeasurement_(meas_W_t_W_GnssR, W_t_W_GnssR_km1__, estCovarianceXYZ);
  }
  W_t_W_GnssL_km1__ = W_t_W_GnssL;
  W_t_W_GnssR_km1__ = W_t_W_GnssR;

  // Left GNSS
  builtin_interfaces::msg::Time stamp_msg;
  stamp_msg.sec = leftGnssMsgPtr->header.stamp.sec;
  stamp_msg.nanosec = leftGnssMsgPtr->header.stamp.nanosec;
  addToPathMsg(measMapLeftGnssPathPtr_, dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getMapFrame(),
               stamp_msg, W_t_W_GnssL, graphConfigPtr_->imuBufferLength * 4);
  pubMeasMapGnssLPath_->publish(*measMapLeftGnssPathPtr_);
  // Right GNSS
  addToPathMsg(measMapRightGnssPathPtr_, dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getMapFrame(),
               stamp_msg, W_t_W_GnssR, graphConfigPtr_->imuBufferLength * 4);
  pubMeasMapGnssRPath_->publish(*measMapRightGnssPathPtr_);
}

void ExcavatorEstimator::publishState_(const double imuTimeK, const Eigen::Matrix4d& T_W_O, const Eigen::Matrix4d& T_O_Ik,
                                       const Eigen::Vector3d& Ic_v_W_Ic, const Eigen::Vector3d& I_w_W_I) {
  // Used transforms
  Eigen::Matrix4d T_I_L = staticTransformsPtr_
                              ->rv_T_frame1_frame2(staticTransformsPtr_.get()->getImuFrame(),
                                                   dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getLidarFrame())
                              .inverse();

  // Pose
  Eigen::Matrix4d T_O_L = T_O_Ik * T_I_L;
  Eigen::Matrix4d T_W_L = T_W_O * T_O_L;

  // Create timestamp
  builtin_interfaces::msg::Time stamp_msg;
  stamp_msg.sec = static_cast<int32_t>(imuTimeK);
  stamp_msg.nanosec = static_cast<uint32_t>((imuTimeK - stamp_msg.sec) * 1e9);

  // Publish odometry message for odom->imu with 100 Hz
  addToOdometryMsg(odomImuMsgPtr_, dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getOdomFrame(),
                   dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getImuFrame(), stamp_msg, T_O_Ik,
                   Ic_v_W_Ic, I_w_W_I);
  pubEstOdomImu_->publish(*odomImuMsgPtr_);
  addToPathMsg(estOdomImuPathPtr_, dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getOdomFrame(),
               stamp_msg, T_O_Ik.block<3, 1>(0, 3), graphConfigPtr_->imuBufferLength * 20);
  pubEstOdomImuPath_->publish(*estOdomImuPathPtr_);
  
  // Publish odometry message for map->imu with 100 Hz
  addToOdometryMsg(mapImuMsgPtr_, dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getMapFrame(),
                   dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getImuFrame(), stamp_msg, T_W_O * T_O_Ik,
                   Ic_v_W_Ic, I_w_W_I);
  pubEstMapImu_->publish(*mapImuMsgPtr_);
  addToPathMsg(estMapImuPathPtr_, dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getMapFrame(), stamp_msg,
               (T_W_O * T_O_Ik).block<3, 1>(0, 3), graphConfigPtr_->imuBufferLength * 20);
  pubEstMapImuPath_->publish(*estMapImuPathPtr_);

  // Publish to TF
  geometry_msgs::msg::TransformStamped transform_stamped;
  transform_stamped.header.stamp = stamp_msg;
  transform_stamped.header.frame_id = dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getMapFrame();
  transform_stamped.child_frame_id = dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getOdomFrame();
  
  transform_stamped.transform.translation.x = T_W_O(0, 3);
  transform_stamped.transform.translation.y = T_W_O(1, 3);
  transform_stamped.transform.translation.z = T_W_O(2, 3);
  
  Eigen::Quaterniond q_W_O(T_W_O.block<3, 3>(0, 0));
  transform_stamped.transform.rotation.x = q_W_O.x();
  transform_stamped.transform.rotation.y = q_W_O.y();
  transform_stamped.transform.rotation.z = q_W_O.z();
  transform_stamped.transform.rotation.w = q_W_O.w();
  
  tf_broadcaster_->sendTransform(transform_stamped);

  // Publish T_O_B
  try {
    auto transform_I_B = tf_buffer_->lookupTransform(
        staticTransformsPtr_->getImuFrame(),
        dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getBaseLinkFrame(),
        tf2::TimePointZero);
    
    tf2::Transform tf2_I_B;
    tf2::fromMsg(transform_I_B.transform, tf2_I_B);
    
    tf2::Transform tf2_O_I;
    tf2_O_I.setOrigin(tf2::Vector3(T_O_Ik(0, 3), T_O_Ik(1, 3), T_O_Ik(2, 3)));
    Eigen::Quaterniond q_O_I(T_O_Ik.block<3, 3>(0, 0));
    tf2_O_I.setRotation(tf2::Quaternion(q_O_I.x(), q_O_I.y(), q_O_I.z(), q_O_I.w()));
    
    tf2::Transform tf2_O_B = tf2_O_I * tf2_I_B;
    
    geometry_msgs::msg::TransformStamped transform_O_B;
    transform_O_B.header.stamp = stamp_msg;
    transform_O_B.header.frame_id = dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getOdomFrame();
    transform_O_B.child_frame_id = dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->getBaseLinkFrame();
    transform_O_B.transform = tf2::toMsg(tf2_O_B);
    
    tf_broadcaster_->sendTransform(transform_O_B);
  } catch (const tf2::TransformException& ex) {
    RCLCPP_WARN(node_->get_logger(), "Could not transform: %s", ex.what());
  }
}

}  // namespace excavator_se