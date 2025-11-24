/*
Copyright 2022 by Julian Nubert, Robotic Systems Lab, ETH Zurich.
All rights reserved.
This file is released under the "BSD-3-Clause License".
Please see the LICENSE file that has been included as part of this package.
 */

// Implementation
#include "excavator_dual_graph/ExcavatorEstimator.h"

namespace excavator_se {

template <typename T>
void printKey(const std::string& key, T value) {
  std::cout << YELLOW_START << "ExcavatorEstimator " << COLOR_END << key << "  set to: " << value << std::endl;
}
template <>
void printKey(const std::string& key, std::vector<double> vector) {
  std::cout << YELLOW_START << "ExcavatorEstimator " << COLOR_END << key << " set to: ";
  for (const auto& element : vector) {
    std::cout << element << ",";
  }
  std::cout << std::endl;
}

template <typename T>
T tryGetParam(const std::string& key, std::shared_ptr<rclcpp::Node> node) {
  T value;
  if (node->get_parameter(key, value)) {
    printKey(key, value);
    return value;
  } else {
    throw std::runtime_error("ExcavatorEstimator - " + key + " not specified.");
  }
}

void ExcavatorEstimator::readParams_(std::shared_ptr<rclcpp::Node> node) {
  if (!graphConfigPtr_) {
    throw std::runtime_error("ExcavatorEstimator: graphConfigPtr must be initialized.");
  }

  // Declare all parameters
  node->declare_parameter<bool>("launch/usingGnss", false);
  node->declare_parameter<std::string>("extrinsics/mapFrame", "");
  node->declare_parameter<std::string>("extrinsics/odomFrame", "");
  node->declare_parameter<std::string>("extrinsics/baseLinkFrame", "");
  node->declare_parameter<std::string>("extrinsics/imuFrame", "");
  node->declare_parameter<std::string>("extrinsics/lidarFrame", "");
  node->declare_parameter<std::string>("extrinsics/cabinFrame", "");
  node->declare_parameter<std::string>("extrinsics/gnssFrame1", "");
  node->declare_parameter<std::string>("extrinsics/gnssFrame2", "");
  node->declare_parameter<std::string>("launch/imuGravityDirection", "");
  node->declare_parameter<double>("sensor_params/imuRate", 0.0);
  node->declare_parameter<double>("sensor_params/imuBufferLength", 0.0);
  node->declare_parameter<double>("sensor_params/lidarOdometryRate", 0.0);
  node->declare_parameter<double>("sensor_params/gnssRate", 0.0);
  node->declare_parameter<double>("sensor_params/imuTimeOffset", 0.0);
  node->declare_parameter<bool>("graph_params/useIsam", false);
  node->declare_parameter<double>("graph_params/smootherLag", 0.0);
  node->declare_parameter<int>("graph_params/additionalOptimizationIterations", 0);
  node->declare_parameter<bool>("graph_params/findUnusedFactorSlots", false);
  node->declare_parameter<bool>("graph_params/enableDetailedResults", false);
  node->declare_parameter<bool>("graph_params/usingFallbackGraph", false);
  node->declare_parameter<double>("outlier_params/gnssOutlierThreshold", 0.0);
  node->declare_parameter<double>("noise_params/accNoiseDensity", 0.0);
  node->declare_parameter<double>("noise_params/accBiasRandomWalk", 0.0);
  node->declare_parameter<double>("noise_params/accBiasPrior", 0.0);
  node->declare_parameter<double>("noise_params/gyrNoiseDensity", 0.0);
  node->declare_parameter<double>("noise_params/gyrBiasRandomWalk", 0.0);
  node->declare_parameter<double>("noise_params/gyrBiasPrior", 0.0);
  node->declare_parameter<double>("noise_params/integrationNoiseDensity", 0.0);
  node->declare_parameter<double>("noise_params/biasAccOmegaPreInt", 0.0);
  node->declare_parameter<std::vector<double>>("noise_params/poseBetweenNoise", std::vector<double>(6, 0.0));
  node->declare_parameter<std::vector<double>>("noise_params/poseUnaryNoise", std::vector<double>(6, 0.0));
  node->declare_parameter<double>("noise_params/gnssPositionUnaryNoise", 0.0);
  node->declare_parameter<double>("noise_params/gnssHeadingUnaryNoise", 0.0);
  node->declare_parameter<double>("relinearization_params/positionReLinTh", 0.0);
  node->declare_parameter<double>("relinearization_params/rotationReLinTh", 0.0);
  node->declare_parameter<double>("relinearization_params/velocityReLinTh", 0.0);
  node->declare_parameter<double>("relinearization_params/accBiasReLinTh", 0.0);
  node->declare_parameter<double>("relinearization_params/gyroBiasReLinTh", 0.0);
  node->declare_parameter<int>("relinearization_params/relinearizeSkip", 0);
  node->declare_parameter<bool>("relinearization_params/enableRelinearization", false);
  node->declare_parameter<bool>("relinearization_params/evaluateNonlinearError", false);
  node->declare_parameter<bool>("relinearization_params/cacheLinearizedFactors", false);
  node->declare_parameter<bool>("relinearization_params/enablePartialRelinearizationCheck", false);
  node->declare_parameter<int>("common_params/verbosity", 0);
  node->declare_parameter<bool>("gnss/useGnssReference", false);
  node->declare_parameter<double>("gnss/referenceLatitude", 0.0);
  node->declare_parameter<double>("gnss/referenceLongitude", 0.0);
  node->declare_parameter<double>("gnss/referenceAltitude", 0.0);
  node->declare_parameter<double>("gnss/referenceHeading", 0.0);

  // Configuration
  graphConfigPtr_->usingGnssFlag = tryGetParam<bool>("launch/usingGnss", node);

  // Set frames
  std::string frame = tryGetParam<std::string>("extrinsics/mapFrame", node);
  dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->setMapFrame(frame);
  frame = tryGetParam<std::string>("extrinsics/odomFrame", node);
  dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->setOdomFrame(frame);
  frame = tryGetParam<std::string>("extrinsics/baseLinkFrame", node);
  dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->setBaseLinkFrame(frame);
  frame = tryGetParam<std::string>("extrinsics/imuFrame", node);
  staticTransformsPtr_->setImuFrame(frame);
  frame = tryGetParam<std::string>("extrinsics/lidarFrame", node);
  dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->setLidarFrame(frame);
  frame = tryGetParam<std::string>("extrinsics/cabinFrame", node);
  dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->setCabinFrame(frame);
  frame = tryGetParam<std::string>("extrinsics/gnssFrame1", node);
  dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->setLeftGnssFrame(frame);
  frame = tryGetParam<std::string>("extrinsics/gnssFrame2", node);
  dynamic_cast<ExcavatorStaticTransforms*>(staticTransformsPtr_.get())->setRightGnssFrame(frame);

  // IMU gravity definition
  graphConfigPtr_->imuGravityDirection = tryGetParam<std::string>("launch/imuGravityDirection", node);

  // Factor Graph Parameters
  graphConfigPtr_->imuRate = tryGetParam<double>("sensor_params/imuRate", node);
  graphConfigPtr_->maxSearchDeviation = 1.0 / graphConfigPtr_->imuRate;
  graphConfigPtr_->imuBufferLength = tryGetParam<double>("sensor_params/imuBufferLength", node);
  lidarRate_ = tryGetParam<double>("sensor_params/lidarOdometryRate", node);
  gnssLeftRate_ = tryGetParam<double>("sensor_params/gnssRate", node);
  gnssRightRate_ = tryGetParam<double>("sensor_params/gnssRate", node);
  graphConfigPtr_->imuTimeOffset = tryGetParam<double>("sensor_params/imuTimeOffset", node);
  graphConfigPtr_->useIsam = tryGetParam<bool>("graph_params/useIsam", node);
  graphConfigPtr_->smootherLag = tryGetParam<double>("graph_params/smootherLag", node);

  graphConfigPtr_->additionalIterations = tryGetParam<int>("graph_params/additionalOptimizationIterations", node);
  graphConfigPtr_->findUnusedFactorSlots = tryGetParam<bool>("graph_params/findUnusedFactorSlots", node);
  graphConfigPtr_->enableDetailedResults = tryGetParam<bool>("graph_params/enableDetailedResults", node);
  graphConfigPtr_->usingFallbackGraphFlag = tryGetParam<bool>("graph_params/usingFallbackGraph", node);

  // Outlier Parameters
  graphConfigPtr_->gnssOutlierThresold = tryGetParam<double>("outlier_params/gnssOutlierThreshold", node);

  // Noise Parameters
  graphConfigPtr_->accNoiseDensity = tryGetParam<double>("noise_params/accNoiseDensity", node);
  graphConfigPtr_->accBiasRandomWalk = tryGetParam<double>("noise_params/accBiasRandomWalk", node);
  {
    const double accBiasPrior = tryGetParam<double>("noise_params/accBiasPrior", node);
    graphConfigPtr_->accBiasPrior = Eigen::Vector3d(accBiasPrior, accBiasPrior, accBiasPrior);
  }
  graphConfigPtr_->gyroNoiseDensity = tryGetParam<double>("noise_params/gyrNoiseDensity", node);
  graphConfigPtr_->gyroBiasRandomWalk = tryGetParam<double>("noise_params/gyrBiasRandomWalk", node);
  {
    const double gyroBiasPrior = tryGetParam<double>("noise_params/gyrBiasPrior", node);
    graphConfigPtr_->gyroBiasPrior = Eigen::Vector3d(gyroBiasPrior, gyroBiasPrior, gyroBiasPrior);
  }
  graphConfigPtr_->integrationNoiseDensity = tryGetParam<double>("noise_params/integrationNoiseDensity", node);
  graphConfigPtr_->biasAccOmegaPreint = tryGetParam<double>("noise_params/biasAccOmegaPreInt", node);
  {
    const auto poseBetweenNoise = tryGetParam<std::vector<double>>("noise_params/poseBetweenNoise", node);
    poseBetweenNoise_ << poseBetweenNoise[0], poseBetweenNoise[1], poseBetweenNoise[2], poseBetweenNoise[3], poseBetweenNoise[4],
        poseBetweenNoise[5];
  }
  {
    const auto poseUnaryNoise = tryGetParam<std::vector<double>>("noise_params/poseUnaryNoise", node);
    poseUnaryNoise_ << poseUnaryNoise[0], poseUnaryNoise[1], poseUnaryNoise[2], poseUnaryNoise[3], poseUnaryNoise[4], poseUnaryNoise[5];
  }
  gnssPositionUnaryNoise_ = tryGetParam<double>("noise_params/gnssPositionUnaryNoise", node);
  gnssHeadingUnaryNoise_ = tryGetParam<double>("noise_params/gnssHeadingUnaryNoise", node);

  // Relinearization
  graphConfigPtr_->positionReLinTh = tryGetParam<double>("relinearization_params/positionReLinTh", node);
  graphConfigPtr_->rotationReLinTh = tryGetParam<double>("relinearization_params/rotationReLinTh", node);
  graphConfigPtr_->velocityReLinTh = tryGetParam<double>("relinearization_params/velocityReLinTh", node);
  graphConfigPtr_->accBiasReLinTh = tryGetParam<double>("relinearization_params/accBiasReLinTh", node);
  graphConfigPtr_->gyroBiasReLinTh = tryGetParam<double>("relinearization_params/gyroBiasReLinTh", node);
  graphConfigPtr_->relinearizeSkip = tryGetParam<int>("relinearization_params/relinearizeSkip", node);
  graphConfigPtr_->enableRelinearization = tryGetParam<bool>("relinearization_params/enableRelinearization", node);
  graphConfigPtr_->evaluateNonlinearError = tryGetParam<bool>("relinearization_params/evaluateNonlinearError", node);
  graphConfigPtr_->cacheLinearizedFactors = tryGetParam<bool>("relinearization_params/cacheLinearizedFactors", node);
  graphConfigPtr_->enablePartialRelinearizationCheck =
      tryGetParam<bool>("relinearization_params/enablePartialRelinearizationCheck", node);

  // Common Parameters
  verboseLevel_ = tryGetParam<int>("common_params/verbosity", node);
  graphConfigPtr_->verboseLevel = verboseLevel_;

  if (graphConfigPtr_->usingGnssFlag) {
    // Gnss parameters
    gnssHandlerPtr_->usingGnssReferenceFlag = tryGetParam<bool>("gnss/useGnssReference", node);
    {
      const double referenceLatitude = tryGetParam<double>("gnss/referenceLatitude", node);
      gnssHandlerPtr_->setGnssReferenceLatitude(referenceLatitude);
    }
    {
      const double referenceLongitude = tryGetParam<double>("gnss/referenceLongitude", node);
      gnssHandlerPtr_->setGnssReferenceLongitude(referenceLongitude);
    }
    {
      const double referenceAltitude = tryGetParam<double>("gnss/referenceAltitude", node);
      gnssHandlerPtr_->setGnssReferenceAltitude(referenceAltitude);
    }
    {
      const double referenceHeading = tryGetParam<double>("gnss/referenceHeading", node);
      gnssHandlerPtr_->setGnssReferenceHeading(referenceHeading);
    }
  }
}

}  // namespace excavator_se
