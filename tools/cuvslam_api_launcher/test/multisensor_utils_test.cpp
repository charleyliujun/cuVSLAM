/*
 * Copyright (c) 2026, NVIDIA CORPORATION. All rights reserved.
 *
 * NVIDIA software released under the NVIDIA Community License is intended to be used to enable
 * the further development of AI and robotics technologies. Such software has been designed, tested,
 * and optimized for use with NVIDIA hardware, and this License grants permission to use the software
 * solely with such hardware.
 * Subject to the terms of this License, NVIDIA confirms that you are free to commercially use,
 * modify, and distribute the software with NVIDIA hardware. NVIDIA does not claim ownership of any
 * outputs generated using the software or derivative works thereof. Any code contributions that you
 * share with NVIDIA are licensed to NVIDIA as feedback under this License and may be incorporated
 * in future releases without notice or attribution.
 * By using, reproducing, modifying, distributing, performing, or displaying any portion or element
 * of the software or derivative works thereof, you agree to be bound by this License.
 */

#include "multisensor_utils.h"

#include <string>
#include <vector>

#include "common/include_gtest.h"

namespace cuvslam::api_launcher {
namespace {

TEST(MultisensorUtilsTest, ParsesDepthCameraIds) {
  std::vector<int32_t> ids;
  std::string error;

  EXPECT_TRUE(ParseMultisensorDepthCameraIds("2,0,5", ids, error));
  EXPECT_EQ(ids, (std::vector<int32_t>{2, 0, 5}));
  EXPECT_TRUE(error.empty());
}

TEST(MultisensorUtilsTest, AcceptsEmptyDepthCameraList) {
  std::vector<int32_t> ids{1};
  std::string error;

  EXPECT_TRUE(ParseMultisensorDepthCameraIds("", ids, error));
  EXPECT_TRUE(ids.empty());
}

TEST(MultisensorUtilsTest, RejectsInvalidDepthCameraIds) {
  std::vector<int32_t> ids{7};
  std::string error;

  EXPECT_FALSE(ParseMultisensorDepthCameraIds("0,-1", ids, error));
  EXPECT_EQ(ids, (std::vector<int32_t>{7}));
  EXPECT_FALSE(error.empty());

  EXPECT_FALSE(ParseMultisensorDepthCameraIds("2,2", ids, error));
  EXPECT_EQ(ids, (std::vector<int32_t>{7}));
  EXPECT_FALSE(error.empty());

  EXPECT_FALSE(ParseMultisensorDepthCameraIds("0,camera2", ids, error));
  EXPECT_EQ(ids, (std::vector<int32_t>{7}));
  EXPECT_FALSE(error.empty());
}

TEST(MultisensorUtilsTest, IdentifiesConfiguredDepthCameras) {
  Odometry::Config config;
  config.multisensor_settings.depth_camera_ids = {0, 2};

  EXPECT_TRUE(IsMultisensorDepthCamera(config, 0));
  EXPECT_FALSE(IsMultisensorDepthCamera(config, 1));
  EXPECT_TRUE(IsMultisensorDepthCamera(config, 2));
}

TEST(MultisensorUtilsTest, IdentifiesSensorInputsUsedByEachMode) {
  EXPECT_TRUE(OdometryModeUsesDepth(Odometry::OdometryMode::RGBD));
  EXPECT_TRUE(OdometryModeUsesDepth(Odometry::OdometryMode::Multisensor));
  EXPECT_FALSE(OdometryModeUsesDepth(Odometry::OdometryMode::Multicamera));

  EXPECT_TRUE(OdometryModeUsesImu(Odometry::OdometryMode::Inertial));
  EXPECT_TRUE(OdometryModeUsesImu(Odometry::OdometryMode::Multisensor));
  EXPECT_FALSE(OdometryModeUsesImu(Odometry::OdometryMode::Multicamera));
}

}  // namespace
}  // namespace cuvslam::api_launcher
