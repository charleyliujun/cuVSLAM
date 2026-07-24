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

#include <algorithm>
#include <sstream>
#include <utility>

#include "common/utils.h"

namespace cuvslam::api_launcher {

bool ParseMultisensorDepthCameraIds(const std::string& spec, std::vector<int32_t>& depth_camera_ids,
                                    std::string& error) {
  std::vector<int32_t> parsed_ids;
  try {
    parsed_ids = StringToIntVector<int32_t>(spec, ',');
  } catch (const std::exception& e) {
    error = e.what();
    return false;
  }

  std::vector<int32_t> sorted_ids = parsed_ids;
  std::sort(sorted_ids.begin(), sorted_ids.end());
  if (!sorted_ids.empty() && sorted_ids.front() < 0) {
    error = "camera ids must be non-negative";
    return false;
  }
  if (std::adjacent_find(sorted_ids.begin(), sorted_ids.end()) != sorted_ids.end()) {
    error = "duplicate camera id";
    return false;
  }

  depth_camera_ids = std::move(parsed_ids);
  error.clear();
  return true;
}

bool IsMultisensorDepthCamera(const Odometry::Config& odom_cfg, uint32_t camera_id) {
  const auto& depth_camera_ids = odom_cfg.multisensor_settings.depth_camera_ids;
  const int32_t id = static_cast<int32_t>(camera_id);
  return std::find(depth_camera_ids.begin(), depth_camera_ids.end(), id) != depth_camera_ids.end();
}

bool OdometryModeUsesDepth(Odometry::OdometryMode mode) {
  return mode == Odometry::OdometryMode::RGBD || mode == Odometry::OdometryMode::Multisensor;
}

bool OdometryModeUsesImu(Odometry::OdometryMode mode) {
  return mode == Odometry::OdometryMode::Inertial || mode == Odometry::OdometryMode::Multisensor;
}

}  // namespace cuvslam::api_launcher
