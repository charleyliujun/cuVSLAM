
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

#include "camera_rig_edex/camera_rig_edex.h"

#include <algorithm>
#include <fstream>
#include <initializer_list>
#include <stdexcept>
#include <utility>
#include <vector>

#include "common/environment.h"
#include "common/image.h"
#include "common/include_gtest.h"
#include "utils/image_loader.h"

namespace test {
using namespace cuvslam;

class TestableCameraRigEdex : public camera_rig_edex::CameraRigEdex {
public:
  TestableCameraRigEdex() : CameraRigEdex("") {}

  int64_t GetFrameTimestamp(std::initializer_list<std::pair<CameraId, int64_t>> camera_timestamps) const {
    Event event{};
    event.type = EventType::Frame;
    for (const auto& [camera_id, timestamp] : camera_timestamps) {
      event.frame_metadata.camera[camera_id].timestamp_ns = timestamp;
    }
    return get_event_timestamp(event);
  }

  void SetFrameEvents(std::initializer_list<std::pair<CameraId, int64_t>> first_frame,
                      std::initializer_list<std::pair<CameraId, int64_t>> last_frame) {
    events_.clear();
    AddFrameEvent(first_frame);
    AddFrameEvent(last_frame);
  }

  void SetSingleFrame(CameraId camera_id, const std::string& filename, size_t camera_count) {
    cameras_.clear();
    cameras_.resize(camera_count);
    events_.clear();
    eventIndex_ = 0;
    frameIndex_ = 0;

    Event event{};
    event.type = EventType::Frame;
    event.frame_metadata.camera[camera_id].filename = filename;
    event.frame_metadata.camera[camera_id].timestamp_ns = 100;
    events_.push_back(std::move(event));
  }

  const void* GetCameraData(CameraId camera_id) const { return cameras_.at(camera_id).data.data(); }

  bool ReadFrameMetadata(const std::string& filename, const std::vector<CameraId>& selected_cameras) {
    useCameras_ = selected_cameras;
    cameras_.clear();
    cameras_.resize(selected_cameras.size());
    events_.clear();
    return read_frame_metadata(filename);
  }

  size_t GetEventCount() const { return events_.size(); }

  std::vector<CameraId> GetEventCameraIds(size_t event_index) const {
    std::vector<CameraId> camera_ids;
    for (const auto& [camera_id, _] : events_.at(event_index).frame_metadata.camera) {
      camera_ids.push_back(camera_id);
    }
    std::sort(camera_ids.begin(), camera_ids.end());
    return camera_ids;
  }

private:
  void AddFrameEvent(std::initializer_list<std::pair<CameraId, int64_t>> camera_timestamps) {
    Event event{};
    event.type = EventType::Frame;
    for (const auto& [camera_id, timestamp] : camera_timestamps) {
      event.frame_metadata.camera[camera_id].timestamp_ns = timestamp;
    }
    events_.push_back(std::move(event));
  }
};

TEST(CameraRigEdex, FrameTimestampMatchesFirstCameraPassedToTrack) {
  const TestableCameraRigEdex rig;

  EXPECT_EQ(rig.GetFrameTimestamp({{2, 200}}), 200);
  EXPECT_EQ(rig.GetFrameTimestamp({{2, 100}, {1, 150}}), 150);
}

TEST(CameraRigEdex, FirstAndLastTimestampsSupportPartialCameraGroups) {
  TestableCameraRigEdex rig;
  rig.SetFrameEvents({{2, 100}}, {{1, 300}});

  EXPECT_EQ(rig.getFirstTimestamp(), 100);
  EXPECT_EQ(rig.getLastTimestamp(), 300);
}

TEST(CameraRigEdex, EmptyFrameAndEventListTimestampsAreRejected) {
  const TestableCameraRigEdex rig;

  EXPECT_THROW(rig.GetFrameTimestamp({}), std::runtime_error);
  EXPECT_THROW(rig.getFirstTimestamp(), std::runtime_error);
  EXPECT_THROW(rig.getLastTimestamp(), std::runtime_error);
}

TEST(CameraRigEdex, PartialFrameUsesMatchingCameraBuffer) {
  TestableCameraRigEdex rig;
  rig.SetSingleFrame(2, CUVSLAM_TEST_ASSETS "sof/left.png", 3);

  Sources sources;
  Sources masks;
  DepthSources depths;
  Metas metas;
  ASSERT_EQ(rig.getFrame(sources, metas, masks, depths), ErrorCode::S_True);

  ASSERT_EQ(sources.size(), 3);
  EXPECT_EQ(sources[2].data, rig.GetCameraData(2));
  EXPECT_EQ(sources[0].data, nullptr);
  EXPECT_EQ(sources[1].data, nullptr);
  EXPECT_EQ(metas[2].camera_index, 2);
}

TEST(CameraRigEdex, FrameMetadataSkipsGroupsWithoutSelectedCameras) {
  const std::string path = ::testing::TempDir() + "/partial_camera_groups.jsonl";
  {
    std::ofstream file(path);
    file << R"({"frame_id":0,"cams":[{"id":0,"filename":"zero.png","timestamp":100}]})" << '\n'
         << R"({"frame_id":1,"cams":[{"id":2,"filename":"two.png","timestamp":200}]})" << '\n'
         << R"({"frame_id":2,"cams":[{"id":1,"filename":"one.png","timestamp":300}]})" << '\n';
  }

  TestableCameraRigEdex rig;
  ASSERT_TRUE(rig.ReadFrameMetadata(path, {2}));
  ASSERT_EQ(rig.GetEventCount(), 1);
  EXPECT_EQ(rig.GetEventCameraIds(0), std::vector<CameraId>({0}));
}

TEST(CameraRigEdex, FrameMetadataRejectsFileWithoutSelectedCameras) {
  const std::string path = ::testing::TempDir() + "/no_selected_camera_groups.jsonl";
  {
    std::ofstream file(path);
    file << R"({"frame_id":0,"cams":[{"id":0,"filename":"zero.png","timestamp":100}]})" << '\n';
  }

  TestableCameraRigEdex rig;
  EXPECT_FALSE(rig.ReadFrameMetadata(path, {2}));
  EXPECT_EQ(rig.GetEventCount(), 0);
}

TEST(CameraRigEdex, DISABLED_ReadSequence) {
  const std::string sequenceFolder = cuvslam::Environment::GetVar(cuvslam::Environment::CUVSLAM_DATASETS);
  const std::string absEdexFileName = sequenceFolder + "kitti/04/stereo.edex";

  edex::EdexFile f;
  ASSERT_TRUE(f.read(absEdexFileName));

  camera_rig_edex::CameraRigEdex rig(absEdexFileName);
  {
    ASSERT_TRUE(rig.start());
    Sources curr_sources;
    Sources masks_sources;
    DepthSources depth_sources;
    Metas curr_meta;
    size_t frameIndex = 0;

    utils::ImageLoaderT imgLoad;
    while (rig.getFrame(curr_sources, curr_meta, masks_sources, depth_sources)) {
      const size_t nCameras = curr_sources.size();

      TracePrint("[ ");

      // compare cameras pixels
      for (size_t i = 0; i < nCameras; ++i) {
        TracePrint("%zu ", static_cast<size_t>(curr_meta[i].frame_id));

        ImageSource& imgptr = curr_sources[i];

        const size_t h = curr_meta[i].shape.height;
        const size_t w = curr_meta[i].shape.width;
        ASSERT_EQ(frameIndex, curr_meta[i].frame_id);

        // build ImageMatrix over images[i].handle
        const ImageMatrixT eigenImageFromHandle = imgptr.as<uint8_t>(curr_meta[i].shape).cast<float>();

        // build ImageMatrix from file
        ASSERT_TRUE(imgLoad.load(sequenceFolder + f.cameras_[i].sequence[frameIndex]));
        const ImageMatrixT eigenImageFromFile = imgLoad.getImage().cast<float>();

        ASSERT_EQ(eigenImageFromFile.rows(), (Index)h);
        ASSERT_EQ(eigenImageFromFile.cols(), (Index)w);

        // verify pixel by pixel that we have same image in both cases
        for (size_t j = 0; j < h; j++) {
          for (size_t k = 0; k < w; k++) {
            ASSERT_EQ(eigenImageFromFile(j, k), eigenImageFromHandle(j, k));
          }
        }
      }

      TracePrint("]\n");

      ++frameIndex;
    }

    ASSERT_TRUE(rig.stop());
  }
}

}  // namespace test
