# Copyright (c) 2026, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA software released under the NVIDIA Community License is intended to be used to enable
# the further development of AI and robotics technologies. Such software has been designed, tested,
# and optimized for use with NVIDIA hardware, and this License grants permission to use the software
# solely with such hardware.
# Subject to the terms of this License, NVIDIA confirms that you are free to commercially use,
# modify, and distribute the software with NVIDIA hardware. NVIDIA does not claim ownership of any
# outputs generated using the software or derivative works thereof. Any code contributions that you
# share with NVIDIA are licensed to NVIDIA as feedback under this License and may be incorporated
# in future releases without notice or attribution.
# By using, reproducing, modifying, distributing, performing, or displaying any portion or element
# of the software or derivative works thereof, you agree to be bound by this License.

import json
import pathlib
import tempfile
import unittest

import pandas as pd

from cuvslam_tools.bag2edex import Config
from cuvslam_tools.bag2edex.rosbag_image_extraction import (
    extract_frame_metadata,
    get_image_path,
    synchronize_images,
)


class TestRosbagImageExtraction(unittest.TestCase):
    @staticmethod
    def _write_images(
        images_base_path: pathlib.Path, timestamps_df: pd.DataFrame
    ) -> None:
        for topic in timestamps_df.columns:
            for frame_idx, timestamp in enumerate(timestamps_df[topic]):
                if pd.isna(timestamp) or timestamp < 0:
                    continue
                path = get_image_path(images_base_path, topic, frame_idx)
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(f"{topic}:{frame_idx}")

    @staticmethod
    def _timestamps() -> pd.DataFrame:
        return pd.DataFrame(
            {
                "/camera0": [100, 300, 500, -1],
                "/camera1": [105, 200, 305, 505],
            }
        )

    def test_partial_groups_preserve_unmatched_images_and_metadata(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            output_path = pathlib.Path(temp_dir)
            images_base_path = output_path / "images"
            timestamps_df = self._timestamps()
            self._write_images(images_base_path, timestamps_df)

            synchronized = synchronize_images(
                timestamps_df,
                images_base_path,
                sync_threshold_ns=10,
                allow_partial_groups=True,
            )

            self.assertEqual(
                synchronized["/camera0"].tolist(), [100, -1, 300, 500]
            )
            self.assertEqual(
                synchronized["/camera1"].tolist(), [105, 200, 305, 505]
            )
            self.assertEqual(
                get_image_path(images_base_path, "/camera0", 2).read_text(),
                "/camera0:1",
            )
            self.assertFalse(get_image_path(images_base_path, "/camera0", 1).exists())
            self.assertEqual(
                get_image_path(images_base_path, "/camera0", 3).read_text(),
                "/camera0:2",
            )

            config = Config(
                rosbag_path=output_path,
                output_path=output_path,
                camera_info_topics=["/camera0/info", "/camera1/info"],
                image_topics=["/camera0", "/camera1"],
                rig_frame="rig",
                allow_partial_groups=True,
            )
            self.assertEqual(extract_frame_metadata(synchronized, config), 4)

            metadata_path = output_path / "frame_metadata.jsonl"
            metadata = [
                json.loads(line) for line in metadata_path.read_text().splitlines()
            ]
            self.assertEqual(
                [[cam["id"] for cam in frame["cams"]] for frame in metadata],
                [[0, 1], [1], [0, 1], [0, 1]],
            )
            self.assertEqual(
                metadata[1]["cams"][0]["filename"],
                "images/camera1/000001.png",
            )

    def test_complete_group_mode_keeps_legacy_drop_behavior(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            images_base_path = pathlib.Path(temp_dir) / "images"
            timestamps_df = self._timestamps()
            self._write_images(images_base_path, timestamps_df)

            synchronized = synchronize_images(
                timestamps_df,
                images_base_path,
                sync_threshold_ns=10,
            )

            self.assertEqual(synchronized["/camera0"].tolist(), [100, 300, 500])
            self.assertEqual(synchronized["/camera1"].tolist(), [105, 305, 505])
            self.assertEqual(
                get_image_path(images_base_path, "/camera1", 1).read_text(),
                "/camera1:2",
            )

    def test_partial_groups_reject_non_increasing_camera_timestamps(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            images_base_path = pathlib.Path(temp_dir) / "images"
            timestamps_df = pd.DataFrame({"/camera0": [100, 100]})
            self._write_images(images_base_path, timestamps_df)

            with self.assertRaisesRegex(ValueError, "strictly increasing"):
                synchronize_images(
                    timestamps_df,
                    images_base_path,
                    sync_threshold_ns=10,
                    allow_partial_groups=True,
                )

    def test_partial_groups_reject_repeated_canonical_timestamp(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            images_base_path = pathlib.Path(temp_dir) / "images"
            timestamps_df = pd.DataFrame(
                {
                    "/camera0": [200, -1],
                    "/camera1": [100, 200],
                }
            )
            self._write_images(images_base_path, timestamps_df)

            with self.assertRaisesRegex(ValueError, "canonical timestamps"):
                synchronize_images(
                    timestamps_df,
                    images_base_path,
                    sync_threshold_ns=200,
                    allow_partial_groups=True,
                )


if __name__ == "__main__":
    unittest.main()
