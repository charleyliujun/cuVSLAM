from .common import (
    Config,
    get_first_message,
    get_typestore_from_ros_distribution,
    log_rosbag_info,
)

__all__ = [
    "Config",
    "extract_edex",
    "extract_images",
    "extract_videos",
    "get_first_message",
    "get_typestore_from_ros_distribution",
    "log_rosbag_info",
]


def __getattr__(name):
    """Load extraction entry points without importing optional heavy modules eagerly."""
    if name == "extract_edex":
        from .rosbag_edex_extraction import extract_edex

        return extract_edex
    if name == "extract_images":
        from .rosbag_image_extraction import extract_images

        return extract_images
    if name == "extract_videos":
        from .rosbag_video_extraction import extract_videos

        return extract_videos
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
