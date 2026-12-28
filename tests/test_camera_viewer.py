import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "windows"))
sys.path.insert(0, str(ROOT / "tools"))

from camera_streamer import DEFAULT_VIEWS, FrameSource, placeholder_jpeg, resolve_sources
from camera_viewer import VIEW_TITLES, stream_url


class Args:
    def __init__(self, **kwargs):
        self.camera = kwargs.get("camera", [])
        self.name = kwargs.get("name", [])
        self.overhead = kwargs.get("overhead")
        self.left_wrist = kwargs.get("left_wrist")
        self.right_wrist = kwargs.get("right_wrist")
        self.test_pattern = kwargs.get("test_pattern", False)


def test_default_views_are_overhead_and_wrists():
    assert DEFAULT_VIEWS == ("overhead", "left_wrist", "right_wrist")
    assert VIEW_TITLES["overhead"] == "PSVR2 Overhead"
    assert VIEW_TITLES["left_wrist"] == "PSVR2 Left Wrist"
    assert VIEW_TITLES["right_wrist"] == "PSVR2 Right Wrist"


def test_stream_url_uses_named_camera_path():
    assert stream_url("http://192.168.1.20:5566/", "left_wrist") == "http://192.168.1.20:5566/cam/left_wrist"


def test_named_linux_cameras_keep_stable_stream_names():
    cameras, names, test_pattern = resolve_sources(
        Args(overhead="0", left_wrist="2", right_wrist="4")
    )
    assert cameras == ["0", "2", "4"]
    assert names == ["overhead", "left_wrist", "right_wrist"]
    assert test_pattern is False


def test_test_pattern_defaults_to_three_views():
    cameras, names, test_pattern = resolve_sources(Args(test_pattern=True))
    assert cameras == []
    assert names == ["overhead", "left_wrist", "right_wrist"]
    assert test_pattern is True


def test_placeholder_jpeg_starts_with_jpeg_marker():
    payload = placeholder_jpeg("overhead")
    assert payload[:2] == b"\xff\xd8"


def test_hardware_source_serves_placeholder_until_first_frame():
    source = FrameSource.__new__(FrameSource)
    source.test_pattern = False
    source.names = ["overhead"]
    source.width = 640
    source.height = 480
    source._latest = [None]
    payload = source.jpeg("overhead")
    assert payload[:2] == b"\xff\xd8"
