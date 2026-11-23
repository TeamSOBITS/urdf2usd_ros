"""lens_from_camera_info: ROS camera_info YAML -> opencv_fisheye lens of a centred, larger render."""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import yaml  # noqa: E402

from utils.camera_info import crop_offset, lens_from_camera_info  # noqa: E402

INFO = """image_width: 640
image_height: 480
camera_matrix: {rows: 3, cols: 3, data: [270.47, 0.0, 320.5, 0.0, 270.47, 242.5, 0.0, 0.0, 1.0]}
distortion_model: equidistant
distortion_coefficients: {rows: 1, cols: 4, data: [-0.0426, -0.002615, -0.0013373, 0.00012556]}
"""


def _file(text=INFO):
    f = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
    f.write(text)
    f.close()
    return f.name


def test_same_size():
    lens = lens_from_camera_info({"camera_info": _file()}, 640, 480)
    assert lens == {"model": "opencv_fisheye", "fx": 270.47, "fy": 270.47, "cx": 320.5, "cy": 242.5,
                    "k": [-0.0426, -0.002615, -0.0013373, 0.00012556]}


def test_larger_render_centres_the_calibration():
    # principal point at the render centre: crop offset (88, 64), the crop of sobit_home_bringup
    lens = lens_from_camera_info({"camera_info": "file://" + _file()}, 816, 612)
    assert (lens["cx"], lens["cy"]) == (408.5, 306.5)
    assert crop_offset(816, 612, yaml.safe_load(INFO)) == (88, 64)


def test_package_uri_and_override():
    path = _file()
    lens = lens_from_camera_info({"camera_info": "package://cam/" + os.path.basename(path), "fx": 1.0},
                                 640, 480, {"cam": os.path.dirname(path)})
    assert lens["fx"] == 1.0 and lens["fy"] == 270.47


def test_no_camera_info_is_unchanged():
    lens = {"model": "opencv_fisheye", "fx": 2.0}
    assert lens_from_camera_info(lens, 640, 480) is lens
    assert lens_from_camera_info(None, 640, 480) is None


def test_rejects_plumb_bob_and_odd_offsets():
    for text, size in ((INFO.replace("equidistant", "plumb_bob"), (640, 480)), (INFO, (600, 480))):
        try:
            lens_from_camera_info({"camera_info": _file(text)}, *size)
        except SystemExit:
            continue
        raise AssertionError("accepted %s %s" % (text[-40:], size))


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f()
            print("ok", n)
