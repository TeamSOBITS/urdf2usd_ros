"""Plain-python test (no Isaac): python tests/test_camera_frames.py"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.dirname(ROOT)
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(SRC, "sobits_robot_descriptor"))
os.environ["SOBITS_ROBOT_DESCRIPTOR_PATH"] = os.pathsep.join(
    os.path.join(SRC, r, f"{r}_description", "config") for r in ("sobit_home", "sobit_light", "sobit_pro"))

from utils.descriptor import _camera_cfg, import_loader

def test_depth_is_labelled_with_the_frame_it_is_rendered_from():
    """Colour and depth come from one simulated camera on the colour frame: depth names that frame too."""
    for robot in ("sobit_home", "sobit_light", "sobit_pro"):
        desc = import_loader().load(robot)
        seen = 0
        for cam in desc.cameras:
            cfg = _camera_cfg(desc, cam)
            if not (cam.color and cam.depth):
                continue
            seen += 1
            assert cfg["parent_link"] == cfg["rgb"]["frame_id"] == desc.frame(cam.color.frame), (robot, cam.name)
            assert cfg["depth"]["frame_id"] == cfg["parent_link"], (robot, cam.name)
        assert seen, robot

def test_sobit_home_head_depth_names_the_color_frame():
    desc = import_loader().load("sobit_home")
    head = next(c for c in desc.cameras if c.name == "head_camera")
    assert _camera_cfg(desc, head)["depth"]["frame_id"] == "head_camera_color_optical_frame"

if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
