"""Camera lens settings from a ROS camera_info YAML (the calibration file a real camera driver publishes)."""
import math
import os

import yaml

from .package_paths import find_package


def resolve_uri(uri, package_paths=None):
    """package://<pkg>/<rel> (YAML ros_package_paths first, then ament / prefix scan), file:// or a plain path."""
    if uri.startswith("package://"):
        pkg, _, rel = uri[len("package://"):].partition("/")
        root = (package_paths or {}).get(pkg) or find_package(pkg)
        if not root:
            raise SystemExit(f"Error: cannot resolve {uri}: package '{pkg}' not found (add it to ros_package_paths)")
        return os.path.join(root, rel)
    return uri[len("file://"):] if uri.startswith("file://") else uri


def crop_offset(width, height, info):
    """Whole-pixel offset (x, y) of the calibrated image inside a width x height render whose centre holds the
    principal point (RTX draws the fisheye circle around the image centre); (0, 0) at the calibrated size."""
    if (width, height) == (info["image_width"], info["image_height"]):
        return 0, 0
    k = info["camera_matrix"]["data"]
    dx, dy = math.floor(width / 2 - k[2] + 0.5), math.floor(height / 2 - k[5] + 0.5)
    if not (0 <= dx <= width - info["image_width"] and 0 <= dy <= height - info["image_height"]):
        raise SystemExit(f"Error: a {width}x{height} render cannot hold the {info['image_width']}x"
                         f"{info['image_height']} calibration with its principal point at the centre")
    return dx, dy


def load_camera_info(uri, package_paths=None):
    path = resolve_uri(uri, package_paths)
    with open(path) as f:
        info = yaml.safe_load(f)
    if info.get("distortion_model") != "equidistant":
        raise SystemExit(f"Error: {path}: distortion_model '{info.get('distortion_model')}' is not equidistant")
    return info


def lens_from_camera_info(lens, width, height, package_paths=None):
    """`lens: {camera_info: URI}` -> `lens: {model: opencv_fisheye, fx, fy, cx, cy, k}` for an image of width x height.

    The calibration (distortion_model equidistant, K, D = k1..k4) is of image_width x image_height. A larger render
    (fisheye drawn to the corners of the real frame) keeps fx, fy, k and moves the principal point by
    crop_offset(), which is also where the calibrated frame is cropped back out. Keys given next to camera_info win.
    """
    if not lens or "camera_info" not in lens:
        return lens
    info = load_camera_info(lens["camera_info"], package_paths)
    k = info["camera_matrix"]["data"]
    dx, dy = crop_offset(width, height, info)
    out = {"model": "opencv_fisheye", "fx": k[0], "fy": k[4], "cx": k[2] + dx, "cy": k[5] + dy,
           "k": list(info["distortion_coefficients"]["data"])}
    out.update({key: v for key, v in lens.items() if key != "camera_info"})
    print(f"  + Lens from {lens['camera_info']}: crop offset ({dx}, {dy}) of the "
          f"{info['image_width']}x{info['image_height']} frame in {width}x{height}")
    return out
