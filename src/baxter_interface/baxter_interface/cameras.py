#!/usr/bin/env python3
"""
ROS 2 wrist camera processing node.

Subscribes to ``/cameras/<name>/image`` (``sensor_msgs/Image``), applies configurable
per-camera corrections (optional vignetting map, white-balance gains, gamma LUT) when
enabled, and publishes ``/cameras/<name>/image/processed`` plus a JPEG copy on
``/cameras/<name>/image/processed/compressed``.
"""

from __future__ import annotations

from pathlib import Path
import threading
from typing import Any

from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
from rcl_interfaces.msg import IntegerRange, ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
import yaml

DEFAULT_CAMERAS = ('left_hand_camera', 'right_hand_camera')


def default_config_path() -> Path:
    """Return the installed ``cameras.yaml`` path (or source tree fallback)."""
    source = Path(__file__).resolve().parents[1] / 'config' / 'cameras.yaml'
    if source.exists():
        return source
    return Path(get_package_share_directory('baxter_interface')) / 'config' / 'cameras.yaml'


def decode_image(msg: Image) -> np.ndarray:
    """Decode a ROS ``sensor_msgs/Image`` into a contiguous BGR uint8 array."""
    h, w = msg.height, msg.width
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding == 'bgra8':
        return raw.reshape(h, w, 4)[:, :, :3].copy()
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(raw.reshape(h, w, 3), cv2.COLOR_RGB2BGR)
    if msg.encoding == 'rgba8':
        return cv2.cvtColor(raw.reshape(h, w, 4), cv2.COLOR_RGBA2BGR)
    return raw.reshape(h, w, 3).copy()


def build_gamma_lut(gamma: float) -> np.ndarray:
    """Build a 256-entry uint8 lookup table for ``gamma``."""
    return np.array([((i / 255.0) ** (1.0 / gamma)) * 255 for i in range(256)], dtype=np.uint8)


def apply_corrections(
    bgr: np.ndarray,
    vignetting: np.ndarray | None = None,
    wb_gains: list[float] | tuple[float, ...] = (1.0, 1.0, 1.0),
    gamma: float = 1.0,
    lut: np.ndarray | None = None,
) -> np.ndarray:
    """Apply vignetting gain map, BGR white-balance gains, and gamma correction."""
    h, w = bgr.shape[:2]
    img = bgr.astype(np.float32)
    if vignetting is not None:
        vig = vignetting if vignetting.shape == (h, w) else cv2.resize(vignetting, (w, h))
        for c in range(3):
            img[:, :, c] *= vig
    for c in range(3):
        img[:, :, c] *= float(wb_gains[c])
    np.clip(img, 0, 255, out=img)
    out = img.astype(np.uint8)
    if gamma != 1.0 or lut is not None:
        return cv2.LUT(out, lut if lut is not None else build_gamma_lut(gamma))
    return out


def load_camera_config(
    path: Path, cameras: tuple[str, ...] | list[str]
) -> dict[str, dict[str, Any]]:
    """Load per-camera correction settings from YAML, ignoring missing optional files."""
    if not path.is_file():
        return {}
    data = yaml.safe_load(path.read_text()) or {}
    cameras_cfg = data.get('cameras')
    if isinstance(cameras_cfg, dict) and isinstance(cameras_cfg.get('ros__parameters'), dict):
        data = cameras_cfg['ros__parameters']
    loaded: dict[str, dict[str, Any]] = {}
    for cam in cameras:
        entry = data.get(cam)
        if not isinstance(entry, dict):
            continue
        vig = None
        vig_name = entry.get('vignetting_file', '')
        if vig_name:
            vig_path = Path(vig_name)
            if not vig_path.is_absolute():
                vig_path = path.parent / vig_path
            if vig_path.is_file():
                vig = np.load(vig_path)
        gamma = float(entry.get('gamma', 1.0))
        wb = [float(x) for x in entry.get('wb_gains_bgr', [1.0, 1.0, 1.0])]
        loaded[cam] = {
            'vignetting': vig,
            'wb': wb,
            'gamma': gamma,
            'lut': build_gamma_lut(gamma) if gamma != 1.0 else None,
        }
    return loaded


class CamerasNode(Node):
    """Republish Baxter wrist camera streams with configurable image processing and JPEG output."""

    def __init__(self) -> None:
        super().__init__('cameras')
        self._lock = threading.Lock()
        self.declare_parameter(
            'config_file',
            str(default_config_path()),
            ParameterDescriptor(
                description='Path to wrist camera correction YAML', read_only=True
            ),
        )
        self.declare_parameter(
            'enabled',
            True,
            ParameterDescriptor(
                description='Enable color/gamma/vignetting processing (false = passthrough)'
            ),
        )
        self.declare_parameter(
            'jpeg_quality',
            90,
            ParameterDescriptor(
                description='JPEG compression quality (1-100)',
                integer_range=[IntegerRange(from_value=1, to_value=100, step=1)],
            ),
        )
        self.declare_parameter(
            'cameras',
            list(DEFAULT_CAMERAS),
            ParameterDescriptor(
                description='Camera names under /cameras/<name>/image', read_only=True
            ),
        )

        self._config_path = Path(str(self.get_parameter('config_file').value))
        self._enabled = bool(self.get_parameter('enabled').value)
        self._jpeg_quality = int(self.get_parameter('jpeg_quality').value)
        self._cameras = [str(c) for c in self.get_parameter('cameras').value]

        self._corrections = (
            load_camera_config(self._config_path, self._cameras) if self._enabled else {}
        )
        if self._enabled and not self._corrections:
            self.get_logger().info(
                f'No active entries in {self._config_path}; publishing passthrough streams'
            )
        self.add_on_set_parameters_callback(self._on_parameters)

        self._pubs: dict[str, Any] = {}
        self._jpeg_pubs: dict[str, Any] = {}
        for cam in self._cameras:
            self._pubs[cam] = self.create_publisher(Image, f'/cameras/{cam}/image/processed', 1)
            self._jpeg_pubs[cam] = self.create_publisher(
                CompressedImage, f'/cameras/{cam}/image/processed/compressed', 1
            )
            self.create_subscription(
                Image,
                f'/cameras/{cam}/image',
                lambda msg, c=cam: self._on_image(c, msg),
                qos_profile_sensor_data,
            )
            corr = self._corrections.get(cam)
            if corr:
                vig_status = 'yes' if corr['vignetting'] is not None else 'no'
                self.get_logger().info(
                    f'{cam}: wb={corr["wb"]}, gamma={corr["gamma"]}, vignetting={vig_status}'
                )
            else:
                self.get_logger().info(f'{cam}: passthrough (no correction entry or disabled)')

    def _on_parameters(self, params) -> SetParametersResult:
        with self._lock:
            for param in params:
                if param.name == 'enabled':
                    enabled = bool(param.value)
                    self._enabled = enabled
                    self._corrections = (
                        load_camera_config(self._config_path, self._cameras) if enabled else {}
                    )
                elif param.name == 'jpeg_quality':
                    q = int(param.value)
                    if not 1 <= q <= 100:
                        return SetParametersResult(
                            successful=False, reason='jpeg_quality must be in [1, 100]'
                        )
                    self._jpeg_quality = q
        return SetParametersResult(successful=True)

    def _on_image(self, cam: str, msg: Image) -> None:
        bgr = decode_image(msg)
        with self._lock:
            corr = self._corrections.get(cam)
            jpeg_quality = self._jpeg_quality
        if corr is not None:
            result = apply_corrections(
                bgr, corr['vignetting'], corr['wb'], corr['gamma'], corr['lut']
            )
        else:
            result = bgr

        h, w = result.shape[:2]
        out = Image()
        out.header = msg.header
        out.height = h
        out.width = w
        out.encoding = 'bgr8'
        out.step = w * 3
        out.data = result.tobytes()
        self._pubs[cam].publish(out)

        ok, jpeg = cv2.imencode('.jpg', result, [cv2.IMWRITE_JPEG_QUALITY, jpeg_quality])
        if ok:
            self._jpeg_pubs[cam].publish(
                CompressedImage(
                    header=msg.header, format='bgr8; jpeg compressed bgr8', data=jpeg.tobytes()
                )
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CamerasNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
