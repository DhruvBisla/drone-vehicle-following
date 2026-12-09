"""Geometric pinhole camera. No image detector or estimator is implemented.

Optical frame: x right, y down, z forward. Body: x forward, y left, z up.
Camera pitch is a positive downward mounting angle, fixed relative to body.
Baseline body attitude retains yaw only; real roll/pitch remains future work.
"""

from dataclasses import dataclass
import numpy as np
from .state import DroneState, vector3


@dataclass(frozen=True)
class Camera:
    width: int = 640
    height: int = 480
    vertical_fov_deg: float = 60.0
    downward_pitch_deg: float = 45.0
    offset_body: tuple[float, float, float] = (0.35, 0.0, -0.2)

    def __post_init__(self):
        if self.width <= 0 or self.height <= 0 or not 0 < self.vertical_fov_deg < 180:
            raise ValueError("Invalid image size or vertical field of view.")
        if not np.isfinite(self.downward_pitch_deg):
            raise ValueError("Mounting pitch must be finite.")
        vector3(self.offset_body)

    @property
    def focal_pixels(self):
        return self.height / (2 * np.tan(np.deg2rad(self.vertical_fov_deg) / 2))

    def pose(self, drone: DroneState):
        c, s = np.cos(drone.yaw), np.sin(drone.yaw)
        world_from_body = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
        pitch = np.deg2rad(self.downward_pitch_deg)
        forward = np.array([np.cos(pitch), 0., -np.sin(pitch)])
        right = np.array([0., -1., 0.])
        down = np.cross(forward, right)
        world_from_camera = world_from_body @ np.column_stack([right, down, forward])
        origin = drone.position + world_from_body @ np.asarray(self.offset_body)
        return origin, world_from_camera

    def project(self, point_world, drone: DroneState):
        """Return (pixel_xy, optical_depth, visible); behind-camera pixels are None.

        Pixel coordinates use the continuous image boundary convention [0,W] x
        [0,H], with principal point (W/2,H/2). Visibility is not occlusion-tested.
        """
        origin, rotation = self.pose(drone)
        xyz = rotation.T @ (vector3(point_world) - origin)
        depth = float(xyz[2])
        if depth <= 1e-6:
            return None, depth, False
        pixel = self.focal_pixels * xyz[:2] / depth + [self.width / 2, self.height / 2]
        visible = bool(0 <= pixel[0] < self.width and 0 <= pixel[1] < self.height)
        return pixel, depth, visible
