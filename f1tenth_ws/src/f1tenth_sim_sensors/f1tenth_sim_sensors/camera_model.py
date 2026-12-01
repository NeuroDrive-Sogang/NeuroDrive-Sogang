"""Cameras on the vehicle and the Unity -> OAK view reprojection (simulation side only).

The virtual OAK is either the measured floor homography of the real OAK (HomographyCamera,
default since 2026-11-12) or a pinhole model (PinholeCamera, e.g. the 2026-11-10 fit).

Vehicle frame: origin on the floor under the rear axle, x forward, y left, z up.
A pinhole camera is (fx, fy, cx, cy, width, height) + mount (height above the floor, pitch
down, forward/lateral position, yaw left-positive); its projection is the same as the
2026-11-10 fitted OAK pinhole model.

The simulator shows the controller what the real OAK would see: every OAK pixel ray is
intersected with the floor (or, above the horizon, taken as a direction at 1 km) and looked
up in the Unity camera image. For the floor, where the lane tape is, this is exact; walls and
cones get a small parallax error (the Unity and OAK lenses are a few cm apart). The
controller's own calibration is NOT used here, so a calibration error of the controller
shows up in the simulator the same way it does on the car.
"""
import math

import numpy as np


class PinholeCamera:
    def __init__(self, fx, fy, cx, cy, width, height, height_m, pitch_deg, forward_m, lateral_m=0.0, yaw_deg=0.0):
        if fx <= 0 or fy <= 0 or width <= 0 or height <= 0 or height_m <= 0:
            raise ValueError('focal lengths, image size and camera height must be positive')
        self.fx, self.fy, self.cx, self.cy = float(fx), float(fy), float(cx), float(cy)
        self.width, self.height = int(width), int(height)
        self.pos = np.array([float(forward_m), float(lateral_m), float(height_m)])
        self.pitch, self.yaw = math.radians(pitch_deg), math.radians(yaw_deg)

    @classmethod
    def from_vertical_fov(cls, fov_deg, width, height, **mount):
        """Unity camera: square pixels, principal point at the image centre."""
        f = (height / 2.0) / math.tan(math.radians(fov_deg) / 2.0)
        return cls(f, f, width / 2.0, height / 2.0, width, height, **mount)

    def vehicle_to_pixel(self, points):
        """(N,3) vehicle points -> u, v, valid (in front of the lens)."""
        d = np.asarray(points, dtype=np.float64) - self.pos
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)                     # undo the camera yaw
        dx, dy, dz = c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1], d[:, 2]
        ct, st = math.cos(self.pitch), math.sin(self.pitch)
        zc = dx * ct - dz * st                                              # optical axis (pitched down)
        yc = -dx * st - dz * ct                                             # image down
        xc = -dy                                                            # image right
        ok = zc > 1e-9
        zs = np.where(ok, zc, 1.0)
        return self.cx + self.fx * xc / zs, self.cy + self.fy * yc / zs, ok

    def pixel_rays(self, u, v):
        """Ray directions (N,3) in the vehicle frame for pixels u, v (inverse of vehicle_to_pixel)."""
        xc = (np.asarray(u, dtype=np.float64) - self.cx) / self.fx
        yc = (np.asarray(v, dtype=np.float64) - self.cy) / self.fy
        ct, st = math.cos(self.pitch), math.sin(self.pitch)
        dx, dz = ct - st * yc, -st - ct * yc                                # with zc = 1
        dy = -xc
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.stack((c * dx - s * dy, s * dx + c * dy, dz), axis=-1)

    def ground_points(self, u, v, far_m=1000.0):
        """Floor intersection of each pixel ray; rays at/above the horizon -> point far_m along the ray."""
        rays = self.pixel_rays(u, v)
        down = rays[..., 2] < -1e-9
        t = np.where(down, self.pos[2] / np.where(down, -rays[..., 2], 1.0), np.inf)
        t = np.minimum(t, far_m / np.linalg.norm(rays, axis=-1))
        return self.pos + rays * t[..., None]

    def horizon_row(self):
        return self.cy - self.fy * math.tan(self.pitch)


class HomographyCamera:
    """The real OAK as measured on the floor: a 3x3 homography from published image pixels
    (1280x720, already rotated 180 deg on the device) to the floor in the FRONT-axle frame
    (x forward, y left), e.g. the 2026-11-12 BEV calibration (bev_3m_20261112/bev_config.json).

    Floor pixels use the homography exactly. For the ray of every pixel only the lens position is
    added: with q = H [u v 1] and w = sign * q2 (> 0 for pixels that see the floor ahead),
        D = sign * (q0, q1, 0) + w * (front_axle - lens_x, -lens_y, -lens_z)
    is the ray direction for all pixels - floor pixels (w > 0, D points down to the measured floor
    point), the horizon (w = 0, horizontal) and pixels above it (w < 0: the homography sends them
    to the floor behind the lens, D points up). So the view is continuous across the horizon and no
    intrinsics are assumed; the lens position only matters for things above the floor (parallax).
    """

    def __init__(self, homography, width, height, front_axle_m, lens_m):
        self.H = np.asarray(homography, dtype=np.float64).reshape(3, 3)
        self.width, self.height = int(width), int(height)
        self.front_axle = float(front_axle_m)
        self.pos = np.asarray(lens_m, dtype=np.float64).reshape(3)
        if (not np.isfinite(self.H).all() or abs(np.linalg.det(self.H)) < 1e-12 or self.width <= 0
                or self.height <= 0 or not np.isfinite(self.pos).all() or self.pos[2] <= 0):
            raise ValueError('homography must be finite and invertible, image size and lens height positive')
        q = self.H @ np.array([self.width / 2.0, self.height - 1.0, 1.0])
        self.sign = 1.0 if q[2] > 0 else -1.0                   # the bottom-centre pixel sees the floor ahead
        if q[0] / q[2] + self.front_axle <= self.pos[0]:
            raise ValueError('the bottom-centre pixel must see the floor ahead of the lens')

    def pixel_rays(self, u, v):
        """Ray directions (N,3) in the vehicle (rear-axle) frame, not normalised."""
        u = np.asarray(u, dtype=np.float64)
        v = np.asarray(v, dtype=np.float64)
        q = self.H @ np.stack([u.ravel(), v.ravel(), np.ones(u.size)])
        w = self.sign * q[2]
        rays = np.stack([self.sign * q[0] + w * (self.front_axle - self.pos[0]),
                         self.sign * q[1] - w * self.pos[1],
                         -w * self.pos[2]], axis=-1)
        return rays.reshape(u.shape + (3,))

    def ground_points(self, u, v, far_m=1000.0):
        """Floor point of each pixel (the measured homography); horizon/sky -> point far_m along the ray."""
        rays = self.pixel_rays(u, v)
        down = rays[..., 2] < -1e-12
        t = np.where(down, self.pos[2] / np.where(down, -rays[..., 2], 1.0), np.inf)
        t = np.minimum(t, far_m / np.linalg.norm(rays, axis=-1))
        return self.pos + rays * t[..., None]

    def floor_to_pixel(self, points):
        """(N,2|3) floor points (rear-axle frame) -> u, v through the inverse homography."""
        p = np.asarray(points, dtype=np.float64)
        g = np.stack([p[:, 0] - self.front_axle, p[:, 1], np.ones(len(p))])
        q = np.linalg.solve(self.H, g)
        return q[0] / q[2], q[1] / q[2]

    def horizon_row(self, u=None):
        """Image row of the horizon (homography denominator = 0) at column u (default: centre)."""
        u = self.width / 2.0 if u is None else float(u)
        return -(self.H[2, 0] * u + self.H[2, 2]) / self.H[2, 1]


def reprojection_maps(src, dst):
    """cv2.remap tables that render camera `dst` (the OAK) from an image of camera `src` (Unity)."""
    u, v = np.meshgrid(np.arange(dst.width, dtype=np.float64), np.arange(dst.height, dtype=np.float64))
    pts = dst.ground_points(u.ravel(), v.ravel())
    us, vs, ok = src.vehicle_to_pixel(pts)
    us = np.where(ok, us, -1.0).reshape(dst.height, dst.width).astype(np.float32)
    vs = np.where(ok, vs, -1.0).reshape(dst.height, dst.width).astype(np.float32)
    covered = float(np.mean((us >= 0) & (us <= src.width - 1) & (vs >= 0) & (vs <= src.height - 1)))
    return us, vs, covered
