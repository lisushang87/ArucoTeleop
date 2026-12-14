"""Synthetic camera for the hexagonal-prism tracker, with exact ground truth.

Two hexagonal prisms (IDs 0-5 and 6-11, DICT_4X4_250, 48 mm black squares
on 60 mm faces, as in config.yaml) are rendered into a 424x240 RGB image with
a RealSense-like pinhole model. The rendering uses the same body/marker
convention as tracking/geometry.py and tracking/pose.py:
    R_marker_i = R_body @ F_i^T,   t_marker_i = c - offset * R_marker_i[:, 2]
so that PoseEstimator should recover (c, R_body) for every visible face.
"""
import math
import cv2
import numpy as np
from tracking.geometry import PrismGeometry

WIDTH, HEIGHT = 424, 240
CAMERA_MATRIX = np.array([[310.0, 0.0, 212.0], [0.0, 310.0, 120.0], [0.0, 0.0, 1.0]])
DIST_COEFFS = np.zeros(5)
FPS = 30.0
SUPERSAMPLE = 3


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def trajectory(index):
    """Ground-truth poses (camera optical frame) of both prisms at frame index."""
    t = index / FPS
    poses = {}
    # Prism 1 (left of the image): spins about its own axis, drifts and tilts.
    poses['hex_prism_1'] = (
        np.array([-0.11 + 0.02 * math.sin(0.7 * t), 0.01 * math.sin(1.1 * t), 0.42 + 0.04 * math.sin(0.5 * t)]),
        rot_z(math.radians(10 * math.sin(0.9 * t))) @ rot_x(math.radians(-20 + 8 * math.sin(0.6 * t)))
        @ rot_y(math.radians(50.0 * t)))
    # Prism 2 (right): opposite spin, different distance.
    poses['hex_prism_2'] = (
        np.array([0.12 + 0.02 * math.sin(0.5 * t + 1), -0.01 + 0.01 * math.sin(0.8 * t), 0.48 + 0.03 * math.sin(0.4 * t)]),
        rot_z(math.radians(-8 * math.sin(0.7 * t))) @ rot_x(math.radians(-15 + 6 * math.sin(0.5 * t)))
        @ rot_y(math.radians(-40.0 * t + 25)))
    return poses


class SyntheticCamera:
    def __init__(self, cfg, seed=0):
        self.cfg = cfg
        self.geometry = PrismGeometry(cfg)
        self.rng = np.random.default_rng(seed)
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg['tags']['dictionary']))
        generate = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
        face = cfg['hexagon']['hexagon_size']
        black = cfg['tags']['hexagon_tag_black_size']
        self.face_half = face / 2
        size = 360
        black_px = int(round(size * black / face))
        margin = (size - black_px) // 2
        self.textures = {}
        for mid in sorted(self.geometry.ids):
            tex = np.full((size, size), 255, np.uint8)
            tex[margin:margin + black_px, margin:margin + black_px] = generate(dictionary, mid, black_px)
            self.textures[mid] = cv2.cvtColor(tex, cv2.COLOR_GRAY2BGR)
        self.tex_size = size

    def face_poses(self, name, center, rotation):
        """Yield (marker id, R_marker, t_marker) for every face of one prism."""
        ids = self.geometry.groups[name]
        for face, mid in enumerate(ids):
            r_marker = rotation @ self.geometry.face_rotations[face].astype(float).T
            t_marker = center - self.geometry.center_offset * r_marker[:, 2]
            yield mid, r_marker, t_marker

    def render(self, poses):
        k = SUPERSAMPLE
        big_k = CAMERA_MATRIX.copy()
        big_k[:2] *= k
        big_k[0, 2] = CAMERA_MATRIX[0, 2] * k + (k - 1) / 2
        big_k[1, 2] = CAMERA_MATRIX[1, 2] * k + (k - 1) / 2
        canvas = np.empty((HEIGHT * k, WIDTH * k, 3), np.uint8)
        # Smooth background gradient (a table/wall), not uniform.
        yy, xx = np.mgrid[0:HEIGHT * k, 0:WIDTH * k]
        canvas[:] = (90 + 40 * xx / (WIDTH * k))[..., None].astype(np.uint8)
        canvas[..., 1] = (100 + 30 * yy / (HEIGHT * k)).astype(np.uint8)
        faces = []
        h = self.face_half
        square = np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]])
        for name, (center, rotation) in poses.items():
            for mid, r_marker, t_marker in self.face_poses(name, center, rotation):
                facing = r_marker[:, 2] @ t_marker / np.linalg.norm(t_marker)
                if facing <= 0.05:
                    continue
                pts = (r_marker @ square.T).T + t_marker
                faces.append((float(np.mean(pts[:, 2])), mid, pts, facing))
        src = np.float32([[0, 0], [self.tex_size, 0], [self.tex_size, self.tex_size], [0, self.tex_size]])
        for _, mid, pts, facing in sorted(faces, key=lambda f: -f[0]):
            img_pts, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), big_k, DIST_COEFFS)
            dst = img_pts.reshape(4, 2).astype(np.float32)
            homography = cv2.getPerspectiveTransform(src, dst)
            shade = 0.55 + 0.45 * facing  # Lambert-like shading of oblique faces
            tex = (self.textures[mid].astype(np.float32) * shade).astype(np.uint8)
            warped = cv2.warpPerspective(tex, homography, (WIDTH * k, HEIGHT * k), flags=cv2.INTER_LINEAR)
            mask = cv2.warpPerspective(np.full((self.tex_size, self.tex_size), 255, np.uint8), homography,
                                       (WIDTH * k, HEIGHT * k), flags=cv2.INTER_NEAREST)
            canvas[mask > 0] = warped[mask > 0]
        image = cv2.resize(canvas, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA).astype(np.float32)
        image += self.rng.normal(0.0, 2.0, image.shape)
        return np.clip(image, 0, 255).astype(np.uint8)


def rotation_error_deg(r_a, r_b):
    cos = (np.trace(r_a.T @ r_b) - 1) / 2
    return math.degrees(math.acos(float(np.clip(cos, -1.0, 1.0))))
