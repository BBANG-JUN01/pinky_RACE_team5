"""ArUco floor markers -> marker positions on the floor in the robot base frame.

Base frame: x forward, y left, origin = robot base (same frame as the lidar hits).
Positions come from intersecting the camera ray through the marker centre with
the floor. Camera height/pitch/roll are self-calibrated from the markers: a
marker lying on the floor gives the floor normal (and the camera-floor distance)
through solvePnP; the median over many sightings is used. Config values > 0
override the automatic estimate.
"""
import json, math
from pathlib import Path
import numpy as np


def _rot_y(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

def _rot_x(a):
    c, s = math.cos(a), math.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])

def optical_to_body(v):
    """OpenCV optical (x right, y down, z fwd) -> camera body (x fwd, y left, z up)."""
    v = np.asarray(v, float); return np.array([v[..., 2], -v[..., 0], -v[..., 1]]).T if v.ndim > 1 else np.array([v[2], -v[0], -v[1]])


class CameraModel:
    """Intrinsics + mount. pitch>0 means looking down."""
    def __init__(self, K, dist, x=.03, y=0., yaw=0., height=None, pitch=None, roll=0.):
        self.K = np.asarray(K, float); self.dist = np.asarray(dist, float).ravel()
        self.x, self.y, self.yaw = x, y, yaw; self.height, self.pitch, self.roll = height, pitch, roll

    @property
    def ready(self): return self.height is not None and self.pitch is not None

    def floor_point(self, uv):
        """Pixel(s) -> floor (x, y) in base frame; NaN where the ray misses the floor."""
        import cv2
        uv = np.asarray(uv, float).reshape(-1, 1, 2)
        n = cv2.undistortPoints(uv, self.K, self.dist).reshape(-1, 2)
        rays = optical_to_body(np.column_stack((n, np.ones(len(n)))))
        R = _rot_y(self.pitch) @ _rot_x(self.roll)
        level = rays @ R.T
        down = -level[:, 2]
        t = np.where(down > 1e-3, self.height / np.maximum(down, 1e-3), np.nan)
        fwd, left = t * level[:, 0], t * level[:, 1]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return np.column_stack((self.x + c * fwd - s * left, self.y + s * fwd + c * left))


def intrinsics(width, height, hfov_deg, calibration=''):
    """Calibration file (from tools/camera_calibrate.py) if present, else a pinhole guess."""
    if calibration:
        p = Path(calibration).expanduser()
        if p.exists():
            d = json.loads(p.read_text()); K = np.array(d['K'], float)
            sx, sy = width / d['width'], height / d['height']
            K[0] *= sx; K[1] *= sy
            return K, np.array(d['dist'], float), 'file'
    f = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1.]]), np.zeros(5), 'hfov_guess'


def diagonal_centre(c):
    """Projective centre of a square = intersection of the image diagonals."""
    p0, p1, p2, p3 = np.asarray(c, float)
    d1, d2 = p2 - p0, p3 - p1; A = np.column_stack((d1, -d2))
    if abs(np.linalg.det(A)) < 1e-9: return c.mean(axis=0)
    s = np.linalg.solve(A, p1 - p0)[0]; return p0 + s * d1


def mount_from_pose(rvec, tvec):
    """One marker pose (optical frame) -> (height, pitch, roll) of a camera above the floor."""
    import cv2
    R, _ = cv2.Rodrigues(np.asarray(rvec, float)); t = np.asarray(tvec, float).ravel()
    n = R[:, 2]
    if n @ t > 0: n = -n                      # floor normal pointing back toward the camera
    a, b, c = optical_to_body(n)
    pitch = math.asin(max(-1., min(1., -a))); roll = math.atan2(b, c)
    return float(-(t @ n)), pitch, roll


def detector_parameters(cv2):
    """ArUco detector parameters for both OpenCV APIs.

    OpenCV <= 4.6 (Ubuntu 24.04 / Raspberry Pi apt python3-opencv) exposes the
    old API: cv2.aruco.DetectorParameters() exists there but returns an
    uninitialised object and setting a field segfaults the whole process.
    Use DetectorParameters_create() whenever the old API is present; only the
    4.7+ API (ArucoDetector) gets the plain constructor.
    """
    if not hasattr(cv2.aruco, 'ArucoDetector') and hasattr(cv2.aruco, 'DetectorParameters_create'):
        return cv2.aruco.DetectorParameters_create()
    return cv2.aruco.DetectorParameters()


class MarkerEstimator:
    def __init__(self, cfg):
        import cv2
        self.cv2 = cv2; self.cfg = cfg
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg.marker_dict))
        params = detector_parameters(cv2)
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        params.minMarkerPerimeterRate = .01   # small, distant floor markers
        if hasattr(cv2.aruco, 'ArucoDetector'):
            det = cv2.aruco.ArucoDetector(dictionary, params); self._detect = det.detectMarkers
        else:
            self._detect = lambda g: cv2.aruco.detectMarkers(g, dictionary, parameters=params)
        self.ids = {int(cfg.marker_id_a), int(cfg.marker_id_b)}
        self.model = None; self.samples = []; self.size = None
        fixed = getattr(cfg, 'camera_rotation', 'auto')
        self.rotation = None if fixed == 'auto' else int(fixed)   # 180: camera mounted upside down
        self.votes = {0: [], 180: []}

    def _ensure_model(self, w, h):
        if self.model is not None and self.size == (w, h): return
        cfg = self.cfg; K, dist, src = intrinsics(w, h, cfg.camera_hfov_deg, cfg.camera_calibration)
        self.model = CameraModel(K, dist, cfg.camera_x, cfg.camera_y, math.radians(cfg.camera_yaw_deg),
                                 cfg.camera_mount_height if cfg.camera_mount_height > 0 else None,
                                 math.radians(cfg.camera_pitch_deg) if cfg.camera_pitch_deg > -90 else None)
        self.intrinsics_source = src; self.size = (w, h); self.samples = []; self.votes = {0: [], 180: []}

    def _rotate(self, px, rot):
        """Pixel coordinates as an upright camera would see them (180: image rotated)."""
        if rot != 180: return px
        w, h = self.size; return np.column_stack((w - 1 - px[:, 0], h - 1 - px[:, 1]))

    def _plausible(self, corners):
        """Best plausible (height, pitch, roll) for these (upright) corners, or None."""
        cv2 = self.cv2; s = self.cfg.marker_size / 2
        obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], float)
        try:
            n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, corners.astype(float), self.model.K, self.model.dist,
                                                        flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error: return None
        best = None
        for r, t in zip(rvecs, tvecs):
            h, p, ro = mount_from_pose(r, t)
            if not (.02 < h < .40 and math.radians(-5) < p < math.radians(75) and abs(ro) < math.radians(20)): continue
            if np.linalg.norm(t) > .9: continue          # far markers: pose too noisy
            score = abs(ro) + (abs(p - np.median([q[1] for q in self.samples])) if self.samples else 0.)
            if best is None or score < best[0]: best = (score, h, p, ro)
        return None if best is None else best[1:]

    def horizon_offset(self, raw_corners):
        """Signed pixel distance from the floor's horizon line down to the marker centre.
        The horizon is the image of the floor plane's line at infinity, from the marker's
        homography. A camera above the floor always sees the floor below its horizon, so
        > 0 means an upright image, < 0 an image rotated 180 deg. Independent of pitch."""
        cv2 = self.cv2; s = self.cfg.marker_size / 2
        plane = np.array([[-s, s], [s, s], [s, -s], [-s, -s]], np.float32)
        H = cv2.getPerspectiveTransform(plane, np.asarray(raw_corners, np.float32))
        a, b, c = np.linalg.inv(H).T @ np.array([0., 0., 1.])
        u, v = diagonal_centre(raw_corners)
        if abs(b) < 1e-9: return 0.
        return float(v - (-(a * u + c) / b))

    def _vote_rotation(self, raw_corners):
        off = self.horizon_offset(raw_corners)
        if off > 2: self.votes[0].append(1)
        elif off < -2: self.votes[180].append(1)
        a, b = len(self.votes[0]), len(self.votes[180])
        if max(a, b) >= 5 and max(a, b) >= 4 * min(a, b): self.rotation = 0 if a > b else 180

    def _pitch_from_height(self, corners):
        """Known camera height: pitch from the direction to the marker centre (PnP distance).
        Well conditioned even at grazing angles, unlike the PnP plane normal."""
        cv2 = self.cv2; s = self.cfg.marker_size / 2
        obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], float)
        try: ok, r, t = cv2.solvePnP(obj, corners.astype(float), self.model.K, self.model.dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        except cv2.error: return None
        if not ok: return None
        tb = optical_to_body(np.asarray(t, float).ravel()); d = float(np.linalg.norm(tb))
        if not .1 < d < .9 or self.model.height >= d: return None
        elevation = math.atan2(tb[2], math.hypot(tb[0], tb[1]))    # negative: below the optical axis
        return math.asin(self.model.height / d) + elevation          # looking down by this much

    def _learn_mount(self, raw_corners):
        if self.rotation is None:
            self._vote_rotation(raw_corners)
            if self.rotation is None: return
        corners = self._rotate(raw_corners, self.rotation)
        if self.cfg.camera_mount_height > 0:
            if self.cfg.camera_pitch_deg > -90: return
            p = self._pitch_from_height(corners)
            if p is None or not math.radians(-15) < p < math.radians(70): return
            self.samples.append((self.model.height, p, 0.)); self.samples = self.samples[-60:]
            if len(self.samples) >= 5: self.model.pitch = float(np.median([q[1] for q in self.samples]))
            return
        m = self._plausible(corners)
        if m is None: return
        self.samples.append(m); self.samples = self.samples[-60:]
        if len(self.samples) >= 5:
            h, p, ro = np.median(np.array(self.samples), axis=0)
            if self.cfg.camera_mount_height <= 0: self.model.height = float(h)
            if self.cfg.camera_pitch_deg <= -90: self.model.pitch = float(p)
            self.model.roll = float(ro)

    def process(self, rgb):
        cv2 = self.cv2; h, w = rgb.shape[:2]; self._ensure_model(w, h)
        gray = cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2GRAY)
        corners, ids, _ = self._detect(gray)
        found = []
        if ids is not None:
            for c, i in zip(corners, ids.ravel()):
                if int(i) not in self.ids: continue
                c = c.reshape(4, 2); self._learn_mount(c)
                item = dict(id=int(i), pixel=diagonal_centre(c).round(1).tolist(),
                            side_px=float(np.mean(np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1))))
                if self.model.ready and self.rotation is not None:
                    c = self._rotate(c, self.rotation)
                    g = self.model.floor_point(np.vstack((diagonal_centre(c), c)))
                    if np.all(np.isfinite(g)):
                        side = float(np.mean(np.linalg.norm(g[1:] - np.roll(g[1:], 1, axis=0), axis=1)))
                        item.update(base=g[0].round(4).tolist(), side_m=round(side, 4))
                found.append(item)
        m = self.model
        return dict(markers=found, mount_ready=m.ready and self.rotation is not None, intrinsics=self.intrinsics_source,
                    rotation=self.rotation, rotation_votes={k: len(v) for k, v in self.votes.items()},
                    mount=None if not m.ready else dict(height=round(m.height, 4), pitch_deg=round(math.degrees(m.pitch), 2),
                                                        roll_deg=round(math.degrees(m.roll), 2), samples=len(self.samples)))
