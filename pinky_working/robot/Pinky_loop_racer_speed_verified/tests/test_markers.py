"""Synthetic camera renders of floor ArUco markers -> detection and floor position."""
import math, unittest
import numpy as np
try:
    import cv2; HAVE = hasattr(cv2, 'aruco')
except ImportError:
    HAVE = False
from pinky_loop_racer.config import Config

def render(cfg, markers, h=.09, pitch=math.radians(22), roll=0., w=640, H=480, hfov=62.):
    """Draw markers lying on the floor as seen by a pinhole camera at (camera_x, 0, h)."""
    from pinky_loop_racer.markers import _rot_y, _rot_x
    f = (w / 2) / math.tan(math.radians(hfov) / 2); K = np.array([[f, 0, w / 2], [0, f, H / 2], [0, 0, 1.]])
    img = np.full((H, w, 3), 200, np.uint8)
    dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    R = _rot_y(pitch) @ _rot_x(roll)                      # camera body -> level
    for mid, (x, y, yaw) in markers.items():
        tile = cv2.aruco.generateImageMarker(dic, mid, 240) if hasattr(cv2.aruco, 'generateImageMarker') else cv2.aruco.drawMarker(dic, mid, 240)
        tile = cv2.copyMakeBorder(tile, 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=255)   # white quiet zone
        s = cfg.marker_size / 2 * 320 / 240                 # include the white border
        local = np.array([[-s, s], [s, s], [s, -s], [-s, -s]])      # marker TL,TR,BR,BL (x fwd, y left)
        c, sn = math.cos(yaw), math.sin(yaw)
        floor = local @ np.array([[c, sn], [-sn, c]]) + [x, y]
        pts = []
        for fx, fy in floor:
            v = np.array([fx - cfg.camera_x, fy, -h])        # level frame
            b = R.T @ v                                      # camera body
            o = np.array([-b[1], -b[2], b[0]])               # optical
            p = K @ o; pts.append(p[:2] / p[2])
        src = np.array([[0, 0], [319, 0], [319, 319], [0, 319]], np.float32)
        M = cv2.getPerspectiveTransform(src, np.array(pts, np.float32))
        warped = cv2.warpPerspective(cv2.cvtColor(tile, cv2.COLOR_GRAY2RGB), M, (w, H), flags=cv2.INTER_AREA, borderValue=(0, 0, 0))
        mask = cv2.warpPerspective(np.full((320, 320), 255, np.uint8), M, (w, H)) > 0
        img[mask] = warped[mask]
    return img

@unittest.skipUnless(HAVE, 'OpenCV aruco not installed')
class MarkerTest(unittest.TestCase):
    def test_mount_and_floor_position(self):
        from pinky_loop_racer.markers import MarkerEstimator
        cfg = Config(camera_calibration='')
        est = MarkerEstimator(cfg); rng = np.random.default_rng(0); truth_h, truth_p = .09, math.radians(22)
        for k in range(12):   # robot standing still at the start: learn the mount
            out = est.process(render(cfg, {0: (.35 + .01 * k, .14, .3), 1: (.36, -.15, -.2)}, truth_h, truth_p))
        self.assertTrue(out['mount_ready'], out)
        self.assertAlmostEqual(out['mount']['height'], truth_h, delta=.012)
        self.assertAlmostEqual(out['mount']['pitch_deg'], math.degrees(truth_p), delta=3.)
        errors = []
        for x, y in [(.30, .12), (.45, -.15), (.55, .14), (.60, -.08), (.35, 0.)]:
            out = est.process(render(cfg, {0: (x, y, rng.uniform(-1, 1))}, truth_h, truth_p))
            m = [d for d in out['markers'] if d['id'] == 0]
            self.assertTrue(m and 'base' in m[0], (x, y, out))
            errors.append(math.dist(m[0]['base'], (x, y)))
        self.assertLess(max(errors), .03, errors)

    def test_other_ids_ignored(self):
        from pinky_loop_racer.markers import MarkerEstimator
        cfg = Config(camera_calibration=''); est = MarkerEstimator(cfg)
        out = est.process(render(cfg, {7: (.4, 0., 0.)}))
        self.assertEqual(out['markers'], [])

if __name__ == '__main__': unittest.main()


@unittest.skipUnless(HAVE, 'OpenCV aruco not installed')
class UpsideDownTest(unittest.TestCase):
    def check(self, cfg, h, pitch, tol=.03):
        from pinky_loop_racer.markers import MarkerEstimator
        est = MarkerEstimator(cfg)
        for k in range(10):
            img = render(cfg, {0: (.40 + .01 * k, .12, .2), 1: (.42, -.13, -.3)}, h, pitch)
            out = est.process(img[::-1, ::-1].copy())          # camera mounted upside down
        self.assertEqual(out['rotation'], 180, out)
        errs = []
        for x, y in [(.35, .10), (.50, -.12), (.45, .0)]:
            img = render(cfg, {1: (x, y, .4)}, h, pitch)[::-1, ::-1].copy()
            m = [d for d in est.process(img)['markers'] if d['id'] == 1]
            self.assertTrue(m and 'base' in m[0], m); errs.append(math.dist(m[0]['base'], (x, y)))
        self.assertLess(max(errs), tol, errs)

    def test_auto_rotation_auto_mount(self):
        self.check(Config(camera_calibration=''), .09, math.radians(18))

    def test_auto_rotation_measured_height_low_camera(self):
        # 7 cm high, nearly level camera: grazing view, height measured with a ruler
        # grazing view: 1 deg of pitch error is ~5 cm at 0.5 m, enough for a gate
        self.check(Config(camera_calibration='', camera_mount_height=.07), .07, math.radians(6), tol=.05)
