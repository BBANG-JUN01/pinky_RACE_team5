"""Camera frame sources tried in order. Each returns RGB uint8 frames or None.

Raspberry Pi CSI cameras usually do NOT deliver frames through a plain
cv2.VideoCapture('/dev/video0'); they need libcamera (picamera2 or a GStreamer
libcamerasrc pipeline). USB webcams work through V4L2 (MJPG or YUYV).
"""
import glob, time


class Source:
    name = 'NONE'
    def read(self): return None
    def close(self): pass


class Picamera2Source(Source):
    def __init__(self, width, height, fps=10):
        from picamera2 import Picamera2  # raises ImportError if absent
        self.cam = Picamera2()
        try:
            config = self.cam.create_video_configuration(main={'size': (width, height), 'format': 'RGB888'},
                                                         controls={'FrameRate': float(fps)})
            self.cam.configure(config); self.cam.start(); time.sleep(.5)
            self.name = 'picamera2'
            if self.read() is None: raise RuntimeError('picamera2 gave no frame')
        except Exception:
            # Release the camera, or every 5 s retry leaks one more Picamera2 holding it.
            self.close(); raise
    def read(self):
        a = self.cam.capture_array('main')
        if a is None: return None
        # picamera2 'RGB888' is laid out B,G,R in memory.
        return a[:, :, 2::-1].copy() if a.ndim == 3 else None
    def close(self):
        try: self.cam.stop(); self.cam.close()
        except Exception: pass


class CvSource(Source):
    def __init__(self, cap, name):
        self.cap = cap; self.name = name
        for _ in range(5):
            if self.read() is not None: return
            time.sleep(.1)
        cap.release(); raise RuntimeError(name + ' gave no frame')
    def read(self):
        ok, bgr = self.cap.read()
        if not ok or bgr is None or bgr.ndim != 3: return None
        return bgr[:, :, ::-1].copy()
    def close(self): self.cap.release()


def _v4l2(device, width, height, fourcc):
    import cv2
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened(): cap.release(); raise RuntimeError(device + ' not openable')
    if fourcc: cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, 15); cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return CvSource(cap, f'v4l2:{device}:{fourcc or "default"}')


def _gstreamer(width, height):
    import cv2
    pipe = (f'libcamerasrc ! video/x-raw,width={width},height={height},framerate=15/1 ! '
            'videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1')
    cap = cv2.VideoCapture(pipe, cv2.CAP_GSTREAMER)
    if not cap.isOpened(): cap.release(); raise RuntimeError('gstreamer libcamerasrc not openable')
    return CvSource(cap, 'gstreamer:libcamerasrc')


def candidates(device='auto', width=640, height=480, fps=10):
    """(label, factory) in the order they are tried."""
    out = []
    if device in ('auto', 'picamera2'):
        out.append(('picamera2', lambda: Picamera2Source(width, height, fps)))
    if device in ('auto', 'gstreamer'):
        out.append(('gstreamer', lambda: _gstreamer(width, height)))
    devices = sorted(glob.glob('/dev/video*')) if device == 'auto' else (
        [device] if device.startswith('/dev/') else [])
    for d in devices:
        for fourcc in ('MJPG', 'YUYV', ''):
            out.append((f'{d}:{fourcc or "default"}', lambda d=d, f=fourcc: _v4l2(d, width, height, f)))
    return out


def open_first(device='auto', width=640, height=480, log=None, fps=10):
    """Try every candidate; return (source or None, list of (label, error))."""
    errors = []
    if device == 'none': return None, [('none', 'camera disabled')]
    for label, make in candidates(device, width, height, fps):
        try:
            src = make()
            if log: log(f'camera opened: {src.name}')
            return src, errors
        except Exception as exc:
            errors.append((label, f'{type(exc).__name__}: {exc}'))
    return None, errors
