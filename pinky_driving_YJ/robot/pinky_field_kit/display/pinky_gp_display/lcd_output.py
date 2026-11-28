"""전면 LCD 비동기 출력.

LCD 쓰기(SPI 약 150KB)는 수십 ms가 걸리므로 별도 스레드에서 처리한다 (기획서 20장:
표시 장치 오류가 주행 제어를 막지 않도록 비동기). 큐는 '가장 최신 화면 1장'만 유지하고,
직전에 쓴 화면과 같으면 다시 보내지 않는다. 그린 이미지는 LRU로 캐시한다.

백엔드
- pinky : 제조사 pinky_emotion.pinky_lcd.LCD (실물). emotion_server와 동시에 쓰면 안 된다.
- file  : PNG 파일로 저장 (PC·시뮬레이션 확인용)
- none  : 출력 없음
- 그 외 : show(img)/clear()/close()를 가진 객체를 직접 넘길 수 있다 (예: ROS Image 발행)
"""
from collections import OrderedDict
import os
import threading
import time

from pinky_gp_display.lcd_render import Fonts, render


class PinkyLcdBackend:
    name = 'pinky'

    def __init__(self):
        from pinky_emotion.pinky_lcd import LCD   # RPi.GPIO·spidev 필요 (로봇에서만)
        self.lcd = LCD()

    def show(self, img):
        self.lcd.img_show(img)

    def clear(self):
        self.lcd.clear()

    def close(self):
        self.lcd.close()


class FileLcdBackend:
    name = 'file'

    def __init__(self, path):
        self.path = path
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)

    def show(self, img):
        tmp = self.path + '.tmp.png'
        img.save(tmp)
        os.replace(tmp, self.path)          # 보는 쪽이 반쯤 쓴 파일을 읽지 않도록

    def clear(self):
        pass

    def close(self):
        pass


class NullLcdBackend:
    name = 'none'

    def show(self, img):
        pass

    def clear(self):
        pass

    def close(self):
        pass


def make_backend(kind, file_path='/tmp/pinky_gp_lcd.png'):
    if kind == 'pinky':
        return PinkyLcdBackend()
    if kind == 'file':
        return FileLcdBackend(file_path)
    if kind == 'none':
        return NullLcdBackend()
    raise ValueError(f'unknown lcd backend: {kind}')


class LcdWorker:
    """최신 Screen 1장을 받아 별도 스레드에서 렌더링·출력한다."""

    def __init__(self, backend_factory, fonts=None, rotate=0, retry_s=2.0,
                 cache_size=32, log=None):
        self._factory = backend_factory
        self._fonts = fonts or Fonts()
        self._rotate = rotate
        self._retry_s = retry_s
        self._cache = OrderedDict()
        self._cache_size = cache_size
        self._log = log or (lambda level, msg: None)
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._pending = None
        self._running = True
        self._backend = None
        self._next_open = 0.0
        self._written = None
        # 관제 보고용 상태
        self.ok = False
        self.error = 'not started'
        self.writes = 0
        self.last_write_ms = None
        self._thread = threading.Thread(target=self._run, name='lcd_output', daemon=True)
        self._thread.start()

    def submit(self, screen):
        with self._lock:
            self._pending = screen
        self._wake.set()

    def _image(self, screen):
        img = self._cache.get(screen)
        if img is not None:
            self._cache.move_to_end(screen)
            return img
        img = render(screen, self._fonts, self._rotate)
        self._cache[screen] = img
        if len(self._cache) > self._cache_size:
            self._cache.popitem(last=False)
        return img

    def _open(self):
        if self._backend is not None:
            return True
        if time.monotonic() < self._next_open:
            return False
        try:
            self._backend = self._factory()
            self.ok, self.error = True, ''
            self._written = None
            self._log('info', f'LCD backend ready: {getattr(self._backend, "name", "?")}')
            return True
        except Exception as exc:                # 장치 없음·권한·드라이버 오류
            self._fail(f'LCD open failed: {exc}')
            return False

    def _fail(self, msg):
        if self.error != msg:
            self._log('error', msg)
        self.ok, self.error = False, msg
        self._next_open = time.monotonic() + self._retry_s
        if self._backend is not None:
            try:
                self._backend.close()
            except Exception:
                pass
        self._backend = None

    def _run(self):
        while self._running:
            self._wake.wait(timeout=self._retry_s)
            self._wake.clear()
            with self._lock:
                screen = self._pending
            if screen is None or not self._running:
                continue
            if not self._open():
                continue
            if screen == self._written:          # 같은 화면 재전송 생략
                continue
            try:
                t0 = time.monotonic()
                self._backend.show(self._image(screen))
                self.last_write_ms = (time.monotonic() - t0) * 1000.0
                self._written = screen
                self.writes += 1
            except Exception as exc:
                self._fail(f'LCD write failed: {exc}')

    def close(self, clear=True):
        self._running = False
        self._wake.set()
        self._thread.join(timeout=2.0)
        if self._backend is not None:
            try:
                if clear:
                    self._backend.clear()
                self._backend.close()
            except Exception:
                pass
            self._backend = None
