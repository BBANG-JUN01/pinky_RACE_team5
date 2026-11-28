"""Screen → 전면 LCD 이미지 (가로 320×240, PIL).

제조사 pinky_emotion의 LCD.img_show()는 가로 이미지를 받아 회전·축소한 뒤 240×320 패널에
쓴다. 여기서는 그 입력 형식(가로 320×240 RGB)을 만든다.
글자는 영문·숫자만 사용한다 (로봇 이미지에 한글 폰트가 없을 수 있음).
"""
from functools import lru_cache
import os

from PIL import Image, ImageDraw, ImageFont

from pinky_gp_display.display_policy import (LAYOUT_ALERT, LAYOUT_LAP, LAYOUT_PHASE,
                                             LAYOUT_RESULT)

W, H = 320, 240

BG = (10, 14, 20)
FG = (245, 245, 245)
MUTED = (150, 158, 166)
PANEL = (32, 38, 46)
ACCENT = {
    'WHITE': (230, 230, 230), 'BLUE': (30, 100, 255), 'GREEN': (0, 200, 70),
    'YELLOW': (255, 190, 0), 'RED': (220, 20, 20), 'MAGENTA': (200, 0, 160),
}
DARK_TEXT_ON = {'WHITE', 'YELLOW', 'GREEN'}

FONT_CANDIDATES = (
    '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
    '/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf',
    '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf',
)
MONO_CANDIDATES = (
    '/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf',
    '/usr/share/fonts/truetype/liberation/LiberationMono-Bold.ttf',
)


class Fonts:
    def __init__(self, font_path='', mono_path=''):
        self.sans = self._pick(font_path, FONT_CANDIDATES)
        self.mono = self._pick(mono_path, MONO_CANDIDATES) or self.sans

    @staticmethod
    def _pick(explicit, candidates):
        for path in ((explicit,) if explicit else ()) + candidates:
            if path and os.path.exists(path):
                return path
        return None

    @lru_cache(maxsize=64)
    def get(self, size, mono=False):
        path = self.mono if mono else self.sans
        if path:
            return ImageFont.truetype(path, size)
        try:
            return ImageFont.load_default(size=size)     # Pillow ≥ 10.1
        except TypeError:
            return ImageFont.load_default()


def _fit(draw, text, fonts, size, max_w, mono=False, min_size=12):
    """max_w 안에 들어가도록 글자 크기를 줄인다."""
    while size > min_size:
        font = fonts.get(size, mono)
        if draw.textlength(text, font=font) <= max_w:
            return font
        size -= 2
    return fonts.get(min_size, mono)


def _center(draw, text, y, fonts, size, color, mono=False, max_w=W - 16):
    font = _fit(draw, text, fonts, size, max_w, mono)
    w = draw.textlength(text, font=font)
    draw.text(((W - w) / 2, y), text, font=font, fill=color)


def _text_color(accent):
    return BG if accent in DARK_TEXT_ON else FG


def _header(draw, s, fonts, bg=PANEL, fg=FG):
    draw.rectangle((0, 0, W, 40), fill=bg)
    draw.text((10, 7), s.header, font=_fit(draw, s.header, fonts, 24, W - 20), fill=fg)


def _lap(draw, s, fonts):
    _header(draw, s, fonts)
    y = 44
    if s.title:                                  # SC / YELLOW / CHECKER 배너
        color = ACCENT.get(s.accent, FG) if s.title != 'CHECKER' else FG
        draw.rectangle((0, y, W, y + 34), fill=color)
        _center(draw, s.title, y + 3, fonts, 26, BG)
        y += 34
    draw.text((12, y + 4), 'CURRENT', font=fonts.get(16), fill=MUTED)
    _center(draw, s.current, y + 20, fonts, 64 if not s.title else 56, FG, mono=True)
    by = 172
    draw.text((12, by), 'LAST', font=fonts.get(15), fill=MUTED)
    draw.text((12, by + 17), s.last, font=fonts.get(22, True), fill=FG)
    draw.text((170, by), 'BEST', font=fonts.get(15), fill=MUTED)
    draw.text((170, by + 17), s.best, font=fonts.get(22, True), fill=FG)
    if s.status:
        if s.status == 'DRS ON':
            bg, fg = ACCENT['GREEN'], BG
        elif s.status == 'NO OVERTAKING':
            bg, fg = ACCENT['YELLOW'], BG
        else:                                    # DRS READY / DRS LIMITED: 초록 쓰지 않음
            bg, fg = PANEL, FG
        draw.rectangle((0, H - 22, W, H), fill=bg)
        _center(draw, s.status, H - 21, fonts, 17, fg)


def _alert(draw, s, fonts):
    accent = ACCENT.get(s.accent, ACCENT['RED'])
    draw.rectangle((0, 0, W, H), fill=accent)
    tc = _text_color(s.accent)
    _center(draw, s.title, 22, fonts, 64, tc)
    _center(draw, s.detail, 104, fonts, 34, tc)
    if s.secondary:
        _center(draw, '+ ' + ' / '.join(s.secondary), 150, fonts, 18, tc)
    # 보조 영역: 랩 정보는 작게
    draw.rectangle((0, H - 40, W, H), fill=BG)
    line = f'{s.header}   {s.current}'
    draw.text((10, H - 32), line, font=_fit(draw, line, fonts, 20, W - 20), fill=FG)


def _phase(draw, s, fonts):
    accent = ACCENT.get(s.accent, FG)
    draw.rectangle((0, 0, W, 12), fill=accent)
    draw.text((12, 22), s.header.split('  ')[0], font=fonts.get(22), fill=MUTED)
    _center(draw, s.title, 64, fonts, 58, FG)
    _center(draw, s.detail, 142, fonts, 32, accent if s.accent != 'WHITE' else FG,
            mono=s.detail[:1].isdigit() or s.detail.startswith('--'))
    draw.rectangle((0, H - 12, W, H), fill=accent)


def _result(draw, s, fonts):
    _header(draw, s, fonts)
    _center(draw, s.title, 50, fonts, 44, FG)
    _center(draw, s.detail, 98, fonts, 60, ACCENT['WHITE'])
    by = 176
    draw.text((12, by), 'LAST', font=fonts.get(15), fill=MUTED)
    draw.text((12, by + 17), s.last, font=fonts.get(22, True), fill=FG)
    draw.text((170, by), 'BEST', font=fonts.get(15), fill=MUTED)
    draw.text((170, by + 17), s.best, font=fonts.get(22, True), fill=FG)


_LAYOUTS = {LAYOUT_LAP: _lap, LAYOUT_ALERT: _alert, LAYOUT_PHASE: _phase,
            LAYOUT_RESULT: _result}


def render(screen, fonts=None, rotate=0):
    """Screen 하나를 320×240 RGB 이미지로 그린다. rotate는 장착 방향 보정(0/90/180/270)."""
    fonts = fonts or Fonts()
    img = Image.new('RGB', (W, H), BG)
    draw = ImageDraw.Draw(img)
    _LAYOUTS.get(screen.layout, _alert)(draw, screen, fonts)
    if rotate:
        img = img.rotate(-rotate, expand=True)
    return img
