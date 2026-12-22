"""
모든 Qt 창이 같이 쓰는 윈도우 11 Fluent(WinUI 3) 모양과 크기 조절

  - 색·글자·모서리는 WinUI 3 값. 윈도우의 밝게/어둡게와 강조색을 따라가고, 창을 켜 둔 채 바꿔도 바로 바뀐다
  - 윈도우 11에서는 창 배경이 Mica. 안 되는 환경이면 단색으로 칠한다
  - 크기 조절: Window = 모니터보다 커지지 않음, SplitView = 카메라가 더 크게 보이는 쪽으로 옆/아래 배치,
    FlowLayout = 폭이 모자라면 다음 줄로

쓰는 법: app = fluent.create_app() → fluent.Window를 상속해 창을 만든다.
"""

import ctypes
import os
import sys

from PySide6.QtCore import QEvent, QObject, QPoint, QPointF, QRect, QRectF, QSize, Qt, QTimer, QVariantAnimation, Signal
from PySide6.QtGui import QColor, QFont, QFontDatabase, QGuiApplication, QIcon, QPainter, QPainterPath, QPen, QPixmap
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import (
    QAbstractButton, QApplication, QComboBox, QFrame, QGridLayout, QHBoxLayout, QLabel, QLayout, QPushButton, QScrollArea,
    QSizePolicy, QSlider, QSpinBox, QStyle, QStyleFactory, QStyleOptionSlider, QVBoxLayout, QWidget,
)

GAP = 12

# 이름: (밝게, 어둡게). WinUI 3 기본 색. 숫자 4개는 r, g, b, 불투명도(%)
TOKENS = {
    "base": ((243, 243, 243, 100), (32, 32, 32, 100)),
    "text": ((0, 0, 0, 89.6), (255, 255, 255, 100)),
    "text2": ((0, 0, 0, 60.6), (255, 255, 255, 78.6)),
    "text_off": ((0, 0, 0, 36.1), (255, 255, 255, 36.3)),
    "fill": ((255, 255, 255, 70), (255, 255, 255, 6.1)),
    "fill_hover": ((249, 249, 249, 50), (255, 255, 255, 8.4)),
    "fill_press": ((249, 249, 249, 30), (255, 255, 255, 3.3)),
    "fill_off": ((249, 249, 249, 30), (255, 255, 255, 4.2)),
    "input_focus": ((255, 255, 255, 100), (30, 30, 30, 70)),
    "subtle_hover": ((0, 0, 0, 3.7), (255, 255, 255, 6.1)),
    "stroke": ((0, 0, 0, 5.8), (255, 255, 255, 7)),
    "stroke_low": ((0, 0, 0, 16.2), (255, 255, 255, 9.3)),
    "stroke_strong": ((0, 0, 0, 44.6), (255, 255, 255, 54.4)),
    "card": ((255, 255, 255, 70), (255, 255, 255, 5.1)),
    "card_stroke": ((0, 0, 0, 5.8), (0, 0, 0, 10)),
    "thumb": ((255, 255, 255, 100), (69, 69, 69, 100)),
    "popup": ((252, 252, 252, 100), (44, 44, 44, 100)),
    "popup_stroke": ((0, 0, 0, 12), (255, 255, 255, 12)),
    "accent_off": ((0, 0, 0, 21.7), (255, 255, 255, 15.8)),
    "on_accent": ((255, 255, 255, 100), (0, 0, 0, 100)),
    "on_accent_off": ((255, 255, 255, 100), (255, 255, 255, 53)),
    "info": ((0, 95, 183, 100), (96, 205, 255, 100)),
    "success": ((15, 123, 15, 100), (108, 203, 95, 100)),
    "caution": ((157, 93, 0, 100), (252, 225, 0, 100)),
    "critical": ((196, 43, 28, 100), (255, 153, 164, 100)),
    "info_bg": ((246, 246, 246, 80), (255, 255, 255, 5.1)),
    "success_bg": ((223, 246, 221, 100), (57, 61, 27, 100)),
    "caution_bg": ((255, 244, 206, 100), (67, 53, 25, 100)),
    "critical_bg": ((253, 231, 233, 100), (68, 39, 38, 100)),
}
VIEW_BG = QColor("#1c1c1c")  # 카메라·3D 화면 바탕은 밝기와 상관없이 어둡게

# Segoe Fluent Icons 글자
ICONS = {
    "search": "", "target": "", "play": "", "stop": "", "home": "", "unlock": "",
    "save": "", "delete": "", "add": "", "refresh": "", "camera": "", "layers": "",
    "pin": "", "link": "", "cancel": "", "robot": "", "flip": "",
    "info": "", "success": "", "caution": "", "critical": "",
}

# 윈도우 아이콘 글꼴이 없는 Linux에서 대신 그리는 같은 뜻의 그림 (16x16 SVG 경로)
SHAPES = {
    "search": "M10 10l4 4M11.5 7a4.5 4.5 0 1 1-9 0a4.5 4.5 0 0 1 9 0z",
    "target": "M13 8a5 5 0 1 1-10 0a5 5 0 0 1 10 0zM8 1v4M8 11v4M1 8h4M11 8h4",
    "play": "M4 2.5l9 5.5l-9 5.5z", "stop": "M3.5 3.5h9v9h-9z",
    "home": "M2 8l6-5.5L14 8M4 6.5v7h8v-7", "unlock": "M3.5 7.5h9v6h-9zM5.5 7.5V5a2.5 2.5 0 0 1 4.8-1",
    "save": "M2.5 2.5h9l2 2v9h-11zM5 2.5v4h5v-4M5 13.5v-4h6v4",
    "delete": "M2.5 4.5h11M6 4.5v-2h4v2M4 4.5l.7 9h6.6l.7-9M6.7 7v4M9.3 7v4",
    "add": "M8 2.5v11M2.5 8h11", "refresh": "M13 8a5 5 0 1 1-1.5-3.6M13 2v3.2H9.8",
    "camera": "M2 5h3l1-1.8h4L11 5h3v8H2zM10.3 8.8a2.3 2.3 0 1 1-4.6 0a2.3 2.3 0 0 1 4.6 0z",
    "layers": "M8 2l6 3.2l-6 3.2l-6-3.2zM2 8l6 3.2L14 8M2 10.8L8 14l6-3.2",
    "pin": "M5.5 2.5h5M6.5 2.5v4l-2 2.5h7l-2-2.5v-4M8 9v5",
    "link": "M7 9a2.5 2.5 0 0 0 3.5 0l2.3-2.3a2.5 2.5 0 0 0-3.5-3.5L8.2 4.3M9 7a2.5 2.5 0 0 0-3.5 0L3.2 9.3a2.5 2.5 0 0 0 3.5 3.5l1.1-1.1",
    "cancel": "M3.5 3.5l9 9M12.5 3.5l-9 9", "robot": "M3 6h10v7H3zM8 6V3M7 2.5h2M6 9v1M10 9v1",
    "flip": "M2.5 5.5h10M10 3l2.5 2.5L10 8M13.5 10.5h-10M6 8l-2.5 2.5L6 13",
    "info": "M14 8a6 6 0 1 1-12 0a6 6 0 0 1 12 0zM8 7.3v3.7M8 4.8v.4",
    "success": "M14 8a6 6 0 1 1-12 0a6 6 0 0 1 12 0zM5.3 8.2l2 2l3.5-4",
    "caution": "M8 2l6.5 11.5h-13zM8 6.3v3.4M8 11.4v.4",
    "critical": "M14 8a6 6 0 1 1-12 0a6 6 0 0 1 12 0zM8 4.8v3.9M8 10.8v.4",
}


class _Theme(QObject):
    """지금의 밝기와 강조색. 바뀌면 changed를 보낸다."""
    changed = Signal()

    def __init__(self):
        super().__init__()
        self.dark, self.accent_color = False, QColor("#005fb8")
        self.ready = False

    def setup(self, app):
        if self.ready:
            return
        self.ready = True
        names = {n.lower(): n for n in QStyleFactory.keys()}
        app.setStyle(names.get("windows11", "Fusion"))
        f = QFont()
        f.setFamilies(["Segoe UI Variable Text", "Segoe UI", "Malgun Gothic",
                       "Noto Sans CJK KR", "Noto Sans KR", "NanumGothic"])  # 뒤의 셋은 Linux
        f.setPixelSize(14)
        app.setFont(f)
        app.styleHints().colorSchemeChanged.connect(lambda *_: QTimer.singleShot(0, self.reload))
        app.installEventFilter(self)  # 강조색이 바뀌는 것은 팔레트로 온다
        self.reload()
        app.setWindowIcon(icon("robot", "accent"))

    def eventFilter(self, obj, e):
        if e.type() == QEvent.ApplicationPaletteChange:
            QTimer.singleShot(0, self.reload)
        return False

    def reload(self):
        app = QApplication.instance()
        if app is None:
            return
        dark = app.styleHints().colorScheme() == Qt.ColorScheme.Dark
        accent = QColor(app.palette().accent().color())
        if (dark, accent) == (self.dark, self.accent_color) and app.styleSheet():
            return
        self.dark, self.accent_color = dark, accent
        app.setStyleSheet(_css())
        self.changed.emit()


theme = _Theme()


def color(name: str) -> QColor:
    if name == "accent":
        return QColor(theme.accent_color)
    r, g, b, a = TOKENS[name][theme.dark]
    return QColor(r, g, b, round(a * 2.55))


def css(name: str) -> str:
    c = color(name)
    return f"rgba({c.red()},{c.green()},{c.blue()},{c.alpha()})"


def mix(c: QColor, alpha: float) -> str:
    return f"rgba({c.red()},{c.green()},{c.blue()},{round(alpha * 255)})"


def _css() -> str:
    c, ac = css, color("accent")
    return f"""
QWidget {{ color: {c('text')}; }}
QLabel {{ background: transparent; }}
QLabel[type="caption"] {{ font-size: 12px; color: {c('text2')}; }}
QLabel[type="strong"] {{ font-weight: 600; }}
QLabel[type="subtitle"] {{ font-size: 20px; font-weight: 600; }}
QLabel[type="title"] {{ font-size: 28px; font-weight: 600; }}
QLabel[type="accent"] {{ color: {c('accent')}; font-weight: 600; }}
QLabel[type="pill"] {{ padding: 3px 10px; border-radius: 12px; background: {c('fill')}; border: 1px solid {c('stroke')}; }}
QLabel[type="pill"][on="true"] {{ background: {c('success_bg')}; color: {c('success')}; font-weight: 600; }}
QToolTip {{ color: {c('text')}; background: {c('popup')}; border: 1px solid {c('popup_stroke')}; padding: 5px 8px; }}

QFrame[card="true"] {{ background: {c('card')}; border: 1px solid {c('card_stroke')}; border-radius: 8px; }}
QFrame[card="true"][active="true"] {{ border: 1px solid {c('accent')}; }}
QFrame[bar] {{ border: 1px solid {c('card_stroke')}; border-radius: 4px; }}
QFrame[bar="info"] {{ background: {c('info_bg')}; }}
QFrame[bar="success"] {{ background: {c('success_bg')}; }}
QFrame[bar="caution"] {{ background: {c('caution_bg')}; }}
QFrame[bar="critical"] {{ background: {c('critical_bg')}; }}

QPushButton, QToolButton {{ background: {c('fill')}; border: 1px solid {c('stroke')}; border-bottom-color: {c('stroke_low')};
    border-radius: 4px; padding: 5px 11px; min-height: 20px; }}
QPushButton:hover, QToolButton:hover {{ background: {c('fill_hover')}; }}
QPushButton:pressed, QToolButton:pressed {{ background: {c('fill_press')}; color: {c('text2')}; border-color: {c('stroke')}; }}
QPushButton:disabled, QToolButton:disabled {{ background: {c('fill_off')}; color: {c('text_off')}; border-color: {c('stroke')}; }}
QPushButton:checked, QPushButton[kind="accent"] {{ background: {mix(ac, 1)}; color: {c('on_accent')};
    border: 1px solid {mix(ac, 1)}; }}
QPushButton:checked:hover, QPushButton[kind="accent"]:hover {{ background: {mix(ac, .9)}; border-color: {mix(ac, .9)}; }}
QPushButton:checked:pressed, QPushButton[kind="accent"]:pressed {{ background: {mix(ac, .8)}; border-color: {mix(ac, .8)}; }}
QPushButton:checked:disabled, QPushButton[kind="accent"]:disabled {{ background: {c('accent_off')};
    color: {c('on_accent_off')}; border-color: transparent; }}
QPushButton[scale="small"] {{ padding: 2px 7px; font-size: 12px; }}
QPushButton[scale="large"] {{ padding: 8px 16px; }}
QPushButton[kind="danger"] {{ background: #c42b1c; color: white; border: 1px solid #a82015; font-weight: 600; font-size: 16px;
    min-height: 28px; }}
QPushButton[kind="danger"]:hover {{ background: #b3271a; }}
QPushButton[kind="danger"]:pressed {{ background: #951f14; }}
QPushButton[kind="tab"] {{ background: transparent; border: none; border-bottom: 3px solid transparent;
    border-radius: 0px; padding: 5px 12px; color: {c('text2')}; }}
QPushButton[kind="tab"]:hover {{ background: {c('subtle_hover')}; }}
QPushButton[kind="tab"]:checked {{ background: transparent; color: {c('text')}; font-weight: 600;
    border-bottom: 3px solid {mix(ac, 1)}; }}

QLineEdit {{ background: {c('fill')}; border: 1px solid {c('stroke')};
    border-bottom: 1px solid {c('stroke_strong')}; border-radius: 4px; padding: 5px 10px; min-height: 20px;
    selection-background-color: {mix(ac, 1)}; selection-color: {c('on_accent')}; placeholder-text-color: {c('text2')}; }}
QLineEdit:hover {{ background: {c('fill_hover')}; }}
QLineEdit:focus {{ background: {c('input_focus')}; border-bottom: 2px solid {mix(ac, 1)}; padding-bottom: 4px; }}
QLineEdit:disabled {{ background: {c('fill_off')}; color: {c('text_off')}; border-bottom-color: {c('stroke')}; }}
QSpinBox, QComboBox {{ background: {c('fill')}; border: 1px solid {c('stroke')}; border-bottom-color: {c('stroke_low')};
    border-radius: 4px; padding: 5px 10px; min-height: 20px; }}
QSpinBox:hover, QComboBox:hover {{ background: {c('fill_hover')}; }}
QSpinBox:disabled, QComboBox:disabled {{ background: {c('fill_off')}; color: {c('text_off')}; border-color: {c('stroke')}; }}
QSpinBox {{ padding-right: 58px; border-bottom-color: {c('stroke_strong')}; }}
QSpinBox:focus {{ background: {c('input_focus')}; border-bottom: 2px solid {mix(ac, 1)}; padding-bottom: 4px; }}
QSpinBox QLineEdit {{ background: transparent; border: none; padding: 0; min-height: 0; }}
QSpinBox::up-button, QSpinBox::down-button {{ subcontrol-origin: border; subcontrol-position: center right;
    width: 26px; height: 24px; border: none; border-radius: 3px; background: transparent; margin-right: 3px; }}
QSpinBox::up-button {{ right: 26px; }}
QSpinBox::up-button:hover, QSpinBox::down-button:hover {{ background: {c('subtle_hover')}; }}
QSpinBox::up-arrow, QSpinBox::down-arrow, QComboBox::down-arrow {{ image: none; }}
QComboBox::drop-down {{ border: none; width: 28px; }}
QComboBox QAbstractItemView {{ background: {c('popup')}; border: 1px solid {c('popup_stroke')}; padding: 4px; outline: none; }}
QComboBox QAbstractItemView::item {{ min-height: 32px; padding: 0 8px; border-radius: 4px; color: {c('text')}; }}
QComboBox QAbstractItemView::item:hover, QComboBox QAbstractItemView::item:selected {{ background: {c('subtle_hover')};
    color: {c('text')}; }}
QToolButton::menu-indicator {{ image: none; }}

QListWidget, QPlainTextEdit {{ background: {c('fill')}; border: 1px solid {c('stroke')}; border-radius: 4px; padding: 3px;
    outline: none; }}
QPlainTextEdit {{ font-size: 12px; }}
QListWidget::item {{ min-height: 30px; padding: 0 8px; border-radius: 4px; margin: 1px; color: {c('text')}; }}
QListWidget::item:hover {{ background: {c('subtle_hover')}; }}
QListWidget::item:selected {{ background: {mix(ac, .16)}; color: {c('text')}; }}

QScrollArea, QWidget#scroll_body {{ background: transparent; border: none; }}
QScrollBar:vertical {{ background: transparent; width: 10px; margin: 0; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 0; }}
QScrollBar::handle {{ background: {c('stroke_strong')}; border-radius: 2px; margin: 3px; }}
QScrollBar::handle:hover {{ border-radius: 3px; margin: 2px; }}
QScrollBar::handle:vertical {{ min-height: 32px; }}
QScrollBar::handle:horizontal {{ min-width: 32px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ width: 0; height: 0; }}
QScrollBar::add-page, QScrollBar::sub-page {{ background: transparent; }}
"""


def _check_linux_display():
    """Ubuntu에 기본으로 없는 부품이 빠지면 Qt가 이유를 알기 어려운 말만 남기고 죽는다. 먼저 알려 준다."""
    if sys.platform != "linux" or os.environ.get("QT_QPA_PLATFORM", "xcb") != "xcb" or os.environ.get("WAYLAND_DISPLAY"):
        return
    if not os.environ.get("DISPLAY"):
        raise SystemExit("화면이 없어 창을 열 수 없습니다. 데스크톱 화면의 터미널에서 실행하세요.")
    try:
        ctypes.CDLL("libxcb-cursor.so.0")
    except OSError:
        raise SystemExit("창을 여는 데 필요한 부품이 없습니다. 한 번만 설치하세요:\n  sudo apt install libxcb-cursor0") from None


def create_app() -> QApplication:
    if QApplication.instance() is None:
        _check_linux_display()
    if sys.platform == "win32":  # 작업 표시줄에서 파이썬이 아니라 이 프로그램 아이콘으로 보이게
        try:
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID("so101.imitation.lab")
        except (AttributeError, OSError):
            pass
    app = QApplication.instance() or QApplication(sys.argv)
    theme.setup(app)
    return app


# --- 작은 도우미 ------------------------------------------------------------------
def restyle(w, **props):
    """속성을 바꾸고, 정말 바뀌었을 때만 모양을 다시 계산한다."""
    if any(w.property(k) != v for k, v in props.items()):
        for k, v in props.items():
            w.setProperty(k, v)
        w.style().unpolish(w)
        w.style().polish(w)
        w.update()


def label(text="", kind="body", wrap=False) -> QLabel:
    w = QLabel(text)
    w.setProperty("type", kind)
    w.setWordWrap(wrap)
    return w


def draw_font(px=14, bold=True) -> QFont:
    """카메라 화면 위에 쓰는 글자."""
    f = QFont(QApplication.font())
    f.setPixelSize(px)
    f.setBold(bold)
    return f


def icon_font(px) -> QFont | None:
    have = QFontDatabase.families()
    name = next((n for n in ("Segoe Fluent Icons", "Segoe MDL2 Assets") if n in have), None)
    if name is None:
        return None
    f = QFont(name)
    f.setPixelSize(px)
    return f


def icon(name: str, tone="text", off="text_off", px=16, gap=0) -> QIcon:
    """gap: 오른쪽에 둘 빈칸 (버튼 글자와 띄우기)"""
    out, font = QIcon(), icon_font(px)
    for mode, c in ((QIcon.Normal, tone), (QIcon.Disabled, off)):
        for scale in (1, 1.5, 2, 3):
            pix = QPixmap(round((px + gap) * scale), round(px * scale))
            pix.setDevicePixelRatio(scale)
            pix.fill(Qt.transparent)
            p = QPainter(pix)
            p.setRenderHint(QPainter.TextAntialiasing)
            tint = QColor(c if isinstance(c, QColor) else color(c))
            if font is None:
                p.setOpacity(tint.alphaF())
                QSvgRenderer(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 16 16"><path d="{SHAPES[name]}" fill="none" '
                             f'stroke="{tint.name()}" stroke-width="1.3" stroke-linecap="round" stroke-linejoin="round"/></svg>'
                             .encode()).render(p, QRectF(0, 0, px, px))
            else:
                p.setFont(font)
                p.setPen(tint)
                p.drawText(QRectF(0, 0, px, px), Qt.AlignCenter, ICONS[name])
            p.end()
            out.addPixmap(pix, mode)
    return out


# --- 부품 ------------------------------------------------------------------------
class Button(QPushButton):
    """kind: standard / accent(다음에 누를 것) / danger(정지) / tab"""

    def __init__(self, text="", glyph=None, kind="standard", size="", clicked=None, checkable=False, tip=""):
        super().__init__(text)
        self.glyph, self._keys = glyph, False
        self.setProperty("kind", kind)
        self.setProperty("scale", size)  # "size"는 Qt가 이미 쓰는 이름이다
        self.setCheckable(checkable)
        self.setToolTip(tip)
        if clicked:
            self.clicked.connect(lambda *_: clicked())
        self.toggled.connect(self.refresh_icon)
        theme.changed.connect(self.refresh_icon)
        self.refresh_icon()

    def set_kind(self, kind):
        if self.property("kind") != kind:
            restyle(self, kind=kind)
            self.refresh_icon()

    def refresh_icon(self, *_):
        if not self.glyph:
            return
        kind = self.property("kind")
        filled = kind == "accent" or (self.isChecked() and kind != "tab")
        tone = QColor("white") if kind == "danger" else "on_accent" if filled else "text"
        gap = 6 if self.text() else 0
        self.setIconSize(QSize(16 + gap, 16))
        self.setIcon(icon(self.glyph, tone, "on_accent_off" if filled else "text_off", gap=gap))

    def focusInEvent(self, e):
        self._keys = e.reason() in (Qt.TabFocusReason, Qt.BacktabFocusReason)
        super().focusInEvent(e)

    def paintEvent(self, e):
        super().paintEvent(e)
        if self.hasFocus() and self._keys:  # 키보드로 옮겨 왔을 때만 테두리를 보인다
            p = QPainter(self)
            p.setRenderHint(QPainter.Antialiasing)
            p.setPen(QPen(color("text"), 2))
            p.drawRoundedRect(QRectF(self.rect()).adjusted(1, 1, -1, -1), 4, 4)


class Slider(QSlider):
    """WinUI 모양 막대. 휠로는 바뀌지 않는다 (화면을 내리다 값이 바뀌지 않게)."""

    def __init__(self, lo=0, hi=100, value=0, changed=None):
        super().__init__(Qt.Horizontal)
        self.setRange(lo, hi)
        self.setValue(value)
        self.setMinimumSize(100, 32)
        self.setAttribute(Qt.WA_Hover)
        if changed:
            self.valueChanged.connect(lambda *_: changed())

    def wheelEvent(self, e):
        e.ignore()

    def paintEvent(self, _):
        opt = QStyleOptionSlider()
        self.initStyleOption(opt)
        x = QRectF(self.style().subControlRect(QStyle.CC_Slider, opt, QStyle.SC_SliderHandle, self)).center().x()
        x = min(max(x, 10.0), self.width() - 10.0)
        y, on = self.height() / 2, self.isEnabled()
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(Qt.NoPen)
        p.setBrush(color("stroke_strong" if on else "accent_off"))
        p.drawRoundedRect(QRectF(0, y - 2, self.width(), 4), 2, 2)
        p.setBrush(color("accent" if on else "accent_off"))
        p.drawRoundedRect(QRectF(0, y - 2, x, 4), 2, 2)
        p.setPen(QPen(color("stroke_low"), 1))
        p.setBrush(color("thumb"))
        p.drawEllipse(QPointF(x, y), 9.5, 9.5)
        p.setPen(Qt.NoPen)
        p.setBrush(color("accent") if on else color("text_off"))
        r = 5.0 if self.isSliderDown() else 7.0 if on and self.underMouse() else 6.0
        p.drawEllipse(QPointF(x, y), r, r)


def _chevron(w, code, right):
    """화살표 글자를 오른쪽 끝에서 right만큼 떨어진 곳에 그린다."""
    if font := icon_font(10):
        p = QPainter(w)
        p.setFont(font)
        p.setPen(color("text2" if w.isEnabled() else "text_off"))
        p.drawText(QRectF(w.width() - right - 12, 0, 24, w.height()), Qt.AlignCenter, code)


class ComboBox(QComboBox):
    def paintEvent(self, e):
        super().paintEvent(e)
        _chevron(self, "\ue70d", 17)

    def wheelEvent(self, e):
        e.ignore()


class SpinBox(QSpinBox):
    def paintEvent(self, e):
        super().paintEvent(e)
        _chevron(self, "\ue70e", 42)
        _chevron(self, "\ue70d", 16)

    def wheelEvent(self, e):
        e.ignore()


class Switch(QAbstractButton):
    """WinUI ToggleSwitch. 글자는 왼쪽에 쓴다."""

    def __init__(self, text="", checked=False):
        super().__init__()
        self.setCheckable(True)
        self.setText(text)
        self.setChecked(checked)
        self.setAttribute(Qt.WA_Hover)
        self.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Fixed)
        self._x = float(checked)
        self._anim = QVariantAnimation(self, duration=120)
        self._anim.valueChanged.connect(self._step)
        self.toggled.connect(self._slide)

    def _slide(self, on):
        self._anim.stop()
        self._anim.setStartValue(self._x)
        self._anim.setEndValue(float(on))
        self._anim.start()

    def _step(self, v):
        self._x = float(v)
        self.update()

    def sizeHint(self):
        fm = self.fontMetrics()
        return QSize(42 + (fm.horizontalAdvance(self.text()) + 9 if self.text() else 0), max(24, fm.height() + 4))

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        on, live = self.isChecked(), self.isEnabled()
        r = QRectF(self.width() - 41, (self.height() - 20) / 2, 40, 20)
        if self.text():
            p.setPen(color("text" if live else "text_off"))
            p.drawText(QRectF(0, 0, r.x() - 8, self.height()), Qt.AlignVCenter | Qt.AlignRight, self.text())
        if on:
            p.setPen(Qt.NoPen)
            p.setBrush(color("accent" if live else "accent_off"))
        else:
            p.setPen(QPen(color("stroke_strong" if live else "accent_off"), 1))
            p.setBrush(color("subtle_hover"))
        p.drawRoundedRect(r, 10, 10)
        p.setPen(Qt.NoPen)
        p.setBrush(color("on_accent" if on else "text2") if live else color("text_off"))
        k = 7.0 if live and self.underMouse() else 6.0
        p.drawEllipse(QPointF(r.x() + 10 + 20 * self._x, r.center().y()), k, k)
        if self.hasFocus() and live:
            p.setPen(QPen(color("text"), 1.5))
            p.setBrush(Qt.NoBrush)
            p.drawRoundedRect(QRectF(self.rect()).adjusted(1, 1, -1, -1), 4, 4)


class Card(QFrame):
    """내용을 담는 상자. body에 넣는다."""

    def __init__(self, title="", margin=12, spacing=8):
        super().__init__()
        self.setProperty("card", True)
        self.body = QVBoxLayout(self)
        self.body.setContentsMargins(margin, margin, margin, margin)
        self.body.setSpacing(spacing)
        if title:
            self.body.addWidget(label(title, "strong"))


class InfoBar(QFrame):
    """상태 알림 줄. level: info / success / caution / critical"""

    def __init__(self, text="", level="info", lines=1):
        super().__init__()
        self.level = None
        self._icon, self._text = QLabel(), QLabel()
        self._text.setWordWrap(True)
        self._text.setMinimumHeight(self._text.fontMetrics().lineSpacing() * lines)
        self._text.setAlignment(Qt.AlignLeft | Qt.AlignVCenter)
        self._icon.setFixedSize(20, 20)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(12, 10, 12, 10)
        lay.setSpacing(10)
        lay.addWidget(self._icon, 0, Qt.AlignTop)
        lay.addWidget(self._text, 1)
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
        theme.changed.connect(self._refresh)
        self.show_text(text, level)

    def text(self) -> str:
        return self._text.text()

    def show_text(self, text, level="info"):
        if text != self._text.text():
            self._text.setText(text)
        if level != self.level:
            self.level = level
            restyle(self, bar=level)
            self._refresh()

    def _refresh(self):
        self._icon.setPixmap(icon(self.level, self.level).pixmap(QSize(16, 16), self.devicePixelRatioF()))


class FlowLayout(QLayout):
    """왼쪽부터 놓고 폭이 모자라면 다음 줄로. 늘어나는 부품이 남는 폭을 가져간다. 아래쪽을 맞춘다."""

    def __init__(self, parent=None, spacing=8):
        super().__init__(parent)
        self._items = []
        self.setContentsMargins(0, 0, 0, 0)
        self.setSpacing(spacing)

    def addItem(self, item):
        self._items.append(item)

    def count(self):
        return len(self._items)

    def itemAt(self, i):
        return self._items[i] if 0 <= i < len(self._items) else None

    def takeAt(self, i):
        return self._items.pop(i) if 0 <= i < len(self._items) else None

    def expandingDirections(self):
        return Qt.Orientations()

    def hasHeightForWidth(self):
        return True

    def heightForWidth(self, w):
        return self._arrange(QRect(0, 0, w, 0), False)

    def setGeometry(self, r):
        super().setGeometry(r)
        self._arrange(r, True)

    def sizeHint(self):
        items = [i.sizeHint() for i in self._items if not i.isEmpty()]
        m = self.contentsMargins()
        return QSize(sum(s.width() for s in items) + self.spacing() * max(0, len(items) - 1) + m.left() + m.right(),
                     max((s.height() for s in items), default=0) + m.top() + m.bottom())

    def minimumSize(self):
        size, m = QSize(), self.contentsMargins()
        for i in self._items:
            if not i.isEmpty():
                size = size.expandedTo(i.minimumSize())
        return size + QSize(m.left() + m.right(), m.top() + m.bottom())

    def _arrange(self, rect, apply):
        m, gap = self.contentsMargins(), self.spacing()
        left, top, width = rect.x() + m.left(), rect.y() + m.top(), max(0, rect.width() - m.left() - m.right())
        rows, used = [[]], 0
        for it in self._items:
            if it.isEmpty():
                continue
            w = min(it.sizeHint().width(), width)
            if rows[-1] and used + gap + w > width:
                rows.append([])
                used = 0
            used += w + (gap if rows[-1] else 0)
            rows[-1].append([it, w])
        y = top
        for row in rows:
            if not row:
                continue
            grow = [c for c in row if c[0].expandingDirections() & Qt.Horizontal]
            spare = width - sum(c[1] for c in row) - gap * (len(row) - 1)
            for c in grow:
                c[1] += spare // len(grow)
            h, x = max(c[0].sizeHint().height() for c in row), left
            for it, w in row:
                ih = it.sizeHint().height()
                if apply:
                    it.setGeometry(QRect(QPoint(x, y + h - ih), QSize(w, ih)))
                x += w + gap
            y += h + gap
        return max(0, y - gap - rect.y()) + m.bottom() if rows[0] else m.top() + m.bottom()


def field(title: str, w: QWidget) -> QWidget:
    """작은 제목이 위에 붙은 입력 칸."""
    box = QWidget()
    lay = QVBoxLayout(box)
    lay.setContentsMargins(0, 0, 0, 0)
    lay.setSpacing(4)
    lay.addWidget(label(title, "caption"))
    lay.addWidget(w)
    box.setSizePolicy(w.sizePolicy().horizontalPolicy(), QSizePolicy.Fixed)
    return box


class ScrollPanel(QScrollArea):
    """세로로만 넘기는 영역. body(QWidget)의 배치는 쓰는 쪽에서 정한다."""

    def __init__(self):
        super().__init__()
        self.setWidgetResizable(True)
        self.setFrameShape(QFrame.NoFrame)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setFocusPolicy(Qt.NoFocus)
        self.body = QWidget()
        self.body.setObjectName("scroll_body")
        self.setWidget(self.body)
        self.viewport().setAutoFillBackground(False)

    def minimumSizeHint(self):
        return QSize(120, 60)


class ImageView(QWidget):
    """카메라 화면. 비율을 지켜 가운데에 맞추고, 화면 배율(125%, 150% 등)에서도 흐려지지 않게 바로 그린다."""

    def __init__(self, message="카메라 화면이 없습니다"):
        super().__init__()
        self.image, self.message = None, message
        self.setMinimumSize(200, 150)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_image(self, image):
        self.image = image
        self.update()

    def area(self) -> QRectF:
        w, h = self.image.width(), self.image.height()
        k = min(self.width() / w, self.height() / h)
        return QRectF((self.width() - w * k) / 2, (self.height() - h * k) / 2, w * k, h * k)

    def to_px(self, pos):
        """창 안의 위치 → 카메라 픽셀. 화면 밖이면 None."""
        if self.image is None:
            return None
        a = self.area()
        if not a.contains(pos):
            return None
        k = a.width() / self.image.width()
        return (pos.x() - a.x()) / k, (pos.y() - a.y()) / k

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        path = QPainterPath()
        path.addRoundedRect(QRectF(self.rect()), 8, 8)
        p.fillPath(path, VIEW_BG)
        if self.image is None:
            p.setPen(QColor(255, 255, 255, 200))
            p.setFont(draw_font(14, False))
            p.drawText(self.rect().adjusted(12, 12, -12, -12), Qt.AlignCenter | Qt.TextWordWrap, self.message)
            return
        p.setClipPath(path)
        a = self.area()
        p.drawImage(a, self.image)
        p.setClipRect(a, Qt.IntersectClip)
        k = a.width() / self.image.width()
        p.setFont(draw_font(15))
        self.overlay(p, lambda q: QPointF(a.x() + q[0] * k, a.y() + q[1] * k), k)

    def overlay(self, p, at, k):
        """화면 위에 덧그리기. at(픽셀) → 창 위치, k = 확대 배율."""


class SplitView(QWidget):
    """큰 화면(main) + 조작부(groups). 카메라가 더 크게 보이는 쪽으로 조작부를 옆 또는 아래에 둔다.

    조작부가 길면 그 안에서 넘긴다. footer(정지 버튼 등)는 넘어가지 않고 항상 보인다.
    """

    def __init__(self, main, groups, footer=None, aspect=4 / 3):
        super().__init__()
        self.main, self.groups, self.footer, self.aspect = main, list(groups), footer, aspect
        self.mode = None
        self.grid = QGridLayout(self)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setSpacing(GAP)
        self.side = QWidget()
        lay = QVBoxLayout(self.side)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(GAP)
        self.scroll = ScrollPanel()
        self.inner = QGridLayout(self.scroll.body)
        self.inner.setContentsMargins(0, 0, 0, 0)
        self.inner.setSpacing(GAP)
        lay.addWidget(self.scroll, 1)
        if footer is not None:
            lay.addWidget(footer)
        self.scroll.body.installEventFilter(self)
        self._later = QTimer(self, singleShot=True, interval=0, timeout=self.arrange)

    def eventFilter(self, obj, e):
        if e.type() == QEvent.LayoutRequest:  # 안내 글이 길어지거나 짧아짐
            self._later.start()
        return False

    def resizeEvent(self, e):
        super().resizeEvent(e)
        self.arrange()

    def _stack_height(self, cols, w):
        cw = (w - GAP * (cols - 1)) // cols - 4
        hs = [g.heightForWidth(cw) if g.hasHeightForWidth() else g.sizeHint().height() for g in self.groups]
        rows = [max(hs[i:i + cols]) for i in range(0, len(hs), cols)]
        return sum(rows) + GAP * (len(rows) - 1)

    def arrange(self):
        w, h = self.width(), self.height()
        foot = self.footer.sizeHint().height() + GAP if self.footer is not None else 0
        side_w = min(max(300, w * 26 // 100), 400)
        cols = max(1, min(len(self.groups), w // 300))
        side_h = min(self._stack_height(cols, w) + 2, max(h * 45 // 100 - foot, 90)) + foot
        wide = min((w - side_w - GAP) / self.aspect, h) >= min(w / self.aspect, h - side_h - GAP)
        mode = ("side", 1) if wide else ("below", cols)
        if mode != self.mode:
            self.mode = mode
            for x in (self.main, self.side):
                self.grid.removeWidget(x)
            self.grid.addWidget(self.main, 0, 0)
            self.grid.addWidget(self.side, *((0, 1) if wide else (1, 0)))
            self.grid.setColumnStretch(0, 1)
            self.grid.setRowStretch(0, 1)
            n = mode[1]
            for g in self.groups:
                self.inner.removeWidget(g)
            for i, g in enumerate(self.groups):
                if n > 1:
                    self.inner.addWidget(g, i // n, i % n, Qt.AlignTop)
                else:
                    self.inner.addWidget(g, i, 0)
            tall = [n == 1 and g.sizePolicy().verticalPolicy() == QSizePolicy.Expanding for g in self.groups]
            for c in range(len(self.groups)):
                self.inner.setColumnStretch(c, 1 if c < n else 0)
                self.inner.setRowStretch(c, int(tall[c]))
            self.inner.setRowStretch(len(self.groups), int(not any(tall)))  # 남는 높이는 맨 아래 빈칸으로
        if wide:
            self.side.setMinimumHeight(0)
            self.side.setMaximumHeight(16777215)
            self.side.setFixedWidth(side_w)
        else:
            self.side.setMinimumWidth(0)
            self.side.setMaximumWidth(16777215)
            self.side.setFixedHeight(side_h)


# --- 창 --------------------------------------------------------------------------
class Window(QWidget):
    """Mica 바탕 창. 처음 크기와 최소 크기가 지금 모니터를 넘지 않게 한다."""

    def __init__(self, title="", size=(1200, 800), minimum=(640, 440)):
        super().__init__()
        theme.setup(QApplication.instance())
        self._mica, self._want, self._min, self._placed = False, size, minimum, False
        self.setWindowTitle(title)
        self.setAttribute(Qt.WA_TranslucentBackground, self._can_mica())
        theme.changed.connect(self._frame)
        self.page = QVBoxLayout(self)
        self.page.setContentsMargins(16, 12, 16, 16)
        self.page.setSpacing(GAP)

    @staticmethod
    def _can_mica() -> bool:
        return (sys.platform == "win32" and QGuiApplication.platformName() == "windows"
                and sys.getwindowsversion().build >= 22621)

    def _frame(self):
        """창 테두리와 바탕을 윈도우 11 방식으로. 실패하면 단색 바탕."""
        if not self._can_mica():
            return
        try:
            dwm, hwnd = ctypes.windll.dwmapi, ctypes.c_void_p(int(self.winId()))

            def put(attr, value):
                v = ctypes.c_int(value)
                return dwm.DwmSetWindowAttribute(hwnd, attr, ctypes.byref(v), 4) == 0
            put(20, int(theme.dark))  # 어두운 제목 줄
            margins = (ctypes.c_int * 4)(-1, -1, -1, -1)
            self._mica = dwm.DwmExtendFrameIntoClientArea(hwnd, ctypes.byref(margins)) == 0 and put(38, 2)
        except (AttributeError, OSError):
            self._mica = False
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setCompositionMode(QPainter.CompositionMode_Source)
        p.fillRect(self.rect(), Qt.transparent if self._mica else color("base"))

    def fit_screen(self, first=False):
        """창이 모니터보다 크면 줄인다 (작은 모니터, 높은 배율, 모니터를 옮겼을 때)."""
        scr = self.screen()
        if scr is None or self.isMaximized() or self.isFullScreen():
            return
        a = scr.availableGeometry()
        frame = self.frameGeometry().size() - self.size()
        room = a.size() - QSize(max(frame.width(), 0), max(frame.height(), 32))
        self.setMinimumSize(QSize(*self._min).boundedTo(room))
        want = QSize(*self._want) if first else self.size()
        size = want.boundedTo(QSize(room.width() * 95 // 100, room.height() * 95 // 100) if first else room)
        if size != self.size():
            self.resize(size)
        if first:
            self.move(a.x() + (a.width() - size.width()) // 2, a.y() + max(0, (room.height() - size.height()) // 2))

    def showEvent(self, e):
        super().showEvent(e)
        if not self._placed:
            self._placed = True
            self._frame()
            self.fit_screen(first=True)
            self.windowHandle().screenChanged.connect(lambda *_: QTimer.singleShot(200, self.fit_screen))
