"""창 크기·조작 시험 (가상 로봇, 카메라 없음): python qt_common\\tests\\test_windows.py"""

import os
import sys
import time
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
if os.name == "nt":
    os.environ.setdefault("QT_QPA_FONTDIR", r"C:\Windows\Fonts")
ROOT = Path(__file__).resolve().parent.parent.parent
for d in ("qt_common", "control_calibration", "imitation_learning", "vision_pick/tests"):
    sys.path.insert(0, str(ROOT / d))

from PySide6.QtCore import QPoint, QRect, Qt
from PySide6.QtTest import QTest

import fluent

app = fluent.create_app()
# 1366x768 100%, 1920x1080 200%, 반쪽 창, 세로 모니터, 4K 100%
SIZES = [(1300, 690), (940, 470), (850, 870), (640, 440), (1000, 1700), (3600, 1900)]


def spin(sec=0.1, until=None, timeout=10):
    t = time.time()
    while time.time() - t < (timeout if until else sec):
        app.processEvents()
        time.sleep(0.004)
        if until and until():
            return
    assert not until, "시간 초과"


def fully_visible(win, w) -> bool:
    """부품이 잘리거나 가려지지 않고 창 안에 다 보이는지."""
    r = QRect(w.mapTo(win, QPoint(0, 0)), w.size())
    return w.isVisible() and win.rect().contains(r) and w.visibleRegion().boundingRect().size() == w.size()


def test_pick_window():
    import test_pick as tp
    w = tp.open_window()
    try:
        for size in SIZES:
            w.resize(*size)
            spin(0.15)
            assert (w.width(), w.height()) == size, (size, w.size())
            assert fully_visible(w, w.b_stop), size  # 정지는 어떤 크기에서도 보인다
            a = w.canvas.area()
            assert a.width() > 250 and w.canvas.rect().contains(a.toRect().adjusted(1, 1, -1, -1)), (size, a)
            # 화면을 클릭한 자리가 카메라 픽셀로 정확히 바뀐다
            k = a.width() / 640
            QTest.mouseClick(w.canvas, Qt.LeftButton, pos=QPoint(round(a.x() + 470 * k), round(a.y() + 300 * k)))
            assert abs(w.place[0] - 470) < 1 / k + .1 and abs(w.place[1] - 300) < 1 / k + .1, (size, w.place)
        w.resize(940, 470)
        w.plan()
        spin(0.1)
        assert w.b_go.property("kind") == "accent" and w.b_plan.property("kind") == "standard"
        stops = []
        w.mover.stop_now = lambda real=w.mover.stop_now: (stops.append(1), real())
        QTest.mouseClick(w.b_stop, Qt.LeftButton)
        w.activateWindow()
        QTest.keyClick(w, Qt.Key_Escape)
        spin(0.1)
        assert len(stops) == 2 and not w.b_go.isEnabled()
    finally:
        tp.th.finish(w)


def test_motor_window():
    import ui_qt
    w = ui_qt.MainWindow()
    sent = []
    real = w.ctrl.submit
    w.ctrl.submit = lambda cmd, **k: (sent.append((cmd, k)), real(cmd, **k))
    w.show()
    try:
        w.port.setCurrentIndex(w.port.findData("sim"))
        QTest.mouseClick(w.connect_btn, Qt.LeftButton)
        spin(until=lambda: len(w.cards) == 6 and all(c.state and c.state["pos"] is not None for c in w.cards.values()))
        for size in SIZES:
            w.resize(*size)
            spin(0.2)
            assert (w.width(), w.height()) == size and fully_visible(w, w.estop_btn), size
            assert w.tabs.isVisible() == (size[0] < ui_qt.WIDE)
            cards = [QRect(c.mapTo(w, QPoint(0, 0)), c.size()) for c in w.cards.values()]
            assert not any(a.intersects(b) for i, a in enumerate(cards) for b in cards[i + 1:]), size
            assert all(c.width() >= c.minimumSizeHint().width() for c in w.cards.values()), size
        w.resize(1300, 690)
        spin(0.2)
        card = w.cards[2]
        sent.clear()
        QTest.mouseClick(card.tbtn, Qt.LeftButton)
        spin(until=lambda: card.state["torque"] and card.slider.isEnabled())
        assert sent == [("torque", {"id": 2, "on": True})], sent
        # 막대를 끌면 목표를 보내고, 휠로는 보내지 않는다
        sent.clear()
        s, y = card.slider, card.slider.height() // 2
        x = fluent.QStyle.sliderPositionFromValue(s.minimum(), s.maximum(), s.value(), s.width() - 20) + 10
        QTest.mousePress(s, Qt.LeftButton, pos=QPoint(x, y))
        QTest.mouseMove(s, QPoint(x + 12, y))
        spin(0.05)
        QTest.mouseRelease(s, Qt.LeftButton, pos=QPoint(x + 12, y))
        spin(0.1)
        assert sent and all(c == "target" and k["id"] == 2 for c, k in sent), sent
        QTest.mouseClick(card.nudges[2], Qt.LeftButton)
        assert sent[-1][0] == "target"
        # 스위치에 초점이 있어도 Space는 비상 정지다
        card.tbtn.setFocus()
        w.activateWindow()
        sent.clear()
        QTest.keyClick(card.tbtn, Qt.Key_Space)
        spin(until=lambda: not card.state["torque"])
        assert not sent  # 토크 스위치가 눌린 것이 아니다
        w.resize(850, 700)
        spin(0.1)
        for i, panel in enumerate((w.motors, w.preview_panel, w.log_panel)):
            QTest.mouseClick(w.tab_group.button(i), Qt.LeftButton)
            spin(0.05)
            assert [p.isVisible() for p in (w.motors, w.preview_panel, w.log_panel)] == [j == i for j in range(3)], panel
    finally:
        w.close()


def test_fits_small_screen():
    """offscreen 모니터는 800x800. 더 큰 창을 열어도 그 안에 들어간다."""
    w = fluent.Window("시험", size=(5000, 4000), minimum=(3000, 3000))
    w.show()
    spin(0.1)
    a = w.screen().availableGeometry()
    assert w.width() <= a.width() and w.height() <= a.height() and w.minimumWidth() <= a.width()
    w.close()


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"통과  {t.__name__}", flush=True)
    print(f"{len(tests)}/{len(tests)} 통과")
