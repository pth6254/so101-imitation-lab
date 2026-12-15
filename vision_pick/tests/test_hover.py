"""물체 위 이동 시험 (가상 로봇): python tests\\test_hover.py"""

import importlib.util
import os
import sys
import threading
import time
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
VP = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(VP))

import numpy as np

import motion
import table_map as tm
from feetech_bus import FeetechError
from il_common import load_config

REST = np.array([1841, 833, 3032, 2330, 2118, 2071.0])
# 실제로 찍은 점 (2026-12-15). 저장 파일이 바뀌어도 시험이 달라지지 않게 여기에 둔다
PX = [[501.2, 409.5], [341.1, 415.1], [202.7, 427.1], [490.1, 298.5], [336.0, 310.1], [203.6, 311.9]]
RAW = [[1301, 2416, 1962, 2329, 2117, 2071], [1385, 2183, 2259, 2329, 2117, 2071], [1517, 2009, 2474, 2330, 2118, 2071],
       [1174, 2286, 2089, 2330, 2117, 2071], [1262, 2099, 2391, 2330, 2118, 2071], [1407, 1822, 2686, 2330, 2119, 2071]]
OFF = {"shoulder_lift": 0.0, "elbow_flex": 0.0, "wrist_flex": 0.0}


def make_map():
    r = tm.TipReader(load_config(None), sim=True, offsets=OFF)
    m = tm.fit_table([{"px": p, "raw": q, "tip": list(r.tip_of(q))} for p, q in zip(PX, RAW)], (640, 480))
    r.close()
    m.offsets = dict(OFF)
    return m


class FakeWorker(threading.Thread):
    """물체 인식 대신 정해 둔 상자를 돌려준다."""
    def __init__(self, box):
        super().__init__(daemon=True)
        self.box, self.names, self.result, self.error, self.ready = box, [], ([], []), "", True
        self.stop_ev = threading.Event()

    def run(self):
        while not self.stop_ev.wait(0.03):
            found = [{"label": "snack bag", "score": 0.8, "box": list(self.box)}] if self.names and self.box else []
            self.result = (list(self.names), found)


MAP = make_map()
tm.TableMap.load = classmethod(lambda cls, path=None: MAP)
_s = importlib.util.spec_from_file_location("hover", VP / "04_hover.py")
hv = importlib.util.module_from_spec(_s)
_s.loader.exec_module(hv)
app = hv.QApplication.instance() or hv.QApplication([])
motion.SPEED = 120.0  # 시험은 빠르게


def spin(sec=0.1, until=None, timeout=25):
    t = time.time()
    while time.time() - t < (timeout if until else sec):
        app.processEvents()
        time.sleep(0.004)
        if until and until():
            return
    assert not until, "시간 초과"


def open_window(box=(300, 300, 420, 380)):
    w = hv.Window(load_config(None), "과자 봉지", sim=True, image=np.zeros((480, 640, 3), np.uint8), worker=FakeWorker(box))
    for m, v in zip(w.reader.bus.ser.motors.values() if isinstance(w.reader.bus.ser.motors, dict)
                    else w.reader.bus.ser.motors, REST):
        m.actual = int(v) + m.offset()
        m.update()
    w.show()
    w.low = []
    real = w.mover._send

    def send():
        w.low.append(w.mover.goal.copy())
        real()
    w.mover._send = send
    spin(0.4)
    assert np.abs(w.mover.present - REST).max() < 3, w.mover.present
    return w


def finish(w):
    w.mover.release()
    spin(until=lambda: w.mover.state == "off")
    w.close()
    assert w.reader is None


def test_planner():
    r = tm.TipReader(load_config(None), sim=True, offsets=OFF)
    pl = motion.Planner(r, MAP.table_z, 2117)
    try:
        for px in [*PX, (346, 360), (250, 350)]:
            xy = MAP.to_robot(px)
            path = pl.to_hover(REST, xy)
            t = pl.tip(path[-1])
            assert np.linalg.norm(t[:2] - xy) < 4 and abs(t[2] - MAP.table_z - motion.HOVER) < 4
            assert all(q[5] == REST[5] for q in path) and np.all(path[-1][:4] >= pl.lo[:4] - 1) and np.all(path[-1][:4] <= pl.hi[:4] + 1)
            for a, b in zip(path[1:], path[2:]):
                assert min(pl.lowest(a + (b - a) * s) for s in np.linspace(0, 1, 15)) > 85
        for far in ((600, 0), (0, 600), (-250, 0)):
            try:
                pl.to_hover(REST, far)
            except motion.PlanError:
                continue
            raise AssertionError(f"닿지 않는 위치를 받아들임: {far}")
    finally:
        r.close()


def test_go_and_back():
    w = open_window()
    assert not w.b_go.isEnabled()
    w.go()
    spin(0.2)
    assert w.mover.state == "off" and not w.low  # 계산 전에는 움직이지 않는다
    w.plan()
    spin(0.1)
    assert w.b_go.isEnabled() and w.mover.state == "off" and not w.low, w.status.text()
    w.go()
    spin(until=lambda: w.mover.state == "move")
    spin(until=lambda: w.mover.state == "hold")
    spin(0.5)
    want = np.array(w.map.to_robot((360, 340)))
    tip = w.planner.tip(w.mover.present)
    assert np.linalg.norm(tip[:2] - want) < 6 and abs(tip[2] - w.map.table_z - 100) < 6, (tip, want)
    assert max(np.abs(b - a).max() for a, b in zip(w.low, w.low[1:])) < 120 * tm.RAW_PER_DEG / 50 * 3  # 튐 없음
    w.close()
    assert w.reader is not None and w.mover.state == "hold"  # 힘이 있으면 닫히지 않는다
    spin(0.2)
    w.back()
    spin(until=lambda: w.mover.state == "move")
    spin(until=lambda: w.mover.state == "hold")
    spin(0.5)
    assert np.abs(w.mover.present - REST).max() < 25, w.mover.present - REST
    finish(w)


def test_stop():
    w = open_window()
    w.plan()
    w.go()
    spin(until=lambda: w.mover.state == "move")
    spin(0.4)
    w.stop()
    spin(until=lambda: w.mover.state == "hold")
    a = w.mover.present.copy()
    spin(0.5)
    assert np.abs(w.mover.present - a).max() < 12 and w.reader.torque_on()
    w.back()  # 중간에 멈춰도 돌아갈 수 있다
    spin(until=lambda: w.mover.state == "move")
    spin(until=lambda: w.mover.state == "hold")
    finish(w)


def test_blocked():
    w = open_window()
    w.plan()
    w.go()
    spin(until=lambda: w.mover.state == "move")
    real, stuck = w.reader.raw, w.reader.raw()
    w.reader.raw = lambda: stuck.copy()  # 팔이 걸려 움직이지 않음
    spin(until=lambda: w.mover.state == "hold")
    assert "막힌" in w.mover.message, w.mover.message
    w.reader.raw = real
    finish(w)


def test_lost_connection():
    w = open_window()
    w.plan()
    w.go()
    spin(until=lambda: w.mover.state == "move")
    real = w.reader.raw

    def bad():
        raise FeetechError("시험")
    w.reader.raw = bad
    spin(until=lambda: w.mover.state == "error")
    w.reader.raw = real
    finish(w)


def test_refuse():
    w = open_window(box=None)
    w.plan()
    spin(0.1)
    assert w.path is None and "안정적" in w.note
    w.worker.box = (600, 0, 640, 20)  # 먼 구석
    spin(0.4)
    w.plan()
    assert w.path is None or "범위 밖" in w.note, w.note
    w.worker.box = (300, 300, 420, 380)
    spin(0.5)
    w.plan()
    assert w.path is not None
    w.path[0] = w.path[0] + 100  # 계산 뒤 손으로 팔을 움직인 상황
    w.mover.move(w.path)
    spin(0.3)
    assert w.mover.state == "off" and not w.low
    finish(w)


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"통과  {t.__name__}", flush=True)
    print(f"{len(tests)}/{len(tests)} 통과")
