"""좌표 맞추기 시험 (하드웨어 없이): python tests\\test_table_map.py"""

import importlib.util
import json
import os
import sys
import tempfile
import time
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["SO101_CALIB_DIR"] = str(Path(__file__).resolve().parent / "calibration")  # 시험용 가상 값 (실제 로봇에 쓰지 말 것)
VP = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(VP))

import numpy as np

import table_map as tm
from il_common import load_config

RNG = np.random.default_rng(0)
H_TRUE = np.linalg.inv(np.array([[0.2, -1.9, 420], [-1.8, -0.1, 250], [0.0002, 0.0003, 1.0]]))  # 픽셀 → mm


def make_points(n=8, px_noise=0.0, mm_noise=0.0):
    px = np.array([[90, 80], [550, 70], [320, 240], [100, 400], [560, 410], [330, 90], [320, 420], [540, 250]][:n], float)
    xy = tm._apply(H_TRUE, px) + RNG.normal(0, mm_noise, (n, 2))
    return [{"px": list(p + RNG.normal(0, px_noise, 2)), "tip": [*q, 3.0]} for p, q in zip(px, xy)]


def test_exact():
    m = tm.fit_table(make_points(), (640, 480))
    assert max(m.errors) < 1e-3
    xy = m.to_robot((200, 300))
    assert np.allclose(xy, tm._apply(H_TRUE, [(200, 300)])[0], atol=1e-3)
    assert np.allclose(m.to_pixel(xy), (200, 300), atol=1e-3)


def test_noise_and_bad_point():
    pts = make_points(px_noise=1, mm_noise=2)
    m = tm.fit_table(pts, (640, 480))
    assert np.mean(m.errors) < 12
    pts[2]["tip"][0] += 60  # 가운데 점을 잘못 찍음
    bad = tm.fit_table(pts, (640, 480))
    assert int(np.argmax(bad.errors)) == 2 and bad.errors[2] > 30


def test_reject():
    for pts in (make_points(4), [{"px": [100 + 40 * i, 200], "tip": [200, 10 * i, 0]} for i in range(6)]):
        try:
            tm.fit_table(pts, (640, 480))
        except ValueError:
            continue
        raise AssertionError("거부해야 하는 점을 받아들임")


def test_save_load():
    with tempfile.TemporaryDirectory() as d:
        p = Path(d) / "m.json"
        m = tm.fit_table(make_points(), (640, 480))
        m.save(p)
        m.save(p)
        assert len(list(Path(d).glob("*.json"))) == 2  # 이전 파일을 남긴다
        assert np.allclose(tm.TableMap.load(p).to_robot((10, 20)), m.to_robot((10, 20)))


def test_moved():
    import cv2

    def scene(x, y):
        im = np.full((480, 640, 3), 200, np.uint8)
        cv2.fillPoly(im, [np.array([[0, 0], [x + 15, 0], [x, y], [0, y - 5]])], (10, 60, 160))
        cv2.line(im, (0, y // 2), (x + 60, y // 2 + 10), (250, 250, 250), 8)      # 전선
        cv2.rectangle(im, (300, 330), (330, 400), (40, 120, 200), -1)             # 봉지의 파란 부분
        return im
    c = tm.base_corner(scene(60, 125))
    assert np.allclose(c, (60, 125), atol=4), c
    m = tm.fit_table(make_points(), (640, 480))
    assert m.moved_px(scene(60, 125)) is None  # 기준이 없는 예전 파일
    m.base_px = list(c)
    assert m.moved_px(scene(61, 126)) < tm.MOVED_PX < m.moved_px(scene(72, 125))
    assert abs(m.moved_px(scene(130, 185)) - np.hypot(70, 60)) < 4
    assert m.moved_px(np.full((480, 640, 3), 200, np.uint8)) is None  # 받침대가 안 보임


def test_forward_kinematics():
    r = tm.TipReader(load_config(None), sim=True, offsets={})
    try:
        mid = np.array([(r.cal[n].range_min + r.cal[n].range_max) / 2 for n in tm.JOINT_NAMES])
        a = r.tip_of(mid)
        assert 250 < a[0] < 480 and abs(a[1]) < 30, a  # 가운데 자세: 앞으로 뻗고 좌우 치우침 없음
        pan = mid.copy()
        pan[0] += 4095 / 4  # 90도 회전
        b = r.tip_of(pan)
        axis = np.array([38.8, 0.0])  # shoulder_pan 축 위치
        assert abs(np.linalg.norm(a[:2] - axis) - np.linalg.norm(b[:2] - axis)) < 2 and abs(a[2] - b[2]) < 1
        assert abs(b[1]) > 200
    finally:
        r.close()


def test_window():
    """가상 팔로 점 찍기 → 계산 → 저장 → 지우기."""
    spec = importlib.util.spec_from_file_location("align", VP / "02_align_table.py")
    al = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(al)
    app = al.QApplication.instance() or al.QApplication([])
    writes = []

    class Reader(tm.TipReader):
        pose, shake, torque, grip = np.zeros(3), 0.0, False, 3.0

        def raw(self):
            return super().raw() + RNG.uniform(-1, 1) * self.shake

        def tip_of(self, raw):
            return self.pose

        def grip_pct(self, raw):
            return self.grip

        def torque_on(self):
            return self.torque

    cfg = load_config(None)
    rd = Reader(cfg, sim=True, offsets={})
    for name in ("write", "sync_write", "write_and_verify", "enable_torque", "disable_torque"):
        setattr(rd.bus, name, lambda *a, _n=name, **k: writes.append(_n))
    tmp = tempfile.TemporaryDirectory()
    al.PENDING = Path(tmp.name) / "p.json"  # 실제로 찍던 점을 건드리지 않는다
    w = al.Window(cfg, sim=True, reader=rd)
    w.show()

    def spin(sec):
        t = time.time()
        while time.time() - t < sec:
            app.processEvents()
            time.sleep(0.005)

    spin(0.3)
    w.capture()
    assert not w.points  # 클릭하지 않으면 저장 안 함
    good = make_points(7)
    for p in good:  # 화면 점을 먼저 모두 찍는다
        w.select(p["px"])
    assert len(w.points) == 7 and w.target == 0
    w.select(good[3]["px"])
    assert len(w.points) == 7 and w.target == 3  # 같은 곳 클릭은 고르기
    w.pick(0)
    none = lambda: all(p["tip"] is None for p in w.points)
    rd.shake = 100
    w.capture()
    assert none() and "흔들" in w.guide.text()
    rd.shake, rd.torque = 0, True
    w.capture()
    assert none() and "힘이" in w.guide.text()
    rd.torque, rd.grip = False, 60.0
    w.capture()
    assert none() and "벌어져" in w.guide.text()  # 벌린 채로는 저장하지 않는다
    rd.grip = 3.0
    for i, p in enumerate(good):
        rd.pose = np.array(p["tip"])
        w.capture()
        spin(0.05)
        if i == 0:  # 팔을 옮기지 않고 또 누르면 거부
            w.capture()
            assert w.points[1]["tip"] is None and "같은 자리" in w.guide.text()
    assert json.loads(al.PENDING.read_text())["points"] == w.points  # 자동 보관
    assert len(w.points) == 7 and w.result and max(w.result.errors) < 2, w.result and w.result.errors
    spin(0.1)
    assert np.allclose(w.view.tip, w.points[-1]["px"], atol=1)  # 하늘색 원이 마지막 점 위
    with tempfile.TemporaryDirectory() as d:
        al.MAP_FILE = Path(d) / "m.json"
        tm.TableMap.save.__defaults__, keep = (al.MAP_FILE,), tm.TableMap.save.__defaults__
        w.base_seen = [(55.0, 125.0)] * 5
        w.save()
        tm.TableMap.save.__defaults__ = keep
        m = tm.TableMap.load(al.MAP_FILE)
        assert m.base_px == [55.0, 125.0] and m.offsets == {n: 0.0 for n in tm.OFFSET_JOINTS}  # 04·05번이 바로 열 수 있다
        assert w.load_pending() == []  # 저장이 끝난 점은 다음에 다시 불러오지 않는다
    w.pick(0)
    w.delete()
    assert len(w.points) == 6
    w.close()
    assert not writes, f"모터에 쓰기 발생: {writes}"


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"통과  {t.__name__}")
    print(f"{len(tests)}/{len(tests)} 통과")
