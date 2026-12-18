"""잡아서 내려놓기 시험 (가상 로봇 + 팔 처짐·봉지·책상 흉내): python tests\\test_pick.py"""

import importlib.util

import test_hover as th  # 가상 로봇 준비와 도우미를 같이 쓴다
import cv2
import numpy as np

import motion
import pick
import table_map as tm
from motion import GRIP, LIFT

_s = importlib.util.spec_from_file_location("pp", th.VP / "05_pick_place.py")
pp = importlib.util.module_from_spec(_s)
_s.loader.exec_module(pp)
spin, MAP = th.spin, th.MAP
LOGS = []
pp.save_log = pp.hover.save_log = lambda rec, ev, msg, extra, sim: LOGS.append((rec, ev, msg, extra))

IMG = np.full((480, 640, 3), 200, np.uint8)
cv2.fillPoly(IMG, [cv2.boxPoints(((346, 350), (150, 62), 8)).astype(int)], (40, 90, 190))
BOX = (268, 309, 424, 391)
PLACE = (470, 300)


class World:
    """실제 팔처럼: 어깨가 처지고, 봉지가 있으면 집게가 걸리고, 책상·장애물 아래로는 못 내려간다."""
    def __init__(self, w, bag=21.0, sag=1.5, floor=None):
        self.real, self.pl, self.bag, self.sag, self.floor = w.reader.raw, w.planner.clone(), bag, sag, floor
        self.seen, self.low, self.soft = [], 1e9, None
        w.reader.raw = self.raw

    def raw(self):
        q = self.real()
        q[LIFT] += self.sag * tm.RAW_PER_DEG * self.on
        z = self.pl.tip(q)[2] - self.pl.table_z
        if self.floor is not None:
            while z < self.floor:
                q[LIFT] -= 4
                z = self.pl.tip(q)[2] - self.pl.table_z
        if self.soft is not None and z < self.soft:  # 봉지를 밟음: 누르는 만큼의 절반만 내려간다
            want = (z + self.soft) / 2
            while z < want:
                q[LIFT] -= 2
                z = self.pl.tip(q)[2] - self.pl.table_z
        if self.bag is not None:
            q[GRIP] = max(q[GRIP], pick.pct(self.pl, self.bag)) if self.held or (z < 25 and pick.to_pct(self.pl, q[GRIP]) < 34) else q[GRIP]
        self.low = min(self.low, z)
        self.seen.append((z, pick.to_pct(self.pl, q[GRIP])))
        return q

    on, held = 0, False


def open_window(**kw):
    real = th.hv.Window
    th.hv.Window = lambda *a, **k: pp.Window(a[0], a[1], sim=True, image=IMG, worker=th.FakeWorker(BOX))
    try:
        w = th.open_window()
    finally:
        th.hv.Window = real
    w.world = World(w, **kw)
    return w


def start(w):
    w.set_place(PLACE)
    w.plan()
    spin(0.1)
    assert w.b_go.isEnabled() and w.mover.state == "off" and not w.low, w.note
    w.go()
    spin(until=lambda: w.mover.state == "move")
    w.world.on = 1


def wait(w, cond, timeout=60):
    try:
        spin(until=cond, timeout=timeout)
    except AssertionError as e:  # 왜 멈췄는지 함께 보여준다
        m, last = w.mover, LOGS[-1][1:3] if LOGS else ""
        raise AssertionError(f"{e}: {m.state} / {m.phase} / {m.message} / {m.events} / 지난 기록 {last}") from None


def phase(w, text):
    wait(w, lambda: text in w.mover.phase)


def done(w):
    wait(w, lambda: w.mover.state == "hold", timeout=90)


def test_measure():
    for ang in (0, 8, 35, 90, 140):
        im = np.full((480, 640, 3), 200, np.uint8)
        q = cv2.boxPoints(((346, 340), (150, 62), ang))
        cv2.fillPoly(im, [q.astype(int)], (40, 90, 190))
        s = pick.measure(im, (*q.min(0), *q.max(0)), MAP)
        turn, scale = MAP.turn_scale()
        short = turn @ min((q[1] - q[0], q[2] - q[1]), key=np.linalg.norm)
        assert 0.4 < scale < 0.6 and np.allclose(turn @ turn.T, np.eye(2))
        assert np.linalg.norm(s.center - MAP.to_robot(q.mean(0))) < 4 and abs(s.width - 62 * scale) < 4
        assert abs(s.short @ short) / np.linalg.norm(short) > 0.98, ang
    try:
        pick.measure(IMG, (0, 300, 100, 380), MAP)
    except motion.PlanError:
        return
    raise AssertionError("화면 끝에 걸린 물체를 받아들임")


def test_overlap():
    w = open_window()
    c = pick.measure(IMG, BOX, MAP).center
    for px, want in (((346, 350), True), ((300, 350), True), (PLACE, None), ((250, 250), False), ((440, 240), False)):
        w.set_place(px)
        w.plan()
        assert w.job_plan is not None, (px, w.note)
        if want is not None:
            assert ("겹칩니다" in w.note) == want, (px, np.linalg.norm(MAP.to_robot(px) - c), w.note)
        assert w.path is not None  # 알려 주기만 하고 막지는 않는다
    # 긴 봉지(45x120mm): 같은 8cm라도 짧은 쪽으로 옮기면 안 겹치고, 긴 쪽으로 옮기면 겹친다
    o, x, y = np.zeros(2), np.array([1.0, 0.0]), np.array([0.0, 1.0])
    s = pick.Shape(o, x, 45.0, 120.0, None)
    put = lambda to, jaw: pick.Plan(None, [], None, None, o, x, None, None, to, jaw, None)
    assert not pick.overlaps(s, put(80 * x, x)) and pick.overlaps(s, put(80 * y, x))
    assert pick.overlaps(s, put(80 * x, y))  # 옮기며 90도 돌면 긴 쪽이 닿는다
    w.close()


def test_success():
    w = open_window()
    w.plan()
    assert w.path is None and "클릭" in w.note  # 놓을 곳을 정하기 전
    start(w)
    phase(w, "닫는")
    z = w.planner.tip(w.mover.present)
    assert abs(z[2] - MAP.table_z - pick.PICK_H) < 4, z[2] - MAP.table_z  # 처져도 높이가 맞는다
    c, s, j = w.planner.tip(w.mover.present)[:2], pick.measure(IMG, BOX, MAP), w.planner.jaw(w.mover.present)
    assert np.linalg.norm(c + j * (s.width / 2 + pick.CLEAR_JAW) - s.center) < 5  # 고정 집게가 물체 바로 옆에
    plan_w = s.width
    phase(w, "들어")
    assert w.mover.grip_hold
    w.world.held = True
    phase(w, "내려놓는")
    wait(w, lambda: not w.mover.grip_hold)
    c = w.planner.tip(w.mover.present)[:2] + w.planner.jaw(w.mover.present) * plan_w / 2  # 문 물체의 가운데
    w.world.held = False
    assert np.linalg.norm(c - MAP.to_robot(PLACE)) < 8, (c, MAP.to_robot(PLACE))
    done(w)
    assert "완료" in w.mover.message, w.mover.message
    assert w.world.low > 1, w.world.low
    assert LOGS[-1][1] and len(LOGS[-1][0]) > 20 and 'pick_xy' in LOGS[-1][3]
    assert np.abs((w.mover.goal - th.REST)).max() < 5
    assert max(np.abs(b - a)[:5].max() for a, b in zip(w.low, w.low[1:])) < 120 * tm.RAW_PER_DEG / 50 * 4
    w.world.on = 0
    th.finish(w)


def test_miss():
    w = open_window(bag=None)
    start(w)
    done(w)
    assert "잡지 못했습니다" in w.mover.message and not w.mover.grip_hold, w.mover.message
    assert w.planner.tip(w.mover.present)[2] - MAP.table_z > 110
    w.back()
    spin(until=lambda: w.mover.state == "move")
    done(w)
    assert "도착" in w.mover.message
    w.world.on = 0
    th.finish(w)


def test_widths():
    """새 집게가 잡을 수 있는 폭: 12~80mm. 많이 눌린 봉지(실제 7.4%)도 잡은 것으로 본다."""
    scale = MAP.turn_scale()[1]
    for mm, ok in ((9, False), (15, True), (76, True), (86, False)):
        im = np.full((480, 640, 3), 200, np.uint8)
        q = cv2.boxPoints(((346, 330), (190, mm / scale), 0))
        cv2.fillPoly(im, [q.astype(int)], (40, 90, 190))
        try:
            s = pick.measure(im, (*q.min(0), *q.max(0)), MAP)
            assert ok and abs(s.width - mm) < 4, (mm, s.width)
        except motion.PlanError as e:
            assert not ok and "12~80mm" in str(e), (mm, e)
    w = open_window(bag=5.0)
    start(w)
    phase(w, "들어")
    w.world.held = True
    done(w)
    assert "완료" in w.mover.message, w.mover.message
    w.world.on, w.world.held = 0, False
    th.finish(w)


def test_drop():
    w = open_window()
    start(w)
    phase(w, "들어")
    w.world.bag = None  # 미끄러짐
    done(w)
    assert "놓쳤습니다" in w.mover.message, w.mover.message
    th.finish(w)


def test_touch():
    w = open_window(floor=45)  # 높은 장애물
    start(w)
    done(w)
    assert "닿아" in w.mover.message, w.mover.message
    th.finish(w)


def test_step_on_bag():
    w = open_window()  # 2026-12-16: 한쪽 집게가 봉지를 밟은 채 끝까지 눌러 내려갔다
    start(w)
    w.world.soft = 35
    done(w)
    assert "밟은" in w.mover.message, (w.mover.message, LOGS[-1][1])
    assert w.world.low > pick.MAX_PICK_H - 4, w.world.low
    w.world.on = 0
    th.finish(w)


def test_camera_moved():
    w = open_window()
    w.set_place(PLACE)
    w.map.moved_px = lambda rgb: 94.0
    try:
        w.plan()
        assert w.path is None and "움직였습니다" in w.note, w.note
    finally:
        del w.map.moved_px
    w.plan()
    assert w.path is not None, w.note
    w.close()


def test_table_higher():
    w = open_window(floor=20)  # 높이 계산이 틀려 책상이 더 높은 경우: 닿으면 멈추고 그대로 잡는다
    start(w)
    phase(w, "들어")
    w.world.held = True
    phase(w, "놓을 곳")
    w.stop()
    spin(until=lambda: w.mover.state == "hold")
    spin(0.2)
    assert any("닿음" in e for e in LOGS[-1][1]), LOGS[-1][1]
    w.world.on, w.world.held, w.world.floor = 0, False, None
    th.finish(w)


def test_sag_changes():
    w = open_window()
    start(w)
    phase(w, "내려가는")
    spin(1.5)
    w.world.sag = 2.5  # 내려가면서 더 처지지 않고 덜 내려가는 경우
    phase(w, "닫는")
    z = w.planner.tip(w.mover.present)[2] - MAP.table_z
    assert z < 10, z
    w.stop()
    spin(until=lambda: w.mover.state == "hold")
    w.world.on = 0
    th.finish(w)


def test_stop_low_and_holding():
    w = open_window()
    start(w)
    phase(w, "내려가는")
    spin(until=lambda: w.planner.tip(w.mover.present)[2] - MAP.table_z < 35, timeout=30)
    w.stop()
    spin(until=lambda: w.mover.state == "hold")
    z = w.planner.tip(w.mover.present)[2]
    spin(0.6)
    assert abs(w.planner.tip(w.mover.present)[2] - z) < 6  # 멈춘 뒤 내려앉지 않는다
    w.plan()
    assert w.path is not None, w.note  # 낮은 곳에서 멈췄어도 이어서 할 수 있다
    w.go()
    spin(until=lambda: w.mover.state == "move")
    phase(w, "들어")
    w.world.held = True
    phase(w, "놓을 곳")
    g = w.mover.goal[GRIP]
    w.stop()
    spin(until=lambda: w.mover.state == "hold")
    assert w.mover.grip_hold and w.mover.goal[GRIP] == g  # 멈춰도 물체를 놓지 않는다
    w.plan()
    assert w.path is None and "잡고" in w.note
    w.back()
    spin(until=lambda: w.mover.state == "move")
    done(w)
    assert w.mover.grip_hold and np.abs(w.mover.goal - th.REST)[:5].max() < 5
    w.world.on, w.world.held = 0, False
    th.finish(w)
    assert not w.mover.grip_hold


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"통과  {t.__name__}", flush=True)
    print(f"{len(tests)}/{len(tests)} 통과")
