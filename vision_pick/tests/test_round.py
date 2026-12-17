"""캔·종이컵 시험 (가상 로봇 + 가상 물체): python tests\\test_round.py"""

import test_pick as tp  # 가상 로봇 준비와 도우미를 같이 쓴다
import cv2
import numpy as np

import auto_align as aa
import motion
import pick
import table_map as tm
from motion import GRIP

th, spin = tp.th, tp.spin
# 2026-12-16 실제 카메라 자리와, 그 화면에서 모델이 찾은 네모
CAM = tm.Camera([1.9043822, 2.1406917, -0.3880786, -119.51047, -104.16842, 607.31671])
CAN_BOX, CUP_BOX = (189.0, 159.0, 328.0, 366.0), (353.0, 270.0, 527.0, 438.0)
MAP = aa.make_map(CAM, (640, 480), 3.0, tm.ROLL_STRAIGHT)
CAN, CUP = pick.ROUND["beverage can"], pick.ROUND["white paper cup"]
BLANK = np.full((480, 640, 3), 200, np.uint8)
A = np.linspace(0, 2 * np.pi, 90)
RING = np.c_[np.cos(A), np.sin(A)]


def box_of(c, top, d, wall):
    p = [CAM.to_pixel(RING * d / 2 + c, top)] + ([] if wall else [CAM.to_pixel(RING * d / 2 + c, 0)])
    p = np.vstack(p)
    return (*p.min(0), *p.max(0))


def test_words():
    f = th.hv.find_object
    for t, want in (("캔", "beverage can"), ("음료수 캔", "beverage can"), ("can", "beverage can"), ("종이컵", "white paper cup"),
                    ("종이 컵", "white paper cup"), ("컵", "white paper cup"), ("과자 봉지", "snack bag"), ("빨간 컵", "red cup"), ("흰컵", "white cup"),
                    ("파란색 지우개", "blue eraser"), ("커터칼", "utility knife"), ("공책", "notebook"), ("탁구공", "table tennis ball"),
                    ("두루마리 휴지", "toilet paper"), ("컵라면", "cup noodles"), ("줄자", "tape measure"), ("손목시계", "watch"), ("머그컵", "mug")):
        assert f.to_english(t) == [want], (t, f.to_english(t))
    assert set(pick.ROUND) < set(f.KINDS)
    import words
    for ko, en in words.OBJECTS.items():  # 긴 단어 안의 짧은 단어가 잘못 걸리지 않는지 모두 확인
        assert words.to_english(ko) == [words.ALIAS.get(en, en)], (ko, words.to_english(ko))
    for t in ("의자", "공룡", "손잡이"):
        try:
            got = words.to_english(t)
        except ValueError:
            continue
        raise AssertionError((t, got))
    assert words.why_not("blue bottle") and words.why_not("hand") and words.why_not("utility knife")
    assert not any(words.why_not(n) for n in ("pen", "eraser", "handkerchief", "box", *words.KINDS))
    names = set(words.OBJECTS.values()) | set(words.ALIAS.values())
    assert set(words.NO_PICK) <= names, set(words.NO_PICK) - names


def test_refuse_bottle():
    w = th.open_window()
    for t in ("물병", "파란 병", "손"):
        w.input.setText(t)
        w.apply()
        spin(0.2)
        w.plan()
        assert w.path is None and "찾기만" in w.note, w.note
    w.close()


def test_measure():
    s = pick.measure_round(BLANK, CAN_BOX, MAP, CAN)
    assert (s.width, s.height) == (53, 133), (s.width, s.height)  # 104와 133이 비슷하게 맞는 화면
    # 같은 캔을 옮겨 놓고 다시 맞춘 화면. 예전에는 높이 148mm로 재서 거부했다
    cam = tm.Camera([1.8588874, 2.1755382, -0.3498723, -113.963827, -109.901203, 600.118035])
    s = pick.measure_round(BLANK, (326, 215, 473, 420), aa.make_map(cam, (640, 480), 5.1, tm.ROLL_STRAIGHT), CAN)
    assert (s.width, s.height) == (53, 133), (s.width, s.height)
    for d, top in pick.CANS:                  # 네모가 조금 크거나 흔들려도 규격을 맞힌다
        b = np.array(box_of((150, 130), top, d, False)) + [-4, -3, 3, 4]
        if top <= pick.MAX_TOP:
            s = pick.measure_round(BLANK, b, MAP, CAN)
            assert s.width == d and s.low_top <= top <= s.height, (d, top, s)
    s = pick.measure_round(BLANK, CUP_BOX, MAP, CUP)
    assert 66 < s.width < 78 and 70 < s.height < 85, (s.width, s.height)
    for c in ((140, 115), (170, 170), (175, 130)):
        for kind, top, d in ((CAN, 104, 53), (CAN, 133, 53), (CUP, 75, 70)):
            s = pick.measure_round(BLANK, box_of(c, top, d, kind.wall), MAP, kind)
            assert np.linalg.norm(s.center - c) < 5 and abs(s.width - d) < 4 and s.low_top - 5 <= top <= s.height + 5, (c, top, s)
    for box, kind, m in ((box_of((160, 130), 115, 90, False), CAN, MAP), ((0, 100, 90, 220), CAN, MAP), (CAN_BOX, CAN, tp.MAP)):
        try:  # 너무 굵은 캔, 화면 끝, 카메라 위치를 모를 때
            pick.measure_round(BLANK, box, m, kind)
        except motion.PlanError:
            continue
        raise AssertionError("받아들이면 안 되는 물체를 받아들임")


def test_free_side():
    """컵 옆에 다른 물체가 있으면 비어 있는 쪽 벽을 고른다."""
    c, pl = np.array([170.0, 120.0]), motion.Planner(tm.TipReader(th.load_config(None), sim=True), tm.BASE_BOTTOM_MM, tm.ROLL_STRAIGHT)
    for side in (1, -1):
        im = BLANK.copy()
        j = pl.jaw(pl.ik(c, 140, th.REST))
        block = c + j * side * 75
        cv2.circle(im, tuple(int(v) for v in CAM.to_pixel([block])[0]), 70, (30, 30, 30), -1)
        s = pick.measure_round(im, box_of(c, 77, 72, True), MAP, CUP)
        p = pick.make_plan(pl, th.REST, s, (230, 60))
        assert (p.pick_xy - c) @ j * side < 0, (p.pick_xy, side)
        wall = p.pick_xy + p.jaw * pick.CLEAR_JAW                # 컵 벽은 고정 집게에서 CLEAR_JAW만큼 떨어져 있다
        assert abs(np.linalg.norm(wall - c) - (s.width / 2 - pick.WALL_IN)) < 1
        out = np.sign((wall - c) @ p.jaw)
        assert np.linalg.norm(p.place_tool - out * p.place_jaw * (s.width / 2 - pick.WALL_IN) - p.place_xy) < 2  # 컵 가운데가 클릭한 곳에
    pl.r.close()


class World(tp.World):
    """세워 둔 물체: 집게가 물체 높이 안에서 닫히면 width(%)에서 걸린다. 몸통은 윗면에 막힌다."""
    top, body = 110.0, 40.0

    def raw(self):
        q = super().raw()
        z = self.pl.tip(q)[2] - self.pl.table_z
        if self.width and (self.held or z < self.top - 5):
            q[GRIP] = max(q[GRIP], pick.pct(self.pl, self.width))
        return q

    width = 0


def run(label, box, place, width, top, moved=True, floor=None, tip_h=None):
    real, tables = th.hv.Window, tm.TableMap.load
    tm.TableMap.load = classmethod(lambda cls, path=None: MAP)
    MAP.refit = lambda reader: MAP
    th.hv.Window = lambda *a, **k: tp.pp.Window(a[0], label, sim=True, image=BLANK, worker=th.FakeWorker(box))
    name = th.hv.find_object.to_english(label)[0]
    make = th.FakeWorker.run

    def run_named(self):
        while not self.stop_ev.wait(0.03):
            self.result = (list(self.names), [{"label": name, "score": 0.8, "box": list(self.box)}] if self.names else [])
    th.FakeWorker.run = run_named
    try:
        w = th.open_window()
    finally:
        th.hv.Window, tm.TableMap.load, th.FakeWorker.run = real, tables, make
    w.world = World(w, bag=None)
    w.set_place(tuple(CAM.to_pixel([place])[0]))
    w.plan()
    spin(0.1)
    assert w.path is not None, w.note
    plan = w.job_plan
    w.go()
    spin(until=lambda: w.mover.state == "move")
    w.world.on = 1
    tp.phase(w, "내려가는")
    w.world.width, w.world.top, w.world.floor = width, top, floor
    if floor is None:
        tp.phase(w, "들어")
    if floor is None:
        tip = w.planner.tip(w.mover.present)
        assert abs(tip[2] - w.planner.table_z - (tip_h or plan.height)) < 5 and np.linalg.norm(tip[:2] - plan.pick_xy) < 6, (tip, plan)
        w.world.held = True
        tp.phase(w, "놓을 곳")
        if moved:
            w.worker.box = (10, 10, 60, 60)
            tp.phase(w, "내려놓는")
            tp.wait(w, lambda: not w.mover.grip_hold)
            tip = w.planner.tip(w.mover.present)
            assert np.linalg.norm(tip[:2] - plan.place_tool) < 8, (tip, plan.place_tool)
            w.world.held = False
    tp.done(w)
    msg = w.mover.message
    w.world.on = 0
    th.finish(w)
    return msg, plan


def test_can():
    msg, p = run("캔", CAN_BOX, (200, 60), 65, 133)
    assert "완료" in msg and not p.wall and 60 < p.height < 100 and p.travel > 140, (msg, p.height, p.travel)


def test_can_height_unsure():
    """낮은 규격에 맞춰 내려가다 집게 몸통이 윗면에 닿으면, 밟은 것으로 보지 않고 거기서 잡는다."""
    s = pick.measure_round(BLANK, CAN_BOX, MAP, CAN)
    assert s.low_top == 104 and s.height == 133, (s.low_top, s.height)
    real, seen = pick._descend, []

    def descend(mv, pl, xy, jaw, height, pre_h=pick.PRE_H):
        h, touched = yield from real(mv, pl, xy, jaw, max(height, 93.0), pre_h)   # 실제 키 133mm: 93mm에서 닿는다
        seen.append((height, h))
        return h, touched or height < 93
    pick._descend = descend
    try:
        msg, p = run("캔", CAN_BOX, (200, 60), 65, 133, tip_h=93)
    finally:
        pick._descend = real
    assert "완료" in msg and seen[0][0] < 75 and seen[1][0] > 92, (msg, seen)   # 놓을 때도 그만큼 높게


def test_cup():
    msg, p = run("종이컵", CUP_BOX, (200, 60), 1, 77)
    assert "완료" in msg and p.wall and 40 < p.height < 60, (msg, p.height)  # 거의 다 닫혀도 놓친 것으로 보지 않는다


def test_cup_left_behind():
    msg, _ = run("종이컵", CUP_BOX, (200, 60), 1, 77, moved=False)
    assert "그대로" in msg, msg


def test_stepped_on_can():
    msg, _ = run("캔", CAN_BOX, (200, 60), 0, 133, floor=128)
    assert "밟은" in msg, msg


def test_high_align():
    """캔이 서 있으면 좌표를 맞추는 동안 집게 끝이 그 위로만 다닌다."""
    pl = motion.Planner(tm.TipReader(th.load_config(None), sim=True), tm.BASE_BOTTOM_MM, tm.ROLL_STRAIGHT)
    _, stops = aa.poses(pl, th.REST, high=True)
    low = min(pl.tip(a + (b - a) * s)[2] - pl.table_z for a, b in zip(stops, stops[1:]) for s in np.linspace(0, 1, 9))
    assert low > pick.MAX_TOP, low
    pl.r.close()


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"통과  {t.__name__}", flush=True)
    print(f"{len(tests)}/{len(tests)} 통과")
