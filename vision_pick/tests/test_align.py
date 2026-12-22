"""좌표 자동 맞추기 시험 (가상 로봇 + 가상 카메라): python tests\\test_align.py"""

import tempfile
from pathlib import Path

import test_pick as tp  # 가상 로봇 준비와 도우미를 같이 쓴다
import numpy as np

import auto_align as aa
import motion
import table_map as tm

th, spin = tp.th, tp.spin
TMP = tempfile.TemporaryDirectory()
aa.AUTO_FILE = Path(TMP.name) / "auto_map.json"
th.hv.beep = lambda *a: None
aa.LEG = 30.0  # 시험은 빠르게

IMG = tp.IMG.copy()
IMG[:120, 20:170] = (30, 90, 200)  # 파란 받침대
VIEW = np.array([1.907, 2.235, -0.290, -107.5, -127.3, 603.3])  # 시연 때의 실제 카메라 자리
PX = np.array([(u, v) for u in (120, 300, 480) for v in (150, 280, 410)], float)


def look(pos, yaw=0.0):
    """pos에서 책상의 작업하는 곳을 보는 카메라."""
    pos = np.asarray(pos, float)
    z = np.array([195, 110, 0]) - pos
    z /= np.linalg.norm(z)
    a = np.radians(yaw)
    old = tm.Camera(VIEW).rot
    x = np.cos(a) * old[0] + np.sin(a) * old[1]
    x -= z * (x @ z)
    x /= np.linalg.norm(x)
    r = np.array([x, np.cross(z, x), z])
    return np.r_[aa.Rotation.from_matrix(r).as_rotvec(), -r @ pos]


def observe(pl, cam, joint=0.2, wild=0.2, seed=0):
    """팔에 붙은 점들이 카메라에 보이는 위치. joint: 모터 값 오차(도), wild: 엉뚱하게 움직이는 점의 비율."""
    rng = np.random.default_rng(seed)
    keep, aa.LEG = aa.LEG, 11.0
    raws = aa.poses(pl, th.REST)[1]
    aa.LEG = keep
    true, c = aa.link_poses(pl, raws), tm.Camera(cam)
    tracks = []
    while len(tracks) < 150:
        j, p = rng.integers(1, 5), rng.uniform(-35, 35, 3)
        world = true.rot[:, j] @ p + true.pos[:, j]
        q = world @ c.rot.T + c.pose[3:]
        uv = tm.LENS.project(q[:, :2] / q[:, 2:]) + rng.normal(0, 0.5, (len(raws), 2))
        if rng.random() < wild:
            uv += np.cumsum(rng.normal(0, 8, uv.shape), 0)  # 전선처럼 따로 움직이는 점
        k0 = rng.integers(0, len(raws) - 4)
        k = np.arange(k0, min(len(raws), k0 + rng.integers(4, 9)))
        k = k[((uv[k] > 8) & (uv[k] < [632, 472])).all(1)]
        if len(k) >= 4 and np.ptp(uv[k], axis=0).max() > 25:
            tracks.append(np.c_[k, uv[k]])
    noisy = [q + np.r_[rng.normal(0, joint, 4), 0, 0] * tm.RAW_PER_DEG for q in raws]
    return aa.link_poses(pl, noisy), tracks


def planner():
    return motion.Planner(tm.TipReader(th.load_config(None), sim=True), tm.BASE_BOTTOM_MM, tm.ROLL_STRAIGHT)


def test_poses_are_safe():
    pl = planner()
    rise, stops = aa.poses(pl, th.REST)
    path = [rise[-1], *stops, rise[-1]]
    assert min(pl.lowest(a + (b - a) * s) for a, b in zip(path, path[1:]) for s in np.linspace(0, 1, 9)) > motion.CLEAR - 1
    assert all(q[5] == th.REST[5] for q in stops)
    pl.r.close()


def test_solve():
    """지난번 자리에서 출발해, 카메라를 여러 곳으로 옮기고 돌려도 찾는다."""
    pl, p = planner(), tm.Camera(VIEW).position()
    for i, cam in enumerate((VIEW, look(p + [60, 0, 0]), look(p + [-40, 80, 80], 25), look(p + [0, -60, -60], 90), look(p, 180))):
        got, err, n = aa.solve_camera(*observe(pl, cam, seed=i), VIEW)
        miss = np.linalg.norm(got.to_robot(PX) - tm.Camera(cam).to_robot(PX), axis=1)
        print(f"   자리 {i}: 점 {n}개, 추정 {err:.1f}mm, 실제 평균 {miss.mean():.1f} 최대 {miss.max():.1f}mm", flush=True)
        assert miss.max() < 8, miss
        m = aa.make_map(got, (640, 480), err, tm.ROLL_STRAIGHT)
        assert np.allclose(m.to_pixel(m.to_robot((300, 300))), (300, 300), atol=0.1)
        m.save(aa.AUTO_FILE, keep_old=False)
    pl.r.close()


def test_reject():
    """카메라가 중간에 움직였거나 팔이 안 보이면 결과를 내지 않는다."""
    pl = planner()
    poses, tracks = observe(pl, VIEW)
    moved = [np.c_[t[:, 0], t[:, 1:] + np.where(t[:, :1] > 12, 60, 0)] for t in tracks]
    rng = np.random.default_rng(0)
    noise = [np.c_[t[:, 0], rng.uniform(50, 430, (len(t), 2))] for t in tracks]
    for bad in (tracks[:10], noise, moved):
        try:
            cam, err, n = aa.solve_camera(poses, bad, VIEW)
        except aa.AlignError:
            continue
        miss = np.linalg.norm(cam.to_robot(PX) - tm.Camera(VIEW).to_robot(PX), axis=1).max()
        raise AssertionError(f"틀린 입력을 받아들임: 추정 {err:.1f}mm, 점 {n}개, 실제 {miss:.0f}mm")
    pl.r.close()


# --- 창 ---------------------------------------------------------------------------
def open_window(cam=VIEW):
    """카메라 계산만 흉내 내고 (cam을 돌려줌) 나머지는 실제 코드 그대로."""
    th.hv.COUNTDOWN = 1
    aa.Tracker.compute = lambda self: (tm.Camera(cam), 2.0, len(self.raws) * 10)
    real, tables = th.hv.Window, tm.TableMap.load
    tm.TableMap.load = classmethod(lambda cls, path=None: (_ for _ in ()).throw(SystemExit("02번 결과 없이도 켜져야 한다")))
    if aa.AUTO_FILE.exists():
        aa.AUTO_FILE.unlink()
    th.hv.Window = lambda *a, **k: tp.pp.Window(a[0], a[1], sim=True, image=IMG, worker=th.FakeWorker(tp.BOX), manual=False)
    try:
        w = th.open_window()
    finally:
        th.hv.Window, tm.TableMap.load = real, tables
    w.frame = lambda: IMG.copy()  # 매번 새 화면이 온 것처럼
    return w


def aligned(w):
    spin(until=lambda: w.tracker is not None, timeout=8)
    spin(until=lambda: w.tracker is None, timeout=90)


def test_launch():
    """켜면 세고 나서 스스로 맞추고, 처음 자세로 돌아오고, 이어서 쓸 수 있다."""
    w = open_window()
    assert w.map is None and w.count_to and "초 뒤" in w.note and w.mover.state == "off" and not w.low
    assert not w.b_plan.isEnabled() and not w.b_free.isEnabled()
    aligned(w)
    assert tp.LOGS[-1][3]["job"] == "좌표 맞추기" and len(tp.LOGS[-1][0]) > 20  # 멈춘 원인을 볼 수 있게 기록을 남긴다
    assert w.map is not None and "맞췄습니다" in w.note and w.mover.state == "hold", w.note
    assert np.abs(w.mover.goal - th.REST).max() < 5 and aa.AUTO_FILE.exists()
    assert np.allclose(w.map.to_robot((300, 300)), tm.Camera(VIEW).to_robot((300, 300))[0])
    spin(0.4)
    w.set_place((300, 200))
    w.plan()
    assert w.path is not None, w.note
    th.finish(w)


def test_waits_for_model():
    """모델을 불러오는 동안에는 알리기만 하고 움직이지 않는다. 다 불러온 뒤에도 몇 초는 센다."""
    make = th.FakeWorker.__init__

    def slow(self, box):
        make(self, box)
        self.ready = False
    th.FakeWorker.__init__ = slow
    try:
        w = open_window()
    finally:
        th.FakeWorker.__init__ = make
    spin(2.0)
    assert w.count_to and "불러오는 중" in w.status.text() and "팔이 스스로" in w.status.text(), w.status.text()
    assert w.mover.state == "off" and not w.low
    w.worker.ready = True
    spin(1.5)
    assert w.mover.state == "off" and "초 뒤" in w.note, w.note
    aligned(w)
    assert w.map is not None, w.note
    th.finish(w)


def test_cancel_and_button():
    w = open_window()
    w.stop()  # 세는 동안 Esc
    spin(1.5)
    assert w.mover.state == "off" and not w.low and w.map is None and "취소" in w.note, w.note
    w.b_align.click()
    spin(until=lambda: w.mover.state == "move")
    spin(until=lambda: "(3/" in w.mover.phase, timeout=40)
    w.stop()  # 맞추는 중 Esc: 그 자리에 멈추고, 결과는 쓰지 않는다
    spin(until=lambda: w.tracker is None)
    assert w.mover.state == "hold" and w.map is None and "맞추지 못했습니다" in w.note, w.note
    spin(0.1)
    w.b_align.click()  # 멈춘 곳에서 다시 해도 맨 처음 자세로 돌아간다
    aligned(w)
    assert w.map is not None and np.abs(w.mover.goal - th.REST).max() < 5
    th.finish(w)


def test_moved_while_running():
    """맞춘 뒤 카메라가 움직였으면 ①을 눌렀을 때 먼저 다시 맞추고 계산까지 이어서 한다."""
    w = open_window()
    aligned(w)
    spin(0.4)
    w.set_place((300, 200))
    old = w.map
    old.moved_px = lambda rgb: 90.0
    w.plan()
    assert w.path is None and w.count_to
    aligned(w)
    assert w.map is not old
    spin(until=lambda: w.path is not None or w.resume is None, timeout=12)
    assert w.path is not None, w.note
    w.path = None
    w.mover.grip_hold = True  # 물체를 잡고 있으면 하지 않는다
    w.align()
    assert w.tracker is None and "잡고" in w.note
    w.mover.grip_hold = False
    th.finish(w)


def test_solver_fails():
    w = open_window()

    def bad(self):
        raise aa.AlignError("시험용 실패")
    aa.Tracker.compute = bad
    aligned(w)
    assert w.map is None and "시험용 실패" in w.note and w.mover.state == "hold", w.note
    assert np.abs(w.mover.goal - th.REST).max() < 5  # 실패해도 처음 자세로 돌아온다
    spin(0.1)
    assert w.b_align.isEnabled() and w.b_free.isEnabled()
    th.finish(w)


def test_arm_not_in_view():
    """로봇이 안 보이면 알리고, 팔을 움직이지 않는다. 다시 보이면 알리고, 버튼을 한 번 더 누르면 그대로 한다."""
    keep = IMG.copy()
    IMG[:] = tp.IMG
    try:
        w = open_window()
        spin(3)
        assert w.mover.state == "off" and not w.low and w.tracker is None and w.count_to is None
        assert "로봇팔이 안 보입니다" in w.status.text(), w.status.text()
        IMG[:] = keep
        spin(1)
        assert "로봇팔이 보입니다" in w.status.text() and w.mover.state == "off", w.status.text()
        w.say("")
        IMG[:] = tp.IMG
        spin(2)
        assert "로봇팔이 안 보입니다" in w.status.text(), w.status.text()   # 가만히 있을 때도 알린다
        w.b_align.click()
        spin(1)
        assert w.count_to is None and w.no_base and w.mover.state == "off"
        w.b_align.click()
        spin(until=lambda: w.mover.state == "move", timeout=8)
        assert w.mover.state == "move"
        aligned(w)
        assert w.map is not None, w.note
        th.finish(w)
    finally:
        IMG[:] = keep


def test_base_too_far_right():
    """받침대가 보여도 왼쪽 위에 있지 않으면 시작하기 전에 알린다."""
    keep = IMG.copy()
    try:
        w = open_window()
        spin(0.5)
        assert w.count_to and "벗어날 수" not in w.status.text(), w.status.text()
        w.stop()
        IMG[:] = tp.IMG
        IMG[:60, 250:400] = (30, 90, 200)
        spin(1)
        w.b_align.click()
        spin(0.5)
        assert w.count_to and "벗어날 수" in w.status.text(), w.status.text()
        w.stop()
        th.finish(w)
    finally:
        IMG[:] = keep


def test_empty_name():
    """찾을 물체를 비운 채 켜도 좌표는 맞추고, 적으라고 알린다. 적으면 이어서 쓴다."""
    w = open_window()
    w.input.setText("")
    w.apply()
    assert w.worker.names == [] and w.note == ""
    aligned(w)
    assert w.map is not None and "맞췄습니다" in w.note, w.note
    w.say("")
    spin(0.2)
    w.mover.message = ""
    spin(0.2)
    assert "적고 [찾기]" in w.status.text(), w.status.text()
    w.set_place((300, 200))
    w.plan()
    assert w.path is None and "적고 [찾기]" in w.note, w.note
    w.input.setText("과자 봉지")
    w.apply()
    spin(0.4)
    w.plan()
    assert w.path is not None, w.note
    th.finish(w)


def test_why_failed():
    """실패한 이유: 팔이 화면 밖(어느 쪽인지) / 카메라가 움직임 / 모름."""
    rng = np.random.default_rng(0)
    bg = aa.cv2.GaussianBlur(rng.integers(0, 255, (480, 640), np.uint8), (0, 0), 3)
    bg = aa.cv2.normalize(bg, None, 0, 255, aa.cv2.NORM_MINMAX)
    shots = [bg] * 16
    pts = lambda ks: [np.array([(k, 560 + k, 60 + k) for k in ks], float) for _ in range(30)]
    text = aa.why_failed(shots, pts(range(6)))
    assert "벗어났습니다" in text and "오른쪽 위" in text and "10번" in text, text
    assert aa.why_failed(shots, pts(range(16))) == ""
    assert "카메라가 움직였습니다" in aa.why_failed([bg] * 8 + [np.roll(bg, 12, 1)] * 8, pts(range(16)))


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"통과  {t.__name__}", flush=True)
    print(f"{len(tests)}/{len(tests)} 통과")
