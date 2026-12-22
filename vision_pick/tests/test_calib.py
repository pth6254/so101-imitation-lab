"""[로봇팔 캘리브레이션] 창 시험 (가상 로봇, 임시 폴더): python tests\\test_calib.py"""

import importlib.util
import os
import shutil
import tempfile
from pathlib import Path

import test_hover as th

import arm_calib as ac
import table_map as tm
from arm_reference import _wrap, reference_path
from il_hw import bus_args
from sim_serial import default_so101
from so101_common import JointCalibration, load_calibration, open_bus, read_motor_calibration, save_calibration, write_calibration

spin = th.spin
TMP = Path(tempfile.mkdtemp(prefix="so101_calib_"))
os.environ["SO101_CALIB_DIR"] = str(TMP)
CFG = th.load_config(None)
PATH = TMP / "follower" / f"{CFG.robot['follower_id']}.json"
# (한쪽 끝, 반대쪽 끝) 모터 본래 위치. 어깨는 0↔4095 경계를 넘는다
ENDS = {"shoulder_pan": (700, 3447), "shoulder_lift": (3000, 5542), "elbow_flex": (430, 2668), "wrist_flex": (1370, 3757), "gripper": (560, 2060)}
ROLL = 3400


def good(roll=ROLL):
    ids = {n: i + 1 for i, n in enumerate(ac.JOINT_NAMES)}
    s = ac.Sweep({**{n: a for n, (a, _) in ENDS.items()}, "wrist_roll": roll})
    s.hi.update({n: b for n, (_, b) in ENDS.items()})
    return s.result(ids)


def reset(calib=None):
    shutil.rmtree(TMP, ignore_errors=True)
    if calib:
        save_calibration(calib, PATH)
        save_calibration(calib, reference_path(PATH))


def arm(motor_calib=None):
    ms = default_so101(wiggle=False)
    bus = open_bus("sim", bus_args(), sim_motors=ms)
    if motor_calib:
        write_calibration(bus, motor_calib)
    return bus, dict(zip(ac.JOINT_NAMES, ms))


def window(bus):
    w = ac.Window(CFG, sim=True, bus=bus, save=True)
    w.show()
    spin(0.05)
    return w


def put(ms, n, v):
    ms[n].actual = v % 4096
    ms[n].update()


def move(ms, ends=ENDS, roll=ROLL):
    """손으로 가운데에서 한쪽 끝, 반대쪽 끝까지."""
    for n, (a, b) in ends.items():
        mid = (a + b) // 2
        for x, y in ((mid, a), (a, b)):
            for k in range(13):
                put(ms, n, x + (y - x) * k // 12)
                spin(0.03)
    put(ms, "wrist_roll", roll)
    spin(0.1)


def start(ms, button):
    for n, (a, b) in ENDS.items():
        put(ms, n, (a + b) // 2)
    button.click()


def power(w, bus):
    s = bus.ser
    keep, s.motors = s.motors, []
    spin(until=lambda: w.was_off)
    assert not w.done
    s.motors = keep
    spin(until=lambda: w.done)
    assert w.bus is None


def same(a, b, tol=6):
    for n in a:
        x, y = a[n], b[n]
        assert abs(_wrap(x.homing_offset - y.homing_offset)) <= tol and abs(x.range_min - y.range_min) <= tol and abs(x.range_max - y.range_max) <= tol, (n, x, y)


def test_new_arm():
    """다른 팔: 이전 팔과 상관없이 잰 값이 파일·기준값·모터에 저장된다."""
    other = {n: JointCalibration(c.id, 0, _wrap(c.homing_offset + 700) // 2, c.range_min, c.range_max) for n, c in good().items()}
    reset(other)
    bus, ms = arm()
    w = window(bus)
    start(ms, w.b_new)
    assert w.step == "move" and not w.remount.isVisible()
    spin(0.1)
    assert not w.b_save.isEnabled()                        # 아직 안 움직였다
    before = read_motor_calibration(bus, other)
    move(ms)
    assert w.b_save.isEnabled(), {n: w.state(n) for n in ac.MOVED}
    assert read_motor_calibration(bus, other) == before and load_calibration(PATH) == other   # 저장 전에는 아무것도 바뀌지 않는다
    w.b_save.click()
    assert w.step == "power", w.info.text()
    saved = load_calibration(PATH)
    same(saved, good())
    assert load_calibration(reference_path(PATH)) == saved == read_motor_calibration(bus, saved)
    assert list((PATH.parent / "backups").iterdir()) and list((reference_path(PATH).parent / "backups").iterdir())
    power(w, bus)


def test_no_file():
    reset()
    bus, ms = arm()
    w = window(bus)
    assert w.b_new.isVisible() and not w.b_same.isVisible() and not w.b_keep.isVisible()
    start(ms, w.b_new)
    move(ms)
    w.b_save.click()
    same(load_calibration(PATH), good())
    assert reference_path(PATH).exists()
    power(w, bus)


def test_short_warns():
    """덜 움직이면 다른 팔에서는 한 번 묻고, 같은 팔에서는 기준값이 바로잡는다."""
    short = {**ENDS, "elbow_flex": (430, 2668 - 450)}
    reset(good())
    bus, ms = arm(good())
    w = window(bus)
    start(ms, w.b_new)
    move(ms, short)
    w.b_save.click()
    assert w.step == "move" and "팔꿈치" in w.info.text() and load_calibration(PATH) == good(), w.info.text()
    w.close()
    assert not w.done and read_motor_calibration(bus, good()) == good()

    bus, ms = arm(good())
    w = window(bus)
    start(ms, w.b_same)
    move(ms, short)
    w.b_save.click()
    assert w.step == "power", w.info.text()
    same({n: c for n, c in load_calibration(PATH).items() if n != "gripper"}, good(), 0)
    w.close()


def test_same_arm():
    """기준과 맞지 않는 끝은 저장하지 않고, 뒤집힌 손목은 묻는다."""
    reset(good())
    bus, ms = arm(good())
    w = window(bus)
    start(ms, w.b_same)
    move(ms, {**ENDS, "elbow_flex": (430, 2668 + 200)}, ROLL + 2048)
    w.b_save.click()
    assert w.step == "move" and "팔꿈치" in w.info.text() and load_calibration(PATH) == good()
    w.close()

    for remount in (False, True):
        reset(good())
        bus, ms = arm(good())
        w = window(bus)
        start(ms, w.b_same)
        w.remount.setChecked(remount)
        move(ms, roll=ROLL + 600)
        w.b_save.click()
        if not remount:
            assert w.step == "move" and "손목 회전" in w.info.text()
            w.b_save.click()
        assert w.step == "power", w.info.text()
        want = good(ROLL + 600 if remount else ROLL)["wrist_roll"].homing_offset
        got = load_calibration(PATH)["wrist_roll"].homing_offset
        assert abs(_wrap(got - want)) < 4, (remount, got, want)
        assert load_calibration(reference_path(PATH))["wrist_roll"].homing_offset == got
        w.close()


def test_keep():
    reset(good())
    bus, ms = arm()
    w = window(bus)
    w.b_keep.click()
    assert w.step == "power" and read_motor_calibration(bus, good()) == good() and load_calibration(PATH) == good()
    power(w, bus)


def test_silent_motor():
    reset()
    bus, ms = arm()
    bus.ser.motors.pop(2)
    w = window(bus)
    w.b_new.click()
    assert w.step == "choose" and "팔꿈치(3번)" in w.info.text()
    w.close()


def test_reader_notices():
    """실제 로봇에서 켤 때: 파일이 없거나 모터 값이 다른 팔의 것이면 덮어쓰지 않고 캘리브레이션을 요청한다."""
    real, load = tm.open_bus, tm.load_calibration
    tm.load_calibration = load_calibration              # test_hover가 바꿔 둔 것을 되돌린다
    try:
        reset()
        try:
            tm.TipReader(CFG)
            raise AssertionError("파일이 없는데 열렸다")
        except tm.CalibrationNeeded:
            pass
        reset(good())
        far = {n: JointCalibration(c.id, 0, c.homing_offset // 2 + 50, c.range_min + 20, c.range_max - 20) for n, c in good().items()}
        bus, _ = arm(far)
        tm.open_bus = lambda *a, **k: bus
        try:
            tm.TipReader(CFG)
            raise AssertionError("다른 팔인데 열렸다")
        except tm.CalibrationNeeded as e:
            assert "바뀐 것 같습니다" in str(e)
        assert read_motor_calibration(bus, far) == far and not bus.ser.is_open
        bus, _ = arm({**good(), "elbow_flex": far["elbow_flex"]})     # 한 관절만 다르면 전처럼 파일 값을 쓴다
        tm.TipReader(CFG).close()
        assert read_motor_calibration(bus, good()) == good()
    finally:
        tm.open_bus, tm.load_calibration = real, load


def test_main_reopens():
    """05번: 버튼을 누르면 창이 닫히고, 캘리브레이션 뒤 다시 열린다. 중간에 닫으면 끝난다."""
    from PySide6.QtCore import QTimer
    s = importlib.util.spec_from_file_location("pp", th.VP / "05_pick_place.py")
    pp = importlib.util.module_from_spec(s)
    s.loader.exec_module(pp)
    os.environ["SO101_CALIB_DIR"] = str(Path(__file__).resolve().parent / "calibration")
    opened, calls = [], []

    def make(cfg, text, sim, image, **kw):
        kw.pop("record", None)
        w = Real(cfg, text, sim, th.np.zeros((480, 640, 3), th.np.uint8), worker=th.FakeWorker(None), **kw)
        opened.append(w)
        QTimer.singleShot(300, w.b_calib.click if len(opened) < 3 else w.close)
        w.input.setText("캔")
        return w

    def calibrate(app, cfg, why, sim):
        assert opened[-1].reader is None and opened[-1].recorder is None   # 포트를 놓은 뒤에 연다
        calls.append(why)
        return True
    Real, pp.Window, pp.calibrate, argv = pp.Window, make, calibrate, pp.sys.argv
    pp.sys.argv = ["05", "--sim"]
    try:
        pp.main()
    except SystemExit as e:
        assert e.code == 0
    finally:
        pp.sys.argv = argv
        os.environ["SO101_CALIB_DIR"] = str(TMP)
    assert len(opened) == 3 and calls == ["", ""] and opened[2].input.text() == "캔"


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    try:
        for t in tests:
            t()
            print(f"통과  {t.__name__}", flush=True)
        print(f"{len(tests)}/{len(tests)} 통과")
    finally:
        shutil.rmtree(TMP, ignore_errors=True)
