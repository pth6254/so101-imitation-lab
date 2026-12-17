"""[그리퍼 다시 재기] 시험 (가상 로봇): python tests\\test_grip.py"""

import test_pick as tp
import numpy as np

import grip_range
from feetech_bus import FeetechError
from motion import GRIP

th, spin = tp.th, tp.spin


def open_window(shut=0, wide=0):
    """shut, wide: 집게가 전보다 덜 닫히고 더 열리는 양 (raw)."""
    w = tp.open_window(bag=None)
    ms = w.reader.bus.ser.motors
    m = list(ms.values() if isinstance(ms, dict) else ms)[5]
    m.mech_min, m.mech_max = m.mech_min + shut, m.mech_max + wide
    w.motor, w.old, w.limit = m, w.reader.cal["gripper"], w.reader.bus.read(6, "Torque_Limit")
    grip_range.write_calibration(w.reader.bus, {"gripper": w.old})  # 실제 로봇은 켤 때 쓴다
    return w


def start(w, text):
    spin(0.1)
    assert w.b_grip.isEnabled() and w.b_grip.isVisible()
    w.regrip()
    tp.phase(w, text)


def restored(w, cal):
    """모터의 기준과 힘 제한이 cal로 되어 있고, 그리퍼가 지금 자리를 유지하는가."""
    b, g = w.reader.bus, w.reader.cal["gripper"]
    assert g == cal and not w.mover.grip_free
    assert (b.read(6, "Homing_Offset"), b.read(6, "Min_Position_Limit"), b.read(6, "Max_Position_Limit")) == (g.homing_offset, g.range_min, g.range_max)
    assert b.read(6, "Torque_Limit") == w.limit


def test_measure():
    for shut, wide in ((0, 0), (30, 0), (-150, 200)):  # 그대로, 테이프를 붙임, 더 크게 움직이는 집게
        w = open_window(shut, wide)
        low = w.planner.tip(w.mover.present)[2]
        real = w.mover.present[GRIP] + w.old.homing_offset
        start(w, "닫는 중")
        assert w.planner.tip(w.mover.present)[2] > low + 20 and w.reader.bus.read(6, "Torque_Limit") == 200
        assert not w.b_grip.isEnabled() and not w.b_plan.isEnabled()
        tp.done(w)
        g = w.reader.cal["gripper"]
        assert "저장했습니다" in w.mover.message, w.mover.message
        restored(w, g)
        ends = g.range_min + g.homing_offset, g.range_max + g.homing_offset
        assert np.abs(np.array(ends) - [w.motor.mech_min + 8, w.motor.mech_max - 8]).max() < 8, (ends, w.motor.mech_min, w.motor.mech_max)
        assert abs((g.range_min + g.range_max) / 2 - 2047) < 3
        assert w.job_planner.r.cal["gripper"] == g and w.planner.r.cal["gripper"] == g  # 계산하는 쪽도 새 값
        assert np.abs((w.mover.present - th.REST))[:5].max() < 12
        assert abs(w.mover.present[GRIP] + g.homing_offset - max(real, ends[0])) < 12   # 집게도 처음 벌어진 만큼
        w.set_place(tp.PLACE)                        # 이어서 바로 쓸 수 있다
        spin(0.4)
        w.plan()
        assert w.path is not None, w.note
        th.finish(w)


def test_object_between():
    w = open_window(shut=300)  # 집게 사이에 물건이 있어 덜 닫힘
    start(w, "여는 중")
    tp.done(w)
    assert "좁게" in w.mover.message and w.mover.state == "hold", w.mover.message
    restored(w, w.old)
    w.back()
    spin(until=lambda: w.mover.state == "move")
    tp.done(w)
    assert np.abs(w.mover.present - th.REST)[:5].max() < 12
    th.finish(w)


def test_stop():
    for text in ("들어 올리는", "닫는 중", "여는 중"):
        w = open_window()
        start(w, text)
        spin(0.3)
        w.stop()
        spin(until=lambda: w.mover.state == "hold")
        restored(w, w.old)
        a = w.mover.present.copy()
        spin(0.4)
        assert np.abs(w.mover.present - a).max() < 12 and w.reader.torque_on()  # 멈춘 뒤 튀지 않는다
        w.regrip()                                   # 다시 할 수 있다
        tp.phase(w, "닫는 중")
        tp.done(w)
        assert "저장했습니다" in w.mover.message, w.mover.message
        th.finish(w)
        assert w.reader is None


def test_bus_error():
    w = open_window()
    start(w, "닫는 중")
    real, n = w.reader.bus.write_and_verify, []

    def flaky(*a):                                   # 새 값을 쓰는 순간 한 번 끊김
        n.append(a)
        if len(n) == 1:
            raise FeetechError("시험")
        return real(*a)
    w.reader.bus.write_and_verify = flaky
    tp.done(w)
    assert "통신" in w.mover.message and n, w.mover.message
    restored(w, w.old)
    w.reader.bus.write_and_verify = real
    th.finish(w)


def test_close_while_measuring():
    w = open_window()
    start(w, "닫는 중")
    bus, limit = w.reader.bus, w.limit
    w.mover.shutdown()                               # 프로그램이 끝나는 경우: 되돌리고 힘도 푼다
    assert not w.reader.torque_on() and bus.read(6, "Torque_Limit") == limit
    assert bus.read(6, "Homing_Offset") == w.old.homing_offset
    w.close()


def test_stale():
    """그리퍼를 재지 않은 상태로 켜면 잡기를 막고 버튼을 안내한다."""
    w = open_window()
    w.reader.grip_stale = True
    w.set_place(tp.PLACE)
    w.plan()
    assert w.path is None and "다시 재기" in w.note
    start(w, "닫는 중")
    tp.done(w)
    w.plan()
    assert not w.reader.grip_stale and w.path is not None, w.note
    w.mover.grip_hold = True
    w.regrip()
    assert "잡고" in w.note and w.mover.state == "hold"
    w.mover.grip_hold = False
    th.finish(w)


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"통과  {t.__name__}", flush=True)
    print(f"{len(tests)}/{len(tests)} 통과")
