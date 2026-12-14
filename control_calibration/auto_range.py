"""
손으로 움직이기 힘든 관절(팔로워 그리퍼)의 가동 범위를 모터로 자동 측정

04_calibrate.py(팔로워 그리퍼 기본 자동)와 09_auto_range.py가 같이 쓴다.

동작
  1. 위치 제한을 0~4095로 풀고 힘(Torque_Limit)을 낮게 제한한 뒤 토크 ON (현재 위치를 목표로 먼저 써서 튐 방지)
  2. 한쪽으로 목표를 조금씩 옮긴다. 목표를 따라오지 못하고 멈추면 = 기계적 끝 → 기록하고 반대쪽으로
  3. 두 끝 사이 가운데로 돌아와 토크 OFF, 힘 제한을 원래 값으로 복구 (예외가 나도 finally에서)
"""

from __future__ import annotations

import time

from feetech_bus import FeetechError

DT = 0.02
LAG_STALL = 45          # 목표와 실제의 차이가 이보다 크면 '밀리는 중'
STALL_TIME = 0.35       # 이 시간 동안 거의 안 움직이면 끝에 닿은 것
MOVE_EPS = 3
MAX_TEMP = 60
DEFAULT_TORQUE = 200    # 0~1000 → 20%
DEFAULT_SPEED = 300     # raw/초 ≈ 26도/초
DEFAULT_TRAVEL = 1800   # 시작 위치에서 한쪽으로 최대 이동량 (raw)


class AutoRangeError(RuntimeError):
    pass


def _sweep(bus, mid, start, direction, speed, max_travel):
    step = max(1, int(round(speed * DT)))
    goal = float(start)
    last_pos, t_still = start, None
    while True:
        goal += direction * step
        if abs(goal - start) > max_travel or not 60 <= goal <= 4035:
            return bus.read(mid, "Present_Position"), False
        bus.write(mid, "Goal_Position", int(round(goal)), ack=False)
        time.sleep(DT)
        pos = bus.read(mid, "Present_Position")
        lag = abs(goal - pos)
        now = time.perf_counter()
        if abs(pos - last_pos) > MOVE_EPS:
            last_pos, t_still = pos, None
        elif lag > LAG_STALL:
            t_still = t_still or now
            if now - t_still >= STALL_TIME:
                bus.write(mid, "Goal_Position", pos)  # 더 밀지 않게 목표를 현재 위치로
                return pos, True
        if lag > LAG_STALL * 3:
            goal = pos + direction * LAG_STALL * 3  # 목표가 너무 앞서가지 않게
        if bus.read(mid, "Present_Temperature") >= MAX_TEMP:
            raise AutoRangeError("모터 온도가 높아 중단했습니다.")


def _goto(bus, mid, target, speed):
    step = max(1, int(round(speed * DT)))
    g = bus.read(mid, "Present_Position")
    while g != target:
        g = min(g + step, target) if target > g else max(g - step, target)
        bus.write(mid, "Goal_Position", g, ack=False)
        time.sleep(DT)
    time.sleep(0.3)


def measure_range(bus, mid: int, torque: int = DEFAULT_TORQUE, speed: float = DEFAULT_SPEED,
                  max_travel: int = DEFAULT_TRAVEL, log=print) -> tuple[int, int]:
    """현재 homing_offset 기준으로 (min, max) raw를 측정해 돌려준다. 끝을 못 찾으면 AutoRangeError.
    호출 뒤 모터의 Min/Max_Position_Limit은 0~4095로 남는다 (호출한 쪽이 결과를 써야 함)."""
    if not 50 <= torque <= 500:
        raise ValueError("torque는 50~500")
    old_limit = bus.read(mid, "Torque_Limit")
    try:
        bus.disable_torque([mid])
        bus.write(mid, "Operating_Mode", 0)
        bus.write_and_verify(mid, "Min_Position_Limit", 0)
        bus.write_and_verify(mid, "Max_Position_Limit", 4095)
        bus.write(mid, "Torque_Limit", torque)
        start = bus.read(mid, "Present_Position")
        bus.write(mid, "Goal_Position", start)
        bus.enable_torque([mid])
        log(f"    자동 측정: 힘 {torque / 10:.0f}%, 시작 위치 {start}")
        hi, hit_hi = _sweep(bus, mid, start, +1, speed, max_travel)
        log(f"    + 방향 끝: {hi}" + ("" if hit_hi else " (끝에 닿지 않음)"))
        lo, hit_lo = _sweep(bus, mid, hi, -1, speed, max_travel * 2)
        log(f"    - 방향 끝: {lo}" + ("" if hit_lo else " (끝에 닿지 않음)"))
        _goto(bus, mid, (lo + hi) // 2, speed)
    finally:
        try:
            bus.disable_torque([mid])
            bus.write(mid, "Torque_Limit", old_limit)
        except FeetechError as e:
            log(f"    [주의] 토크를 끄지 못했습니다: {e}. 전원을 직접 끄세요.")
    if not (hit_hi and hit_lo):
        raise AutoRangeError("한쪽 끝을 찾지 못했습니다 (관절이 걸렸거나 이동 한도 초과).")
    return lo, hi
