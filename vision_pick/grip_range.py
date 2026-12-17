"""
그리퍼가 닫히고 열리는 끝을 모터로 잰다 (05_pick_place.py의 [그리퍼 다시 재기]).
집게에 테이프를 붙이거나 집게를 바꾼 뒤 쓴다. control_calibration/04_calibrate.py가 재는 방법과 같지만,
팔을 먼저 들어 올리고, 다른 관절은 자세를 유지한 채 그리퍼만 약한 힘으로 움직인다.
중간에 멈추거나 실패하면 이전 값으로 되돌린다.
"""

from __future__ import annotations

import time
from dataclasses import replace

from motion import GRIP, Mover, PlanError  # 먼저 불러와야 아래 경로가 잡힌다
from arm_reference import _wrap
from auto_range import DEFAULT_SPEED, DEFAULT_TORQUE, LAG_STALL, MOVE_EPS, STALL_TIME
from feetech_bus import FeetechError
from so101_common import HALF_TURN, MAX_RES, load_calibration, save_calibration, write_calibration

MARGIN = 8              # 끝에 계속 눌리지 않게 안쪽으로 줄이는 양 (raw)
SPAN = (700, 2300)      # 그리퍼의 정상 범위 폭 (raw)
LESS = 115              # 전보다 이만큼(약 10도) 좁으면 물건을 물었거나 걸린 것으로 본다
EDGE = (60, 4035)


def _sweep(mv: Mover, way: int):
    """멈출 때까지 한쪽으로. 멈춘 위치를 돌려준다."""
    last, still = mv.present[GRIP], None
    goal = last
    while EDGE[0] < goal < EDGE[1]:
        goal += way * DEFAULT_SPEED / mv.HZ
        now = mv.present[GRIP]
        goal = min(goal, now + LAG_STALL * 3) if way > 0 else max(goal, now - LAG_STALL * 3)  # 너무 앞서가지 않게
        mv.goal[GRIP] = goal
        yield
        now, t = mv.present[GRIP], time.monotonic()
        if abs(now - last) > MOVE_EPS:
            last, still = now, None
        elif abs(goal - now) > LAG_STALL:
            still = still or t
            if t - still >= STALL_TIME:
                mv.goal[GRIP] = now
                return now
    raise PlanError("그리퍼의 끝을 찾지 못했습니다. 이전 값을 그대로 씁니다. 그리퍼가 헛도는지 확인하세요.")


def measure_job(mv: Mover, rise, home, stale: bool = False):
    """들어 올리기(rise) → 닫히는 끝과 열리는 끝 재기 → 저장 → 처음 자세(home). home의 그리퍼 값도 새 기준으로 바꾼다."""
    for q in rise[1:]:
        mv.phase = "그리퍼 재기: 팔을 들어 올리는 중"
        yield from mv.glide(q)
    bus, cal = mv.r.bus, mv.r.cal
    old = cal["gripper"]
    gid, new, limit = old.id, None, None

    def use(c):
        """그리퍼의 힘을 잠깐 풀고 기준을 c로 바꾼 뒤, 지금 자리에서 다시 힘을 준다."""
        write_calibration(bus, {"gripper": c}, verify=True)
        mv.present = mv.r.raw()
        mv.goal[GRIP] = mv.present[GRIP]
        bus.write(gid, "Goal_Position", int(mv.present[GRIP]))

    try:
        try:
            limit = bus.read(gid, "Torque_Limit")
            # 어디서 시작해도 0↔4095 경계를 넘지 않게 지금 자리를 가운데로
            off = max(-HALF_TURN, _wrap(old.homing_offset + int(mv.present[GRIP]) - HALF_TURN))
            mv.grip_free = True
            use(replace(old, homing_offset=off, range_min=0, range_max=MAX_RES))
            bus.write(gid, "Torque_Limit", DEFAULT_TORQUE)
            bus.enable_torque([gid])
            mv.phase = "그리퍼 재기: 닫는 중. 집게 주변에 손을 두지 마세요"
            lo = int((yield from _sweep(mv, -1)))
            mv.phase = "그리퍼 재기: 여는 중. 집게 주변에 손을 두지 마세요"
            hi = int((yield from _sweep(mv, +1)))
            span, was = hi - lo - 2 * MARGIN, old.range_max - old.range_min
            if not SPAN[0] <= span <= SPAN[1]:
                raise PlanError(f"그리퍼가 {span * 360 / 4096:.0f}도만 움직였습니다. 걸린 것이 없는지 보고 다시 하세요. 이전 값을 그대로 씁니다.")
            if not stale and span < was - LESS:
                raise PlanError(f"그리퍼 범위가 전보다 {(was - span) * 360 / 4096:.0f}도 좁게 재졌습니다. 집게 사이에 물건이 없는지 보고 "
                                "다시 하세요. 이전 값을 그대로 씁니다.")
            mid = (lo + hi) // 2
            fit = replace(old, homing_offset=max(-HALF_TURN, _wrap(off + mid - HALF_TURN)),
                          range_min=lo + MARGIN - mid + HALF_TURN, range_max=hi - MARGIN - mid + HALF_TURN)
            use(fit)
            if not mv.r.sim:                      # 파일의 다른 관절은 그대로
                save_calibration({**load_calibration(mv.r.path), "gripper": fit}, mv.r.path)
            home[GRIP] = min(fit.range_max, max(fit.range_min, HALF_TURN + _wrap(
                home[GRIP] + old.homing_offset - fit.homing_offset - HALF_TURN)))
            cal["gripper"] = new = fit            # 계산하는 쪽들이 모두 이 사전을 같이 쓴다
            mv.r.grip_stale = False
        except FeetechError as e:
            raise PlanError(f"모터와 통신하지 못해 그리퍼를 재지 못했습니다. 이전 값을 그대로 씁니다. ({e})") from None
        except OSError as e:
            raise PlanError(f"그리퍼 값을 저장하지 못했습니다. 이전 값을 그대로 씁니다. ({e})") from None
    finally:
        for _ in range(5):                        # 정지(Esc)로 끝나도 여기를 지난다
            try:
                if new is None:
                    use(old)
                if limit is not None:
                    bus.write(gid, "Torque_Limit", limit)
                mv.grip_free = False
                bus.enable_torque([gid])
                break
            except FeetechError:
                time.sleep(0.02)
    mv.phase = "그리퍼 재기: 처음 자세로 돌아가는 중"
    yield from mv.glide(rise[-1], grip=home[GRIP])
    yield from mv.glide(home)
    deg = (new.range_max - new.range_min) * 360 / 4096
    return f"그리퍼를 다시 재서 저장했습니다 (움직이는 범위 {deg:.0f}도). 완료했습니다. 이어서 하세요."
