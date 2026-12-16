"""
잡아서 내려놓기의 계산과 동작 순서 (05_pick_place.py가 사용).

  measure         화면에서 물체의 중심·방향·폭을 잰다 (mm)
  make_plan       잡을 자세와 내려놓을 자세를 모두 미리 계산하고 검사한다. 하나라도 안 되면 PlanError
  pick_and_place  Mover가 한 주기씩 진행하는 동작 순서
  go_home         어디서 멈췄든 똑바로 들어 올린 뒤 처음 자세로

높이·집게 값은 data/so101_snack_pick의 시연 10개에서 쟀다:
집게 끝 높이 6~29mm (중간 18), 벌린 정도 90% 안팎, 봉지를 문 정도 51~68%, 조이는 명령은 문 곳보다 약 50% 안쪽.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from motion import AXIS_X, CLEAR, GRIP, TRAVEL, Planner, PlanError

PICK_H = 12.0        # 잡을 때 집게 끝 높이 (책상 위 mm)
MAX_PICK_H = 22.0    # 이보다 높은 곳에서 닿으면 물체 위를 누른 것이므로 닫지 않는다
PLACE_H = 18.0       # 놓을 때
PRE_H = 70.0         # 여기서 멈춰 처짐을 재고, 조금씩 내려간다
STEP = 6.0           # 내려가는 간격 (mm)
SINK = 9.0           # 내려가는 동안 처짐이 이만큼 늘면 물체를 밟은 것 (mm. 실제 기록: 정상 최대 6, 밟았을 때 21)
TOUCH = 12.0         # 목표를 이만큼 더 낮춰도 안 내려가면 무언가에 닿은 것 (mm)
OPEN_MM = 80.0       # 다 벌렸을 때 두 집게 사이 (mm, 시연에서 봉지 폭과 비교해 어림)
OPEN, SQUEEZE, EMPTY = 98.0, 45.0, 25.0   # 집게: 벌림 / 문 곳보다 더 조이는 양 / 이보다 닫히면 빈손 (%)
WIDTH = (20.0, 68.0)                      # 잡을 수 있는 물체 폭 (mm)
MIN_R = 100.0                             # 회전축에서 이보다 가까우면 받침대와 부딪힐 수 있다 (mm)


@dataclass
class Shape:
    center: np.ndarray   # mm
    short: np.ndarray    # 짧은 쪽 방향 (단위 벡터)
    width: float         # 짧은 쪽 길이 (mm)
    length: float
    corners: np.ndarray  # 화면 픽셀 4개


@dataclass
class Plan:
    start: np.ndarray
    rise: list            # 시작 자세에서 들어 올리기까지
    above: np.ndarray     # 물체 위 (이동 높이)
    pre: np.ndarray       # 물체 바로 위
    pick_xy: np.ndarray
    jaw: np.ndarray
    over: np.ndarray      # 놓을 곳 위
    pre_place: np.ndarray
    place_xy: np.ndarray
    place_jaw: np.ndarray
    up: np.ndarray


def pct(pl: Planner, v: float) -> float:
    c = pl.r.cal["gripper"]
    return c.range_min + v / 100 * (c.range_max - c.range_min)


def to_pct(pl: Planner, raw: float) -> float:
    c = pl.r.cal["gripper"]
    return (raw - c.range_min) / (c.range_max - c.range_min) * 100


def measure(rgb, box, table) -> Shape:
    """네모 안에서 물체만 오려 내 실제 크기의 직사각형을 맞춘다."""
    h, w = rgb.shape[:2]
    x1, y1 = max(1, int(box[0]) - 4), max(1, int(box[1]) - 4)
    x2, y2 = min(w - 2, int(box[2]) + 4), min(h - 2, int(box[3]) + 4)
    if x1 <= 5 or y1 <= 5 or x2 >= w - 6 or y2 >= h - 6:
        raise PlanError("물체가 화면 끝에 걸려 있습니다. 화면 안쪽으로 옮겨 주세요.")
    mask = np.zeros((h, w), np.uint8)
    cv2.setRNGSeed(0)
    cv2.grabCut(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), mask, (x1, y1, x2 - x1, y2 - y1),
                np.zeros((1, 65)), np.zeros((1, 65)), 4, cv2.GC_INIT_WITH_RECT)
    m = ((mask == cv2.GC_FGD) | (mask == cv2.GC_PR_FGD)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    c = max(cs, key=cv2.contourArea) if cs else None
    if c is None or cv2.contourArea(c) < 0.25 * (x2 - x1) * (y2 - y1):
        raise PlanError("물체의 모양을 구분하지 못했습니다. 주변을 치우고 다시 하세요.")
    q = cv2.boxPoints(cv2.minAreaRect(c))
    turn, scale = table.turn_scale()
    a, b = q[1] - q[0], q[2] - q[1]
    if np.linalg.norm(a) > np.linalg.norm(b):
        a, b = b, a
    width, length = float(np.linalg.norm(a)) * scale, float(np.linalg.norm(b)) * scale
    short = turn @ (a / np.linalg.norm(a))
    if not WIDTH[0] <= width <= WIDTH[1]:
        raise PlanError(f"물체의 폭이 {width:.0f}mm로 재졌습니다. {WIDTH[0]:.0f}~{WIDTH[1]:.0f}mm만 잡을 수 있습니다.")
    return Shape(np.array(table.to_robot(q.mean(0))), short, width, length, q)


def lift_path(pl: Planner, now) -> list[np.ndarray]:
    """지금 자세에서 (낮으면 똑바로 위로 올린 뒤) 이동 높이의 안전한 자세까지."""
    now = np.asarray(now, float)
    t = pl.tip(now)
    path = [now]
    r = np.linalg.norm(t[:2] - [AXIS_X, 0])
    if t[2] - pl.table_z < 90 and r > 60:
        for h in np.arange(t[2] - pl.table_z + 20, TRAVEL, 20):
            path.append(pl.ik_jaw(t[:2], h, path[-1], pl.jaw(now), max_tilt=90))
    here = (t[:2] - [AXIS_X, 0]) / r if r > 1 else np.array([1.0, 0.0])
    up = pl.ik(here * np.clip(r, 130, 180) + [AXIS_X, 0], TRAVEL, path[-1])
    path.append(up)
    for q in path:
        q[GRIP] = now[GRIP]
    pl.check(path, min(CLEAR, pl.lowest(now) - 5))
    return path


def make_plan(pl: Planner, now, shape: Shape, place) -> Plan:
    place = np.asarray(place, float)
    for name, p in (("물체", shape.center), ("놓을 곳", place)):
        if np.linalg.norm(p - [AXIS_X, 0]) < MIN_R:
            raise PlanError(f"{name}이(가) 받침대에 너무 가깝습니다. 더 멀리 정해 주세요.")
    rise = lift_path(pl, now)
    up = rise[-1]
    open_up = up.copy()
    open_up[GRIP] = pct(pl, OPEN)

    best, why, xy = None, None, shape.center
    for jaw in (shape.short, -shape.short):  # 어느 쪽으로 돌려도 똑같이 잡힌다. 손목이 덜 도는 쪽을 고른다
        try:
            above = pl.ik_jaw(xy, TRAVEL, open_up, jaw, max_tilt=45)
            pre = pl.ik_jaw(xy, PRE_H, above, jaw, max_tilt=35)
            low = pl.ik_jaw(xy, PICK_H, pre, jaw)
            if (h := pl.lowest(low)) < PICK_H - 10:
                raise PlanError(f"잡을 때 팔이 책상에 닿을 수 있습니다 ({h:.0f}mm).")
        except PlanError as e:
            why = why or e
            continue
        turn = abs(low[4] - pl.roll)
        if best is None or turn < best[0]:
            best = (turn, jaw, above, pre, low)
    if best is None:
        raise why
    _, jaw, above, pre, low = best
    pl.check([open_up, above, pre], CLEAR)

    # 놓을 때: 손목은 잡은 각도 그대로
    keep, pl.roll = pl.roll, low[4]
    try:
        over = pl.ik(place, TRAVEL, above)
        pj = pl.jaw(over)
        pre_place = pl.ik_jaw(place, PRE_H, over, pj, max_tilt=35)
        low2 = pl.ik_jaw(place, PLACE_H, pre_place, pj)
        if pl.lowest(low2) < PLACE_H - 10:
            raise PlanError("팔이 책상에 닿을 수 있습니다.")
        pl.check([above, over, pre_place], CLEAR)
        pl.check([over, open_up], CLEAR)
    except PlanError as e:
        raise PlanError(f"놓을 곳을 바꿔 주세요. {e}") from None
    finally:
        pl.roll = keep
    return Plan(np.asarray(now, float).copy(), rise, above, pre, xy, jaw, over, pre_place, place, pj, up)


def overlaps(shape: Shape, plan: Plan) -> bool:
    """내려놓은 물체가 지금 있는 자리와 겹치는가. 옮기는 동안 팔이 돈 만큼 물체도 돈다."""
    deg = lambda v: float(np.degrees(np.arctan2(v[1], v[0])))
    size, a = (shape.width, shape.length), deg(shape.short)
    xy = lambda p: (float(p[0]), float(p[1]))
    now = (xy(shape.center), size, a)
    then = (xy(plan.place_xy), size, a + deg(plan.place_jaw) - deg(plan.jaw))
    return cv2.rotatedRectangleIntersection(now, then)[0] != cv2.INTERSECT_NONE


# --- 동작 순서 (Mover 스레드에서 실행. pl은 그 스레드 전용 복사본) ----------------------------
def _descend(mv, pl, xy, jaw, height):
    """집게 끝 높이를 계속 재면서 조금씩 내려간다. (실제 높이, 닿았는지)를 돌려준다.
    덜 내려가면 목표를 더 낮춰 본다. TOUCH만큼 낮춰도 안 내려가면 무언가에 닿은 것이다."""
    yield from mv.settle()
    fix = np.clip(pl.tip(mv.goal) - pl.tip(mv.present), -20, 20)
    free = fix[2]        # 공중에서 잰 처짐
    q = mv.goal.copy()
    z = lambda: pl.tip(mv.present)[2] - pl.table_z
    for h in np.linspace(PRE_H, height, int(np.ceil((PRE_H - height) / STEP)) + 1):
        extra = 0.0
        while True:
            q = pl.ik_jaw(np.asarray(xy) + fix[:2], h + fix[2] - extra, q, jaw, max_tilt=35)
            yield from mv.glide(q, min_sec=0.35)
            yield from mv.wait(0.2)
            over = z() - h
            sunk = lambda: free - fix[2] + extra + z() - h  # 공중에 있을 때보다 더 처진 양
            if over < 3 and sunk() < SINK:
                break
            if extra >= TOUCH or sunk() >= SINK:
                yield from mv.wait(0.4)                     # 움직이던 중의 지연일 수 있으니 멈춰서 다시 잰다
                if sunk() < SINK and (z() - h < 3 or extra < TOUCH):
                    if z() - h < 3:
                        break
                    extra = min(TOUCH, extra + 3.0)
                    continue
                got = z()
                mv.events.append(f"목표 {h:.0f}mm에서 닿음, 실제 {got:.0f}mm")
                # 누르는 힘을 빼고 2mm 띄운다
                yield from mv.glide(pl.ik_jaw(np.asarray(xy) + fix[:2], got + 2 + fix[2], q, jaw, max_tilt=35), min_sec=0.35)
                yield from mv.wait(0.2)
                return got, True
            extra = min(TOUCH, extra + max(3.0, over))
        fix[2] = np.clip(fix[2] - extra, -30, 30)   # 자세가 바뀌며 달라진 처짐
    mv.events.append(f"목표 높이 {height:.0f}mm, 실제 {z():.0f}mm")
    return z(), False


def _rise(mv, pl, xy, jaw):
    for h in (40.0, PRE_H, 105.0, TRAVEL):
        if h > pl.tip(mv.goal)[2] - pl.table_z + 3:
            yield from mv.glide(pl.ik_jaw(xy, h, mv.goal, jaw, max_tilt=45), min_sec=0.5)


def _close(mv, pl):
    """집게를 닫는다. 물체에 걸리면 조금 더 조이고 True, 끝까지 닫히면 False."""
    cmd = to_pct(pl, mv.goal[GRIP])
    while cmd > 2:
        cmd -= 0.8                                     # 초당 약 40%
        mv.goal[GRIP] = pct(pl, max(2.0, cmd))
        yield
        now = to_pct(pl, mv.present[GRIP])
        if now - cmd > 25 and now > EMPTY:
            break
    yield from mv.wait(0.3)
    now = to_pct(pl, mv.present[GRIP])
    if now < EMPTY:
        return False
    mv.grip_hold = True
    mv.goal[GRIP] = pct(pl, max(2.0, now - SQUEEZE))
    yield from mv.wait(0.5)
    return to_pct(pl, mv.present[GRIP]) > EMPTY


def _open(mv, pl):
    mv.grip_hold = False
    yield from mv.glide(mv.goal, grip=pct(pl, OPEN))
    yield from mv.wait(0.3)


def _return(mv, plan, home):
    mv.phase = "처음 자세로 돌아가는 중"
    yield from mv.glide(plan.up)
    yield from mv.glide(home, grip=home[GRIP])


def pick_and_place(mv, pl: Planner, plan: Plan, home):
    mv.phase = "물체 위로 이동 중"
    for q in plan.rise[1:]:
        yield from mv.glide(q)
    yield from mv.glide(plan.above, grip=pct(pl, OPEN))
    yield from mv.glide(plan.pre)
    mv.phase = "내려가는 중"
    h, touched = yield from _descend(mv, pl, plan.pick_xy, plan.jaw, PICK_H)
    if touched and h > MAX_PICK_H:
        yield from _rise(mv, pl, plan.pick_xy, plan.jaw)
        return f"집게가 높이 {h:.0f}mm에서 무언가에 닿아 다시 올라왔습니다. 집게 끝이 물체를 밟은 것 같습니다. 어느 쪽으로 빗나갔는지 확인하세요."
    mv.phase = "집게를 닫는 중"
    got = yield from _close(mv, pl)
    mv.events.append(f"집게를 닫은 뒤 {to_pct(pl, mv.present[GRIP]):.0f}%")
    if not got:
        yield from _open(mv, pl)
        yield from _rise(mv, pl, plan.pick_xy, plan.jaw)
        return f"잡지 못했습니다 (높이 {h:.0f}mm에서 집게가 끝까지 닫힘). 물체를 확인하고 다시 하세요."
    mv.phase = "들어 올리는 중"
    yield from _rise(mv, pl, plan.pick_xy, plan.jaw)
    yield from mv.wait(0.4)
    if to_pct(pl, mv.present[GRIP]) < EMPTY:
        mv.grip_hold = False
        return "들어 올리다 놓쳤습니다. 다시 해 보세요."
    mv.phase = "놓을 곳으로 이동 중"
    yield from mv.glide(plan.over)
    if to_pct(pl, mv.present[GRIP]) < EMPTY:
        mv.grip_hold = False
        return "옮기다 놓쳤습니다. 다시 해 보세요."
    yield from mv.glide(plan.pre_place)
    mv.phase = "내려놓는 중"
    h, touched = yield from _descend(mv, pl, plan.place_xy, plan.place_jaw, PLACE_H)
    if touched and h > 50:
        yield from _rise(mv, pl, plan.place_xy, plan.place_jaw)
        return "놓을 곳에 무언가 있어 내려놓지 않았습니다. 물체는 계속 잡고 있습니다."
    yield from _open(mv, pl)
    yield from _rise(mv, pl, plan.place_xy, plan.place_jaw)
    yield from _return(mv, plan, home)
    return "완료했습니다. 팔을 받치고 [힘 풀기]를 누르거나, 이어서 다시 할 수 있습니다."


def go_home(mv, pl: Planner, path, home):
    mv.phase = "처음 자세로 돌아가는 중"
    for q in path[1:]:
        yield from mv.glide(q)
    yield from mv.glide(home, grip=None if mv.grip_hold else home[GRIP])
    return "처음 자세에 도착했습니다." + (" 물체를 잡고 있으니 손으로 받치고 [힘 풀기]를 누르세요." if mv.grip_hold else "")
