"""
잡아서 내려놓기의 계산과 동작 순서 (05_pick_place.py가 사용).

  measure         화면에서 납작한 물체(봉지)의 중심·방향·폭을 잰다 (mm)
  measure_round   세워 둔 캔·종이컵의 위치·지름·높이를 잰다. 키가 커서 카메라에는 윗면이 크고 밀려 보인다
  make_plan       잡을 자세와 내려놓을 자세를 모두 미리 계산하고 검사한다. 하나라도 안 되면 PlanError
  pick_and_place  Mover가 한 주기씩 진행하는 동작 순서
  go_home         어디서 멈췄든 똑바로 들어 올린 뒤 처음 자세로

집게는 한쪽만 움직인다. 고정 집게를 물체 옆 CLEAR만큼 떨어진 곳으로 내리고, 움직이는 집게로 물체를 밀어붙여 문다.
그래서 집게 위치(pick_xy, place_tool)는 물체 가운데가 아니라 고정 집게 끝의 위치다.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import cv2
import numpy as np
from scipy.optimize import least_squares

from motion import AXIS_X, CLEAR, GRIP, TRAVEL, Planner, PlanError
from table_map import RAW_PER_DEG

PICK_H = 8.0         # 잡을 때 고정 집게 끝 높이 (책상 위 mm). 움직이는 집게 끝은 최대 1cm쯤 더 높다
MAX_PICK_H = 22.0    # 이보다 높은 곳에서 닿으면 물체 위를 누른 것이므로 닫지 않는다
PLACE_H = 12.0       # 놓을 때
HALF_H = 10.0        # 화면에 보이는 봉지 테두리의 높이 (책상 위 mm, 어림)
PRE_H = 70.0         # 여기서 멈춰 처짐을 재고, 조금씩 내려간다
STEP = 6.0           # 내려가는 간격 (mm)
SINK = 9.0           # 내려가는 동안 처짐이 이만큼 늘면 물체를 밟은 것 (mm. 실제 기록: 정상 최대 6, 밟았을 때 21)
TOUCH = 12.0         # 목표를 이만큼 더 낮춰도 안 내려가면 무언가에 닿은 것 (mm)
CLEAR_JAW = 10.0     # 내려갈 때 고정 집게와 물체 사이 (mm)
ROOM = 25.0          # 물체 폭보다 이만큼 더 벌리고 내려간다 (mm)
ROOM_TALL = 38.0     # 캔: 벌린 집게는 안쪽으로 갈수록 좁아 윗면 모서리에 걸리지 않게 더 벌린다
OPEN_MM = 105.0      # 가장 많이 벌리는 폭. 더 벌리면 움직이는 집게 끝이 너무 높이 올라간다
SQUEEZE, EMPTY = 45.0, 3.5   # 문 곳보다 더 조이는 양 / 이보다 닫히면 빈손 (%. 2026-12-17 실제 봉지는 7.4%까지 눌렸다)
# 다문 곳에서 돈 각도(도) → 두 집게 끝 사이(mm). 로봇 모델의 집게 모양에서 쟀다
GAP = ((0, 11, 22, 33, 44, 55, 66, 77), (0, 18, 31, 45, 60, 76, 90, 104))
WIDTH = (12.0, 80.0)                      # 잡을 수 있는 물체 폭 (mm). 좁으면 빈손과 구분이 안 되고, 넓으면 집게 끝이 물체 위로 지나간다
WIDE, WIDE_THICK = 68.0, 2.5              # 이보다 넓으면(mm) 움직이는 집게 끝이 높이 닿아 이만큼은 두꺼워야 한다 (cm)
MIN_R = 100.0                             # 회전축에서 이보다 가까우면 받침대와 부딪힐 수 있다 (mm)


@dataclass
class Round:
    """세워 둔 둥근 물체 (mm). (어림값, 벗어날 수 있는 정도)"""
    name: str
    height: tuple
    diameter: tuple
    wall: bool          # 벽 한쪽만 집는다 (집게 하나는 안, 하나는 밖)
    depth: float        # 윗면에서 집게 끝이 내려가는 깊이. 집게 몸통이 윗면에 닿지 않아야 한다
    squeeze: float      # 문 곳보다 더 조이는 양 (%)
    sizes: tuple = ()   # 정해진 규격 (지름, 높이). 있으면 이 중에서 가장 잘 맞는 것을 고른다


# 음료수 캔 규격 (제조사 자료). 지름과 높이를 자유롭게 재면 네모가 몇 픽셀만 커도 높이가 2~3cm 틀린다.
# 지름 58mm 캔(115, 146mm)은 화면에서 53x133과 구분되지 않아 뺐다. 53x133으로 보고 잡아도 높이가 맞는다
CANS = ((53, 104), (53, 133), (66, 92), (66, 122), (66, 168))
# 2026-12-16 실제 화면으로 확인: 캔 53x133mm, 종이컵 입구 72mm·높이 75~80mm
ROUND = {"beverage can": Round("캔", (115, 12), (54, 12), False, 32.0, 25.0, CANS),
         "white paper cup": Round("종이컵", (77, 2), (72, 20), True, 28.0, 0.0)}
WALL_IN = 2.0           # 종이컵 벽은 아래로 갈수록 좁아진다. 무는 깊이에서 안쪽으로 들어간 양 (mm)
MAX_TOP = 140.0         # 이보다 키가 크면 위로 넘어갈 수 없다
STEPPED = 20.0          # 윗면에서 이만큼도 못 내려가고 닿았으면 집게가 물체를 밟은 것


@dataclass
class Shape:
    center: np.ndarray   # mm
    short: np.ndarray    # 짧은 쪽 방향 (단위 벡터)
    width: float         # 짧은 쪽 길이 (mm)
    length: float
    corners: np.ndarray  # 화면에 그릴 테두리 (픽셀)
    height: float = 0.0  # 세워 둔 물체의 높이 (납작한 것은 0)
    kind: Round | None = None
    sides: list = field(default_factory=list)  # 벽 집기: (바깥 방향, 그쪽이 막힌 정도 0~1)
    low_top: float = 0.0  # 높이가 애매할 때 가장 낮은 값 (아니면 height와 같다)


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
    place_tool: np.ndarray = None   # 놓을 때 고정 집게가 갈 곳 (place_xy는 물체 가운데가 갈 곳)
    height: float = PICK_H          # 잡는 높이
    pre_h: float = PRE_H            # 처짐을 재기 시작하는 높이
    travel: float = TRAVEL
    place_h: float = PLACE_H
    max_h: float = MAX_PICK_H       # 이보다 높은 곳에서 닿으면 물체를 밟은 것
    open_mm: float = OPEN_MM
    squeeze: float = SQUEEZE
    wall: bool = False
    still_there: object = None      # 벽 집기: 물체가 원래 자리에 남아 있는지 카메라로 보는 함수


def pct(pl: Planner, v: float) -> float:
    c = pl.r.cal["gripper"]
    return c.range_min + v / 100 * (c.range_max - c.range_min)


def open_raw(pl: Planner, mm: float) -> float:
    """두 집게 사이를 mm만큼 벌리는 모터 값."""
    c = pl.r.cal["gripper"]
    return min(c.range_max, c.range_min + float(np.interp(mm, GAP[1], GAP[0])) * RAW_PER_DEG)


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
    return Shape(np.array(table.to_robot(q.mean(0), HALF_H)), short, width, length, q)


def measure_round(rgb, box, table, kind: Round) -> Shape:
    """찾은 네모에 꼭 맞는 원기둥(캔)이나 입구 원(컵)을 찾는다. 카메라 위치를 알아야 한다."""
    cam = table.camera
    if cam is None:
        raise PlanError(f"{kind.name}은(는) 좌표를 자동으로 맞춘 상태에서만 잡을 수 있습니다. --manual 없이 실행하세요.")
    box, (h, w) = np.asarray(box, float), rgb.shape[:2]
    if box[0] <= 5 or box[1] <= 5 or box[2] >= w - 6 or box[3] >= h - 6:
        raise PlanError("물체가 화면 끝에 걸려 있습니다. 화면 안쪽으로 옮겨 주세요.")
    a = np.linspace(0, 2 * np.pi, 48, endpoint=False)
    ring = np.c_[np.cos(a), np.sin(a)]
    (h0, hs), (d0, ds) = kind.height, kind.diameter

    def miss(v):
        x, y, top, d = v
        p = cam.to_pixel(ring * d / 2 + [x, y], top)
        if not kind.wall:                     # 컵은 입구가 넓어 옆면이 가려지지만 캔은 바닥까지 보인다
            p = np.vstack([p, cam.to_pixel(ring * d / 2 + [x, y], 0)])
        return np.r_[(np.r_[p.min(0), p.max(0)] - box) / 1.5, (top - h0) / hs, (d - d0) / ds]

    start = cam.to_robot([(box[:2] + box[2:]) / 2], h0 / 2)[0]
    if kind.sizes:
        out = np.array([-1, -1, 1, 1])        # 모델의 네모는 물체보다 사방으로 조금 크다 (실제로 2~6픽셀)
        fits = []
        for d, top in kind.sizes:
            o = least_squares(lambda v: np.r_[miss([v[0], v[1], top, d])[:4] * 1.5 + v[2] * out, (v[2] - 2) / 1.5], [*start, 2.0],
                              bounds=([-2000, -2000, 0], [2000, 2000, 6]))
            fits.append((float(np.sqrt(np.mean(o.fun ** 2))), float(o.x[0]), float(o.x[1]), float(top), float(d)))
        off, x, y, top, d = min(fits)
        # 지름이 같고 거의 비슷하게 맞는 규격이 또 있으면: 큰 쪽으로 보고 넘어가고, 작은 쪽에 맞춰 내려간다 (닿으면 멈춰서 잡는다)
        near = [f[3] for f in fits if f[4] == d and f[0] < off + 1.5 and f[3] <= MAX_TOP] or [top]
        top, low_top = max(near), min(near)
    else:
        o = least_squares(miss, [*start, h0, d0])
        x, y, top, d = (float(v) for v in o.x)
        low_top = top
        off = np.abs(miss(o.x)[:4]).max()
    if off > 6:
        raise PlanError(f"{kind.name}의 모양이 맞지 않습니다. 똑바로 세우고 주변을 치운 뒤 다시 하세요.")
    if top > MAX_TOP:
        raise PlanError(f"{kind.name}의 높이가 {top:.0f}mm로 재졌습니다. {MAX_TOP:.0f}mm까지만 잡을 수 있습니다.")
    if not kind.wall and d > WIDTH[1]:
        raise PlanError(f"{kind.name}의 지름이 {d:.0f}mm로 재졌습니다. {WIDTH[1]:.0f}mm까지만 잡을 수 있습니다.")
    c, sides = np.array([x, y]), []
    if kind.wall:
        desk = np.median(rgb.reshape(-1, 3), axis=0)
        for u in ring[::2]:                   # 바깥 집게가 지나갈 자리에 책상과 다른 색이 얼마나 있는가
            s = np.array([-u[1], u[0]])
            q = np.array([c + u * (d / 2 + r) + s * t for r in (8, 16, 24, 32) for t in (-10, 0, 10)])
            uv = np.vstack([cam.to_pixel(q, z) for z in (0, top)]).round().astype(int)
            ok = ((uv >= 0) & (uv < [w, h])).all(1)
            off = np.ones(len(uv))
            off[ok] = np.abs(rgb[uv[ok, 1], uv[ok, 0]].astype(float) - desk).max(1) > 60
            sides.append((u, float(off.mean())))
    return Shape(c, np.array([1.0, 0.0]), d, d, cam.to_pixel(ring * d / 2 + c, top), top, kind, sides, low_top)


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
    k = shape.kind
    open_mm = 40.0 if k is not None and k.wall else min(OPEN_MM, shape.width + (ROOM if k is None else ROOM_TALL))
    open_up = up.copy()
    open_up[GRIP] = open_raw(pl, open_mm)
    if k is None:
        opt = {}
    else:                                    # 키 큰 물체: 윗면보다 높이 지나가고, 윗부분을 잡는다
        low_h = max(PICK_H, shape.low_top - k.depth)
        opt = dict(height=low_h, pre_h=shape.height + 18, travel=max(TRAVEL, shape.height + 30), place_h=low_h + 4,
                   max_h=shape.height - STEPPED, squeeze=k.squeeze, wall=k.wall)
    pick_h, pre_h, travel = opt.get("height", PICK_H), opt.get("pre_h", PRE_H), opt.get("travel", TRAVEL)
    place_h = opt.get("place_h", PLACE_H)

    best, why = None, None
    for xy, jaw, out in _grips(pl, shape, open_up, travel):
        try:
            if np.linalg.norm(xy - [AXIS_X, 0]) < MIN_R - 30:
                raise PlanError("물체가 받침대에 너무 가깝습니다. 더 멀리 옮겨 주세요.")
            above = pl.ik_jaw(xy, travel, open_up, jaw, max_tilt=45)
            pre = pl.ik_jaw(xy, pre_h, above, jaw, max_tilt=35)
            low = pl.ik_jaw(xy, pick_h, pre, jaw)
            if (h := pl.lowest(low)) < pick_h - 10:
                raise PlanError(f"잡을 때 팔이 책상에 닿을 수 있습니다 ({h:.0f}mm).")
        except PlanError as e:
            why = why or e
            continue
        turn = abs(low[4] - pl.roll)
        if best is None or turn < best[0]:
            best = (turn, jaw, above, pre, low, xy, out)
        if k is not None:                    # 좋은 순서로 되어 있으므로 처음 되는 것을 쓴다
            break
    if best is None:
        raise why
    _, jaw, above, pre, low, xy, out = best
    # 문 뒤에는 고정 집게가 물체에 붙는다. 물체 가운데가 place에 오려면 집게는 이만큼 옆으로 (집게 방향 기준)
    shift = out * (shape.width / 2 - WALL_IN) if out else -shape.width / 2
    pl.check([open_up, above, pre], CLEAR)

    # 놓을 때: 손목은 잡은 각도 그대로
    keep, pl.roll = pl.roll, low[4]
    try:
        tool = place
        for _ in range(4):
            over = pl.ik(tool, travel, above)
            pj = pl.jaw(over)
            tool = place + pj * shift
        pre_place = pl.ik_jaw(tool, pre_h, over, pj, max_tilt=35)
        low2 = pl.ik_jaw(tool, place_h, pre_place, pj)
        if pl.lowest(low2) < place_h - 10:
            raise PlanError("팔이 책상에 닿을 수 있습니다.")
        pl.check([above, over, pre_place], CLEAR)
        pl.check([over, open_up], CLEAR)
    except PlanError as e:
        raise PlanError(f"놓을 곳을 바꿔 주세요. {e}") from None
    finally:
        pl.roll = keep
    return Plan(np.asarray(now, float).copy(), rise, above, pre, np.asarray(xy, float), jaw, over, pre_place, place, pj, up, tool, open_mm=open_mm, **opt)


def _grips(pl, shape: Shape, near, travel):
    """집게가 갈 곳의 후보: (고정 집게 위치, 집게 방향, 벽 집기에서 바깥이 집게 방향과 같으면 1 반대면 -1)."""
    beside = lambda jaw: (shape.center - jaw * (shape.width / 2 + CLEAR_JAW), jaw, 0)
    if shape.kind is None:                   # 어느 쪽으로 돌려도 똑같이 잡힌다. 손목이 덜 도는 쪽을 고른다
        return [beside(shape.short), beside(-shape.short)]
    j = pl.jaw(pl.ik(shape.center, travel, near))   # 손목을 돌리지 않았을 때의 집게 방향
    if not shape.kind.wall:                  # 둥글어서 방향은 상관없다
        turned = lambda deg: np.array([[np.cos(t := np.radians(deg)), -np.sin(t)], [np.sin(t), np.cos(t)]]) @ j
        return [beside(turned(d)) for d in (0, 30, -30, 60, -60)]
    out = []
    for u, crowd in shape.sides:             # 비어 있는 쪽을 먼저, 비슷하면 손목이 덜 도는 쪽
        s = 1 if u @ j >= 0 else -1
        turn = np.degrees(np.arccos(np.clip(abs(u @ j), 0, 1)))
        out.append((crowd * 4 + turn / 90, (shape.center + u * (shape.width / 2 - WALL_IN) - s * u * CLEAR_JAW, s * u, s)))
    return [g for _, g in sorted(out, key=lambda g: g[0])[:6]]


def overlaps(shape: Shape, plan: Plan) -> bool:
    """내려놓은 물체가 지금 있는 자리와 겹치는가. 옮기는 동안 팔이 돈 만큼 물체도 돈다."""
    deg = lambda v: float(np.degrees(np.arctan2(v[1], v[0])))
    size, a = (shape.width, shape.length), deg(shape.short)
    xy = lambda p: (float(p[0]), float(p[1]))
    now = (xy(shape.center), size, a)
    then = (xy(plan.place_xy), size, a + deg(plan.place_jaw) - deg(plan.jaw))
    return cv2.rotatedRectangleIntersection(now, then)[0] != cv2.INTERSECT_NONE


# --- 동작 순서 (Mover 스레드에서 실행. pl은 그 스레드 전용 복사본) ----------------------------
def _descend(mv, pl, xy, jaw, height, pre_h=PRE_H):
    """집게 끝 높이를 계속 재면서 조금씩 내려간다. (실제 높이, 닿았는지)를 돌려준다.
    덜 내려가면 목표를 더 낮춰 본다. TOUCH만큼 낮춰도 안 내려가면 무언가에 닿은 것이다."""
    yield from mv.settle()
    fix = np.clip(pl.tip(mv.goal) - pl.tip(mv.present), -20, 20)
    free = fix[2]        # 공중에서 잰 처짐
    q = mv.goal.copy()
    z = lambda: pl.tip(mv.present)[2] - pl.table_z
    for h in np.linspace(pre_h, height, int(np.ceil((pre_h - height) / STEP)) + 1):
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


def _rise(mv, pl, xy, jaw, travel=TRAVEL):
    for h in (40.0, PRE_H, 105.0, travel):
        if h > pl.tip(mv.goal)[2] - pl.table_z + 3:
            yield from mv.glide(pl.ik_jaw(xy, h, mv.goal, jaw, max_tilt=45), min_sec=0.5)


def _close(mv, pl, squeeze=SQUEEZE):
    """집게를 닫는다. 물체에 걸리면 조금 더 조이고 True, 끝까지 닫히면 False."""
    cmd = to_pct(pl, mv.goal[GRIP])
    while cmd > 0:
        cmd -= 0.8                                     # 초당 약 40%
        mv.goal[GRIP] = pct(pl, max(0.0, cmd))
        yield
        now = to_pct(pl, mv.present[GRIP])
        if now - cmd > 25 and now > EMPTY:
            break
    yield from mv.wait(0.3)
    now = to_pct(pl, mv.present[GRIP])
    if now < EMPTY:
        return False
    mv.grip_hold = True
    mv.goal[GRIP] = pct(pl, max(0.0, now - squeeze))
    yield from mv.wait(0.5)
    return to_pct(pl, mv.present[GRIP]) > EMPTY


def _close_wall(mv, pl):
    """종이컵 벽을 사이에 두고 끝까지 닫는다. 벽이 얇아 벌어진 정도로는 잡았는지 알 수 없다."""
    cmd = to_pct(pl, mv.goal[GRIP])
    while cmd > 0:
        cmd = max(0.0, cmd - 0.8)
        mv.goal[GRIP] = pct(pl, cmd)
        yield
    mv.grip_hold = True
    yield from mv.wait(0.6)
    return True


def _open(mv, pl, mm=OPEN_MM):
    mv.grip_hold = False
    yield from mv.glide(mv.goal, grip=open_raw(pl, mm))
    yield from mv.wait(0.3)


def _return(mv, plan, home):
    mv.phase = "처음 자세로 돌아가는 중"
    yield from mv.glide(plan.up)
    yield from mv.glide(home, grip=home[GRIP])


def pick_and_place(mv, pl: Planner, plan: Plan, home):
    held = lambda: plan.wall or to_pct(pl, mv.present[GRIP]) >= EMPTY
    tool = plan.place_xy if plan.place_tool is None else plan.place_tool
    mv.phase = "물체 위로 이동 중"
    for q in plan.rise[1:]:
        yield from mv.glide(q)
    yield from mv.glide(plan.above, grip=open_raw(pl, plan.open_mm))
    yield from mv.glide(plan.pre)
    mv.phase = "내려가는 중"
    h, touched = yield from _descend(mv, pl, plan.pick_xy, plan.jaw, plan.height, plan.pre_h)
    if touched and h > plan.max_h:
        yield from _rise(mv, pl, plan.pick_xy, plan.jaw, plan.travel)
        return f"집게가 높이 {h:.0f}mm에서 무언가에 닿아 다시 올라왔습니다. 집게 끝이 물체를 밟은 것 같습니다. 어느 쪽으로 빗나갔는지 확인하세요."
    mv.phase = "집게를 닫는 중"
    got = yield from (_close_wall(mv, pl) if plan.wall else _close(mv, pl, plan.squeeze))
    mv.events.append(f"집게를 닫은 뒤 {to_pct(pl, mv.present[GRIP]):.0f}%")
    if not got:
        yield from _open(mv, pl, plan.open_mm)
        yield from _rise(mv, pl, plan.pick_xy, plan.jaw, plan.travel)
        return f"잡지 못했습니다 (높이 {h:.0f}mm에서 집게가 끝까지 닫힘). 물체를 확인하고 다시 하세요."
    mv.phase = "들어 올리는 중"
    yield from _rise(mv, pl, plan.pick_xy, plan.jaw, plan.travel)
    yield from mv.wait(0.4)
    if not held():
        mv.grip_hold = False
        return "들어 올리다 놓쳤습니다. 다시 해 보세요."
    mv.phase = "놓을 곳으로 이동 중"
    yield from mv.glide(plan.over)
    if not held():
        mv.grip_hold = False
        return "옮기다 놓쳤습니다. 다시 해 보세요."
    if plan.still_there is not None:
        yield from mv.wait(1.0)            # 옮긴 뒤의 화면으로 물체를 다시 찾을 시간
        if plan.still_there():
            mv.grip_hold = False
            return "잡지 못했습니다. 물체가 원래 자리에 그대로 있습니다. 다시 해 보세요."
    yield from mv.glide(plan.pre_place)
    mv.phase = "내려놓는 중"
    low = plan.place_h + (max(0.0, h - plan.height) if plan.height > PICK_H else 0.0)  # 덜 내려가 잡았으면 그만큼 높이 놓는다
    h, touched = yield from _descend(mv, pl, tool, plan.place_jaw, low, plan.pre_h)
    if touched and h > low + 32:
        yield from _rise(mv, pl, tool, plan.place_jaw, plan.travel)
        return "놓을 곳에 무언가 있어 내려놓지 않았습니다. 물체는 계속 잡고 있습니다."
    yield from _open(mv, pl, plan.open_mm)
    yield from _rise(mv, pl, tool, plan.place_jaw, plan.travel)
    yield from _return(mv, plan, home)
    return "완료했습니다. 팔을 받치고 [힘 풀기]를 누르거나, 이어서 다시 할 수 있습니다."


def go_home(mv, pl: Planner, path, home):
    mv.phase = "처음 자세로 돌아가는 중"
    for q in path[1:]:
        yield from mv.glide(q)
    yield from mv.glide(home, grip=None if mv.grip_hold else home[GRIP])
    return "처음 자세에 도착했습니다." + (" 물체를 잡고 있으니 손으로 받치고 [힘 풀기]를 누르세요." if mv.grip_hold else "")
