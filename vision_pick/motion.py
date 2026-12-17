"""
팔로워를 천천히 안전하게 움직이는 공통 코드 (04번부터 사용). 모든 자세는 모터 값(raw) 6개 배열이다.

  Planner  목표 위치(mm) → 관절 자세(역기구학), 경로 만들기, 책상과의 간격 검사
  Mover    모터와 통신하는 스레드. 천천히 움직이기, 정지, 막힘 감지, 힘 풀기
"""

from __future__ import annotations

import copy
import threading
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import ConvexHull

from table_map import RAW_PER_DEG, ROLL_STRAIGHT, TipReader, load_arm  # 먼저 불러와야 아래 경로가 잡힌다
from feetech_bus import FeetechError
from il_hw import JOINT_NAMES
from so101_common import configure_follower

PAN, LIFT, ELBOW, WFLEX, ROLL, GRIP = range(6)
KOREAN = ("받침대 회전", "어깨", "팔꿈치", "손목 굽힘", "손목 회전")
AXIS_X = 38.8           # 회전축(shoulder_pan)의 앞쪽 위치 (mm)
HOVER, TRAVEL = 100.0, 140.0  # 책상에서 집게 끝까지: 도착 높이, 이동 높이 (mm)
CLEAR = 40.0            # 이동 중 팔의 어느 부분도 책상에서 이보다 낮아지지 않게 (시작 자세가 더 낮으면 그 높이)
MARGIN = 30             # 캘리브레이션 범위 끝에서 남길 여유 (raw)
MAX_TILT = 45.0         # 집게가 수직에서 기울 수 있는 한도 (도)
SPEED = 20.0            # 관절 최고 속도 (도/초)
START_OUT = 5 * RAW_PER_DEG  # 시작할 때 캘리브레이션 범위를 벗어나도 되는 양 (raw)
RUNAWAY = 8 * RAW_PER_DEG    # 힘을 준 직후 이만큼 움직이면 모터가 위치를 잘못 세는 것 (raw)
ROLL_RANGE = 1100       # 손목 회전 한도: 좌표 맞출 때의 각도에서 ±이만큼 (raw, 약 97도. 전선 보호)


class PlanError(ValueError):
    pass


class Planner:
    def __init__(self, reader: TipReader, table_z: float, roll: float):
        self.r, self.table_z, self.roll = reader, table_z, roll
        self.lo = np.array([reader.cal[n].range_min + MARGIN for n in JOINT_NAMES], float)
        self.hi = np.array([reader.cal[n].range_max - MARGIN for n in JOINT_NAMES], float)
        arm = reader.arm
        mj, m = arm.mj, arm.model
        self.hulls = []  # (geom 번호, 꼭짓점). 책상과 부딪힐 수 있는 팔 앞부분
        bodies = {mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, b) for b in
                  ("lower_arm", "wrist", "gripper", "moving_jaw_so101_v1")}
        for g in range(m.ngeom):
            if int(m.geom_bodyid[g]) in bodies and m.geom_type[g] == mj.mjtGeom.mjGEOM_MESH:
                k = m.geom_dataid[g]
                v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
                self.hulls.append((g, v[ConvexHull(v).vertices].copy()))
        # 손목 카메라는 모델에 없어 아래쪽 모서리 2개로 대신한다 (2026-12-17 사진에서 어림한 위치)
        self.cam_pts = np.array([[-20, 55, -85], [20, 55, -85]]) / 1000
        self.grip_body = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, "gripper")

    def clone(self) -> "Planner":
        """다른 스레드에서 쓸 복사본 (로봇 모델은 스레드끼리 같이 쓸 수 없다)."""
        r = copy.copy(self.r)
        r.arm = load_arm()
        return Planner(r, self.table_z, self.roll)

    # --- 자세 계산 -------------------------------------------------------------
    def jaw(self, raw) -> np.ndarray:
        """고정 집게에서 움직이는 집게 쪽으로의 방향 (책상 위에서 본 단위 벡터)."""
        self.r.tip_of(raw)
        arm = self.r.arm
        b = arm.mj.mj_name2id(arm.model, arm.mj.mjtObj.mjOBJ_BODY, "gripper")
        v = (arm.data.site_xmat[self.r.base].reshape(3, 3).T @ arm.data.xmat[b].reshape(3, 3)[:, 0])[:2]
        return v / max(1e-6, np.linalg.norm(v))

    def ik_jaw(self, xy, height, near, jaw, max_tilt=25.0) -> np.ndarray:
        """ik와 같지만 손목을 돌려 집게 방향(jaw)도 맞춘다. near가 이미 가까우면 빠르다."""
        near, jaw = np.asarray(near, float), np.asarray(jaw, float)
        goal = np.array([xy[0], xy[1], self.table_z + height])

        def turn(q):  # 원하는 방향까지 남은 각도 (도, 부호 있음)
            a = self.jaw(q)
            return float(np.degrees(np.arctan2(a[0] * jaw[1] - a[1] * jaw[0], a @ jaw)))

        q0 = near.copy()
        if np.linalg.norm(self.tip(near) - goal) > 40 or abs(turn(near)) > 20:
            q0 = self.ik(xy, height, near)
            step = np.zeros(6)
            step[ROLL] = 10 * RAW_PER_DEG
            rate = (turn(q0) - turn(q0 + step)) / 10          # 손목 1도에 집게가 도는 각도
            if abs(rate) < 0.3:
                raise PlanError("이 위치에서는 집게 방향을 맞출 수 없습니다. 물체를 옮겨 주세요.")
            q0[ROLL] += turn(q0) / rate * RAW_PER_DEG
        idx = [PAN, LIFT, ELBOW, WFLEX, ROLL]
        lo, hi = self.lo.copy(), self.hi.copy()
        lo[ROLL], hi[ROLL] = max(lo[ROLL], self.roll - ROLL_RANGE), min(hi[ROLL], self.roll + ROLL_RANGE)
        lo, hi = lo[idx], hi[idx]

        def pose(v):
            q = near.copy()
            q[idx] = v
            return q

        def cost(v):
            q = pose(v * RAW_PER_DEG)
            return np.concatenate([self.tip(q) - goal, [self.tilt(q) * 0.05, turn(q) * 0.2]])

        o = least_squares(cost, np.clip(q0[idx], lo + 1, hi - 1) / RAW_PER_DEG,
                          bounds=(lo / RAW_PER_DEG, hi / RAW_PER_DEG), max_nfev=60)
        q = pose(o.x * RAW_PER_DEG)
        if (miss := float(np.linalg.norm(self.tip(q) - goal))) > 4:
            raise PlanError(f"팔이 닿지 않는 위치입니다 ({miss:.0f}mm 모자람). 받침대 쪽으로 옮겨 주세요.")
        if abs(turn(q)) > 10:
            raise PlanError("손목을 그 방향으로 돌릴 수 없습니다. 물체 방향을 조금 바꿔 주세요.")
        if self.tilt(q) > max_tilt:
            raise PlanError("집게가 너무 기울어지는 위치입니다. 받침대 쪽으로 옮겨 주세요.")
        return q

    def tip(self, raw) -> np.ndarray:
        return self.r.tip_of(raw)

    def tilt(self, raw) -> float:
        """집게가 수직 아래에서 기운 각도 (도)."""
        self.r.tip_of(raw)
        arm = self.r.arm
        b = arm.mj.mj_name2id(arm.model, arm.mj.mjtObj.mjOBJ_BODY, "gripper")
        return float(np.degrees(np.arccos(np.clip(arm.data.xmat[b].reshape(3, 3)[2, 2], -1, 1))))

    def lowest(self, raw) -> float:
        """팔 앞부분에서 가장 낮은 곳의 책상 위 높이 (mm)."""
        self.r.tip_of(raw)
        d = self.r.arm.data
        base = d.site_xpos[self.r.base][2]
        z = min(float((d.geom_xpos[g][2] + v @ d.geom_xmat[g].reshape(3, 3)[2]).min()) for g, v in self.hulls)
        b = self.grip_body
        z = min(z, float((d.xpos[b][2] + self.cam_pts @ d.xmat[b].reshape(3, 3)[2]).min()))
        return (z - base) * 1000 - self.table_z

    def ik(self, xy, height: float, near) -> np.ndarray:
        """집게 끝이 (x, y)mm, 책상 위 height mm에 오는 자세. 되도록 집게를 수직으로. 안 되면 PlanError."""
        near = np.asarray(near, float)
        goal = np.array([xy[0], xy[1], self.table_z + height])
        idx = [PAN, LIFT, ELBOW, WFLEX]
        lo, hi = self.lo[idx], self.hi[idx]

        def pose(v):
            q = near.copy()
            q[idx] = v
            q[ROLL] = self.roll
            return q

        def cost(v):
            q = pose(v * RAW_PER_DEG)
            return np.concatenate([self.tip(q) - goal, [self.tilt(q) * 0.05], (q - near)[idx] / RAW_PER_DEG * 0.002])

        mid = (self.lo + self.hi) / 2
        best = None
        for s in (near, mid, mid + np.array([0, -40, 40, 40, 0, 0]) * RAW_PER_DEG,
                  mid + np.array([0, -20, 0, 70, 0, 0]) * RAW_PER_DEG):
            x0 = np.clip(s[idx], lo + 1, hi - 1) / RAW_PER_DEG
            o = least_squares(cost, x0, bounds=(lo / RAW_PER_DEG, hi / RAW_PER_DEG), max_nfev=80)
            if best is None or o.cost < best.cost:
                best = o
        q = pose(best.x * RAW_PER_DEG)
        miss = float(np.linalg.norm(self.tip(q) - goal))
        if miss > 4:
            raise PlanError(f"팔이 닿지 않는 위치입니다 ({miss:.0f}mm 모자람). 물체를 받침대 쪽으로 옮겨 주세요.")
        if self.tilt(q) > MAX_TILT:
            raise PlanError("집게를 아래로 향할 수 없는 위치입니다. 물체를 받침대 쪽으로 옮겨 주세요.")
        return q

    # --- 경로 ----------------------------------------------------------------
    def check(self, path, floor: float):
        """경로를 잘게 나눠 책상과의 간격을 검사한다."""
        for a, b in zip(path, path[1:]):
            n = max(2, int(np.abs(b - a).max() / RAW_PER_DEG / 2))
            for t in np.linspace(0, 1, n + 1):
                if (h := self.lowest(a + (b - a) * t)) < floor:
                    raise PlanError(f"이동 중 팔이 책상에 너무 가까워집니다 ({h:.0f}mm). 팔을 조금 들어 올린 자세에서 다시 하세요.")

    def to_hover(self, start, xy, top: float = 0.0) -> list[np.ndarray]:
        """시작 자세 → 그 자리에서 들어 올리기 → 목표 위 → 책상 위 10cm (top: 물체 높이. 크면 그 위 3cm)."""
        hover = max(HOVER, top + 30)
        travel = max(TRAVEL, hover)
        start = np.asarray(start, float)
        here = self.tip(start)[:2] - [AXIS_X, 0]
        r = np.linalg.norm(here)
        if r < 1:
            here, r = np.array([1.0, 0.0]), 1.0
        up = here / r * np.clip(r, 130, 180) + [AXIS_X, 0]
        a = self.ik(up, TRAVEL, start)
        b = self.ik(xy, travel, a)
        c = self.ik(xy, hover, b)
        for q in (a, b, c):
            q[GRIP] = start[GRIP]  # 집게는 움직이지 않는다
        self.check([start, a], min(CLEAR, self.lowest(start) - 5))
        self.check([a, b, c], CLEAR)
        return [start, a, b, c]


class Mover(threading.Thread):
    """state: off(힘 없음) / hold(그 자리 유지) / move(이동 중) / error(통신 끊김)"""

    HZ = 50
    BLOCK_DEG, BLOCK_SEC = 15.0, 0.4  # 목표와 이만큼 벌어진 채 이 시간이 지나면 막힌 것으로 보고 멈춘다

    def __init__(self, reader: TipReader):
        super().__init__(daemon=True)
        self.r = reader
        self.lock = threading.Lock()
        self.state = "off"
        self.message = ""
        self.present = reader.raw()
        self.goal = self.present.copy()
        self.segments: list = []
        self.request = None
        self.job = None                # 단계별 동작 (제너레이터)
        self.phase = ""                # 지금 단계 (화면 표시용)
        self.grip_hold = False         # 물체를 잡고 있으면 멈춰도 집게는 계속 조인다
        self.grip_free = False         # 그리퍼 범위를 재는 동안: 캘리브레이션 범위로 자르지 않는다
        self.sag = np.zeros(6)         # 멈춰 있을 때 팔 무게로 생긴 목표와의 차이
        self.events: list[str] = []    # 이번 동작에서 잰 값
        self.record: list = []         # (초, 단계, 실제, 목표)
        self.on_done = None            # 동작이 끝나거나 멈추면 부르는 함수 (기록 저장)
        self.quit = threading.Event()

    # --- 창에서 부르는 함수 (스레드가 다음 주기에 처리) ----------------------------
    def move(self, path):
        with self.lock:
            self.request = ("move", [np.asarray(p, float).copy() for p in path])

    def run_job(self, start, make):
        """make()가 돌려주는 제너레이터를 주기마다 한 번씩 진행한다. 제너레이터는 self.goal만 바꾼다."""
        with self.lock:
            self.request = ("job", [np.asarray(start, float).copy(), make])

    def stop_now(self):
        with self.lock:
            self.request = ("stop", None)

    def release(self):
        with self.lock:
            self.request = ("release", None)

    # --- 스레드 ---------------------------------------------------------------
    def run(self):
        errors, blocked = 0, None
        while not self.quit.is_set():
            t0 = time.monotonic()
            with self.lock:
                req, self.request = self.request, None
            try:
                self.present = self.r.raw()
                if req:
                    self._handle(*req)
                    blocked = None
                if self.state == "move":
                    self._advance() if self.job else self._step(t0)
                    gap = np.abs(self.goal - self.present)[:GRIP].max() / RAW_PER_DEG  # 집게는 잡으면 원래 벌어진다
                    if gap < self.BLOCK_DEG:
                        blocked = None
                    elif blocked is None:
                        blocked = t0
                    elif self.state == "move" and t0 - blocked > self.BLOCK_SEC:
                        self._hold(self._blocked())
                errors = 0
                if self.state == "move" and (not self.record or t0 - self.record[-1][0] > 0.1):
                    self.record.append((t0, self.phase, self.present.tolist(), self.goal.round(1).tolist()))
                elif self.state != "move" and self.record:
                    rec, ev, self.record, self.events = self.record, self.events, [], []
                    if self.on_done:
                        try:
                            self.on_done(rec, ev, self.message)
                        except Exception as e:  # 기록 실패가 로봇 동작에 영향을 주면 안 된다
                            print(f"[주의] 기록 저장 실패: {e}")
            except FeetechError as e:
                errors += 1
                if req and req[0] != "move":
                    with self.lock:  # 정지·힘 풀기는 될 때까지 다시 시도
                        self.request = self.request or req
                if errors >= 10:
                    self.state, self.message = "error", f"모터와 통신이 끊겼습니다. 팔을 받치고 로봇 전원을 끄세요. ({e})"
            self.quit.wait(max(0.0, 1 / self.HZ - (time.monotonic() - t0)))
        self._torque_off()

    def _handle(self, kind, path):
        if kind == "release":
            self._torque_off()
            self.message = "힘을 풀었습니다."
        elif kind == "stop":
            if self.state in ("move", "hold"):
                self._hold("정지했습니다. 팔은 그 자리를 유지합니다.")
        elif kind in ("move", "job"):
            if np.abs(path[0] - self.present).max() > 5 * RAW_PER_DEG:
                self.message = "계산한 뒤 팔이 움직였습니다. 위치를 다시 계산하세요."
                return
            if self.state in ("off", "error"):
                # 범위 밖에서 힘을 주면 모터가 범위 끝으로 갑자기 움직인다
                out = [f"{n} {self.present[i]:.0f} (범위 {c.range_min}~{c.range_max})" for i, n in enumerate(JOINT_NAMES[:GRIP])
                       if not (c := self.r.cal[n]).range_min - START_OUT <= self.present[i] <= c.range_max + START_OUT]
                if abs(self.present[ROLL] - ROLL_STRAIGHT) > ROLL_RANGE:
                    self.message = "손목이 뒤집혀 있어 움직이지 않았습니다. 움직이는 집게가 위쪽에 오게 손목을 손으로 반 바퀴 돌린 뒤 다시 하세요."
                    return
                if out:
                    self.message = f"시작 자세가 캘리브레이션 범위를 벗어나 움직이지 않았습니다: {', '.join(out)}"
                    return
                configure_follower(self.r.bus, self.r.cal)
                self.goal = self.r.raw()
                self._send()                     # 튐 방지: 지금 위치를 목표로 쓴 다음 힘을 준다
                self.r.bus.enable_torque(self.r.ids)
                if (i := self._runs_away()) is not None:
                    self._torque_off()
                    self.message = (f"{KOREAN[i]} 모터가 제자리에 있지 못하고 혼자 돌아 바로 힘을 풀었습니다. 모터가 한 바퀴를 잘못 세고 있습니다. "
                                    "로봇 전원 어댑터를 뽑았다 5초 뒤 다시 꽂고 프로그램을 다시 켜세요.")
                    return
            if kind == "job":
                self.job, self.state, self.message = path[1](), "move", ""
                return
            self.job, self.phase = None, ""
            path[0] = self.goal.copy()
            t, self.segments = time.monotonic(), []
            for a, b in zip(path, path[1:]):
                sec = max(0.4, np.abs(b - a).max() / RAW_PER_DEG / SPEED * np.pi / 2)
                self.segments.append((t, sec, a, b))
                t += sec
            self.state, self.message = "move", ""

    def _advance(self):
        try:
            next(self.job)
            self._send()
        except StopIteration as e:
            self._send()
            self.job, self.phase = None, ""
            self.state, self.message = "hold", e.value or "완료했습니다."
        except FeetechError:
            raise
        except Exception as e:  # 계산이 실패해도 팔은 그 자리를 유지해야 한다
            self._hold(str(e) if isinstance(e, PlanError) else f"프로그램 오류로 멈췄습니다: {type(e).__name__}: {e}")

    # --- 단계별 동작에 쓰는 조각 ---------------------------------------------------
    def glide(self, target, grip=None, min_sec=0.4, speed=None):
        """지금 목표에서 target까지 천천히. grip을 주지 않으면 집게는 그대로."""
        a, b = self.goal.copy(), np.asarray(target, float).copy()
        b[GRIP] = a[GRIP] if grip is None else grip
        sec = max(min_sec, np.abs(b - a)[:GRIP].max() / RAW_PER_DEG / (speed or SPEED) * np.pi / 2,
                  abs(b[GRIP] - a[GRIP]) / RAW_PER_DEG / 60)
        t0 = time.monotonic()
        while (t := time.monotonic() - t0) < sec:
            self.goal = a + (b - a) * (1 - np.cos(np.pi * t / sec)) / 2
            yield
        self.goal = b
        yield

    def wait(self, sec):
        t0 = time.monotonic()
        while time.monotonic() - t0 < sec:
            yield

    def settle(self, sec=0.6):
        """멈춰서 기다린 뒤 처짐을 잰다."""
        yield from self.wait(sec)
        self.sag = self.goal - self.present
        self.sag[GRIP] = 0

    def _step(self, t):
        for t0, sec, a, b in self.segments:
            if t < t0 + sec:
                s = (1 - np.cos(np.pi * np.clip((t - t0) / sec, 0, 1))) / 2  # 부드럽게 출발하고 멈춘다
                self.goal = a + (b - a) * s
                self._send()
                return
        self.goal = self.segments[-1][3].copy()
        self._send()
        self.state, self.message = "hold", "도착했습니다."

    def _runs_away(self):
        """힘을 준 직후 제자리를 벗어나는 관절의 번호. 없으면 None.
        켜진 채 손으로 엔코더의 0을 넘겨 돌리거나 기준(offset)을 바꾸면, 모터가 속으로 세는 위치가 읽히는 값과 한 바퀴 어긋나
        지금 자리를 목표로 줘도 한 바퀴를 돈다 (2026-12-17 실제 기록: 손목 회전이 0.6초에 77도). 전원을 껐다 켜면 풀린다."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.4:
            self.present = self.r.raw()
            off = np.abs(self.present - self.goal)[:GRIP]
            if off.max() > RUNAWAY:
                return int(off.argmax())
            time.sleep(0.01)
        return None

    def _blocked(self) -> str:
        """어느 관절이 얼마나 못 따라갔는지."""
        off = (self.goal - self.present)[:GRIP] / RAW_PER_DEG
        i = int(np.abs(off).argmax())
        self.events.append("목표와 차이(도): " + ", ".join(f"{n} {v:+.0f}" for n, v in zip(JOINT_NAMES, off)))
        return (f"{KOREAN[i]} 관절이 목표보다 {abs(off[i]):.0f}도 덜 움직여 막힌 것으로 보고 멈췄습니다. "
                f"{KOREAN[i]} 쪽에 걸린 물건이나 당겨진 전선이 있는지 보세요.")

    def _end_job(self):
        """하던 동작을 끝낸다. 동작의 뒷정리(finally)가 지금 실행된다."""
        job, self.job, self.phase = self.job, None, ""
        if job:
            job.close()

    def _hold(self, message):
        self._end_job()
        grip = self.goal[GRIP]
        self.goal = self.present + np.clip(self.sag, -4 * RAW_PER_DEG, 4 * RAW_PER_DEG)  # 처진 만큼 더해야 더 내려앉지 않는다
        if self.grip_hold:
            self.goal[GRIP] = grip
        self._send()
        self.state, self.message = "hold", message

    def _send(self):
        out = {}
        for n, i, v in zip(JOINT_NAMES, self.r.ids, self.goal):
            c = self.r.cal[n]
            lo, hi = (0, 4095) if n == "gripper" and self.grip_free else (c.range_min, c.range_max)
            out[i] = int(round(min(hi, max(lo, v))))
        self.r.bus.sync_write("Goal_Position", out)

    def _torque_off(self):
        self._end_job()
        for _ in range(5):
            try:
                self.r.bus.disable_torque(self.r.ids)
                self.state, self.job, self.phase = "off", None, ""
                self.grip_hold, self.sag = False, np.zeros(6)
                return
            except FeetechError as e:
                self.message = f"힘을 풀지 못했습니다. 로봇 전원을 끄세요. ({e})"
                time.sleep(0.05)
        self.state = "error"

    def shutdown(self):
        self.quit.set()
        if self.is_alive():
            self.join(timeout=3)
