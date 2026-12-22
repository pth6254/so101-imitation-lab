"""
화면 픽셀 ↔ 로봇 기준 책상 위치(mm) 변환 공통 코드 (02번부터 사용)

  TipReader  팔로워 관절을 읽어 고정 집게 끝의 위치를 계산 (움직이지 않는다. 모터의 캘리브레이션이 파일과 다를 때만 파일 값을 쓴다)
  fit_table  (픽셀, 집게 끝 위치) 쌍으로 변환 계산 + 오차 추정
  TableMap   계산 결과. to_robot(픽셀) → (x, y) mm, to_pixel(x, y) → 픽셀

로봇 좌표: 받침대 기준, 단위 mm. x = 앞, y = 왼쪽, z = 위 (MuJoCo 모델의 baseframe).
책상이 평평하고 카메라와 받침대가 움직이지 않을 때만 맞는다. 하나라도 움직이면 다시 맞춰야 한다.
04·05번은 실행할 때마다 auto_align.py로 스스로 맞춘다. 그 결과에는 카메라 위치(Camera)도 들어 있다.
"""

from __future__ import annotations

import json
import sys
from dataclasses import dataclass, field, replace
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "imitation_learning"))

import cv2
import numpy as np

from il_hw import JOINT_NAMES, bus_args  # il_hw가 control_calibration도 sys.path에 넣는다
from mujoco_arm import DEFAULT_XML, ArmModel, raw_to_qpos
from arm_reference import load_reference, same_arm, settle
from so101_common import load_calibration, local_calibration_path, ensure_motor_calibration, open_bus, read_motor_calibration, save_calibration

MAP_FILE = HERE / "calibration" / "table_map.json"
RAW_PER_DEG = 4095 / 360
TIP_SITE = "static_fingertip"  # 이 표시점을 TOOL_MM으로 옮겨서 쓴다
# 2026-12-17부터 SO-101 기본 그리퍼다: 한쪽은 고정, 다른 쪽만 축을 중심으로 돌며 열린다 (front 카메라로 확인).
# 모델의 모양과 같으므로 기준점은 고정 집게 끝의 안쪽 면이다 (모델의 모양에서 잰 값)
TOOL_MM = (-8.0, 0.0, -104.0)  # gripper 몸체 기준 (mm)
OFFSET_JOINTS = ("shoulder_lift", "elbow_flex", "wrist_flex")  # 03_correct_zero.py가 영점을 보정하는 관절
# 관절 영점이 어긋난 양 (도). 시연 영상 10편을 풀어서 얻었고, 앞 5편과 뒤 5편을 따로 풀어도 팔꿈치는 0.2도 안에서 같다
ARM_ZERO = {"shoulder_lift": -0.2, "elbow_flex": -6.7, "wrist_flex": 2.4}
ROLL_STRAIGHT = 2047            # 집게가 위아래로 벌어지는(움직이는 쪽이 위) 손목 회전 값. 캘리브레이션의 가운데 자세와 같다
BASE_BOTTOM_MM = -2.4          # 모델에서 받침대 바닥(=책상)의 높이
MOVED_PX = 8                   # 받침대가 화면에서 이만큼 움직였으면 좌표를 다시 맞춰야 한다 (약 3.5mm)
MIN_POINTS = 5                 # 4개면 식은 풀리지만 오차를 알 수 없다


@dataclass
class Lens:
    """카메라 렌즈: 초점 거리와 화면 가운데(픽셀), 휨."""
    f: float
    cx: float
    cy: float
    k1: float

    def unproject(self, px) -> np.ndarray:
        """픽셀 → 카메라에서 본 방향 (x/z, y/z)"""
        d = (np.asarray(px, float) - [self.cx, self.cy]) / self.f
        n = d
        for _ in range(6):
            n = d / (1 + self.k1 * (n ** 2).sum(-1, keepdims=True))
        return n

    def project(self, n) -> np.ndarray:
        return n * (1 + self.k1 * (n ** 2).sum(-1, keepdims=True)) * self.f + [self.cx, self.cy]


LENS = Lens(1125.6, 310.0, 233.3, 0.188)  # front 카메라 640x480 (시연 영상 10편에서 구함)


class Camera:
    """받침대 기준 카메라 위치. pose = 회전 벡터 3개 + 이동 3개(mm)."""

    def __init__(self, pose):
        self.pose = np.asarray(pose, float)
        self.rot, _ = cv2.Rodrigues(self.pose[:3])

    def position(self) -> np.ndarray:
        return -self.rot.T @ self.pose[3:]

    def depth(self, xy) -> np.ndarray:
        xy = np.atleast_2d(np.asarray(xy, float))
        return (np.c_[xy, np.full(len(xy), BASE_BOTTOM_MM)] @ self.rot.T + self.pose[3:])[:, 2]

    def to_robot(self, px, height: float = 0.0) -> np.ndarray:
        """픽셀들 → 책상에서 height mm 위 평면의 (x, y)"""
        n = LENS.unproject(np.atleast_2d(np.asarray(px, float)))
        m = np.c_[self.rot[:, 0], self.rot[:, 1], self.rot[:, 2] * (BASE_BOTTOM_MM + height) + self.pose[3:]]
        q = np.c_[n, np.ones(len(n))] @ np.linalg.inv(m).T
        return q[:, :2] / q[:, 2:]

    def to_pixel(self, xy, height: float = 0.0) -> np.ndarray:
        xy = np.atleast_2d(np.asarray(xy, float))
        p = np.c_[xy, np.full(len(xy), BASE_BOTTOM_MM + height)] @ self.rot.T + self.pose[3:]
        return LENS.project(p[:, :2] / p[:, 2:])


def base_corner(rgb) -> tuple[float, float] | None:
    """화면에서 파란 받침대의 오른쪽 아래 모서리 (픽셀). 안 보이면 None.
    카메라나 받침대가 움직였는지 알아보는 기준이다. 팔이 모서리를 가리면 틀릴 수 있다."""
    m = cv2.inRange(cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV), (95, 130, 40), (125, 255, 255))
    m = cv2.copyMakeBorder(m, 20, 0, 20, 0, cv2.BORDER_REPLICATE)  # 화면 끝에 닿은 곳이 깎이지 않게
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((17, 17), np.uint8))[20:, 20:]  # 위로 지나가는 전선을 메운다
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    # 화면 왼쪽 위 끝에 닿아 있는 큰 파란 덩어리 (봉지의 파란 무늬는 제외된다)
    ok = [i for i in range(1, n) if st[i, 1] <= 2 and st[i, 0] < rgb.shape[1] // 2 and st[i, 4] > 2500]
    if not ok:
        return None
    ys, xs = np.where(lab == max(ok, key=lambda i: st[i, 4]))
    k = np.argmax(0.5 * xs + ys)
    return float(xs[k]), float(ys[k])


def load_arm() -> ArmModel:
    """집게 기준점을 실제 집게에 맞춘 로봇 모델."""
    arm = ArmModel(DEFAULT_XML, JOINT_NAMES)
    tip = arm.mj.mj_name2id(arm.model, arm.mj.mjtObj.mjOBJ_SITE, TIP_SITE)
    if tip < 0:
        raise SystemExit(f"로봇 모델에 {TIP_SITE}가 없습니다: {DEFAULT_XML}")
    arm.model.site_pos[tip] = np.array(TOOL_MM) / 1000
    return arm


class CalibrationNeeded(SystemExit):
    """로봇팔을 캘리브레이션해야 쓸 수 있다. 05번은 이때 캘리브레이션 창을 연다."""


HOW_TO = "\n05_pick_place.py를 실행하면 캘리브레이션 창이 열립니다."


class TipReader:
    def __init__(self, cfg, sim: bool = False, offsets: dict[str, float] | None = None, regrip: bool = False):
        """offsets: 관절 영점 보정(도). None이면 ARM_ZERO. regrip: 그리퍼를 다시 잴 수 있는 창이면 True."""
        offsets = ARM_ZERO if offsets is None else offsets
        self.offsets = np.array([offsets.get(n, 0.0) for n in JOINT_NAMES])
        r = cfg.robot
        path = local_calibration_path("follower", r["follower_id"])
        if not path.exists():
            raise CalibrationNeeded("이 로봇팔의 캘리브레이션 값이 없습니다." + HOW_TO)
        self.cal = load_calibration(path)
        if not sim and (ref := load_reference(path)):  # 다른 방법으로 바뀐 파일도 로봇 기준값으로 되돌린다
            self.cal, notes, bad = settle(self.cal, ref)
            if bad:
                raise CalibrationNeeded("캘리브레이션 값이 로봇 기준값과 다릅니다." + HOW_TO + "\n  " + "\n  ".join(bad))
            if not same_arm(self.cal, ref):
                raise CalibrationNeeded("캘리브레이션 값의 조립 상태가 로봇 기준값과 다릅니다." + HOW_TO + "\n  " + "\n  ".join(notes))
            if self.cal != load_calibration(path):
                save_calibration(self.cal, path)
                print("캘리브레이션을 로봇 기준값에 맞췄습니다.", *notes, sep="\n  ")
        g = self.cal["gripper"]
        self.path, self.sim = path, sim
        self.grip_stale = not sim and abs((g.range_min + g.range_max) / 2 - 2047) > 150  # 새로 재면 가운데가 항상 2047이다
        if self.grip_stale and not regrip:
            raise SystemExit("그리퍼를 바꾼 뒤 캘리브레이션을 하지 않았습니다. control_calibration 폴더에서 먼저 실행하세요:\n"
                             f"  python 04_calibrate.py --role follower --port {r['follower_port']} --id {r['follower_id']}")
        self.ids = [self.cal[n].id for n in JOINT_NAMES]
        self.arm = load_arm()
        mj = self.arm.mj
        self.tip = mj.mj_name2id(self.arm.model, mj.mjtObj.mjOBJ_SITE, TIP_SITE)
        self.base = mj.mj_name2id(self.arm.model, mj.mjtObj.mjOBJ_SITE, "baseframe")
        if min(self.tip, self.base) < 0:
            raise SystemExit(f"로봇 모델에 {TIP_SITE} 또는 baseframe이 없습니다: {DEFAULT_XML}")
        if sim:
            from sim_serial import default_so101
            ms = default_so101(wiggle=False)
            if (a := g.range_min + g.homing_offset) % 4096 < (b := g.range_max + g.homing_offset) % 4096:
                ms[5].mech_min, ms[5].mech_max, ms[5].hard_stops = a % 4096 - 8, b % 4096 + 8, True  # 집게가 닫히고 열리는 끝
            self.bus = open_bus("sim", bus_args(), sim_motors=ms)
        else:
            self.bus = open_bus(r["follower_port"], bus_args())
        try:
            if miss := [i for i in self.ids if not self.bus.ping(i)]:
                raise SystemExit(f"팔로워 모터 {miss}가 응답하지 않습니다 (전원·케이블 확인)")
            if not sim:
                if self.torque_on():       # 힘이 들어간 채로 쓰면 팔이 떨어진다
                    raise SystemExit("모터에 이미 힘이 들어가 있습니다. 팔을 받치고 로봇 전원을 껐다 켠 뒤 다시 실행하세요.")
                # 모터에는 마지막에 캘리브레이션한 값이 남아 있다. 여러 관절이 다르면 다른 팔이므로 이 팔의 값을 덮어쓰지 않는다
                own = read_motor_calibration(self.bus, self.cal)
                if sum(own[n] != self.cal[n] for n in JOINT_NAMES[:5]) >= 3:
                    raise CalibrationNeeded("모터에 저장된 값이 이 컴퓨터의 값과 다릅니다. 로봇팔이 바뀐 것 같습니다." + HOW_TO)
                if self.grip_stale:        # 다시 잴 때까지 그리퍼가 엉뚱한 범위로 끌려가지 않게 제한을 푼다
                    self.cal["gripper"] = replace(g, range_min=0, range_max=4095)
                ensure_motor_calibration(self.bus, self.cal, "팔로워")
        except BaseException:
            self.close()
            raise

    def grip_pct(self, raw) -> float:
        """집게가 벌어진 정도 (%). 0 = 다물었음."""
        c = self.cal["gripper"]
        return (float(raw[5]) - c.range_min) / (c.range_max - c.range_min) * 100

    def torque_on(self) -> bool:
        return any(self.bus.sync_read("Torque_Enable", self.ids).values())

    def raw(self) -> np.ndarray:
        v = self.bus.sync_read("Present_Position", self.ids)
        return np.array([v[i] for i in self.ids], dtype=float)

    def tips(self, raws, off) -> np.ndarray:
        """OFFSET_JOINTS의 영점 보정값을 바꿔 가며 여러 자세의 집게 끝을 계산."""
        self.offsets = np.array([dict(zip(OFFSET_JOINTS, off)).get(n, 0.0) for n in JOINT_NAMES])
        return np.array([self.tip_of(x) for x in raws])

    def tip_of(self, raw) -> np.ndarray:
        """모터 값 → 집게 끝 (x, y, z) mm, 받침대 기준."""
        # 몸통 관절은 모델 한계로 자르지 않는다 (실제 팔이 한계를 조금 넘을 수 있고, 자르면 위치가 틀린다)
        free = (-np.pi, np.pi)
        # 그리퍼는 다문 각도에서 시작해 모터가 돈 만큼 벌어진다 (실제로는 모델보다 20도쯤 더 벌어진다)
        g, shut = self.cal["gripper"], self.arm.range["gripper"][0]
        grip = (shut, shut + np.radians((g.range_max - g.range_min) / RAW_PER_DEG) if not self.grip_stale else shut + 1)
        q = {n: raw_to_qpos(n, float(v), self.cal[n], grip if n == "gripper" else free, False)[0]
             for n, v in zip(JOINT_NAMES, np.asarray(raw, dtype=float) + self.offsets * RAW_PER_DEG)}
        self.arm.set_pose(q)
        d = self.arm.data
        rot = d.site_xmat[self.base].reshape(3, 3)
        return rot.T @ (d.site_xpos[self.tip] - d.site_xpos[self.base]) * 1000.0

    def close(self):
        self.bus.close()


def _homography(px: np.ndarray, xy: np.ndarray) -> np.ndarray | None:
    h, _ = cv2.findHomography(px.astype(np.float64), xy.astype(np.float64), 0)
    return h if h is not None and np.isfinite(h).all() else None


def _apply(h: np.ndarray, pts) -> np.ndarray:
    return cv2.perspectiveTransform(np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2), h).reshape(-1, 2)


@dataclass
class TableMap:
    h: np.ndarray                   # 픽셀 → mm
    size: tuple[int, int]           # 카메라 해상도 (폭, 높이)
    table_z: float                  # 점을 찍을 때 집게 끝 높이의 중앙값 (mm)
    errors: list[float] = field(default_factory=list)  # 점마다: 그 점을 빼고 계산했을 때의 오차 (mm)
    z_spread: float = 0.0           # 집게 끝 높이의 최대 - 최소 (mm)
    points: list[dict] = field(default_factory=list)
    created: str = ""
    offsets: dict[str, float] = field(default_factory=dict)  # 관절 영점 보정 (도)
    base_px: list[float] | None = None  # 좌표를 맞출 때 화면에서 받침대 모서리의 위치
    camera: Camera | None = None        # 자동으로 맞춘 결과면 카메라 위치 (h보다 정확하다)
    tool: tuple = TOOL_MM               # 점을 찍을 때의 집게 기준점. 그리퍼를 바꾸면 달라진다

    def moved_px(self, rgb) -> float | None:
        """좌표를 맞춘 뒤 카메라나 받침대가 움직인 양 (픽셀). 확인할 수 없으면 None."""
        now = base_corner(rgb) if self.base_px else None
        return None if now is None else float(np.hypot(now[0] - self.base_px[0], now[1] - self.base_px[1]))

    def to_robot(self, px, height: float = 0.0) -> tuple[float, float]:
        """height: 보이는 것이 책상에서 떠 있는 높이 (mm). 카메라 위치를 알 때만 쓰인다."""
        x, y = self.camera.to_robot(px, height)[0] if self.camera else _apply(self.h, [px])[0]
        return float(x), float(y)

    def to_pixel(self, xy, height: float = 0.0) -> tuple[float, float]:
        u, v = self.camera.to_pixel(xy, height)[0] if self.camera else _apply(np.linalg.inv(self.h), [xy])[0]
        return float(u), float(v)

    def turn_scale(self) -> tuple[np.ndarray, float]:
        """화면 방향 → 로봇 방향(2x2)과 한 픽셀의 크기(mm).
        카메라가 거의 수직이라 물체의 크기·방향은 이것으로 재는 편이 h보다 덜 휜다."""
        px = np.array([p["px"] for p in self.points], float)
        xy = np.array([p["tip"][:2] for p in self.points], float)
        a, b = px - px.mean(0), xy - xy.mean(0)
        u, s, vt = np.linalg.svd(a.T @ b)
        return (u @ vt).T, float(s.sum() / (a ** 2).sum())

    def refit(self, reader: "TipReader") -> "TableMap":
        """찍어 둔 관절값으로 집게 끝을 다시 계산한 결과. 집게 길이나 영점 보정을 고친 뒤에도 예전 결과를 쓸 수 있다."""
        if not all(p.get("raw") for p in self.points):
            raise SystemExit("관절값이 없는 이전 결과입니다. 02_align_table.py로 다시 찍으세요.")
        if tuple(self.tool) != TOOL_MM and not getattr(reader, "sim", False):
            raise SystemExit("그리퍼를 바꾸기 전에 찍은 결과입니다. 02_align_table.py로 다시 찍으세요.")
        new = fit_table([{**p, "tip": reader.tip_of(p["raw"]).tolist()} for p in self.points], self.size)
        new.offsets = {n: float(v) for n, v in zip(JOINT_NAMES, reader.offsets) if n in OFFSET_JOINTS}
        new.base_px = self.base_px
        return new

    def save(self, path: Path = MAP_FILE, *, keep_old: bool = True):
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists() and keep_old:
            path.rename(path.with_name(f"{path.stem}_{datetime.now():%Y%m%d_%H%M%S_%f}.json"))
        path.write_text(json.dumps({
            "h": self.h.tolist(), "size": list(self.size), "table_z": self.table_z, "errors": self.errors,
            "z_spread": self.z_spread, "points": self.points, "created": self.created, "offsets": self.offsets,
            "base_px": self.base_px, "tool": list(self.tool), "camera": self.camera.pose.tolist() if self.camera else None,
        }, ensure_ascii=False, indent=2), encoding="utf-8")

    @classmethod
    def load(cls, path: Path = MAP_FILE) -> "TableMap":
        if not path.exists():
            raise SystemExit(f"좌표 맞추기 결과가 없습니다: {path}\n  02_align_table.py를 먼저 실행하세요.")
        j = json.loads(path.read_text(encoding="utf-8"))
        return cls(np.array(j["h"]), tuple(j["size"]), j["table_z"], j["errors"], j["z_spread"],
                   j["points"], j["created"], j.get("offsets", {}), j.get("base_px"),
                   Camera(j["camera"]) if j.get("camera") else None, tuple(j.get("tool", ())))


def fit_table(points: list[dict], size: tuple[int, int]) -> TableMap:
    """points: [{"px": [u, v], "tip": [x, y, z]}]. 문제가 있으면 ValueError."""
    if len(points) < MIN_POINTS:
        raise ValueError(f"점이 {MIN_POINTS}개 이상 필요합니다 (지금 {len(points)}개)")
    px = np.array([p["px"] for p in points], dtype=float)
    tip = np.array([p["tip"] for p in points], dtype=float)
    area = cv2.contourArea(cv2.convexHull(px.astype(np.float32))) / (size[0] * size[1])
    if area < 0.05:
        raise ValueError("점들이 한곳에 몰렸거나 한 줄에 있습니다. 더 넓게 퍼뜨려 주세요.")
    h = _homography(px, tip[:, :2])
    if h is None:
        raise ValueError("계산하지 못했습니다. 점을 더 넓게 퍼뜨려 주세요.")
    errors = []
    for i in range(len(points)):  # 한 점씩 빼고 계산해 그 점을 맞혀 본다 (실제 오차에 가까운 값)
        keep = np.arange(len(points)) != i
        hi = _homography(px[keep], tip[keep, :2])
        errors.append(float("inf") if hi is None else float(np.linalg.norm(_apply(hi, [px[i]])[0] - tip[i, :2])))
    return TableMap(h, tuple(size), float(np.median(tip[:, 2])), errors, float(np.ptp(tip[:, 2])),
                    points, datetime.now().isoformat(timespec="seconds"))
