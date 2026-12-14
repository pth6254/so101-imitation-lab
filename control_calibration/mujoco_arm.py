"""
MuJoCo SO-101 모델 공통 코드 (07_mujoco_preview.py와 Qt UI가 함께 사용)

  raw_to_qpos : 모터 raw → MuJoCo 관절 각도 (LeRobot degrees 정규화와 같은 기준)
  ArmModel    : 모델 로드, 관절 주소를 이름으로 찾기, 자세 반영 (물리 스텝 없이)

모델 assets/so101_new_calib.xml과 meshes는 09_10장 자료에서 복사한 것이다.
'new_calib'은 LeRobot 새 캘리브레이션 기준(가동 범위 가운데 = 0 rad)으로 만든 모델이다.
"""

from __future__ import annotations

import math
from pathlib import Path

from so101_common import GRIPPER, JointCalibration, normalize

HERE = Path(__file__).resolve().parent
DEFAULT_XML = HERE / "assets" / "scene.xml"
SHORT = {"shoulder_pan": "pan", "shoulder_lift": "lift", "elbow_flex": "elbow",
         "wrist_flex": "wflex", "wrist_roll": "wroll", "gripper": "grip"}


def raw_to_qpos(name: str, raw: int, c: JointCalibration, jnt_range: tuple[float, float],
                flip: bool) -> tuple[float, float]:
    """반환: (MuJoCo 관절 값[rad], 사람이 읽는 값[도 또는 %])."""
    lo, hi = jnt_range
    if name == GRIPPER:
        pct = normalize(raw, c, "range_0_100")          # drive_mode 반영
        if flip:
            pct = 100.0 - pct
        return lo + pct / 100.0 * (hi - lo), pct
    deg = normalize(raw, c, "degrees")                  # 가운데 = 0도
    if c.drive_mode:
        deg = -deg
    if flip:
        deg = -deg
    q = math.radians(deg)
    return min(hi, max(lo, q)), deg


class ArmModel:
    """MuJoCo 모델과 관절 주소 (10장 runtime.MujocoFollower처럼 이름으로 찾는다)."""

    def __init__(self, xml: Path, joints: list[str]):
        import mujoco
        self.mj = mujoco
        self.model = mujoco.MjModel.from_xml_path(str(xml))
        self.data = mujoco.MjData(self.model)
        self.qadr, self.range, self.act = {}, {}, {}
        for n in joints:
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, n)
            if jid < 0:
                raise ValueError(f"MuJoCo 모델에 관절 '{n}'이 없습니다: {xml}")
            self.qadr[n] = int(self.model.jnt_qposadr[jid])
            self.range[n] = tuple(float(v) for v in self.model.jnt_range[jid])
            aid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, n)
            if aid >= 0:
                self.act[n] = aid
        mujoco.mj_forward(self.model, self.data)

    def set_pose(self, q: dict[str, float]):
        for n, v in q.items():
            self.data.qpos[self.qadr[n]] = v
            if n in self.act:
                self.data.ctrl[self.act[n]] = v
        self.data.qvel[:] = 0.0
        self.mj.mj_forward(self.model, self.data)  # 물리 스텝 없이 자세만 반영
