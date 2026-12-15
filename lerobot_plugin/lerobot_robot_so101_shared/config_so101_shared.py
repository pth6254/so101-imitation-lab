"""보드 하나(COM 포트 하나)에 리더·팔로워를 함께 쓰는 SO-101 설정.

    --robot.type=so101_follower_shared   (팔로워, 기본 ID 1~6)
    --teleop.type=so101_leader_shared    (리더,   기본 ID 7~12 = id_offset 6)

calibration_dir을 주지 않으면 이 프로젝트의 control_calibration/calibration/{follower,leader}
폴더를 씁니다. 그래서 04_calibrate.py로 만든 my_follower.json / my_leader.json을 그대로 읽습니다.
환경변수 SO101_CALIB_DIR로 바꿀 수 있습니다 (그 아래 follower/, leader/).
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

from lerobot.robots.config import RobotConfig
from lerobot.robots.so_follower.config_so_follower import SOFollowerRobotConfig
from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.so_leader.config_so_leader import SOLeaderTeleopConfig

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def default_calibration_dir(role: str) -> Path:
    base = os.getenv("SO101_CALIB_DIR")
    root = Path(base).expanduser() if base else PROJECT_ROOT / "control_calibration" / "calibration"
    return root / role


@RobotConfig.register_subclass("so101_follower_shared")
@dataclass
class SO101FollowerSharedConfig(SOFollowerRobotConfig):
    # 팔로워 모터 ID = 1~6 + id_offset
    id_offset: int = 0

    def __post_init__(self):
        super().__post_init__()
        if self.calibration_dir is None:
            self.calibration_dir = default_calibration_dir("follower")


@TeleoperatorConfig.register_subclass("so101_leader_shared")
@dataclass
class SO101LeaderSharedConfig(SOLeaderTeleopConfig):
    # 리더 모터 ID = 1~6 + id_offset (보드 하나 구성에서는 6 → ID 7~12)
    id_offset: int = 6

    def __post_init__(self):
        if self.calibration_dir is None:
            self.calibration_dir = default_calibration_dir("leader")
