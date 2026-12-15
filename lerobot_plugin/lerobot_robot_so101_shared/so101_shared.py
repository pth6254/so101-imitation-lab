"""SO-101 팔로워·리더: 공식 SOFollower/SOLeader와 같고, 버스만 SharedSerialMotorsBus를 씁니다."""

from __future__ import annotations

from lerobot.cameras import make_cameras_from_configs
from lerobot.motors import Motor, MotorNormMode
from lerobot.robots.robot import Robot
from lerobot.robots.so_follower.so_follower import SOFollower
from lerobot.teleoperators.so_leader.so_leader import SOLeader
from lerobot.teleoperators.teleoperator import Teleoperator

from .config_so101_shared import SO101FollowerSharedConfig, SO101LeaderSharedConfig
from .shared_bus import SharedSerialMotorsBus

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")


def _motors(id_offset: int, use_degrees: bool) -> dict[str, Motor]:
    body = MotorNormMode.DEGREES if use_degrees else MotorNormMode.RANGE_M100_100
    return {
        name: Motor(i + 1 + id_offset, "sts3215", MotorNormMode.RANGE_0_100 if name == "gripper" else body)
        for i, name in enumerate(JOINTS)
    }


class SO101FollowerShared(SOFollower):
    """보드를 리더와 함께 쓰는 SO-101 팔로워.

    name을 공식과 같은 "so101_follower"로 두어, 녹화한 데이터셋의 robot_type이
    공식 lerobot-record로 만든 것과 같게 합니다. (캘리브레이션 위치는 config의 calibration_dir)
    """

    config_class = SO101FollowerSharedConfig
    name = "so101_follower"

    def __init__(self, config: SO101FollowerSharedConfig):
        Robot.__init__(self, config)
        self.config = config
        self.bus = SharedSerialMotorsBus(
            port=config.port,
            motors=_motors(config.id_offset, config.use_degrees),
            calibration=self.calibration,
        )
        self.cameras = make_cameras_from_configs(config.cameras)


class SO101LeaderShared(SOLeader):
    """보드를 팔로워와 함께 쓰는 SO-101 리더 (기본 ID 7~12)."""

    config_class = SO101LeaderSharedConfig
    name = "so101_leader"

    def __init__(self, config: SO101LeaderSharedConfig):
        Teleoperator.__init__(self, config)
        self.config = config
        self.bus = SharedSerialMotorsBus(
            port=config.port,
            motors=_motors(config.id_offset, config.use_degrees),
            calibration=self.calibration,
        )
