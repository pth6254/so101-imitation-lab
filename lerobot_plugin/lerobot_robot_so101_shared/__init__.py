"""LeRobot 플러그인: 보드 하나에 SO-101 리더·팔로워 두 팔.

LeRobot은 이름이 lerobot_robot_ 으로 시작하는 설치 패키지를 자동으로 import합니다
(register_third_party_plugins). import되면 아래 두 type이 등록됩니다.
    so101_follower_shared, so101_leader_shared
"""

from .config_so101_shared import SO101FollowerSharedConfig, SO101LeaderSharedConfig
from .shared_bus import SharedSerialMotorsBus
from .so101_shared import SO101FollowerShared, SO101LeaderShared

__all__ = [
    "SO101FollowerSharedConfig",
    "SO101LeaderSharedConfig",
    "SO101FollowerShared",
    "SO101LeaderShared",
    "SharedSerialMotorsBus",
]
