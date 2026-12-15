"""하드웨어 없이 플러그인 검사: python -m unittest discover -s lerobot_plugin/tests -v"""

import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import rustypot

from lerobot.robots.config import RobotConfig
from lerobot.robots.utils import make_robot_from_config
from lerobot.teleoperators.config import TeleoperatorConfig
from lerobot.teleoperators.utils import make_teleoperator_from_config
from lerobot.utils.import_utils import register_third_party_plugins

register_third_party_plugins()
from lerobot_robot_so101_shared import shared_bus  # noqa: E402

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


class FakeBus:
    opened = []

    def __init__(self, port, baud, timeout, definitions):
        self.port, self.ids, self.closed = port, sorted(definitions), False
        FakeBus.opened.append(self)

    def close(self):
        self.closed = True


def write_calib(d: Path, role: str, arm_id: str, offset: int):
    (d / role).mkdir(parents=True, exist_ok=True)
    cal = {j: {"id": i + 1 + offset, "drive_mode": 0, "homing_offset": 0, "range_min": 1000, "range_max": 3000}
           for i, j in enumerate(JOINTS)}
    (d / role / f"{arm_id}.json").write_text(json.dumps(cal))


class PluginTest(unittest.TestCase):
    def setUp(self):
        FakeBus.opened.clear()
        shared_bus._PORTS.clear()
        self.tmp = tempfile.TemporaryDirectory()
        self.calib = Path(self.tmp.name)
        write_calib(self.calib, "follower", "f", 0)
        write_calib(self.calib, "leader", "l", 6)
        self.env = mock.patch.dict(os.environ, {"SO101_CALIB_DIR": str(self.calib)})
        self.env.start()

    def tearDown(self):
        self.env.stop()
        self.tmp.cleanup()

    def make_pair(self, port="COM9", leader_offset=6):
        fcfg = RobotConfig.get_choice_class("so101_follower_shared")(port=port, id="f")
        lcfg = TeleoperatorConfig.get_choice_class("so101_leader_shared")(port=port, id="l", id_offset=leader_offset)
        return make_robot_from_config(fcfg), make_teleoperator_from_config(lcfg)

    def test_1_types_registered_and_built(self):
        robot, teleop = self.make_pair()
        self.assertEqual(type(robot).__name__, "SO101FollowerShared")
        self.assertEqual(type(teleop).__name__, "SO101LeaderShared")
        self.assertEqual(robot.bus.ids, [1, 2, 3, 4, 5, 6])
        self.assertEqual(teleop.bus.ids, [7, 8, 9, 10, 11, 12])
        # 데이터셋 호환: 공식 so101_follower와 같은 이름·특징
        self.assertEqual(robot.name, "so101_follower")
        self.assertEqual(list(robot.action_features), [f"{j}.pos" for j in JOINTS])
        self.assertEqual(list(teleop.action_features), [f"{j}.pos" for j in JOINTS])

    def test_2_calibration_from_project_dir(self):
        robot, teleop = self.make_pair()
        self.assertEqual(robot.calibration_fpath, self.calib / "follower" / "f.json")
        self.assertEqual(teleop.calibration_fpath, self.calib / "leader" / "l.json")
        self.assertEqual(teleop.calibration["gripper"].id, 12)
        self.assertEqual(robot.bus.calibration["shoulder_pan"].range_min, 1000)

    def test_3_one_port_shared_and_refcounted(self):
        robot, teleop = self.make_pair()
        with mock.patch.object(rustypot, "Bus", FakeBus):
            teleop.bus.connect(handshake=False)
            robot.bus.connect(handshake=False)
            self.assertEqual(len(FakeBus.opened), 1, "포트는 한 번만 열려야 함")
            self.assertEqual(FakeBus.opened[0].ids, list(range(1, 13)))
            self.assertEqual(shared_bus.port_users("COM9"), 2)
            teleop.bus._close()
            self.assertFalse(FakeBus.opened[0].closed, "한 쪽만 닫으면 포트는 열려 있어야 함")
            self.assertTrue(robot.bus.is_connected)
            robot.bus._close()
            self.assertTrue(FakeBus.opened[0].closed)
            self.assertEqual(shared_bus.port_users("COM9"), 0)
            # 다시 열 수 있음
            robot.bus.connect(handshake=False)
            self.assertEqual(len(FakeBus.opened), 2)
            robot.bus._close()

    def test_4_id_clash_rejected(self):
        with self.assertRaises(ValueError):
            self.make_pair(leader_offset=0)

    def test_5_different_ports_independent(self):
        fcfg = RobotConfig.get_choice_class("so101_follower_shared")(port="COM5", id="f")
        lcfg = TeleoperatorConfig.get_choice_class("so101_leader_shared")(port="COM6", id="l", id_offset=0)
        robot, teleop = make_robot_from_config(fcfg), make_teleoperator_from_config(lcfg)
        with mock.patch.object(rustypot, "Bus", FakeBus):
            robot.bus.connect(handshake=False)
            teleop.bus.connect(handshake=False)
            self.assertEqual(len(FakeBus.opened), 2)
            robot.bus._close()
            teleop.bus._close()


if __name__ == "__main__":
    unittest.main()
