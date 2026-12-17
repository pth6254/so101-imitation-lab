"""
하드웨어 없이 돌리는 시험 (가상 SO-101 사용)

    python -m unittest discover -s tests -v      (control_calibration 폴더에서)
"""

import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from feetech_bus import (  # noqa: E402
    FeetechBus, checksum, decode_sign_magnitude, encode_sign_magnitude, make_packet,
)
from sim_serial import SimMotor, default_so101  # noqa: E402
from so101_common import JointCalibration, load_calibration, normalize, unnormalize  # noqa: E402


class TestProtocol(unittest.TestCase):
    def test_ping_packet(self):
        # Feetech 문서의 PING 예: FF FF 01 02 01 FB
        self.assertEqual(make_packet(1, 0x01, []).hex(" "), "ff ff 01 02 01 fb")

    def test_checksum(self):
        self.assertEqual(checksum([1, 4, 2, 56, 2]), (~(1 + 4 + 2 + 56 + 2)) & 0xFF)

    def test_sign_magnitude_offset(self):
        self.assertEqual(encode_sign_magnitude(-655, 11), 0x800 | 655)
        self.assertEqual(decode_sign_magnitude(0x800 | 655, 11), -655)
        self.assertEqual(encode_sign_magnitude(143, 11), 143)
        # 원본 07 코드 방식(2의 보수)은 다른 값을 쓴다 → 모터가 엉뚱한 offset으로 해석
        self.assertNotEqual((-655) & 0xFFFF, encode_sign_magnitude(-655, 11))
        with self.assertRaises(ValueError):
            encode_sign_magnitude(2048, 11)


class TestNormalize(unittest.TestCase):
    c = JointCalibration(id=1, drive_mode=0, homing_offset=0, range_min=1000, range_max=3000)

    def test_m100(self):
        self.assertAlmostEqual(normalize(1000, self.c, "range_m100_100"), -100)
        self.assertAlmostEqual(normalize(3000, self.c, "range_m100_100"), 100)
        self.assertAlmostEqual(normalize(5000, self.c, "range_m100_100"), 100)  # clamp

    def test_drive_mode(self):
        inv = JointCalibration(1, 1, 0, 1000, 3000)
        self.assertAlmostEqual(normalize(1000, inv, "range_m100_100"), 100)
        self.assertAlmostEqual(normalize(1000, inv, "range_0_100"), 100)
        self.assertEqual(unnormalize(100, inv, "range_m100_100"), 1000)

    def test_roundtrip(self):
        for mode in ("range_m100_100", "range_0_100", "degrees"):
            for raw in (1000, 1500, 2047, 2999):
                v = normalize(raw, self.c, mode)
                self.assertLessEqual(abs(unnormalize(v, self.c, mode) - raw), 1, (mode, raw))

    def test_degrees(self):
        self.assertAlmostEqual(normalize(2000, self.c, "degrees"), 0)
        self.assertAlmostEqual(normalize(2000 + 4095 // 4, self.c, "degrees"), 90, places=0)


class TestSimBus(unittest.TestCase):
    def make(self, motors=None):
        return FeetechBus("sim", sim_motors=motors if motors is not None else default_so101(wiggle=False))

    def test_read_write_sync(self):
        bus = self.make()
        self.assertEqual(bus.broadcast_ping(), [1, 2, 3, 4, 5, 6])
        pos = bus.sync_read("Present_Position", [1, 2, 3, 4, 5, 6])
        self.assertEqual(len(pos), 6)
        self.assertEqual(bus.read(1, "Model_Number"), 777)

    def test_homing_offset_and_lock(self):
        m = SimMotor(1, actual=2500)
        bus = self.make([m])
        bus.write(1, "Homing_Offset", 2500 - 2047)  # Lock=1 → EEPROM 쓰기 무시
        self.assertEqual(bus.read(1, "Homing_Offset"), 0)
        bus.disable_torque([1])  # Lock 0
        bus.write_and_verify(1, "Homing_Offset", -300)
        self.assertEqual(bus.read(1, "Homing_Offset"), -300)
        self.assertEqual(bus.read(1, "Present_Position"), 2800)

    def test_goal_position_respects_limits(self):
        m = SimMotor(1, actual=2048)
        bus = self.make([m])
        bus.disable_torque([1])
        bus.write(1, "Min_Position_Limit", 1000)
        bus.write(1, "Max_Position_Limit", 3000)
        bus.enable_torque([1])
        bus.sync_write("Goal_Position", {1: 3500})
        self.assertEqual(bus.read(1, "Present_Position"), 3000)


class TestController(unittest.TestCase):
    """Qt UI가 쓰는 통신 컨트롤러 (화면 없이 시험)."""

    def wait(self, c, cond, timeout=3.0):
        end = time.time() + timeout
        while time.time() < end:
            s = c.snapshot()
            if cond(s):
                return s
            time.sleep(0.05)
        self.fail(f"조건 미충족: {c.snapshot()}")

    def test_torque_target_ramp_and_estop(self):
        from so101_controller import Controller
        c = Controller()
        try:
            c.submit("connect", port="sim")
            self.wait(c, lambda s: s["connected"] and all(m["samples"] >= 5 for m in s["motors"]))
            c.submit("torque", id=1, on=True)
            s = self.wait(c, lambda s: s["motors"][0]["torque"])
            start = s["motors"][0]["pos"]
            self.assertEqual(s["motors"][0]["target"], start)  # 켜는 순간 목표 = 현재 위치
            c.submit("target", id=1, value=9999)  # 범위 밖 → 4095로 제한
            s = self.wait(c, lambda s: s["motors"][0]["target"] == 4095)
            self.assertLess(s["motors"][0]["goal"], 4095)  # 한 번에 가지 않고 서서히
            self.wait(c, lambda s: s["motors"][0]["pos"] == 4095)
            c.submit("target", id=2, value=100)  # 토크 OFF 축은 거부
            c.estop()
            self.wait(c, lambda s: not any(m["torque"] for m in s["motors"]))
        finally:
            c.close()


def run(script, *args, env_extra=None):
    env = dict(os.environ, **(env_extra or {}))
    return subprocess.run([sys.executable, str(ROOT / script), *args], capture_output=True, text=True,
                          encoding="utf-8", errors="replace", env=env, cwd=ROOT, timeout=120)


def _load_script(name):
    """숫자로 시작하는 스크립트(04_calibrate.py 등)를 모듈로 불러온다."""
    import importlib.util
    spec = importlib.util.spec_from_file_location(name.replace(".py", "").lstrip("0123456789_"), ROOT / name)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestSaveAndChecks(unittest.TestCase):
    def test_save_calibration_backup(self):
        from so101_common import BACKUP_DIR_NAME, save_calibration
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "follower" / "arm.json"
            c1 = {"shoulder_pan": JointCalibration(1, 0, 10, 800, 3300)}
            c2 = {"shoulder_pan": JointCalibration(1, 0, 20, 900, 3200)}
            self.assertIsNone(save_calibration(c1, path))      # 처음엔 백업 없음
            b1 = save_calibration(c2, path)
            b2 = save_calibration(c2, path)                     # 같은 초에 또 저장해도 덮어쓰지 않음
            self.assertEqual(b1.parent.name, BACKUP_DIR_NAME)
            self.assertNotEqual(b1, b2)
            self.assertEqual(load_calibration(b1)["shoulder_pan"].homing_offset, 10)
            self.assertEqual(load_calibration(path)["shoulder_pan"].homing_offset, 20)
            # 임시 파일이 남지 않고, 본 폴더의 *.json은 원본 하나뿐 (UI 목록에 백업이 섞이지 않음)
            self.assertEqual([p.name for p in path.parent.glob("*.json")], ["arm.json"])
            self.assertEqual(list(path.parent.glob("*.tmp")), [])

    def test_check_ranges(self):
        cal = _load_script("04_calibrate.py")
        kinds = lambda lo, hi: sorted({k for k, _ in cal.check_ranges({"j": lo}, {"j": hi})})
        self.assertEqual(kinds(800, 3300), [])                  # 정상
        self.assertEqual(kinds(1950, 2100), ["range"])          # 너무 좁음
        self.assertEqual(kinds(2100, 3300), ["center"])         # 가운데가 범위 밖
        self.assertEqual(kinds(2010, 3300), ["center"])         # 가운데가 끝에 너무 가까움
        self.assertEqual(kinds(2047, 2047), ["center", "range"])
        with self.assertRaises(SystemExit):                     # --auto면 묻지 않고 실패
            cal.ask_retry([("range", "x")], auto=True, force=False)
        self.assertEqual(cal.ask_retry([("center", "x")], auto=True, force=True), "save")

    def test_check_ranges_auto_checks(self):
        cal = _load_script("04_calibrate.py")
        kinds = lambda *a, **k: sorted({kind for kind, _ in cal.check_ranges(*a, **k)})
        # 1) 경계 넘김: 이번 리더 elbow_flex 실제 사례 (1~4089)
        self.assertEqual(kinds({"elbow_flex": 1}, {"elbow_flex": 4089}), ["wrap"])
        # 측정 중 값이 튄 관절 (wrapped)
        self.assertEqual(kinds({"elbow_flex": 900}, {"elbow_flex": 3100}, {"elbow_flex"}), ["wrap"])
        # 2) 관절별 정상 범위 폭
        self.assertEqual(kinds({"elbow_flex": 805}, {"elbow_flex": 3043}), [])          # 실제 팔로워 값
        self.assertEqual(kinds({"elbow_flex": 1500}, {"elbow_flex": 2700}), ["range"])  # 1200: 덜 움직임
        self.assertEqual(kinds({"wrist_roll": 0}, {"wrist_roll": 3000}), [])           # 표에 없는 관절은 폭 검사 안 함
        # 3) 이전 캘리브레이션과 가운데 기준 비교
        from so101_common import JointCalibration
        old = {"elbow_flex": JointCalibration(3, 0, -373, 805, 3043)}
        ok = dict(mins={"elbow_flex": 805}, maxs={"elbow_flex": 3043})
        self.assertEqual(kinds(ok["mins"], ok["maxs"], (), {"elbow_flex": -300}, old), [])
        self.assertEqual(kinds(ok["mins"], ok["maxs"], (), {"elbow_flex": 600}, old), ["center"])
        # 그리퍼는 자동으로 가운데를 다시 잡으므로 비교하지 않음
        oldg = {"gripper": JointCalibration(6, 0, 1837, 2025, 3556)}
        self.assertEqual(kinds({"gripper": 1300}, {"gripper": 2800}, (), {"gripper": 0}, oldg), [])
        # 경계 넘김은 --force로도 저장 불가
        with self.assertRaises(SystemExit):
            cal.ask_retry([("wrap", "x")], auto=False, force=True)

    def test_check_pair_compare(self):
        pair = _load_script("10_check_pair.py")
        from so101_common import JOINTS, JointCalibration
        mk = lambda base: {j: JointCalibration(base + k + 1, 0, 0, 1000, 3000) for k, j in enumerate(JOINTS)}
        lcal, fcal = mk(6), mk(0)
        same = {j: 2100 for j in JOINTS}
        self.assertTrue(all(r[3] for r in pair.compare(lcal, fcal, same, same).values()))
        bad = dict(same, elbow_flex=140)                         # 리더 팔꿈치 경계 넘김 사례
        rows = pair.compare(lcal, fcal, bad, same)
        self.assertFalse(rows["elbow_flex"][3])
        self.assertEqual([j for j, r in rows.items() if not r[3]], ["elbow_flex"])


class TestArmReference(unittest.TestCase):
    """2026-12-17 실제 값: 캘리브레이션을 잘못 해도 로봇의 0도와 양 끝이 바뀌지 않아야 한다."""
    ROWS = {"shoulder_pan": (259, 545, 3292), "shoulder_lift": (1005, 776, 3318), "elbow_flex": (-373, 805, 3043),
            "wrist_flex": (664, 706, 3093), "wrist_roll": (1372, 0, 4095), "gripper": (-738, 1302, 2793)}

    def mk(self, **over):
        from so101_common import JOINTS, JointCalibration
        return {n: JointCalibration(JOINTS[n], 0, *(over.get(n) or v)) for n, v in self.ROWS.items()}

    def test_bad_measurements_are_corrected(self):
        from arm_reference import same_arm, settle
        ref = self.mk()
        short = self.mk(shoulder_pan=(122, 682, 3419), shoulder_lift=(914, 1039, 3386), elbow_flex=(-372, 806, 2593),
                        wrist_flex=(521, 868, 3206), wrist_roll=(1491, 0, 4095), gripper=(-740, 1304, 2791))
        flip = self.mk(shoulder_pan=(199, 611, 3355), shoulder_lift=(961, 816, 3379), elbow_flex=(-351, 788, 3012),
                       wrist_flex=(625, 762, 3103), wrist_roll=(-676, 0, 4095))
        for new, word in ((short, "elbow_flex"), (flip, "wrist_roll")):
            out, notes, bad = settle(new, ref)
            self.assertTrue(same_arm(out, ref) and not bad)
            self.assertTrue(any(word in t for t in notes), notes)
            self.assertEqual(out["gripper"], new["gripper"])           # 그리퍼는 새로 잰 값

    def test_reassembled(self):
        from arm_reference import settle
        ref = self.mk()
        # 모터를 20도(228) 어긋나게 다시 조립: 0도와 양 끝이 함께 옮겨 간다
        out, notes, bad = settle(self.mk(elbow_flex=(-100, 805 + 228 - 273, 3043 + 228 - 273)), ref)
        e = out["elbow_flex"]
        self.assertEqual((e.homing_offset, e.range_min, e.range_max), (-373 + 228, 805, 3043))
        self.assertTrue(notes and not bad)
        # 한쪽 끝만 크게 벗어남: 판단할 수 없으니 저장하지 않는다
        self.assertTrue(settle(self.mk(elbow_flex=(-373, 805, 3400)), ref)[2])
        # 그리퍼를 다시 달았다고 답하면 새 손목 자세가 기준이 된다
        self.assertEqual(settle(self.mk(wrist_roll=(-676, 0, 4095)), ref, True)[0]["wrist_roll"].homing_offset, -676)

    def test_calibrate_script(self):
        with tempfile.TemporaryDirectory() as tmp:
            env = {"SO101_CALIB_DIR": tmp, "PYTHONIOENCODING": "utf-8"}
            from arm_reference import load_reference, reference_path, same_arm
            from so101_common import load_calibration, save_calibration
            path = Path(tmp) / "follower" / "simR.json"
            save_calibration(self.mk(), path)
            save_calibration(self.mk(), reference_path(path))
            r = run("04_calibrate.py", "--role", "follower", "--port", "sim", "--id", "simR", "--auto", "2", env_extra=env)
            out = r.stdout + r.stderr
            self.assertEqual(r.returncode, 0, out)
            self.assertIn("그리퍼만 잽니다", out)
            new = load_calibration(path)
            self.assertTrue(same_arm(new, load_reference(path)), out)
            self.assertNotEqual(new["gripper"], self.mk()["gripper"])


class TestMujocoPreview(unittest.TestCase):
    def setUp(self):
        try:
            import mujoco  # noqa: F401
        except ImportError:
            self.skipTest("mujoco 미설치")
        self.prev = _load_script("07_mujoco_preview.py")

    def test_raw_to_qpos(self):
        import math
        f = self.prev.raw_to_qpos
        c = JointCalibration(1, 0, 0, 1000, 3000)                # 가운데 = 2000
        self.assertAlmostEqual(f("shoulder_pan", 2000, c, (-1.9, 1.9), False)[0], 0.0)
        q, deg = f("shoulder_pan", 2000 + 4095 // 4, c, (-1.9, 1.9), False)
        self.assertAlmostEqual(deg, 90.0, delta=0.1)
        self.assertAlmostEqual(q, math.radians(90.0), delta=0.01)
        self.assertAlmostEqual(f("shoulder_pan", 2000 + 4095 // 4, c, (-1.9, 1.9), True)[1], -90.0, delta=0.1)
        cd = JointCalibration(1, 1, 0, 1000, 3000)               # drive_mode=1 → 반대 방향
        self.assertAlmostEqual(f("shoulder_pan", 2500, cd, (-1.9, 1.9), False)[1],
                               -f("shoulder_pan", 2500, c, (-1.9, 1.9), False)[1])
        self.assertEqual(f("shoulder_pan", 4095, c, (-1.9, 1.9), False)[0], 1.9)   # 모델 범위로 제한
        g = JointCalibration(6, 0, 0, 1500, 2500)
        self.assertAlmostEqual(f("gripper", 1500, g, (-0.2, 1.8), False)[0], -0.2)
        self.assertAlmostEqual(f("gripper", 2500, g, (-0.2, 1.8), False)[0], 1.8)
        self.assertAlmostEqual(f("gripper", 2000, g, (-0.2, 1.8), False)[1], 50.0)

    def test_model_and_headless_run(self):
        from so101_common import JOINTS
        arm = self.prev.ArmModel(self.prev.DEFAULT_XML, list(JOINTS))
        arm.set_pose({"elbow_flex": 0.5})
        self.assertAlmostEqual(arm.data.qpos[arm.qadr["elbow_flex"]], 0.5)
        r = run("07_mujoco_preview.py", "--port", "sim", "--no-viewer", "--duration", "1.5",
                env_extra={"PYTHONIOENCODING": "utf-8"})
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("읽기 전용", r.stdout)
        r = run("07_mujoco_preview.py", "--port", "sim", "--no-viewer", "--duration", "1", "--flip", "elbow",
                env_extra={"PYTHONIOENCODING": "utf-8"})
        self.assertNotEqual(r.returncode, 0)                    # 잘못된 관절 이름


class TestQtPreview(unittest.TestCase):
    def test_widget_pose_and_render(self):
        try:
            import mujoco  # noqa: F401
            from PySide6.QtWidgets import QApplication
        except ImportError:
            self.skipTest("mujoco 또는 PySide6 미설치")
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        app = QApplication.instance() or QApplication([])
        from mujoco_view import MujocoView
        v = MujocoView()
        if not v.available:
            self.skipTest(f"그래픽 초기화 실패: {v.error}")
        v.resize(400, 300)
        v.show()
        motors = [dict(id=1, name="shoulder_pan", pos=2000 + 4095 // 4, lo=1000, hi=3000, drive_mode=0),
                  dict(id=6, name="gripper", pos=2000, lo=1500, hi=2500, drive_mode=0),
                  dict(id=3, name="elbow_flex", pos=None, lo=0, hi=4095, drive_mode=0)]
        v.update_motors(motors, connected=True)
        self.assertAlmostEqual(v.values["shoulder_pan"], 90.0, delta=0.1)
        self.assertAlmostEqual(v.values["gripper"], 50.0, delta=0.1)
        self.assertIn("elbow_flex", v.status)                  # 읽기 실패한 관절 표시
        v.set_flips({"shoulder_pan"})
        v.update_motors(motors, connected=True)
        self.assertAlmostEqual(v.values["shoulder_pan"], -90.0, delta=0.1)
        v._render_if_dirty()
        self.assertIsNotNone(v.image)
        v.update_motors([], connected=False)                    # 연결 해제 → 0 rad 자세
        self.assertEqual(v.values, {})
        v.close_renderer()
        app.processEvents()


class TestScriptsOnSim(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.env = {"SO101_CALIB_DIR": cls.tmp.name, "PYTHONIOENCODING": "utf-8"}

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_1_setup_motors(self):
        r = run("02_setup_motors.py", "--role", "follower", "--port", "sim", "--auto", env_extra=self.env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("'gripper' 모터 ID를 6로 설정", r.stdout)
        self.assertIn("'shoulder_pan' 모터 ID를 1로 설정", r.stdout)

    def test_2_calibrate_and_teleop(self):
        for role, arm in (("follower", "simF"), ("leader", "simL")):
            r = run("04_calibrate.py", "--role", role, "--port", "sim", "--id", arm, "--auto", "4.5",
                    env_extra=self.env)
            self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
            path = Path(self.tmp.name) / role / f"{arm}.json"
            calib = load_calibration(path)
            self.assertEqual(set(calib), {"shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex",
                                          "wrist_roll", "gripper"})
            self.assertEqual((calib["wrist_roll"].range_min, calib["wrist_roll"].range_max), (0, 4095))
            for n, c in calib.items():
                if n != "wrist_roll":
                    self.assertGreater(c.range_max - c.range_min, 500, n)

        r = run("05_teleoperate.py", "--leader-port", "sim", "--follower-port", "sim",
                "--leader-id", "simL", "--follower-id", "simF", "--duration", "2", "--fps", "50",
                env_extra=self.env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("팔로워 토크 OFF", r.stdout)

        r = run("05_teleoperate.py", "--leader-port", "sim", "--follower-port", "sim",
                "--leader-id", "simL", "--follower-id", "simF", "--duration", "1.5", "--fps", "50",
                "--smooth", "0.3", env_extra=self.env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("smooth=α=0.3", r.stdout)
        r = run("05_teleoperate.py", "--leader-port", "sim", "--follower-port", "sim",
                "--leader-id", "simL", "--follower-id", "simF", "--smooth", "0", env_extra=self.env)
        self.assertNotEqual(r.returncode, 0)

        # 같은 id로 다시 캘리브레이션하면 이전 파일이 backups/에 남는다
        r = run("04_calibrate.py", "--role", "follower", "--port", "sim", "--id", "simF", "--auto", "4.5",
                env_extra=self.env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        self.assertIn("이전 파일 백업", r.stdout)
        self.assertTrue(list((Path(self.tmp.name) / "follower" / "backups").glob("simF.backup_*.json")))

        r = run("06_compare_calibration.py", "--a", str(Path(self.tmp.name) / "follower" / "simF.json"),
                "--b", str(Path(self.tmp.name) / "leader" / "simL.json"), env_extra=self.env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)

    def test_3_lerobot_can_read_my_json(self):
        try:
            from lerobot.motors import MotorCalibration
        except Exception:
            self.skipTest("lerobot 미설치")
        # 1초는 가상 팔이 끝까지 움직이기에 부족 → 범위 검사가 저장을 막아야 한다
        # (--auto-range none: 그리퍼 자동 측정 동안 가상 팔이 계속 움직여 1초 측정이 우연히 통과하지 않게)
        r = run("04_calibrate.py", "--role", "follower", "--port", "sim", "--id", "simX", "--auto", "1",
                "--auto-range", "none", env_extra=self.env)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("범위 검사 실패", r.stdout + r.stderr)
        self.assertFalse((Path(self.tmp.name) / "follower" / "simX.json").exists())
        # --force면 경고를 무시하고 저장 → 형식 호환성만 확인
        r = run("04_calibrate.py", "--role", "follower", "--port", "sim", "--id", "simX", "--auto", "1",
                "--force", env_extra=self.env)
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        data = json.loads((Path(self.tmp.name) / "follower" / "simX.json").read_text(encoding="utf-8"))
        for name, entry in data.items():
            MotorCalibration(**entry)  # 필드 이름·개수가 다르면 TypeError

    def test_4_follower_gripper_auto_range(self):
        # 팔로워는 기본으로 그리퍼를 모터로 자동 측정 (가상 그리퍼 기계적 끝: 1300~2500)
        r = run("04_calibrate.py", "--role", "follower", "--port", "sim", "--id", "simG", "--auto", "6",
                "--force", env_extra=self.env)
        out = r.stdout + r.stderr
        self.assertEqual(r.returncode, 0, out)
        self.assertIn("[자동] gripper", out)
        g = json.loads((Path(self.tmp.name) / "follower" / "simG.json").read_text(encoding="utf-8"))["gripper"]
        self.assertGreater(g["range_max"] - g["range_min"], 1100)            # 끝에서 끝까지 측정
        self.assertTrue(g["range_min"] < 2047 < g["range_max"])               # 범위 가운데가 2047 근처
        self.assertLess(abs((g["range_min"] + g["range_max"]) / 2 - 2047), 10)
        # wrist_flex도 기본 자동 측정 (가상 기계적 끝 700~3250 → 폭 약 2550), 가운데는 손으로 잡은 자세 유지
        self.assertIn("[자동] wrist_flex", out)
        w = json.loads((Path(self.tmp.name) / "follower" / "simG.json").read_text(encoding="utf-8"))["wrist_flex"]
        self.assertGreater(w["range_max"] - w["range_min"], 2400)
        self.assertTrue(w["range_min"] < 2047 < w["range_max"])
        # 리더는 기본으로 자동 측정하지 않는다
        r = run("04_calibrate.py", "--role", "leader", "--port", "sim", "--id", "simG", "--auto", "6",
                "--force", env_extra=self.env)
        self.assertNotIn("[자동]", r.stdout + r.stderr)


if __name__ == "__main__":
    unittest.main(verbosity=2)
