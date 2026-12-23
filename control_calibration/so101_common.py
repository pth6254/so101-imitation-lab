"""
SO-101 공통 정의: 관절 이름과 ID, 캘리브레이션 JSON 입출력, 정규화, 모터 설정

LeRobot 0.7.1 소스(motors_bus.py, so_follower.py)의 동작을 그대로 따른다.
  - JSON 형식: {joint: {id, drive_mode, homing_offset, range_min, range_max}}
  - 정규화: 몸통 관절은 degrees(기본, LeRobot 0.7.1의 use_degrees=True)나 range_m100_100,
            그리퍼는 range_0_100
  - 팔로워 설정: 위치 모드, P=16 / I=0 / D=32, 그리퍼 토크·전류 제한
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import tempfile
import time
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path

from feetech_bus import FeetechBus, FeetechError

JOINTS: dict[str, int] = {
    "shoulder_pan": 1,
    "shoulder_lift": 2,
    "elbow_flex": 3,
    "wrist_flex": 4,
    "wrist_roll": 5,
    "gripper": 6,
}
FULL_TURN_JOINTS = {"wrist_roll"}  # 범위를 측정하지 않고 0~4095 전체를 쓴다
GRIPPER = "gripper"
MAX_RES = 4095
HALF_TURN = MAX_RES // 2  # 2047
MAX_OFFSET = (1 << 11) - 1  # sign-magnitude 11비트

ROLES = {
    # role: (LeRobot 하위 폴더, LeRobot 장치 type)
    "follower": ("robots", "so101_follower"),
    "leader": ("teleoperators", "so101_leader"),
}

HERE = Path(__file__).resolve().parent
DEFAULT_PORT = "COM3" if os.name == "nt" else "/dev/ttyACM0"


def serial_ports() -> list:
    """연결된 시리얼 포트. Linux가 장치 없이도 늘 만들어 두는 /dev/ttyS* 는 뺀다."""
    from serial.tools import list_ports
    return sorted((p for p in list_ports.comports() if not (p.device.startswith("/dev/ttyS") and p.hwid == "n/a")),
                  key=lambda p: p.device)


if os.name == "nt":
    os.system("")  # Windows 콘솔에서 ANSI 커서 이동(표 덮어쓰기)을 켠다


@dataclass
class JointCalibration:
    id: int
    drive_mode: int
    homing_offset: int
    range_min: int
    range_max: int


Calibration = dict[str, JointCalibration]


# ---------------------------------------------------------------------------
# 경로와 JSON
# ---------------------------------------------------------------------------
def local_calibration_path(role: str, arm_id: str) -> Path:
    base = Path(os.getenv("SO101_CALIB_DIR", HERE / "calibration"))
    return base / role / f"{arm_id}.json"


def lerobot_calibration_path(role: str, arm_id: str) -> Path:
    """lerobot-calibrate가 저장하는 위치 (HF_LEROBOT_CALIBRATION 환경변수 반영)."""
    sub, dev_type = ROLES[role]
    home = Path(os.getenv("HF_HOME", Path.home() / ".cache" / "huggingface")).expanduser()
    lerobot_home = Path(os.getenv("HF_LEROBOT_HOME", home / "lerobot")).expanduser()
    base = Path(os.getenv("HF_LEROBOT_CALIBRATION", lerobot_home / "calibration")).expanduser()
    return base / sub / dev_type / f"{arm_id}.json"


BACKUP_DIR_NAME = "backups"


def save_calibration(calib: Calibration, path: Path) -> Path | None:
    """원자적으로 저장하고, 기존 파일은 backups/<이름>.backup_<날짜시간>.json으로 보관한다.

    (09_10장 calibration.save_calibration 방식)
      - 임시 파일에 다 쓴 뒤 os.replace로 교체 → 저장 중 끊겨도 기존 파일이 깨지지 않음
      - 백업은 하위 backups 폴더에 둔다 → UI·스크립트가 *.json을 찾을 때 섞이지 않음
    반환값: 백업 파일 경로 (기존 파일이 없었으면 None)
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    backup = None
    if path.exists():
        bdir = path.parent / BACKUP_DIR_NAME
        bdir.mkdir(exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        backup = bdir / f"{path.stem}.backup_{stamp}{path.suffix}"
        n = 1
        while backup.exists():  # 같은 초에 두 번 저장한 경우
            backup = bdir / f"{path.stem}.backup_{stamp}_{n}{path.suffix}"
            n += 1
        shutil.copy2(path, backup)

    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=f".{path.name}.", suffix=".tmp")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump({k: asdict(v) for k, v in calib.items()}, f, indent=4)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        Path(tmp).unlink(missing_ok=True)
        raise
    return backup


def load_calibration(path: Path) -> Calibration:
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    calib = {name: JointCalibration(**{k: int(v[k]) for k in JointCalibration.__annotations__})
             for name, v in data.items()}
    validate_calibration(calib, source=str(path))
    return calib


def validate_calibration(calib: Calibration, source: str = ""):
    problems = []
    for name, c in calib.items():
        if not (0 <= c.range_min < c.range_max <= MAX_RES):
            problems.append(f"{name}: range {c.range_min}~{c.range_max}가 잘못됨")
        if abs(c.homing_offset) > MAX_OFFSET:
            problems.append(f"{name}: homing_offset {c.homing_offset}가 ±{MAX_OFFSET}를 벗어남")
        if c.drive_mode not in (0, 1):
            problems.append(f"{name}: drive_mode는 0 또는 1")
    if problems:
        raise ValueError(f"캘리브레이션 파일 오류 {source}\n  " + "\n  ".join(problems))


# ---------------------------------------------------------------------------
# 정규화 (LeRobot motors_bus._normalize / _unnormalize와 같은 식)
# ---------------------------------------------------------------------------
def norm_mode_for(joint: str, body_mode: str) -> str:
    return "range_0_100" if joint == GRIPPER else body_mode


def normalize(raw: int, c: JointCalibration, mode: str) -> float:
    lo, hi = c.range_min, c.range_max
    b = min(hi, max(lo, raw))
    if mode == "range_m100_100":
        n = (b - lo) / (hi - lo) * 200 - 100
        return -n if c.drive_mode else n
    if mode == "range_0_100":
        n = (b - lo) / (hi - lo) * 100
        return 100 - n if c.drive_mode else n
    if mode == "degrees":
        # LeRobot도 degrees에서는 clamp·drive_mode를 적용하지 않는다 (raw 그대로 각도로 환산)
        mid = (lo + hi) / 2
        return (raw - mid) * 360 / MAX_RES
    raise ValueError(mode)


def unnormalize(value: float, c: JointCalibration, mode: str) -> int:
    lo, hi = c.range_min, c.range_max
    if mode == "range_m100_100":
        v = -value if c.drive_mode else value
        v = min(100.0, max(-100.0, v))
        return int((v + 100) / 200 * (hi - lo) + lo)
    if mode == "range_0_100":
        v = 100 - value if c.drive_mode else value
        v = min(100.0, max(0.0, v))
        return int(v / 100 * (hi - lo) + lo)
    if mode == "degrees":
        mid = (lo + hi) / 2
        raw = int(value * MAX_RES / 360 + mid)
        # LeRobot는 여기서 clamp하지 않고 모터의 Min/Max_Position_Limit에 맡긴다.
        # 우리는 소프트웨어에서도 한 번 더 제한한다 (limit이 안 써졌을 때를 대비한 안전장치).
        return min(hi, max(lo, raw))
    raise ValueError(mode)


# ---------------------------------------------------------------------------
# 모터에 캘리브레이션 쓰기/확인
# ---------------------------------------------------------------------------
def reset_calibration(bus: FeetechBus, ids: list[int]):
    for mid in ids:
        bus.write(mid, "Homing_Offset", 0)
        bus.write(mid, "Min_Position_Limit", 0)
        bus.write(mid, "Max_Position_Limit", MAX_RES)


def write_calibration(bus: FeetechBus, calib: Calibration, verify: bool = True):
    """offset과 limit을 모터에 쓴다 (토크 OFF·잠금 해제 상태여야 EEPROM에 남는다)."""
    ids = [c.id for c in calib.values()]
    bus.disable_torque(ids)
    for c in calib.values():
        w = bus.write_and_verify if verify else bus.write
        w(c.id, "Homing_Offset", c.homing_offset)
        w(c.id, "Min_Position_Limit", c.range_min)
        w(c.id, "Max_Position_Limit", c.range_max)


def read_motor_calibration(bus: FeetechBus, calib: Calibration) -> Calibration:
    out = {}
    for name, c in calib.items():
        out[name] = JointCalibration(
            id=c.id, drive_mode=c.drive_mode,
            homing_offset=bus.read(c.id, "Homing_Offset"),
            range_min=bus.read(c.id, "Min_Position_Limit"),
            range_max=bus.read(c.id, "Max_Position_Limit"),
        )
    return out


def ensure_motor_calibration(bus: FeetechBus, calib: Calibration, label: str):
    """
    모터에 저장된 값이 JSON과 다르면 JSON 값을 써 넣는다.
    LeRobot의 connect() → is_calibrated 확인과 같은 역할이다.
    (원본 07 코드는 이 확인이 없어서 다른 PC/전원 재투입 후 offset이 달라도 모른다.)
    """
    actual = read_motor_calibration(bus, calib)
    diff = [n for n in calib if asdict(actual[n]) != asdict(calib[n])]
    if diff:
        print(f"[{label}] 모터 값과 JSON이 다른 관절 {diff} → JSON 값을 모터에 다시 씁니다.")
        write_calibration(bus, calib)
    else:
        print(f"[{label}] 모터에 저장된 캘리브레이션이 JSON과 일치합니다.")


def configure_follower(bus: FeetechBus, calib: Calibration, p=16, i=0, d=32):
    """LeRobot SOFollower.configure()와 configure_motors()의 설정을 그대로 적용한다."""
    ids = [c.id for c in calib.values()]
    bus.disable_torque(ids)
    for name, c in calib.items():
        bus.write(c.id, "Return_Delay_Time", 0)
        bus.write(c.id, "Maximum_Acceleration", 254)
        bus.write(c.id, "Acceleration", 254)
        phase = bus.read(c.id, "Phase")
        if phase & 0x10:  # 위치를 0~4095 안에 두도록 Phase bit 4를 끈다
            bus.write(c.id, "Phase", phase & ~0x10)
        bus.write(c.id, "Operating_Mode", 0)  # position
        bus.write(c.id, "P_Coefficient", p)
        bus.write(c.id, "I_Coefficient", i)
        bus.write(c.id, "D_Coefficient", d)
        if name == GRIPPER:
            bus.write(c.id, "Max_Torque_Limit", 500)
            bus.write(c.id, "Protection_Current", 250)
            bus.write(c.id, "Overload_Torque", 25)


def configure_leader(bus: FeetechBus, calib: Calibration):
    ids = [c.id for c in calib.values()]
    bus.disable_torque(ids)
    for c in calib.values():
        bus.write(c.id, "Return_Delay_Time", 0)
        bus.write(c.id, "Operating_Mode", 0)


# ---------------------------------------------------------------------------
# CLI 도우미
# ---------------------------------------------------------------------------
def parse_joints(text: str | None, id_offset: int = 0) -> dict[str, int]:
    """'shoulder_pan,gripper' 또는 'shoulder_pan=1,gripper=6' 형식. 생략하면 6축 전체.
    id_offset: 보드 하나에 두 팔을 연결해 한 팔의 ID를 7~12로 바꾼 경우 6 (08_shift_ids.py)."""
    if not text:
        return {n: i + id_offset for n, i in JOINTS.items()}
    out = {}
    for tok in text.split(","):
        tok = tok.strip()
        if "=" in tok:
            name, mid = tok.split("=")
            out[name.strip()] = int(mid)  # 직접 지정한 ID에는 offset을 더하지 않는다
        elif tok in JOINTS:
            out[tok] = JOINTS[tok] + id_offset
        else:
            raise argparse.ArgumentTypeError(f"알 수 없는 관절 '{tok}'. 사용 가능: {list(JOINTS)}")
    return out


def add_common_args(p: argparse.ArgumentParser):
    p.add_argument("--baudrate", type=int, default=1_000_000)
    p.add_argument("--verbose", action="store_true", help="송수신 패킷을 출력")
    p.add_argument("--id-offset", type=int, default=0, metavar="N",
                   help="모터 ID에 더할 값. 보드 하나에 두 팔을 연결해 리더 ID를 7~12로 바꿨으면 6")


class RateKeeper:
    """고정 주기 루프 (원본 206은 주기 제어가 없어 통신 속도에 따라 Hz가 흔들린다)."""

    def __init__(self, hz: float):
        self.dt = 1.0 / hz
        self.next_t = time.perf_counter()

    def sleep(self):
        self.next_t += self.dt
        delay = self.next_t - time.perf_counter()
        if delay > 0:
            time.sleep(delay)
        else:
            self.next_t = time.perf_counter()  # 밀렸으면 따라잡으려 하지 않고 기준을 다시 잡는다


class EnterWatcher:
    """
    루프를 멈추지 않고 Enter 입력을 감지한다 (LeRobot의 enter_pressed와 같은 역할).
    auto_stop 초가 지나면 Enter가 눌린 것으로 본다 (시뮬레이션·자동 시험용).
    """

    def __init__(self, auto_stop: float | None = None):
        self.t0 = time.monotonic()
        self.auto_stop = auto_stop

    def pressed(self) -> bool:
        if self.auto_stop is not None:
            return time.monotonic() - self.t0 >= self.auto_stop
        if os.name == "nt":
            import msvcrt
            while msvcrt.kbhit():
                if msvcrt.getwch() in ("\r", "\n"):
                    return True
            return False
        import select
        import sys
        if select.select([sys.stdin], [], [], 0)[0]:
            sys.stdin.readline()
            return True
        return False


def prompt(msg: str, auto: bool = False):
    """auto=True면 입력을 기다리지 않는다 (--auto 시험 실행용)."""
    if auto:
        print(msg + " [auto]")
        time.sleep(0.2)
    else:
        input(msg)


def open_bus(port: str, args, sim_motors=None) -> FeetechBus:
    try:
        return FeetechBus(port, baudrate=args.baudrate, verbose=args.verbose, sim_motors=sim_motors)
    except Exception as e:
        raise SystemExit(
            f"포트 {port}를 열 수 없습니다: {e}\n"
            "  - 01_find_port.py로 포트 이름 확인 (Windows는 COM3, Linux는 /dev/ttyACM0 같은 형식)\n"
            "  - 다른 프로그램(LeRobot, 시리얼 모니터)이 포트를 쓰고 있지 않은지 확인"
            + ("" if os.name == "nt" else "\n  - 권한 오류(Permission denied)면: sudo usermod -aG dialout $USER 실행 후 다시 로그인"
               "\n  - 방금 꽂았다면 10초쯤 뒤 다시 실행 (Linux가 새 장치를 확인하는 동안 잠깐 막힐 수 있음)")
        )


__all__ = [
    "DEFAULT_PORT", "serial_ports",
    "JOINTS", "FULL_TURN_JOINTS", "GRIPPER", "MAX_RES", "HALF_TURN", "MAX_OFFSET", "ROLES",
    "JointCalibration", "Calibration", "FeetechError",
    "local_calibration_path", "lerobot_calibration_path", "save_calibration", "load_calibration",
    "validate_calibration", "norm_mode_for", "normalize", "unnormalize",
    "reset_calibration", "write_calibration", "read_motor_calibration", "ensure_motor_calibration",
    "configure_follower", "configure_leader", "parse_joints", "add_common_args", "RateKeeper", "open_bus",
    "EnterWatcher", "prompt",
]
