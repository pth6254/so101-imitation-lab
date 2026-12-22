"""
보드 하나(리더+팔로워)용 녹화·정책 실행 공통 하드웨어 코드

  ArmPair    리더·팔로워 모터 읽기/쓰기 (보드 하나·두 개·가상 모두 지원)
             값 단위는 LeRobot so101_follower 기본(use_degrees=True)과 같다:
             관절 = 도(degree), 그리퍼 = 0~100
  CameraSet  카메라마다 스레드로 최신 프레임을 계속 읽음 (RGB, config 해상도)
  KeyReader  콘솔 키 입력 (→/n: 다음, ←/r: 다시, Esc/q: 종료)

LeRobot 공식 lerobot-record / lerobot-rollout은 팔마다 포트가 따로 있고 모터 ID가 1~6이어야 한다.
지금 구성(보드 하나, 리더 1~6 + 팔로워 7~12)에서는 쓸 수 없어서, 7장에서 만든 모터 코드
(control_calibration)를 그대로 써서 같은 형식의 데이터셋을 만든다.
"""

from __future__ import annotations

import argparse
import atexit
import os
import re
import sys
import threading
import time

import numpy as np

import il_common  # noqa: F401  (control_calibration을 sys.path에 추가)
from feetech_bus import FeetechError
from so101_common import (
    JOINTS, configure_follower, configure_leader, ensure_motor_calibration, load_calibration,
    local_calibration_path, norm_mode_for, normalize, open_bus, unnormalize,
)

JOINT_NAMES = list(JOINTS)                         # shoulder_pan ... gripper
FEATURE_NAMES = [f"{n}.pos" for n in JOINT_NAMES]  # LeRobot so101_follower와 같은 이름
NORM = "degrees"
MAX_CONSECUTIVE_ERRORS = 10


def bus_args(baudrate: int = 1_000_000, verbose: bool = False):
    return argparse.Namespace(baudrate=baudrate, verbose=verbose)


# ---------------------------------------------------------------------------
# 팔
# ---------------------------------------------------------------------------
RUNAWAY_RAW = 8 * 4096 / 360   # 힘을 준 직후 이만큼(8도) 넘게 움직이면 모터가 위치를 잘못 세는 것
RUNAWAY_WAIT_S = 0.4


class ArmPair:
    """
    need_leader=False면 리더를 읽지 않는다 (정책 실행). 리더 모터가 버스에 있어도 상관없다.
    sim=True면 가상 모터 (하드웨어 없이 시험).
    """

    def __init__(self, cfg, *, need_leader: bool = True, max_step: int = 40, sim: bool = False,
                 configure: bool = True):
        r = cfg.robot
        self.need_leader = need_leader
        self.max_step = max_step
        self.fcal = self._load("follower", r["follower_id"])
        self.lcal = self._load("leader", r["leader_id"]) if need_leader else None
        self.f_ids = [self.fcal[n].id for n in JOINT_NAMES]
        self.l_ids = [self.lcal[n].id for n in JOINT_NAMES] if need_leader else []
        self.modes = {n: norm_mode_for(n, NORM) for n in JOINT_NAMES}
        self.torque_on = False

        a = bus_args()
        if sim:
            from sim_serial import default_so101

            def motors(ids, wiggle):  # 보드 하나 구성의 리더(ID 7~12)도 응답하게
                ms = default_so101(wiggle=wiggle)
                for m, i in zip(ms, ids):
                    m._w8("ID", i)
                return ms
            self.follower = open_bus("sim", a, sim_motors=motors(self.f_ids, False))
            self.leader = open_bus("sim", a, sim_motors=motors(self.l_ids, True)) if need_leader else None
            self.shared = False
        else:
            shared = need_leader and r["leader_port"] == r["follower_port"]
            if shared and (overlap := sorted(set(self.l_ids) & set(self.f_ids))):
                raise SystemExit(f"보드 하나에 두 팔인데 리더·팔로워 모터 ID가 겹칩니다: {overlap}\n"
                                 "  한 팔의 ID를 08_shift_ids.py로 7~12로 바꾸고 그 팔을 --id-offset 6으로 캘리브레이션하세요.")
            self.follower = open_bus(r["follower_port"], a)
            self.leader = (self.follower if shared else open_bus(r["leader_port"], a)) if need_leader else None
            self.shared = shared
        try:
            for bus, ids, label in ((self.follower, self.f_ids, "팔로워"), (self.leader, self.l_ids, "리더")):
                if bus is None:
                    continue
                if miss := [i for i in ids if not bus.ping(i)]:
                    raise SystemExit(f"[{label}] 응답 없는 모터 ID {miss} (케이블·전원·캘리브레이션 파일의 ID 확인)")
            ensure_motor_calibration(self.follower, self.fcal, "follower")
            if configure:
                configure_follower(self.follower, self.fcal)
            if need_leader:
                ensure_motor_calibration(self.leader, self.lcal, "leader")
                configure_leader(self.leader, self.lcal)  # 리더는 토크 OFF (사람이 움직임)
        except BaseException:
            self.close()
            raise
        present = self.follower.sync_read("Present_Position", self.f_ids)
        self.last_goal = {n: present[self.fcal[n].id] for n in JOINT_NAMES}

    @staticmethod
    def _load(role, arm_id):
        path = local_calibration_path(role, arm_id)
        if not path.exists():
            raise SystemExit(f"{role} 캘리브레이션 파일이 없습니다: {path}\n"
                             f"  control_calibration/04_calibrate.py --role {role} --id {arm_id} 를 먼저 실행하세요.")
        cal = load_calibration(path)
        if miss := [n for n in JOINT_NAMES if n not in cal]:
            raise SystemExit(f"{path}에 관절 {miss}가 없습니다. 6축 모두 캘리브레이션하세요.")
        return cal

    def describe(self) -> str:
        if self.shared:
            return f"보드 하나: 리더 ID {self.l_ids}, 팔로워 ID {self.f_ids}"
        return f"팔로워 ID {self.f_ids}" + (f", 리더 ID {self.l_ids}" if self.need_leader else "")

    # --- 읽기 -------------------------------------------------------------
    def _read(self, bus, ids, cal) -> np.ndarray:
        raw = bus.sync_read("Present_Position", ids)
        return np.array([normalize(raw[cal[n].id], cal[n], self.modes[n]) for n in JOINT_NAMES], dtype=np.float32)

    def follower_state(self) -> np.ndarray:
        return self._read(self.follower, self.f_ids, self.fcal)

    def leader_action(self) -> np.ndarray:
        return self._read(self.leader, self.l_ids, self.lcal)

    # --- 쓰기 -------------------------------------------------------------
    def torque(self, on: bool):
        if on and not self.torque_on:
            present = self.follower.sync_read("Present_Position", self.f_ids)
            self.last_goal = {n: present[self.fcal[n].id] for n in JOINT_NAMES}
            # 튐 방지: 현재 위치를 목표로 쓴 다음 토크 ON
            self.follower.sync_write("Goal_Position", {self.fcal[n].id: self.last_goal[n] for n in JOINT_NAMES})
            self.follower.enable_torque(self.f_ids)
            self.torque_on = True
            self._check_runaway(present)
        elif not on and self.torque_on:
            self.follower.disable_torque(self.f_ids)
            self.torque_on = False

    def _check_runaway(self, before: dict):
        """힘을 준 직후 관절이 혼자 돌면 바로 힘을 푼다.
        켜진 채로 캘리브레이션을 바꾸거나 손으로 크게 돌리면 모터가 바퀴 수를 잘못 세어 이렇게 된다 (2026-12-17 실제로 일어남)."""
        time.sleep(RUNAWAY_WAIT_S)
        now = self.follower.sync_read("Present_Position", self.f_ids)
        moved = {n: abs(now[self.fcal[n].id] - before[self.fcal[n].id]) for n in JOINT_NAMES}
        bad = {n: d for n, d in moved.items() if d > RUNAWAY_RAW}
        if bad:
            self.follower.disable_torque(self.f_ids)
            self.torque_on = False
            names = ", ".join(f"{n} {d * 360 / 4096:.0f}도" for n, d in bad.items())
            raise SystemExit(f"힘을 주자마자 관절이 혼자 움직여 바로 힘을 풀었습니다 ({names}).\n"
                             "  모터가 위치를 잘못 세고 있습니다. 팔을 받치고 로봇 전원 어댑터를 뽑았다가 5초 뒤 다시 꽂은 뒤 실행하세요.")

    def send(self, action: np.ndarray) -> np.ndarray:
        """도/0~100 단위 목표를 팔로워에 보낸다. 캘리브레이션 범위와 max_step으로 제한한다.
        실제로 보낸 목표를 같은 단위로 돌려준다."""
        goals, sent = {}, []
        for k, n in enumerate(JOINT_NAMES):
            c = self.fcal[n]
            g = unnormalize(float(action[k]), c, self.modes[n])   # 범위 밖이면 잘림
            if self.max_step > 0:
                g = max(self.last_goal[n] - self.max_step, min(self.last_goal[n] + self.max_step, g))
            goals[c.id] = g
            self.last_goal[n] = g
            sent.append(normalize(g, c, self.modes[n]))
        self.follower.sync_write("Goal_Position", goals)
        return np.array(sent, dtype=np.float32)

    def close(self):
        try:
            if self.torque_on:
                self.follower.disable_torque(self.f_ids)
                self.torque_on = False
                print("팔로워 토크 OFF")
        except FeetechError as e:
            print(f"[주의] 팔로워 토크를 끄지 못했습니다: {e}. 전원을 직접 끄세요.")
        for bus in {id(b): b for b in (self.follower, self.leader) if b is not None}.values():
            try:
                bus.close()
            except Exception:
                pass


class ErrorCounter:
    """통신 오류가 연속으로 많이 나면 멈춘다 (한두 번은 건너뜀)."""

    def __init__(self, limit: int = MAX_CONSECUTIVE_ERRORS):
        self.limit, self.n = limit, 0

    def ok(self):
        self.n = 0

    def fail(self, e):
        self.n += 1
        if self.n >= self.limit:
            raise SystemExit(f"모터 통신이 {self.n}번 연속 실패해 멈춥니다: {e}")


# ---------------------------------------------------------------------------
# 카메라
# ---------------------------------------------------------------------------
CAMERA_TIMEOUT = 1.0  # 새 화면이 이 시간(초) 동안 없으면 연결이 끊긴 것으로 본다


class CameraLost(RuntimeError):
    """녹화·실행 중 카메라 화면이 끊김."""


class _FrameReader:
    """cap.read()가 실제로 화면을 채웠는지 확인한다.

    OpenCV DSHOW는 USB 카메라가 빠져도 read()가 성공(True)을 돌려주고 버퍼를 채우지 않는다.
    그러면 메모리에 남아 있던 다른 화면이 새 프레임처럼 보인다. 그래서 읽기 전에 버퍼 몇 곳에
    표식을 써 두고, 읽은 뒤에도 표식이 그대로면 새 화면이 아닌 것으로 처리한다.
    """

    def __init__(self, cap):
        self.cap = cap
        self.buf = None
        self.mark = None

    def read(self):
        """새 화면이면 BGR 배열(다음 read까지만 유효), 아니면 None."""
        if self.buf is None:
            ok, img = self.cap.read()
            if ok and img is not None:  # 첫 장은 확인할 수 없으므로 버퍼로만 쓴다
                self._set_buffer(img)
            return None
        self.buf[::60, ::80] = self.mark
        ok, img = self.cap.read(self.buf)
        if not ok or img is None:
            return None
        if img.shape != self.buf.shape:
            self._set_buffer(img)
            return None
        if np.array_equal(img[::60, ::80], self.mark):
            return None
        return img

    def _set_buffer(self, img):
        self.buf = np.ascontiguousarray(img).copy()
        self.mark = np.random.default_rng().integers(0, 256, self.buf[::60, ::80].shape, dtype=np.uint8)


class _Camera(threading.Thread):
    def __init__(self, c: dict, sim: bool):
        super().__init__(daemon=True)
        self.name_, self.w, self.h, self.sim = c["name"], c["width"], c["height"], sim
        self.frame = None
        self.count = 0
        self.t_frame = time.monotonic()  # 마지막 새 화면 시각
        self.lock = threading.Lock()
        self.stop_ev = threading.Event()
        self.cap = None
        if not sim:
            os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")  # LeRobot과 같은 설정
            os.environ.setdefault("OPENCV_LOG_LEVEL", "OFF")
            import cv2
            self.cv2 = cv2
            linux = sys.platform == "linux"
            if linux:  # 케이블이 빠졌을 때 읽기가 10초 동안 멈춰 있지 않게
                os.environ.setdefault("OPENCV_VIDEOIO_V4L_SELECT_TIMEOUT", "2")
            self.cap = cv2.VideoCapture(c["index"], cv2.CAP_V4L2 if linux else cv2.CAP_ANY)
            if not self.cap.isOpened():
                raise SystemExit(f"카메라 {c['name']} (index {c['index']})를 열 수 없습니다. 다른 프로그램이 쓰고 있지 않은지 보고,\n"
                                 "  python 00_check_setup.py --scan-cameras 로 번호를 확인하세요.")
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.w)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.h)
            self.cap.set(cv2.CAP_PROP_FPS, c["fps"])
            if c.get("fourcc"):  # DSHOW는 해상도를 정한 뒤에 설정해야 적용된다
                self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*c["fourcc"]))
            self.reader = _FrameReader(self.cap)

    def run(self):
        k = 0
        while not self.stop_ev.is_set():
            if self.sim:
                img = np.zeros((self.h, self.w, 3), dtype=np.uint8)
                img[:, :, 0] = (k * 4) % 256
                img[self.h // 3:self.h // 2, (k * 5) % self.w:(k * 5) % self.w + 40, 1] = 255
                k += 1
                time.sleep(1 / 30)
            else:
                bgr = self.reader.read()
                if bgr is None:
                    time.sleep(0.01)
                    continue
                if bgr.shape[1] != self.w or bgr.shape[0] != self.h:
                    bgr = self.cv2.resize(bgr, (self.w, self.h))
                img = self.cv2.cvtColor(bgr, self.cv2.COLOR_BGR2RGB)  # LeRobot 기본: RGB
            with self.lock:
                self.frame, self.count, self.t_frame = img, self.count + 1, time.monotonic()

    def latest(self):
        with self.lock:
            return self.frame, self.count

    def age(self) -> float:
        with self.lock:
            return time.monotonic() - self.t_frame

    def close(self):
        self.stop_ev.set()
        self.join(timeout=1.0)
        if self.cap is not None:
            self.cap.release()


class CameraSet:
    def __init__(self, cameras: list[dict], sim: bool = False):
        self.cams = []
        try:
            for c in cameras:
                cam = _Camera(c, sim)
                cam.start()
                self.cams.append(cam)
            t0 = time.monotonic()
            while any(cam.latest()[0] is None for cam in self.cams):
                if time.monotonic() - t0 > 5:
                    bad = [cam.name_ for cam in self.cams if cam.latest()[0] is None]
                    raise SystemExit(f"카메라 {bad}에서 5초 동안 화면이 오지 않습니다.")
                time.sleep(0.05)
        except BaseException:
            self.close()
            raise
        self._last_counts = {cam.name_: 0 for cam in self.cams}
        self.stale = 0  # 새 프레임 없이 이전 프레임을 다시 쓴 횟수

    @property
    def names(self):
        return [cam.name_ for cam in self.cams]

    def read(self) -> dict[str, np.ndarray]:
        out = {}
        for cam in self.cams:
            if (age := cam.age()) > CAMERA_TIMEOUT:
                raise CameraLost(f"카메라 {cam.name_}에서 {age:.1f}초 동안 새 화면이 없습니다. USB 연결을 확인하세요.")
            img, n = cam.latest()
            if n == self._last_counts[cam.name_]:
                self.stale += 1
            self._last_counts[cam.name_] = n
            out[cam.name_] = img
        return out

    def close(self):
        for cam in self.cams:
            cam.close()


# ---------------------------------------------------------------------------
# 키 입력
# ---------------------------------------------------------------------------
class KeyReader:
    """콘솔 창에 포커스가 있을 때 키를 읽는다. 'next' / 'redo' / 'quit' / None."""

    def __init__(self, script: list[tuple[float, str]] | None = None):
        self.script = list(script or [])  # 시험용: (경과 초, 키) 목록
        self.t0 = time.monotonic()

    def poll(self) -> str | None:
        if self.script:
            if time.monotonic() - self.t0 >= self.script[0][0]:
                return self.script.pop(0)[1]
            return None
        if os.name != "nt":
            return self._poll_terminal()
        import msvcrt
        key = None
        while msvcrt.kbhit():
            ch = msvcrt.getwch()
            if ch in ("\x00", "\xe0"):
                code = msvcrt.getwch()
                key = {"M": "next", "K": "redo"}.get(code, key)
            elif ch == "\x1b" or ch.lower() == "q":
                key = "quit"
            elif ch.lower() == "n" or ch == " ":
                key = "next"
            elif ch.lower() == "r":
                key = "redo"
        return key

    _saved = None  # 바꾸기 전 터미널 설정 (Linux·macOS)

    @classmethod
    def _poll_terminal(cls) -> str | None:
        """Linux·macOS: Enter 없이 키를 읽는다. Ctrl+C는 그대로 동작한다."""
        import select
        import termios
        try:
            fd = sys.stdin.fileno()
            if not os.isatty(fd) or os.tcgetpgrp(fd) != os.getpgrp():
                return None
            mode = termios.tcgetattr(fd)
            if mode[3] & termios.ICANON:
                if cls._saved is None:
                    cls._saved = termios.tcgetattr(fd)
                    atexit.register(cls.release)
                mode[3] &= ~(termios.ICANON | termios.ECHO)
                termios.tcsetattr(fd, termios.TCSADRAIN, mode)
            data = b""
            # Esc와 화살표(Esc [ C)는 시작이 같다. Esc로 끝나면 이어지는 글자가 있는지 잠깐 더 본다
            while select.select([fd], [], [], 0.03 if data.endswith((b"\x1b", b"\x1b[", b"\x1bO")) else 0)[0]:
                more = os.read(fd, 64)
                if not more:
                    break
                data += more
        except (OSError, ValueError, termios.error):
            return None
        key = None
        for tok in re.findall(rb"\x1b[\[O][0-9;]*[A-Za-z~]|.", data, re.S):
            key = {b"\x1b[C": "next", b"\x1bOC": "next", b"\x1b[D": "redo", b"\x1bOD": "redo", b"\x1b": "quit",
                   b"q": "quit", b"n": "next", b" ": "next", b"r": "redo"}.get(tok if tok[:1] == b"\x1b" else tok.lower(), key)
        return key

    @classmethod
    def release(cls):
        """터미널을 원래대로. input()으로 글자를 받기 전에 부른다 (다음 poll이 다시 바꾼다)."""
        if cls._saved is not None:
            import termios
            try:
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, cls._saved)
            except (OSError, ValueError, termios.error):
                pass


def beep(kind: str = "start"):
    if os.name == "nt":
        try:
            import winsound
            winsound.Beep(880 if kind == "start" else 440, 150)
        except Exception:
            pass
    elif sys.stdout is not None and sys.stdout.isatty():
        print("\a", end="", flush=True)  # 터미널 알림음
