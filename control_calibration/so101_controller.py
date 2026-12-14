"""
SO-101 제어 컨트롤러 (UI와 분리된 통신 스레드)

시리얼 통신은 전부 이 클래스의 작업 스레드 하나에서만 일어난다.
UI는 submit()으로 명령을 넣고 snapshot()으로 상태를 읽기만 하므로,
통신이 느리거나 실패해도 화면이 멈추지 않는다.

안전장치
  - 토크 ON 시 목표를 현재 위치로 먼저 맞춤 → 켜는 순간 튀지 않음
  - 목표는 모터 Min/Max_Position_Limit(또는 캘리브레이션 범위) 안으로 제한
  - 목표로 바로 가지 않고 한 주기에 max_step씩 이동
  - estop(): 큐를 기다리지 않고 다음 통신 직전에 끼어들어 broadcast로 전체 토크 OFF
  - disconnect / close 시 UI에서 켠 축의 토크 OFF
"""

from __future__ import annotations

import queue
import threading
import time
from collections import deque
from copy import deepcopy
from dataclasses import asdict, dataclass, field
from pathlib import Path

from feetech_bus import BROADCAST_ID, FeetechBus, FeetechError
from so101_common import JOINTS, load_calibration

NAMES = {v: k for k, v in JOINTS.items()}


@dataclass
class MotorState:
    id: int
    name: str
    model: int | None = None
    pos: int | None = None
    voltage: float | None = None
    temp: int | None = None
    load: int | None = None
    torque: bool = False
    target: int | None = None  # 사용자가 원하는 위치
    goal: int | None = None  # 실제로 보낸 위치 (target으로 서서히 이동)
    lo: int = 0
    hi: int = 4095
    drive_mode: int = 0  # 캘리브레이션 JSON의 방향 (3D 미리보기에서 사용)
    ok_rate: int | None = None  # 최근 100회 통신 성공률 %
    samples: int = 0
    _hist: deque = field(default_factory=lambda: deque(maxlen=100), repr=False)

    def public(self):
        d = asdict(self)
        d.pop("_hist")
        return d


class Controller:
    def __init__(self, hz: float = 50):
        self.hz = hz
        self.max_step = 20
        self._cmds: queue.Queue = queue.Queue()
        self._estop = threading.Event()
        self._snap_lock = threading.Lock()
        self._snap = {"connected": False, "port": None, "loop_hz": 0.0, "motors": [], "busy": None}
        self._log: deque[str] = deque(maxlen=200)
        self._log_seq = 0
        self.bus: FeetechBus | None = None
        self.port = None
        self.motors: dict[int, MotorState] = {}
        self._running = True
        self._thread = threading.Thread(target=self._run, name="so101-bus", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ UI 쪽 API
    def submit(self, cmd: str, **kw):
        self._cmds.put((cmd, kw))

    def estop(self):
        self._estop.set()

    def snapshot(self) -> dict:
        with self._snap_lock:
            return deepcopy(self._snap)

    def logs_since(self, seq: int) -> tuple[int, list[str]]:
        with self._snap_lock:
            n = self._log_seq - seq
            lines = list(self._log)[-n:] if n > 0 else []
            return self._log_seq, lines

    def close(self):
        self.submit("disconnect")
        self.submit("_quit")
        self._thread.join(timeout=3)

    # ------------------------------------------------------------------ 작업 스레드
    def _msg(self, text: str):
        line = time.strftime("%H:%M:%S  ") + text
        print(line)
        with self._snap_lock:
            self._log.append(line)
            self._log_seq += 1

    def _publish(self, loop_hz=None, busy=None):
        with self._snap_lock:
            self._snap = {
                "connected": self.bus is not None, "port": self.port,
                "loop_hz": self._snap["loop_hz"] if loop_hz is None else loop_hz,
                "max_step": self.max_step, "busy": busy,
                "motors": [m.public() for m in self.motors.values()],
            }

    def _run(self):
        n, t0, k = 0, time.monotonic(), 0
        while self._running:
            start = time.monotonic()
            if self._estop.is_set():
                self._do_estop()
            # 쌓인 명령 처리
            while True:
                try:
                    cmd, kw = self._cmds.get_nowait()
                except queue.Empty:
                    break
                if cmd == "_quit":
                    self._running = False
                    break
                try:
                    self._publish(busy=cmd)
                    getattr(self, f"_cmd_{cmd}")(**kw)
                except (FeetechError, RuntimeError, ValueError, KeyError, OSError) as e:
                    self._msg(f"오류 ({cmd}): {e}")
                except Exception as e:  # 포트 열기 실패 등
                    self._msg(f"오류 ({cmd}): {type(e).__name__}: {e}")
            if not self._running:
                break
            if self.bus:
                self._poll(slow=(k % 10 == 0))
                k += 1
            n += 1
            now = time.monotonic()
            if now - t0 >= 1:
                self._publish(loop_hz=round(n / (now - t0), 1))
                n, t0 = 0, now
            else:
                self._publish()
            time.sleep(max(0.0, 1 / self.hz - (time.monotonic() - start)))

    def _poll(self, slow: bool):
        goals = {}
        for m in self.motors.values():
            if self._estop.is_set():
                return
            try:
                m.pos = self.bus.read(m.id, "Present_Position")
                m._hist.append(1)
            except FeetechError:
                m._hist.append(0)
            m.samples = len(m._hist)
            m.ok_rate = round(100 * sum(m._hist) / len(m._hist))
            if slow:
                try:
                    m.voltage = self.bus.read(m.id, "Present_Voltage") / 10
                    m.temp = self.bus.read(m.id, "Present_Temperature")
                    m.load = self.bus.read(m.id, "Present_Load")
                except FeetechError:
                    pass
            if m.torque and m.target is not None and m.goal is not None and m.goal != m.target:
                m.goal += max(-self.max_step, min(self.max_step, m.target - m.goal))
                goals[m.id] = m.goal
        if goals and not self._estop.is_set():
            self.bus.sync_write("Goal_Position", goals)

    def _do_estop(self):
        self._estop.clear()
        if not self.bus:
            return
        for _ in range(3):  # 응답을 기다리지 않는 broadcast 쓰기 → 모든 모터가 즉시 받음
            self.bus.write(BROADCAST_ID, "Torque_Enable", 0, ack=False)
            time.sleep(0.003)
        for m in self.motors.values():
            m.torque, m.target, m.goal = False, None, None
        self._msg("비상 정지: 전체 토크 OFF (broadcast)")
        # 실제로 꺼졌는지 확인
        still = []
        for m in self.motors.values():
            try:
                if self.bus.read(m.id, "Torque_Enable"):
                    still.append(m.id)
                    self.bus.write(m.id, "Torque_Enable", 0)
            except FeetechError:
                pass
        if still:
            self._msg(f"  확인 중 토크가 남아 있던 ID {still}에 다시 OFF 전송")

    # ------------------------------------------------------------------ 명령
    def _retry(self, fn, tries=4):
        last = None
        for _ in range(tries):
            try:
                return fn()
            except FeetechError as e:
                last = e
        raise last

    def _cmd_connect(self, port: str, baudrate: int = 1_000_000, calib: str | None = None):
        self._cmd_disconnect()
        self.bus = FeetechBus(port, baudrate=baudrate, timeout=0.02, retries=1)
        self.port = port
        self.motors = {i: MotorState(i, NAMES.get(i, f"motor_{i}")) for i in JOINTS.values()}
        self._msg(f"{port} 연결 ({baudrate}bps)")
        for m in self.motors.values():
            try:
                m.model = self._retry(lambda: self.bus.read(m.id, "Model_Number"))
                m.lo = self._retry(lambda: self.bus.read(m.id, "Min_Position_Limit"))
                m.hi = self._retry(lambda: self.bus.read(m.id, "Max_Position_Limit"))
                m.torque = bool(self._retry(lambda: self.bus.read(m.id, "Torque_Enable")))
            except FeetechError as e:
                self._msg(f"  ID {m.id} 정보 읽기 실패: {e}")
        if calib:
            cal = load_calibration(Path(calib))
            for name, c in cal.items():
                if c.id in self.motors:
                    m = self.motors[c.id]
                    m.name, m.lo, m.hi, m.drive_mode = name, c.range_min, c.range_max, c.drive_mode
            self._msg(f"  캘리브레이션 범위 적용: {Path(calib).name}")

    def _cmd_disconnect(self):
        if not self.bus:
            return
        for m in self.motors.values():  # UI에서 켠 축만 끈다 (연결 전부터 켜져 있던 축은 그대로)
            if m.torque and m.target is not None:
                try:
                    self._retry(lambda: self.bus.write(m.id, "Torque_Enable", 0))
                except FeetechError:
                    pass
        self.bus.close()
        self._msg(f"{self.port} 연결 해제")
        self.bus, self.port, self.motors = None, None, {}

    def _cmd_scan(self, max_id: int = 10):
        if not self.bus:
            raise RuntimeError("먼저 연결하세요")
        found = {}
        for i in range(1, max_id + 1):
            hits = sum(self.bus.ping(i) for _ in range(5))
            if hits:
                found[i] = hits
        self._msg("스캔 (ID: 5회 중 응답) → " + (", ".join(f"{i}:{h}/5" for i, h in found.items()) or "응답 없음"))

    def _cmd_torque(self, id, on: bool):
        ids = list(self.motors) if id == "all" else [int(id)]
        failed = []
        for mid in ids:
            m = self.motors[mid]
            try:
                if on:
                    pos = self._retry(lambda: self.bus.read(mid, "Present_Position"))
                    m.pos = m.target = m.goal = pos
                    self._retry(lambda: self.bus.write(mid, "Goal_Position", pos))  # 튐 방지
                    self._retry(lambda: self.bus.write(mid, "Torque_Enable", 1))
                else:
                    self._retry(lambda: self.bus.write(mid, "Torque_Enable", 0))
                    m.target = m.goal = None
                m.torque = on
            except FeetechError as e:
                failed.append(mid)
                if on:  # 켜다가 실패하면 확실히 끈다
                    try:
                        self.bus.write(mid, "Torque_Enable", 0, ack=False)
                    except Exception:
                        pass
                    m.torque, m.target, m.goal = False, None, None
        what = "전체" if id == "all" else f"{self.motors[ids[0]].name}(ID {ids[0]})"
        self._msg(f"{what} 토크 {'ON' if on else 'OFF'}" + (f"  실패: ID {failed}" if failed else ""))

    def _cmd_target(self, id: int, value: int):
        m = self.motors[int(id)]
        if not m.torque:
            raise RuntimeError(f"{m.name}의 토크가 꺼져 있습니다")
        m.target = max(m.lo, min(m.hi, int(value)))

    def _cmd_settings(self, max_step: int):
        self.max_step = max(1, min(200, int(max_step)))
