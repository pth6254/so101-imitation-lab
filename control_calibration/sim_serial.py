"""
가상 SO-101 버스 (하드웨어 없이 전체 흐름을 시험하기 위한 것)

pyserial.Serial과 같은 메서드(write/read/reset_input_buffer/close/baudrate)를 제공하고,
Feetech 프로토콜 패킷을 해석해 STS3215 컨트롤 테이블을 흉내 낸다.

  - Present_Position = (실제 위치 - Homing_Offset) mod 4096
  - 토크 ON이면 실제 위치가 Goal_Position(+offset)으로 즉시 이동 (Min/Max limit으로 제한)
  - 토크 OFF이고 wiggle=True면 사람이 손으로 움직이는 것처럼 기계적 가동 범위를 천천히 오감
  - Lock=1이면 EEPROM 영역(주소 < 40) 쓰기를 무시 (실제 모터처럼)
  - Baud_Rate를 바꾸면 그 모터는 새 baudrate에서만 응답

모든 포트 인자에 "sim"을 주면 FeetechBus가 이 클래스를 사용한다.
"""

from __future__ import annotations

import math
import time

from feetech_bus import (
    BAUD_TABLE, BROADCAST_ID, CONTROL_TABLE, INST_PING, INST_READ, INST_SYNC_READ,
    INST_SYNC_WRITE, INST_WRITE, MODEL_STS3215, checksum, decode_sign_magnitude, from_bytes,
)

EEPROM_END = 40


class SimMotor:
    def __init__(self, motor_id: int, actual: int = 2048, mech_min: int = 600, mech_max: int = 3500,
                 baud_value: int = 0, wiggle: bool = False, phase: float = 0.0):
        self.mem = bytearray(256)
        self.actual = actual
        self.mech_min, self.mech_max = mech_min, mech_max
        self.wiggle = wiggle
        self.phase = phase
        self.t_move = None
        self._w16("Model_Number", MODEL_STS3215)
        self._w8("ID", motor_id)
        self._w8("Baud_Rate", baud_value)
        self._w16("Max_Position_Limit", 4095)
        self._w8("Lock", 1)

    # -- 메모리 헬퍼 --
    def _w8(self, name, v):
        self.mem[CONTROL_TABLE[name][0]] = v & 0xFF

    def _w16(self, name, v):
        a = CONTROL_TABLE[name][0]
        self.mem[a], self.mem[a + 1] = v & 0xFF, (v >> 8) & 0xFF

    def _r(self, name):
        a, s = CONTROL_TABLE[name]
        return from_bytes(self.mem[a:a + s])

    @property
    def motor_id(self):
        return self.mem[CONTROL_TABLE["ID"][0]]

    @property
    def baudrate(self):
        return BAUD_TABLE[self.mem[CONTROL_TABLE["Baud_Rate"][0]]]

    def offset(self):
        return decode_sign_magnitude(self._r("Homing_Offset"), 11)

    def update(self):
        # 사람 흉내: 가운데 자세를 잡고 있다가, 0이 아닌 homing_offset이 써지면
        # (= 가운데 자세를 기록했으면) 그때부터 가동 범위 끝에서 끝까지 천천히 움직인다.
        torque = self._r("Torque_Enable")
        if not torque and self.wiggle and self.t_move is not None:
            mid = (self.mech_min + self.mech_max) / 2
            amp = (self.mech_max - self.mech_min) / 2
            self.actual = int(round(mid + amp * math.sin((time.monotonic() - self.t_move) * 1.5 + self.phase)))
        present = (self.actual - self.offset()) % 4096
        self._w16("Present_Position", present)

    def write_mem(self, addr: int, data: bytes):
        locked = self.mem[CONTROL_TABLE["Lock"][0]] == 1
        for i, b in enumerate(data):
            a = addr + i
            if a < EEPROM_END and locked:
                continue
            self.mem[a] = b
        if addr == CONTROL_TABLE["Homing_Offset"][0] and self.offset() != 0 and self.t_move is None:
            self.t_move = time.monotonic()
        if addr <= CONTROL_TABLE["Goal_Position"][0] < addr + len(data) and self._r("Torque_Enable"):
            goal = decode_sign_magnitude(self._r("Goal_Position"), 15)
            lo, hi = self._r("Min_Position_Limit"), self._r("Max_Position_Limit")
            goal = min(max(goal, lo), hi)
            self.actual = (goal + self.offset()) % 4096
            if getattr(self, "hard_stops", False):  # 09_auto_range 시험용: 기계적 끝에서 멈춤
                self.actual = min(max(self.actual, self.mech_min), self.mech_max)


def default_so101(wiggle: bool = True) -> list[SimMotor]:
    """조립 직후처럼 offset 0, ID 1~6인 가상 팔."""
    specs = [(1, 700, 3400), (2, 800, 3250), (3, 820, 3050), (4, 700, 3250), (5, 0, 4095), (6, 1300, 2500)]
    return [SimMotor(i, actual=(lo + hi) // 2, mech_min=lo, mech_max=hi, wiggle=wiggle)
            for i, lo, hi in specs]


class SimSerial:
    def __init__(self, motors=None, baudrate: int = 1_000_000):
        self.motors: list[SimMotor] = motors if motors is not None else default_so101()
        self.baudrate = baudrate
        self._rx = bytearray()
        self.is_open = True

    # -- pyserial 호환 --
    def reset_input_buffer(self):
        self._rx.clear()

    def close(self):
        self.is_open = False

    def read(self, n: int = 1) -> bytes:
        out = bytes(self._rx[:n])
        del self._rx[:n]
        return out

    def write(self, data: bytes):
        data = bytes(data)
        while len(data) >= 6:
            if data[0] != 0xFF or data[1] != 0xFF:
                data = data[1:]
                continue
            length = data[3]
            pkt, data = data[:4 + length], data[4 + length:]
            if len(pkt) < 4 + length or checksum(list(pkt[2:-1])) != pkt[-1]:
                return  # 손상된 패킷: 실제 모터처럼 무시
            self._handle(pkt[2], pkt[4], pkt[5:-1])
        return len(data)

    # -- 프로토콜 처리 --
    def _alive(self):
        return [m for m in self.motors if m.baudrate == self.baudrate]

    def _reply(self, motor_id: int, params: bytes = b"", error: int = 0):
        body = [motor_id, len(params) + 2, error, *params]
        self._rx += bytes([0xFF, 0xFF, *body, checksum(body)])

    def _handle(self, target: int, inst: int, params: bytes):
        motors = self._alive()
        for m in motors:
            m.update()
        if inst == INST_SYNC_WRITE:
            addr, size = params[0], params[1]
            body = params[2:]
            for i in range(0, len(body), size + 1):
                mid, chunk = body[i], body[i + 1:i + 1 + size]
                for m in motors:
                    if m.motor_id == mid:
                        m.write_mem(addr, chunk)
            return
        if inst == INST_SYNC_READ:
            addr, size, ids = params[0], params[1], list(params[2:])
            for mid in ids:
                for m in motors:
                    if m.motor_id == mid:
                        self._reply(mid, bytes(m.mem[addr:addr + size]))
            return
        targets = motors if target == BROADCAST_ID else [m for m in motors if m.motor_id == target]
        for m in targets:
            mid_before = m.motor_id
            if inst == INST_PING:
                self._reply(mid_before)
            elif inst == INST_READ and target != BROADCAST_ID:
                addr, size = params[0], params[1]
                self._reply(mid_before, bytes(m.mem[addr:addr + size]))
            elif inst == INST_WRITE:
                m.write_mem(params[0], params[1:])
                if target != BROADCAST_ID:
                    self._reply(mid_before)
