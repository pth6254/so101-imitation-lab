"""
Feetech STS3215 직렬 통신 드라이버 (pyserial만 사용)

원본 07장 motor_control.py(MiniFeetechDriver)를 다음처럼 보강했다.
  - 응답 패킷 검증: 헤더, ID, 길이, 체크섬, 에러 바이트 확인, 재시도
  - Homing_Offset sign-magnitude(bit 11) 인코딩, Present/Goal_Position(bit 15) 디코딩
    (원본은 `offset & 0xFFFF`로 2의 보수를 써서 음수 offset이 틀어진다)
  - EEPROM Lock(55) 처리: 토크 OFF 시 잠금 해제, 토크 ON 시 잠금 (LeRobot과 같은 방식)
  - PING, broadcast ping(모터 탐색), SYNC READ(0x82), SYNC WRITE(0x83)
  - 쓰기 후 다시 읽어서 확인하는 write_and_verify
  - with 문 지원(close 자동)

컨트롤 테이블 주소는 STS3215 기준이다. 다른 모델이면 CONTROL_TABLE을 확인한다.
"""

from __future__ import annotations

import time
from dataclasses import dataclass

# ---- Instruction ----
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83

BROADCAST_ID = 0xFE

# ---- STS3215 control table: name -> (address, size) ----
CONTROL_TABLE = {
    "Model_Number": (3, 2),
    "ID": (5, 1),
    "Baud_Rate": (6, 1),
    "Return_Delay_Time": (7, 1),
    "Response_Status_Level": (8, 1),
    "Min_Position_Limit": (9, 2),
    "Max_Position_Limit": (11, 2),
    "Max_Torque_Limit": (16, 2),
    "Phase": (18, 1),
    "P_Coefficient": (21, 1),
    "D_Coefficient": (22, 1),
    "I_Coefficient": (23, 1),
    "Protection_Current": (28, 2),
    "Homing_Offset": (31, 2),
    "Operating_Mode": (33, 1),
    "Overload_Torque": (36, 1),
    "Torque_Enable": (40, 1),
    "Acceleration": (41, 1),
    "Goal_Position": (42, 2),
    "Torque_Limit": (48, 2),  # RAM. 전원을 켤 때 Max_Torque_Limit 값으로 초기화됨 (0~1000)
    "Lock": (55, 1),
    "Present_Position": (56, 2),
    "Present_Velocity": (58, 2),
    "Present_Load": (60, 2),
    "Present_Voltage": (62, 1),
    "Present_Temperature": (63, 1),
    "Status": (65, 1),
    "Moving": (66, 1),
    "Present_Current": (69, 2),
    "Maximum_Acceleration": (85, 1),
}

# sign-magnitude 부호 비트 위치 (LeRobot 0.7.1이 쓰는 rustypot STS3215 정의와 대조함)
SIGN_BITS = {
    "Homing_Offset": 11,
    "Goal_Position": 15,
    "Present_Position": 15,
    "Present_Velocity": 15,
    "Present_Load": 10,
}

# Baud_Rate 레지스터 값 -> 실제 baudrate
BAUD_TABLE = {  # rustypot STS3215 정의와 대조함
    0: 1_000_000,
    1: 500_000,
    2: 250_000,
    3: 128_000,
    4: 115_200,
    5: 57_600,
    6: 38_400,
    7: 19_200,
}
BAUD_TO_VALUE = {v: k for k, v in BAUD_TABLE.items()}

# 상태 패킷의 에러 비트
ERROR_BITS = {
    0x01: "Voltage",
    0x02: "Angle limit",
    0x04: "Overheat",
    0x08: "Range",
    0x10: "Checksum",
    0x20: "Overload",
    0x40: "Instruction",
}

# 명령이 처리되지 않았음을 뜻하는 에러만 예외로 올린다.
# 전압·각도 제한·과부하는 상태 알람이라 경고로만 다룬다 (팔을 손으로 끝까지 밀면 흔히 뜬다).
FATAL_ERRORS = 0x04 | 0x08 | 0x10 | 0x40

MODEL_STS3215 = 777


class FeetechError(RuntimeError):
    pass


# ---------------------------------------------------------------------------
# 순수 함수 (테스트 가능)
# ---------------------------------------------------------------------------
def checksum(body: list[int]) -> int:
    """body = [ID, LEN, INST/ERR, params...]"""
    return (~sum(body)) & 0xFF


def make_packet(motor_id: int, instruction: int, params: list[int]) -> bytes:
    body = [motor_id & 0xFF, len(params) + 2, instruction & 0xFF] + [p & 0xFF for p in params]
    return bytes([0xFF, 0xFF] + body + [checksum(body)])


def encode_sign_magnitude(value: int, sign_bit: int) -> int:
    max_mag = (1 << sign_bit) - 1
    mag = abs(int(value))
    if mag > max_mag:
        raise ValueError(f"|{value}| > {max_mag}: sign-magnitude(bit {sign_bit}) 범위를 벗어남")
    return ((1 << sign_bit) | mag) if value < 0 else mag


def decode_sign_magnitude(raw: int, sign_bit: int) -> int:
    mag = raw & ((1 << sign_bit) - 1)
    return -mag if raw & (1 << sign_bit) else mag


def encode_value(name: str, value: int) -> int:
    if name in SIGN_BITS:
        return encode_sign_magnitude(value, SIGN_BITS[name])
    return int(value)


def decode_value(name: str, raw: int) -> int:
    if name in SIGN_BITS:
        return decode_sign_magnitude(raw, SIGN_BITS[name])
    return raw


def to_bytes(value: int, size: int) -> list[int]:
    return [(value >> (8 * i)) & 0xFF for i in range(size)]


def from_bytes(data: bytes | list[int]) -> int:
    return sum(b << (8 * i) for i, b in enumerate(data))


def describe_error(err: int) -> str:
    names = [n for bit, n in ERROR_BITS.items() if err & bit]
    return ", ".join(names) if names else "none"


@dataclass
class StatusPacket:
    motor_id: int
    error: int
    params: bytes


# ---------------------------------------------------------------------------
# 버스
# ---------------------------------------------------------------------------
class FeetechBus:
    """
    port: "COM3", "/dev/ttyACM0" 등. "sim"이면 sim_serial.SimSerial(가상 SO-101)을 쓴다.
    """

    def __init__(self, port: str, baudrate: int = 1_000_000, timeout: float = 0.02,
                 retries: int = 3, sim_motors=None, verbose: bool = False):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.retries = retries
        self.verbose = verbose
        if port == "sim":
            from sim_serial import SimSerial
            self.ser = SimSerial(motors=sim_motors, baudrate=baudrate)
        else:
            import serial  # pyserial
            self.ser = serial.Serial(port, baudrate, timeout=timeout, exclusive=True)  # Linux도 Windows처럼 한 프로그램만

    # -- context manager --
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass

    def set_baudrate(self, baudrate: int):
        self.baudrate = baudrate
        self.ser.baudrate = baudrate
        time.sleep(0.02)

    # -- 저수준 송수신 --
    def _write(self, packet: bytes):
        if self.verbose:
            print("TX", packet.hex(" "))
        self.ser.write(packet)

    def _read_status(self) -> StatusPacket | None:
        """상태 패킷 하나를 읽어 검증한다. 시간 초과면 None."""
        # 헤더 FF FF 동기화
        prev = None
        deadline = time.monotonic() + max(self.timeout * 3, 0.03)
        while True:
            b = self.ser.read(1)
            if not b:
                if time.monotonic() > deadline:
                    return None
                continue
            if prev == 0xFF and b[0] == 0xFF:
                break
            prev = b[0]
        head = self.ser.read(2)
        if len(head) < 2:
            return None
        motor_id, length = head[0], head[1]
        if length < 2:
            raise FeetechError(f"잘못된 길이 필드: {length}")
        rest = self.ser.read(length)
        if len(rest) < length:
            return None
        error, params, chk = rest[0], bytes(rest[1:-1]), rest[-1]
        if checksum([motor_id, length, error, *params]) != chk:
            raise FeetechError(f"ID {motor_id}: 체크섬 불일치")
        if self.verbose:
            print("RX", bytes([0xFF, 0xFF, *head, *rest]).hex(" "))
        return StatusPacket(motor_id, error, params)

    def _transact(self, motor_id: int, instruction: int, params: list[int]) -> StatusPacket:
        last_err: Exception | None = None
        for _ in range(self.retries):
            self.ser.reset_input_buffer()
            self._write(make_packet(motor_id, instruction, params))
            try:
                st = self._read_status()
            except FeetechError as e:
                last_err = e
                continue
            if st is None:
                last_err = FeetechError(f"ID {motor_id}: 응답 없음 (포트·전원·ID·baudrate 확인)")
                continue
            if st.motor_id != motor_id:
                last_err = FeetechError(f"ID {motor_id} 요청에 ID {st.motor_id}가 응답")
                continue
            if st.error & FATAL_ERRORS:
                raise FeetechError(f"ID {motor_id}: 모터 에러 [{describe_error(st.error)}]")
            if st.error and self.verbose:
                print(f"[경고] ID {motor_id}: {describe_error(st.error)}")
            return st
        raise last_err  # type: ignore[misc]

    # -- 기본 명령 --
    def ping(self, motor_id: int) -> bool:
        try:
            self._transact(motor_id, INST_PING, [])
            return True
        except FeetechError:
            return False

    def broadcast_ping(self) -> list[int]:
        """버스에 붙은 모든 모터 ID를 찾는다 (응답이 여러 개 올 수 있음)."""
        self.ser.reset_input_buffer()
        self._write(make_packet(BROADCAST_ID, INST_PING, []))
        found = []
        while True:
            try:
                st = self._read_status()
            except FeetechError:
                continue
            if st is None:
                break
            found.append(st.motor_id)
        return sorted(set(found))

    def read(self, motor_id: int, name: str) -> int:
        addr, size = CONTROL_TABLE[name]
        st = self._transact(motor_id, INST_READ, [addr, size])
        if len(st.params) != size:
            raise FeetechError(f"ID {motor_id} {name}: {size}바이트 기대, {len(st.params)}바이트 수신")
        return decode_value(name, from_bytes(st.params))

    def write(self, motor_id: int, name: str, value: int, ack: bool = True):
        """ack=True면 상태 패킷을 받아 성공을 확인한다 (기본). 고속 루프에서는 sync_write를 쓴다."""
        addr, size = CONTROL_TABLE[name]
        raw = encode_value(name, value)
        if raw < 0 or raw >= (1 << (8 * size)):
            raise ValueError(f"{name}={value}: {size}바이트에 들어가지 않음")
        params = [addr] + to_bytes(raw, size)
        if ack:
            self._transact(motor_id, INST_WRITE, params)
        else:
            self._write(make_packet(motor_id, INST_WRITE, params))

    def write_and_verify(self, motor_id: int, name: str, value: int):
        self.write(motor_id, name, value)
        time.sleep(0.005)
        got = self.read(motor_id, name)
        if got != value:
            raise FeetechError(f"ID {motor_id} {name}: {value} 썼으나 {got} 읽힘")

    def sync_write(self, name: str, values: dict[int, int]):
        """여러 모터에 같은 레지스터를 한 패킷으로 쓴다 (응답 없음)."""
        if not values:
            return
        addr, size = CONTROL_TABLE[name]
        params = [addr, size]
        for mid, v in values.items():
            params += [mid] + to_bytes(encode_value(name, v), size)
        self._write(make_packet(BROADCAST_ID, INST_SYNC_WRITE, params))

    def sync_read(self, name: str, motor_ids: list[int]) -> dict[int, int]:
        """
        한 패킷으로 요청하고 모터별 상태 패킷을 순서대로 받는다.
        일부 모터가 응답하지 않으면 그 모터만 개별 READ로 다시 시도하고,
        그래도 실패하면 FeetechError를 낸다 (None을 섞어 반환하지 않는다).
        """
        addr, size = CONTROL_TABLE[name]
        self.ser.reset_input_buffer()
        self._write(make_packet(BROADCAST_ID, INST_SYNC_READ, [addr, size, *motor_ids]))
        out: dict[int, int] = {}
        for _ in motor_ids:
            try:
                st = self._read_status()
            except FeetechError:
                continue
            if st is None:
                break
            if st.motor_id in motor_ids and len(st.params) == size:
                out[st.motor_id] = decode_value(name, from_bytes(st.params))
        for mid in motor_ids:
            if mid not in out:
                out[mid] = self.read(mid, name)  # 실패 시 예외
        return out

    # -- 편의 함수 --
    def disable_torque(self, motor_ids: list[int]):
        """토크 OFF + EEPROM 잠금 해제 (손으로 움직이거나 설정을 쓸 수 있는 상태)."""
        for mid in motor_ids:
            self.write(mid, "Torque_Enable", 0)
            self.write(mid, "Lock", 0)

    def enable_torque(self, motor_ids: list[int]):
        """토크 ON + EEPROM 잠금."""
        for mid in motor_ids:
            self.write(mid, "Torque_Enable", 1)
            self.write(mid, "Lock", 1)
