"""포트 하나를 여러 SerialMotorsBus가 함께 쓰게 하는 버스.

LeRobot 0.7.1의 SerialMotorsBus는 connect()마다 rustypot.Bus로 포트를 새로 엽니다.
Windows에서는 같은 COM 포트를 두 번 열 수 없으므로, 리더와 팔로워가 같은 보드에
있으면 두 번째 connect()가 실패합니다.

SharedSerialMotorsBus는 포트별로 rustypot.Bus 하나만 열고 참조 수를 셉니다.
- 열 때: 그 포트에 등록된 모든 버스의 모터 정의(ID → 모델)를 합쳐서 한 번 엽니다.
- 닫을 때: 마지막 사용자가 닫을 때만 실제 포트를 닫습니다.
- 호출은 잠금(lock)으로 감싸서 한 번에 한 패킷만 오가게 합니다.

모터 ID는 버스마다 겹치면 안 됩니다 (예: 팔로워 1~6, 리더 7~12).
"""

from __future__ import annotations

import logging
import threading
import weakref

from lerobot.motors import SerialMotorsBus

logger = logging.getLogger(__name__)


class _LockedBus:
    """rustypot.Bus 호출을 잠금으로 감싼 대리 객체."""

    def __init__(self, bus, lock: threading.RLock):
        self._bus = bus
        self._lock = lock

    def __getattr__(self, name):
        attr = getattr(self._bus, name)
        if not callable(attr):
            return attr

        def call(*args, **kwargs):
            with self._lock:
                return attr(*args, **kwargs)

        return call


class _PortEntry:
    def __init__(self):
        self.lock = threading.RLock()
        self.members: "weakref.WeakSet[SharedSerialMotorsBus]" = weakref.WeakSet()
        self.raw = None  # 열린 rustypot.Bus
        self.proxy: _LockedBus | None = None
        self.opened_ids: set[int] = set()
        self.users = 0


_PORTS: dict[str, _PortEntry] = {}
_REGISTRY_LOCK = threading.Lock()


def _key(port: str) -> str:
    return str(port).strip().upper()


def _entry(port: str) -> _PortEntry:
    with _REGISTRY_LOCK:
        return _PORTS.setdefault(_key(port), _PortEntry())


def port_users(port: str) -> int:
    """테스트·진단용: 이 포트를 지금 열고 있는 버스 수."""
    e = _PORTS.get(_key(port))
    return 0 if e is None else e.users


class SharedSerialMotorsBus(SerialMotorsBus):
    """같은 포트의 다른 SharedSerialMotorsBus와 연결 하나를 함께 쓰는 SerialMotorsBus."""

    def __init__(self, port, motors, calibration=None):
        super().__init__(port, motors, calibration)
        entry = _entry(self.port)
        with entry.lock:
            for other in list(entry.members):
                clash = set(other.ids) & set(self.ids)
                if clash:
                    raise ValueError(
                        f"포트 {self.port}에서 모터 ID {sorted(clash)}가 다른 장치와 겹칩니다. "
                        "리더는 id_offset=6 (ID 7~12)으로 설정하세요."
                    )
            entry.members.add(self)

    def _open_bus(self):
        entry = _entry(self.port)
        with entry.lock:
            if entry.raw is not None:
                missing = set(self.ids) - entry.opened_ids
                if missing:
                    raise ConnectionError(
                        f"포트 {self.port}가 이미 ID {sorted(entry.opened_ids)}로 열려 있어 "
                        f"ID {sorted(missing)}를 추가할 수 없습니다. 두 장치를 모두 만든 뒤에 connect() 하세요."
                    )
                entry.users += 1
                logger.debug("shared bus %s 재사용 (사용자 %d)", self.port, entry.users)
                return entry.proxy

            definitions = {}
            for member in list(entry.members):
                definitions.update(member._definitions)
            definitions.update(self._definitions)

            import rustypot

            raw = rustypot.Bus(self.port, self.default_baudrate, self.default_timeout / 1000, definitions)
            entry.raw = raw
            entry.proxy = _LockedBus(raw, entry.lock)
            entry.opened_ids = set(definitions)
            entry.users = 1
            logger.debug("shared bus %s 열림, ID %s", self.port, sorted(definitions))
            return entry.proxy

    def _close(self) -> None:
        if self._bus is None:
            return
        entry = _entry(self.port)
        with entry.lock:
            self._bus = None
            entry.users = max(0, entry.users - 1)
            if entry.users == 0 and entry.raw is not None:
                try:
                    entry.raw.close()
                finally:
                    entry.raw = None
                    entry.proxy = None
                    entry.opened_ids = set()
                    logger.debug("shared bus %s 닫힘", self.port)
