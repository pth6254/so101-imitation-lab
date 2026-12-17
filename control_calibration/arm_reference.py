"""
로봇 기준값: 캘리브레이션을 다시 해도 관절의 0도와 양 끝이 바뀌지 않게 한다.

관절의 0도와 양 끝은 로봇 구조로 정해지므로, 다시 조립하지 않는 한 늘 같다. 그런데 손으로 잰 값을 그대로 저장하면
덜 접거나 뒤집어 잡은 실수가 로봇의 0도와 이동 한계가 된다 (2026-12-17: 팔꿈치 범위 40도 부족, 손목 반 바퀴 뒤집힘).
그래서 한 번 검증한 값을 calibration/<role>/reference/<id>.json에 두고, 새로 잰 값은 조립이 바뀌었는지 보는 데만 쓴다.
비교는 homing_offset을 더한 모터 본래 위치로 한다 (offset은 가운데 자세를 어떻게 잡았는지에 따라 달라진다).

그리퍼는 모터가 스스로 재고 집게에 테이프를 붙이면 달라지므로 새로 잰 값을 쓴다.
기준값 파일이 없는 팔은 예전처럼 잰 값을 그대로 쓴다.
"""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

from so101_common import (
    FULL_TURN_JOINTS, GRIPPER, MAX_OFFSET, Calibration, JointCalibration, load_calibration,
)

SAME = 90       # 양 끝이 이 안에서 같으면 같은 조립 상태 (raw, 약 8도. 실제로 다시 잰 값의 차이는 2도 안)
ROLL_SAME = 280 # 손목 회전: 눈으로 맞춘 자세의 오차로 보는 한도 (raw, 약 25도)
DEG = 360 / 4096


def reference_path(path: Path) -> Path:
    return Path(path).parent / "reference" / Path(path).name


def load_reference(path: Path) -> Calibration | None:
    p = reference_path(path)
    return load_calibration(p) if p.exists() else None


def _wrap(v: float) -> int:
    return int((v + 2048) % 4096 - 2048)


def _moved(c: JointCalibration, by: int) -> JointCalibration:
    """모터 축이 by만큼 어긋나게 다시 조립된 경우: 0도와 양 끝이 함께 옮겨 간다."""
    return replace(c, homing_offset=max(-MAX_OFFSET, min(MAX_OFFSET, _wrap(c.homing_offset + by))))


def settle(new: Calibration, ref: Calibration, remounted: bool = False) -> tuple[Calibration, list[str], list[str]]:
    """새로 잰 값 → (저장할 값, 알릴 것, 저장하면 안 되는 문제).
    remounted: 그리퍼를 떼었다 다시 달았다고 사용자가 답함 (손목 회전은 끝이 없어 값만으로는 알 수 없다)."""
    out, notes, bad = dict(new), [], []
    for n, c in new.items():
        r = ref.get(n)
        if r is None or n == GRIPPER:
            continue
        r = replace(r, id=c.id, drive_mode=c.drive_mode)
        if n in FULL_TURN_JOINTS:
            d = _wrap(c.homing_offset - r.homing_offset)
            if remounted:
                r = _moved(r, d)
            elif abs(d) > ROLL_SAME:
                notes.append(f"{n}: 이번 자세가 기준과 {abs(d) * DEG:.0f}도 달라 로봇 기준값을 씁니다.")
            out[n] = r
            continue
        lo = _wrap(c.range_min + c.homing_offset - r.range_min - r.homing_offset)
        hi = _wrap(c.range_max + c.homing_offset - r.range_max - r.homing_offset)
        if lo >= -SAME and hi <= SAME:            # 기준 안쪽: 같거나 덜 움직인 것
            if lo > SAME or hi < -SAME:
                notes.append(f"{n}: 끝까지 움직이지 않아 {max(lo, -hi) * DEG:.0f}도 좁게 재졌습니다. 로봇 기준값을 씁니다.")
            out[n] = r
        elif abs(lo - hi) <= SAME:                # 폭은 같고 통째로 옮겨 감
            by = round((lo + hi) / 2)
            notes.append(f"{n}: 모터가 {by * DEG:+.0f}도 어긋나게 다시 조립된 것으로 보고 기준값을 옮깁니다.")
            out[n] = _moved(r, by)
        else:
            bad.append(f"{n}: 양 끝이 로봇 기준값과 {lo * DEG:+.0f}도, {hi * DEG:+.0f}도 다릅니다. 양 끝까지 천천히 다시 움직이세요.")
    return out, notes, bad


def same_arm(calib: Calibration, ref: Calibration) -> bool:
    """그리퍼를 뺀 관절이 기준값과 같은가."""
    return all(calib[n] == ref[n] for n in calib if n in ref and n != GRIPPER)
