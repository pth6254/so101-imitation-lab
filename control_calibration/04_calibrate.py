"""
[HF 문서: lerobot-calibrate / 원본: 203_*, 205_*]  리더·팔로워 캘리브레이션

=== 지금 구성 (2026-12-14): 보드 하나(COM3)에 두 팔 ===
    팔                     모터 ID   명령
    리더 (손으로 움직임)    7~12     python 04_calibrate.py --role leader   --port COM3 --id my_leader --id-offset 6
    팔로워 (따라옴)         1~6      python 04_calibrate.py --role follower --port COM3 --id my_follower
    (2026-12-14 16:47 저장된 캘리브레이션 파일 기준. 확인: python 03_monitor.py --port COM3 --scan)

    - --id-offset은 '읽을 모터 ID'를 정한다. 빠뜨리면 다른 팔(ID 1~6)을 읽는다
      → 증상: 관절을 움직여도 표의 값이 2047 근처에서 안 변함. Ctrl+C로 멈추고 다시 실행
    - 시작하면 표의 id가 위 표와 같은지, 움직이는 팔의 숫자가 바뀌는지 먼저 확인
    - 팔로워는 gripper·wrist_flex 범위를 '모터가 자동 측정'하는 것이 기본이다 (--role follower면 자동)
        [1/2] 가운데 자세 ENTER 직후, 두 관절 모터가 힘 20%로 양 끝까지 움직여 범위를 잰다
          gripper   : 손으로 가운데를 못 잡으므로 '범위 가운데'를 2047로 다시 잡는다
          wrist_flex: 1단계에서 손으로 잡은 가운데(아래팔과 일직선)를 그대로 쓴다
          → 팔을 ㄱ자로 들어 두어 그리퍼가 작업대·몸통에 닿지 않게, 주변에 손을 두지 말 것
        [2/2]에서는 나머지 관절만 손으로 움직이면 된다
      옵션: --auto-range none (끄기), --auto-range gripper (그리퍼만), --auto-torque 250 (힘)
      wrist_flex 자동 측정이 중력 때문에 끝까지 못 가면(범위 폭 경고) --auto-torque 300
    - Qt UI(ui_qt.py)·텔레옵 등 COM3를 쓰는 다른 프로그램은 먼저 닫을 것
    - 끝나면 두 팔 일치 확인 → 텔레옵:
      python 10_check_pair.py          (두 팔을 같은 자세로 두고 관절별 각도 차이 확인)
      python 05_teleoperate.py --leader-port COM3 --follower-port COM3 --leader-id my_leader --follower-id my_follower --max-step 15

=== 그 밖의 사용법 ===
    # 보드 2개 (팔마다 포트가 따로, 모터 ID는 둘 다 1~6)
    python 04_calibrate.py --role follower --port COM3 --id my_follower
    python 04_calibrate.py --role leader   --port COM4 --id my_leader --export-lerobot   # LeRobot 폴더에도 저장

    # 한 관절만 다시 (원본 203). 기존 파일의 다른 관절 값은 유지됨
    python 04_calibrate.py --role leader --port COM3 --id my_leader --joints wrist_flex

    # 원본처럼 양 끝에서 ENTER로 기록하는 방식
    python 04_calibrate.py ... --mode enter

    # 로봇 기준값(calibration/<role>/reference/<id>.json, arm_reference.py)이 있는 팔은 그리퍼만 잰다.
    # 나머지 관절의 0도와 양 끝은 기준값으로 고정되어 다시 재도 바뀌지 않는다. 모터나 관절을 분해했다 조립했을 때만:
    python 04_calibrate.py ... --full                       # 6개 관절 모두
    python 04_calibrate.py ... --joints wrist_roll,gripper  # 그리퍼만 떼었다 다시 달았을 때

진행 화면
  [1/2] 관절별 가운데 자세 안내가 나온다 (elbow ㄱ자, wrist 일직선 ...). 그대로 두고 ENTER
  [2/2] 각 관절을 끝에서 끝까지 천천히 움직인다. 표의 '상태' 칸이 모두 OK가 되면 ENTER
        "⚠ 경계 넘음"이 뜨면 1단계 가운데 자세가 틀린 것 → ENTER 후 [2]로 가운데부터 다시
  자동 검사 (실패하면 저장 전에 멈춤): [1] 범위만 다시  [2] 가운데 자세부터 다시  [3] 그대로 저장  [q] 중단
    - 0↔4095 경계를 넘은 관절, min과 max가 같은 관절이 있으면 [3]이 막힌다 (--force로도 저장 불가)
    - 범위 폭이 SO-101 정상값(EXPECTED_SPAN)을 벗어나면 경고
    - 가운데 기준이 이전 파일과 35도 이상 다르면 경고 (이전 파일이 틀렸던 거라면 [3])

절차 (LeRobot SerialMotorsBus.record_calibration과 같음)
  1. 토크 OFF, 위치 모드, offset 0 / limit 0~4095로 초기화
  2. 모든 관절을 가동 범위의 '가운데'에 두고 ENTER
       → homing_offset = 현재 raw - 2047  (현재 자세가 2047이 되도록)
  3. 각 관절을 끝에서 끝까지 움직이는 동안 min/max를 계속 기록, ENTER로 종료
       (wrist_roll은 계속 도는 관절이라 0~4095 고정)
  4. offset과 Min/Max_Position_Limit을 모터에 쓰고 다시 읽어서 확인
  5. calibration/<role>/<id>.json 저장 (LeRobot과 같은 형식)

원본 203/205와 다른 점
  - leader/follower 파일이 따로 있지 않고 --role 하나로 처리, 포트·ID는 인자로 받는다
  - 음수 offset을 sign-magnitude로 올바르게 기록 (원본은 2의 보수라 음수가 틀어짐)
  - EEPROM 잠금 해제 후 쓰고 다시 읽어서 검증
  - 범위를 연속 측정 (원본은 ENTER 순간의 한 점만 기록해서 끝까지 못 가면 범위가 좁아짐)
  - wrist_roll 예외 처리, 반대 방향 관절 drive_mode 지정(--inverted)
  - 범위 검사 (10장 방식 강화): 범위가 너무 좁거나, 가운데 자세(2047)가 범위 밖/끝 근처면
    저장하지 않고 [범위만 다시 / 가운데 자세부터 다시 / 그대로 저장 / 중단]을 고르게 함
  - 저장은 원자적(임시 파일→교체)이고, 기존 파일은 backups/에 날짜시간을 붙여 보관 (10장 방식)
  - --export-lerobot으로 LeRobot 캘리브레이션 폴더에도 저장 → lerobot-teleoperate에서 바로 사용 가능
    (--id-offset과 함께는 불가: LeRobot SO-101은 ID 1~6만 지원)
  - --id-offset: 보드 하나에 두 팔을 연결해 한 팔을 ID 7~12로 바꾼 경우 (08_shift_ids.py)
  - --joints로 일부 관절만 다시 하면 기존 파일의 나머지 관절은 그대로 둔다
  - 팔로워 gripper·wrist_flex 범위 자동 측정 (auto_range.py, 09_auto_range.py와 같은 코드)
  - 수동 실수 자동 검사: 경계 넘김(실시간 감지), 관절별 범위 폭, 이전 캘리브레이션과 비교
  - 10_check_pair.py: 두 팔을 같은 자세로 두고 관절별 각도 차이로 캘리브레이션 일치 확인
"""

import argparse
import json
import time

from arm_reference import ROLL_SAME, _wrap, load_reference, reference_path, same_arm, settle
from auto_range import DEFAULT_TORQUE, AutoRangeError, measure_range
from feetech_bus import FeetechError
from so101_common import (
    FULL_TURN_JOINTS, GRIPPER, HALF_TURN, MAX_OFFSET, MAX_RES, EnterWatcher, JointCalibration,
    add_common_args, lerobot_calibration_path, local_calibration_path, open_bus, parse_joints, prompt,
    reset_calibration, save_calibration, write_calibration,
)

MIN_SPAN = 200       # 이보다 좁으면 관절을 충분히 움직이지 않은 것으로 본다 (약 18도)
CENTER_MARGIN = 50   # 가운데(2047)가 범위 끝에서 이만큼(약 4.4도)은 떨어져 있어야 한다
AUTO_MARGIN = 8      # 자동 측정한 끝에서 안쪽으로 줄이는 양 (끝에 계속 눌리지 않게)
WRAP_SPAN = 3800     # 한 바퀴 관절이 아닌데 범위가 이만큼 넓으면 0↔4095 경계를 넘은 것
WRAP_JUMP = 2048     # 연속 두 읽기 값이 이만큼 차이 나면 경계를 넘은 것
CENTER_DRIFT = 400   # 이전 캘리브레이션과 가운데 기준(homing_offset)이 이만큼(약 35도) 다르면 확인
# SO-101 관절별 정상 범위 폭(raw). 실제 두 팔 측정값(리더·팔로워)에 여유를 둔 값.
EXPECTED_SPAN = {
    "shoulder_pan": (1800, 3400),
    "shoulder_lift": (1800, 3300),
    "elbow_flex": (1500, 3000),
    "wrist_flex": (1600, 3200),
    "gripper": (700, 2300),
}
# 팔로워에서 기본으로 모터 자동 측정하는 관절. 그리퍼만 '범위 가운데'를 기준점으로 다시 잡는다
# (손으로 가운데 자세를 잡을 수 없으므로). wrist_flex는 1단계에서 손으로 잡은 가운데를 그대로 쓴다.
FOLLOWER_AUTO_DEFAULT = {GRIPPER, "wrist_flex"}
RECENTER_JOINTS = {GRIPPER}


CENTER_GUIDE = {
    "shoulder_pan": "정면을 향하게",
    "shoulder_lift": "위팔을 비스듬히 세워 가동 범위 가운데쯤",
    "elbow_flex": "위팔과 아래팔이 약 90도(ㄱ자)",
    "wrist_flex": "손목을 아래팔과 일직선",
    "wrist_roll": "집게가 위아래로 벌어지게 (움직이는 집게가 위쪽)",
    "gripper": "반쯤 열기",
}


def record_center(bus, joints, auto, auto_joints=()):
    print("\n[1/2] 가운데 자세: 아래처럼 두세요 (HF 문서의 중간 자세 그림 참고)")
    for n in joints:
        if n in RECENTER_JOINTS and n in auto_joints:
            print(f"  {n:<14} 그대로 두기 (모터가 자동 측정)")
        else:
            extra = " (범위는 모터가 자동 측정)" if n in auto_joints else ""
            print(f"  {n:<14} {CENTER_GUIDE.get(n, '가동 범위의 가운데')}{extra}")
    prompt("  다 두었으면 ENTER", auto)
    pos = bus.sync_read("Present_Position", list(joints.values()))
    offsets = {}
    for n, i in joints.items():
        off = pos[i] - HALF_TURN
        if abs(off) > MAX_OFFSET:  # 4095에서만 생긴다. LeRobot도 같은 방식으로 clamp
            off = max(-MAX_OFFSET, min(MAX_OFFSET, off))
        offsets[n] = off
        bus.write_and_verify(i, "Homing_Offset", off)
        print(f"  {n:<14} raw {pos[i]:>5} → homing_offset {off:>6}")
    after = bus.sync_read("Present_Position", list(joints.values()))
    for n, i in joints.items():
        if n not in RECENTER_JOINTS and abs(after[i] - HALF_TURN) > 20:
            print(f"  [경고] {n}: offset 적용 후 위치 {after[i]} (2047 근처여야 함). 관절이 움직였나요?")
    return offsets


def auto_measure(bus, joints, offsets, torque):
    """모터로 범위를 자동 측정한다. RECENTER_JOINTS(그리퍼)는 범위 가운데가 2047이 되도록
    homing_offset을 다시 잡는다. 반환: (mins, maxs). offsets는 제자리에서 고친다."""
    mins, maxs = {}, {}
    for n, i in joints.items():
        where = "집게 사이·주변" if n == GRIPPER else "그리퍼가 움직이는 주변(작업대·몸통에 닿지 않는지)"
        print(f"\n[자동] {n} (ID {i}) 범위를 모터로 측정합니다. {where}에 손·물건을 두지 마세요.")
        try:
            lo, hi = measure_range(bus, i, torque=torque)
        except AutoRangeError as e:
            raise SystemExit(f"{n} 자동 측정 실패: {e}\n  관절이 기계적으로 걸리지 않았는지 확인하고 "
                             "--auto-torque를 조금 올려 다시 실행하세요 (예: 250). "
                             f"손으로 측정하려면 --auto-range로 {n}을 빼세요.")
        # 그리퍼는 가운데 자세를 손으로 잡을 수 없으므로 '측정한 범위의 가운데'를 2047로 맞춘다
        shift = (lo + hi) // 2 - HALF_TURN if n in RECENTER_JOINTS else 0
        new_off = offsets[n] + shift
        if shift and abs(new_off) <= MAX_OFFSET:
            bus.write_and_verify(i, "Homing_Offset", new_off)
            offsets[n] = new_off
            lo, hi = lo - shift, hi - shift
        mins[n], maxs[n] = lo + AUTO_MARGIN, hi - AUTO_MARGIN
        print(f"    → range {mins[n]}~{maxs[n]} (폭 {maxs[n] - mins[n]}), homing_offset {offsets[n]}")
    return mins, maxs


def span_status(n, span, wrapped):
    """실시간 표의 상태 칸."""
    if n in wrapped:
        return "⚠ 경계 넘음: 가운데 자세부터 다시"
    lo, hi = EXPECTED_SPAN.get(n, (MIN_SPAN, WRAP_SPAN))
    if span >= WRAP_SPAN:
        return "⚠ 너무 넓음 (경계 넘음?)"
    if span < lo:
        return f"더 움직이세요 (정상 {lo}~{hi})"
    return "OK" if span <= hi else f"⚠ 넓음 (정상 {lo}~{hi})"


def record_ranges_stream(bus, joints, auto_stop):
    """반환: (mins, maxs, wrapped). wrapped = 읽기 값이 0↔4095 경계를 넘어간 관절."""
    ids = list(joints.values())
    start = bus.sync_read("Present_Position", ids)
    mins = {n: start[i] for n, i in joints.items()}
    maxs = dict(mins)
    prev = dict(mins)
    wrapped: set[str] = set()
    print(f"\n[2/2] {list(joints)} 각각을 한쪽 끝에서 반대쪽 끝까지 천천히 움직이세요. "
          "모든 관절이 OK가 되면 ENTER")
    stop = EnterWatcher(auto_stop)
    lines = 0
    while not stop.pressed():
        try:
            pos = bus.sync_read("Present_Position", ids)
        except FeetechError:
            continue
        for n, i in joints.items():
            if abs(pos[i] - prev[n]) > WRAP_JUMP and n not in wrapped:
                wrapped.add(n)
                print("\a", end="")  # 경고음
            prev[n] = pos[i]
            mins[n] = min(mins[n], pos[i])
            maxs[n] = max(maxs[n], pos[i])
        if lines:
            print(f"\x1b[{lines}A", end="")
        rows = [f"{'joint':<14}{'min':>7}{'pos':>7}{'max':>7}{'span':>7}  상태" + " " * 30]
        rows += [f"{n:<14}{mins[n]:>7}{pos[i]:>7}{maxs[n]:>7}{maxs[n] - mins[n]:>7}  "
                 f"{span_status(n, maxs[n] - mins[n], wrapped):<36}" for n, i in joints.items()]
        print("\n".join(rows))
        lines = len(rows)
        time.sleep(0.02)
    return mins, maxs, wrapped


def record_ranges_enter(bus, joints, auto):
    """원본 203/205 방식: 관절마다 양 끝에서 ENTER."""
    mins, maxs = {}, {}
    for n, i in joints.items():
        prompt(f"\n  {n}: 한쪽 끝까지 움직이고 ENTER", auto)
        a = bus.read(i, "Present_Position")
        prompt(f"  {n}: 반대쪽 끝까지 움직이고 ENTER", auto)
        b = bus.read(i, "Present_Position")
        mins[n], maxs[n] = min(a, b), max(a, b)
        print(f"  → {mins[n]} ~ {maxs[n]}")
    return mins, maxs, set()


def check_ranges(mins, maxs, wrapped=(), offsets=None, old=None):
    """측정 결과 점검 (09_10장 calibrate_joint의 검사를 강화해 적용).

    반환: [(종류, 메시지), ...]
      종류 "range"  : 범위만 다시 측정하면 됨
           "center" : 가운데 자세(homing_offset)부터 다시
           "wrap"   : 0↔4095 경계를 넘음 → 그대로 저장할 수 없고 가운데 자세부터 다시
      - min == max 또는 범위 < MIN_SPAN   → 관절을 끝까지 움직이지 않음
      - 범위가 한 바퀴 가까이(WRAP_SPAN) 또는 측정 중 값이 크게 튐 → 경계 넘음
      - 관절별 정상 범위 폭(EXPECTED_SPAN)을 벗어남
      - 2047이 범위 밖이거나 끝에서 CENTER_MARGIN 이내 → 1단계에서 가운데에 두지 않음
      - 이전 캘리브레이션과 가운데 기준이 CENTER_DRIFT 이상 다름 (old, offsets가 있을 때)
    """
    problems = []
    for n in mins:
        lo, hi = mins[n], maxs[n]
        span = hi - lo
        if n in wrapped or span >= WRAP_SPAN:
            problems.append(("wrap", f"{n}: 측정 값이 0↔4095 경계를 넘었습니다 (범위 {lo}~{hi}). "
                                     "1단계 가운데 자세가 실제 가운데가 아니었습니다."))
            continue
        if span < MIN_SPAN:
            why = "min과 max가 같습니다" if span == 0 else f"범위가 {span}로 좁습니다 (최소 {MIN_SPAN})"
            problems.append(("range", f"{n}: {why}. 끝에서 끝까지 움직였나요?"))
        elif n in EXPECTED_SPAN:
            e_lo, e_hi = EXPECTED_SPAN[n]
            if span < e_lo:
                problems.append(("range", f"{n}: 범위 폭 {span}이 SO-101 정상값 {e_lo}~{e_hi}보다 좁습니다. "
                                          "양 끝까지 움직였나요?"))
            elif span > e_hi:
                problems.append(("range", f"{n}: 범위 폭 {span}이 SO-101 정상값 {e_lo}~{e_hi}보다 넓습니다. "
                                          "측정 중 값이 튀었을 수 있습니다."))
        if not (lo + CENTER_MARGIN <= HALF_TURN <= hi - CENTER_MARGIN):
            where = "밖" if not (lo <= HALF_TURN <= hi) else "끝에 너무 가까움"
            problems.append(("center", f"{n}: 가운데 자세(2047)가 범위 {lo}~{hi}의 {where}. "
                                       "1단계에서 가운데에 두지 않은 것 같습니다."))
    if offsets and old:
        for n, off in offsets.items():
            if n in old and n not in RECENTER_JOINTS and n in mins:
                d = off - old[n].homing_offset
                if abs(d) > CENTER_DRIFT:
                    problems.append(("center", f"{n}: 가운데 기준이 이전 캘리브레이션보다 {d * 360 / 4096:+.0f}도 "
                                               "다릅니다. 이전 파일이 잘못됐던 거라면 3(그대로 저장)을 고르세요."))
    return problems


def ask_retry(problems, auto, force):
    """문제가 있으면 다음 행동을 고른다. 반환: 'save' | 'range' | 'center'."""
    print("\n[범위 검사] 문제가 있습니다:")
    for _, msg in problems:
        print(f"  - {msg}")
    kinds = {k for k, _ in problems}
    suggest = "center" if kinds & {"center", "wrap"} else "range"
    # 저장하면 안 되는 문제: 경계를 넘은 범위(텔레옵에서 팔이 반대쪽 끝으로 감), min == max
    blocking = kinds & {"wrap", "ref"} or any("min과 max가 같습니다" in msg for _, msg in problems)
    if force and not blocking:
        print("  --force: 경고를 무시하고 저장합니다.")
        return "save"
    if auto or force:
        raise SystemExit("범위 검사 실패" + (" (저장할 수 없는 문제)" if blocking else " (--auto). "
                         "--force로 무시하고 저장할 수 있습니다."))
    default = "2" if suggest == "center" else "1"
    if blocking:
        print("  ※ 이 상태로는 저장할 수 없습니다. 1 또는 2를 고르세요.")
    while True:
        ans = input(f"  [1] 범위만 다시 측정  [2] 가운데 자세부터 다시  [3] 그대로 저장  [q] 중단  "
                    f"(Enter={default}): ").strip().lower() or default
        if ans == "3" and blocking:
            print("  경계를 넘었거나 min과 max가 같은 관절이 있으면 저장할 수 없습니다 "
                  "(텔레옵에서 팔이 엉뚱한 방향으로 갑니다). 1 또는 2를 고르세요.")
            continue
        if ans == "1" and "wrap" in kinds:
            print("  경계를 넘은 관절은 가운데 자세부터 다시 해야 합니다. 2를 고르세요.")
            continue
        if ans in ("1", "2", "3"):
            return {"1": "range", "2": "center", "3": "save"}[ans]
        if ans == "q":
            raise KeyboardInterrupt


def fit_reference(joints, inverted, offsets, mins, maxs, ref, auto):
    """잰 값을 로봇 기준값에 맞춘다. 손목 회전이 크게 다르면 그리퍼를 다시 달았는지 한 번 묻는다."""
    new = {n: JointCalibration(i, int(n in inverted), offsets[n], mins.get(n, 0), maxs.get(n, MAX_RES))
           for n, i in joints.items()}
    again = False
    for n in FULL_TURN_JOINTS & set(new) & set(ref):
        if abs(_wrap(new[n].homing_offset - ref[n].homing_offset)) > ROLL_SAME and not auto:
            again = input("\n손목 회전 자세가 로봇 기준값과 다릅니다. 그리퍼를 떼었다 다시 달았나요? "
                          "(아니면 Enter) [y/N] ").strip().lower() == "y"
    return settle(new, ref, again)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--role", choices=["follower", "leader"], required=True)
    ap.add_argument("--port", required=True, help='예: COM3, /dev/ttyACM0, "sim"')
    ap.add_argument("--id", required=True, help="팔 이름 (LeRobot의 --robot.id / --teleop.id에 해당)")
    ap.add_argument("--joints", help="예: shoulder_pan  (생략하면 6개)")
    ap.add_argument("--full", action="store_true", help="로봇 기준값이 있어도 6개 관절을 모두 다시 잰다 (분해·조립한 뒤)")
    ap.add_argument("--mode", choices=["stream", "enter"], default="stream")
    ap.add_argument("--inverted", default="", help="drive_mode=1로 저장할 관절 (쉼표 구분)")
    ap.add_argument("--export-lerobot", action="store_true", help="LeRobot 캘리브레이션 폴더에도 저장")
    ap.add_argument("--force", action="store_true", help="범위 검사에 실패해도 묻지 않고 저장")
    ap.add_argument("--auto", type=float, metavar="SEC",
                    help="ENTER를 기다리지 않고 SEC초 동안 범위를 기록 (sim 시험용)")
    ap.add_argument("--auto-range", metavar="JOINTS",
                    help="모터로 범위를 자동 측정할 관절 (쉼표 구분). 기본: 팔로워는 gripper,wrist_flex, "
                         "리더는 없음. 끄려면 none")
    ap.add_argument("--auto-torque", type=int, default=DEFAULT_TORQUE,
                    help=f"자동 측정 힘 50~500 (기본 {DEFAULT_TORQUE} = 20%%)")
    add_common_args(ap)
    args = ap.parse_args()

    path = local_calibration_path(args.role, args.id)
    ref = load_reference(path)
    if ref and path.exists() and not args.joints and not args.full:
        args.joints = GRIPPER
        print("로봇 기준값이 있어 그리퍼만 잽니다. 나머지 관절은 다시 잴 필요가 없습니다.\n"
              "  모터나 관절을 분해했다 조립했으면 --full, 그리퍼만 다시 달았으면 --joints wrist_roll,gripper")
    joints = parse_joints(args.joints, args.id_offset)
    if args.auto_range is None:
        auto_names = set(FOLLOWER_AUTO_DEFAULT) if args.role == "follower" else set()
    elif args.auto_range.strip().lower() == "none":
        auto_names = set()
    else:
        auto_names = {j.strip() for j in args.auto_range.split(",") if j.strip()}
    if bad := auto_names - set(parse_joints(None)):
        raise SystemExit(f"--auto-range의 {sorted(bad)}는 관절 이름이 아닙니다.")
    if auto_names & FULL_TURN_JOINTS:
        raise SystemExit(f"{sorted(auto_names & FULL_TURN_JOINTS)}는 계속 도는 관절이라 자동 측정할 수 없습니다.")
    auto_names &= set(joints)  # --joints로 고른 관절 중에서만
    inverted = {j.strip() for j in args.inverted.split(",") if j.strip()}
    if bad := inverted - set(joints):
        raise SystemExit(f"--inverted의 {bad}는 캘리브레이션 대상이 아닙니다.")
    auto = args.auto is not None
    if args.export_lerobot and len(joints) != 6:
        raise SystemExit("--export-lerobot은 6축 전체를 캘리브레이션할 때만 쓸 수 있습니다 (LeRobot은 6개 관절을 모두 요구).")
    if args.export_lerobot and args.id_offset:
        raise SystemExit("--export-lerobot은 --id-offset과 함께 쓸 수 없습니다 (LeRobot SO-101은 ID 1~6만 지원).")

    old = None
    if path.exists():
        try:
            old = {n: JointCalibration(**v) for n, v in json.loads(path.read_text(encoding="utf-8")).items()}
        except (ValueError, TypeError):
            old = None

    with open_bus(args.port, args) as bus:
        if args.port == "sim":  # 가상 모터도 기계적 끝에서 멈추게 (자동 측정 시험용)
            for m in bus.ser.motors:
                m.hard_stops = True
        missing = [n for n, i in joints.items() if not bus.ping(i)]
        if missing:
            raise SystemExit(f"응답 없는 관절 {missing}. 02_setup_motors.py와 배선을 확인하세요.")
        ids = list(joints.values())
        print("표의 ID: " + ", ".join(f"{n}={i}" for n, i in joints.items())
              + "  ← 움직이는 팔의 ID가 맞는지 확인 (보드 하나 구성: 리더 1~6, 팔로워 7~12는 --id-offset 6)")
        if auto_names:
            print(f"자동 측정 관절: {sorted(auto_names)} (모터가 힘 {args.auto_torque / 10:.0f}%로 양 끝까지 움직임)")
        try:
            bus.disable_torque(ids)
            for i in ids:
                bus.write(i, "Operating_Mode", 0)
            auto_joints = {n: i for n, i in joints.items() if n in auto_names}
            recorded = {n: i for n, i in joints.items() if n not in FULL_TURN_JOINTS and n not in auto_names}

            step = "center"
            while step != "save":
                if step == "center":
                    reset_calibration(bus, ids)
                    time.sleep(0.05)
                    offsets = record_center(bus, joints, auto, auto_names)
                    # 사람이 손을 대기 전에 자동 관절부터 측정 (가운데 자세를 다시 잡을 때마다 다시)
                    auto_mins, auto_maxs = auto_measure(bus, auto_joints, offsets, args.auto_torque)
                if recorded:
                    if args.mode == "stream":
                        mins, maxs, wrapped = record_ranges_stream(bus, recorded, args.auto)
                    else:
                        mins, maxs, wrapped = record_ranges_enter(bus, recorded, auto)
                else:
                    mins, maxs, wrapped = {}, {}, set()
                mins.update(auto_mins)
                maxs.update(auto_maxs)
                # 자동 측정한 관절도 같은 검사 (범위 폭, 가운데 위치)
                problems = check_ranges(mins, maxs, wrapped, offsets, old)
                if ref:  # 덜 움직였거나 가운데를 잘못 잡은 것은 기준값으로 바로잡힌다. 남는 문제만 묻는다
                    problems = [p for p in problems if p[0] == "wrap" or p[1].startswith(GRIPPER)]
                    if not any(k == "wrap" for k, _ in problems):
                        fixed, notes, bad = fit_reference(joints, inverted, offsets, mins, maxs, ref, auto)
                        problems += [("ref", b) for b in bad]
                step = ask_retry(problems, auto, args.force) if problems else "save"
                if not problems:
                    print("\n[범위 검사] 통과")
            for n in joints:
                if n in FULL_TURN_JOINTS:
                    mins[n], maxs[n] = 0, MAX_RES

            calib = {n: JointCalibration(id=i, drive_mode=int(n in inverted), homing_offset=offsets[n],
                                         range_min=mins[n], range_max=maxs[n])
                     for n, i in joints.items()}
            if ref:
                calib = fixed
                for t in notes:
                    print(f"  [기준값] {t}")
            write_calibration(bus, calib, verify=True)
        except FeetechError as e:
            raise SystemExit(f"\n통신 오류로 중단: {e}")
        except KeyboardInterrupt:
            raise SystemExit("\n중단했습니다. 모터의 offset/limit이 초기화된 상태일 수 있으니 다시 실행하세요.")

    if args.joints and path.exists():
        # 일부 관절만 다시 한 경우: 기존 파일의 나머지 관절은 유지하고 이번 관절만 바꾼다
        try:
            old = json.loads(path.read_text(encoding="utf-8"))
            merged = {n: JointCalibration(**v) for n, v in old.items()}
            merged.update(calib)
            calib = {n: merged[n] for n in list(old) + [n for n in calib if n not in old]}
            print(f"\n기존 파일의 다른 관절은 유지하고 {list(joints)}만 바꿉니다.")
        except (ValueError, TypeError) as e:
            print(f"\n[주의] 기존 파일을 읽지 못해 이번 관절만 저장합니다: {e}")
    if ref and not same_arm(calib, ref):  # 다시 조립한 것이 확인됨: 새 상태가 기준이 된다
        save_calibration({**ref, **calib}, reference_path(path))
        print("로봇 기준값도 새 조립 상태로 바꿨습니다.")
    backup = save_calibration(calib, path)
    print(f"\n저장: {path}")
    if backup:
        print(f"이전 파일 백업: {backup}")
    for n, c in calib.items():
        print(f"  {n:<14} id={c.id} offset={c.homing_offset:>6} range={c.range_min}~{c.range_max} "
              f"drive_mode={c.drive_mode}")
    print("\n다음: 두 팔을 같은 자세(접힌 대기 자세)로 두고  python 10_check_pair.py  로 두 팔 일치를 확인하세요.")

    if args.export_lerobot:
        dst = lerobot_calibration_path(args.role, args.id)
        backup = save_calibration(calib, dst)
        print(f"LeRobot 폴더에도 저장: {dst}")
        if backup:
            print(f"기존 LeRobot 파일 백업: {backup}")


if __name__ == "__main__":
    main()
