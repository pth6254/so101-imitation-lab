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
    - 팔로워 그리퍼는 손으로 안 움직이므로 '자동 측정'이 기본이다 (--role follower면 자동)
        [1/2] 가운데 자세 ENTER 직후, 그리퍼 모터가 힘 20%로 양 끝까지 움직여 범위를 재고
        범위 가운데가 2047이 되도록 offset을 다시 잡는다 → 그리퍼는 손대지 말고 집게 사이를 비울 것
        [2/2]에서는 나머지 관절만 손으로 움직이면 된다
      옵션: --auto-range none (끄기), --auto-range gripper,wrist_flex (관절 지정), --auto-torque 250 (힘)
    - Qt UI(ui_qt.py)·텔레옵 등 COM3를 쓰는 다른 프로그램은 먼저 닫을 것
    - 끝나면 텔레옵:
      python 05_teleoperate.py --leader-port COM3 --follower-port COM3 --leader-id my_leader --follower-id my_follower --max-step 15

=== 그 밖의 사용법 ===
    # 보드 2개 (팔마다 포트가 따로, 모터 ID는 둘 다 1~6)
    python 04_calibrate.py --role follower --port COM3 --id my_follower
    python 04_calibrate.py --role leader   --port COM4 --id my_leader --export-lerobot   # LeRobot 폴더에도 저장

    # 한 관절만 다시 (원본 203). 기존 파일의 다른 관절 값은 유지됨
    python 04_calibrate.py --role leader --port COM3 --id my_leader --joints wrist_flex

    # 원본처럼 양 끝에서 ENTER로 기록하는 방식
    python 04_calibrate.py ... --mode enter

진행 화면
  [1/2] 모든 관절을 가동 범위 '가운데'에 두고 ENTER (그리퍼는 반쯤 열기)
  [2/2] 각 관절을 끝에서 끝까지 천천히 움직이며 표의 min/max가 넓어지는지 확인, 다 했으면 ENTER
  범위 검사 실패 시: [1] 범위만 다시  [2] 가운데 자세부터 다시  [3] 그대로 저장  [q] 중단
    - min과 max가 같은 관절(전혀 안 움직인 관절)이 있으면 [3]도 막힌다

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
  - 팔로워 그리퍼 범위 자동 측정 (auto_range.py, 09_auto_range.py와 같은 코드)
"""

import argparse
import json
import time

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


def record_center(bus, joints, auto, auto_joints=()):
    note = f" — {list(auto_joints)}는 자동 측정하니 그대로 두세요" if auto_joints else ", 그리퍼는 반쯤 열기"
    prompt(f"\n[1/2] 모든 관절을 가동 범위의 '가운데'에 두고 ENTER (HF 문서의 중간 자세 그림 참고{note})", auto)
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
        if n not in auto_joints and abs(after[i] - HALF_TURN) > 20:
            print(f"  [경고] {n}: offset 적용 후 위치 {after[i]} (2047 근처여야 함). 관절이 움직였나요?")
    return offsets


def auto_measure(bus, joints, offsets, torque):
    """모터로 범위를 자동 측정하고, 범위 가운데가 2047이 되도록 homing_offset을 다시 잡는다.
    반환: (mins, maxs). offsets는 제자리에서 고친다."""
    mins, maxs = {}, {}
    for n, i in joints.items():
        print(f"\n[자동] {n} (ID {i}) 범위를 모터로 측정합니다. 집게 사이·주변에 손을 두지 마세요.")
        try:
            lo, hi = measure_range(bus, i, torque=torque)
        except AutoRangeError as e:
            raise SystemExit(f"{n} 자동 측정 실패: {e}\n  관절이 기계적으로 걸리지 않았는지 확인하고 "
                             "--auto-torque를 조금 올려 다시 실행하세요 (예: 250).")
        # 가운데 자세를 손으로 잡을 수 없으므로 '측정한 범위의 가운데'를 2047로 맞춘다
        shift = (lo + hi) // 2 - HALF_TURN
        new_off = offsets[n] + shift
        if abs(new_off) <= MAX_OFFSET:
            bus.write_and_verify(i, "Homing_Offset", new_off)
            offsets[n] = new_off
            lo, hi = lo - shift, hi - shift
        mins[n], maxs[n] = lo + AUTO_MARGIN, hi - AUTO_MARGIN
        print(f"    → range {mins[n]}~{maxs[n]} (폭 {maxs[n] - mins[n]}), homing_offset {offsets[n]}")
    return mins, maxs


def record_ranges_stream(bus, joints, auto_stop):
    ids = list(joints.values())
    start = bus.sync_read("Present_Position", ids)
    mins = {n: start[i] for n, i in joints.items()}
    maxs = dict(mins)
    print(f"\n[2/2] {list(joints)} 각각을 한쪽 끝에서 반대쪽 끝까지 천천히 움직이세요. 다 했으면 ENTER")
    stop = EnterWatcher(auto_stop)
    lines = 0
    while not stop.pressed():
        try:
            pos = bus.sync_read("Present_Position", ids)
        except FeetechError:
            continue
        for n, i in joints.items():
            mins[n] = min(mins[n], pos[i])
            maxs[n] = max(maxs[n], pos[i])
        if lines:
            print(f"\x1b[{lines}A", end="")
        rows = [f"{'joint':<14}{'min':>7}{'pos':>7}{'max':>7}{'span':>7}"]
        rows += [f"{n:<14}{mins[n]:>7}{pos[i]:>7}{maxs[n]:>7}{maxs[n] - mins[n]:>7}" for n, i in joints.items()]
        print("\n".join(rows))
        lines = len(rows)
        time.sleep(0.02)
    return mins, maxs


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
    return mins, maxs


def check_ranges(mins, maxs):
    """측정 결과 점검 (09_10장 calibrate_joint의 검사를 강화해 적용).

    반환: [(종류, 메시지), ...]   종류 = "range"(범위만 다시) 또는 "center"(가운데 자세부터 다시)
      - min == max 또는 범위 < MIN_SPAN   → 관절을 끝까지 움직이지 않음 → 범위만 다시 측정
      - 2047이 범위 밖이거나 끝에서 CENTER_MARGIN 이내 → 1단계에서 가운데에 두지 않음
        → offset 자체가 틀렸으므로 가운데 자세부터 다시
    """
    problems = []
    for n in mins:
        lo, hi = mins[n], maxs[n]
        span = hi - lo
        if span < MIN_SPAN:
            why = "min과 max가 같습니다" if span == 0 else f"범위가 {span}로 좁습니다 (최소 {MIN_SPAN})"
            problems.append(("range", f"{n}: {why}. 끝에서 끝까지 움직였나요?"))
        if not (lo + CENTER_MARGIN <= HALF_TURN <= hi - CENTER_MARGIN):
            where = "밖" if not (lo <= HALF_TURN <= hi) else "끝에 너무 가까움"
            problems.append(("center", f"{n}: 가운데 자세(2047)가 범위 {lo}~{hi}의 {where}. "
                                       "1단계에서 가운데에 두지 않은 것 같습니다."))
    return problems


def ask_retry(problems, auto, force):
    """문제가 있으면 다음 행동을 고른다. 반환: 'save' | 'range' | 'center'."""
    print("\n[범위 검사] 문제가 있습니다:")
    for _, msg in problems:
        print(f"  - {msg}")
    suggest = "center" if any(k == "center" for k, _ in problems) else "range"
    if force:
        print("  --force: 경고를 무시하고 저장합니다.")
        return "save"
    if auto:
        raise SystemExit("범위 검사 실패 (--auto). --force로 무시하고 저장할 수 있습니다.")
    default = "2" if suggest == "center" else "1"
    while True:
        ans = input(f"  [1] 범위만 다시 측정  [2] 가운데 자세부터 다시  [3] 그대로 저장  [q] 중단  "
                    f"(Enter={default}): ").strip().lower() or default
        if ans == "3" and any("min과 max가 같습니다" in msg for _, msg in problems):
            print("  min과 max가 같은 관절이 있으면 저장할 수 없습니다 (그 파일은 텔레옵에서 읽히지 않음). 1 또는 2를 고르세요.")
            continue
        if ans in ("1", "2", "3"):
            return {"1": "range", "2": "center", "3": "save"}[ans]
        if ans == "q":
            raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--role", choices=["follower", "leader"], required=True)
    ap.add_argument("--port", required=True, help='예: COM3, /dev/ttyACM0, "sim"')
    ap.add_argument("--id", required=True, help="팔 이름 (LeRobot의 --robot.id / --teleop.id에 해당)")
    ap.add_argument("--joints", help="예: shoulder_pan  (생략하면 6개)")
    ap.add_argument("--mode", choices=["stream", "enter"], default="stream")
    ap.add_argument("--inverted", default="", help="drive_mode=1로 저장할 관절 (쉼표 구분)")
    ap.add_argument("--export-lerobot", action="store_true", help="LeRobot 캘리브레이션 폴더에도 저장")
    ap.add_argument("--force", action="store_true", help="범위 검사에 실패해도 묻지 않고 저장")
    ap.add_argument("--auto", type=float, metavar="SEC",
                    help="ENTER를 기다리지 않고 SEC초 동안 범위를 기록 (sim 시험용)")
    ap.add_argument("--auto-range", metavar="JOINTS",
                    help="모터로 범위를 자동 측정할 관절 (쉼표 구분). 기본: 팔로워는 gripper, 리더는 없음. "
                         "끄려면 none")
    ap.add_argument("--auto-torque", type=int, default=DEFAULT_TORQUE,
                    help=f"자동 측정 힘 50~500 (기본 {DEFAULT_TORQUE} = 20%%)")
    add_common_args(ap)
    args = ap.parse_args()

    joints = parse_joints(args.joints, args.id_offset)
    if args.auto_range is None:
        auto_names = {GRIPPER} if args.role == "follower" else set()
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
                        mins, maxs = record_ranges_stream(bus, recorded, args.auto)
                    else:
                        mins, maxs = record_ranges_enter(bus, recorded, auto)
                    problems = check_ranges(mins, maxs)
                else:
                    mins, maxs, problems = {}, {}, []
                mins.update(auto_mins)
                maxs.update(auto_maxs)
                step = ask_retry(problems, auto, args.force) if problems else "save"
                if not problems:
                    print("\n[범위 검사] 통과")
            for n in joints:
                if n in FULL_TURN_JOINTS:
                    mins[n], maxs[n] = 0, MAX_RES

            calib = {n: JointCalibration(id=i, drive_mode=int(n in inverted), homing_offset=offsets[n],
                                         range_min=mins[n], range_max=maxs[n])
                     for n, i in joints.items()}
            write_calibration(bus, calib, verify=True)
        except FeetechError as e:
            raise SystemExit(f"\n통신 오류로 중단: {e}")
        except KeyboardInterrupt:
            raise SystemExit("\n중단했습니다. 모터의 offset/limit이 초기화된 상태일 수 있으니 다시 실행하세요.")

    path = local_calibration_path(args.role, args.id)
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
    backup = save_calibration(calib, path)
    print(f"\n저장: {path}")
    if backup:
        print(f"이전 파일 백업: {backup}")
    for n, c in calib.items():
        print(f"  {n:<14} id={c.id} offset={c.homing_offset:>6} range={c.range_min}~{c.range_max} "
              f"drive_mode={c.drive_mode}")

    if args.export_lerobot:
        dst = lerobot_calibration_path(args.role, args.id)
        backup = save_calibration(calib, dst)
        print(f"LeRobot 폴더에도 저장: {dst}")
        if backup:
            print(f"기존 LeRobot 파일 백업: {backup}")


if __name__ == "__main__":
    main()
