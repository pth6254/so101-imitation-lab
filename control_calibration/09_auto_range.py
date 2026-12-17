"""
손으로 움직이기 힘든 관절(주로 팔로워 그리퍼)의 범위를 모터로 자동 측정

    python 09_auto_range.py --port COM3 --role follower --id my_follower            # 그리퍼
    python 09_auto_range.py --port COM3 --role follower --id my_follower --torque 150

동작
  1. 캘리브레이션 JSON에서 그 관절의 ID와 homing_offset을 읽는다 (가운데 자세는 이미 기록돼 있어야 함)
  2. 모터의 위치 제한을 잠시 0~4095로 풀고, 힘(Torque_Limit)을 낮게 제한한다
  3. 현재 위치에서 한쪽으로 조금씩 목표를 옮긴다. 끝에 닿아 더 따라오지 못하면 그 위치를 기록하고 반대쪽으로
  4. 두 끝 사이 가운데로 돌아와 토크를 끄고, 측정한 범위를 모터와 JSON(그 관절만)에 저장한다

안전
  - 한 관절만 움직인다. 힘은 기본 20% (--torque 200), 속도는 느리게 (--speed raw/초)
  - 시작 위치에서 --max-travel 이상은 가지 않는다
  - 어떤 이유로 끝나든 토크를 끄고 Torque_Limit을 원래 값으로 되돌린다
  - 온도가 높거나 모터 오류가 나면 멈춘다
집게 사이와 주변에 손·물건이 없어야 한다.
"""

import argparse
import json

from arm_reference import load_reference, settle
from auto_range import AutoRangeError, measure_range
from feetech_bus import FeetechError
from so101_common import (
    GRIPPER, JointCalibration, add_common_args, local_calibration_path, open_bus, save_calibration,
    write_calibration,
)

MIN_SPAN = 200

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--role", choices=["follower", "leader"], default="follower")
    ap.add_argument("--id", required=True, help="calibration/<role>/<id>.json")
    ap.add_argument("--joint", default=GRIPPER)
    ap.add_argument("--torque", type=int, default=200, help="힘 제한 0~1000 (기본 200 = 20%%)")
    ap.add_argument("--speed", type=float, default=300, help="raw/초 (기본 300 ≈ 26도/초)")
    ap.add_argument("--max-travel", type=int, default=1500, help="시작 위치에서 최대 이동량 (raw)")
    ap.add_argument("--margin", type=int, default=8, help="측정한 끝에서 안쪽으로 줄일 양 (raw)")
    ap.add_argument("-y", "--yes", action="store_true")
    add_common_args(ap)
    args = ap.parse_args()
    if not 50 <= args.torque <= 500:
        raise SystemExit("--torque는 50~500 사이로 지정하세요.")

    path = local_calibration_path(args.role, args.id)
    if not path.exists():
        raise SystemExit(f"캘리브레이션 파일이 없습니다: {path}")
    data = json.loads(path.read_text(encoding="utf-8"))  # 범위가 잘못된 파일도 읽어야 해서 검증 없이 읽는다
    if args.joint not in data:
        raise SystemExit(f"{path}에 '{args.joint}'가 없습니다.")
    jc = JointCalibration(**data[args.joint])
    mid = jc.id

    sim = None
    if args.port == "sim":
        from sim_serial import default_so101
        sim = default_so101(wiggle=False)
        for m in sim:
            m.hard_stops = True

    with open_bus(args.port, args, sim_motors=sim) as bus:
        if not bus.ping(mid):
            raise SystemExit(f"ID {mid} 응답 없음")
        print(f"{args.joint} (ID {mid}): 현재 위치 {bus.read(mid, 'Present_Position')}, "
              f"offset {bus.read(mid, 'Homing_Offset')}, 전압 {bus.read(mid, 'Present_Voltage') / 10}V")
        if not args.yes and input(f"{args.joint} 모터가 힘 {args.torque / 10:.0f}%로 양쪽 끝까지 움직입니다. "
                                  "주변을 비웠나요? [y/N] ").strip().lower() != "y":
            raise SystemExit("취소했습니다.")

        try:
            bus.disable_torque([mid])
            bus.write_and_verify(mid, "Homing_Offset", jc.homing_offset)
            lo, hi = measure_range(bus, mid, torque=args.torque, speed=args.speed, max_travel=args.max_travel)
            print("  토크 OFF, 힘 제한 복구")
        except FeetechError as e:
            raise SystemExit(f"통신 오류로 중단: {e}")
        except AutoRangeError as e:
            raise SystemExit(f"{e} 저장하지 않습니다 (모터 제한은 0~4095로 남아 있음).")
        lo, hi = lo + args.margin, hi - args.margin
        if hi - lo < MIN_SPAN:
            raise SystemExit(f"측정한 범위 {lo}~{hi}가 너무 좁습니다. 저장하지 않습니다. "
                             "관절이 기계적으로 걸려 있는지 확인하거나 --torque를 조금 올려 보세요.")
        jc.range_min, jc.range_max = lo, hi
        if ref := load_reference(path):  # 그리퍼가 아닌 관절은 로봇 기준값으로 고정 (arm_reference.py)
            fixed, notes, bad = settle({args.joint: jc}, ref)
            if bad:
                raise SystemExit("저장하지 않습니다. " + " ".join(bad))
            print("".join(f"  [기준값] {t}\n" for t in notes), end="")
            jc = fixed[args.joint]
            lo, hi = jc.range_min, jc.range_max
        write_calibration(bus, {args.joint: jc}, verify=True)

    data[args.joint] = vars(jc).copy()
    calib = {n: JointCalibration(**v) for n, v in data.items()}
    backup = save_calibration(calib, path)
    print(f"\n{args.joint}: range {lo}~{hi} (폭 {hi - lo}), 2047 포함: {lo <= 2047 <= hi}")
    print(f"저장: {path}" + (f"\n이전 파일 백업: {backup}" if backup else ""))


if __name__ == "__main__":
    main()
