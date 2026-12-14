"""
캘리브레이션 비교·검증 (원본에는 없는 단계)

    # 내 구현 결과 vs lerobot-calibrate 결과 (같은 팔)
    python 06_compare_calibration.py --role follower --mine my_follower --lerobot my_awesome_follower_arm

    # 아무 JSON 두 개
    python 06_compare_calibration.py --a calibration/follower/run1.json --b calibration/follower/run2.json

    # JSON과 지금 모터에 저장된 값 비교 (전원을 껐다 켠 뒤 EEPROM에 남았는지 확인)
    python 06_compare_calibration.py --a calibration/follower/my_follower.json --port COM3

해석 기준
  - homing_offset: 사람이 맞춘 '가운데 자세'가 매번 조금씩 달라서 수십 단위 차이는 정상
                   (4096 = 360도, 50단위 ≈ 4.4도)
  - range_min/max: offset이 다르면 같은 만큼 함께 이동한다. 그래서 offset 차이를 보정한
                   '실제 각도 기준 범위'(raw + offset)도 함께 비교한다
  - id / drive_mode: 반드시 같아야 함
"""

import argparse
from pathlib import Path

from so101_common import (
    add_common_args, lerobot_calibration_path, load_calibration, local_calibration_path, open_bus,
    read_motor_calibration,
)

DEG_PER_TICK = 360 / 4096


def compare(a, b, label_a, label_b):
    names = list(dict.fromkeys([*a, *b]))
    print(f"\nA = {label_a}\nB = {label_b}\n")
    print(f"{'joint':<14}{'id':>7}{'offset A/B':>14}{'Δoff(deg)':>11}"
          f"{'min A/B':>13}{'max A/B':>13}{'Δabs min/max(deg)':>20}")
    worst = 0.0
    for n in names:
        if n not in a or n not in b:
            print(f"{n:<14}  한쪽 파일에만 있음")
            continue
        x, y = a[n], b[n]
        d_off = (x.homing_offset - y.homing_offset) * DEG_PER_TICK
        # 실제 엔코더 위치 기준 범위 = raw + offset  (Present = Actual - Offset)
        d_min = ((x.range_min + x.homing_offset) - (y.range_min + y.homing_offset)) * DEG_PER_TICK
        d_max = ((x.range_max + x.homing_offset) - (y.range_max + y.homing_offset)) * DEG_PER_TICK
        flag = ""
        if x.id != y.id or x.drive_mode != y.drive_mode:
            flag = "  ← id/drive_mode 불일치!"
        full_turn = x.range_min == 0 and x.range_max == 4095
        if not full_turn:
            worst = max(worst, abs(d_min), abs(d_max))
        print(f"{n:<14}{f'{x.id}/{y.id}':>7}{f'{x.homing_offset}/{y.homing_offset}':>14}{d_off:>11.1f}"
              f"{f'{x.range_min}/{y.range_min}':>13}{f'{x.range_max}/{y.range_max}':>13}"
              f"{'(full turn)' if full_turn else f'{d_min:+.1f} / {d_max:+.1f}':>20}{flag}")
    print(f"\n물리적 끝 위치 최대 차이: {worst:.1f}도", end="  ")
    print("→ 양호" if worst < 5 else "→ 큼: 끝까지 움직였는지, 같은 팔인지 확인")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--role", choices=["follower", "leader"])
    ap.add_argument("--mine", help="내 구현의 id (calibration/<role>/<id>.json)")
    ap.add_argument("--lerobot", help="lerobot-calibrate에 준 id")
    ap.add_argument("--a", help="JSON 경로 A")
    ap.add_argument("--b", help="JSON 경로 B")
    ap.add_argument("--port", help="지정하면 B 대신 모터에서 읽은 값과 비교")
    add_common_args(ap)
    args = ap.parse_args()

    if args.a:
        pa = Path(args.a)
    elif args.role and args.mine:
        pa = local_calibration_path(args.role, args.mine)
    else:
        raise SystemExit("--a 또는 --role/--mine을 지정하세요.")
    a = load_calibration(pa)

    if args.port:
        with open_bus(args.port, args) as bus:
            b = read_motor_calibration(bus, a)
        compare(a, b, str(pa), f"모터({args.port})")
        return
    if args.b:
        pb = Path(args.b)
    elif args.role and args.lerobot:
        pb = lerobot_calibration_path(args.role, args.lerobot)
    else:
        raise SystemExit("--b, --role/--lerobot 또는 --port를 지정하세요.")
    if not pb.exists():
        raise SystemExit(f"{pb} 가 없습니다. 먼저 lerobot-calibrate를 실행하세요.")
    compare(a, load_calibration(pb), str(pa), str(pb))


if __name__ == "__main__":
    main()
