"""
보드 하나에 두 팔 연결하기: 한 팔(보통 리더)의 모터 ID를 1~6 → 7~12로 한꺼번에 바꾼다.

    python 08_shift_ids.py --port COM3              # 1~6 → 7~12   (바꿀 팔 하나만 보드에 연결!)
    python 08_shift_ids.py --port COM3 --reverse    # 7~12 → 1~6   (원래대로, 보드 2개로 돌아갈 때)

왜 필요한가
  보드의 3핀 커넥터 2개는 같은 통신선(버스)이다. 두 팔을 함께 꽂으면 모터 12개가 한 선에 붙는데,
  둘 다 ID 1~6이면 '1번'을 부를 때 두 모터가 동시에 대답해 신호가 깨진다.
  한 팔을 7~12로 바꾸면 보드 하나로 두 팔을 모두 읽고 쓸 수 있다.

안전장치
  - 버스에 보이는 모터가 정확히 바꿀 ID 6개(1~6 또는 7~12)일 때만 진행
    → 두 팔이 같이 꽂혀 있거나 모터가 빠져 있으면 아무것도 쓰지 않고 멈춤
  - 모델 번호(STS3215=777) 확인, 쓰기 전 확인 질문
  - 바꾼 뒤 새 ID로 ping해서 확인하고 EEPROM을 다시 잠금
  - 모터의 캘리브레이션 값(offset/limit)은 그대로 유지됨

바꾼 뒤 (리더를 7~12로 바꾼 경우)
  1. 두 팔을 모두 보드에 연결 → python 03_monitor.py --port COM3 --scan  (1~12가 모두 보여야 함)
  2. python 04_calibrate.py --role leader   --port COM3 --id my_leader --id-offset 6
     python 04_calibrate.py --role follower --port COM3 --id my_follower
  3. python 05_teleoperate.py --leader-port COM3 --follower-port COM3 --leader-id my_leader --follower-id my_follower --max-step 15
주의: 두 팔에 같은 전원이 들어가므로 두 팔의 모터 전압(7.4V/12V)이 같아야 한다.
      ID 7~12인 팔은 LeRobot 공식 도구(lerobot-*)로는 쓸 수 없다 (1~6만 지원). 필요하면 --reverse.
"""

import argparse
import time

from feetech_bus import MODEL_STS3215, FeetechError
from so101_common import JOINTS, add_common_args, open_bus

SHIFT = 6
SCAN_MAX = 20
STABLE_READS = 10


def scan_ids(bus) -> list[int]:
    """ID를 하나씩 ping (broadcast ping은 여러 모터 응답이 겹쳐 놓칠 수 있다)."""
    return [i for i in range(1, SCAN_MAX + 1) if bus.ping(i)]


def read_stability(bus, motor_id: int) -> int:
    ok = 0
    for _ in range(STABLE_READS):
        try:
            bus.read(motor_id, "Present_Position")
            ok += 1
        except FeetechError:
            pass
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help='예: COM3, 시험은 "sim"')
    ap.add_argument("--reverse", action="store_true", help="7~12 → 1~6 (원래대로)")
    ap.add_argument("-y", "--yes", action="store_true", help="확인 질문 건너뛰기")
    add_common_args(ap)
    args = ap.parse_args()

    base = list(JOINTS.values())                       # [1..6]
    src = [i + SHIFT for i in base] if args.reverse else base
    dst = base if args.reverse else [i + SHIFT for i in base]
    names = {s: n for n, s in zip(JOINTS, src)}

    sim = None
    if args.port == "sim":  # 시험: 리더 팔 하나만 연결된 상태
        from sim_serial import default_so101
        sim = default_so101(wiggle=False)
        if args.reverse:
            for m in sim:
                m._w8("ID", m.motor_id + SHIFT)

    with open_bus(args.port, args, sim_motors=sim) as bus:
        found = scan_ids(bus)
        print(f"버스에서 응답한 모터 ID (1~{SCAN_MAX}): {found or '없음'}")
        if found != sorted(src):
            extra = sorted(set(found) - set(src))
            miss = sorted(set(src) - set(found))
            msg = [f"바꿀 ID {src[0]}~{src[-1]} 6개만 보여야 진행합니다."]
            if extra:
                msg.append(f"  다른 ID {extra}도 보입니다 → 두 팔이 같이 연결돼 있으면 바꿀 팔만 남기고 빼세요.")
            if miss:
                msg.append(f"  응답 없는 ID {miss} → 케이블·전원 확인 (이미 바뀌었다면 --reverse 여부 확인)")
            raise SystemExit("\n".join(msg))
        for i in src:
            model = bus.read(i, "Model_Number")
            if model != MODEL_STS3215:
                raise SystemExit(f"ID {i}의 모델 번호 {model} (STS3215는 {MODEL_STS3215}). 중단합니다.")
        # 같은 ID 모터가 두 개 붙어 있으면(두 팔이 모두 1~6) 응답이 겹쳐 읽기가 자주 깨진다
        bad = {i: ok for i in src if (ok := read_stability(bus, i)) < STABLE_READS}
        if bad:
            raise SystemExit(f"읽기가 불안정한 ID {bad} (성공 횟수/{STABLE_READS}).\n"
                             "  두 팔이 함께 연결돼 ID가 겹친 것 같습니다. 바꿀 팔 하나만 보드에 연결하세요.")

        print("\n바꿀 내용 (모터 메모리에 기록):")
        for s, d in zip(src, dst):
            print(f"  {names[s]:<14} ID {s:>2} → {d:>2}")
        if not args.yes and input("\n진행할까요? [y/N] ").strip().lower() != "y":
            raise SystemExit("취소했습니다. 아무것도 쓰지 않았습니다.")

        done = []
        try:
            for s, d in zip(src, dst):
                bus.write(s, "Torque_Enable", 0)
                bus.write(s, "Lock", 0)        # EEPROM 쓰기 허용
                bus.write(s, "ID", d)          # 응답은 이전 ID로 온다
                time.sleep(0.05)
                if not bus.ping(d):
                    raise SystemExit(f"{names[s]}: 새 ID {d} 응답 없음. 03_monitor.py --scan으로 상태를 확인하세요.")
                bus.write(d, "Lock", 1)
                done.append((names[s], s, d))
                print(f"  ✓ {names[s]:<14} {s} → {d}")
        except FeetechError as e:
            raise SystemExit(f"통신 오류로 중단: {e}\n  바뀐 것: {done}\n  03_monitor.py --scan으로 상태를 확인하세요.")

        after = scan_ids(bus)
        print(f"\n바꾼 뒤 응답한 ID: {after}")
        if after != sorted(dst):
            raise SystemExit("예상과 다릅니다. 03_monitor.py --scan으로 확인하세요.")
    print("완료.")
    if not args.reverse:
        print("다음: 두 팔을 모두 보드에 연결 → python 03_monitor.py --port", args.port, "--scan  (1~12 확인)")


if __name__ == "__main__":
    main()
