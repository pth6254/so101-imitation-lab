"""
[원본: position_test.py]  관절 위치 실시간 확인 (모터를 움직이지 않음)

    python 03_monitor.py --port COM3                         # 6개 모터 raw 위치
    python 03_monitor.py --port COM3 --role follower --id my_follower   # 정규화 값도 표시
    python 03_monitor.py --port COM3 --scan                  # 버스에 붙은 모터 ID 찾기

원본 position_test.py와 다른 점
  - 6개 관절을 한 번에(sync read) 보여주고, 지금까지 본 min/max도 함께 표시
  - 캘리브레이션 JSON을 주면 degrees / -100~100 / 0~100 정규화 값을 같이 표시
  - 응답 없는 모터를 표시 (원본은 1개만 보고 실패 이유를 알기 어렵다)
  - --keep-torque가 없으면 토크를 끈다 (손으로 움직여 보기 위해)
"""

import argparse
import time

from feetech_bus import FeetechError
from so101_common import (
    EnterWatcher, add_common_args, load_calibration, local_calibration_path, norm_mode_for, normalize,
    open_bus, parse_joints,
)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--joints", help="예: shoulder_pan  (생략하면 6개)")
    ap.add_argument("--role", choices=["follower", "leader"])
    ap.add_argument("--id", help="캘리브레이션 이름 (calibration/<role>/<id>.json)")
    ap.add_argument("--calib", help="캘리브레이션 JSON 경로를 직접 지정")
    ap.add_argument("--norm", choices=["degrees", "range_m100_100"], default="degrees")
    ap.add_argument("--hz", type=float, default=20)
    ap.add_argument("--scan", action="store_true", help="버스의 모터 ID만 찾고 종료")
    ap.add_argument("--keep-torque", action="store_true")
    ap.add_argument("--duration", type=float, help="초 단위 자동 종료")
    add_common_args(ap)
    args = ap.parse_args()

    joints = parse_joints(args.joints, args.id_offset)
    calib = None
    if args.calib or (args.role and args.id):
        path = args.calib or local_calibration_path(args.role, args.id)
        calib = load_calibration(path)
        joints = {n: c.id for n, c in calib.items() if n in joints}
        print(f"캘리브레이션: {path}")

    with open_bus(args.port, args) as bus:
        if args.scan:
            # 하나씩 ping (broadcast는 응답이 겹쳐 놓칠 수 있음). 1~12면 보드 하나에 두 팔이 정상 연결된 것
            found = [i for i in range(1, 21) if bus.ping(i)]
            print("응답한 모터 ID (1~20):", found or "없음")
            return
        alive = {n: i for n, i in joints.items() if bus.ping(i)}
        missing = sorted(set(joints) - set(alive))
        if missing:
            print(f"[경고] 응답 없는 관절: {missing}  (ID·케이블·전원 확인)")
        if not alive:
            raise SystemExit("응답하는 모터가 없습니다.")
        if not args.keep_torque:
            bus.disable_torque(list(alive.values()))

        ids = list(alive.values())
        seen_min, seen_max = {}, {}
        stop = EnterWatcher(args.duration)
        print("손으로 관절을 움직여 보세요. ENTER 또는 Ctrl+C로 종료\n")
        lines = 0
        try:
            while not stop.pressed():
                try:
                    pos = bus.sync_read("Present_Position", ids)
                except FeetechError as e:
                    print(f"\r읽기 실패: {e}", end="")
                    time.sleep(0.2)
                    continue
                if lines:
                    print(f"\x1b[{lines}A", end="")  # 커서를 위로 올려 표를 덮어쓴다
                rows = [f"{'joint':<14}{'id':>3}{'raw':>7}{'min':>7}{'max':>7}" + ("   normalized" if calib else "")]
                for n, i in alive.items():
                    p = pos[i]
                    seen_min[n] = min(seen_min.get(n, p), p)
                    seen_max[n] = max(seen_max.get(n, p), p)
                    row = f"{n:<14}{i:>3}{p:>7}{seen_min[n]:>7}{seen_max[n]:>7}"
                    if calib:
                        mode = norm_mode_for(n, args.norm)
                        unit = "deg" if mode == "degrees" else "%"
                        row += f"   {normalize(p, calib[n], mode):8.2f} {unit}"
                    rows.append(row)
                print("\n".join(r.ljust(60) for r in rows))
                lines = len(rows)
                time.sleep(1 / args.hz)
        except KeyboardInterrupt:
            pass
    print("\n종료")


if __name__ == "__main__":
    main()
