"""
리더·팔로워 캘리브레이션 일치 확인 (읽기만 함, 모터에 쓰지 않음)

두 팔을 '같은 자세'(보통 접힌 대기 자세)로 두고 실행하면, 캘리브레이션 파일로 환산한
관절별 각도를 비교합니다. 두 팔의 캘리브레이션이 맞으면 같은 자세에서 각도가 거의 같아야 합니다.
차이가 큰 관절은 텔레옵 때 팔로워가 엉뚱한 방향으로 가므로, 그 관절만 다시 캘리브레이션하세요.

    python 10_check_pair.py                      # 보드 하나(COM3), my_leader / my_follower
    python 10_check_pair.py --watch              # 계속 갱신 (두 팔을 같이 움직여 보며 확인, Ctrl+C 종료)
    python 10_check_pair.py --leader-port COM4   # 보드 2개

모터 ID는 각 캘리브레이션 파일에 저장된 id를 씁니다 (리더 7~12, 팔로워 1~6).
종료 코드: 모두 허용 오차 안이면 0, 아니면 1.
"""

import argparse
import time

from feetech_bus import FeetechError
from so101_common import (
    DEFAULT_PORT,
    GRIPPER, JOINTS, add_common_args, load_calibration, local_calibration_path, norm_mode_for, normalize,
    open_bus,
)


def compare(lcal, fcal, lraw, fraw, tol=15.0, gripper_tol=20.0):
    """관절별 (리더 값, 팔로워 값, 차이, 통과) 반환. 몸통 관절은 도(degree), 그리퍼는 0~100."""
    rows = {}
    for j in JOINTS:
        mode = norm_mode_for(j, "degrees")
        lv = normalize(lraw[j], lcal[j], mode)
        fv = normalize(fraw[j], fcal[j], mode)
        d = lv - fv
        rows[j] = (lv, fv, d, abs(d) <= (gripper_tol if j == GRIPPER else tol))
    return rows


def hint(j, lv, fv):
    if abs(lv - fv) > 120:
        return "크게 다름 → 가운데 자세가 틀림(경계 넘김). 그 관절만 다시 캘리브레이션"
    if abs(lv + fv) < abs(lv - fv) * 0.3 and abs(lv) > 20:
        return "부호가 반대 → 한쪽 팔 방향이 뒤집힘 (--inverted 검토)"
    return "자세가 정말 같은지 확인. 같다면 그 관절만 다시 캘리브레이션"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--leader-port", default=DEFAULT_PORT)
    ap.add_argument("--follower-port", default=DEFAULT_PORT)
    ap.add_argument("--leader-id", default="my_leader")
    ap.add_argument("--follower-id", default="my_follower")
    ap.add_argument("--tol", type=float, default=15.0, help="몸통 관절 허용 차이(도), 기본 15")
    ap.add_argument("--gripper-tol", type=float, default=20.0, help="그리퍼 허용 차이(0~100), 기본 20")
    ap.add_argument("--watch", action="store_true", help="계속 갱신")
    add_common_args(ap)
    args = ap.parse_args()

    lcal = load_calibration(local_calibration_path("leader", args.leader_id))
    fcal = load_calibration(local_calibration_path("follower", args.follower_id))
    lids = {j: lcal[j].id for j in JOINTS}
    fids = {j: fcal[j].id for j in JOINTS}
    shared = args.leader_port.upper() == args.follower_port.upper()
    if shared and (overlap := sorted(set(lids.values()) & set(fids.values()))):
        raise SystemExit(f"두 캘리브레이션 파일의 모터 ID {overlap}가 겹칩니다. 보드 하나에서는 리더를 "
                         "--id-offset 6으로 캘리브레이션해야 합니다.")
    print(f"리더 {args.leader_id} (ID {list(lids.values())}, {args.leader_port})  ↔  "
          f"팔로워 {args.follower_id} (ID {list(fids.values())}, {args.follower_port})")
    print("두 팔을 같은 자세로 두세요. 값은 읽기만 합니다.\n")

    lbus = open_bus(args.leader_port, args)
    fbus = lbus if shared else open_bus(args.follower_port, args)
    ok_all = True
    lines = 0
    try:
        while True:
            try:
                lp = lbus.sync_read("Present_Position", list(lids.values()))
                fp = fbus.sync_read("Present_Position", list(fids.values()))
            except FeetechError as e:
                if not args.watch:
                    raise SystemExit(f"통신 오류: {e}")
                continue
            rows = compare(lcal, fcal, {j: lp[lids[j]] for j in JOINTS}, {j: fp[fids[j]] for j in JOINTS},
                           args.tol, args.gripper_tol)
            out = [f"{'joint':<14}{'리더':>9}{'팔로워':>9}{'차이':>9}  결과"]
            for j, (lv, fv, d, ok) in rows.items():
                unit = "%" if j == GRIPPER else "°"
                res = "OK" if ok else "✗ " + hint(j, lv, fv)
                out.append(f"{j:<14}{lv:>8.1f}{unit}{fv:>8.1f}{unit}{d:>+8.1f}{unit}  {res:<60}")
            ok_all = all(r[3] for r in rows.values())
            if lines:
                print(f"\x1b[{lines}A", end="")
            print("\n".join(out))
            lines = len(out)
            if not args.watch:
                break
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        lbus.close()
        if fbus is not lbus:
            fbus.close()

    if ok_all:
        print(f"\n두 팔 캘리브레이션 일치 (허용 {args.tol:g}°, 그리퍼 {args.gripper_tol:g}). 텔레옵을 시작해도 됩니다.")
    else:
        print("\n✗ 차이가 큰 관절이 있습니다. 두 팔이 정말 같은 자세인지 확인하고, 맞다면 그 관절만 다시:\n"
              "  python 04_calibrate.py --role leader --port COM3 --id my_leader --id-offset 6 --joints <관절>\n"
              "  (팔로워라면 --role follower --id my_follower, --id-offset 없이)")
    raise SystemExit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
