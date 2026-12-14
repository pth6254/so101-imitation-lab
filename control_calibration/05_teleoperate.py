"""
[HF/LeRobot: lerobot-teleoperate / 원본: 204_motor_1_teleoperate.py, 206_motor_all_teleoperate.py]
리더를 손으로 움직이면 팔로워가 따라오는 텔레오퍼레이션

    python 05_teleoperate.py --leader-port COM4 --follower-port COM3 \
        --leader-id my_leader --follower-id my_follower

    # 보드 하나에 두 팔 (리더 ID 7~12로 바꾼 뒤): 포트를 같게 주면 된다
    python 05_teleoperate.py --leader-port COM3 --follower-port COM3 \
        --leader-id my_leader --follower-id my_follower

    # 한 관절만 (원본 204)
    python 05_teleoperate.py ... --leader-id pan_leader --follower-id pan_follower --joints shoulder_pan

변환 경로 (LeRobot과 같음)
    리더 raw ─normalize(리더 calib)→ 각도 또는 % ─unnormalize(팔로워 calib)→ 팔로워 목표 raw
    --norm degrees (기본, LeRobot 0.7.1 기본값): 가운데 자세 기준 '각도'를 그대로 옮김
    --norm range_m100_100: 각자 측정한 범위의 '비율'로 옮김 (원본 204/206 방식)
    그리퍼는 항상 0~100

원본 204/206과 다른 점
  - 6축을 sync read / sync write로 한 번에 처리 (원본 206은 12번 따로 통신)
  - 그리퍼 0~100, drive_mode 반영 (원본 206은 drive_mode 무시)
  - 고정 주기 루프 (--fps)
  - 시작할 때 팔로워 목표를 '현재 위치'로 먼저 맞춘 뒤 토크 ON → 시작 순간 팔이 튀지 않음
  - --max-step: 한 주기에 움직일 수 있는 최대 raw 변화량 제한 (LeRobot의 max_relative_target)
    → 시작 시 리더와 자세가 달라도 천천히 따라감
  - 모터에 저장된 offset/limit이 JSON과 같은지 확인하고 다르면 다시 씀
  - 팔로워 PID·그리퍼 전류 제한 등 LeRobot 설정 적용
  - 통신 실패가 계속되면 안전하게 멈춤, 어떤 이유로 끝나든(finally) 팔로워 토크 OFF
  - --smooth α: 리더 손떨림을 줄이는 EMA 필터 (8장 수집 코드의 α=0.3). 기본은 끔
      처리 순서: 리더 → 변환 → EMA → max-step 제한 → 팔로워
      8장과 달리 필터 상태를 실수로 유지하고, 팔로워 현재 위치에서 시작한다

    python 05_teleoperate.py ... --smooth 0.3
"""

import argparse
import math
import time

from feetech_bus import FeetechError
from so101_common import (
    RateKeeper, add_common_args, configure_follower, configure_leader, ensure_motor_calibration,
    load_calibration, local_calibration_path, norm_mode_for, normalize, open_bus, unnormalize,
)

MAX_CONSECUTIVE_ERRORS = 10
SHORT = {"shoulder_pan": "pan", "shoulder_lift": "lift", "elbow_flex": "elbow",
         "wrist_flex": "wflex", "wrist_roll": "wroll", "gripper": "grip"}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--leader-port", required=True)
    ap.add_argument("--follower-port", required=True)
    ap.add_argument("--leader-id", help="calibration/leader/<id>.json")
    ap.add_argument("--follower-id", help="calibration/follower/<id>.json")
    ap.add_argument("--leader-calib", help="리더 JSON 경로를 직접 지정 (LeRobot이 만든 파일도 가능)")
    ap.add_argument("--follower-calib", help="팔로워 JSON 경로를 직접 지정")
    ap.add_argument("--joints", help="일부 관절만 (예: shoulder_pan)")
    ap.add_argument("--norm", choices=["degrees", "range_m100_100"], default="degrees")
    ap.add_argument("--fps", type=float, default=60)
    ap.add_argument("--max-step", type=int, default=40,
                    help="한 주기 최대 raw 변화량 (0이면 제한 없음). 60fps에서 40이면 약 210도/초")
    ap.add_argument("--duration", type=float, help="초 단위 자동 종료")
    ap.add_argument("--no-configure", action="store_true", help="팔로워 PID 등 설정을 건너뜀")
    ap.add_argument("--smooth", type=float, default=1.0, metavar="ALPHA",
                    help="EMA 필터 계수 0<α≤1 (1이면 끔, 8장은 0.3). 작을수록 떨림↓ 지연↑")
    add_common_args(ap)
    args = ap.parse_args()
    alpha = args.smooth
    if not 0.0 < alpha <= 1.0:
        raise SystemExit("--smooth는 0보다 크고 1 이하여야 합니다 (예: 0.3).")
    # 계단 입력의 63%에 도달하는 데 걸리는 시간 ≈ 주기 / -ln(1-α)
    lag_ms = 0.0 if alpha >= 1.0 else 1000.0 / args.fps / -math.log(1.0 - alpha)

    lpath = args.leader_calib or (args.leader_id and local_calibration_path("leader", args.leader_id))
    fpath = args.follower_calib or (args.follower_id and local_calibration_path("follower", args.follower_id))
    if not lpath or not fpath:
        raise SystemExit("--leader-id/--follower-id 또는 --leader-calib/--follower-calib를 지정하세요.")
    lcal, fcal = load_calibration(lpath), load_calibration(fpath)

    joints = [n for n in lcal if n in fcal]
    if args.joints:
        want = [j.strip() for j in args.joints.split(",")]
        if missing := [j for j in want if j not in joints]:
            raise SystemExit(f"{missing}가 두 캘리브레이션 파일에 모두 있지 않습니다.")
        joints = want
    if not joints:
        raise SystemExit("리더와 팔로워 캘리브레이션에 공통 관절이 없습니다.")
    lcal = {n: lcal[n] for n in joints}
    fcal = {n: fcal[n] for n in joints}
    l_ids = [lcal[n].id for n in joints]
    f_ids = [fcal[n].id for n in joints]
    modes = {n: norm_mode_for(n, args.norm) for n in joints}

    # 보드 하나에 두 팔: 리더·팔로워 포트가 같으면 버스 하나를 같이 쓴다 (리더 ID는 7~12, 08_shift_ids.py)
    shared = args.leader_port == args.follower_port and args.leader_port != "sim"
    if shared and (overlap := sorted(set(l_ids) & set(f_ids))):
        raise SystemExit(f"보드 하나에 두 팔을 쓰는데 리더·팔로워 ID가 겹칩니다: {overlap}\n"
                         "  리더 팔만 연결해 08_shift_ids.py로 ID를 7~12로 바꾸고, 리더를 --id-offset 6으로 캘리브레이션하세요.")
    leader = open_bus(args.leader_port, args)
    if shared:
        follower = leader
        print(f"보드 하나 모드: {args.leader_port}  리더 ID {l_ids}, 팔로워 ID {f_ids}")
    elif args.leader_port == "sim" and args.follower_port == "sim":
        from sim_serial import default_so101
        follower = open_bus(args.follower_port, args, sim_motors=default_so101(wiggle=False))
    else:
        follower = open_bus(args.follower_port, args)

    torque_on = False
    try:
        for bus, ids, label in ((leader, l_ids, "leader"), (follower, f_ids, "follower")):
            if miss := [i for i in ids if not bus.ping(i)]:
                raise SystemExit(f"[{label}] 응답 없는 모터 ID {miss}")
        ensure_motor_calibration(leader, lcal, "leader")
        ensure_motor_calibration(follower, fcal, "follower")
        configure_leader(leader, lcal)  # 리더는 토크 OFF (사람이 움직임)
        if not args.no_configure:
            configure_follower(follower, fcal)

        # 시작 시 튐 방지: 현재 위치를 목표로 쓴 다음 토크 ON
        present = follower.sync_read("Present_Position", f_ids)
        last_goal = {n: present[fcal[n].id] for n in joints}
        ema = {n: float(last_goal[n]) for n in joints}  # 필터도 팔로워 현재 위치에서 시작
        follower.sync_write("Goal_Position", {fcal[n].id: last_goal[n] for n in joints})
        follower.enable_torque(f_ids)
        torque_on = True

        smooth = "끔" if alpha >= 1.0 else f"α={alpha:g} (지연 약 {lag_ms:.0f}ms)"
        print(f"\n텔레오퍼레이션 시작: {joints}  norm={args.norm} fps={args.fps} "
              f"max_step={args.max_step} smooth={smooth}")
        print("Ctrl+C로 종료\n")
        rate = RateKeeper(args.fps)
        t0 = t_print = time.perf_counter()
        loops, errors = 0, 0
        while args.duration is None or time.perf_counter() - t0 < args.duration:
            try:
                lraw = leader.sync_read("Present_Position", l_ids)
                errors = 0
            except FeetechError as e:
                errors += 1
                if errors >= MAX_CONSECUTIVE_ERRORS:
                    raise SystemExit(f"리더 읽기가 {errors}번 연속 실패해 멈춥니다: {e}")
                rate.sleep()
                continue

            goals, values = {}, {}
            for n in joints:
                v = normalize(lraw[lcal[n].id], lcal[n], modes[n])
                g = unnormalize(v, fcal[n], modes[n])
                if alpha < 1.0:
                    # EMA: smoothed = α·새 목표 + (1-α)·이전 smoothed. 실수로 유지해야
                    # 8장 코드처럼 int로 자를 때 생기는 '목표에 끝까지 못 가는' 오차가 없다.
                    ema[n] = alpha * g + (1.0 - alpha) * ema[n]
                    g = int(round(ema[n]))
                if args.max_step > 0:
                    g = max(last_goal[n] - args.max_step, min(last_goal[n] + args.max_step, g))
                goals[fcal[n].id] = g
                last_goal[n], values[n] = g, v
            follower.sync_write("Goal_Position", goals)

            loops += 1
            now = time.perf_counter()
            if now - t_print >= 0.5:
                hz = loops / (now - t_print)
                summary = "  ".join(f"{SHORT.get(n, n)}={values[n]:6.1f}" for n in joints)
                print(f"\r{hz:5.1f}Hz  {summary}", end="", flush=True)
                t_print, loops = now, 0
            rate.sleep()
    except KeyboardInterrupt:
        pass
    finally:
        if torque_on:
            try:
                follower.disable_torque(f_ids)
                print("\n팔로워 토크 OFF")
            except FeetechError as e:
                print(f"\n[주의] 팔로워 토크를 끄지 못했습니다: {e}. 전원을 직접 끄세요.")
        leader.close()
        if follower is not leader:
            follower.close()
    print("종료")


if __name__ == "__main__":
    main()
