"""
[9·10장 MuJoCo 모델 활용]  실제 팔의 자세를 MuJoCo 가상 SO-101로 미리보기

    # 리더를 손으로 움직이면 화면 속 로봇이 따라 움직인다 (팔로워 토크를 켜기 전 점검용)
    python 07_mujoco_preview.py --port COM3 --role leader --id my_leader

    # 캘리브레이션 JSON 없이: 모터에 저장된 offset/limit을 읽어서 사용
    python 07_mujoco_preview.py --port COM3

    # 하드웨어 없이 (가상 모터가 천천히 움직임)
    python 07_mujoco_preview.py --port sim

    # 방향이 반대로 보이는 관절 뒤집기
    python 07_mujoco_preview.py --port COM3 --role leader --id my_leader --flip wrist_roll,gripper

왜 필요한가
  05_teleoperate.py는 실행하자마자 실제 팔로워가 움직인다. 캘리브레이션이 틀린 관절이 있으면
  팔로워가 엉뚱한 방향으로 갈 수 있다. 이 스크립트로 리더(또는 팔로워)의 자세를 화면에서 먼저
  확인하면, 토크를 켜기 전에 방향·범위·가운데 자세가 틀린 관절을 찾을 수 있다.

변환 (LeRobot 0.7.1 기본인 degrees 정규화와 같음)
  관절: raw ─normalize(degrees)→ 각도 → rad   (가동 범위 가운데 = 0 rad)
  그리퍼: raw ─normalize(0~100)→ % → 모델 그리퍼 범위에 선형 대응
  so101_new_calib 모델은 이 기준(LeRobot 새 캘리브레이션)에 맞춰 만들어진 모델이다.

안전
  실제 모터에는 아무것도 쓰지 않는다 (읽기만 함, 토크도 건드리지 않음).
  물리 시뮬레이션 없이 관절 각도를 바로 넣고 보여 준다 (중력·충돌로 자세가 틀어지지 않음).
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

from feetech_bus import FeetechError
from so101_common import (
    GRIPPER, JOINTS, JointCalibration, RateKeeper, add_common_args, load_calibration,
    local_calibration_path, open_bus, read_motor_calibration, write_calibration,
)
from mujoco_arm import DEFAULT_XML, SHORT, ArmModel, raw_to_qpos  # noqa: F401  (시험에서 이 이름들을 사용)

MAX_CONSECUTIVE_ERRORS = 20


# ---------------------------------------------------------------------------
def sim_calibration() -> dict[str, JointCalibration]:
    """가상 팔을 '가운데 자세에서 캘리브레이션한 것'처럼 만든 값.
    가상 모터는 0이 아닌 offset이 써져야 움직이기 시작하므로 offset이 0이면 1로 둔다."""
    from sim_serial import default_so101
    out = {}
    for name, m in zip(JOINTS, default_so101()):
        off = (m.mech_min + m.mech_max) // 2 - 2047 or 1
        lo, hi = max(0, m.mech_min - off), min(4095, m.mech_max - off)
        out[name] = JointCalibration(id=m.motor_id, drive_mode=0, homing_offset=off, range_min=lo, range_max=hi)
    return out


def load_calib_for(args, bus) -> tuple[dict[str, JointCalibration], str]:
    if args.calib:
        return load_calibration(Path(args.calib)), args.calib
    if args.id:
        if not args.role:
            raise SystemExit("--id를 쓰려면 --role(leader/follower)도 지정하세요.")
        path = local_calibration_path(args.role, args.id)
        if not path.exists():
            raise SystemExit(f"캘리브레이션 파일이 없습니다: {path}\n  04_calibrate.py를 먼저 실행하세요.")
        return load_calibration(path), str(path)
    if args.port == "sim":
        return sim_calibration(), "가상 팔 (캘리브레이션된 상태로 가정)"
    # JSON 없이: 모터 레지스터의 offset/limit 사용
    base = {n: JointCalibration(id=i + args.id_offset, drive_mode=0, homing_offset=0, range_min=0,
                                range_max=4095)
            for n, i in JOINTS.items()}
    return read_motor_calibration(bus, base), "모터에 저장된 offset/limit"


def check_motor_matches(bus, calib):
    """JSON과 모터 값이 다르면 경고만 한다 (미리보기는 모터에 쓰지 않는다)."""
    try:
        motor = read_motor_calibration(bus, calib)
    except FeetechError as e:
        print(f"[경고] 모터 캘리브레이션 값을 읽지 못했습니다: {e}")
        return
    diff = [n for n in calib if (motor[n].homing_offset, motor[n].range_min, motor[n].range_max)
            != (calib[n].homing_offset, calib[n].range_min, calib[n].range_max)]
    if diff:
        print(f"[경고] 모터의 offset/limit이 JSON과 다릅니다: {diff}\n"
              "       화면 자세가 실제와 다를 수 있습니다. 05_teleoperate.py를 실행하면 JSON 값으로 맞춰집니다.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help='COM3 같은 포트 또는 "sim"')
    ap.add_argument("--role", choices=["leader", "follower"])
    ap.add_argument("--id", help="calibration/<role>/<id>.json")
    ap.add_argument("--calib", help="캘리브레이션 JSON 경로 직접 지정 (LeRobot 파일도 가능)")
    ap.add_argument("--flip", default="", help="방향을 뒤집을 관절 (쉼표 구분)")
    ap.add_argument("--xml", default=str(DEFAULT_XML), help="MuJoCo 장면 파일")
    ap.add_argument("--fps", type=float, default=60)
    ap.add_argument("--duration", type=float, help="초 단위 자동 종료")
    ap.add_argument("--no-viewer", action="store_true", help="창 없이 각도만 출력 (시험·원격용)")
    add_common_args(ap)
    args = ap.parse_args()

    try:
        import mujoco  # noqa: F401
        if not args.no_viewer:
            import mujoco.viewer  # noqa: F401
    except ImportError:
        raise SystemExit("MuJoCo가 없습니다: uv pip install mujoco")

    flips = {j.strip() for j in args.flip.split(",") if j.strip()}
    if bad := flips - set(JOINTS):
        raise SystemExit(f"--flip의 {sorted(bad)}는 관절 이름이 아닙니다. 가능: {list(JOINTS)}")

    with open_bus(args.port, args) as bus:
        calib, source = load_calib_for(args, bus)
        joints = [n for n in JOINTS if n in calib]
        ids = [calib[n].id for n in joints]
        if miss := [i for i in ids if not bus.ping(i)]:
            raise SystemExit(f"응답 없는 모터 ID {miss}. 배선과 포트를 확인하세요.")
        if args.port == "sim":
            write_calibration(bus, calib, verify=False)  # 가상 모터만: offset을 쓰면 움직이기 시작함
        elif args.calib or args.id:
            check_motor_matches(bus, calib)

        try:
            arm = ArmModel(Path(args.xml), joints)
        except ValueError as e:
            raise SystemExit(str(e))
        print(f"캘리브레이션: {source}")
        print(f"관절: {joints}" + (f"  뒤집음: {sorted(flips)}" if flips else ""))
        print("모터에는 아무것도 쓰지 않습니다 (읽기 전용). 창을 닫거나 Ctrl+C로 종료\n")

        viewer = None
        if not args.no_viewer:
            import mujoco.viewer
            viewer = mujoco.viewer.launch_passive(arm.model, arm.data,
                                                  show_left_ui=False, show_right_ui=False)
            viewer.cam.lookat[:] = (0.22, 0.0, 0.12)
            viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 1.0, 140.0, -25.0

        rate = RateKeeper(args.fps)
        t0 = t_print = time.perf_counter()
        loops = errors = 0
        values: dict[str, float] = {}
        try:
            while args.duration is None or time.perf_counter() - t0 < args.duration:
                if viewer is not None and not viewer.is_running():
                    break
                try:
                    raw = bus.sync_read("Present_Position", ids)
                    errors = 0
                except FeetechError as e:
                    errors += 1
                    if errors >= MAX_CONSECUTIVE_ERRORS:
                        raise SystemExit(f"읽기가 {errors}번 연속 실패해 멈춥니다: {e}")
                    rate.sleep()
                    continue

                q = {}
                for n in joints:
                    q[n], values[n] = raw_to_qpos(n, raw[calib[n].id], calib[n], arm.range[n], n in flips)
                if viewer is not None:
                    with viewer.lock():
                        arm.set_pose(q)
                    text = "\n".join(f"{n:<14}{values[n]:7.1f}{'%' if n == GRIPPER else '°'}" for n in joints)
                    try:
                        viewer.set_texts((None, mujoco.mjtGridPos.mjGRID_TOPLEFT, "SO-101 preview", text))
                    except (AttributeError, TypeError):
                        pass  # 오래된 MuJoCo에는 화면 글자 기능이 없다
                    viewer.sync()
                else:
                    arm.set_pose(q)

                loops += 1
                now = time.perf_counter()
                if now - t_print >= 0.5:
                    hz = loops / (now - t_print)
                    summary = "  ".join(f"{SHORT[n]}={values[n]:6.1f}" for n in joints)
                    print(f"\r{hz:5.1f}Hz  {summary}", end="", flush=True)
                    t_print, loops = now, 0
                rate.sleep()
        except KeyboardInterrupt:
            pass
        finally:
            if viewer is not None:
                viewer.close()
    print("\n종료")


if __name__ == "__main__":
    sys.exit(main())
