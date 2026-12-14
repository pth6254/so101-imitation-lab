"""
[1단계] 캘리브레이션 (팔로워·리더)

    python 01_calibrate.py --role follower
    python 01_calibrate.py --role leader
    python 01_calibrate.py --role both

control_calibration\\04_calibrate.py를 --export-lerobot으로 실행한다.
  → 우리 도구용(control_calibration\\calibration\\...)과 LeRobot용(~\\.cache\\huggingface\\lerobot\\calibration\\...)
    두 곳에 저장. lerobot-record / lerobot-rollout은 config.toml의 id로 LeRobot용 파일을 찾는다.

진행 (화면 안내를 따름)
  1. 모든 관절을 가동 범위 가운데에 두고 ENTER (그리퍼는 반쯤 열기)
  2. 각 관절을 끝에서 끝까지 천천히 움직인 뒤 ENTER
  두 팔의 가운데 자세를 비슷하게 잡아야 텔레옵에서 자세가 맞는다.
"""

from __future__ import annotations

import argparse

from il_common import CONTROL, PYTHON, add_common_cli, load_config, run


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--role", choices=["follower", "leader", "both"], required=True)
    ap.add_argument("--inverted", default="", help="방향이 반대인 관절 (쉼표 구분, 04_calibrate.py와 같음)")
    args = ap.parse_args()
    cfg = load_config(args.config)
    r = cfg.robot
    roles = ["follower", "leader"] if args.role == "both" else [args.role]
    for role in roles:
        port, arm_id = r[f"{role}_port"], r[f"{role}_id"]
        print(f"\n===== {role} 캘리브레이션 ({port}, id={arm_id}) =====")
        cmd = [PYTHON, CONTROL / "04_calibrate.py", "--role", role, "--port", port, "--id", arm_id, "--export-lerobot"]
        if args.inverted:
            cmd += ["--inverted", args.inverted]
        rc = run(cmd, args.dry_run, cwd=CONTROL)
        if rc != 0:
            raise SystemExit(f"{role} 캘리브레이션이 실패했습니다 (종료 코드 {rc}).")
    if not args.dry_run:
        print("\n다음 단계: python 02_teleop_check.py --preview  (리더 방향 확인) → python 02_teleop_check.py")


if __name__ == "__main__":
    main()
