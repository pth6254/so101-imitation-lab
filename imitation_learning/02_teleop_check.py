"""
[2단계] 텔레옵 확인 (녹화 전에 리더-팔로워가 잘 따라오는지)

    python 02_teleop_check.py --preview          # 리더 자세를 MuJoCo 3D로 보기 (팔로워 안 움직임)
    python 02_teleop_check.py                    # 실제 텔레옵, 처음엔 느리게 (max-step 15)
    python 02_teleop_check.py --fast             # 기본 속도 (max-step 40)
    python 02_teleop_check.py --lerobot          # LeRobot 공식 lerobot-teleoperate로 확인 (녹화와 같은 경로)

확인할 것
  - 관절마다 같은 방향으로 움직이는가, 끝까지 따라가는가, 그리퍼가 열리고 닫히는가
  - --lerobot이 잘 되면 lerobot-record도 같은 설정으로 동작한다
Ctrl+C로 종료하면 팔로워 토크가 꺼진다. 팔로워 주변을 비우고 실행할 것.
"""

from __future__ import annotations

import argparse

from il_common import CONTROL, PYTHON, add_common_cli, exe, load_config, robot_args, run, teleop_args


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--preview", action="store_true")
    mode.add_argument("--lerobot", action="store_true")
    ap.add_argument("--fast", action="store_true")
    ap.add_argument("--smooth", type=float, help="EMA 필터 (예: 0.3)")
    args = ap.parse_args()
    cfg = load_config(args.config)
    r = cfg.robot

    if args.preview:
        cmd = [PYTHON, CONTROL / "07_mujoco_preview.py", "--port", r["leader_port"], "--role", "leader",
               "--id", r["leader_id"]]
        raise SystemExit(run(cmd, args.dry_run, cwd=CONTROL))

    if args.lerobot:
        cmd = [exe("lerobot-teleoperate"), *robot_args(cfg), *teleop_args(cfg), "--display_data=false"]
        raise SystemExit(run(cmd, args.dry_run))

    cmd = [PYTHON, CONTROL / "05_teleoperate.py",
           "--leader-port", r["leader_port"], "--follower-port", r["follower_port"],
           "--leader-id", r["leader_id"], "--follower-id", r["follower_id"],
           "--max-step", "40" if args.fast else "15"]
    if args.smooth:
        cmd += ["--smooth", str(args.smooth)]
    raise SystemExit(run(cmd, args.dry_run, cwd=CONTROL))


if __name__ == "__main__":
    main()
