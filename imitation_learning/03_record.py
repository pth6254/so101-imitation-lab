"""
[3단계] 시연 녹화 (lerobot-record)

    python 03_record.py                 # config.toml의 episodes개 녹화 (새 데이터셋)
    python 03_record.py --resume        # 기존 데이터셋에 이어서 녹화 (실패 상황 보충 등)
    python 03_record.py --episodes 10   # 이번에 녹화할 개수만 바꿈
    python 03_record.py --display       # 카메라·관절 화면 표시 (rerun)

녹화 중 키보드
    →  이번 에피소드를 일찍 끝냄 (리셋 시간에는 리셋을 일찍 끝냄)
    ←  이번 에피소드를 버리고 다시 녹화
    Esc  녹화 종료 (그때까지 녹화한 것은 저장됨)

좋은 데이터 요령
  - 시작 자세를 매번 같게, 물체 위치는 조금씩 다르게
  - 카메라·조명·작업대는 끝까지 고정
  - 망설이지 말고 일정한 속도로. 실패한 시연은 ←로 다시
  - 한 번에 50개가 힘들면 10~20개씩 나눠서 --resume

데이터는 so101\\data\\<name>에만 저장된다 (--dataset.push_to_hub=false로 고정, HF Hub에 올리지 않음).
"""

from __future__ import annotations

import argparse
import json

from il_common import (
    add_common_cli, clean_empty_dataset, confirm, exe, load_config, robot_args, run, teleop_args,
)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--resume", action="store_true", help="기존 데이터셋에 이어서 녹화")
    ap.add_argument("--episodes", type=int, help="이번에 녹화할 에피소드 수")
    ap.add_argument("--display", action="store_true", help="rerun 화면으로 카메라·관절 표시")
    ap.add_argument("--no-sound", action="store_true", help="음성 안내 끄기")
    ap.add_argument("-y", "--yes", action="store_true", help="확인 질문 건너뛰기")
    args = ap.parse_args()
    cfg = load_config(args.config)
    ds = cfg.dataset
    root = cfg.dataset_root
    n = args.episodes or ds["episodes"]

    if not args.dry_run:
        clean_empty_dataset(root)
    info = root / "meta" / "info.json"
    if args.resume:
        if not info.exists():
            raise SystemExit(f"이어서 녹화할 데이터셋이 없습니다: {root}\n  --resume 없이 실행하세요.")
        j = json.loads(info.read_text(encoding="utf-8"))
        cams_data = sorted(k.split(".")[-1] for k in j["features"] if k.startswith("observation.images."))
        cams_cfg = sorted(c["name"] for c in cfg.cameras)
        if cams_data != cams_cfg:
            raise SystemExit(f"데이터셋 카메라 {cams_data}와 config 카메라 {cams_cfg}가 다릅니다. 같은 구성으로 이어서 녹화해야 합니다.")
        print(f"기존 {j.get('total_episodes')}개 에피소드에 {n}개를 추가합니다.")
    elif root.exists() and any(root.iterdir()):
        raise SystemExit(f"데이터셋 폴더가 이미 있습니다: {root}\n"
                         "  이어서 녹화: --resume   /   새로 만들기: config.toml [dataset] name 변경")

    print(f"작업: \"{cfg.task}\"")
    print(f"녹화: {n}개 × 최대 {ds['episode_time_s']}초 (사이 리셋 {ds['reset_time_s']}초), 카메라 "
          f"{[c['name'] for c in cfg.cameras]}")
    print(f"저장: {root}")

    cmd = [exe("lerobot-record"), *robot_args(cfg), *teleop_args(cfg),
           f"--dataset.repo_id={cfg.dataset_repo_id}", f"--dataset.root={root}",
           f"--dataset.single_task={cfg.task}", f"--dataset.num_episodes={n}",
           f"--dataset.episode_time_s={ds['episode_time_s']}", f"--dataset.reset_time_s={ds['reset_time_s']}",
           f"--dataset.fps={ds['fps']}", "--dataset.push_to_hub=false",
           f"--display_data={'true' if args.display else 'false'}",
           f"--play_sounds={'false' if args.no_sound else 'true'}"]
    if args.resume:
        cmd.append("--resume=true")
    if not args.dry_run and not confirm("팔로워가 리더를 따라 움직입니다. 주변을 비웠나요? 시작할까요", args.yes):
        raise SystemExit("취소했습니다.")
    rc = run(cmd, args.dry_run)
    if rc != 0 and not args.dry_run and not args.resume:
        clean_empty_dataset(root)  # 연결 실패 등으로 한 개도 녹화하지 못했으면 빈 폴더 정리
    if rc == 0 and not args.dry_run:
        print("\n다음 단계: python 00_check_setup.py (에피소드 수 확인) → python 04_train.py --policy act / smolvla")
    raise SystemExit(rc)


if __name__ == "__main__":
    main()
