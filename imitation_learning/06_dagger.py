"""
[6단계] 부족한 부분 보충: DAgger (정책 실행 중 사람이 리더로 고쳐 주기)

    python 06_dagger.py --policy act --episodes 10
    python 06_dagger.py --policy smolvla --episodes 10

진행
  1. 정책이 팔로워를 움직인다
  2. 틀리려고 하면 Space(일시정지) → Tab(수정 시작) → 리더로 올바르게 움직임 → Tab(수정 끝)
  3. Space로 정책 실행 재개. 수정한 구간 하나가 에피소드 하나로 저장된다 (intervention=True 표시)
  키: Space 일시정지/재개, Tab 수정 녹화 시작/끝 (Enter는 Hub 업로드 키지만 push_to_hub=false라 올라가지 않음)

수정 데이터는 so101\\data\\<데이터셋 이름>_dagger에 저장된다.
보충 데이터로 다시 학습하려면 (원래 데이터와 합쳐서):
  - 가장 단순한 방법: 같은 상황을 03_record.py --resume으로 직접 시연해 원래 데이터셋에 추가
  - DAgger 데이터셋을 합쳐 쓰려면 LeRobot 데이터셋 병합 기능 사용 (README 참고)
"""

from __future__ import annotations

import argparse
import json

from il_common import (
    DATA, add_common_cli, clean_empty_dataset, confirm, dataset_episodes, exe, load_config, robot_args, run,
    smolvla_rename_map, teleop_args,
)

import importlib.util
_spec = importlib.util.spec_from_file_location("evaluate", __file__.replace("06_dagger.py", "05_evaluate.py"))
_ev = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_ev)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--policy", choices=["act", "smolvla"], default="act")
    ap.add_argument("--name", help="04_train.py --name으로 지정한 출력 폴더 이름")
    ap.add_argument("--checkpoint")
    ap.add_argument("--episodes", type=int, default=10, help="모을 수정 에피소드 수")
    ap.add_argument("-y", "--yes", action="store_true")
    args = ap.parse_args()
    cfg = load_config(args.config)
    ck = _ev.resolve_checkpoint(args, cfg)
    ptype = _ev.policy_type(ck)
    name = f"{cfg.dataset['name']}_dagger"
    root = DATA / name
    if not args.dry_run:
        clean_empty_dataset(root)
    resume = (dataset_episodes(root) or 0) > 0

    cmd = [exe("lerobot-rollout"), "--strategy.type=dagger", f"--strategy.num_episodes={args.episodes}",
           f"--policy.path={ck}", *robot_args(cfg), *teleop_args(cfg), f"--task={cfg.task}",
           f"--dataset.repo_id=local/{name}", f"--dataset.root={root}", f"--dataset.single_task={cfg.task}",
           "--dataset.push_to_hub=false"]
    if resume:
        cmd.append("--resume=true")
    if ptype == "smolvla":
        cmd.append(f"--rename_map={json.dumps(smolvla_rename_map(cfg))}")
    print(f"정책: {ptype}  체크포인트: {ck}")
    print(f"수정 데이터: {root}" + (" (이어서 추가)" if resume else " (새로 생성)"))
    if not args.dry_run and not confirm("정책이 팔로워를 움직이고, 수정할 때는 리더를 씁니다. 시작할까요", args.yes):
        raise SystemExit("취소했습니다.")
    raise SystemExit(run(cmd, args.dry_run))


if __name__ == "__main__":
    main()
