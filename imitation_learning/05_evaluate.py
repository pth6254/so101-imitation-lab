"""
[5단계] 학습한 정책으로 로봇 실행·평가 (lerobot-rollout)

    python 05_evaluate.py --policy act                 # [evaluate] episodes회 실행하며 녹화, 끝나고 성공 횟수 입력
    python 05_evaluate.py --policy smolvla
    python 05_evaluate.py --policy act --free 30       # 녹화 없이 30초 자유 실행 (동작만 보기)
    python 05_evaluate.py --checkpoint outputs\\act_x\\checkpoints\\010000\\pretrained_model   # 특정 체크포인트

  - 기본(episodic): 에피소드마다 최대 episode_time_s초 정책 실행 → reset_time_s초 동안 물체를 제자리에.
    →: 에피소드/리셋을 일찍 끝냄, ←: 이번 에피소드 다시, Esc: 종료
  - 실행 장면은 so101\\data\\eval\\...에 데이터셋으로 저장 (나중에 실패 원인 확인용, HF Hub에 안 올림)
  - 끝나면 성공 횟수를 물어 imitation_learning\\results\\eval_results.csv에 기록 → ACT·SmolVLA 비교

안전: 처음 실행할 때는 팔로워 주변을 비우고, 이상하면 바로 Esc/Ctrl+C 또는 전원 차단.
카메라 이름·번호·해상도는 녹화 때와 같아야 한다 (config.toml을 바꾸지 말 것).
"""

from __future__ import annotations

import argparse
import csv
import json
from datetime import datetime
from pathlib import Path

from il_common import (
    DATA, OUTPUTS, RESULTS, add_common_cli, clean_empty_dataset, confirm, default_output_dir, exe,
    last_checkpoint, load_config, robot_args, run, smolvla_rename_map,
)


def resolve_checkpoint(args, cfg) -> Path:
    if args.checkpoint:
        ck = Path(args.checkpoint)
    else:
        out = OUTPUTS / args.name if args.name else default_output_dir(args.policy, cfg)
        ck = last_checkpoint(out)
    if not (ck / "config.json").exists():
        raise SystemExit(f"체크포인트가 없습니다: {ck}\n  python 04_train.py --policy {args.policy} 를 먼저 실행하세요.")
    return ck.resolve()


def policy_type(ck: Path) -> str:
    return json.loads((ck / "config.json").read_text(encoding="utf-8")).get("type", "?")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--policy", choices=["act", "smolvla"], default="act")
    ap.add_argument("--name", help="04_train.py --name으로 지정한 출력 폴더 이름")
    ap.add_argument("--checkpoint", help="pretrained_model 폴더 직접 지정")
    ap.add_argument("--episodes", type=int)
    ap.add_argument("--free", type=float, metavar="SEC", help="녹화·평가 없이 SEC초 동안 실행")
    ap.add_argument("--display", action="store_true")
    ap.add_argument("-y", "--yes", action="store_true")
    args = ap.parse_args()
    cfg = load_config(args.config)
    ev = cfg["evaluate"]
    ck = resolve_checkpoint(args, cfg)
    ptype = policy_type(ck)
    n = args.episodes or ev["episodes"]

    cmd = [exe("lerobot-rollout"), f"--policy.path={ck}", *robot_args(cfg), f"--task={cfg.task}",
           f"--display_data={'true' if args.display else 'false'}"]
    if ptype == "smolvla":
        cmd.append(f"--rename_map={json.dumps(smolvla_rename_map(cfg))}")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    eval_name = f"eval_{ptype}_{cfg.dataset['name']}_{stamp}"
    if args.free:
        cmd += ["--strategy.type=base", f"--duration={args.free}"]
    else:
        cmd += ["--strategy.type=episodic",
                f"--dataset.repo_id=local/{eval_name}", f"--dataset.root={DATA / 'eval' / eval_name}",
                f"--dataset.single_task={cfg.task}", f"--dataset.num_episodes={n}",
                f"--dataset.episode_time_s={ev['episode_time_s']}", f"--dataset.reset_time_s={ev['reset_time_s']}",
                "--dataset.push_to_hub=false"]

    print(f"정책: {ptype}  체크포인트: {ck}")
    print("평가: " + (f"{args.free}초 자유 실행" if args.free else f"{n}회 × 최대 {ev['episode_time_s']}초"))
    if not args.dry_run and not confirm("정책이 팔로워를 직접 움직입니다. 주변을 비웠나요? 시작할까요", args.yes):
        raise SystemExit("취소했습니다.")
    rc = run(cmd, args.dry_run)
    if not args.dry_run and not args.free and rc not in (0, 130):
        clean_empty_dataset(DATA / "eval" / eval_name)  # 시작 전에 실패했으면 빈 평가 폴더 정리
    if args.dry_run or args.free or rc not in (0, 130):
        raise SystemExit(rc)

    while True:
        s = input(f"\n성공한 에피소드 수를 입력하세요 (0~{n}, 건너뛰려면 Enter): ").strip()
        if s == "":
            raise SystemExit(rc)
        if s.isdigit() and 0 <= int(s) <= n:
            break
    note = input("메모 (예: 잡기 직전 놓침, Enter 생략): ").strip()
    RESULTS.mkdir(parents=True, exist_ok=True)
    path = RESULTS / "eval_results.csv"
    new = not path.exists()
    with open(path, "a", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["time", "policy", "checkpoint", "dataset", "episodes", "success", "rate", "note"])
        w.writerow([stamp, ptype, str(ck), cfg.dataset["name"], n, int(s), f"{int(s) / n:.0%}", note])
    print(f"기록: {path}  (성공률 {int(s) / n:.0%})")
    print("부족하면: python 03_record.py --resume (실패 상황 보충) 또는 python 06_dagger.py --policy " + ptype)


if __name__ == "__main__":
    main()
