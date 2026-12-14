"""
[4단계] 학습 (GPU)

    python 04_train.py --policy smolvla      # 기초 모델 smolvla_base에 내 데이터로 추가 학습
    python 04_train.py --policy act          # 같은 데이터로 ACT를 처음부터 학습 (비교용)
    python 04_train.py --policy act --resume # 끊긴 학습 이어서
    python 04_train.py --policy act --steps 2000 --name act_quick   # 짧게 시험 (출력 폴더 이름 지정)

  - Windows 문제를 고친 tools\\lerobot_train_win.py로 lerobot-train을 실행한다.
  - 결과: so101\\outputs\\<policy>_<데이터셋 이름>\\checkpoints\\<step>\\pretrained_model
          (마지막 것은 checkpoints\\last → 05_evaluate.py가 기본으로 사용)
  - SmolVLA는 config 카메라를 순서대로 camera1, camera2, camera3에 연결한다 (rename_map).
  - HF Hub에는 아무것도 올리지 않는다 (push_to_hub=false, trackio 끔).

이 PC(RTX 4060 8GB) 측정값: SmolVLA batch 16 ≈ 1.6 step/초(4.9GB), batch 32는 메모리 부족.
"""

from __future__ import annotations

import argparse
import json
from datetime import datetime

from il_common import (
    OUTPUTS, PYTHON, TRAIN_WIN, add_common_cli, default_output_dir, last_checkpoint, load_config, run,
    smolvla_rename_map,
)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--policy", choices=["act", "smolvla"], required=True)
    ap.add_argument("--steps", type=int)
    ap.add_argument("--batch-size", type=int)
    ap.add_argument("--name", help="출력 폴더 이름 (기본: <policy>_<데이터셋 이름>)")
    ap.add_argument("--resume", action="store_true", help="같은 출력 폴더의 마지막 체크포인트에서 이어서")
    ap.add_argument("--save-freq", type=int, help="체크포인트 저장 간격 (기본: 전체의 1/5)")
    ap.add_argument("--dataset-name", help="data\\ 아래 다른 데이터셋으로 학습 (예: 07_merge_dagger.py 결과)")
    # 시험용: config 대신 HF Hub 데이터셋 (예: lerobot/svla_so101_pickplace)
    ap.add_argument("--repo-id", help=argparse.SUPPRESS)
    args = ap.parse_args()
    cfg = load_config(args.config)
    if args.dataset_name:
        cfg["dataset"] = {**cfg.dataset, "name": args.dataset_name}
    tcfg = cfg["train"][args.policy]
    steps = args.steps or tcfg["steps"]
    batch = args.batch_size or tcfg["batch_size"]
    out = OUTPUTS / args.name if args.name else default_output_dir(args.policy, cfg)

    if args.resume:
        train_cfg = last_checkpoint(out) / "train_config.json"
        if not train_cfg.exists():
            raise SystemExit(f"이어서 할 체크포인트가 없습니다: {train_cfg}")
        cmd = [PYTHON, TRAIN_WIN, f"--config_path={train_cfg}", "--resume=true"]
        if args.steps:
            cmd.append(f"--steps={steps}")
        raise SystemExit(run(cmd, args.dry_run))

    if out.exists() and any(out.iterdir()):
        stamp = datetime.now().strftime("%m%d_%H%M")
        raise SystemExit(f"출력 폴더가 이미 있습니다: {out}\n"
                         f"  이어서: --resume   /   새로: --name {out.name}_{stamp}")

    if args.repo_id:
        data_args = [f"--dataset.repo_id={args.repo_id}"]
    else:
        info = cfg.dataset_root / "meta" / "info.json"
        if not info.exists():
            raise SystemExit(f"데이터셋이 없습니다: {cfg.dataset_root}\n  python 03_record.py 를 먼저 실행하세요.")
        j = json.loads(info.read_text(encoding="utf-8"))
        print(f"데이터셋: {cfg.dataset['name']} ({j.get('total_episodes')}개 에피소드, {j.get('total_frames')} 프레임)")
        data_args = [f"--dataset.repo_id={cfg.dataset_repo_id}", f"--dataset.root={cfg.dataset_root}"]

    if args.policy == "smolvla":
        policy_args = [f"--policy.path={tcfg['base_model']}"]
        rename = smolvla_rename_map(cfg) if not args.repo_id else {
            "observation.images.up": "observation.images.camera1",
            "observation.images.side": "observation.images.camera2"}
        policy_args.append(f"--rename_map={json.dumps(rename)}")
    else:
        policy_args = ["--policy.type=act"]

    save_freq = args.save_freq or max(1, steps // 5)
    cmd = [PYTHON, TRAIN_WIN, *policy_args, *data_args,
           f"--batch_size={batch}", f"--steps={steps}", f"--save_freq={save_freq}", "--log_freq=100",
           "--num_workers=2", "--policy.device=cuda", "--policy.push_to_hub=false",
           "--trackio.enable=false", "--save_checkpoint_to_hub=false",
           f"--output_dir={out}", f"--job_name={out.name}"]
    print(f"정책: {args.policy}  steps={steps}  batch={batch}  저장 간격={save_freq}")
    print(f"출력: {out}")
    rc = run(cmd, args.dry_run)
    if rc == 0 and not args.dry_run:
        print(f"\n체크포인트: {last_checkpoint(out)}")
        print(f"다음 단계: python 05_evaluate.py --policy {args.policy}" + (f" --name {args.name}" if args.name else ""))
    raise SystemExit(rc)


if __name__ == "__main__":
    main()
