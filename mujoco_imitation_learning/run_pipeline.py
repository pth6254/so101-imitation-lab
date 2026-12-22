"""
9장 시뮬레이션 이미테이션 러닝 전체 실행: 시연 생성 → ACT 학습 → 평가 (Windows·Linux 공용, run_pipeline.ps1과 같은 일)

    python run_pipeline.py [--episodes 100] [--steps 30000] [--eval-episodes 20]

진행 상황: logs/run_*.log  (다른 터미널에서 python watch_progress.py)
"""

import argparse
import os
import subprocess
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--episodes", type=int, default=100)
    ap.add_argument("--steps", type=int, default=30000)
    ap.add_argument("--eval-episodes", type=int, default=20)
    args = ap.parse_args()
    (HERE / "logs").mkdir(exist_ok=True)
    path = HERE / "logs" / f"run_{datetime.now():%Y%m%d_%H%M}.log"
    env = {**os.environ, "PYTHONIOENCODING": "utf-8", "PYTHONUNBUFFERED": "1"}
    print(f"기록: {path}")

    with open(path, "a", encoding="utf-8") as log:
        def write(msg):
            log.write(f"[{datetime.now():%Y-%m-%d %H:%M:%S}] {msg}\n")
            log.flush()
            print(msg, flush=True)

        def step(name, *argv):
            write(f"===== {name} 시작: so101-ik {' '.join(argv)}")
            code = subprocess.call([sys.executable, "-m", "so101_mujoco_ik.cli", *argv], cwd=HERE, env=env,
                                   stdout=log, stderr=subprocess.STDOUT)
            if code:
                write(f"===== {name} 실패 (종료 코드 {code})")
                raise SystemExit(code)
            write(f"===== {name} 완료")

        if (HERE / "data/so101_pick_place/meta/info.json").exists():
            write("기존 데이터셋 data/so101_pick_place 사용 (생성 건너뜀)")
        else:
            step("시연 생성", "generate", "--episodes", str(args.episodes))
        step("ACT 학습", "train", "--steps", str(args.steps))
        step("평가", "infer", "--episodes", str(args.eval_episodes))
        write("===== 전체 완료")


if __name__ == "__main__":
    main()
