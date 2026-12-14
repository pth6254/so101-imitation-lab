"""
run_pipeline.ps1 로그를 읽어 tqdm 같은 진행 막대로 보여준다 (학습 프로세스는 건드리지 않음)

    python watch_progress.py                 # 가장 최근 logs\\run_*.log
    python watch_progress.py --log logs\\run_20261214_1515.log
    python watch_progress.py --once          # 한 번만 출력하고 종료

표시
  [시연 생성]  episode 045/100 → 막대
  [ACT 학습]   87%|████████▋ | 26200/30000 [1:30:12<12:40, 5.00step/s, loss=0.0278]
  [평가]       episode 7/20  성공 5
  끝나면 성공률을 출력하고 종료. Ctrl+C로 보기만 멈춤 (학습은 계속됨)

속도는 최근 몇 분 동안의 step 변화로 계산하고, 처음에는 '학습 시작' 기록 시각부터의 평균을 쓴다.
"""

from __future__ import annotations

import argparse
import re
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

from tqdm import tqdm

HERE = Path(__file__).resolve().parent
STAGE_RE = re.compile(r"^\[(\d{4}-\d\d-\d\d \d\d:\d\d:\d\d)\] ===== (.+)$")
STEP_RE = re.compile(r"^step (\d+)/(\d+) loss=([\d.eE+-]+)")
GEN_RE = re.compile(r"^episode (\d+)/(\d+) saved")
EVAL_RE = re.compile(r"^episode (\d+): success=(True|False)")
RATE_RE = re.compile(r"^success rate: (\d+)/(\d+)")


def latest_log() -> Path:
    logs = sorted((HERE / "logs").glob("run_*.log"), key=lambda p: p.stat().st_mtime)
    if not logs:
        raise SystemExit(f"로그가 없습니다: {HERE / 'logs'}")
    return logs[-1]


def parse(path: Path) -> dict:
    s = {"stage": None, "stage_t": None, "train_t": None, "step": 0, "total": 0, "loss": None,
         "gen": (0, 0), "eval": [], "eval_total": None, "rate": None, "done": False, "failed": None}
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = line.strip()
        if m := STAGE_RE.match(line):
            t, msg = datetime.strptime(m.group(1), "%Y-%m-%d %H:%M:%S"), m.group(2)
            if "학습 시작" in msg:
                s["stage"], s["train_t"] = "train", t
            elif "생성 시작" in msg:
                s["stage"] = "gen"
            elif "평가 시작" in msg:
                s["stage"] = "eval"
                if em := re.search(r"--episodes (\d+)", msg):
                    s["eval_total"] = int(em.group(1))
            elif "전체 완료" in msg:
                s["done"] = True
            elif "실패" in msg:
                s["failed"] = msg
            s["stage_t"] = t
        elif m := STEP_RE.match(line):
            s["step"], s["total"], s["loss"] = int(m.group(1)), int(m.group(2)), float(m.group(3))
        elif m := GEN_RE.match(line):
            s["gen"] = (int(m.group(1)), int(m.group(2)))
        elif m := EVAL_RE.match(line):
            s["eval"].append(m.group(2) == "True")
        elif m := RATE_RE.match(line):
            s["rate"] = (int(m.group(1)), int(m.group(2)))
    return s


def show(s: dict, hist: deque, path: Path) -> str:
    now = time.time()
    if s["failed"]:
        return f"[실패] {s['failed']}  (로그: {path})"
    if s["stage"] == "gen":
        n, total = s["gen"]
        el = (datetime.now() - s["stage_t"]).total_seconds() if s["stage_t"] else 0
        return "[시연 생성] " + tqdm.format_meter(n, total or 1, el, unit="ep")
    if s["stage"] == "train":
        n, total = s["step"], s["total"] or 1
        hist.append((now, n))
        while len(hist) > 2 and now - hist[0][0] > 180:  # 최근 3분 기준 속도
            hist.popleft()
        elapsed = (datetime.now() - s["train_t"]).total_seconds() if s["train_t"] else 0
        dt, dn = hist[-1][0] - hist[0][0], hist[-1][1] - hist[0][1]
        rate = dn / dt if dt > 20 and dn > 0 else (n / elapsed if elapsed > 0 else None)
        post = f"loss={s['loss']:.4f}" if s["loss"] is not None else None
        return "[ACT 학습] " + tqdm.format_meter(n, total, elapsed, rate=rate, unit="step", postfix=post)
    if s["stage"] == "eval" or s["done"]:
        n, ok = len(s["eval"]), sum(s["eval"])
        total = s["eval_total"] or max(n, 1)
        line = f"[평가] {n}/{total} 에피소드, 성공 {ok}"
        if s["rate"]:
            a, b = s["rate"]
            line += f"  →  성공률 {a}/{b} ({a / b:.0%})"
        return line + ("  (전체 완료)" if s["done"] else "")
    return f"[대기] 로그에 진행 기록이 아직 없습니다: {path}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--log", type=Path)
    ap.add_argument("--interval", type=float, default=2.0)
    ap.add_argument("--once", action="store_true")
    args = ap.parse_args()
    path = args.log or latest_log()
    hist: deque = deque()
    print(f"로그: {path}  (Ctrl+C: 보기만 종료, 학습은 계속)")
    try:
        while True:
            s = parse(path)
            text = show(s, hist, path)
            if args.once:
                print(text)
                return
            sys.stdout.write("\r" + text.ljust(110)[:160])
            sys.stdout.flush()
            if s["done"] or s["failed"]:
                print()
                return
            time.sleep(args.interval)
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
