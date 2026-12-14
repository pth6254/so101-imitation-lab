"""
이미테이션 러닝 단계 스크립트 공통 코드

  - config.toml 읽기 / 검증
  - LeRobot CLI 인자 만들기 (로봇·리더·카메라·데이터셋)
  - 하위 프로세스 실행 (FFmpeg PATH 반영, 인자를 리스트로 넘겨 PowerShell 따옴표 문제 없음)
  - --dry-run: 실행하지 않고 명령만 출력
"""

from __future__ import annotations

import json
import os
import shlex
import subprocess
import sys
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent            # so101\imitation_learning
ROOT = HERE.parent                                 # so101
VENV = ROOT / ".venv" / "Scripts"
PYTHON = VENV / "python.exe"
CONTROL = ROOT / "control_calibration"
TRAIN_WIN = ROOT / "tools" / "lerobot_train_win.py"
DATA = ROOT / "data"
OUTPUTS = ROOT / "outputs"
RESULTS = HERE / "results"

sys.path.insert(0, str(CONTROL))  # so101_common (캘리브레이션 경로 등) 재사용


# ---------------------------------------------------------------------------
# 설정
# ---------------------------------------------------------------------------
class Config(dict):
    @property
    def robot(self): return self["robot"]
    @property
    def cameras(self): return self.get("cameras", [])
    @property
    def task(self): return self["task"]["description"]
    @property
    def dataset(self): return self["dataset"]

    @property
    def dataset_repo_id(self) -> str:
        return f"local/{self.dataset['name']}"

    @property
    def dataset_root(self) -> Path:
        return DATA / self.dataset["name"]


def load_config(path: str | Path | None = None) -> Config:
    path = Path(path) if path else HERE / "config.toml"
    with open(path, "rb") as f:
        cfg = Config(tomllib.load(f))
    problems = []
    for k in ("follower_port", "leader_port", "follower_id", "leader_id"):
        if not cfg.get("robot", {}).get(k):
            problems.append(f"[robot] {k}가 비어 있음")
    names = [c.get("name") for c in cfg.cameras]
    if len(names) != len(set(names)):
        problems.append(f"카메라 이름이 겹침: {names}")
    for c in cfg.cameras:
        for k in ("name", "index", "width", "height", "fps"):
            if k not in c:
                problems.append(f"카메라 {c.get('name', '?')}: {k} 없음")
    if not cfg.get("task", {}).get("description"):
        problems.append("[task] description이 비어 있음")
    if problems:
        raise SystemExit(f"config.toml 오류 ({path}):\n  " + "\n  ".join(problems))
    return cfg


# ---------------------------------------------------------------------------
# LeRobot 인자
# ---------------------------------------------------------------------------
def cameras_arg(cfg: Config) -> str:
    """--robot.cameras 값 (JSON은 draccus가 읽는 YAML의 부분집합)."""
    cams = {c["name"]: {"type": "opencv", "index_or_path": c["index"], "width": c["width"],
                        "height": c["height"], "fps": c["fps"]} for c in cfg.cameras}
    return json.dumps(cams, separators=(",", ":"))


def robot_args(cfg: Config) -> list[str]:
    r = cfg.robot
    args = ["--robot.type=so101_follower", f"--robot.port={r['follower_port']}", f"--robot.id={r['follower_id']}"]
    if cfg.cameras:
        args.append(f"--robot.cameras={cameras_arg(cfg)}")
    return args


def teleop_args(cfg: Config) -> list[str]:
    r = cfg.robot
    return ["--teleop.type=so101_leader", f"--teleop.port={r['leader_port']}", f"--teleop.id={r['leader_id']}"]


def smolvla_rename_map(cfg: Config) -> dict[str, str]:
    """smolvla_base의 카메라 입력은 camera1~3. config의 카메라 순서대로 연결한다."""
    if len(cfg.cameras) > 3:
        raise SystemExit("SmolVLA는 카메라를 최대 3대까지 받습니다.")
    return {f"observation.images.{c['name']}": f"observation.images.camera{i}"
            for i, c in enumerate(cfg.cameras, start=1)}


def dataset_episodes(root: Path) -> int | None:
    """meta/info.json의 에피소드 수 (데이터셋이 없으면 None)."""
    info = root / "meta" / "info.json"
    if not info.exists():
        return None
    return int(json.loads(info.read_text(encoding="utf-8")).get("total_episodes") or 0)


def clean_empty_dataset(root: Path) -> bool:
    """녹화가 시작 전에 실패해 남은 빈 데이터셋 폴더(에피소드 0개, data·videos 없음)를 지운다.
    지웠으면 True. 실제로 녹화된 것이 있으면 절대 지우지 않는다."""
    import shutil
    if not root.exists() or dataset_episodes(root) != 0:
        return False
    for sub in ("data", "videos", "images"):
        d = root / sub
        if d.exists() and any(p.is_file() for p in d.rglob("*")):
            return False
    shutil.rmtree(root)
    print(f"이전에 시작만 하고 실패한 빈 데이터셋 폴더를 정리했습니다: {root}")
    return True


def default_output_dir(policy: str, cfg: Config) -> Path:
    return OUTPUTS / f"{policy}_{cfg.dataset['name']}"


def last_checkpoint(output_dir: Path) -> Path:
    return output_dir / "checkpoints" / "last" / "pretrained_model"


# ---------------------------------------------------------------------------
# 실행
# ---------------------------------------------------------------------------
def env_with_user_path() -> dict:
    """새로 설치한 FFmpeg(사용자 PATH)를 지금 실행하는 프로세스에도 반영."""
    env = dict(os.environ)
    env["PYTHONIOENCODING"] = "utf-8"
    if os.name == "nt":
        import winreg
        try:
            with winreg.OpenKey(winreg.HKEY_CURRENT_USER, "Environment") as k:
                user_path = winreg.QueryValueEx(k, "Path")[0]
            env["Path"] = user_path + ";" + env.get("Path", "")
        except OSError:
            pass
    return env


def show(cmd: list[str]):
    print("\n실행할 명령:")
    print("  " + " ".join(shlex.quote(str(c)) for c in cmd) + "\n")


def run(cmd: list, dry_run: bool = False, cwd: Path | None = None) -> int:
    cmd = [str(c) for c in cmd]
    show(cmd)
    if dry_run:
        print("(--dry-run: 실행하지 않음)")
        return 0
    try:
        return subprocess.call(cmd, env=env_with_user_path(), cwd=str(cwd or ROOT))
    except KeyboardInterrupt:
        return 130


def exe(name: str) -> Path:
    p = VENV / f"{name}.exe"
    if not p.exists():
        raise SystemExit(f"{p}가 없습니다. 가상환경과 lerobot 설치를 확인하세요.")
    return p


def confirm(msg: str, assume_yes: bool = False) -> bool:
    if assume_yes:
        return True
    try:
        return input(f"{msg} [y/N]: ").strip().lower() in ("y", "yes")
    except EOFError:
        return False


def add_common_cli(ap):
    ap.add_argument("--config", help="설정 파일 (기본: imitation_learning\\config.toml)")
    ap.add_argument("--dry-run", action="store_true", help="실행하지 않고 명령만 출력")
