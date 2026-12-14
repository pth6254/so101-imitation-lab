"""
lerobot-train Windows 래퍼 (LeRobot 0.7.1)

    python tools\\lerobot_train_win.py --policy.path=lerobot/smolvla_base --dataset.repo_id=... (lerobot-train과 같은 인자)

Windows에서 lerobot-train을 그대로 쓰면 생기는 두 문제를 고친다. LeRobot 코드는 수정하지 않는다.

1. --policy.path=lerobot/smolvla_base 가 'lerobot\\smolvla_base'로 바뀌어 다운로드 실패
   → 로컬 폴더가 아니고 'org/name' 형태면 먼저 snapshot_download로 받아 그 로컬 경로를 넘긴다.
2. 체크포인트 저장 끝에 checkpoints/last 심볼릭 링크를 만들다 WinError 1314 (관리자/개발자 모드 필요)
   → 권한이 필요 없는 디렉터리 정션(junction)으로 만든다. 학습 재개(--resume)도 last 경로로 그대로 동작.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path


def _resolve_policy_path(argv: list[str]) -> list[str]:
    out = []
    for a in argv:
        if a.startswith("--policy.path="):
            value = a.split("=", 1)[1]
            if not Path(value).exists() and value.count("/") == 1 and "\\" not in value:
                from huggingface_hub import snapshot_download
                local = snapshot_download(value)
                print(f"[win] --policy.path {value} → {local}")
                a = f"--policy.path={local}"
        out.append(a)
    return out


def _update_last_checkpoint_junction(checkpoint_dir: Path) -> None:
    import _winapi

    from lerobot.common.train_utils import LAST_CHECKPOINT_LINK
    checkpoint_dir = Path(checkpoint_dir).resolve()
    last = checkpoint_dir.parent / LAST_CHECKPOINT_LINK
    if last.is_symlink() or (hasattr(last, "is_junction") and last.is_junction()):
        os.rmdir(last) if last.is_junction() else last.unlink()  # 정션만 지우고 대상 폴더는 그대로
    elif last.exists():
        raise FileExistsError(f"{last}가 링크가 아닌 실제 폴더라 바꿀 수 없습니다")
    _winapi.CreateJunction(str(checkpoint_dir), str(last))


def main():
    sys.argv = [sys.argv[0]] + _resolve_policy_path(sys.argv[1:])
    if os.name == "nt":
        import lerobot.common.train_utils as tu
        import lerobot.scripts.lerobot_train as lt
        tu.update_last_checkpoint = _update_last_checkpoint_junction
        lt.update_last_checkpoint = _update_last_checkpoint_junction
    from lerobot.scripts.lerobot_train import main as train_main
    train_main()


if __name__ == "__main__":
    main()
