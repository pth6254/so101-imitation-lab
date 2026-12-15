"""
[7단계] 원래 시연 + DAgger 수정 데이터 합치기 → 다시 학습

    python 07_merge_dagger.py
    python 04_train.py --policy act --dataset-name so101_snack_pick_plus_dagger --name act_plus_dagger

  1. DAgger 데이터셋에서 intervention 열을 뺀 사본을 만든다 (원래 데이터셋에는 그 열이 없어서 그대로는 합칠 수 없음)
  2. 원래 데이터셋 + 1의 사본을 합쳐 data\\<name>_plus_dagger 를 만든다
원본 두 데이터셋은 바꾸지 않는다. (lerobot-edit-dataset 사용)
"""

from __future__ import annotations

import argparse
import json

from il_common import DATA, add_common_cli, exe, load_config, run


def features(root):
    return json.loads((root / "meta" / "info.json").read_text(encoding="utf-8"))["features"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--base", help="원래 데이터셋 이름 (기본: config [dataset] name)")
    ap.add_argument("--dagger", help="DAgger 데이터셋 이름 (기본: <base>_dagger)")
    ap.add_argument("--out", help="결과 이름 (기본: <base>_plus_dagger)")
    args = ap.parse_args()
    cfg = load_config(args.config)
    base = args.base or cfg.dataset["name"]
    dagger = args.dagger or f"{base}_dagger"
    out = args.out or f"{base}_plus_dagger"
    base_root, dagger_root, out_root = DATA / base, DATA / dagger, DATA / out
    clean = f"{dagger}_clean"
    clean_root = DATA / clean

    for r in (base_root, dagger_root):
        if not (r / "meta" / "info.json").exists():
            raise SystemExit(f"데이터셋이 없습니다: {r}")
    if out_root.exists():
        raise SystemExit(f"결과 폴더가 이미 있습니다: {out_root} (지우거나 --out으로 다른 이름)")

    edit = exe("lerobot-edit-dataset")
    if "intervention" in features(dagger_root):
        if clean_root.exists():
            raise SystemExit(f"중간 폴더가 이미 있습니다: {clean_root} (이전 실행의 잔여물이면 지우고 다시)")
        rc = run([edit, f"--repo_id=local/{dagger}", f"--root={dagger_root}",
                  f"--new_repo_id=local/{clean}", f"--new_root={clean_root}",
                  "--operation.type=remove_feature", "--operation.feature_names=['intervention']"], args.dry_run)
        if rc:
            raise SystemExit(rc)
        src_name, src_root = clean, clean_root
    else:
        src_name, src_root = dagger, dagger_root

    if not args.dry_run:
        fb, fs = set(features(base_root)), set(features(src_root))
        if fb != fs:
            raise SystemExit(f"두 데이터셋의 열이 다릅니다: 원래에만 {sorted(fb - fs)}, DAgger에만 {sorted(fs - fb)}")

    rc = run([edit, f"--new_repo_id=local/{out}", f"--new_root={out_root}", "--operation.type=merge",
              f"--operation.repo_ids={json.dumps(['local/' + base, 'local/' + src_name])}",
              f"--operation.roots={json.dumps([str(base_root), str(src_root)])}"], args.dry_run)
    if rc == 0 and not args.dry_run:
        if src_root == clean_root:
            import shutil
            shutil.rmtree(clean_root)  # 중간 사본 정리 (원본 DAgger 데이터셋은 그대로)
        j = json.loads((out_root / "meta" / "info.json").read_text(encoding="utf-8"))
        print(f"\n합친 데이터셋: {out_root} ({j.get('total_episodes')}개 에피소드)")
        print(f"다음 단계: python 04_train.py --policy act --dataset-name {out} --name act_{out}")
    raise SystemExit(rc)


if __name__ == "__main__":
    main()
