"""
02번에서 찍은 점으로 팔로워 관절의 영점 어긋남을 계산해 보정한다 (로봇 연결 필요 없음)

    python 03_correct_zero.py --grid-mm 5 --grid-px 10.16 10.50            # 계산만
    python 03_correct_zero.py --grid-mm 5 --grid-px 10.16 10.50 --save     # table_map.json에 반영

  - --grid-mm : 모눈 한 칸의 실제 크기,  --grid-px : 화면에서 한 칸의 크기 (가로 세로, 카메라 픽셀)
  - 종이의 실제 거리와 책상 높이가 맞도록 shoulder_lift, elbow_flex, wrist_flex의 영점을 찾는다
  - 모터의 캘리브레이션은 바꾸지 않는다. vision_pick의 위치 계산에만 쓴다 (모방학습에 영향 없음)
  - --zero: 지금 로봇에는 이것을 쓴다. 전에 나온 팔꿈치 10.6도는 집게 모양을 잘못 알아서 생긴 값이었다
  - 2026-12-16부터 04·05번은 이 결과를 쓰지 않는다 (영점 보정은 table_map.py의 ARM_ZERO). 검산용으로만 남겨 둔다
  - 카메라가 책상을 거의 수직으로 내려다본다고 가정한다
"""

import argparse

import numpy as np
from scipy.optimize import least_squares

from table_map import BASE_BOTTOM_MM, MAP_FILE, OFFSET_JOINTS, TableMap, TipReader, fit_table
from il_common import add_common_cli, load_config

PRIOR = 0.3  # 1도 보정할 때마다 0.3mm 오차만큼 불리하게 → 근거 없이 큰 보정을 막는다


def align(a, b):
    """a를 회전·이동(뒤집기 포함)만으로 b에 맞추는 변환 함수."""
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    return lambda x: (x - ca) @ (u @ vt) + cb


def solve(reader, raws, paper):
    def residual(v):
        t = reader.tips(raws, v)
        return np.concatenate([(align(paper, t[:, :2])(paper) - t[:, :2]).ravel(), t[:, 2] - BASE_BOTTOM_MM, v * PRIOR])
    return least_squares(residual, np.zeros(len(OFFSET_JOINTS))).x


def errors(reader, raws, paper, off):
    """점을 하나씩 빼고 종이를 맞춘 뒤 그 점의 (수평, 높이) 오차. off가 None이면 영점도 그 점 없이 다시 구한다."""
    out = []
    for i in range(len(raws)):
        k = np.arange(len(raws)) != i
        o = solve(reader, raws[k], paper[k]) if off is None else off
        t = reader.tips(raws, o)
        out.append((np.linalg.norm(align(paper[k], t[k, :2])(paper[i:i + 1])[0] - t[i, :2]), abs(t[i, 2] - BASE_BOTTOM_MM)))
    return np.array(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--grid-mm", type=float, required=True)
    ap.add_argument("--grid-px", type=float, nargs=2, required=True, metavar=("가로", "세로"))
    ap.add_argument("--zero", action="store_true", help="영점 보정 없이(0도) 화면-로봇 변환만 다시 계산")
    ap.add_argument("--save", action="store_true")
    args = ap.parse_args()
    m = TableMap.load()
    if not all(p.get("raw") for p in m.points):
        raise SystemExit("관절값이 없는 이전 결과입니다. 02_align_table.py로 다시 찍으세요.")
    raws = np.array([p["raw"] for p in m.points], dtype=float)
    paper = np.array([p["px"] for p in m.points]) / np.array(args.grid_px) * args.grid_mm
    reader = TipReader(load_config(args.config), sim=True, offsets={})
    try:
        zero = np.zeros(len(OFFSET_JOINTS))
        off = zero if args.zero else solve(reader, raws, paper)
        before, after = errors(reader, raws, paper, zero), errors(reader, raws, paper, zero if args.zero else None)
        tips = reader.tips(raws, off)
    finally:
        reader.close()
    print("영점 보정:", ", ".join(f"{n} {v:+.1f}도" for n, v in zip(OFFSET_JOINTS, off)))
    print("실제 거리와 비교한 오차 (계산에 쓰지 않은 점으로 검사, mm)")
    for name, e in (("보정 전", before), ("보정 후", after)):
        print(f"  {name}: 수평 평균 {e[:, 0].mean():.1f} 최대 {e[:, 0].max():.1f},  높이 평균 {e[:, 1].mean():.1f} 최대 {e[:, 1].max():.1f}")
    if not args.zero and after.sum() >= before.sum():
        raise SystemExit("보정해도 나아지지 않아 반영하지 않습니다.")
    points = [{**p, "tip": [round(float(v), 1) for v in t]} for p, t in zip(m.points, tips)]
    new = fit_table(points, m.size)
    new.offsets = {n: round(float(v), 2) for n, v in zip(OFFSET_JOINTS, off)}
    print(f"화면 → 로봇 변환 오차: 평균 {np.mean(new.errors):.1f}, 최대 {np.max(new.errors):.1f}mm")
    if args.save:
        new.save()
        print(f"저장: {MAP_FILE}  (이전 파일은 시각을 붙여 남김)")
    else:
        print("(저장하려면 --save)")


if __name__ == "__main__":
    main()
