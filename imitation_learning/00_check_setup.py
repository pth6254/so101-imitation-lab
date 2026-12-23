"""
[0단계] 준비 상태 점검 (아무것도 움직이지 않음, 모터는 읽기만)

    python 00_check_setup.py                  # 전체 점검
    python 00_check_setup.py --scan-cameras   # 카메라 번호 0~9를 모두 열어 보고 사진 저장 → config.toml의 index 정하기

점검 항목
  - config.toml 내용
  - 리더·팔로워 포트가 있는지, 모터 ID 1~6이 응답하는지 (ping만, 토크 안 건드림)
  - 캘리브레이션 파일: 우리 도구용 + LeRobot용 (lerobot-record는 LeRobot용을 읽음)
  - 카메라: config의 각 index를 열어 한 장 찍고 results\\camera_check\\에 저장
  - GPU, FFmpeg, 디스크, 데이터셋·체크포인트 현황
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import sys

from il_common import (
    RESULTS, ROOT, add_common_cli, default_output_dir, env_with_user_path, last_checkpoint, linux_cameras, load_config,
)

OKS, BAD, WARN = "✓", "✗", "!"
issues: list[str] = []


def line(mark, text):
    print(f"  {mark} {text}")
    if mark == BAD:
        issues.append(text)


def check_ports(cfg, probe: bool):
    from so101_common import serial_ports
    ports = {p.device: p.description for p in serial_ports()}
    print("\n[포트]")
    if not ports:
        line(BAD, "시리얼 포트가 하나도 없습니다 (보드 USB·전원 확인)")
    for d, desc in ports.items():
        print(f"    {d}: {desc}")
    r = cfg.robot
    if r["follower_port"] == r["leader_port"]:
        # 보드 하나에 두 팔: ID 1~12가 모두 있어야 함 (캘리브레이션 파일의 ID로 확인)
        port = r["follower_port"]
        if port not in ports:
            line(BAD, f"포트 {port}가 없습니다 (config.toml [robot])")
            return
        try:
            from so101_common import load_calibration, local_calibration_path
            want = {}
            for role, arm_id in (("follower", r["follower_id"]), ("leader", r["leader_id"])):
                p = local_calibration_path(role, arm_id)
                want[role] = sorted(c.id for c in load_calibration(p).values()) if p.exists() else \
                    list(range(1, 7) if role == "follower" else range(7, 13))  # 파일이 없으면 보드 하나의 기본 번호
        except Exception as e:
            want = {}
            line(WARN, f"캘리브레이션 파일을 읽지 못해 ID 확인을 건너뜀: {e}")
        if not probe:
            line(OKS, f"보드 하나 모드: 포트 {port} 있음 (리더 ID {want.get('leader')}, 팔로워 ID {want.get('follower')})")
            return
        try:
            from feetech_bus import FeetechBus
            with FeetechBus(port, timeout=0.02, retries=2) as bus:
                found = [i for i in range(1, 13) if bus.ping(i)]
            for role, label in (("leader", "리더"), ("follower", "팔로워")):
                ids = want.get(role) or []
                if ids and all(i in found for i in ids):
                    line(OKS, f"{label} {port}: 모터 ID {ids} 모두 응답")
                else:
                    line(BAD, f"{label} {port}: 필요한 ID {ids}, 응답한 ID {found}")
        except Exception as e:
            line(BAD, f"{port}: 열 수 없음 ({type(e).__name__}: {e}) - 다른 프로그램이 쓰는 중인지 확인")
        return
    for role, key in (("팔로워", "follower_port"), ("리더", "leader_port")):
        port = r[key]
        if port not in ports:
            line(BAD, f"{role} 포트 {port}가 없습니다 (config.toml [robot] {key})")
            continue
        if not probe:
            line(OKS, f"{role} 포트 {port} 있음")
            continue
        try:
            from feetech_bus import FeetechBus
            with FeetechBus(port, timeout=0.02, retries=2) as bus:
                found = [i for i in range(1, 7) if bus.ping(i)]
            if found == list(range(1, 7)):
                line(OKS, f"{role} {port}: 모터 ID 1~6 모두 응답")
            else:
                line(BAD, f"{role} {port}: 응답한 ID {found} (1~6이어야 함)")
        except Exception as e:
            line(BAD, f"{role} {port}: 열 수 없음 ({type(e).__name__}: {e}) - 다른 프로그램이 쓰는 중인지 확인")


def check_calibration(cfg):
    from so101_common import lerobot_calibration_path, local_calibration_path
    print("\n[캘리브레이션]")
    r = cfg.robot
    one_board = r["follower_port"] == r["leader_port"]
    for role, arm_id in (("follower", r["follower_id"]), ("leader", r["leader_id"])):
        lr = lerobot_calibration_path(role, arm_id)
        lc = local_calibration_path(role, arm_id)
        if one_board:  # 보드 하나용 스크립트는 우리 도구용 JSON만 쓴다
            if lc.exists():
                line(OKS, f"{role} '{arm_id}': {lc}")
            else:
                line(BAD, f"{role} '{arm_id}' 없음 → control_calibration/04_calibrate.py --role {role} --id {arm_id}")
            continue
        if lr.exists():
            line(OKS, f"{role} '{arm_id}' LeRobot용 있음: {lr}")
        else:
            line(BAD, f"{role} '{arm_id}' LeRobot용 없음 → python 01_calibrate.py --role {role}")
        if not lc.exists():
            line(WARN, f"{role} '{arm_id}' 우리 도구용 없음 (02_teleop_check.py에 필요): {lc}")


def open_camera(index, width=None, height=None):
    os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")  # LeRobot과 같은 설정
    os.environ.setdefault("OPENCV_LOG_LEVEL", "OFF")                         # 없는 번호를 열 때 나오는 경고 숨김
    import cv2
    cap = cv2.VideoCapture(index, cv2.CAP_V4L2 if sys.platform == "linux" else cv2.CAP_ANY)
    if not cap.isOpened():
        return None, None
    if width:
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    frame = None
    for _ in range(10):  # 처음 몇 장은 검게 나올 수 있다
        ok, f = cap.read()
        if ok:
            frame = f
    backend = cap.getBackendName()
    cap.release()
    return frame, backend


def check_cameras(cfg):
    import cv2
    print("\n[카메라]")
    out = RESULTS / "camera_check"
    out.mkdir(parents=True, exist_ok=True)
    if not cfg.cameras:
        line(WARN, "config.toml에 카메라가 없습니다 (이미지 없이 학습하게 됨)")
    seen = {}
    for c in cfg.cameras:
        if c["index"] in seen:
            line(BAD, f"{c['name']}와 {seen[c['index']]}의 index가 같습니다 ({c['index']})")
        seen[c["index"]] = c["name"]
        frame, backend = open_camera(c["index"], c["width"], c["height"])
        if frame is None:
            line(BAD, f"{c['name']} (index {c['index']}): 열 수 없음 → --scan-cameras로 번호 확인")
            continue
        h, w = frame.shape[:2]
        path = out / f"{c['name']}_index{c['index']}.jpg"
        cv2.imwrite(str(path), frame)
        size_ok = (w, h) == (c["width"], c["height"])
        line(OKS if size_ok else WARN,
             f"{c['name']} (index {c['index']}, {backend}): {w}x{h}"
             + ("" if size_ok else f" (설정 {c['width']}x{c['height']}와 다름)") + f" → {path}")


def scan_cameras():
    import cv2
    out = RESULTS / "camera_check"
    out.mkdir(parents=True, exist_ok=True)
    print("\n[카메라 번호 찾기] index 0~9 (0은 보통 노트북 내장 카메라)")
    found = 0
    known = linux_cameras()  # Windows에서는 비어 있다
    for i in known or range(10):
        frame, backend = open_camera(i)
        if frame is None:
            continue
        found += 1
        h, w = frame.shape[:2]
        path = out / f"scan_index{i}.jpg"
        cv2.imwrite(str(path), frame)
        print(f"  index {i}: {w}x{h} ({backend}) → {path}")
        if i in known:
            print(f"    {known[i][0]}   고정 이름: {known[i][1]}")
    if not found:
        print("  열리는 카메라가 없습니다.")
    print("\n사진을 보고 각 카메라의 index를 config.toml "
          + ("[linux.cameras]에 적으세요 (번호 대신 고정 이름을 적으면 다시 꽂아도 안 바뀝니다)." if known
             else "[[cameras]]에 적으세요."))


def check_system(cfg):
    print("\n[PC]")
    try:
        import torch
        if torch.cuda.is_available():
            line(OKS, f"GPU: {torch.cuda.get_device_name(0)} (torch {torch.__version__})")
        else:
            line(BAD, f"GPU 사용 불가 (torch {torch.__version__}) → CUDA용 PyTorch 필요")
    except ImportError:
        line(BAD, "torch 없음")
    ff = shutil.which("ffmpeg", path=env_with_user_path().get("Path"))
    line(OKS if ff else BAD if os.name == "nt" else WARN, f"FFmpeg: {ff or '없음 (영상 저장·학습에서 오류가 나면 설치)'}")
    free = shutil.disk_usage(ROOT).free / 1e9
    line(OKS if free > 20 else WARN, f"디스크 여유: {free:.0f} GB")


def check_data(cfg):
    print("\n[데이터·모델]")
    root = cfg.dataset_root
    info = root / "meta" / "info.json"
    if info.exists():
        j = json.loads(info.read_text(encoding="utf-8"))
        line(OKS, f"데이터셋 {cfg.dataset['name']}: {j.get('total_episodes')}개 에피소드, "
                  f"{j.get('total_frames')} 프레임 ({root})")
        cams_in_data = sorted(k.split(".")[-1] for k in j.get("features", {}) if k.startswith("observation.images."))
        cams_cfg = sorted(c["name"] for c in cfg.cameras)
        if cams_in_data != cams_cfg:
            line(BAD, f"데이터셋 카메라 {cams_in_data} ≠ config 카메라 {cams_cfg}")
    else:
        line(WARN, f"데이터셋 {cfg.dataset['name']} 아직 없음 → python 03_record.py")
    for policy in ("act", "smolvla"):
        ck = last_checkpoint(default_output_dir(policy, cfg))
        line(OKS if ck.exists() else WARN,
             f"{policy} 체크포인트: {ck if ck.exists() else '없음 → python 04_train.py --policy ' + policy}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--scan-cameras", action="store_true")
    ap.add_argument("--no-probe", action="store_true", help="모터 ping 생략 (포트 존재만 확인)")
    args = ap.parse_args()
    if args.scan_cameras:
        scan_cameras()
        return
    cfg = load_config(args.config)
    r = cfg.robot
    print(f"설정: 팔로워 {r['follower_port']} ({r['follower_id']}), 리더 {r['leader_port']} ({r['leader_id']})")
    print(f"      카메라 {[(c['name'], c['index']) for c in cfg.cameras]}, 작업 \"{cfg.task}\"")
    check_ports(cfg, probe=not args.no_probe)
    check_calibration(cfg)
    check_cameras(cfg)
    check_system(cfg)
    check_data(cfg)
    print("\n" + ("모든 필수 항목 통과." if not issues else f"해결할 항목 {len(issues)}개:\n  - " + "\n  - ".join(issues)))


if __name__ == "__main__":
    main()
