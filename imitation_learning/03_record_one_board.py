"""
[3단계, 보드 하나용] 시연 녹화 — 리더로 팔로워를 움직이며 카메라·관절을 LeRobot 데이터셋으로 저장

    python 03_record_one_board.py                  # config.toml의 episodes개 (새 데이터셋)
    python 03_record_one_board.py --episodes 10    # 이번에 녹화할 개수만 바꿈 (처음엔 10개로 시험 권장)
    python 03_record_one_board.py --resume         # 기존 데이터셋에 이어서 녹화 (실패 상황 보충 등)

언제 쓰나
  보드 하나에 두 팔(리더 ID 1~6, 팔로워 ID 7~12)을 연결한 지금 구성에서는 LeRobot 공식
  lerobot-record(03_record.py)를 쓸 수 없다. 이 스크립트는 7장 모터 코드로 텔레옵하면서
  lerobot-record와 같은 형식(observation.state / action / observation.images.<카메라>)으로 저장한다.
  → 04_train.py(ACT·SmolVLA 학습)를 그대로 쓸 수 있다.

준비
  config.toml [robot]: leader_port = follower_port = "COM3", leader_id / follower_id = 캘리브레이션 이름
  control_calibration\\calibration\\leader\\<leader_id>.json, follower\\<follower_id>.json 이 있어야 함
  Qt UI·텔레옵 등 COM3를 쓰는 프로그램은 먼저 닫을 것

진행 (이 콘솔 창을 클릭해 둔 상태에서 키 입력)
  [녹화]  episode_time_s 동안 리더로 시연         →/n/Space: 일찍 끝냄   ←/r: 이번 것 버리고 다시   Esc/q: 종료
  [리셋]  reset_time_s 동안 물체를 제자리에 (팔로워는 계속 리더를 따라옴, 녹화 안 함)
          →/n: 리셋 일찍 끝냄   ←/r: 방금 녹화한 에피소드를 버리고 다시   Esc/q: 방금 것을 저장하고 종료
  에피소드는 리셋이 끝날 때 저장된다 (영상 인코딩에 몇 초 걸림, 그동안 팔로워는 제자리 유지)

좋은 데이터 요령
  - 시작 자세를 매번 같게, 물체 위치는 조금씩 다르게
  - 카메라(노트북 위치·화면 각도)·조명·작업대는 끝까지 고정
  - 망설이지 말고 일정한 속도로. 실패한 시연은 ←로 다시

데이터는 so101\\data\\<name>에만 저장된다 (HF Hub에 올리지 않음).
"""

from __future__ import annotations

import argparse
import shutil
import time

from il_common import add_common_cli, clean_empty_dataset, confirm, dataset_episodes, load_config
from il_hw import FEATURE_NAMES, ArmPair, CameraLost, CameraSet, ErrorCounter, KeyReader, beep
from feetech_bus import FeetechError
from so101_common import RateKeeper

ROBOT_TYPE = "so101_follower"


def make_features(cfg) -> dict:
    from lerobot.utils.feature_utils import combine_feature_dicts, hw_to_dataset_features
    joints = {n: float for n in FEATURE_NAMES}
    cams = {c["name"]: (c["height"], c["width"], 3) for c in cfg.cameras}
    return combine_feature_dicts(hw_to_dataset_features(joints, "action"),
                                 hw_to_dataset_features({**joints, **cams}, "observation"))


def same_features(a: dict, b: dict) -> bool:
    def key(f):
        return {k: (v["dtype"], tuple(v["shape"]), tuple(v.get("names") or [])) for k, v in f.items()
                if k.startswith(("observation.", "action"))}
    return key(a) == key(b)


def parse_test_keys(text):
    """시험용 '3:next,5:quit' → [(3.0,'next'), (5.0,'quit')] (시작 후 경과 초)."""
    if not text:
        return None
    return [(float(t), k) for t, k in (tok.split(":") for tok in text.split(","))]


def phase(arms, cams, keys, rate, seconds, label, ep_label, *, dataset=None, task=None, errs=None):
    """seconds 동안 텔레옵. dataset이 있으면 매 프레임 저장. 반환: ('timeout'|'next'|'redo'|'quit', 프레임 수)"""
    t0 = t_print = time.perf_counter()
    frames = loops = 0
    while True:
        now = time.perf_counter()
        if now - t0 >= seconds:
            return "timeout", frames
        k = keys.poll()
        if k:
            return k, frames
        try:
            state = arms.follower_state()          # 관측: 이번 명령 전 팔로워 자세
            action = arms.leader_action()          # 행동: 리더 자세 (= 팔로워 목표)
            arms.send(action)
            errs.ok()
        except FeetechError as e:
            errs.fail(e)
            rate.sleep()
            continue
        if dataset is not None:
            frame = {"observation.state": state, "action": action, "task": task}
            for name, img in cams.read().items():
                frame[f"observation.images.{name}"] = img
            dataset.add_frame(frame)
            frames += 1
        loops += 1
        if now - t_print >= 0.5:
            hz = loops / (now - t_print) if now > t_print else 0
            print(f"\r  [{label}] {ep_label}  {now - t0:5.1f}/{seconds:.0f}s  {hz:4.1f}Hz"
                  + (f"  프레임 {frames}" if dataset is not None else "") + "      ", end="", flush=True)
            t_print, loops = now, 0
        rate.sleep()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--resume", action="store_true", help="기존 데이터셋에 이어서 녹화")
    ap.add_argument("--episodes", type=int, help="이번에 녹화할 에피소드 수")
    ap.add_argument("--episode-time", type=float, help="에피소드 최대 길이(초), 기본 config")
    ap.add_argument("--reset-time", type=float, help="리셋 시간(초), 기본 config")
    ap.add_argument("--max-step", type=int, default=40, help="팔로워 한 주기 최대 raw 변화 (30fps에서 40 ≈ 105도/초)")
    ap.add_argument("--sim", action="store_true", help="가상 모터·카메라로 시험 (하드웨어 없이)")
    ap.add_argument("--test-keys", help=argparse.SUPPRESS)
    ap.add_argument("-y", "--yes", action="store_true")
    args = ap.parse_args()
    cfg = load_config(args.config)
    ds_cfg = cfg.dataset
    fps = int(ds_cfg["fps"])
    n_target = args.episodes or ds_cfg["episodes"]
    ep_time = args.episode_time or ds_cfg["episode_time_s"]
    reset_time = args.reset_time if args.reset_time is not None else ds_cfg["reset_time_s"]
    root, repo_id = cfg.dataset_root, cfg.dataset_repo_id
    features = make_features(cfg)

    clean_empty_dataset(root)
    if args.resume:
        if dataset_episodes(root) is None:
            raise SystemExit(f"이어서 녹화할 데이터셋이 없습니다: {root}\n  --resume 없이 실행하세요.")
    elif root.exists() and any(root.iterdir()):
        raise SystemExit(f"데이터셋 폴더가 이미 있습니다: {root}\n"
                         "  이어서 녹화: --resume   /   새로 만들기: config.toml [dataset] name 변경")

    print(f"작업: \"{cfg.task}\"")
    print(f"녹화: {n_target}개 × 최대 {ep_time:g}초 (사이 리셋 {reset_time:g}초), {fps}fps, 카메라 "
          f"{[c['name'] for c in cfg.cameras]}")
    print(f"저장: {root}" + ("  (이어서)" if args.resume else ""))
    if args.dry_run:
        print("(--dry-run: 하드웨어를 열지 않음)")
        return
    if not confirm("팔로워가 리더를 따라 움직입니다. 주변을 비웠나요? 시작할까요", args.yes):
        raise SystemExit("취소했습니다.")

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    arms = cams = dataset = None
    saved = 0
    try:
        arms = ArmPair(cfg, need_leader=True, max_step=args.max_step, sim=args.sim)
        print(arms.describe())
        cams = CameraSet(cfg.cameras, sim=args.sim)
        n_cam = len(cfg.cameras)
        if args.resume:
            dataset = LeRobotDataset.resume(repo_id, root=root, image_writer_threads=4 * n_cam)
            if not same_features(dataset.meta.features, features):
                raise SystemExit("기존 데이터셋과 지금 config(카메라 이름·해상도, 관절)가 다릅니다. 같은 구성으로 이어서 녹화해야 합니다.")
            if dataset.meta.fps != fps:
                raise SystemExit(f"기존 데이터셋 fps {dataset.meta.fps}와 config fps {fps}가 다릅니다.")
            print(f"기존 {dataset.meta.total_episodes}개에 {n_target}개를 추가합니다.")
        else:
            dataset = LeRobotDataset.create(repo_id, fps, features, root=root, robot_type=ROBOT_TYPE,
                                            use_videos=True, image_writer_threads=4 * n_cam)

        keys = KeyReader(parse_test_keys(args.test_keys))
        errs = ErrorCounter()
        rate = RateKeeper(fps)
        arms.torque(True)
        print("\n키: →/n 다음  ←/r 다시  Esc/q 종료  (이 콘솔 창을 클릭해 두세요)\n")

        quit_ = False
        while saved < n_target and not quit_:
            ep_label = f"에피소드 {saved + 1}/{n_target}"
            beep("start")
            print(f"\n▶ {ep_label} 녹화 시작")
            result, frames = phase(arms, cams, keys, rate, ep_time, "녹화", ep_label,
                                   dataset=dataset, task=cfg.task, errs=errs)
            print()
            if result == "redo":
                dataset.clear_episode_buffer()
                print(f"  ✗ 버림 → {ep_label} 다시 녹화")
                continue
            if frames < fps:  # 1초 미만은 저장하지 않음
                dataset.clear_episode_buffer()
                print(f"  ✗ {frames}프레임뿐이라 저장하지 않음")
                if result == "quit":
                    break
                continue
            beep("end")
            if result == "quit":
                quit_ = True
            elif saved + 1 < n_target and reset_time > 0:
                print(f"  ■ 녹화 끝 ({frames}프레임). 리셋: 물체를 제자리에 두세요 (←: 방금 것 버림)")
                r2, _ = phase(arms, cams, keys, rate, reset_time, "리셋", ep_label, errs=errs)
                print()
                if r2 == "redo":
                    dataset.clear_episode_buffer()
                    print(f"  ✗ 방금 에피소드를 버림 → {ep_label} 다시 녹화")
                    continue
                quit_ = r2 == "quit"
            print("  저장 중 (영상 인코딩)...", end="", flush=True)
            t = time.perf_counter()
            dataset.save_episode()
            saved += 1
            print(f" 완료 {time.perf_counter() - t:.1f}s  (이번 실행 {saved}/{n_target}, "
                  f"데이터셋 전체 {dataset.meta.total_episodes}개)")
            if cams.stale > frames * len(cams.cams) * 0.2:
                print(f"  [주의] 카메라 새 프레임이 늦게 오는 경우가 많았습니다 ({cams.stale}회). "
                      "카메라 fps·USB 연결을 확인하세요.")
            cams.stale = 0
    except KeyboardInterrupt:
        print("\nCtrl+C: 녹화 중이던 에피소드는 버리고 종료합니다.")
        if dataset is not None:
            dataset.clear_episode_buffer()
    except CameraLost as e:
        print(f"\n[카메라 끊김] {e}\n  녹화 중이던 에피소드는 버리고 종료합니다. "
              f"이미 저장한 {saved}개는 남습니다 (이어서 녹화: --resume).")
        if dataset is not None:
            dataset.clear_episode_buffer()
    finally:
        if arms is not None:
            arms.close()
        if cams is not None:
            cams.close()
        if dataset is not None:
            dataset.finalize()
    total = dataset_episodes(root)
    if not args.resume and saved == 0 and root.exists():
        shutil.rmtree(root, ignore_errors=True)
        print(f"저장한 에피소드가 없어 빈 데이터셋 폴더를 지웠습니다: {root}")
        return
    print(f"\n이번에 {saved}개 저장. 데이터셋 {root}: 전체 {total}개 에피소드")
    print("다음 단계: python 04_train.py --policy act   (또는 --policy smolvla)")


if __name__ == "__main__":
    main()
