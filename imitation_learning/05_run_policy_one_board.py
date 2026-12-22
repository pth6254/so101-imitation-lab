"""
[5단계, 보드 하나용] 학습한 정책으로 팔로워 실행·평가 (카메라를 보고 정책이 팔로워를 직접 움직임)

    python 05_run_policy_one_board.py --policy act               # [evaluate] episodes회 실행, 매번 성공 여부 입력
    python 05_run_policy_one_board.py --policy smolvla
    python 05_run_policy_one_board.py --policy act --episodes 3 --max-step 10    # 처음엔 느리게
    python 05_run_policy_one_board.py --checkpoint outputs\\act_so101_snack_pick\\checkpoints\\010000\\pretrained_model

언제 쓰나
  보드 하나에 두 팔(리더 1~6, 팔로워 7~12)을 연결한 구성에서는 LeRobot 공식 lerobot-rollout
  (05_evaluate.py)이 팔로워(ID 7~12)를 쓸 수 없다. 이 스크립트는 7장 모터 코드로 팔로워를 움직인다.
  리더 팔은 버스에 연결돼 있어도 되고 읽지 않는다 (토크 OFF 그대로).

진행 (이 콘솔 창을 클릭해 둔 상태에서 키 입력)
  [실행]  episode_time_s 동안 정책이 팔로워를 움직임   →/n: 일찍 끝냄  ←/r: 이번 것 다시  Esc/q: 종료
  [판정]  성공했으면 y, 실패 n (Enter = n)
  [리셋]  팔로워는 제자리에서 힘을 유지. 물체를 제자리에 두고 Enter
  끝나면 imitation_learning\\results\\eval_results.csv에 성공률 기록 (05_evaluate.py와 같은 파일)

안전
  - 처음 실행할 때는 팔로워 주변을 비우고, 이상하면 바로 Esc 또는 Ctrl+C (토크 OFF) / 전원 차단
  - --max-step으로 한 주기(1/fps초) 최대 이동량을 제한 (기본 20 raw ≈ 30fps에서 53도/초)
  - 목표는 캘리브레이션 범위 밖으로 나가지 않게 잘림
  - 카메라 이름·번호·해상도는 녹화 때와 같아야 한다 (config.toml을 바꾸지 말 것)
"""

from __future__ import annotations

import argparse
import csv
import json
import time
from datetime import datetime
from pathlib import Path

import numpy as np

from il_common import (
    OUTPUTS, RESULTS, add_common_cli, confirm, default_output_dir, last_checkpoint, load_config,
    smolvla_rename_map,
)
from il_hw import JOINT_NAMES, ArmPair, CameraLost, CameraSet, ErrorCounter, KeyReader, beep
from feetech_bus import FeetechError
from so101_common import RateKeeper

ROBOT_TYPE = "so101_follower"


def resolve_checkpoint(args, cfg) -> Path:
    if args.checkpoint:
        ck = Path(args.checkpoint)
    else:
        out = OUTPUTS / args.name if args.name else default_output_dir(args.policy, cfg)
        ck = last_checkpoint(out)
    if not (ck / "config.json").exists():
        raise SystemExit(f"체크포인트가 없습니다: {ck}\n  python 04_train.py --policy {args.policy} 를 먼저 실행하세요.")
    return ck.resolve()


def load_policy(ck: Path, cfg, device: str):
    """lerobot-rollout과 같은 방식으로 정책과 전·후처리(정규화)를 불러온다."""
    import torch
    from lerobot.configs import FeatureType, PreTrainedConfig
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    pcfg = PreTrainedConfig.from_pretrained(ck)
    pcfg.pretrained_path = ck
    pcfg.device = device
    policy = get_policy_class(pcfg.type).from_pretrained(ck, config=pcfg)
    policy.to(device).eval()

    # 정책이 기대하는 입력과 config의 카메라·관절이 맞는지 확인
    feats = pcfg.input_features or {}
    want_imgs = {k for k, v in feats.items() if v.type == FeatureType.VISUAL}
    have_imgs = {f"observation.images.{c['name']}" for c in cfg.cameras}
    rename = {}
    if not want_imgs <= have_imgs:
        rename = smolvla_rename_map(cfg)  # smolvla_base 계열: front/wrist → camera1/camera2
        if not want_imgs <= set(rename.values()) | have_imgs:
            raise SystemExit(f"정책이 기대하는 카메라 {sorted(want_imgs)}와 config 카메라 {sorted(have_imgs)}가 맞지 않습니다.")
    state = feats.get("observation.state")
    if state is not None and tuple(state.shape) != (len(JOINT_NAMES),):
        raise SystemExit(f"정책의 observation.state 크기 {tuple(state.shape)} ≠ 관절 {len(JOINT_NAMES)}개")
    act = (pcfg.output_features or {}).get("action")
    if act is not None and tuple(act.shape) != (len(JOINT_NAMES),):
        raise SystemExit(f"정책의 action 크기 {tuple(act.shape)} ≠ 관절 {len(JOINT_NAMES)}개")

    pre, post = make_pre_post_processors(
        policy_cfg=pcfg, pretrained_path=ck,
        preprocessor_overrides={"device_processor": {"device": device},
                                "rename_observations_processor": {"rename_map": rename}})
    return policy, pre, post, pcfg, torch.device(device)


def ask(msg, default="", auto=None):
    if auto is not None:
        print(msg + f" {auto} [auto]")
        return auto
    KeyReader.release()
    try:
        return input(msg).strip().lower() or default
    except EOFError:
        return default


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--policy", choices=["act", "smolvla"], default="act")
    ap.add_argument("--name", help="04_train.py --name으로 지정한 출력 폴더 이름")
    ap.add_argument("--checkpoint", help="pretrained_model 폴더 직접 지정")
    ap.add_argument("--episodes", type=int)
    ap.add_argument("--episode-time", type=float)
    ap.add_argument("--max-step", type=int, default=20, help="팔로워 한 주기 최대 raw 변화 (작을수록 느리고 안전)")
    ap.add_argument("--device", default=None, help="cuda / cpu (기본: GPU가 있으면 cuda)")
    ap.add_argument("--no-amp", action="store_true", help="GPU 혼합 정밀도 끄기")
    ap.add_argument("--sim", action="store_true", help="가상 모터·카메라로 시험")
    ap.add_argument("--test-keys", help=argparse.SUPPRESS)
    ap.add_argument("--auto-judge", choices=["y", "n"], help=argparse.SUPPRESS)
    ap.add_argument("-y", "--yes", action="store_true")
    args = ap.parse_args()
    cfg = load_config(args.config)
    ev = cfg["evaluate"]
    fps = int(cfg.dataset["fps"])
    n = args.episodes or ev["episodes"]
    ep_time = args.episode_time or ev["episode_time_s"]
    ck = resolve_checkpoint(args, cfg)
    ptype = json.loads((ck / "config.json").read_text(encoding="utf-8")).get("type", "?")

    print(f"정책: {ptype}  체크포인트: {ck}")
    print(f"평가: {n}회 × 최대 {ep_time:g}초, {fps}fps, max_step {args.max_step}, 작업 \"{cfg.task}\"")
    if args.dry_run:
        print("(--dry-run: 하드웨어·모델을 열지 않음)")
        return

    import torch
    device = args.device or ("cuda" if torch.cuda.is_available() else "cpu")
    print(f"모델 불러오는 중 ({device})...")
    policy, pre, post, pcfg, dev = load_policy(ck, cfg, device)
    from lerobot.common.control_utils import predict_action
    use_amp = dev.type == "cuda" and not args.no_amp

    if not confirm("정책이 팔로워를 직접 움직입니다. 주변을 비웠나요? 시작할까요", args.yes):
        raise SystemExit("취소했습니다.")

    arms = cams = None
    results: list[bool] = []
    infer_ms: list[float] = []
    try:
        arms = ArmPair(cfg, need_leader=False, max_step=args.max_step, sim=args.sim)
        print(arms.describe())
        cams = CameraSet(cfg.cameras, sim=args.sim)

        def observe():
            obs = {"observation.state": arms.follower_state()}
            for name, img in cams.read().items():
                obs[f"observation.images.{name}"] = img
            return obs

        # 첫 추론은 CUDA 준비 때문에 느리다 → 토크를 켜기 전에 한 번 돌려 둔다
        t = time.perf_counter()
        predict_action(observe(), policy, dev, pre, post, use_amp, task=cfg.task, robot_type=ROBOT_TYPE)
        print(f"준비 완료 (첫 추론 {1000 * (time.perf_counter() - t):.0f}ms)")

        keys = KeyReader(_test_keys(args.test_keys))
        errs = ErrorCounter()
        rate = RateKeeper(fps)
        arms.torque(True)
        print("\n키: →/n 일찍 끝냄  ←/r 다시  Esc/q 종료  (이 콘솔 창을 클릭해 두세요)\n")

        ep = 0
        quit_ = False
        while ep < n and not quit_:
            policy.reset()
            pre.reset() if hasattr(pre, "reset") else None
            beep("start")
            print(f"▶ 에피소드 {ep + 1}/{n} 실행")
            t0 = t_print = time.perf_counter()
            loops = 0
            result = "timeout"
            while time.perf_counter() - t0 < ep_time:
                k = keys.poll()
                if k:
                    result = k
                    break
                try:
                    obs = observe()
                    errs.ok()
                except FeetechError as e:
                    errs.fail(e)
                    rate.sleep()
                    continue
                ti = time.perf_counter()
                action = predict_action(obs, policy, dev, pre, post, use_amp, task=cfg.task, robot_type=ROBOT_TYPE)
                infer_ms.append(1000 * (time.perf_counter() - ti))
                a = action.squeeze(0).float().cpu().numpy() if hasattr(action, "cpu") else np.asarray(action)
                try:
                    arms.send(a)
                except FeetechError as e:
                    errs.fail(e)
                loops += 1
                now = time.perf_counter()
                if now - t_print >= 0.5:
                    hz = loops / (now - t_print)
                    print(f"\r  {now - t0:5.1f}/{ep_time:.0f}s  {hz:4.1f}Hz  추론 최대 {max(infer_ms[-loops:]):.0f}ms"
                          "      ", end="", flush=True)
                    t_print, loops = now, 0
                rate.sleep()
            print()
            beep("end")
            if result == "redo":
                print("  다시 실행합니다.")
                continue
            if result == "quit":
                if ask("  종료합니다. 방금 실행을 판정할까요? [y/N] ", "n", args.auto_judge and "n") != "y":
                    break
                quit_ = True
            s = ask("  성공했나요? [y/N] ", "n", args.auto_judge)
            results.append(s == "y")
            ep += 1
            print(f"  → {'성공' if s == 'y' else '실패'}  (지금까지 {sum(results)}/{len(results)})")
            if ep < n and not quit_:
                ask("  물체를 제자리에 두고 Enter (팔로워는 제자리 유지) ", "", "" if args.auto_judge else None)
    except KeyboardInterrupt:
        print("\nCtrl+C: 종료합니다.")
    except CameraLost as e:
        print(f"\n[카메라 끊김] {e}\n  이번 실행은 판정하지 않고 종료합니다.")
    finally:
        if arms is not None:
            arms.close()
        if cams is not None:
            cams.close()

    if infer_ms:
        print(f"추론 시간: 평균 {np.mean(infer_ms):.1f}ms, 최대 {np.max(infer_ms):.0f}ms "
              f"(1/fps = {1000 / fps:.0f}ms)")
    if not results:
        print("판정한 에피소드가 없어 기록하지 않습니다.")
        return
    ok = sum(results)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    note = "" if args.auto_judge else ask("메모 (예: 잡기 직전 놓침, Enter 생략): ", "")
    RESULTS.mkdir(parents=True, exist_ok=True)
    path = RESULTS / ("eval_results_sim.csv" if args.sim else "eval_results.csv")
    new = not path.exists()
    with open(path, "a", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["time", "policy", "checkpoint", "dataset", "episodes", "success", "rate", "note"])
        w.writerow([stamp, ptype, str(ck), cfg.dataset["name"], len(results), ok,
                    f"{ok / len(results):.0%}", note])
    print(f"성공률 {ok}/{len(results)} ({ok / len(results):.0%})  기록: {path}")
    print("부족하면: python 03_record_one_board.py --resume 로 실패 상황을 보충 녹화 → 다시 학습")


def _test_keys(text):
    if not text:
        return None
    return [(float(t), k) for t, k in (tok.split(":") for tok in text.split(","))]


if __name__ == "__main__":
    main()
