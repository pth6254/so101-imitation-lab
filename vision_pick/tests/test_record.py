"""시연 녹화 시험 (가상 로봇, 가상 카메라): python tests\\test_record.py
녹화한 데이터셋은 data\\test_record_tmp에 만들고 끝나면 지운다."""

import json
import shutil

import pandas as pd

import numpy as np

import test_pick as tp
from il_common import DATA, load_config

th, spin = tp.th, tp.spin
NAME = "test_record_tmp"
ROOT = DATA / NAME


def open_window():
    cfg = load_config(None)
    cfg["demo"] = {"name": NAME, "task": "test task"}
    real = th.hv.Window
    th.hv.Window = lambda *a, **k: tp.pp.Window(cfg, a[1], sim=True, image=tp.IMG, worker=th.FakeWorker(tp.BOX), record=True)
    try:
        w = th.open_window()
    finally:
        th.hv.Window = real
    w.world = tp.World(w)
    return w


def run_once(w, grab=True):
    if w.mover.state == "off":
        tp.start(w)
    else:                                   # 이어서 다시: 팔은 처음 자세에서 힘이 들어간 채
        w.set_place(tp.PLACE)
        w.plan()
        spin(0.1)
        assert w.b_go.isEnabled(), w.note
        w.go()
        spin(until=lambda: w.mover.state == "move")
    assert w.recorder.rec_ev.is_set()
    if grab:
        tp.phase(w, "들어")
        w.world.held = True
        tp.phase(w, "내려놓는")
        tp.wait(w, lambda: not w.mover.grip_hold)
        w.world.held = False
    tp.done(w)
    spin(until=lambda: not w.recorder.busy, timeout=120)


def test_record():
    shutil.rmtree(ROOT, ignore_errors=True)
    try:
        w = open_window()
        t0 = __import__("time").monotonic()
        run_once(w)
        sec = __import__("time").monotonic() - t0
        assert "완료" in w.mover.message, w.mover.message
        rec = w.recorder
        assert rec.saved == 1 and rec.total == 1, (rec.note, rec.saved, rec.total)
        assert "저장했습니다" in rec.note, rec.note
        assert rec.frames < sec * rec.fps * 0.95, (rec.frames, sec)      # 멈춘 프레임을 덜어냈다
        n_saved = rec.frames

        w.world.bag = None                                                 # 놓침: 저장하지 않는다
        run_once(w, grab=False)
        assert "잡지 못했습니다" in w.mover.message
        assert rec.saved == 1 and rec.total == 1 and "저장하지 않았" in rec.note, rec.note
        w.world.on = 0
        th.finish(w)

        # 파일을 직접 읽는다 (LeRobotDataset으로 영상까지 열면 이 PC에서는 메모리가 모자란다)
        info = json.loads((ROOT / "meta" / "info.json").read_text(encoding="utf-8"))
        assert info["total_episodes"] == 1 and info["total_frames"] == n_saved, (info["total_episodes"], info["total_frames"], n_saved)
        for cam in ("front", "wrist"):
            assert list((ROOT / "videos" / f"observation.images.{cam}").rglob("*.mp4")), cam
        df = pd.concat(pd.read_parquet(f) for f in (ROOT / "data").rglob("*.parquet"))
        act, state = np.stack(df["action"].to_numpy()), np.stack(df["observation.state"].to_numpy())
        assert len(df) == n_saved and act.shape[1] == 6 and state.shape[1] == 6
        assert act[:, 5].max() > 15 and act[:, 5].min() < 5, (act[:, 5].min(), act[:, 5].max())  # 집게를 벌렸다 닫았다
        # 관절이 튀지 않는다 (도/프레임). 가상 로봇은 컴퓨터가 바빠 모터 스레드가 늦으면 몇 도씩 건너뛴다
        assert np.abs(np.diff(act[:, :5], axis=0)).max() < 12, np.abs(np.diff(act[:, :5], axis=0)).max()
        assert np.abs(act[0, :5] - state[0, :5]).max() < 3      # 첫 프레임의 목표가 지난 값이 아니다
        tasks = pd.read_parquet(next((ROOT / "meta").rglob("tasks*.parquet")))
        assert "test task" in tasks.index or "test task" in tasks.to_string(), tasks

        w = open_window()                                                  # 다시 켜면 이어서 저장
        w.world.bag = 21.0
        run_once(w)
        assert w.recorder.total == 2, w.recorder.note
        w.world.on = 0
        th.finish(w)
    finally:
        shutil.rmtree(ROOT, ignore_errors=True)


def test_nothing_saved_removes_folder():
    shutil.rmtree(ROOT, ignore_errors=True)
    w = open_window()
    assert ROOT.exists()
    w.world.on = 0
    th.finish(w)
    assert not ROOT.exists()


if __name__ == "__main__":
    tests = [v for k, v in list(globals().items()) if k.startswith("test_")]
    for t in tests:
        t()
        print(f"통과  {t.__name__}", flush=True)
    print(f"{len(tests)}/{len(tests)} 통과")
