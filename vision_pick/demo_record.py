"""
05번이 물체를 잡아 옮기는 동작을 모방학습 시연으로 녹화한다 (`05_pick_place.py --record`).

  - imitation_learning/03_record_one_board.py와 같은 형식(observation.state / action / observation.images.<카메라>)
    이라 04_train.py로 바로 학습한다. 데이터셋 이름과 작업 문장은 config.toml의 [demo].
  - 관측(state) = 팔로워의 실제 자세, 행동(action) = 그 순간 팔로워에 보낸 목표. 단위는 03번과 같다.
  - [② 잡아서 옮기기]를 누른 순간부터 처음 자세로 돌아올 때까지 녹화한다. "완료"로 끝난 것만 저장하고,
    멈추거나 놓치거나 정지한 것은 버린다.
  - 팔이 멈춰서 높이를 재는 동안의 프레임은 IDLE_KEEP개만 남긴다 (멈춘 시간이 길면 모델이 머뭇거림까지 배운다).
"""

from __future__ import annotations

import importlib.util
import shutil
import threading
import time

import numpy as np

from il_common import DATA, HERE as IL_DIR, clean_empty_dataset, dataset_episodes
from il_hw import CAMERA_TIMEOUT, JOINT_NAMES, NORM, _Camera
from so101_common import norm_mode_for, normalize

_spec = importlib.util.spec_from_file_location("record_one_board", IL_DIR / "03_record_one_board.py")
_rec = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_rec)

IDLE_KEEP = 3         # 팔이 멈춰 있는 프레임은 연달아 이만큼만 남긴다
IDLE_RAW = 2.0        # 목표와 실제가 한 프레임에 이보다 적게 바뀌면 멈춘 것 (raw)
MIN_SEC = 3.0         # 이보다 짧은 시연은 저장하지 않는다


class Recorder:
    """front 화면은 창이 이미 연 카메라에서 받고(front()), 나머지 카메라는 여기서 연다."""

    def __init__(self, cfg, cal: dict, front, sim: bool = False):
        demo = cfg.get("demo") or {}
        self.name = demo.get("name") or "so101_auto_pick"
        self.task = demo.get("task") or cfg.task
        self.fps = int(cfg.dataset["fps"])
        self.root = DATA / self.name
        self.cal, self.front = cal, front
        self.modes = {n: norm_mode_for(n, NORM) for n in JOINT_NAMES}
        self.cams: dict[str, _Camera] = {}
        self.dataset = None
        self.new = False
        self.lock = threading.Lock()
        self.rec_ev = threading.Event()
        self.thread = None
        self.saving = None              # 저장 중인 스레드
        self.active = False             # 녹화를 시작해 저장(또는 버리기)이 끝나기 전
        self.frames = 0
        self.lost = ""                  # 녹화 중 끊긴 카메라
        self.note = ""                  # 창에 보여 줄 한 줄
        self.saved = 0                  # 이번 실행에서 저장한 개수
        try:
            for c in cfg.cameras:
                if c["name"] != "front":
                    cam = _Camera(c, sim)
                    cam.start()
                    self.cams[c["name"]] = cam
            t0 = time.monotonic()
            while any(cam.latest()[0] is None for cam in self.cams.values()):
                if time.monotonic() - t0 > 5:
                    bad = [n for n, cam in self.cams.items() if cam.latest()[0] is None]
                    raise SystemExit(f"카메라 {bad}에서 5초 동안 화면이 오지 않습니다. 녹화하려면 이 카메라가 필요합니다.")
                time.sleep(0.05)
            self._open_dataset(cfg)
        except BaseException:
            self._close_cams()
            raise

    def _open_dataset(self, cfg):
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        features = _rec.make_features(cfg)
        repo_id, n_cam = f"local/{self.name}", len(cfg.cameras)
        clean_empty_dataset(self.root)
        if dataset_episodes(self.root) is not None:
            self.dataset = LeRobotDataset.resume(repo_id, root=self.root, image_writer_threads=4 * n_cam)
            if not _rec.same_features(self.dataset.meta.features, features):
                raise SystemExit(f"데이터셋 {self.root}과 지금 config(카메라 이름·해상도)가 다릅니다. "
                                 "config.toml [demo] name을 바꿔 새로 녹화하세요.")
            if self.dataset.meta.fps != self.fps:
                raise SystemExit(f"데이터셋 fps {self.dataset.meta.fps}와 config fps {self.fps}가 다릅니다.")
        elif self.root.exists() and any(self.root.iterdir()):
            raise SystemExit(f"{self.root}에 데이터셋이 아닌 파일이 있습니다. 폴더를 확인하세요.")
        else:
            self.dataset = LeRobotDataset.create(repo_id, self.fps, features, root=self.root, robot_type=_rec.ROBOT_TYPE,
                                                 use_videos=True, image_writer_threads=4 * n_cam)
            self.new = True

    # --- 상태 ----------------------------------------------------------------
    @property
    def total(self) -> int:
        return int(self.dataset.meta.total_episodes) if self.dataset is not None else 0

    @property
    def busy(self) -> bool:
        return self.active

    def status(self) -> str:
        if self.active and not self.rec_ev.is_set():
            return f"녹화: 시연 저장 중... ({self.name})"
        if self.active:
            return f"녹화 중: {self.frames}프레임"
        return f"녹화 켜짐: {self.name}에 {self.total}개 (이번 실행 {self.saved}개)"

    # --- 녹화 ----------------------------------------------------------------
    def start(self, mover):
        """[② 잡아서 옮기기]를 누를 때. 동작이 끝나면 finish()."""
        if self.busy:
            raise RuntimeError("이전 시연을 아직 저장하고 있습니다.")
        self.dataset.clear_episode_buffer()
        self.frames, self.lost = 0, ""
        self.active = True
        self.rec_ev.set()
        self.thread = threading.Thread(target=self._run, args=(mover,), daemon=True)
        self.thread.start()

    def _images(self) -> dict | None:
        front = self.front()
        if front is None:
            self.lost = "front"
            return None
        out = {"front": front}
        for n, cam in self.cams.items():
            if cam.age() > CAMERA_TIMEOUT:
                self.lost = n
                return None
            out[n] = cam.latest()[0]
        return out

    def _norm(self, raw) -> np.ndarray:
        return np.array([normalize(int(round(v)), self.cal[n], self.modes[n]) for n, v in zip(JOINT_NAMES, raw)],
                        dtype=np.float32)

    def _run(self, mv):
        period, idle = 1.0 / self.fps, 0
        prev = None
        t_next = time.monotonic()
        while self.rec_ev.is_set():
            if mv.state != "move":          # 힘을 주기 전의 목표는 지난 값이라 쓰지 않는다
                time.sleep(0.005)
                t_next = time.monotonic()
                continue
            present, goal = np.array(mv.present, float), np.array(mv.goal, float)
            if prev is not None and max(np.abs(present - prev[0]).max(), np.abs(goal - prev[1]).max()) < IDLE_RAW:
                idle += 1
            else:
                idle = 0
            prev = (present, goal)
            if idle <= IDLE_KEEP:
                imgs = self._images()
                if imgs is None:
                    self.rec_ev.clear()
                    break
                frame = {"observation.state": self._norm(present), "action": self._norm(goal), "task": self.task}
                for n, img in imgs.items():
                    frame[f"observation.images.{n}"] = img
                self.dataset.add_frame(frame)
                self.frames += 1
            t_next += period
            time.sleep(max(0.0, t_next - time.monotonic()))
            if time.monotonic() - t_next > 0.5:    # 많이 밀렸으면 따라잡지 않는다
                t_next = time.monotonic()

    def finish(self, message: str):
        """동작이 끝나거나 멈췄을 때 (모터 스레드에서 불린다). 완료한 시연만 저장한다."""
        self.rec_ev.clear()
        if self.thread is not None:
            self.thread.join(timeout=2)
        done = message.startswith("완료")
        if self.lost:
            self.note = f"카메라 {self.lost} 화면이 끊겨 이번 시연은 저장하지 않았습니다."
        elif not done:
            self.note = "완료하지 못해 이번 시연은 저장하지 않았습니다."
        elif self.frames < MIN_SEC * self.fps:
            self.note = f"시연이 너무 짧아({self.frames}프레임) 저장하지 않았습니다."
        else:
            self.saving = threading.Thread(target=self._save, daemon=True)
            self.saving.start()
            return
        self.dataset.clear_episode_buffer()
        self.active = False

    def _save(self):
        try:
            self.dataset.save_episode()
            self.saved += 1
            self.note = f"시연을 저장했습니다 ({self.name} 전체 {self.total}개). 물체를 옮겨 놓고 다시 하세요."
        except Exception as e:
            self.note = f"시연을 저장하지 못했습니다: {type(e).__name__}: {e}"
            try:
                self.dataset.clear_episode_buffer()
            except Exception:
                pass
        finally:
            self.active = False

    # --- 끝 ------------------------------------------------------------------
    def _close_cams(self):
        for cam in self.cams.values():
            cam.close()
        self.cams = {}

    def close(self):
        self.rec_ev.clear()
        if self.thread is not None:
            self.thread.join(timeout=2)
        if self.saving is not None:
            self.saving.join()              # 저장 중이면 끝날 때까지 기다린다
        self._close_cams()
        if self.dataset is not None:
            self.dataset.clear_episode_buffer()
            self.dataset.finalize()
            if self.new and self.saved == 0:
                shutil.rmtree(self.root, ignore_errors=True)
            self.dataset = None
