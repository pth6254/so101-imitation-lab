"""
PC에 연결된 카메라를 모두 나란히 실시간으로 보여준다 (연결 확인, 위치·각도 맞추기용, Qt 창)

    python camera_preview.py
    python camera_preview.py --ref-episode 7     # 녹화한 에피소드 7의 첫 화면을 기준으로 저장하고 시작

  - 카메라마다 번호(index), 장치 이름, config.toml에서 맡은 역할(front/wrist), 실제 fps를 표시
  - 1초 넘게 새 화면이 없으면 빨간색으로 [끊김] 표시 (녹화 때와 같은 기준)
  - front 화면에 3x3 격자와 가운데 십자선 → 작업 영역이 화면 가운데에 오도록 맞춘다
  - [겹쳐 보기] 또는 O: 저장해 둔 기준 화면을 front에 반투명으로 겹친다 (막대로 진하기 조절)
    받침대·봉지가 두 겹으로 보이면 어긋난 것 → 한 겹으로 겹칠 때까지 맞춘다
  - [기준으로 저장] 또는 B: 지금 front 화면을 기준으로 저장 (이전 기준은 시각을 붙여 남겨 둔다)
  - [다시 찾기] 또는 R: 카메라를 꽂거나 뺀 뒤 목록 새로고침
  - [저장] 또는 S: 지금 화면을 results\\camera_check\\preview_<시각>.jpg로 저장
  - 창을 닫거나 Q/Esc: 종료 (녹화·정책 실행 전에는 꼭 닫을 것. 카메라를 함께 쓸 수 없다)
"""

import argparse
import os
import re
import shutil
import subprocess
import sys
import time
from datetime import datetime

os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")  # LeRobot과 같은 설정
os.environ.setdefault("OPENCV_LOG_LEVEL", "OFF")

import cv2
import numpy as np
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QKeySequence, QPixmap, QShortcut
from PySide6.QtWidgets import (
    QApplication, QGridLayout, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QSlider, QVBoxLayout, QWidget,
)

from il_common import RESULTS, add_common_cli, load_config
from il_hw import CAMERA_TIMEOUT, _Camera

MAX_INDEX = 8
COLUMNS = 3
GREEN, RED, GRAY = "#2e9d4f", "#d03535", "#777777"
REFERENCE = RESULTS / "camera_check" / "reference_front.png"


def load_reference():
    """기준 화면 (RGB). 없으면 None."""
    img = cv2.imread(str(REFERENCE)) if REFERENCE.exists() else None
    return None if img is None else cv2.cvtColor(img, cv2.COLOR_BGR2RGB)


def save_reference(rgb):
    REFERENCE.parent.mkdir(parents=True, exist_ok=True)
    if REFERENCE.exists():
        REFERENCE.rename(REFERENCE.with_name(f"reference_front_{datetime.now():%Y%m%d_%H%M%S_%f}.png"))
    if not cv2.imwrite(str(REFERENCE), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
        raise SystemExit(f"기준 화면을 저장하지 못했습니다: {REFERENCE}")


def episode_start_frame(root, episode: int):
    """데이터셋에서 에피소드의 첫 front 화면 (RGB)."""
    import av
    import pyarrow.parquet as pq
    files = sorted((root / "data").rglob("*.parquet"))
    if not files:
        raise SystemExit(f"녹화 데이터가 없습니다: {root}")
    eps = [e for f in files for e in pq.read_table(f, columns=["episode_index"])["episode_index"].to_pylist()]
    if episode not in eps:
        raise SystemExit(f"에피소드 {episode}이(가) 없습니다 (있는 범위: {min(eps)}~{max(eps)})")
    want, i = eps.index(episode), 0
    for f in sorted((root / "videos" / "observation.images.front").rglob("*.mp4")):
        with av.open(str(f)) as v:
            for frame in v.decode(video=0):
                if i == want:
                    return frame.to_ndarray(format="rgb24")
                i += 1
    raise SystemExit(f"에피소드 {episode}의 영상을 찾지 못했습니다.")


def device_names() -> list[str]:
    """DirectShow 카메라 이름 목록. 순서가 OpenCV index와 같다. ffmpeg가 없으면 빈 목록."""
    exe = shutil.which("ffmpeg")
    if not exe:
        return []
    try:
        r = subprocess.run([exe, "-hide_banner", "-list_devices", "true", "-f", "dshow", "-i", "dummy"],
                           capture_output=True, timeout=10, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    except (OSError, subprocess.TimeoutExpired):
        return []
    return re.findall(r'"([^"]+)" \(video\)', r.stderr.decode("utf-8", errors="replace"))


def draw_guides(img):
    h, w = img.shape[:2]
    for k in (1, 2):
        cv2.line(img, (w * k // 3, 0), (w * k // 3, h), (90, 90, 90), 1)
        cv2.line(img, (0, h * k // 3), (w, h * k // 3), (90, 90, 90), 1)
    cv2.drawMarker(img, (w // 2, h // 2), (255, 200, 0), cv2.MARKER_CROSS, 30, 2)


class Tile(QWidget):
    """카메라 한 대."""

    def __init__(self, conf: dict, role: str | None, device: str):
        super().__init__()
        self.index, self.role = conf["index"], role
        self.cam = None
        self.last_count, self.t_fps, self.n_fps = 0, time.monotonic(), 0
        self.overlay, self.alpha = None, 0.5  # 겹쳐 볼 기준 화면 (RGB)
        self.title = QLabel(f"{self.index}번  {device}" + (f"  →  {role}" if role else "  (사용 안 함)"))
        self.title.setStyleSheet("font-weight: bold; font-size: 14px;" + ("" if role else f"color: {GRAY};"))
        self.state = QLabel("여는 중...")
        self.view = QLabel(alignment=Qt.AlignCenter)
        self.view.setMinimumSize(320, 240)
        self.view.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.view.setStyleSheet("background: black; color: white; font-size: 16px;")
        lay = QVBoxLayout(self)
        lay.addWidget(self.title)
        lay.addWidget(self.view, 1)
        lay.addWidget(self.state)
        try:
            self.cam = _Camera(conf, sim=False)
            self.cam.start()
        except SystemExit:
            self.view.setText("열 수 없음")
            self.set_state("열 수 없음: 연결과 다른 프로그램의 사용 여부를 확인하세요", RED)

    def set_state(self, text, color):
        self.state.setText(text)
        self.state.setStyleSheet(f"color: {color}; font-weight: bold;")

    @property
    def lost(self) -> bool:
        return self.cam is None or self.cam.age() > CAMERA_TIMEOUT

    def refresh(self):
        if self.cam is None:
            return
        frame, count = self.cam.latest()
        now = time.monotonic()
        if self.lost:
            # 켤 때는 첫 화면까지 시간이 걸릴 수 있어 끊김과 구분한다
            if frame is None and self.cam.age() < 5:
                return
            self.set_state(f"[끊김] {self.cam.age():.0f}초 동안 새 화면 없음 → 케이블 확인 후 [다시 찾기]", RED)
            self.view.clear()
            self.view.setText("화면 없음")
            self.t_fps, self.n_fps = now, count
            return
        if now - self.t_fps >= 1.0:
            fps = (count - self.n_fps) / (now - self.t_fps)
            self.set_state(f"정상  {fps:.0f}fps  {self.cam.w}x{self.cam.h}", GREEN)
            self.t_fps, self.n_fps = now, count
        if frame is None or count == self.last_count:
            return
        self.last_count = count
        rgb = frame.copy()
        if self.overlay is not None:
            ref = self.overlay
            if ref.shape != rgb.shape:
                ref = cv2.resize(ref, (rgb.shape[1], rgb.shape[0]))
            rgb = cv2.addWeighted(ref, self.alpha, rgb, 1 - self.alpha, 0)
        if self.role == "front":
            draw_guides(rgb)
        h, w = rgb.shape[:2]
        img = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888)
        self.view.setPixmap(QPixmap.fromImage(img).scaled(
            self.view.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def close_camera(self):
        if self.cam is not None:
            self.cam.close()
            self.cam = None


class Preview(QWidget):
    def __init__(self, cameras: list[dict]):
        super().__init__()
        self.setWindowTitle("SO-101 카메라 확인")
        self.conf = {c["index"]: c for c in cameras}
        self.tiles: list[Tile] = []
        self.todo: list[int] = []
        self.names: list[str] = []
        self.hold_status = 0.0  # 이 시각까지는 저장 안내를 남겨 둔다
        self.grid = QGridLayout()
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.b_scan = QPushButton("다시 찾기 (R)", clicked=self.scan)
        self.b_save = QPushButton("저장 (S)", clicked=self.save)
        self.reference = load_reference()
        self.b_over = QPushButton("겹쳐 보기 (O)", checkable=True)
        self.b_over.toggled.connect(self.apply_overlay)
        self.slider = QSlider(Qt.Horizontal, minimum=10, maximum=90, value=50)
        self.slider.setFixedWidth(130)
        self.slider.setToolTip("왼쪽: 지금 화면이 진하게 / 오른쪽: 기준 화면이 진하게")
        self.slider.valueChanged.connect(self.apply_overlay)
        self.b_ref = QPushButton("기준으로 저장 (B)", clicked=self.set_reference)
        bottom = QHBoxLayout()
        bottom.addWidget(self.status, 1)
        bottom.addWidget(self.b_over)
        bottom.addWidget(self.slider)
        bottom.addWidget(self.b_ref)
        bottom.addWidget(self.b_scan)
        bottom.addWidget(self.b_save)
        lay = QVBoxLayout(self)
        lay.addLayout(self.grid, 1)
        lay.addLayout(bottom)
        for key, fn in (("R", self.scan), ("S", self.save), ("O", self.b_over.click), ("B", self.set_reference),
                        ("Q", self.close), (Qt.Key_Escape, self.close)):
            QShortcut(QKeySequence(key), self, fn)
        self.timer = QTimer(self, interval=33, timeout=self.tick)
        self.resize(1400, 560)
        QTimer.singleShot(50, self.scan)

    def scan(self):
        if self.todo:
            return
        self.timer.stop()
        self.close_cameras()
        self.b_scan.setEnabled(False)
        self.status.setStyleSheet("")
        self.status.setText("카메라를 찾는 중...")
        self.status.repaint()
        self.names = device_names()
        count = len(self.names) or MAX_INDEX
        # 설정에 있는 번호는 장치가 없어도 칸을 만들어 빠진 것을 보여준다
        self.todo = sorted(set(range(count)) | set(self.conf))
        self.timer.start()
        QTimer.singleShot(0, self.open_next)

    def open_next(self):
        """한 대씩 열어 창이 오래 멈추지 않게 한다."""
        if not self.todo:
            return
        i = self.todo[0]
        conf = self.conf.get(i)
        role = conf["name"] if conf else None
        # 설정에 없는 카메라는 USB 대역폭을 아끼려고 압축 전송으로 연다 (지원하지 않으면 무시됨)
        conf = conf or {"name": f"index{i}", "index": i, "width": 640, "height": 480, "fps": 30, "fourcc": "MJPG"}
        device = self.names[i] if i < len(self.names) else ("장치 없음" if self.names else "이름 모름")
        tile = Tile(conf, role, device)
        if tile.cam is None and role is None and not self.names:
            tile.deleteLater()  # 이름 목록 없이 번호만 훑을 때의 빈 번호
        else:
            n = len(self.tiles)
            self.grid.addWidget(tile, n // COLUMNS, n % COLUMNS)
            self.tiles.append(tile)
            self.apply_overlay()
        self.todo.pop(0)
        if self.todo:
            QTimer.singleShot(0, self.open_next)
        else:
            self.b_scan.setEnabled(True)

    def notify(self, text):
        self.status.setStyleSheet("")
        self.status.setText(text)
        self.hold_status = time.monotonic() + 5

    def apply_overlay(self, *_):
        on = self.b_over.isChecked()
        if on and self.reference is None:
            self.b_over.setChecked(False)  # toggled가 다시 불려 겹치기를 끈다
            self.notify("기준 화면이 없습니다. 카메라·받침대·봉지를 맞춘 뒤 [기준으로 저장]을 누르세요.")
            return
        for t in self.tiles:
            t.overlay = self.reference if on and t.role == "front" else None
            t.alpha = self.slider.value() / 100

    def set_reference(self):
        front = next((t for t in self.tiles if t.role == "front" and not t.lost), None)
        frame = front.cam.latest()[0] if front else None
        if frame is None:
            self.notify("front 화면이 없어 기준을 저장하지 못했습니다.")
            return
        save_reference(frame)
        self.reference = frame.copy()
        self.apply_overlay()
        self.notify(f"기준 화면 저장: {REFERENCE}")

    def tick(self):
        for t in self.tiles:
            t.refresh()
        if self.todo:
            return
        missing = [f"{c['name']}({i}번)" for i, c in self.conf.items()
                   if not any(t.index == i and not t.lost for t in self.tiles)]
        if missing:
            self.status.setText(f"녹화에 쓰는 카메라 화면이 없습니다: {', '.join(missing)}")
            self.status.setStyleSheet(f"color: {RED}; font-weight: bold;")
        elif time.monotonic() > self.hold_status:
            self.status.setText("화면과 역할(front/wrist)이 맞는지 보세요. 다르면 config.toml의 index를 고칩니다. "
                                "녹화 전에는 이 창을 닫으세요.")
            self.status.setStyleSheet("")

    def save(self):
        tiles = []
        for t in self.tiles:
            frame = t.cam.latest()[0] if t.cam is not None and not t.lost else None
            if frame is None:
                continue
            im = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR), (640, 480))
            cv2.putText(im, f"{t.index} {t.role or ''}", (10, 32), cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
            tiles.append(im)
        if not tiles:
            return
        out = RESULTS / "camera_check"
        out.mkdir(parents=True, exist_ok=True)
        p = out / f"preview_{datetime.now():%Y%m%d_%H%M%S}.jpg"
        cv2.imwrite(str(p), np.hstack(tiles))
        self.notify(f"저장: {p}")
        print(f"저장: {p}")

    def close_cameras(self):
        for t in self.tiles:
            t.close_camera()
            self.grid.removeWidget(t)
            t.deleteLater()
        self.tiles = []

    def closeEvent(self, e):
        self.todo = []
        self.timer.stop()
        self.close_cameras()
        super().closeEvent(e)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--ref-episode", type=int, help="이 에피소드의 첫 front 화면을 기준으로 저장하고 겹쳐 보기를 켠다")
    args = ap.parse_args()
    cfg = load_config(args.config)
    if args.ref_episode is not None:
        save_reference(episode_start_frame(cfg.dataset_root, args.ref_episode))
    app = QApplication(sys.argv)
    w = Preview(cfg.cameras)
    if args.ref_episode is not None:
        w.b_over.setChecked(True)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
