"""
글로 적은 물체를 front 카메라 화면에서 찾아 표시한다 (Qt 창, 로봇은 움직이지 않음)

    python 01_find_object.py
    python 01_find_object.py --text "snack bag, cup"      # 쉼표로 여러 개
    python 01_find_object.py --image 사진.jpg              # 카메라 대신 사진으로 시험

  - 모델: Grounding DINO (HuggingFace). 물체마다 따로 학습하지 않아도 글로 찾는다
  - 모델은 영어만 이해한다. KOREAN에 있는 한글 단어는 영어로 바꿔 준다
  - [기준 점수]를 올리면 확실한 것만, 내리면 애매한 것도 표시한다
    화면에 없는 물체를 적으면 엉뚱한 것을 0.5 안팎으로 찾기도 해서 기본값을 0.55로 두었다
  - 표시하는 좌표는 화면 픽셀이다 (책상 위 실제 위치로 바꾸는 것은 다음 단계)
  - 녹화·정책 실행과 동시에 켤 수 없다 (같은 카메라 사용)
"""

import argparse
import os
import re
import sys
import threading
import time
from pathlib import Path

os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")
os.environ.setdefault("OPENCV_LOG_LEVEL", "OFF")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "imitation_learning"))

import numpy as np
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen, QPixmap
from PySide6.QtWidgets import (
    QApplication, QHBoxLayout, QLabel, QLineEdit, QPushButton, QSizePolicy, QSlider, QVBoxLayout, QWidget,
)

from il_common import add_common_cli, load_config
from il_hw import CAMERA_TIMEOUT, _Camera

MODEL = "IDEA-Research/grounding-dino-tiny"
KOREAN = {
    "과자 봉지": "snack bag", "과자봉지": "snack bag", "과자": "snack bag", "봉지": "snack bag",
    "컵": "cup", "상자": "box", "박스": "box", "접시": "plate", "펜": "pen", "테이프": "tape",
    "블록": "block", "큐브": "cube", "병": "bottle", "공": "ball", "가위": "scissors",
    "로봇팔": "robot arm", "로봇 팔": "robot arm", "손": "hand", "휴대폰": "cell phone",
    "빨간": "red", "파란": "blue", "노란": "yellow", "초록": "green", "검은": "black", "흰": "white",
}
COLORS = ["#ff3b30", "#34c759", "#0a84ff", "#ff9f0a", "#bf5af2", "#00c7be"]


def to_english(text: str) -> list[str]:
    """'과자 봉지, cup' → ['snack bag', 'cup']. 바꿀 수 없는 한글이 남으면 ValueError."""
    out = []
    for part in text.split(","):
        part = part.strip().lower()
        for ko in sorted(KOREAN, key=len, reverse=True):  # 긴 단어부터 ('과자 봉지'를 '과자'보다 먼저)
            part = part.replace(ko, f" {KOREAN[ko]} ")
        part = " ".join(part.replace(".", " ").split())
        if left := re.findall(r"[가-힣]+", part):
            raise ValueError(f"'{' '.join(left)}'은(는) 아는 단어가 아닙니다. 영어로 적어 주세요.")
        if part and part not in out:
            out.append(part)
    return out


class Finder:
    """글로 물체 찾기. find()는 [{label, score, box(x1,y1,x2,y2)}]를 점수 순서로 돌려준다."""

    def __init__(self, device: str | None = None):
        import torch
        from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor
        self.torch = torch
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")
        self.processor = AutoProcessor.from_pretrained(MODEL)
        self.model = AutoModelForZeroShotObjectDetection.from_pretrained(MODEL).to(self.device).eval()

    def find(self, rgb: np.ndarray, names: list[str], threshold: float) -> list[dict]:
        from PIL import Image
        text = " ".join(f"{n}." for n in names)
        inputs = self.processor(images=Image.fromarray(rgb), text=text, return_tensors="pt").to(self.device)
        with self.torch.inference_mode():
            outputs = self.model(**inputs)
        r = self.processor.post_process_grounded_object_detection(
            outputs, inputs["input_ids"], threshold=threshold, text_threshold=min(threshold, 0.25),
            target_sizes=[rgb.shape[:2]])[0]
        labels = r.get("text_labels", r.get("labels"))
        found = [{"label": str(n), "score": float(s), "box": [float(v) for v in b]}
                 for n, s, b in zip(labels, r["scores"], r["boxes"])]
        return sorted(found, key=lambda d: -d["score"])


class Worker(threading.Thread):
    """화면이 멈추지 않도록 모델은 따로 돌린다. 항상 가장 최근 화면만 처리한다."""

    def __init__(self, get_frame):
        super().__init__(daemon=True)
        self.get_frame = get_frame
        self.names: list[str] = []
        self.threshold = 0.55
        self.result: tuple[list[str], list[dict]] = ([], [])
        self.ms = 0.0
        self.ready = False
        self.error = ""
        self.stop_ev = threading.Event()

    def run(self):
        try:
            finder = Finder()
            self.ready = True
            while not self.stop_ev.is_set():
                names, frame = list(self.names), self.get_frame()
                if not names or frame is None:
                    self.result = (names, [])
                    self.stop_ev.wait(0.05)
                    continue
                t = time.perf_counter()
                found = finder.find(frame, names, self.threshold)
                self.ms = (time.perf_counter() - t) * 1000
                self.result = (names, found)
                self.stop_ev.wait(0.02)
        except Exception as e:  # 창에 원인을 보여준다
            self.error = f"{type(e).__name__}: {e}"


class Window(QWidget):
    def __init__(self, conf: dict | None, image: np.ndarray | None, text: str):
        super().__init__()
        self.setWindowTitle("SO-101 글로 물체 찾기")
        self.image = image
        self.cam = None
        if image is None:
            self.cam = _Camera(conf, sim=False)
            self.cam.start()
        self.input = QLineEdit(text, placeholderText="예: 과자 봉지, cup")
        self.input.returnPressed.connect(self.apply)
        go = QPushButton("찾기", clicked=self.apply)
        self.slider = QSlider(Qt.Horizontal, minimum=10, maximum=90, value=55)
        self.slider.setFixedWidth(160)
        self.slider.valueChanged.connect(self.change_threshold)
        self.th_label = QLabel()
        top = QHBoxLayout()
        top.addWidget(QLabel("찾을 물체"))
        top.addWidget(self.input, 1)
        top.addWidget(go)
        top.addWidget(self.th_label)
        top.addWidget(self.slider)
        self.view = QLabel(alignment=Qt.AlignCenter)
        self.view.setMinimumSize(640, 480)
        self.view.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.view.setStyleSheet("background: black; color: white; font-size: 16px;")
        self.status = QLabel("모델을 불러오는 중... (처음에는 내려받느라 오래 걸릴 수 있음)")
        self.status.setWordWrap(True)
        lay = QVBoxLayout(self)
        lay.addLayout(top)
        lay.addWidget(self.view, 1)
        lay.addWidget(self.status)
        self.worker = Worker(self.frame)
        self.notice = ""
        self.change_threshold()
        self.apply()
        self.worker.start()
        self.timer = QTimer(self, interval=33, timeout=self.tick)
        self.timer.start()
        self.resize(1000, 860)

    def frame(self):
        """가장 최근 화면 (RGB). 카메라가 끊겼으면 None."""
        if self.image is not None:
            return self.image
        if self.cam is None or self.cam.age() > CAMERA_TIMEOUT:
            return None
        return self.cam.latest()[0]

    def apply(self):
        try:
            self.worker.names = to_english(self.input.text())
            self.notice = "" if self.worker.names else "찾을 물체를 적어 주세요."
        except ValueError as e:
            self.worker.names = []
            self.notice = str(e)

    def change_threshold(self, *_):
        self.worker.threshold = self.slider.value() / 100
        self.th_label.setText(f"기준 점수 {self.worker.threshold:.2f}")

    def tick(self):
        frame = self.frame()
        if frame is None:
            self.view.clear()
            self.view.setText("카메라 화면이 없습니다")
            self.status.setText("front 카메라 연결과, 다른 프로그램이 쓰고 있는지 확인하세요.")
            return
        names, found = self.worker.result
        h, w = frame.shape[:2]
        pix = QPixmap.fromImage(QImage(frame.tobytes(), w, h, 3 * w, QImage.Format_RGB888)).scaled(
            self.view.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        k = pix.width() / w
        p = QPainter(pix)
        p.setRenderHint(QPainter.Antialiasing)
        p.setFont(QFont("Malgun Gothic", 12, QFont.Bold))
        for d in found:
            color = QColor(COLORS[names.index(d["label"]) % len(COLORS)] if d["label"] in names else "#ffffff")
            x1, y1, x2, y2 = (v * k for v in d["box"])
            p.setPen(QPen(color, 3))
            p.drawRect(int(x1), int(y1), int(x2 - x1), int(y2 - y1))
            cx, cy = int((x1 + x2) / 2), int((y1 + y2) / 2)
            p.drawLine(cx - 12, cy, cx + 12, cy)
            p.drawLine(cx, cy - 12, cx, cy + 12)
            text = f"{d['label']} {d['score']:.2f}"
            r = p.fontMetrics().boundingRect(text).adjusted(-6, -3, 6, 3)
            r.moveTopLeft(pix.rect().topLeft())
            r.moveTo(int(x1), max(0, int(y1) - r.height()))
            p.fillRect(r, color)
            p.setPen(Qt.black)
            p.drawText(r, Qt.AlignCenter, text)
        p.end()
        self.view.setPixmap(pix)
        if self.worker.error:
            self.status.setText(f"모델 오류: {self.worker.error}")
        elif not self.worker.ready:
            return
        elif self.notice:
            self.status.setText(self.notice)
        elif not found:
            self.status.setText(f"못 찾음: {', '.join(names)}  (기준 점수를 낮추거나 다른 말로 적어 보세요)")
        else:
            where = "   ".join(f"{d['label']}: 화면 ({(d['box'][0] + d['box'][2]) / 2:.0f}, "
                               f"{(d['box'][1] + d['box'][3]) / 2:.0f})" for d in found)
            self.status.setText(f"{where}     [{self.worker.ms:.0f}ms]")

    def closeEvent(self, e):
        self.timer.stop()
        self.worker.stop_ev.set()
        self.worker.join(timeout=3)
        if self.cam is not None:
            self.cam.close()
            self.cam = None
        super().closeEvent(e)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--text", default="과자 봉지", help="처음에 찾을 물체 (쉼표로 여러 개)")
    ap.add_argument("--image", help="카메라 대신 쓸 사진 파일")
    args = ap.parse_args()
    cfg = load_config(args.config)
    image, conf = None, None
    if args.image:
        from PIL import Image
        image = np.array(Image.open(args.image).convert("RGB"))
    else:
        conf = next((c for c in cfg.cameras if c["name"] == "front"), None)
        if conf is None:
            raise SystemExit("config.toml에 front 카메라가 없습니다.")
    app = QApplication(sys.argv)
    w = Window(conf, image, args.text)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
