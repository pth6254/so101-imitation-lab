"""
글로 적은 물체를 front 카메라 화면에서 찾아 표시한다 (Qt 창, 로봇은 움직이지 않음)

    python 01_find_object.py
    python 01_find_object.py --text "snack bag, cup"      # 쉼표로 여러 개
    python 01_find_object.py --image 사진.jpg              # 카메라 대신 사진으로 시험

  - 모델: Grounding DINO (HuggingFace). 물체마다 따로 학습하지 않아도 글로 찾는다
  - 모델은 영어만 이해한다. words.py에 있는 한글 단어는 영어로 바꿔 준다
  - [기준 점수]를 올리면 확실한 것만, 내리면 애매한 것도 표시한다
    화면에 없는 물체를 적으면 엉뚱한 것을 0.5 안팎으로 찾기도 해서 기본값을 0.55로 두었다
  - 표시하는 좌표는 화면 픽셀이다 (책상 위 실제 위치로 바꾸는 것은 다음 단계)
  - 녹화·정책 실행과 동시에 켤 수 없다 (같은 카메라 사용)
"""

import argparse
import os
import sys
import threading
import time
from pathlib import Path

os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")
os.environ.setdefault("OPENCV_LOG_LEVEL", "OFF")
for _d in ("imitation_learning", "qt_common"):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent / _d))

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QImage, QPen
from PySide6.QtWidgets import QLineEdit

import fluent
from il_common import add_common_cli, load_config
from il_hw import CAMERA_TIMEOUT, _Camera
from words import KINDS, to_english

MODEL = "IDEA-Research/grounding-dino-tiny"
COLORS = ["#ff3b30", "#34c759", "#0a84ff", "#ff9f0a", "#bf5af2", "#00c7be"]


class Finder:
    """글로 물체 찾기. find()는 [{label, score, box(x1,y1,x2,y2)}]를 점수 순서로 돌려준다."""

    def __init__(self, device: str | None = None):
        import torch
        from transformers import AutoModelForZeroShotObjectDetection, AutoProcessor
        self.torch = torch
        self.device = device or ("cuda" if torch.cuda.is_available() else "cpu")

        def load(**kw):
            return (AutoProcessor.from_pretrained(MODEL, **kw),
                    AutoModelForZeroShotObjectDetection.from_pretrained(MODEL, **kw))
        try:
            self.processor, model = load(local_files_only=True)  # 받아 둔 것이 있으면 인터넷을 확인하지 않는다 (1~2초 절약)
        except OSError:
            self.processor, model = load()
        self.model = model.to(self.device).eval()

    def find(self, rgb: np.ndarray, names: list[str], threshold: float) -> list[dict]:
        from PIL import Image
        # 캔·컵은 아는 물체를 모두 함께 물어본다. 하나만 물으면 캔을 컵이라고 하는 식으로 비슷한 것을 고른다
        # (봉지는 함께 물으면 오히려 덜 찾는다: 시연 화면 61장 중 34장 → 26장)
        ask = [*names, *(k for k in KINDS if k not in names)] if set(names) & set(KINDS[1:]) else names
        text = " ".join(f"{n}." for n in ask)
        inputs = self.processor(images=Image.fromarray(rgb), text=text, return_tensors="pt").to(self.device)
        with self.torch.inference_mode():
            outputs = self.model(**inputs)
        r = self.processor.post_process_grounded_object_detection(
            outputs, inputs["input_ids"], threshold=threshold, text_threshold=min(threshold, 0.25),
            target_sizes=[rgb.shape[:2]])[0]
        labels = r.get("text_labels", r.get("labels"))
        if ask is not names:  # 모델은 이름의 일부만("beverage") 돌려주기도 한다
            labels = [max(ask, key=lambda k: len(set(k.split()) & set(str(n).split()))) for n in labels]
        found = [{"label": str(n), "score": float(s), "box": [float(v) for v in b]}
                 for n, s, b in zip(labels, r["scores"], r["boxes"])
                 if ask is names or n in names]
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


class View(fluent.ImageView):
    """찾은 물체마다 네모, 가운데 십자, 이름표를 그린다."""
    names, found = [], []

    def overlay(self, p, at, k):
        for d in self.found:
            c = QColor(COLORS[self.names.index(d["label"]) % len(COLORS)] if d["label"] in self.names else "#ffffff")
            box = QRectF(at(d["box"][:2]), at(d["box"][2:]))
            p.setPen(QPen(c, 3))
            p.drawRect(box)
            m = box.center()
            p.drawLine(m - QPointF(12, 0), m + QPointF(12, 0))
            p.drawLine(m - QPointF(0, 12), m + QPointF(0, 12))
            text = f"{d['label']} {d['score']:.2f}"
            r = QRectF(p.fontMetrics().boundingRect(text)).adjusted(-6, -3, 6, 3)
            r.moveTo(box.x(), max(at((0, 0)).y(), box.y() - r.height()))
            p.fillRect(r, c)
            p.setPen(Qt.black)
            p.drawText(r, Qt.AlignCenter, text)


class Window(fluent.Window):
    def __init__(self, conf: dict | None, image: np.ndarray | None, text: str):
        super().__init__("SO-101 글로 물체 찾기", size=(1000, 860), minimum=(420, 360))
        self.image = image
        self.cam = None
        if image is None:
            self.cam = _Camera(conf, sim=False)
            self.cam.start()
        self.input = QLineEdit(text, placeholderText="예: 과자 봉지, cup")
        self.input.returnPressed.connect(self.apply)
        self.input.setMinimumWidth(180)
        self.slider = fluent.Slider(10, 90, 55, changed=self.change_threshold)
        self.slider.setMinimumWidth(160)
        self.th_label = fluent.label()
        self.th_label.setMinimumHeight(32)
        bar = fluent.Card()
        top = fluent.FlowLayout()
        for w in (self.input, fluent.Button("찾기", "search", kind="accent", clicked=self.apply), self.th_label, self.slider):
            top.addWidget(w)
        bar.body.addLayout(top)
        self.view = View()
        self.status = fluent.InfoBar("모델을 불러오는 중... (처음에는 내려받느라 오래 걸릴 수 있음)")
        self.page.addWidget(bar)
        self.page.addWidget(self.view, 1)
        self.page.addWidget(self.status)
        self.worker = Worker(self.frame)
        self.notice = ""
        self.change_threshold()
        self.apply()
        self.worker.start()
        self.timer = QTimer(self, interval=33, timeout=self.tick)
        self.timer.start()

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
            self.view.set_image(None)
            self.status.show_text("front 카메라 연결과, 다른 프로그램이 쓰고 있는지 확인하세요.", "critical")
            return
        names, found = self.worker.result
        h, w = frame.shape[:2]
        self.view.names, self.view.found = names, found
        self.view.set_image(QImage(frame.tobytes(), w, h, 3 * w, QImage.Format_RGB888).copy())
        if self.worker.error:
            self.status.show_text(f"모델 오류: {self.worker.error}", "critical")
        elif not self.worker.ready:
            self.status.show_text("모델을 불러오는 중... (처음에는 내려받느라 오래 걸릴 수 있음)")
        elif self.notice:
            self.status.show_text(self.notice, "caution")
        elif not found:
            self.status.show_text(f"못 찾음: {', '.join(names)}  (기준 점수를 낮추거나 다른 말로 적어 보세요)", "caution")
        else:
            where = "   ".join(f"{d['label']}: 화면 ({(d['box'][0] + d['box'][2]) / 2:.0f}, "
                               f"{(d['box'][1] + d['box'][3]) / 2:.0f})" for d in found)
            self.status.show_text(f"{where}     [{self.worker.ms:.0f}ms]", "success")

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
    app = fluent.create_app()
    w = Window(conf, image, args.text)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
