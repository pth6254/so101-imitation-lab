"""
config.toml의 카메라들을 나란히 실시간으로 보여준다 (카메라 위치·각도 맞추기용, Qt 창)

    python camera_preview.py

  - front 화면에 3x3 격자와 가운데 십자선 → 작업 영역이 화면 가운데에 오도록 맞춘다
  - [저장] 버튼 또는 S: 지금 화면을 results\\camera_check\\preview_<시각>.jpg로 저장
    (녹화·평가 때 카메라가 같은 자리인지 비교용)
  - 창을 닫거나 Q/Esc: 종료
"""

import argparse
import os
import sys
from datetime import datetime

os.environ.setdefault("OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS", "0")  # LeRobot과 같은 설정
os.environ.setdefault("OPENCV_LOG_LEVEL", "OFF")

import cv2
import numpy as np
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QKeySequence, QPixmap, QShortcut
from PySide6.QtWidgets import (
    QApplication, QHBoxLayout, QLabel, QPushButton, QSizePolicy, QVBoxLayout, QWidget,
)

from il_common import RESULTS, add_common_cli, load_config


def draw_guides(img):
    h, w = img.shape[:2]
    for k in (1, 2):
        cv2.line(img, (w * k // 3, 0), (w * k // 3, h), (90, 90, 90), 1)
        cv2.line(img, (0, h * k // 3), (w, h * k // 3), (90, 90, 90), 1)
    cv2.drawMarker(img, (w // 2, h // 2), (0, 200, 255), cv2.MARKER_CROSS, 30, 2)


class Preview(QWidget):
    def __init__(self, cameras):
        super().__init__()
        self.setWindowTitle("SO-101 카메라 미리보기")
        self.caps, self.views, self.frames = [], [], {}
        row = QHBoxLayout()
        for c in cameras:
            cap = cv2.VideoCapture(c["index"], cv2.CAP_ANY)
            if not cap.isOpened():
                raise SystemExit(f"{c['name']} (index {c['index']})를 열 수 없습니다.")
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, c["width"])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c["height"])
            self.caps.append((c["name"], cap))
            col = QVBoxLayout()
            title = QLabel(f"{c['name']}  (index {c['index']})")
            title.setStyleSheet("font-weight: bold; font-size: 14px;")
            view = QLabel()
            view.setMinimumSize(320, 240)
            view.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
            view.setAlignment(Qt.AlignCenter)
            view.setStyleSheet("background: black;")
            col.addWidget(title)
            col.addWidget(view, 1)
            row.addLayout(col, 1)
            self.views.append(view)
        bottom = QHBoxLayout()
        self.status = QLabel("front: 작업 영역(로봇 + 물체 놓는 곳)이 격자 안에 다 들어오게 노트북 화면 각도를 조절하세요.")
        save = QPushButton("저장 (S)")
        save.clicked.connect(self.save)
        bottom.addWidget(self.status, 1)
        bottom.addWidget(save)
        lay = QVBoxLayout(self)
        lay.addLayout(row, 1)
        lay.addLayout(bottom)
        QShortcut(QKeySequence("S"), self, self.save)
        QShortcut(QKeySequence("Q"), self, self.close)
        QShortcut(QKeySequence(Qt.Key_Escape), self, self.close)
        self.timer = QTimer(self, interval=33, timeout=self.tick)
        self.timer.start()
        self.resize(1320, 600)

    def tick(self):
        for (name, cap), view in zip(self.caps, self.views):
            ok, f = cap.read()
            if not ok:
                continue
            if name == "front":
                draw_guides(f)
            self.frames[name] = f
            rgb = cv2.cvtColor(f, cv2.COLOR_BGR2RGB)
            h, w = rgb.shape[:2]
            img = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888).copy()
            view.setPixmap(QPixmap.fromImage(img).scaled(view.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def save(self):
        if not self.frames:
            return
        tiles = [cv2.resize(f, (640, 480)) for f in self.frames.values()]
        out = RESULTS / "camera_check"
        out.mkdir(parents=True, exist_ok=True)
        p = out / f"preview_{datetime.now():%Y%m%d_%H%M%S}.jpg"
        cv2.imwrite(str(p), np.hstack(tiles))
        self.status.setText(f"저장: {p}")
        print(f"저장: {p}")

    def closeEvent(self, e):
        self.timer.stop()
        for _, cap in self.caps:
            cap.release()
        super().closeEvent(e)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    args = ap.parse_args()
    cfg = load_config(args.config)
    app = QApplication(sys.argv)
    w = Preview(cfg.cameras)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
