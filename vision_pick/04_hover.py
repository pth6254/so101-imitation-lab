"""
글로 적은 물체를 찾아 그 위 10cm까지 로봇을 움직인다 (Qt 창). 집게는 움직이지 않고, 물체도 잡지 않는다

    python 04_hover.py
    python 04_hover.py --sim --image 사진.jpg     # 가상 로봇과 사진으로 시험

  1) 찾을 물체를 적으면 화면에 네모로 표시된다
  2) [① 위치 계산]  : 목표(노란 십자)와 이동 계획을 보여준다. 아직 움직이지 않는다
  3) [② 이동 시작]  : 들어 올리기 → 물체 위로 이동 → 책상 위 10cm에서 멈춤
  4) [처음 자세로]  : 온 길로 돌아간다.  [힘 풀기]: 팔을 손으로 받친 뒤 누른다

멈추기: Esc 또는 빨간 [정지]. 팔은 힘을 유지한 채 그 자리에 선다. 창이 선택돼 있어야 Esc가 듣는다.
정말 급하면 로봇 전원을 뽑는다 (팔이 떨어지니 받칠 것).

하늘색 원은 로봇이 계산한 집게 끝의 바로 아래 책상 위치다.
먼저 02_align_table.py와 03_correct_zero.py를 끝내야 한다. 카메라나 받침대가 움직였으면 다시 한다.
"""

import argparse
import importlib.util
import sys
import time
from pathlib import Path

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QImage, QKeySequence, QPainter, QPen, QPolygonF, QShortcut
from PySide6.QtWidgets import QApplication, QHBoxLayout, QLabel, QLineEdit, QPushButton, QVBoxLayout, QWidget

import cv2
from motion import HOVER, Mover, Planner, PlanError
from table_map import TableMap, TipReader
from il_common import add_common_cli, load_config
from il_hw import CAMERA_TIMEOUT, _Camera

_spec = importlib.util.spec_from_file_location("find_object", Path(__file__).with_name("01_find_object.py"))
find_object = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(find_object)

STABLE_N, STABLE_PX = 3, 8.0   # 연속 3번, 이 안에서 같은 곳이어야 목표로 쓴다
NEAR_PX = 60                   # 좌표를 맞춘 범위에서 이만큼 벗어나면 정확도 경고
GREEN, ORANGE, RED = "#2e9d4f", "#c77700", "#d03535"


class Window(QWidget):
    def __init__(self, cfg, text: str, sim: bool = False, image=None, worker=None):
        super().__init__()
        self.setWindowTitle("SO-101 물체 위로 이동")
        self.map = TableMap.load()
        if not self.map.offsets:
            raise SystemExit("영점 보정이 없습니다. 03_correct_zero.py를 --save로 먼저 실행하세요.")
        conf = next(c for c in cfg.cameras if c["name"] == "front")
        if (conf["width"], conf["height"]) != tuple(self.map.size):
            raise SystemExit("카메라 해상도가 좌표를 맞출 때와 다릅니다. 02_align_table.py를 다시 하세요.")
        self.image, self.cam = image, None
        self.reader = TipReader(cfg, sim)
        try:
            if self.reader.torque_on():
                raise SystemExit("모터에 이미 힘이 들어가 있습니다. 팔을 받치고 로봇 전원을 껐다 켠 뒤 다시 실행하세요.")
            if image is None:
                self.cam = _Camera(conf, sim=False)
                self.cam.start()
            roll = float(np.median([p["raw"][4] for p in self.map.points]))
            self.planner = Planner(self.reader, self.map.table_z, roll)
            self.mover = Mover(self.reader)
        except BaseException:
            if self.cam:
                self.cam.close()
            self.reader.close()
            raise
        self.hull = cv2.convexHull(np.float32([p["px"] for p in self.map.points]))[:, 0]
        self.path, self.trip = None, None   # 계산한 경로 / 마지막으로 간 경로
        self.target = None                  # 목표 (화면 픽셀)
        self.history: list = []
        self.last_result = None
        self.note, self.note_color = "", RED

        self.input = QLineEdit(text, placeholderText="예: 과자 봉지")
        self.input.returnPressed.connect(self.apply)
        top = QHBoxLayout()
        top.addWidget(QLabel("찾을 물체"))
        top.addWidget(self.input, 1)
        top.addWidget(QPushButton("찾기", clicked=self.apply))
        self.status = QLabel("모델을 불러오는 중...")
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(64)
        self.b_plan = QPushButton("① 위치 계산", clicked=self.plan)
        self.b_go = QPushButton("② 이동 시작", clicked=self.go)
        self.b_back = QPushButton("처음 자세로", clicked=self.back)
        self.b_free = QPushButton("힘 풀기 (팔을 받치고)", clicked=self.free)
        self.b_stop = QPushButton("정지 (Esc)", clicked=self.stop)
        self.b_stop.setStyleSheet("background: #d03535; color: white; font-weight: bold; font-size: 16px;")
        row = QHBoxLayout()
        for b in (self.b_plan, self.b_go, self.b_stop, self.b_back, self.b_free):
            b.setMinimumHeight(44)
            b.setFocusPolicy(Qt.NoFocus)  # Enter·Space로 잘못 눌리지 않게
            row.addWidget(b, 1)
        self.canvas = Canvas(self)
        lay = QVBoxLayout(self)
        lay.addLayout(top)
        lay.addWidget(self.canvas, 1)
        lay.addWidget(self.status)
        lay.addLayout(row)
        QShortcut(QKeySequence(Qt.Key_Escape), self, self.stop)

        self.worker = worker or find_object.Worker(self.frame)
        self.apply()
        self.worker.start()
        self.mover.start()
        self.timer = QTimer(self, interval=33, timeout=self.tick)
        self.timer.start()
        self.resize(1000, 900)

    def frame(self):
        if self.image is not None:
            return self.image
        return None if self.cam is None or self.cam.age() > CAMERA_TIMEOUT else self.cam.latest()[0]

    def say(self, text, color=RED):
        self.note, self.note_color = text, color

    # --- 버튼 ----------------------------------------------------------------
    def apply(self):
        self.path = None
        self.history = []
        try:
            names = find_object.to_english(self.input.text())
            if len(names) != 1:
                raise ValueError("물체를 하나만 적어 주세요.")
            self.worker.names = names
            self.say("")
        except ValueError as e:
            self.worker.names = []
            self.say(str(e))

    def steady(self):
        """최근 결과가 안정적이면 물체 중심 픽셀, 아니면 None."""
        h = self.history[-STABLE_N:]
        if len(h) < STABLE_N or any(p is None for p in h):
            return None
        h = np.array(h)
        return None if np.ptp(h, axis=0).max() > STABLE_PX else np.median(h, axis=0)

    def plan(self):
        self.path = None
        if self.mover.state not in ("off", "hold"):
            return
        px = self.steady()
        if px is None:
            self.say("물체가 안정적으로 보이지 않습니다. 네모가 물체에 맞게 표시될 때 누르세요.")
            return
        xy = self.map.to_robot(px)
        self.target = tuple(px)
        try:
            self.path = self.planner.to_hover(self.mover.present, xy)
        except PlanError as e:
            self.say(str(e))
            return
        text = f"목표: 앞 {xy[0]:.0f}, 왼쪽 {xy[1]:.0f}mm, 책상 위 {HOVER:.0f}mm. 노란 십자가 물체 가운데면 주변을 비우고 [② 이동 시작]"
        far = -cv2.pointPolygonTest(self.hull, (float(px[0]), float(px[1])), True)
        if far > NEAR_PX:
            self.say(text + "\n주의: 좌표를 맞춘 범위 밖이라 더 많이 빗나갈 수 있습니다.", ORANGE)
        else:
            self.say(text, GREEN)

    def go(self):
        if self.path and self.mover.state in ("off", "hold"):
            first = self.trip[0] if self.trip and self.mover.state == "hold" else self.path[0]
            self.trip = [first, *self.path[1:]]  # 돌아갈 곳은 맨 처음 자세
            self.mover.move(self.path)
            self.path = None
            self.say("")

    def back(self):
        if self.trip and self.mover.state == "hold":
            try:
                self.mover.move(self.planner.back(self.mover.present, self.trip))
                self.path = None
                self.say("")
            except PlanError as e:
                self.say(f"{e} 팔을 받치고 [힘 풀기]를 눌러도 됩니다.")

    def stop(self):
        self.mover.stop_now()
        self.path = None
        self.say("")

    def free(self):
        if self.mover.state != "move":
            self.mover.release()
            self.path = None
            self.say("")

    # --- 화면 ----------------------------------------------------------------
    def tick(self):
        result = self.worker.result
        if result is not self.last_result:
            self.last_result = result
            found = result[1]
            self.history.append(None if not found else ((found[0]["box"][0] + found[0]["box"][2]) / 2,
                                                        (found[0]["box"][1] + found[0]["box"][3]) / 2))
            del self.history[:-10]
        s = self.mover.state
        if self.path is not None and np.abs(self.path[0] - self.mover.present).max() > 40:
            self.path = None
            self.say("계산한 뒤 팔이 움직였습니다. [① 위치 계산]을 다시 누르세요.")
        self.b_plan.setEnabled(s in ("off", "hold") and self.worker.ready)
        self.b_go.setEnabled(self.path is not None and s in ("off", "hold"))
        self.b_back.setEnabled(s == "hold" and self.trip is not None)
        self.b_free.setEnabled(s in ("hold", "error"))
        tip = self.planner.tip(self.mover.present)
        where = f"집게 끝: 앞 {tip[0]:.0f}, 왼쪽 {tip[1]:.0f}, 책상 위 {tip[2] - self.map.table_z:.0f}mm"
        if self.worker.error:
            text, color = f"모델 오류: {self.worker.error}", RED
        elif not self.worker.ready:
            text, color = "모델을 불러오는 중...", ""
        elif s == "error":
            text, color = self.mover.message, RED
        elif s == "move":
            text, color = f"{self.mover.phase or '이동 중입니다'}. 이상하면 바로 Esc", ORANGE
        elif self.note:
            text, color = self.note, self.note_color
        elif self.mover.message:
            text, color = self.mover.message, GREEN if s == "hold" and ("도착" in self.mover.message or "완료" in self.mover.message) else ORANGE
        elif self.frame() is None:
            text, color = "front 카메라 화면이 없습니다.", RED
        elif not result[1]:
            text, color = "물체를 찾지 못했습니다. 다른 말로 적거나 위치를 옮겨 보세요.", ""
        else:
            text, color = "물체를 찾았습니다. [① 위치 계산]을 누르세요.", ""
        self.status.setText(f"{text}\n{where}")
        self.status.setStyleSheet(f"font-size: 14px; font-weight: bold; color: {color or 'palette(text)'};")
        self.tip_px = self.map.to_pixel(tip[:2])
        self.canvas.update()

    def closeEvent(self, e):
        if self.mover.state in ("move", "hold"):
            self.stop()
            self.say("아직 팔에 힘이 들어가 있습니다. [처음 자세로] 보낸 뒤 [힘 풀기]를 누르고 닫으세요.")
            e.ignore()
            return
        self.cleanup()
        super().closeEvent(e)

    def cleanup(self):
        self.timer.stop()
        self.mover.shutdown()
        self.worker.stop_ev.set()
        if self.worker.is_alive():
            self.worker.join(timeout=3)
        if self.cam:
            self.cam.close()
            self.cam = None
        if self.reader:
            self.reader.close()
            self.reader = None


class Canvas(QWidget):
    def __init__(self, win: Window):
        super().__init__()
        self.win = win
        self.setMinimumSize(640, 480)

    def paintEvent(self, e):
        w = self.win
        p = QPainter(self)
        p.fillRect(self.rect(), Qt.black)
        f = w.frame()
        if f is None:
            p.setPen(Qt.white)
            p.drawText(self.rect(), Qt.AlignCenter, "카메라 화면이 없습니다")
            return
        p.setRenderHint(QPainter.Antialiasing)
        fh, fw = f.shape[:2]
        k = min(self.width() / fw, self.height() / fh)
        a = QRectF((self.width() - fw * k) / 2, (self.height() - fh * k) / 2, fw * k, fh * k)
        p.drawImage(a, QImage(f.tobytes(), fw, fh, 3 * fw, QImage.Format_RGB888))
        p.setClipRect(a)
        at = lambda q: QPointF(a.x() + q[0] * k, a.y() + q[1] * k)
        p.setFont(QFont("Malgun Gothic", 11, QFont.Bold))
        p.setPen(QPen(QColor(255, 255, 255, 150), 1, Qt.DashLine))
        p.drawPolygon(QPolygonF([at(q) for q in w.hull]))
        for d in w.worker.result[1][:1]:
            x1, y1, x2, y2 = d["box"]
            p.setPen(QPen(QColor("#34c759"), 3))
            p.drawRect(QRectF(at((x1, y1)), at((x2, y2))))
            p.drawText(at((x1, y1)) + QPointF(2, -6), f"{d['label']} {d['score']:.2f}")
        if w.target:
            c = at(w.target)
            p.setPen(QPen(QColor("#ffd60a"), 3))
            p.drawLine(c - QPointF(18, 0), c + QPointF(18, 0))
            p.drawLine(c - QPointF(0, 18), c + QPointF(0, 18))
        if getattr(w, "tip_px", None):
            p.setPen(QPen(QColor("#00d7ff"), 3))
            p.drawEllipse(at(w.tip_px), 12, 12)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--text", default="과자 봉지")
    ap.add_argument("--sim", action="store_true", help="가상 로봇")
    ap.add_argument("--image", help="카메라 대신 쓸 사진 (--sim과 함께)")
    args = ap.parse_args()
    if args.image and not args.sim:
        raise SystemExit("--image는 --sim과 함께만 쓸 수 있습니다. 사진을 보고 실제 로봇을 움직이면 위험합니다.")
    image = None
    if args.image:
        from PIL import Image
        image = np.array(Image.open(args.image).convert("RGB"))
    app = QApplication(sys.argv)
    w = Window(load_config(args.config), args.text, args.sim, image)
    w.show()
    try:
        code = app.exec()
    finally:
        w.cleanup()  # 어떤 이유로 끝나도 모터 힘을 푼다
    sys.exit(code)


if __name__ == "__main__":
    main()
