"""
글로 적은 물체를 잡아서 화면에 클릭한 자리에 내려놓는다 (Qt 창)

    python 05_pick_place.py
    python 05_pick_place.py --sim --image 사진.jpg     # 가상 로봇과 사진으로 시험 (가상 물체가 없어 '잡지 못함'이 정상)

  1) 화면에서 물체를 내려놓을 자리를 클릭한다 (파란 원)
  2) [① 위치 계산]  : 물체의 모양, 집게가 들어갈 자리를 보여준다. 아직 움직이지 않는다
  3) [② 잡아서 옮기기]
  4) 끝나면 팔을 손으로 받치고 [힘 풀기]

화면 표시: 빨간 직사각형 = 잰 물체 모양, 노란 막대 2개 = 두 집게가 내려갈 자리 (물체 양옆이어야 함)
멈추기: Esc 또는 빨간 [정지]. 팔은 그 자리에 서고, 잡은 물체는 놓지 않는다. 창이 선택돼 있어야 Esc가 듣는다.
정말 급하면 로봇 전원을 뽑는다 (팔이 떨어지니 받칠 것).
"""

import argparse
import importlib.util
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QApplication

import pick
from motion import PlanError
from il_common import add_common_cli, load_config

_spec = importlib.util.spec_from_file_location("hover", Path(__file__).with_name("04_hover.py"))
hover = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(hover)

LOG_DIR = Path(__file__).with_name("results") / "pick_logs"


def save_log(rec, events, message, extra, sim):
    """실행마다 기록 하나. 실패했을 때 원인을 찾는 데 쓴다."""
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    t0 = rec[0][0]
    data = {"message": message, "events": events, "sim": sim, **extra,
            "steps": [[round(t - t0, 2), ph, now, goal] for t, ph, now, goal in rec]}
    path = LOG_DIR / f"{time.strftime('%Y%m%d_%H%M%S')}.json"
    path.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    print(f"{message}\n  잰 값: {', '.join(events) or '없음'}\n  기록: {path}", flush=True)


class Window(hover.Window):
    def __init__(self, *args, **kw):
        self.place = None       # 놓을 곳 (화면 픽셀)
        self.shape, self.job_plan, self.home = None, None, None
        super().__init__(*args, **kw)
        self.setWindowTitle("SO-101 잡아서 옮기기")
        self.b_go.setText("② 잡아서 옮기기")
        self.job_planner = self.planner.clone()  # 움직이는 스레드 전용
        self.log_extra = {}
        self.sim = bool(kw.get("sim", args[2] if len(args) > 2 else False))
        self.mover.on_done = lambda rec, ev, msg: save_log(rec, ev, msg, self.log_extra, self.sim)
        old, self.canvas = self.canvas, Canvas(self)
        self.layout().replaceWidget(old, self.canvas)
        self.layout().setStretchFactor(self.canvas, 1)
        old.hide()
        old.deleteLater()
        self.say("물체를 내려놓을 자리를 화면에서 클릭하세요.", hover.ORANGE)

    def set_place(self, px):
        if self.mover.state in ("off", "hold"):
            self.place, self.path = px, None
            self.say("놓을 자리를 정했습니다. [① 위치 계산]을 누르세요.", hover.GREEN)

    def apply(self):
        self.shape = None
        super().apply()

    def plan(self):
        self.path = self.shape = self.job_plan = None
        if self.mover.state not in ("off", "hold"):
            return
        if self.mover.grip_hold:
            self.say("물체를 잡고 있습니다. [처음 자세로] 보낸 뒤 물체를 받치고 [힘 풀기]를 누르세요.")
            return
        if self.place is None:
            self.say("먼저 물체를 내려놓을 자리를 화면에서 클릭하세요.")
            return
        frame, found = self.frame(), self.worker.result[1]
        if frame is None or not found or self.steady() is None:
            self.say("물체가 안정적으로 보이지 않습니다. 네모가 물체에 맞게 표시될 때 누르세요.")
            return
        now = self.mover.present.copy()
        try:
            self.shape = pick.measure(frame, found[0]["box"], self.map)
            self.job_plan = pick.make_plan(self.planner, now, self.shape, self.map.to_robot(self.place))
        except PlanError as e:
            self.say(str(e))
            return
        self.path = [now]
        self.target = tuple(self.map.to_pixel(self.shape.center))
        s = self.shape
        text = (f"물체 폭 {s.width:.0f}, 길이 {s.length:.0f}mm. 노란 막대 2개가 물체 양옆에 있으면 "
                "주변을 비우고 [② 잡아서 옮기기]")
        far = [n for n, p in (("물체", self.target), ("놓을 곳", self.place))
               if -cv2.pointPolygonTest(self.hull, (float(p[0]), float(p[1])), True) > hover.NEAR_PX]
        if far:
            self.say(f"{text}\n주의: {', '.join(far)}이(가) 좌표를 맞춘 범위 밖이라 더 빗나갈 수 있습니다.", hover.ORANGE)
        else:
            self.say(text, hover.GREEN)

    def go(self):
        if not (self.path and self.job_plan and self.mover.state in ("off", "hold")):
            return
        if self.mover.state == "off" or self.home is None:
            self.home = self.path[0].copy()      # 돌아갈 곳은 힘이 들어가기 전의 자세
        self.trip = [self.home]
        s, p = self.shape, self.job_plan
        self.log_extra = {"center": s.center.tolist(), "width": s.width, "length": s.length, "short": s.short.tolist(),
                          "pick_xy": p.pick_xy.tolist(), "jaw": p.jaw.tolist(), "place_px": list(self.place)}
        plan, home, mv, pl = self.job_plan, self.home, self.mover, self.job_planner
        mv.run_job(self.path[0], lambda: pick.pick_and_place(mv, pl, plan, home))
        self.path = self.job_plan = None
        self.say("")

    def back(self):
        if self.home is None or self.mover.state != "hold":
            return
        mv, pl, home, now = self.mover, self.job_planner, self.home, self.mover.present.copy()
        try:
            path = pick.lift_path(self.planner, now)
        except PlanError as e:
            self.say(f"{e} 팔을 받치고 [힘 풀기]를 눌러도 됩니다.")
            return
        mv.run_job(now, lambda: pick.go_home(mv, pl, path, home))
        self.path = None
        self.say("")


class Canvas(hover.Canvas):
    def view(self, f):
        fh, fw = f.shape[:2]
        k = min(self.width() / fw, self.height() / fh)
        return k, (self.width() - fw * k) / 2, (self.height() - fh * k) / 2, fw, fh

    def mousePressEvent(self, e):
        f = self.win.frame()
        if f is None or e.button() != Qt.LeftButton:
            return
        k, ox, oy, fw, fh = self.view(f)
        x, y = (e.position().x() - ox) / k, (e.position().y() - oy) / k
        if 0 <= x < fw and 0 <= y < fh:
            self.win.set_place((x, y))

    def paintEvent(self, e):
        super().paintEvent(e)
        w = self.win
        f = w.frame()
        if f is None:
            return
        k, ox, oy, *_ = self.view(f)
        at = lambda q: QPointF(ox + q[0] * k, oy + q[1] * k)
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setFont(QFont("Malgun Gothic", 12, QFont.Bold))
        if w.shape is not None:
            p.setPen(QPen(QColor("#ff3b30"), 3))
            p.drawPolygon(QPolygonF([at(q) for q in w.shape.corners]))
        if w.job_plan is not None:
            j, c = w.job_plan.jaw, w.job_plan.pick_xy
            p.setPen(QPen(QColor("#ffd60a"), 6))
            for s in (-1, 1):
                f0 = c + s * j * pick.OPEN_MM / 2
                side = np.array([-j[1], j[0]]) * 9
                p.drawLine(at(w.map.to_pixel(f0 - side)), at(w.map.to_pixel(f0 + side)))
        if w.place is not None:
            c = at(w.place)
            p.setPen(QPen(QColor("#0a84ff"), 4))
            p.drawEllipse(c, 16, 16)
            p.drawText(c + QPointF(22, 6), "놓을 곳")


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
