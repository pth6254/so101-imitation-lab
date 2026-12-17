"""
front 카메라 화면과 로봇의 좌표 맞추기 (Qt 창, 모터에 힘을 주지 않고 손으로 움직인다)

    python 02_align_table.py

준비: 카메라와 받침대를 단단히 고정. 점이나 숫자 6~9개를 적은 종이를 팔이 닿는 곳에 놓고 움직이지 않게 한다.

  1) 화면에서 종이의 점들을 차례로 클릭한다 (방향키로 1픽셀씩 조정, 노란 원)
  2) 집게를 꼭 다물고, 맞닿은 끝을 크게 표시된 점에 손으로 살짝 대고, 멈춘 채 Space
     → "삑" 소리가 나고 다음 점으로 넘어간다. 모든 점을 반복한다
찍은 점은 자동으로 보관되어 창을 닫았다 열어도 남는다.
집게를 5개 이상 대면 결과가 계산된다. 오차가 큰 점은 목록에서 골라 다시 대고 Space (지우기는 Delete).

확인: 계산 뒤에는 로봇이 생각하는 집게 끝 위치가 화면에 하늘색 원으로 보인다.
      집게 끝을 책상에 대고 움직일 때 원이 따라오면 맞은 것이다.
마지막에 [결과 저장] → calibration\\table_map.json (이전 파일은 시각을 붙여 남겨 둔다)

카메라나 받침대가 움직이면 처음부터 다시 해야 한다.
평소에는 필요 없다. 04·05번이 켤 때마다 스스로 맞춘다. 자동으로 안 될 때만 쓰고, 04·05번을 --manual로 실행한다.
"""

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from PySide6.QtCore import QPointF, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QColor, QImage, QKeySequence, QPen, QShortcut
from PySide6.QtWidgets import QApplication, QListWidget, QSizePolicy  # noqa: F401 (QApplication은 시험에서 쓴다)

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "qt_common"))
import fluent
from table_map import MAP_FILE, MIN_POINTS, MOVED_PX, OFFSET_JOINTS, TipReader, base_corner, fit_table  # 먼저 불러와야 아래 경로가 잡힌다
from feetech_bus import FeetechError
from il_common import add_common_cli, load_config
from il_hw import CAMERA_TIMEOUT, JOINT_NAMES, _Camera, beep

GOOD_MM, OK_MM, Z_MM = 8.0, 15.0, 12.0
STILL_RAW = 6          # 저장할 때 이보다 많이 흔들리면 다시 (약 0.5도)
SAMPLES = 15
CLOSED_PCT = 10.0      # 집게가 이보다 벌어져 있으면 끝이 한가운데가 아니므로 저장하지 않는다
SAME_MM = 5.0          # 다른 점과 집게 위치가 이보다 가까우면 팔을 옮기지 않은 것으로 본다
CLICK_PX = 12          # 이 안을 클릭하면 새 점 대신 그 점을 고른다
PENDING = MAP_FILE.with_name("points_in_progress.json")
GREEN, ORANGE, RED = "success", "caution", "critical"  # 알림 줄의 종류
POINT_COLOR = {GREEN: "#34c759", ORANGE: "#ff9f0a", RED: "#ff453a"}


class View(fluent.ImageView):
    """카메라 화면. 클릭하면 픽셀 좌표를 알려준다."""
    clicked = Signal(float, float)

    def __init__(self):
        super().__init__()
        self.setMouseTracking(True)
        self.setCursor(Qt.CrossCursor)
        self.points, self.target, self.tip, self.mouse = [], None, None, None

    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton and (p := self.to_px(e.position())):
            self.clicked.emit(*p)

    def mouseMoveEvent(self, e):
        self.mouse = self.to_px(e.position())

    def leaveEvent(self, e):
        self.mouse = None

    def overlay(self, p, at, k):
        for i, (q, color) in enumerate(self.points, 1):
            p.setPen(QPen(QColor(color), 3))
            p.drawEllipse(at(q), 7, 7)
            p.drawText(at(q) + QPointF(10, -8), str(i))
        if self.target:
            c = at(self.target)
            p.setPen(QPen(QColor("#ffd60a"), 3))
            p.drawEllipse(c, 24, 24)
            for dx, dy in ((34, 0), (0, 34)):
                p.drawLine(c - QPointF(dx, dy), c - QPointF(dx, dy) * 0.5)
                p.drawLine(c + QPointF(dx, dy) * 0.5, c + QPointF(dx, dy))
        if self.tip:
            p.setPen(QPen(QColor("#00d7ff"), 3))
            p.drawEllipse(at(self.tip), 14, 14)


class Zoom(fluent.ImageView):
    """마우스(또는 다음 점) 둘레를 픽셀이 보이게 크게."""

    def __init__(self):
        super().__init__("화면의 점을 크게 보여 줍니다")
        self.setMinimumSize(160, 160)
        self.setFixedHeight(170)

    def overlay(self, p, at, k):
        a = self.area()
        p.setPen(QPen(QColor("#ffd60a"), 1))
        p.drawLine(QPointF(a.center().x(), a.top()), QPointF(a.center().x(), a.bottom()))
        p.drawLine(QPointF(a.left(), a.center().y()), QPointF(a.right(), a.center().y()))


class PointList(QListWidget):
    """좁은 화면에서는 낮게, 자리가 남으면 늘어난다."""

    def sizeHint(self):
        return QSize(200, 120)


class Window(fluent.Window):
    def __init__(self, cfg, sim: bool = False, reader=None):
        super().__init__("SO-101 화면-로봇 좌표 맞추기", size=(1320, 840))
        self.conf = next(c for c in cfg.cameras if c["name"] == "front")
        self.size_px = (self.conf["width"], self.conf["height"])
        self.reader = reader or TipReader(cfg, sim)
        try:
            self.cam = _Camera(self.conf, sim)
        except BaseException:
            self.reader.close()
            raise
        self.cam.start()
        self.points: list[dict] = self.load_pending()
        self.result = None
        self.saved = True
        self.target = self.next_target()  # 다음에 집게를 댈 점의 번호 (0부터)
        self.last_raw = None
        self.base_seen, self.base_time = [], 0.0
        self.hold = 0.0

        self.view = View()
        self.view.clicked.connect(lambda u, v: self.select((u, v)))
        self.zoom = Zoom()
        self.tip_label = fluent.label(kind="caption", wrap=True)
        self.list = PointList()
        self.list.setMinimumHeight(110)
        self.list.setFocusPolicy(Qt.NoFocus)  # 키보드는 창의 단축키로만 쓴다
        self.list.itemClicked.connect(lambda item: self.pick(self.list.row(item)))
        self.summary = fluent.InfoBar()
        self.b_add = fluent.Button("이 점 저장 (Space)", "add", clicked=self.capture)
        self.b_del = fluent.Button("선택한 점 지우기 (Delete)", "delete", clicked=self.delete)
        self.b_save = fluent.Button("결과 저장", "save", size="large", clicked=self.save)
        for b in (self.b_add, self.b_del, self.b_save):
            b.setFocusPolicy(Qt.NoFocus)  # Space가 버튼 누르기로 쓰이지 않게
        self.guide = fluent.InfoBar()
        look, dots = fluent.Card("집게 끝"), fluent.Card("점")
        dots.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)  # 남는 높이는 목록이 쓴다
        for x in (self.zoom, self.tip_label, self.b_add):
            look.body.addWidget(x)
        dots.body.addWidget(self.list, 1)
        dots.body.addWidget(self.b_del)
        self.page.addWidget(self.guide)
        self.page.addWidget(fluent.SplitView(self.view, [look, dots, self.summary], footer=self.b_save), 1)
        QShortcut(QKeySequence(Qt.Key_Space), self, self.capture)
        QShortcut(QKeySequence(Qt.Key_Delete), self, self.delete)
        for key, dx, dy in ((Qt.Key_Left, -1, 0), (Qt.Key_Right, 1, 0), (Qt.Key_Up, 0, -1), (Qt.Key_Down, 0, 1)):
            QShortcut(QKeySequence(key), self, lambda dx=dx, dy=dy: self.nudge(dx, dy))
        self.update_result()
        self.timer = QTimer(self, interval=40, timeout=self.tick)
        self.timer.start()

    # --- 점 고르기 -----------------------------------------------------------
    def load_pending(self):
        if not PENDING.exists():
            return []
        j = json.loads(PENDING.read_text(encoding="utf-8"))
        if MAP_FILE.exists():  # 이미 저장이 끝난 점이면 새로 시작한다
            done = json.loads(MAP_FILE.read_text(encoding="utf-8"))["points"]
            if [p["px"] for p in done] == [p["px"] for p in j["points"]]:
                return []
        return j["points"] if j.get("size") == list(self.size_px) else []

    def keep_pending(self):
        PENDING.parent.mkdir(parents=True, exist_ok=True)
        PENDING.write_text(json.dumps({"size": list(self.size_px), "points": self.points}, indent=2), encoding="utf-8")

    def next_target(self):
        return next((i for i, p in enumerate(self.points) if p["tip"] is None), None)

    def pick(self, i):
        self.target = i
        self.hold = 0
        self.update_result()

    def select(self, px):
        """화면 클릭: 가까운 점이 있으면 고르고, 없으면 새 점을 만든다."""
        for i, p in enumerate(self.points):
            if np.hypot(p["px"][0] - px[0], p["px"][1] - px[1]) < CLICK_PX:
                self.pick(i)
                return
        self.points.append({"px": [round(float(v), 1) for v in px], "tip": None})
        self.last_added = len(self.points) - 1
        self.changed(self.next_target())

    def nudge(self, dx, dy):
        i = getattr(self, "last_added", None)
        i = self.target if i is None or i >= len(self.points) else i
        if i is not None:
            u, v = self.points[i]["px"]
            self.points[i]["px"] = [min(max(u + dx, 0), self.size_px[0] - 1), min(max(v + dy, 0), self.size_px[1] - 1)]
            self.changed(self.target)

    def changed(self, target):
        self.target = target
        self.saved = False
        self.hold = 0
        self.keep_pending()
        self.update_result()

    def say(self, text, color=RED, sec=4.0):
        self.guide.show_text(text, color)
        self.hold = time.monotonic() + sec

    # --- 저장 ---------------------------------------------------------------
    def capture(self):
        i = self.target
        if i is None:
            self.say("먼저 화면에서 종이의 점을 클릭하거나, 다시 댈 점을 목록에서 고르세요.")
            return
        try:
            if self.reader.torque_on():
                self.say("모터에 힘이 들어가 있어 손으로 움직일 수 없습니다. 팔을 받치고 로봇 전원을 껐다 켜세요.")
                return
            raws = []
            for _ in range(SAMPLES):
                raws.append(self.reader.raw())
                time.sleep(0.01)
        except FeetechError as e:
            self.say(f"모터를 읽지 못했습니다: {e}")
            return
        raws = np.array(raws)
        if np.ptp(raws, axis=0).max() > STILL_RAW:
            self.say("팔이 흔들렸습니다. 집게 끝을 점에 댄 채 멈추고 다시 누르세요.")
            return
        raw = np.median(raws, axis=0)
        if (g := self.reader.grip_pct(raw)) > CLOSED_PCT:
            self.say(f"집게가 {g:.0f}% 벌어져 있습니다. 손으로 꼭 다문 뒤 다시 대고 누르세요.")
            return
        tip = self.reader.tip_of(raw)
        for k, p in enumerate(self.points):
            if k != i and p["tip"] and np.linalg.norm(np.array(p["tip"]) - tip) < SAME_MM:
                self.say(f"집게가 {k + 1}번 점과 같은 자리에 있습니다. 팔을 손으로 움직여 {i + 1}번 점에 댄 뒤 누르세요.")
                return
        self.points[i]["tip"] = [round(float(v), 1) for v in tip]
        self.points[i]["raw"] = [int(v) for v in raw]  # 나중에 관절 영점을 보정할 때 쓴다
        self.last_added = None
        self.changed(self.next_target())
        beep()
        self.say(f"{i + 1}번 점 저장: 앞 {tip[0]:.0f}, 왼쪽 {tip[1]:.0f}, 높이 {tip[2]:.0f} mm", GREEN, 2.0)

    def delete(self):
        i = self.target
        if i is not None and i < len(self.points):
            self.points.pop(i)
            self.last_added = None
            self.changed(self.next_target())

    def update_result(self):
        self.result, why = None, ""
        try:
            self.result = fit_table([p for p in self.points if p["tip"]], self.size_px)
        except ValueError as e:
            why = str(e)
        it = iter(self.result.errors if self.result else [])
        errs = [next(it, None) if p["tip"] else None for p in self.points]
        color = lambda e: "#ffffff" if e is None else POINT_COLOR[GREEN if e <= GOOD_MM else ORANGE if e <= OK_MM else RED]
        self.view.points = [(p["px"], color(e) if p["tip"] else "#ffd60a") for p, e in zip(self.points, errs)]
        self.view.target = None if self.target is None else tuple(self.points[self.target]["px"])
        self.list.clear()
        for i, (p, e) in enumerate(zip(self.points, errs), 1):
            if p["tip"] is None:
                self.list.addItem(f"{i}. 화면만 찍음 → 집게를 대야 함")
                continue
            x, y, z = p["tip"]
            self.list.addItem(f"{i}. ({x:.0f}, {y:.0f}) 높이 {z:.0f}" + ("" if e is None else f"  오차 {e:.0f}mm"))
        if self.target is not None:
            self.list.setCurrentRow(self.target)
        self.b_save.setEnabled(self.result is not None)
        self.b_save.set_kind("accent" if self.result is not None and self.target is None else "standard")
        self.b_add.set_kind("accent" if self.target is not None else "standard")  # 다음에 누를 것을 강조색으로
        if not self.result:
            self.summary.show_text(why)
            return
        mean, worst = float(np.mean(self.result.errors)), float(np.max(self.result.errors))
        if worst <= OK_MM and mean <= GOOD_MM:
            verdict, c = "좋음. 저장해도 됩니다.", GREEN
        elif mean <= OK_MM:
            verdict, c = "쓸 수 있지만 큰 점을 다시 찍으면 좋아집니다.", ORANGE
        else:
            verdict, c = "오차가 큽니다. 빨간 점을 지우고 다시 찍으세요.", RED
        text = f"평균 오차 {mean:.0f}mm, 최대 {worst:.0f}mm\n집게 끝 높이 차이 {self.result.z_spread:.0f}mm\n{verdict}"
        if len(self.result.errors) < 6:
            text += "\n점을 6개 이상 찍으면 오차를 더 믿을 수 있습니다."
        if self.result.z_spread > Z_MM:
            text += f"\n높이는 모두 비슷해야 합니다 ({Z_MM:.0f}mm 이내). 집게 끝이 책상에 닿았는지 확인하세요."
        self.summary.show_text(text, c)

    def save(self):
        if self.result:
            self.result.offsets = {n: float(v) for n, v in zip(JOINT_NAMES, self.reader.offsets)
                                   if v or n in OFFSET_JOINTS}
            seen = np.array(self.base_seen)
            self.result.base_px = np.median(seen, axis=0).tolist() if len(seen) else None
            self.result.save()
            self.saved = True
            print(f"저장: {MAP_FILE}")
            if not len(seen):
                self.say("저장했습니다. 다만 파란 받침대 모서리가 안 보여, 나중에 카메라가 움직여도 알려 줄 수 없습니다.", ORANGE, 8)
            elif np.median(np.abs(seen - np.median(seen, axis=0)).max(axis=1)) > MOVED_PX / 2:
                self.say("저장했습니다. 다만 점을 찍는 동안 카메라나 받침대가 움직인 것 같습니다. 처음부터 다시 하는 편이 좋습니다.", ORANGE, 8)
            else:
                self.say(f"저장했습니다: {MAP_FILE}", GREEN, 8)

    # --- 화면 갱신 -------------------------------------------------------------
    def tick(self):
        frame = None if self.cam.age() > CAMERA_TIMEOUT else self.cam.latest()[0]
        if frame is None:
            self.view.image = None
        else:
            h, w = frame.shape[:2]
            self.view.image = QImage(frame.tobytes(), w, h, 3 * w, QImage.Format_RGB888).copy()
            self.draw_zoom(frame)
            if time.monotonic() - self.base_time > 0.5:  # 카메라나 받침대가 움직였는지 나중에 비교할 기준
                self.base_time = time.monotonic()
                if c := base_corner(frame):
                    self.base_seen.append(c)
        tip_text = "집게 끝: 읽지 못함"
        self.view.tip = None
        try:
            tip = self.reader.tip_of(self.reader.raw())
            tip_text = f"집게 끝: 앞 {tip[0]:.0f}, 왼쪽 {tip[1]:.0f}, 높이 {tip[2]:.0f} mm"
            if self.result:
                self.view.tip = self.result.to_pixel(tip[:2])
                tip_text += f"\n책상에서 {tip[2] - self.result.table_z:.0f} mm 위"
        except FeetechError:
            pass
        if self.result and self.view.mouse:
            x, y = self.result.to_robot(self.view.mouse)
            tip_text += f"\n마우스 위치: 앞 {x:.0f}, 왼쪽 {y:.0f} mm"
        self.tip_label.setText(tip_text)
        if time.monotonic() > self.hold:
            done = sum(p["tip"] is not None for p in self.points)
            if self.target is not None:
                g = (f"집게를 꼭 다물고, 맞닿은 끝을 {self.target + 1}번 점(노란 큰 원)에 대고, 멈춘 채 Space를 누르세요. "
                     f"(집게 {done}/{len(self.points)}개 완료)")
            elif done < MIN_POINTS:
                g = "화면에서 종이의 점들을 차례로 클릭하세요. (권장 6~9개)"
            else:
                g = "집게 끝을 종이에 대고 움직여 하늘색 원이 따라오는지 보세요. 맞으면 [결과 저장]을 누르세요."
            self.guide.show_text(g)
        self.view.update()

    def draw_zoom(self, frame, half=20):
        c = self.view.mouse or self.view.target
        if c is None:
            self.zoom.set_image(None)
            return
        pad = np.pad(frame, ((half, half), (half, half), (0, 0)))
        u, v = int(round(c[0])), int(round(c[1]))
        crop = pad[v:v + 2 * half + 1, u:u + 2 * half + 1]
        s = crop.shape[0]
        # 픽셀 칸이 보이도록 정수배로 키워 둔다 (그릴 때 흐려지지 않게)
        img = QImage(crop.tobytes(), crop.shape[1], s, 3 * crop.shape[1], QImage.Format_RGB888)
        self.zoom.set_image(img.scaled(crop.shape[1] * 12, s * 12, Qt.IgnoreAspectRatio, Qt.FastTransformation))

    def closeEvent(self, e):
        self.timer.stop()
        self.cam.close()
        self.reader.close()
        if self.points and not self.saved:
            print("[결과 저장]을 누르지 않고 닫았습니다. 찍은 점은 보관되어 다시 열면 이어집니다.")
        super().closeEvent(e)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--sim", action="store_true", help="가상 모터와 가상 카메라로 창만 시험")
    args = ap.parse_args()
    cfg = load_config(args.config)
    app = fluent.create_app()
    w = Window(cfg, args.sim)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
