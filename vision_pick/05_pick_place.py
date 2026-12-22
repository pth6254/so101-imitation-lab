"""
글로 적은 물체를 잡아서 화면에 클릭한 자리에 내려놓는다 (Qt 창)

    python 05_pick_place.py
    python 05_pick_place.py --sim --image 사진.jpg     # 가상 로봇과 사진으로 시험 (가상 물체가 없어 '잡지 못함'이 정상)

    python 05_pick_place.py --manual                  # 자동으로 맞추지 않고 02번 결과를 쓴다
    python 05_pick_place.py --text 건전지 --record     # 잡아 옮기는 동작을 모방학습 시연으로 녹화 (config.toml [demo])

  0) 켜면 5초를 센 뒤 팔이 1분쯤 스스로 움직여 화면과 로봇의 좌표를 맞춘다 (Esc로 취소)
     카메라나 받침대를 옮겼으면 [좌표 다시 맞추기]. 잊고 ①을 눌러도 움직인 것을 알아채면 먼저 다시 맞춘다
     로봇팔을 바꾸거나 분해했다 조립했으면 [로봇팔 캘리브레이션] (팔이 바뀐 것을 알아채면 그 창이 먼저 열린다)
     집게에 테이프를 붙이거나 집게를 바꿨으면 [그리퍼 다시 재기] (팔을 들어 올리고 집게를 끝까지 닫았다 연다)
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
from PySide6.QtGui import QColor, QPen, QPolygonF

import grip_range
import pick
from motion import PlanError
from table_map import CalibrationNeeded
from il_common import add_common_cli, load_config

_spec = importlib.util.spec_from_file_location("hover", Path(__file__).with_name("04_hover.py"))
hover = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(hover)

save_log = hover.save_log


class Window(hover.Window):
    CAN_REGRIP = True

    def __init__(self, *args, record: bool = False, **kw):
        self.place = None       # 놓을 곳 (화면 픽셀)
        self.shape, self.job_plan = None, None
        self.recorder = None
        self.sim = bool(kw.get("sim", args[2] if len(args) > 2 else False))
        super().__init__(*args, **kw)
        self.setWindowTitle("SO-101 잡아서 옮기기")
        self.b_go.setText("② 잡아서 옮기기")
        self.b_grip = hover.fluent.Button("그리퍼 다시 재기", "refresh", clicked=self.regrip,
                                          tip="집게에 테이프를 붙이거나 집게를 바꾼 뒤 누르세요. 팔을 들어 올리고 집게를 끝까지 닫았다 엽니다")
        self.b_grip.setFocusPolicy(Qt.NoFocus)
        self.acts.insertWidget(self.acts.indexOf(self.b_align) + 1, self.b_grip)
        self.b_calib = hover.fluent.Button("로봇팔 캘리브레이션", "refresh", clicked=self.recalibrate,
                                           tip="로봇팔을 다른 것으로 바꾸거나 분해했다 조립한 뒤 누르세요. 손으로 관절을 움직여 잽니다")
        self.b_calib.setFocusPolicy(Qt.NoFocus)
        self.acts.insertWidget(self.acts.indexOf(self.b_grip) + 1, self.b_calib)
        self.want_calib = False         # 이 창을 닫고 캘리브레이션 창을 열 것인가
        self.log_extra = {}
        if record:
            import demo_record
            try:
                self.recorder = demo_record.Recorder(args[0], self.reader.cal, self.frame, sim=self.sim)
            except BaseException:
                self.cleanup()
                raise
            self.setWindowTitle("SO-101 잡아서 옮기기 (시연 녹화)")
        self.say("물체를 내려놓을 자리를 화면에서 클릭하세요." + (" 녹화는 [② 잡아서 옮기기]를 누르면 시작해 '완료'로 끝난 것만 저장합니다." if record else ""), hover.ORANGE)

    def make_canvas(self):
        return Canvas(self)

    def set_place(self, px):
        if self.mover.state in ("off", "hold"):
            self.place, self.path = px, None
            self.say("놓을 자리를 정했습니다. [① 위치 계산]을 누르세요.", hover.GREEN)

    def apply(self):
        self.shape = None
        super().apply()

    def regrip(self):
        """그리퍼의 범위를 다시 잰다."""
        if self.tracker or self.count_to is not None or self.mover.state not in ("off", "hold"):
            return
        if self.mover.grip_hold:
            self.say("물체를 잡고 있어 잴 수 없습니다. [처음 자세로] 보낸 뒤 물체를 받치고 [힘 풀기]를 누르세요.")
            return
        self.path = self.shape = self.job_plan = None
        now = self.mover.present.copy()
        try:
            rise = pick.lift_path(self.planner, now)
        except PlanError as e:
            self.say(str(e))
            return
        self.set_home(now)
        mv, home, stale = self.mover, self.home, self.reader.grip_stale
        mv.on_done = lambda rec, ev, msg: save_log(rec, ev, msg, {"job": "그리퍼 다시 재기"}, self.sim)
        mv.run_job(now, lambda: grip_range.measure_job(mv, rise, home, stale))
        self.say("")

    def recalibrate(self):
        """이 창을 닫고 캘리브레이션 창을 연다. 끝나면 새 값으로 다시 열린다 (main)."""
        if self.mover.state in ("move", "hold") or self.tracker:
            self.say("팔에 힘이 들어가 있습니다. [처음 자세로] 보낸 뒤 팔을 받치고 [힘 풀기]를 누른 다음 하세요.")
            return
        if self.recorder is not None and self.recorder.busy:
            self.say("시연을 저장하고 있습니다. 잠시 뒤 다시 누르세요.", hover.ORANGE)
            return
        self.count_to = self.then = None
        self.want_calib = True
        self.close()

    def cleanup(self):
        super().cleanup()
        if self.recorder is not None:
            rec, self.recorder = self.recorder, None
            rec.close()          # 저장 중이던 시연은 끝까지 저장한다

    def tick(self):
        super().tick()
        if hasattr(self, "b_grip"):
            self.b_grip.setEnabled(self.mover.state in ("off", "hold") and not self.tracker and self.count_to is None)
            self.b_calib.setEnabled(self.mover.state != "move" and not self.tracker)
        if self.recorder is not None:
            if self.recorder.busy:
                self.b_go.setEnabled(False)
                self.b_grip.setEnabled(False)
            if self.recorder.note and self.mover.state != "move":
                self.status.show_text(self.recorder.note, hover.GREEN if self.recorder.note.startswith("시연을 저장") else hover.ORANGE)
            self.where.setText(self.where.text() + "\n" + self.recorder.status())

    def plan(self):
        self.path = self.shape = self.job_plan = None
        if self.mover.state not in ("off", "hold"):
            return
        if self.reader.grip_stale:
            self.say("그리퍼 범위를 아직 재지 않았습니다. 집게 사이와 주변을 비우고 [그리퍼 다시 재기]를 누르세요.")
            return
        if self.mover.grip_hold:
            self.say("물체를 잡고 있습니다. [처음 자세로] 보낸 뒤 물체를 받치고 [힘 풀기]를 누르세요.")
            return
        if self.place is None:
            self.say("먼저 물체를 내려놓을 자리를 화면에서 클릭하세요.")
            return
        if self.no_name():
            return
        if not self.still_aligned():
            return
        if self.refused():
            return
        frame, found = self.frame(), self.worker.result[1]
        if frame is None or not found or self.steady() is None:
            self.say("물체가 안정적으로 보이지 않습니다. 네모가 물체에 맞게 표시될 때 누르세요.")
            return
        now = self.mover.present.copy()
        try:
            kind, box = pick.ROUND.get(found[0]["label"]), list(found[0]["box"])
            self.shape = (pick.measure_round(frame, box, self.map, kind) if kind else pick.measure(frame, box, self.map))
            self.job_plan = pick.make_plan(self.planner, now, self.shape, self.map.to_robot(self.place))
        except PlanError as e:
            self.say(str(e))
            return
        if self.job_plan.wall:
            self.job_plan.still_there = lambda: self.seen_at(box)
        self.path = [now]
        self.target = tuple(self.shape.corners.mean(0))
        s = self.shape
        if kind:
            where = "컵 벽의 안쪽과 바깥쪽에" if kind.wall else "캔 양옆에"
            text = f"{kind.name} 지름 {s.width:.0f}, 높이 {s.height:.0f}mm. 노란 막대 2개가 {where} 있으면 주변을 비우고 [② 잡아서 옮기기]"
        else:
            text = (f"물체 폭 {s.width:.0f}, 길이 {s.length:.0f}mm. 노란 막대 2개가 물체 양옆에 있으면 "
                    "주변을 비우고 [② 잡아서 옮기기]")
        far = [n for n, p in (("물체", self.target), ("놓을 곳", self.place))
               if -cv2.pointPolygonTest(self.hull, (float(p[0]), float(p[1])), True) > hover.NEAR_PX]
        warn = []
        if found[0]["label"] not in hover.find_object.KINDS:
            warn.append("아직 잡아 본 적 없는 물체입니다. 눕혀서 높이 4cm 이하일 때만 하세요.")
        if not kind and s.width > pick.WIDE:
            warn.append(f"넓은 물체입니다. 두께가 {pick.WIDE_THICK}cm보다 얇으면 집게 끝이 물체 위로 지나갈 수 있습니다.")
        if pick.overlaps(s, self.job_plan):
            move = np.linalg.norm(self.job_plan.place_xy - s.center) / 10
            warn.append(f"놓을 곳이 지금 물체 자리와 겹칩니다 (이동 {move:.0f}cm). 옮기려면 더 떨어진 빈 곳을 클릭하세요.")
        if far:
            warn.append(f"{', '.join(far)}이(가) 좌표를 맞춘 범위 밖이라 더 빗나갈 수 있습니다.")
        if warn:
            self.say("\n".join([text, *("주의: " + x for x in warn)]), hover.ORANGE)
        else:
            self.say(text, hover.GREEN)

    def seen_at(self, box) -> bool:
        """지금 화면에서 찾은 물체가 아직 box 자리에 있는가."""
        a = np.asarray(box, float)
        for d in self.worker.result[1]:
            b = np.asarray(d["box"], float)
            wh = np.maximum(0, np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2]))
            both = wh.prod()
            if both > 0.7 * ((a[2:] - a[:2]).prod() + (b[2:] - b[:2]).prod() - both):
                return True
        return False

    def go(self):
        if not (self.path and self.job_plan and self.mover.state in ("off", "hold")):
            return
        self.set_home(self.path[0])
        s, p = self.shape, self.job_plan
        self.log_extra = {"center": s.center.tolist(), "width": s.width, "length": s.length, "height": s.height, "kind": s.kind.name if s.kind else "", "short": s.short.tolist(),
                          "pick_xy": p.pick_xy.tolist(), "jaw": p.jaw.tolist(), "place_px": list(self.place)}
        plan, home, mv, pl = self.job_plan, self.home, self.mover, self.job_planner
        rec = self.recorder
        if rec is not None:
            if rec.busy:
                self.say("이전 시연을 아직 저장하고 있습니다. 잠시 뒤 다시 누르세요.", hover.ORANGE)
                return
            rec.note = ""
            rec.start(mv)
        def done(log, ev, msg):
            save_log(log, ev, msg, self.log_extra, self.sim)
            if rec is not None:
                rec.finish(msg)
        mv.on_done = done
        mv.run_job(self.path[0], lambda: pick.pick_and_place(mv, pl, plan, home))
        self.path = self.job_plan = None
        self.say("")


class Canvas(hover.Canvas):
    def mousePressEvent(self, e):
        if e.button() == Qt.LeftButton and (px := self.to_px(e.position())):
            self.win.set_place(px)

    def overlay(self, p, at, k):
        super().overlay(p, at, k)
        w = self.win
        if w.shape is not None:
            p.setPen(QPen(QColor("#ff3b30"), 3))
            p.drawPolygon(QPolygonF([at(q) for q in w.shape.corners]))
        if w.job_plan is not None:
            j, c = w.job_plan.jaw, w.job_plan.pick_xy
            p.setPen(QPen(QColor("#ffd60a"), 6))
            for f0 in (c, c + j * w.job_plan.open_mm):  # 고정 집게, 움직이는 집게
                z = w.shape.height if w.shape else 0.0
                side = np.array([-j[1], j[0]]) * 9
                p.drawLine(at(w.map.to_pixel(f0 - side, z)), at(w.map.to_pixel(f0 + side, z)))
        if w.place is not None:
            c = at(w.place)
            p.setPen(QPen(QColor("#0a84ff"), 4))
            p.drawEllipse(c, 16, 16)
            p.drawText(c + QPointF(22, 6), "놓을 곳")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--text", default="", help="처음에 찾을 물체 (비우면 창에서 적는다)")
    ap.add_argument("--sim", action="store_true", help="가상 로봇")
    ap.add_argument("--image", help="카메라 대신 쓸 사진 (--sim과 함께)")
    ap.add_argument("--manual", action="store_true", help="자동으로 맞추지 않고 02_align_table.py의 결과를 쓴다")
    ap.add_argument("--record", action="store_true", help="잡아 옮기는 동작을 모방학습 시연으로 녹화한다 (완료한 것만 저장)")
    args = ap.parse_args()
    if args.image and not args.sim:
        raise SystemExit("--image는 --sim과 함께만 쓸 수 있습니다. 사진을 보고 실제 로봇을 움직이면 위험합니다.")
    image = None
    if args.image:
        from PIL import Image
        image = np.array(Image.open(args.image).convert("RGB"))
    app = hover.fluent.create_app()
    cfg, text = load_config(args.config), args.text
    while True:
        try:
            w = Window(cfg, text, args.sim, image, manual=args.manual or args.sim, record=args.record)
        except CalibrationNeeded as e:
            why = str(e).split("\n")[0]
        else:
            w.show()
            try:
                code = app.exec()
            finally:
                w.cleanup()  # 어떤 이유로 끝나도 모터 힘을 푼다
            if not w.want_calib:
                sys.exit(code)
            why, text = "", w.input.text()
        if not calibrate(app, cfg, why, args.sim):
            sys.exit(0)


def calibrate(app, cfg, why, sim) -> bool:
    """캘리브레이션 창. 끝까지 마쳤으면 True."""
    import arm_calib
    w = arm_calib.Window(cfg, why, sim)
    w.show()
    try:
        app.exec()
    finally:
        w.cleanup()
    return w.done


if __name__ == "__main__":
    main()
