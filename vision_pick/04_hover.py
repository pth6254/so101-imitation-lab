"""
글로 적은 물체를 찾아 그 위 10cm까지 로봇을 움직인다 (Qt 창). 집게는 움직이지 않고, 물체도 잡지 않는다

    python 04_hover.py
    python 04_hover.py --sim --image 사진.jpg     # 가상 로봇과 사진으로 시험 (02번 결과를 쓴다)
    python 04_hover.py --manual                   # 자동으로 맞추지 않고 02번 결과를 쓴다

  0) 켜면 5초를 센 뒤 팔이 1분쯤 스스로 움직여 화면과 로봇의 좌표를 맞춘다 (Esc로 취소)
     카메라나 받침대를 옮겼으면 [좌표 다시 맞추기]. 잊고 ①을 눌러도 움직인 것을 알아채면 먼저 다시 맞춘다
  1) 찾을 물체를 적으면 화면에 네모로 표시된다
  2) [① 위치 계산]  : 목표(노란 십자)와 이동 계획을 보여준다. 아직 움직이지 않는다
  3) [② 이동 시작]  : 들어 올리기 → 물체 위로 이동 → 책상 위 10cm에서 멈춤
  4) [처음 자세로]  : 온 길로 돌아간다.  [힘 풀기]: 팔을 손으로 받친 뒤 누른다

멈추기: Esc 또는 빨간 [정지]. 팔은 힘을 유지한 채 그 자리에 선다. 창이 선택돼 있어야 Esc가 듣는다.
정말 급하면 로봇 전원을 뽑는다 (팔이 떨어지니 받칠 것).

하늘색 원은 로봇이 계산한 고정 집게 끝의 바로 아래 책상 위치다.
"""

import argparse
import importlib.util
import json
import sys
import time
from pathlib import Path

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QImage, QKeySequence, QPen, QPolygonF, QShortcut
from PySide6.QtWidgets import QApplication, QGridLayout, QHBoxLayout, QLineEdit  # noqa: F401 (QApplication은 시험에서 쓴다)

import cv2
import auto_align
import pick
import words
from motion import HOVER, Mover, Planner, PlanError
from table_map import BASE_BOTTOM_MM, MOVED_PX, ROLL_STRAIGHT, TableMap, TipReader, base_corner
from il_common import add_common_cli, load_config
from il_hw import CAMERA_TIMEOUT, _Camera, beep

_spec = importlib.util.spec_from_file_location("find_object", Path(__file__).with_name("01_find_object.py"))
find_object = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(find_object)
fluent = find_object.fluent

STABLE_N, STABLE_PX = 3, 8.0   # 연속 3번, 이 안에서 같은 곳이어야 목표로 쓴다
NEAR_PX = 60                   # 좌표를 맞춘 범위에서 이만큼 벗어나면 정확도 경고
COUNTDOWN = 5                  # 팔이 스스로 움직이기 전에 세는 시간 (초)
AFTER_LOAD = 3                 # 모델을 불러오는 동안 같이 세되, 다 불러온 뒤에도 이만큼은 센다 (초)
GREEN, ORANGE, RED = "success", "caution", "critical"  # 알림 줄의 종류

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

# 받침대 모서리가 화면 너비의 이만큼보다 오른쪽이면 팔이 화면을 벗어나기 쉽다 (0.14, 0.26에서 성공, 0.62에서 실패)
BASE_LEFT = 0.4
FAR_ARM = "\n주의: 받침대가 화면 왼쪽 위에 있지 않아 팔이 화면을 벗어날 수 있습니다. Esc를 누르고 카메라를 화면 오른쪽으로 옮기세요."
NO_NAME = "찾을 물체를 적고 [찾기]를 누르세요."
NO_ARM = "front 카메라에 로봇팔이 안 보입니다. 파란 받침대가 화면 왼쪽 위에 오게 카메라를 옮기세요."


class Window(fluent.Window):
    def __init__(self, cfg, text: str, sim: bool = False, image=None, worker=None, manual: bool | None = None):
        """manual: 02번 결과를 쓴다. None이면 가상 로봇일 때만 (사진에는 움직이는 팔이 없어 스스로 맞출 수 없다)."""
        super().__init__("SO-101 물체 위로 이동", size=(1280, 820))
        self.auto = not (sim if manual is None else manual)
        self.map = None                     # 아직 맞추지 않았으면 None
        self.hull = np.zeros((0, 2), np.float32)
        self.tip_px, self.home = None, None
        self.tracker, self.count_to, self.then = None, None, None  # 맞추는 중 / 세는 중 / 맞춘 뒤 이어서 할 일
        self.resume = None                  # (맞춘 뒤 이어서 할 일, 기다리는 한계 시각)
        self.launched = False
        self.base_ok = self.base_look = 0.0  # 파란 받침대를 마지막으로 본 시각 / 마지막으로 찾아본 시각
        self.base_at = None                 # 받침대 모서리의 화면 위치
        self.no_base = False                # 받침대가 안 보여 좌표 맞추기를 멈췄다
        self.force = False                  # 받침대가 안 보여도 맞춘다
        conf = next(c for c in cfg.cameras if c["name"] == "front")
        self.size_px = (conf["width"], conf["height"])
        self.image, self.cam = image, None
        self.reader = TipReader(cfg, sim, regrip=self.CAN_REGRIP)
        try:
            if self.reader.torque_on():
                raise SystemExit("모터에 이미 힘이 들어가 있습니다. 팔을 받치고 로봇 전원을 껐다 켠 뒤 다시 실행하세요.")
            if not self.auto:
                self.use_map(TableMap.load().refit(self.reader))
                if self.size_px != tuple(self.map.size):
                    raise SystemExit("카메라 해상도가 좌표를 맞출 때와 다릅니다. 02_align_table.py를 다시 하세요.")
            if image is None:
                self.cam = _Camera(conf, sim=False)
                self.cam.start()
            self.planner = Planner(self.reader, self.map.table_z if self.map else BASE_BOTTOM_MM, ROLL_STRAIGHT)
            self.job_planner = self.planner.clone()  # 움직이는 스레드 전용
            self.mover = Mover(self.reader)
        except BaseException:
            if self.cam:
                self.cam.close()
            self.reader.close()
            raise
        self.path = None                    # 계산한 경로
        self.target = None                  # 목표 (화면 픽셀)
        self.history: list = []
        self.last_result = None
        self.note, self.note_color = "", RED

        self.input = QLineEdit(text)
        self.input.returnPressed.connect(self.apply)
        find = fluent.Card("찾을 물체")
        row = QHBoxLayout()
        row.addWidget(self.input, 1)
        row.addWidget(fluent.Button("찾기", "search", clicked=self.apply))
        find.body.addLayout(row)

        self.status = fluent.InfoBar("모델을 불러오는 중...", lines=3)
        self.where = fluent.label(kind="caption", wrap=True)
        info = fluent.Card()
        info.body.addWidget(self.status)
        info.body.addWidget(self.where)

        self.b_plan = fluent.Button("① 위치 계산", "target", size="large", clicked=self.plan)
        self.b_go = fluent.Button("② 이동 시작", "play", size="large", clicked=self.go)
        self.b_back = fluent.Button("처음 자세로", "home", clicked=self.back)
        self.b_free = fluent.Button("힘 풀기", "unlock", clicked=self.free, tip="팔을 손으로 받친 뒤 누르세요")
        self.b_stop = fluent.Button("정지 (Esc)", "stop", kind="danger", size="large", clicked=self.stop)
        self.b_align = fluent.Button("좌표 다시 맞추기", "refresh", clicked=self.align_button,
                                     tip="카메라나 로봇 받침대를 옮긴 뒤 누르세요. 팔이 1분쯤 스스로 움직입니다")
        self.b_align.setVisible(self.auto)
        for b in (self.b_plan, self.b_go, self.b_stop, self.b_back, self.b_free, self.b_align):
            b.setFocusPolicy(Qt.NoFocus)  # Enter·Space로 잘못 눌리지 않게
        acts = fluent.Card("순서")
        acts.body.addWidget(self.b_plan)
        acts.body.addWidget(self.b_go)
        acts.body.addWidget(self.b_align)
        self.acts = acts.body
        low = QGridLayout()
        low.addWidget(self.b_back, 0, 0)
        low.addWidget(self.b_free, 0, 1)
        low.addWidget(fluent.label("힘 풀기 전에 팔을 손으로 받치세요.", "caption", wrap=True), 1, 0, 1, 2)
        acts.body.addLayout(low)

        self.canvas = self.make_canvas()
        self.page.addWidget(fluent.SplitView(self.canvas, [info, acts, find], footer=self.b_stop))
        QShortcut(QKeySequence(Qt.Key_Escape), self, self.stop)

        self.worker = worker or find_object.Worker(self.frame)
        self.apply()
        self.worker.start()
        self.mover.start()
        self.timer = QTimer(self, interval=33, timeout=self.tick)
        self.timer.start()

    CAN_REGRIP = False      # 그리퍼를 다시 재는 버튼이 있는가

    def make_canvas(self):
        return Canvas(self)

    def frame(self):
        if self.image is not None:
            return self.image
        return None if self.cam is None or self.cam.age() > CAMERA_TIMEOUT else self.cam.latest()[0]

    def say(self, text, color=RED):
        self.note, self.note_color = text, color

    # --- 좌표 맞추기 -----------------------------------------------------------
    def use_map(self, m: TableMap):
        self.map = m
        self.hull = cv2.convexHull(np.float32([p["px"] for p in m.points]))[:, 0]

    def look_base(self):
        """1초에 세 번쯤 파란 받침대를 찾아본다."""
        now, f = time.monotonic(), self.frame()
        if f is None or not self.base_ok:
            self.base_ok = now              # 화면이 들어온 때부터 센다
        if f is None or now - self.base_look < 0.3:
            return
        self.base_look = now
        self.base_at = base_corner(f)
        if self.base_at is not None:
            self.base_ok = now

    def base_lost(self) -> bool:
        """로봇 받침대가 1초 넘게 안 보인다. 사진이나 02번 결과를 쓸 때는 따지지 않는다."""
        return self.auto and time.monotonic() - self.base_ok > 1.0

    def align_button(self):
        """받침대가 안 보여 멈춘 뒤 한 번 더 누르면 그대로 한다 (받침대가 파란색이 아닌 로봇)."""
        self.force = self.no_base and self.base_lost()
        self.no_base = False
        self.align(wait=2)

    def align(self, then=None, wait=0):
        """팔을 움직여 좌표를 맞춘다. wait초를 세고 시작하고, 끝나면 then을 부른다."""
        if self.tracker or self.mover.state not in ("off", "hold"):
            return
        if self.mover.grip_hold:
            self.say("물체를 잡고 있어 좌표를 맞출 수 없습니다. [처음 자세로] 보낸 뒤 물체를 받치고 [힘 풀기]를 누르세요.")
            return
        self.path, self.then, self.resume = None, then, None
        if wait:
            self.count_to, self.beeped = time.monotonic() + wait, None
            return
        self.count_to = None
        if self.frame() is None:
            self.say("front 카메라 화면이 없어 좌표를 맞출 수 없습니다.")
            return
        now = self.mover.present.copy()
        try:
            names, found = self.worker.result
            tall = any(d["label"] in pick.ROUND for d in found)      # 캔·컵이 서 있으면 그 위로만 다닌다
            rise, spots = auto_align.poses(self.planner, now, high=tall)
        except PlanError as e:
            self.say(str(e))
            return
        self.set_home(now)
        self.say("")
        self.target = None
        self.worker.names = []  # 맞추는 동안은 물체를 찾지 않는다 (화면을 놓치지 않게)
        last = TableMap.load(auto_align.AUTO_FILE).camera if auto_align.AUTO_FILE.exists() else None
        self.tracker = auto_align.Tracker(self.frame, self.planner.clone(), last.pose if last else None)
        self.mover.on_done = lambda rec, ev, msg: save_log(rec, ev, msg, {"job": "좌표 맞추기", "spots": len(spots)}, self.reader.sim)
        self.began = time.monotonic()
        mv, home, tr = self.mover, self.home, self.tracker
        mv.run_job(now, lambda: auto_align.align_job(mv, rise, spots, home, tr))

    def set_home(self, now):
        if self.mover.state == "off" or self.home is None:
            self.home = now.copy()  # 돌아갈 곳은 힘이 들어가기 전의 자세

    def align_tick(self):
        """화면 갱신 때마다: 켰을 때 시작하기, 세기, 끝났는지 보기."""
        if self.auto and not self.launched and self.frame() is not None:
            self.launched = True
            self.align(wait=COUNTDOWN)
        if self.count_to is not None and self.base_lost() and not self.force:
            self.count_to = self.then = None
            self.apply()
            self.no_base = True
            self.say(NO_ARM + " 고정한 뒤 [좌표 다시 맞추기]를 누르세요.\n"
                     "팔은 움직이지 않았습니다. 받침대가 파란색이 아니면 버튼을 한 번 더 누르세요.")
        if self.no_base and not self.base_lost():
            self.no_base = False
            self.say("로봇팔이 보입니다. 카메라를 고정하고 [좌표 다시 맞추기]를 누르세요.", GREEN)
        if self.count_to is not None and self.worker.error:
            self.count_to = self.then = None
        elif self.count_to is not None and not self.worker.ready:  # 불러오는 동안은 컴퓨터가 바빠 움직이지 않는다
            self.count_to = max(self.count_to, time.monotonic() + AFTER_LOAD)
            self.say("모델을 불러오는 중입니다. 끝나면 팔이 스스로 움직여 좌표를 맞춥니다. 팔 주변을 비우고 비켜 주세요. 취소: Esc", ORANGE)
        elif self.count_to is not None:
            self.worker.names = list(find_object.KINDS)             # 세는 동안 캔·컵이 있는지 본다
            left = int(np.ceil(self.count_to - time.monotonic()))
            if left <= 0:
                self.align(self.then)
            else:
                if left != self.beeped:
                    self.beeped = left
                    beep()
                self.say(f"{left}초 뒤 팔이 스스로 움직여 좌표를 맞춥니다 (1분쯤). 팔 주변에서 손을 떼고 비켜 주세요. 취소: Esc"
                         + (FAR_ARM if self.base_at and self.base_at[0] > BASE_LEFT * self.size_px[0] else ""), ORANGE)
        if self.resume and (self.steady() is not None or time.monotonic() > self.resume[1]):  # 물체를 다시 찾을 때까지 기다렸다가
            then, self.resume = self.resume[0], None
            then()
        tr = self.tracker
        if tr is None or self.mover.state == "move" or time.monotonic() - self.began < 0.5:
            return
        self.tracker, then, self.then = None, self.then, None
        self.force = False
        tr.stop_ev.set()
        self.apply()            # 물체 찾기를 다시 켠다
        if tr.result is None or self.mover.state != "hold":
            self.say(f"좌표를 맞추지 못했습니다. {tr.error or self.mover.message}\n[좌표 다시 맞추기]를 누르면 다시 합니다.")
            return
        cam, err, _ = tr.result
        try:
            m = auto_align.make_map(cam, self.size_px, err, self.planner.roll)
        except auto_align.AlignError as e:
            self.say(str(e))
            return
        m.base_px = base_corner(self.frame()) if self.frame() is not None else None
        m.save(auto_align.AUTO_FILE, keep_old=False)
        self.use_map(m)
        self.say(f"좌표를 맞췄습니다 (예상 오차 약 {max(err, 5):.0f}mm). 이어서 하세요.", GREEN)
        if not m.base_px:
            self.say("좌표를 맞췄습니다. 다만 파란 받침대가 안 보여, 나중에 카메라를 옮겨도 알아채지 못합니다. 옮기면 [좌표 다시 맞추기]를 누르세요.", ORANGE)
        if then:
            self.resume = (then, time.monotonic() + 10)

    def still_aligned(self) -> bool:
        """좌표가 지금 화면과 맞으면 True. 카메라나 받침대가 움직였으면 False이고, 자동이면 다시 맞추기를 시작한다."""
        f = self.frame()
        d = None if f is None or self.map is None else self.map.moved_px(f)
        if self.map is not None and (d <= MOVED_PX if d is not None else not (self.auto and self.map.base_px)):
            return True
        if self.auto:
            self.align(then=self.plan, wait=3)
            return False
        mm = d * self.map.turn_scale()[1]
        self.say(f"좌표를 맞춘 뒤 카메라나 받침대가 약 {mm:.0f}mm 움직였습니다. 이대로 하면 그만큼 빗나갑니다.\n"
                 "창을 닫고 --manual 없이 실행하거나 02_align_table.py로 다시 맞추세요. (팔이 파란 받침대 모서리를 가렸다면 치우고 다시)")
        return False

    # --- 버튼 ----------------------------------------------------------------
    def apply(self):
        self.path = None
        self.history = []
        try:
            names = find_object.to_english(self.input.text())
            if len(names) > 1:
                raise ValueError("물체를 하나만 적어 주세요.")
            self.worker.names = names
            self.say("")
        except ValueError as e:
            self.worker.names = []
            self.say(str(e))

    def no_name(self) -> bool:
        """찾을 물체를 아직 정하지 않았으면 알리고 True."""
        if not self.worker.names:
            self.say(NO_NAME)
        return not self.worker.names

    def refused(self) -> bool:
        """찾기만 할 수 있는 물체면 이유를 알리고 True."""
        if why := next((w for n in self.worker.names if (w := words.why_not(n))), ""):
            self.say(f"이 물체는 찾기만 할 수 있습니다. {why}.")
        return bool(why)

    def steady(self):
        """최근 결과가 안정적이면 물체 중심 픽셀, 아니면 None."""
        h = self.history[-STABLE_N:]
        if len(h) < STABLE_N or any(p is None for p in h):
            return None
        h = np.array(h)
        return None if np.ptp(h, axis=0).max() > STABLE_PX else np.median(h, axis=0)

    def plan(self):
        self.path = None
        if self.mover.state not in ("off", "hold") or self.no_name():
            return
        if not self.still_aligned():
            return
        if self.refused():
            return
        px = self.steady()
        if px is None:
            self.say("물체가 안정적으로 보이지 않습니다. 네모가 물체에 맞게 표시될 때 누르세요.")
            return
        xy, top = self.map.to_robot(px), 0.0
        self.target = tuple(px)
        try:
            found = self.worker.result[1]
            if found and (kind := pick.ROUND.get(found[0]["label"])):  # 키 큰 물체는 윗면 위로
                s = pick.measure_round(self.frame(), found[0]["box"], self.map, kind)
                xy, top, self.target = s.center, s.height, tuple(s.corners.mean(0))
            self.path = self.planner.to_hover(self.mover.present, xy, top)
        except PlanError as e:
            self.say(str(e))
            return
        text = f"목표: 앞 {xy[0]:.0f}, 왼쪽 {xy[1]:.0f}mm, 책상 위 {max(HOVER, top + 30):.0f}mm. 노란 십자가 물체 가운데면 주변을 비우고 [② 이동 시작]"
        far = -cv2.pointPolygonTest(self.hull, (float(px[0]), float(px[1])), True)
        if far > NEAR_PX:
            self.say(text + "\n주의: 좌표를 맞춘 범위 밖이라 더 많이 빗나갈 수 있습니다.", ORANGE)
        else:
            self.say(text, GREEN)

    def go(self):
        if self.path and self.mover.state in ("off", "hold"):
            self.set_home(self.path[0])
            self.mover.move(self.path)
            self.path = None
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

    def stop(self):
        self.mover.stop_now()
        if self.count_to is not None:
            self.count_to = self.then = None
            self.apply()
            self.force = False
            self.say("좌표 맞추기를 취소했습니다. 준비되면 [좌표 다시 맞추기]를 누르세요.", ORANGE)
            return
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
        self.look_base()
        self.align_tick()
        s = self.mover.state
        if self.path is not None and np.abs(self.path[0] - self.mover.present).max() > 40:
            self.path = None
            self.say("계산한 뒤 팔이 움직였습니다. [① 위치 계산]을 다시 누르세요.")
        idle = s in ("off", "hold") and not self.tracker and self.count_to is None
        self.b_plan.setEnabled(idle and self.worker.ready)
        self.b_align.setEnabled(idle and self.worker.ready)
        self.b_go.setEnabled(self.path is not None and idle)
        self.b_back.setEnabled(s == "hold" and idle and self.home is not None)
        self.b_free.setEnabled(s in ("hold", "error") and self.count_to is None)
        self.b_go.set_kind("accent" if self.path is not None else "standard")  # 다음에 누를 것을 강조색으로
        self.b_plan.set_kind("standard" if self.path is not None or s == "move" else "accent")
        tip = self.planner.tip(self.mover.present)
        where = f"고정 집게 끝: 앞 {tip[0]:.0f}, 왼쪽 {tip[1]:.0f}, 책상 위 {tip[2] - self.planner.table_z:.0f}mm"
        if self.worker.error:
            text, color = f"모델 오류: {self.worker.error}", RED
        elif not self.worker.ready and self.count_to is None:
            text, color = "모델을 불러오는 중...", "info"
        elif s == "error":
            text, color = self.mover.message, RED
        elif s == "move":
            text, color = f"{self.mover.phase or '이동 중입니다'}. 이상하면 바로 Esc", ORANGE
        elif s == "off" and idle and self.base_lost() and not self.no_base and (self.map is None or self.map.base_px):
            text, color = NO_ARM + (f"\n{self.note}" if self.note else ""), RED
        elif self.note:
            text, color = self.note, self.note_color
        elif self.mover.message:
            text, color = self.mover.message, GREEN if s == "hold" and ("도착" in self.mover.message or "완료" in self.mover.message) else ORANGE
        elif self.frame() is None:
            text, color = "front 카메라 화면이 없습니다.", RED
        elif not self.worker.names:
            text, color = NO_NAME, "info"
        elif not result[1]:
            text, color = "물체를 찾지 못했습니다. 다른 말로 적거나 위치를 옮겨 보세요.", "info"
        else:
            text, color = "물체를 찾았습니다. [① 위치 계산]을 누르세요.", "info"
        self.status.show_text(text, color)
        self.where.setText(where)
        self.tip_px = self.map.to_pixel(tip[:2]) if self.map else None
        self.canvas.show_frame(self.frame())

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


class Canvas(fluent.ImageView):
    """카메라 화면 위에 찾은 물체, 목표, 집게 위치를 그린다."""

    def __init__(self, win: Window):
        super().__init__()
        self.win = win

    def show_frame(self, f):
        self.set_image(None if f is None else
                       QImage(f.tobytes(), f.shape[1], f.shape[0], 3 * f.shape[1], QImage.Format_RGB888).copy())

    def overlay(self, p, at, k):
        w = self.win
        p.setPen(QPen(QColor(255, 255, 255, 150), 1, Qt.DashLine))
        if len(w.hull):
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
        if w.tip_px:
            p.setPen(QPen(QColor("#00d7ff"), 3))
            p.drawEllipse(at(w.tip_px), 12, 12)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_cli(ap)
    ap.add_argument("--text", default="", help="처음에 찾을 물체 (비우면 창에서 적는다)")
    ap.add_argument("--sim", action="store_true", help="가상 로봇")
    ap.add_argument("--image", help="카메라 대신 쓸 사진 (--sim과 함께)")
    ap.add_argument("--manual", action="store_true", help="자동으로 맞추지 않고 02_align_table.py의 결과를 쓴다")
    args = ap.parse_args()
    if args.image and not args.sim:
        raise SystemExit("--image는 --sim과 함께만 쓸 수 있습니다. 사진을 보고 실제 로봇을 움직이면 위험합니다.")
    image = None
    if args.image:
        from PIL import Image
        image = np.array(Image.open(args.image).convert("RGB"))
    app = fluent.create_app()
    w = Window(load_config(args.config), args.text, args.sim, image, manual=args.manual or args.sim)
    w.show()
    try:
        code = app.exec()
    finally:
        w.cleanup()  # 어떤 이유로 끝나도 모터 힘을 푼다
    sys.exit(code)


if __name__ == "__main__":
    main()
