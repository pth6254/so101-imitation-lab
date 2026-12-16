"""
SO-101 제어 UI (Qt / PySide6 데스크톱 앱)

    python ui_qt.py

기능
  - 포트 선택·연결, 모터 스캔 (ID 1~10 ping)
  - 6축 실시간 위치(raw·각도)·전압·온도·부하, 축별 통신 성공률 (배선·전원 진단)
  - 축별·전체 토크 ON/OFF, 슬라이더와 미세 이동 버튼으로 목표 위치 지정
  - 비상 정지 버튼 (Space / Esc)
  - MuJoCo 3D 미리보기: 실제 팔의 자세를 가상 SO-101로 실시간 표시 (방향 반전, 마우스로 시점 조작)

통신은 so101_controller.Controller의 작업 스레드가 전담하므로 통신이 느려도 화면은 멈추지 않는다.
창을 닫으면 UI에서 켠 축의 토크를 끄고 포트를 닫는다.
"""

from __future__ import annotations

import sys
from pathlib import Path

from PySide6.QtCore import QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QKeySequence, QPainter, QShortcut
from PySide6.QtWidgets import (
    QButtonGroup, QComboBox, QGridLayout, QHBoxLayout, QLabel, QMenu, QPlainTextEdit, QSizePolicy,
    QToolButton, QVBoxLayout, QWidget,
)
from serial.tools import list_ports

from mujoco_view import MujocoView
from so101_common import GRIPPER, JOINTS, JointCalibration, local_calibration_path, normalize
from so101_controller import Controller

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "qt_common"))
import fluent

WIDE = 1080         # 창이 이보다 넓으면 모터와 3D를 나란히, 좁으면 탭으로
CARD_W = 300        # 축 카드 하나의 최소 폭


def rate_color(r) -> QColor:
    return fluent.color("text2" if r is None else "success" if r >= 95 else "caution" if r >= 50 else "critical")


class Dot(QWidget):
    def __init__(self, d=12):
        super().__init__()
        self.setFixedSize(d, d)
        self.color = rate_color(None)

    def set_color(self, c):
        if c != self.color:
            self.color = c
            self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(Qt.NoPen)
        p.setBrush(self.color)
        p.drawEllipse(self.rect().adjusted(1, 1, -1, -1))


class PositionBar(QWidget):
    """0~4095 전체 위에 허용 범위(옅은 강조색), 현재 위치(글자색), 목표(강조색 막대)를 그린다."""

    def __init__(self):
        super().__init__()
        self.setFixedHeight(18)
        self.lo, self.hi, self.pos, self.target = 0, 4095, None, None

    def set_values(self, lo, hi, pos, target):
        v = (lo, hi, pos, target)
        if v != (self.lo, self.hi, self.pos, self.target):
            self.lo, self.hi, self.pos, self.target = v
            self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        x = lambda v: 2 + (w - 4) * v / 4095  # noqa: E731
        track, accent = fluent.color("stroke_low"), fluent.color("accent")
        p.setPen(Qt.NoPen)
        p.setBrush(track)
        p.drawRoundedRect(QRectF(0, h / 2 - 4, w, 8), 4, 4)
        rng = QColor(accent)
        rng.setAlpha(80)
        p.setBrush(rng)
        p.drawRoundedRect(QRectF(x(self.lo), h / 2 - 4, x(self.hi) - x(self.lo), 8), 4, 4)
        if self.target is not None:
            p.setBrush(accent)
            p.drawRoundedRect(QRectF(x(self.target) - 1.5, 0, 3, h), 1.5, 1.5)
        if self.pos is not None:
            p.setBrush(fluent.color("text"))
            p.drawRoundedRect(QRectF(x(self.pos) - 1.5, 1, 3, h - 2), 1.5, 1.5)


class JointCard(fluent.Card):
    def __init__(self, ctrl: Controller, mid: int):
        super().__init__()
        self.ctrl, self.mid, self.state = ctrl, mid, None
        self.dragging = False
        lay = self.body

        head = QHBoxLayout()
        self.dot = Dot()
        self.name = fluent.label(kind="strong")
        self.idtag = fluent.label(kind="caption")
        self.idtag.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)  # 좁으면 이 글자가 먼저 줄어든다
        self.tbtn = fluent.Switch("토크 OFF")
        self.tbtn.clicked.connect(self._toggle)
        head.addWidget(self.dot)
        head.addWidget(self.name)
        head.addWidget(self.idtag, 1)
        head.addWidget(self.tbtn)
        lay.addLayout(head)

        posrow = QHBoxLayout()
        self.raw = fluent.label("–", "title")
        self.deg = fluent.label(kind="caption")
        self.tgt = fluent.label(kind="accent")
        posrow.addWidget(self.raw)
        posrow.addWidget(self.deg, 0, Qt.AlignBottom)
        posrow.addStretch()
        posrow.addWidget(self.tgt, 0, Qt.AlignBottom)
        lay.addLayout(posrow)

        self.bar = PositionBar()
        lay.addWidget(self.bar)

        self.slider = fluent.Slider(0, 4095)
        self.slider.setEnabled(False)
        self.slider.sliderPressed.connect(lambda: setattr(self, "dragging", True))
        self.slider.sliderReleased.connect(self._released)
        self.slider.valueChanged.connect(self._moved)
        lay.addWidget(self.slider)

        nud = QHBoxLayout()
        nud.setSpacing(4)
        self.nudges = []
        for text, d in (("−100", -100), ("−20", -20), ("+20", 20), ("+100", 100), ("가운데", None)):
            b = fluent.Button(text, size="small", clicked=lambda d=d: self._nudge(d))
            nud.addWidget(b)
            self.nudges.append(b)
        nud.addStretch()
        lay.addLayout(nud)
        self.lim = fluent.label(kind="caption")

        stats = QGridLayout()
        self.s = {}
        for col, (key, title) in enumerate((("ok", "통신"), ("v", "전압"), ("t", "온도"), ("l", "부하"))):
            v = fluent.label("–", "strong")
            stats.addWidget(fluent.label(title, "caption"), 0, col)
            stats.addWidget(v, 1, col)
            self.s[key] = v
        lay.addLayout(stats)
        lay.addWidget(self.lim)

    # -- 사용자 입력 --
    def _toggle(self):
        if self.state:
            self.ctrl.submit("torque", id=self.mid, on=not self.state["torque"])

    def _moved(self, v):
        if self.dragging:
            self.ctrl.submit("target", id=self.mid, value=v)

    def _released(self):
        self.dragging = False
        self.ctrl.submit("target", id=self.mid, value=self.slider.value())

    def _nudge(self, d):
        m = self.state
        if not m or not m["torque"]:
            return
        base = m["target"] if m["target"] is not None else m["pos"]
        v = (m["lo"] + m["hi"]) // 2 if d is None else base + d
        self.ctrl.submit("target", id=self.mid, value=v)

    # -- 화면 갱신 --
    @staticmethod
    def _readable(m) -> str:
        """3D 미리보기와 같은 기준: 관절은 범위 가운데 = 0°, 그리퍼는 0~100% (LeRobot과 같음)."""
        c = JointCalibration(id=m["id"], drive_mode=m.get("drive_mode", 0), homing_offset=0,
                             range_min=m["lo"], range_max=m["hi"])
        if m["name"] == GRIPPER:
            return f"{normalize(m['pos'], c, 'range_0_100'):.0f}%"
        deg = normalize(m["pos"], c, "degrees")
        return f"{-deg if c.drive_mode else deg:+.1f}°"

    def update_state(self, m):
        self.state = m
        r = m["ok_rate"]
        self.dot.set_color(rate_color(r))
        self.name.setText(m["name"])
        model = " · STS3215" if m["model"] == 777 else f" · model {m['model']}" if m["model"] else ""
        self.idtag.setText(f"ID {m['id']}{model}")
        self.tbtn.setChecked(m["torque"])
        self.tbtn.setText("토크 ON" if m["torque"] else "토크 OFF")
        fluent.restyle(self, active=bool(m["torque"]))
        pos = m["pos"]
        self.raw.setText(str(pos) if pos is not None else "–")
        self.deg.setText(self._readable(m) if pos is not None else "")
        self.tgt.setText(f"→ 목표 {m['target']}" if m["torque"] and m["target"] is not None else "")
        self.bar.set_values(m["lo"], m["hi"], pos, m["target"] if m["torque"] else None)
        self.slider.blockSignals(True)
        self.slider.setRange(m["lo"], m["hi"])
        self.slider.setEnabled(m["torque"])
        if not self.dragging:
            v = m["target"] if m["target"] is not None else pos if pos is not None else (m["lo"] + m["hi"]) // 2
            self.slider.setValue(v)
        self.slider.blockSignals(False)
        for b in self.nudges:
            b.setEnabled(m["torque"])
        self.lim.setText(f"범위 {m['lo']}~{m['hi']}")
        self.s["ok"].setText("–" if r is None else f"{r}%")
        tone = f"color: {rate_color(r).name()};"
        if self.s["ok"].styleSheet() != tone:
            self.s["ok"].setStyleSheet(tone)
        self.s["v"].setText(f"{m['voltage']:.1f} V" if m["voltage"] is not None else "–")
        self.s["t"].setText(f"{m['temp']} °C" if m["temp"] is not None else "–")
        self.s["l"].setText(str(m["load"]) if m["load"] is not None else "–")


class MainWindow(fluent.Window):
    def __init__(self):
        super().__init__("SO-101 Control", size=(1440, 920))
        self.ctrl = Controller()
        self.cards: dict[int, JointCard] = {}
        self.log_seq = 0
        self.cols, self.wide = 0, None

        # ---- 상단: 상태 + 탭(좁을 때) + 비상 정지. 이 줄은 어떤 크기에서도 항상 보인다 ----
        top = QHBoxLayout()
        self.conn = fluent.label("연결 안 됨", "pill")
        self.hz = fluent.label(kind="caption")
        self.hz.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.estop_btn = fluent.Button("비상 정지 (Space)", "stop", kind="danger", size="large", clicked=self.ctrl.estop)
        top.addWidget(self.conn, 0, Qt.AlignVCenter)
        top.addWidget(self.hz, 1)
        top.addWidget(self.estop_btn)
        self.page.addLayout(top)

        self.tabs = QWidget()
        tabs = QHBoxLayout(self.tabs)
        tabs.setContentsMargins(0, 0, 0, 0)
        self.tab_group = QButtonGroup(self)
        for i, text in enumerate(("모터", "3D 미리보기", "기록")):
            b = fluent.Button(text, kind="tab", checkable=True)
            self.tab_group.addButton(b, i)
            tabs.addWidget(b)
        tabs.addStretch()
        self.tab_group.button(0).setChecked(True)
        self.tab_group.idClicked.connect(lambda *_: self.show_panels())
        self.page.addWidget(self.tabs)

        # ---- 모터: 연결 + 요약 + 축 카드 (길면 이 안에서 넘긴다) ----
        self.motors = fluent.ScrollPanel()
        left = QVBoxLayout(self.motors.body)
        left.setContentsMargins(0, 0, 4, 0)
        left.setSpacing(fluent.GAP)
        left.addWidget(self._build_connection())
        left.addWidget(self._build_summary())
        cards_box = QWidget()
        self.grid = QGridLayout(cards_box)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setSpacing(fluent.GAP)
        left.addWidget(cards_box)
        left.addStretch(1)

        # ---- 3D 미리보기, 기록 ----
        self.preview_panel = self._build_preview_panel()
        self.log_panel = fluent.Card("기록")
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        self.log.setMinimumHeight(60)
        self.log_panel.body.addWidget(self.log)

        self.body = QGridLayout()
        self.body.setSpacing(fluent.GAP)
        self.page.addLayout(self.body, 1)

        for key in ("Space", "Esc"):
            sc = QShortcut(QKeySequence(key), self)
            sc.setContext(Qt.ApplicationShortcut)
            sc.activated.connect(self.ctrl.estop)

        self.load_ports()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(60)
        self.arrange()

    # -- 창 크기에 맞추기 --
    def resizeEvent(self, e):
        super().resizeEvent(e)
        self.arrange()

    def arrange(self):
        wide = self.width() >= WIDE
        if wide != self.wide:
            self.wide = wide
            for w in (self.motors, self.preview_panel, self.log_panel):
                self.body.removeWidget(w)
            if wide:
                self.body.addWidget(self.motors, 0, 0, 2, 1)
                self.body.addWidget(self.preview_panel, 0, 1)
                self.body.addWidget(self.log_panel, 1, 1)
            else:
                for w in (self.motors, self.preview_panel, self.log_panel):
                    self.body.addWidget(w, 0, 0)
            for i, (c, r) in enumerate(((3, 3), (2, 1)) if wide else ((1, 1), (0, 0))):
                self.body.setColumnStretch(i, c)
                self.body.setRowStretch(i, r)
            self.tabs.setVisible(not wide)
            self.show_panels()
        inside = (self.width() - 32 - fluent.GAP) * 3 // 5 if wide else self.width() - 32
        cols = min(3, max(1, (inside - 14 + fluent.GAP) // (CARD_W + fluent.GAP)))
        if cols != self.cols:
            self.cols = cols
            self.place_cards()

    def show_panels(self):
        for i, w in enumerate((self.motors, self.preview_panel, self.log_panel)):
            w.setVisible(self.wide or self.tab_group.checkedId() == i)

    def place_cards(self):
        for card in self.cards.values():
            self.grid.removeWidget(card)
        for i, card in enumerate(self.cards.values()):
            self.grid.addWidget(card, i // self.cols, i % self.cols)
        for c in range(3):
            self.grid.setColumnStretch(c, 1 if c < self.cols else 0)

    # -- 화면 부분 --
    def _build_connection(self) -> QWidget:
        card = fluent.Card("연결")
        self.port, self.calib = fluent.ComboBox(), fluent.ComboBox()
        for w in (self.port, self.calib):  # 긴 이름이 창 폭을 밀지 않게
            w.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
            w.setMinimumContentsLength(18)
            w.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
        refresh = fluent.Button("", "refresh", clicked=self.load_ports, tip="포트·캘리브레이션 목록 새로고침")
        self.connect_btn = fluent.Button("연결", "link", kind="accent", clicked=self.on_connect)
        self.disconnect_btn = fluent.Button("연결 해제", "cancel", clicked=lambda: self.ctrl.submit("disconnect"))
        self.scan_btn = fluent.Button("모터 스캔 (ID 1~10)", "search", clicked=lambda: self.ctrl.submit("scan"))
        self.speed = fluent.SpinBox()
        self.speed.setRange(1, 200)
        self.speed.setValue(20)
        self.speed.setSuffix(" raw/주기")
        self.speed.setToolTip("목표로 이동할 때 한 주기(50Hz)에 움직이는 최대 raw 값. 20 ≈ 88°/초")
        self.speed.valueChanged.connect(lambda x: self.ctrl.submit("settings", max_step=x))
        self.all_on = fluent.Button("전체 토크 ON", clicked=lambda: self.ctrl.submit("torque", id="all", on=True))
        self.all_off = fluent.Button("전체 토크 OFF", clicked=lambda: self.ctrl.submit("torque", id="all", on=False))
        row = fluent.FlowLayout()
        for w in (fluent.field("포트", self.port), fluent.field("캘리브레이션 (범위 제한)", self.calib), refresh,
                  self.connect_btn, self.disconnect_btn, self.scan_btn, fluent.field("이동 속도", self.speed),
                  self.all_on, self.all_off):
            row.addWidget(w)
        card.body.addLayout(row)
        return card

    def _build_summary(self) -> QWidget:
        card = fluent.Card()
        s = QHBoxLayout()
        cnt = QVBoxLayout()
        cnt.setSpacing(0)
        self.count = fluent.label("–", "title")
        cnt.addWidget(self.count)
        cnt.addWidget(fluent.label("인식된 축", "caption"))
        s.addLayout(cnt)
        s.addSpacing(16)
        self.diag = QLabel("포트를 선택하고 연결하세요.")
        self.diag.setWordWrap(True)
        self.diag.setTextFormat(Qt.RichText)
        self.diag.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        s.addWidget(self.diag)
        card.body.addLayout(s)
        return card

    def _build_preview_panel(self) -> QWidget:
        panel = fluent.Card()
        lay = panel.body
        head = fluent.FlowLayout()
        title = fluent.label("3D 미리보기 (MuJoCo)", "strong")
        title.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        title.setMinimumHeight(32)
        head.addWidget(title)
        self.preview_on = fluent.Switch("표시", checked=True)
        self.preview_on.setFixedHeight(32)
        flip_btn = QToolButton()
        flip_btn.setText("방향 반전  ▾")
        flip_btn.setToolTip("실제 팔과 반대로 움직이는 관절을 뒤집는다 (화면 표시만 바뀜, 모터에는 쓰지 않음)")
        flip_btn.setPopupMode(QToolButton.InstantPopup)
        menu = QMenu(flip_btn)
        self.flip_actions = {}
        for name in JOINTS:
            a = menu.addAction(name)
            a.setCheckable(True)
            a.toggled.connect(self._flips_changed)
            self.flip_actions[name] = a
        flip_btn.setMenu(menu)
        reset = fluent.Button("시점 초기화")
        head.addWidget(self.preview_on)
        head.addWidget(flip_btn)
        head.addWidget(reset)
        lay.addLayout(head)
        self.preview = MujocoView()
        reset.clicked.connect(self.preview.reset_view)
        self.preview_on.toggled.connect(self.preview.setVisible)
        lay.addWidget(self.preview, stretch=1)
        note = fluent.label("모터 raw를 LeRobot degrees 기준(범위 가운데 = 0°)으로 변환해 보여 줍니다. "
                            "캘리브레이션을 선택하면 그 범위와 방향을 씁니다.", "caption", wrap=True)
        lay.addWidget(note)
        return panel

    def _flips_changed(self):
        self.preview.set_flips({n for n, a in self.flip_actions.items() if a.isChecked()})

    def load_ports(self):
        cur_p, cur_c = self.port.currentData(), self.calib.currentData()
        self.port.clear()
        for p in list_ports.comports():
            self.port.addItem(f"{p.device}  ·  {p.description}", p.device)
        self.port.addItem("sim  ·  가상 SO-101 (하드웨어 없이 시험)", "sim")
        self.calib.clear()
        self.calib.addItem("사용 안 함 (모터 limit 사용)", None)
        for role in ("follower", "leader"):
            d = local_calibration_path(role, "x").parent
            if d.exists():
                for f in sorted(d.glob("*.json")):
                    self.calib.addItem(f"{role} / {f.stem}", str(f))
        for combo, val in ((self.port, cur_p), (self.calib, cur_c)):
            i = combo.findData(val)
            if i >= 0:
                combo.setCurrentIndex(i)

    def on_connect(self):
        self.ctrl.submit("connect", port=self.port.currentData(), calib=self.calib.currentData())

    def refresh(self):
        s = self.ctrl.snapshot()
        connected = s["connected"]
        self.conn.setText(f"연결됨: {s['port']}" if connected else "연결 안 됨")
        fluent.restyle(self.conn, on=bool(connected))
        busy = f"  ·  처리 중: {s['busy']}" if s.get("busy") else ""
        self.hz.setText((f"{s['loop_hz']} Hz" if connected else "") + busy)
        for w in (self.disconnect_btn, self.scan_btn, self.all_on, self.all_off):
            w.setEnabled(connected)
        self.connect_btn.setEnabled(not connected)
        self.port.setEnabled(not connected)
        self.calib.setEnabled(not connected)

        ids = [m["id"] for m in s["motors"]]
        for mid in list(self.cards):
            if mid not in ids:
                self.cards.pop(mid).deleteLater()
        alive, flaky, dead, measuring = 0, [], [], False
        self.preview.update_motors(s["motors"], connected)
        if len(self.cards) != self.grid.count():  # 빠진 축이 있으면 빈칸 없이 다시 놓는다
            self.place_cards()
        for m in s["motors"]:
            card = self.cards.get(m["id"])
            if card is None:
                card = self.cards[m["id"]] = JointCard(self.ctrl, m["id"])
                self.place_cards()
            card.update_state(m)
            r = m["ok_rate"]
            if r:
                alive += 1
            if m["samples"] < 10:
                measuring = True
            elif r == 0:
                dead.append(m["name"])
            elif r < 95:
                flaky.append(f"{m['name']} {r}%")

        self.count.setText(f"{alive}/{len(ids)}" if connected else "–")
        tone = lambda name: fluent.color(name).name()  # noqa: E731
        if not connected:
            html = f"<span style='color:{tone('text2')}'>포트를 선택하고 연결하세요.</span>"
        elif measuring:
            html = f"<span style='color:{tone('text2')}'>측정 중…</span>"
        elif not dead and not flaky:
            html = f"<b style='color:{tone('success')}'>{len(ids)}개 축이 모두 정상 응답합니다.</b>"
        else:
            html = ""
            if dead:
                html += f"<b style='color:{tone('critical')}'>응답 없음: {', '.join(dead)}</b><br>"
            if flaky:
                html += f"<b style='color:{tone('caution')}'>통신 불안정 (성공률 95% 미만): {', '.join(flaky)}</b><br>"
            html += ("• 모든 축이 함께 불안정 → 보드 점퍼 2개가 B(USB) 위치인지, USB 케이블(허브 없이 직접), 전원 어댑터<br>"
                     "• 특정 축부터 끝까지 불안정 → 그 축 앞의 3핀 케이블 접촉<br>"
                     "• 리더·팔로워를 한 보드에 같이 연결하면 같은 ID가 겹쳐 응답이 깨짐<br>"
                     "• 모터 하나만 연결해 성공률을 보면 원인 범위를 좁힐 수 있음")
        self.diag.setText(html)

        self.log_seq, lines = self.ctrl.logs_since(self.log_seq)
        for line in lines:
            self.log.appendPlainText(line)

    def closeEvent(self, e):
        self.timer.stop()
        self.ctrl.close()
        self.preview.close_renderer()
        super().closeEvent(e)


def main():
    app = fluent.create_app()
    w = MainWindow()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
