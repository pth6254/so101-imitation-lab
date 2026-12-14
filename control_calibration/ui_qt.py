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

from PySide6.QtCore import QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QKeySequence, QPainter, QPalette, QShortcut
from PySide6.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QFrame, QGridLayout, QHBoxLayout, QLabel, QMainWindow, QMenu,
    QPlainTextEdit, QPushButton, QSizePolicy, QSlider, QSpinBox, QSplitter, QToolButton, QVBoxLayout,
    QWidget,
)
from serial.tools import list_ports

from mujoco_view import MujocoView
from so101_common import GRIPPER, JOINTS, JointCalibration, local_calibration_path, normalize
from so101_controller import Controller

OK, WARN, BAD, OFF = QColor("#1f9d55"), QColor("#d98a00"), QColor("#d64545"), QColor("#9aa1ad")
ACCENT = QColor("#2f6fde")


def rate_color(r):
    if r is None:
        return OFF
    return OK if r >= 95 else WARN if r >= 50 else BAD


class Dot(QWidget):
    def __init__(self, d=12):
        super().__init__()
        self.setFixedSize(d, d)
        self.color = OFF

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
    """0~4095 전체 위에 허용 범위(파랑), 현재 위치(검정), 목표(파랑 막대)를 그린다."""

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
        track = self.palette().color(QPalette.Mid)
        track.setAlpha(70)
        p.setPen(Qt.NoPen)
        p.setBrush(track)
        p.drawRoundedRect(QRectF(0, h / 2 - 4, w, 8), 4, 4)
        rng = QColor(ACCENT)
        rng.setAlpha(70)
        p.setBrush(rng)
        p.drawRoundedRect(QRectF(x(self.lo), h / 2 - 4, x(self.hi) - x(self.lo), 8), 4, 4)
        if self.target is not None:
            p.setBrush(ACCENT)
            p.drawRoundedRect(QRectF(x(self.target) - 1.5, 0, 3, h), 1.5, 1.5)
        if self.pos is not None:
            p.setBrush(self.palette().color(QPalette.WindowText))
            p.drawRoundedRect(QRectF(x(self.pos) - 1.5, 1, 3, h - 2), 1.5, 1.5)


class JointCard(QFrame):
    def __init__(self, ctrl: Controller, mid: int):
        super().__init__()
        self.ctrl, self.mid, self.state = ctrl, mid, None
        self.dragging = False
        self.setFrameShape(QFrame.StyledPanel)
        self.setObjectName("card")
        lay = QVBoxLayout(self)
        lay.setSpacing(8)

        head = QHBoxLayout()
        self.dot = Dot()
        self.name = QLabel()
        f = self.name.font()
        f.setBold(True)
        f.setPointSize(f.pointSize() + 1)
        self.name.setFont(f)
        self.idtag = QLabel()
        self.idtag.setObjectName("muted")
        self.tbtn = QPushButton("토크 OFF")
        self.tbtn.setCheckable(True)
        self.tbtn.setObjectName("torque")
        self.tbtn.setFixedWidth(90)
        self.tbtn.clicked.connect(self._toggle)
        head.addWidget(self.dot)
        head.addWidget(self.name)
        head.addWidget(self.idtag)
        head.addStretch()
        head.addWidget(self.tbtn)
        lay.addLayout(head)

        posrow = QHBoxLayout()
        self.raw = QLabel("–")
        rf = QFont(self.raw.font())
        rf.setPointSize(rf.pointSize() + 9)
        rf.setBold(True)
        self.raw.setFont(rf)
        self.deg = QLabel()
        self.deg.setObjectName("muted")
        self.tgt = QLabel()
        self.tgt.setObjectName("accent")
        posrow.addWidget(self.raw)
        posrow.addWidget(self.deg)
        posrow.addStretch()
        posrow.addWidget(self.tgt)
        lay.addLayout(posrow)

        self.bar = PositionBar()
        lay.addWidget(self.bar)

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0, 4095)
        self.slider.setEnabled(False)
        self.slider.sliderPressed.connect(lambda: setattr(self, "dragging", True))
        self.slider.sliderReleased.connect(self._released)
        self.slider.valueChanged.connect(self._moved)
        lay.addWidget(self.slider)

        nud = QHBoxLayout()
        self.nudges = []
        for label, d in (("−100", -100), ("−20", -20), ("+20", 20), ("+100", 100), ("가운데", None)):
            b = QPushButton(label)
            b.setObjectName("small")
            b.clicked.connect(lambda _=False, d=d: self._nudge(d))
            nud.addWidget(b)
            self.nudges.append(b)
        nud.addStretch()
        self.lim = QLabel()
        self.lim.setObjectName("muted")
        nud.addWidget(self.lim)
        lay.addLayout(nud)

        stats = QGridLayout()
        self.s = {}
        for col, (key, title) in enumerate((("ok", "통신"), ("v", "전압"), ("t", "온도"), ("l", "부하"))):
            t = QLabel(title)
            t.setObjectName("muted")
            v = QLabel("–")
            v.setObjectName("stat")
            stats.addWidget(t, 0, col)
            stats.addWidget(v, 1, col)
            self.s[key] = v
        lay.addLayout(stats)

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
        model = f" · model {m['model']}" + (" (STS3215)" if m["model"] == 777 else "") if m["model"] else ""
        self.idtag.setText(f"ID {m['id']}{model}")
        self.tbtn.setChecked(m["torque"])
        self.tbtn.setText("토크 ON" if m["torque"] else "토크 OFF")
        self.setProperty("torque", m["torque"])
        self.style().unpolish(self)
        self.style().polish(self)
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
        self.s["ok"].setStyleSheet(f"color: {rate_color(r).name()};")
        self.s["v"].setText(f"{m['voltage']:.1f} V" if m["voltage"] is not None else "–")
        self.s["t"].setText(f"{m['temp']} °C" if m["temp"] is not None else "–")
        self.s["l"].setText(str(m["load"]) if m["load"] is not None else "–")


class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("SO-101 Control")
        self.resize(1440, 920)
        self.ctrl = Controller()
        self.cards: dict[int, JointCard] = {}
        self.log_seq = 0

        root = QWidget()
        self.setCentralWidget(root)
        v = QVBoxLayout(root)
        v.setContentsMargins(18, 14, 18, 14)
        v.setSpacing(12)

        # ---- 상단: 제목 + 상태 + 비상 정지 ----
        top = QHBoxLayout()
        title = QLabel("SO-101 Control")
        tf = title.font()
        tf.setPointSize(tf.pointSize() + 5)
        tf.setBold(True)
        title.setFont(tf)
        self.conn = QLabel("연결 안 됨")
        self.conn.setObjectName("pill")
        self.hz = QLabel()
        self.hz.setObjectName("muted")
        self.estop_btn = QPushButton("비상 정지  (Space)")
        self.estop_btn.setObjectName("estop")
        self.estop_btn.setMinimumHeight(44)
        self.estop_btn.clicked.connect(self.ctrl.estop)
        top.addWidget(title)
        top.addSpacing(12)
        top.addWidget(self.conn)
        top.addWidget(self.hz)
        top.addStretch()
        top.addWidget(self.estop_btn)
        v.addLayout(top)

        # ---- 연결 바 ----
        bar = QFrame()
        bar.setObjectName("panel")
        b = QHBoxLayout(bar)
        self.port = QComboBox()
        self.port.setMinimumWidth(280)
        self.calib = QComboBox()
        self.calib.setMinimumWidth(230)
        refresh = QPushButton("↻")
        refresh.setToolTip("포트·캘리브레이션 목록 새로고침")
        refresh.setFixedWidth(36)
        refresh.clicked.connect(self.load_ports)
        self.connect_btn = QPushButton("연결")
        self.connect_btn.setObjectName("primary")
        self.connect_btn.clicked.connect(self.on_connect)
        self.disconnect_btn = QPushButton("연결 해제")
        self.disconnect_btn.clicked.connect(lambda: self.ctrl.submit("disconnect"))
        self.scan_btn = QPushButton("모터 스캔 (ID 1~10)")
        self.scan_btn.clicked.connect(lambda: self.ctrl.submit("scan"))
        self.speed = QSpinBox()
        self.speed.setRange(1, 200)
        self.speed.setValue(20)
        self.speed.setSuffix(" raw/주기")
        self.speed.setToolTip("목표로 이동할 때 한 주기(50Hz)에 움직이는 최대 raw 값. 20 ≈ 88°/초")
        self.speed.valueChanged.connect(lambda x: self.ctrl.submit("settings", max_step=x))
        self.all_on = QPushButton("전체 토크 ON")
        self.all_on.clicked.connect(lambda: self.ctrl.submit("torque", id="all", on=True))
        self.all_off = QPushButton("전체 토크 OFF")
        self.all_off.clicked.connect(lambda: self.ctrl.submit("torque", id="all", on=False))
        for w, lab in ((self.port, "포트"), (self.calib, "캘리브레이션 (범위 제한)")):
            col = QVBoxLayout()
            col.setSpacing(2)
            l = QLabel(lab)
            l.setObjectName("muted")
            col.addWidget(l)
            col.addWidget(w)
            b.addLayout(col)
        for w in (refresh, self.connect_btn, self.disconnect_btn, self.scan_btn):
            b.addWidget(w, alignment=Qt.AlignBottom)
        b.addStretch()
        col = QVBoxLayout()
        col.setSpacing(2)
        l = QLabel("이동 속도")
        l.setObjectName("muted")
        col.addWidget(l)
        col.addWidget(self.speed)
        b.addLayout(col)
        b.addWidget(self.all_on, alignment=Qt.AlignBottom)
        b.addWidget(self.all_off, alignment=Qt.AlignBottom)
        v.addWidget(bar)

        # ---- 인식 요약 ----
        summ = QFrame()
        summ.setObjectName("panel")
        s = QHBoxLayout(summ)
        cnt = QVBoxLayout()
        self.count = QLabel("–")
        cf = self.count.font()
        cf.setPointSize(cf.pointSize() + 14)
        cf.setBold(True)
        self.count.setFont(cf)
        lc = QLabel("인식된 축")
        lc.setObjectName("muted")
        cnt.addWidget(self.count)
        cnt.addWidget(lc)
        s.addLayout(cnt)
        s.addSpacing(16)
        self.diag = QLabel("포트를 선택하고 연결하세요.")
        self.diag.setWordWrap(True)
        self.diag.setTextFormat(Qt.RichText)
        self.diag.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        s.addWidget(self.diag)
        v.addWidget(summ)

        # ---- 6축 카드 (왼쪽) + MuJoCo 3D 미리보기 (오른쪽) ----
        split = QSplitter(Qt.Horizontal)
        split.setChildrenCollapsible(False)
        cards_box = QWidget()
        self.grid = QGridLayout(cards_box)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setSpacing(12)
        split.addWidget(cards_box)
        split.addWidget(self._build_preview_panel())
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        split.setSizes([820, 560])
        v.addWidget(split, stretch=1)

        # ---- 로그 ----
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(500)
        self.log.setFixedHeight(130)
        self.log.setObjectName("log")
        v.addWidget(self.log)

        for key in ("Space", "Esc"):
            sc = QShortcut(QKeySequence(key), self)
            sc.setContext(Qt.ApplicationShortcut)
            sc.activated.connect(self.ctrl.estop)

        self.load_ports()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(60)

    def _build_preview_panel(self) -> QWidget:
        panel = QFrame()
        panel.setObjectName("panel")
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(10, 8, 10, 10)
        head = QHBoxLayout()
        t = QLabel("3D 미리보기 (MuJoCo)")
        f = t.font()
        f.setBold(True)
        t.setFont(f)
        head.addWidget(t)
        head.addStretch()
        self.preview_on = QCheckBox("표시")
        self.preview_on.setChecked(True)
        flip_btn = QToolButton()
        flip_btn.setText("방향 반전 ▾")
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
        reset = QPushButton("시점 초기화")
        reset.setObjectName("small")
        head.addWidget(self.preview_on)
        head.addWidget(flip_btn)
        head.addWidget(reset)
        lay.addLayout(head)
        self.preview = MujocoView()
        reset.clicked.connect(self.preview.reset_view)
        self.preview_on.toggled.connect(self.preview.setVisible)
        lay.addWidget(self.preview, stretch=1)
        note = QLabel("모터 raw를 LeRobot degrees 기준(범위 가운데 = 0°)으로 변환해 보여 줍니다. "
                      "캘리브레이션을 선택하면 그 범위와 방향을 씁니다.")
        note.setObjectName("muted")
        note.setWordWrap(True)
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
        self.conn.setProperty("on", connected)
        self.conn.style().unpolish(self.conn)
        self.conn.style().polish(self.conn)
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
        for i, m in enumerate(s["motors"]):
            card = self.cards.get(m["id"])
            if card is None:
                card = self.cards[m["id"]] = JointCard(self.ctrl, m["id"])
                self.grid.addWidget(card, i // 2, i % 2)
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
        if not connected:
            html = "<span style='color:#888'>포트를 선택하고 연결하세요.</span>"
        elif measuring:
            html = "<span style='color:#888'>측정 중…</span>"
        elif not dead and not flaky:
            html = f"<b style='color:{OK.name()}'>{len(ids)}개 축이 모두 정상 응답합니다.</b>"
        else:
            html = ""
            if dead:
                html += f"<b style='color:{BAD.name()}'>응답 없음: {', '.join(dead)}</b><br>"
            if flaky:
                html += f"<b style='color:{WARN.name()}'>통신 불안정 (성공률 95% 미만): {', '.join(flaky)}</b><br>"
            html += ("<span style='color:#888'>"
                     "• 모든 축이 함께 불안정 → 보드 점퍼 2개가 B(USB) 위치인지, USB 케이블(허브 없이 직접), 전원 어댑터<br>"
                     "• 특정 축부터 끝까지 불안정 → 그 축 앞의 3핀 케이블 접촉<br>"
                     "• 리더·팔로워를 한 보드에 같이 연결하면 같은 ID가 겹쳐 응답이 깨짐<br>"
                     "• 모터 하나만 연결해 성공률을 보면 원인 범위를 좁힐 수 있음</span>")
        self.diag.setText(html)

        self.log_seq, lines = self.ctrl.logs_since(self.log_seq)
        for line in lines:
            self.log.appendPlainText(line)

    def closeEvent(self, e):
        self.timer.stop()
        self.ctrl.close()
        self.preview.close_renderer()
        super().closeEvent(e)


STYLE = """
QLabel#muted { color: palette(mid); }
QLabel#accent { color: #2f6fde; font-weight: 600; }
QLabel#stat { font-weight: 600; }
QLabel#pill { padding: 3px 10px; border-radius: 10px; background: rgba(128,128,128,0.18); }
QLabel#pill[on="true"] { background: rgba(31,157,85,0.18); color: #1f9d55; font-weight: 600; }
QFrame#panel, QFrame#card { border: 1px solid rgba(128,128,128,0.35); border-radius: 10px; }
QFrame#card[torque="true"] { border: 2px solid #2f6fde; }
QPushButton { padding: 6px 12px; border-radius: 7px; background: palette(button);
              border: 1px solid rgba(128,128,128,0.45); }
QPushButton:hover:enabled { border-color: #2f6fde; }
QPushButton:disabled { color: rgba(128,128,128,0.6); border-color: rgba(128,128,128,0.2); }
QPushButton#primary { background: #2f6fde; color: white; border: 1px solid #2f6fde; }
QPushButton#primary:disabled { background: rgba(47,111,222,0.35); }
QPushButton#small { padding: 3px 8px; }
QPushButton#torque:checked { background: #2f6fde; color: white; border: 1px solid #2f6fde; }
QPushButton#estop { background: #d64545; color: white; font-weight: 700; font-size: 12pt;
                    padding: 8px 24px; border: 1px solid #b43030; border-radius: 9px; }
QPushButton#estop:pressed { background: #b43030; }
QPlainTextEdit#log { font-family: "Malgun Gothic", "Segoe UI"; font-size: 9pt; }
"""


def main():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setFont(QFont("Malgun Gothic", 10))
    app.setStyleSheet(STYLE)
    w = MainWindow()
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
