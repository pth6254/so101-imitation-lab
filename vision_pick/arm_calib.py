"""
로봇팔 캘리브레이션 창 (05_pick_place.py의 [로봇팔 캘리브레이션]. 팔을 바꾼 것을 알아채면 05번이 스스로 연다).

  1) 같은 팔인지(분해·조립), 다른 팔로 바꿨는지 고른다
  2) 힘이 풀린 팔을 손으로 움직인다: 관절마다 양쪽 끝까지, 집게는 꼭 다물었다가 끝까지 벌린다. 순서와 시작 자세는 상관없다
  3) 손목을 돌려 움직이는 집게가 위쪽에 오게 두고 [저장]
  4) 로봇 전원 어댑터를 뽑았다 다시 꽂으면 알아채고 끝난다 (모터가 바퀴 수를 잘못 세는 것을 막는다)

모터는 스스로 움직이지 않는다. [저장]을 누르기 전에는 모터에도 파일에도 쓰지 않으므로 창을 닫으면 없던 일이 된다.
관절의 0도는 양쪽 끝의 가운데다. 손목 회전만 끝이 없어 사람이 맞춘 자세를 쓴다.
같은 팔이면 로봇 기준값(arm_reference.py)으로 실수를 바로잡고, 다른 팔이면 기준값도 새로 만든다 (이전 값은 backups 폴더에 남는다).
"""

from __future__ import annotations

import importlib.util
import sys

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import QGridLayout, QHBoxLayout

import table_map  # noqa: F401  (먼저 불러와야 아래 경로가 잡힌다)
from arm_reference import DEG, ROLL_SAME, _wrap, load_reference, reference_path, settle
from feetech_bus import FeetechError
from il_common import ROOT
from il_hw import JOINT_NAMES, bus_args
from so101_common import (
    GRIPPER, HALF_TURN, JOINTS, MAX_OFFSET, MAX_RES, JointCalibration, load_calibration, local_calibration_path, open_bus,
    read_motor_calibration, save_calibration, write_calibration,
)
sys.path.insert(0, str(ROOT / "qt_common"))
import fluent

_spec = importlib.util.spec_from_file_location("calibrate", ROOT / "control_calibration" / "04_calibrate.py")
_cal = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_cal)
LIMITS = _cal.EXPECTED_SPAN     # 이 폭을 벗어나면 저장하지 않는다

ROLL = "wrist_roll"
MOVED = [n for n in JOINT_NAMES if n != ROLL]
KOREAN = dict(zip(JOINT_NAMES, ("받침대 회전", "어깨", "팔꿈치", "손목 굽힘", "손목 회전", "집게")))
HOW = {"shoulder_pan": "왼쪽 끝 ↔ 오른쪽 끝", "shoulder_lift": "뒤로 끝까지 ↔ 앞으로 끝까지", "elbow_flex": "완전히 접기 ↔ 완전히 펴기",
       "wrist_flex": "위로 끝까지 ↔ 아래로 끝까지", GRIPPER: "꼭 다물기 ↔ 끝까지 벌리기"}
# 검증한 SO-101 한 대에서 잰 폭 (raw). 같은 설계라 다른 팔도 비슷해야 한다. 이보다 많이 좁으면 끝까지 안 움직인 것이다
USUAL = {"shoulder_pan": 2747, "shoulder_lift": 2542, "elbow_flex": 2238, "wrist_flex": 2387, GRIPPER: 1491}
SHORT = 115                     # 보통보다 이만큼(약 10도) 좁으면 알린다
GRIP_MARGIN = 8                 # 집게가 끝에 계속 눌리지 않게 안쪽으로 줄이는 양 (raw)


class Sweep:
    """손으로 움직이는 동안 관절마다 양쪽 끝을 기억한다. 0↔4095 경계를 넘어도 이어서 센다."""

    def __init__(self, absolute: dict[str, int]):
        self.now = dict(absolute)
        self.lo, self.hi = dict(absolute), dict(absolute)

    def add(self, absolute: dict[str, int]):
        for n, v in absolute.items():
            self.now[n] += _wrap(v - self.now[n])
            self.lo[n], self.hi[n] = min(self.lo[n], self.now[n]), max(self.hi[n], self.now[n])

    def span(self, n) -> int:
        return self.hi[n] - self.lo[n]

    def result(self, ids: dict[str, int]) -> dict[str, JointCalibration]:
        out = {}
        for n in JOINT_NAMES:
            mid = self.now[n] if n == ROLL else (self.lo[n] + self.hi[n]) // 2
            off = max(-MAX_OFFSET, _wrap(mid - HALF_TURN))
            cut = GRIP_MARGIN if n == GRIPPER else 0
            lo, hi = (0, MAX_RES) if n == ROLL else (self.lo[n] - mid + HALF_TURN + cut, self.hi[n] - mid + HALF_TURN - cut)
            out[n] = JointCalibration(ids[n], 0, off, lo, hi)
        return out


class Window(fluent.Window):
    def __init__(self, cfg, why: str = "", sim: bool = False, bus=None, save: bool | None = None):
        """why: 이 창을 스스로 연 이유. save: 파일에 저장할지 (가상 로봇이면 저장하지 않는다)."""
        super().__init__("SO-101 로봇팔 캘리브레이션", size=(820, 720), minimum=(560, 440))
        r = cfg.robot
        self.port, self.sim, self.save = "sim" if sim else r["follower_port"], sim, (not sim) if save is None else save
        self.path = local_calibration_path("follower", r["follower_id"])
        try:
            self.old = load_calibration(self.path) if self.path.exists() else None
        except (ValueError, KeyError, TypeError):
            self.old = None
        self.ref = load_reference(self.path)
        if self.old and any(n not in self.old for n in JOINT_NAMES):
            self.old = None
        self.ids = {n: (self.old[n].id if self.old else JOINTS[n]) for n in JOINT_NAMES}
        self.bus = bus or open_bus(self.port, bus_args())
        self.step = "choose"            # choose → move → power → (닫힘)
        self.done = False               # 끝까지 마쳤는가
        self.new_arm, self.sweep, self.offsets, self.asked = False, None, {}, None
        self.fit, self.was_off, self.errors = None, False, 0

        self.info = fluent.InfoBar("", lines=3)
        self.page.addWidget(self.info)

        self.pick = fluent.Card("어떤 경우인가요?")
        self.b_same = fluent.Button("같은 로봇팔 (분해했다 조립했거나 값이 이상함)", "refresh", size="large", clicked=lambda: self.begin(False))
        self.b_new = fluent.Button("다른 로봇팔로 바꿨음", "refresh", size="large", clicked=lambda: self.begin(True))
        self.b_keep = fluent.Button("바뀐 것 없음: 저장된 값을 모터에 다시 쓰기", "refresh", clicked=self.keep)
        self.b_same.setVisible(bool(self.old and self.ref))
        self.b_keep.setVisible(bool(self.old))
        for b in (self.b_new, self.b_same, self.b_keep):
            self.pick.body.addWidget(b)
        self.page.addWidget(self.pick)

        self.table = fluent.Card("관절마다 양쪽 끝까지 천천히 움직이세요 (순서는 상관없음)")
        grid = QGridLayout()
        grid.setHorizontalSpacing(16)
        grid.setColumnStretch(1, 1)
        self.cells = {}
        for i, n in enumerate(MOVED):
            grid.addWidget(fluent.label(KOREAN[n], "strong"), i, 0)
            grid.addWidget(fluent.label(HOW[n], wrap=True), i, 1)
            self.cells[n] = fluent.label("")
            grid.addWidget(self.cells[n], i, 2)
        self.table.body.addLayout(grid)
        self.table.body.addWidget(fluent.label("마지막에 손목 회전: 집게가 위아래로 벌어지고 움직이는 집게가 위쪽에 오게 돌려 둔 채 [저장]을 누르세요.",
                                               "strong", wrap=True))
        self.remount = fluent.Switch("그리퍼를 떼었다 다시 달았음")
        self.table.body.addWidget(self.remount)
        self.page.addWidget(self.table)

        row = QHBoxLayout()
        self.b_save = fluent.Button("저장", "save", kind="accent", size="large", clicked=self.store)
        self.b_on = fluent.Button("전원을 껐다 켰습니다", "refresh", size="large", clicked=self.check_power)
        self.b_close = fluent.Button("닫기", size="large", clicked=self.close)
        for b in (self.b_save, self.b_on, self.b_close):
            b.setFocusPolicy(Qt.NoFocus)
            row.addWidget(b)
        self.page.addStretch(1)
        self.page.addLayout(row)

        self.say((why + "\n" if why else "") + "팔을 손으로 받친 채 고르세요. 팔의 힘이 풀리고, 모터가 스스로 움직이지는 않습니다.", "caution")
        self.show_step("choose")
        self.timer = QTimer(self, interval=20, timeout=self.tick)
        self.timer.start()

    def say(self, text, level="info"):
        self.info.show_text(text, level)

    def show_step(self, step):
        self.step = step
        self.pick.setVisible(step == "choose")
        self.table.setVisible(step == "move")
        self.b_save.setVisible(step == "move")
        self.b_on.setVisible(step == "power")

    # --- 재기 ----------------------------------------------------------------
    def absolute(self) -> dict[str, int]:
        """기준(offset)과 상관없는 모터 본래 위치."""
        raw = self.bus.sync_read("Present_Position", list(self.ids.values()))
        return {n: (raw[i] + self.offsets[n]) % (MAX_RES + 1) for n, i in self.ids.items()}

    def begin(self, new_arm: bool):
        try:
            if miss := [f"{KOREAN[n]}({i}번)" for n, i in self.ids.items() if not self.bus.ping(i)]:
                self.say(f"응답하지 않는 모터가 있습니다: {', '.join(miss)}. 전원과 케이블을 확인하고 다시 누르세요. "
                         "새 팔이라면 모터 번호가 1~6으로 되어 있어야 합니다 (control_calibration\\02_setup_motors.py).", "critical")
                return
            self.bus.disable_torque(list(self.ids.values()))
            self.offsets = {n: self.bus.read(i, "Homing_Offset") for n, i in self.ids.items()}
            self.sweep = Sweep(self.absolute())
        except Exception as e:  # 통신 오류 또는 USB가 빠짐
            self.say(f"모터와 통신하지 못했습니다. 다시 눌러 보세요. ({e})", "critical")
            return
        self.new_arm, self.asked = new_arm, None
        self.remount.setVisible(not new_arm)
        self.say("힘이 풀렸습니다. 아래 다섯 관절이 모두 OK가 될 때까지 움직이세요.")
        self.show_step("move")

    def state(self, n) -> tuple[str, bool]:
        """(표에 쓸 글, 저장해도 되는 폭인가)"""
        span, (lo, hi) = self.sweep.span(n), LIMITS[n]
        deg = f"{span * DEG:.0f}도"
        if span < lo:
            return f"{deg} · 더 움직이세요 (보통 {USUAL[n] * DEG:.0f}도)", False
        if span > hi:
            return f"{deg} · 너무 넓음. 창을 닫고 다시 하세요", False
        return (f"{deg} · 보통보다 {(USUAL[n] - span) * DEG:.0f}도 좁음", True) if span < USUAL[n] - SHORT else (f"{deg} · OK", True)

    def tick(self):
        if self.step == "move":
            try:
                self.sweep.add(self.absolute())
                self.errors = 0
            except Exception as e:
                self.errors += 1
                if self.errors == 25:
                    self.say(f"모터와 통신이 끊겼습니다. 케이블을 확인하세요. 계속 안 되면 창을 닫고 다시 하세요. ({e})", "critical")
                return
            ok = True
            for n in MOVED:
                text, fine = self.state(n)
                self.cells[n].setText(text)
                ok &= fine
            self.b_save.setEnabled(ok)
        elif self.step == "power":
            self.watch_power()

    # --- 저장 ----------------------------------------------------------------
    def store(self):
        new = self.sweep.result(self.ids)
        warn = [f"{KOREAN[n]}: {self.state(n)[0].split(' · ')[1]}" for n in MOVED if self.sweep.span(n) < USUAL[n] - SHORT]
        if self.new_arm or not self.ref:
            self.fit = new
        else:
            self.fit, _, bad = settle(new, self.ref, self.remount.isChecked())
            if bad:
                names = ", ".join(KOREAN[b.split(":")[0]] for b in bad)
                self.say(f"{names}: 양 끝이 이 로봇의 기준값과 다릅니다. 그 관절을 끝까지 다시 움직이고 [저장]을 누르세요. "
                         "로봇팔을 바꾼 것이면 창을 닫고 [다른 로봇팔로 바꿨음]으로 다시 하세요.", "critical")
                return
            warn = [w for w in warn if w.startswith(KOREAN[GRIPPER])]   # 나머지는 기준값이 바로잡는다
            d = abs(_wrap(new[ROLL].homing_offset - self.ref[ROLL].homing_offset))
            if d > ROLL_SAME and not self.remount.isChecked():
                warn.append(f"손목 회전이 기준과 {d * DEG:.0f}도 다릅니다. 그리퍼를 다시 달았으면 위의 스위치를 켜세요 (아니면 기준값을 씁니다)")
        if warn and self.asked != warn:
            self.asked = warn
            self.say("\n".join(warn) + "\n다시 움직여 보세요. 이대로가 맞으면 [저장]을 한 번 더 누르세요.", "caution")
            return
        self.write()

    def keep(self):
        """팔은 그대로인데 모터의 값만 다를 때: 파일 값을 모터에 쓴다."""
        self.fit = self.old
        self.write(files=False)

    def write(self, files=True):
        try:
            write_calibration(self.bus, self.fit, verify=True)
        except Exception as e:
            self.say(f"모터에 저장하지 못했습니다. 다시 누르세요. 파일은 바꾸지 않았습니다. ({e})", "critical")
            return
        if files and self.save:
            try:
                ref = reference_path(self.path)
                if not self.ref or any(self.fit[n] != self.ref.get(n) for n in JOINT_NAMES if n != GRIPPER):
                    save_calibration(self.fit, ref)
                save_calibration(self.fit, self.path)
            except OSError as e:
                self.say(f"파일에 저장하지 못했습니다. 다시 누르세요. ({e})", "critical")
                return
        if self.sim and self.save is False:
            self.finish()
            return
        self.was_off = False
        self.show_step("power")
        self.timer.setInterval(300)
        self.say("저장했습니다. 마지막으로 팔을 접어 받치고, 로봇 전원 어댑터를 뽑았다가 5초 뒤 다시 꽂으세요 (USB 말고 어댑터). "
                 "다시 켜지면 저절로 넘어갑니다.", "caution")

    # --- 전원 껐다 켜기 -----------------------------------------------------------
    def alive(self) -> bool:
        try:
            if self.bus is None:
                self.bus = open_bus(self.port, bus_args())
            ids = list(self.ids.values())
            return all(self.bus.ping(i) for i in (ids if self.was_off else ids[:1]))
        except (Exception, SystemExit):     # USB까지 빠졌으면 다시 연결될 때까지 새로 연다
            if self.bus is not None:
                try:
                    self.bus.close()
                except Exception:
                    pass
                self.bus = None
            return False

    def watch_power(self):
        on = self.alive()
        if not on and not self.was_off:
            self.was_off = True
            self.say("전원이 꺼졌습니다. 5초 뒤 다시 꽂으세요.", "caution")
        elif on and self.was_off:
            self.check_power()

    def check_power(self):
        try:
            if self.bus is None or read_motor_calibration(self.bus, self.fit) != self.fit:
                raise FeetechError("모터의 값이 저장한 값과 다름")
        except Exception as e:
            self.say(f"모터를 확인하지 못했습니다. 전원과 케이블을 확인하고 [전원을 껐다 켰습니다]를 누르세요. ({e})", "critical")
            return
        self.finish()

    def finish(self):
        self.done = True
        self.close()

    def cleanup(self):
        self.timer.stop()
        if self.bus is not None:
            self.bus.close()
            self.bus = None

    def closeEvent(self, e):
        if self.step == "power" and not self.done:
            print("캘리브레이션은 저장했습니다. 로봇 전원 어댑터를 뽑았다 5초 뒤 다시 꽂은 다음 프로그램을 켜세요.")
        self.cleanup()
        super().closeEvent(e)
