"""
Qt용 MuJoCo 3D 미리보기 위젯 (ui_qt.py에 들어감)

  - MuJoCo가 화면 밖(offscreen)에서 그린 이미지를 Qt 위젯에 표시한다.
    → 별도 창이나 OpenGL 위젯 없이 Qt 창 안에 들어가고, Windows에서도 그대로 동작한다.
  - 마우스: 왼쪽 드래그 = 회전, 오른쪽 드래그 = 이동, 휠 = 확대/축소, 더블클릭 = 시점 초기화
  - 자세 변환은 mujoco_arm.raw_to_qpos (07_mujoco_preview.py와 같은 식)
  - 렌더링은 자세나 시점이 바뀌었을 때만, 최대 30fps
  - mujoco가 없거나 그래픽 초기화에 실패하면 안내 문구만 보여 주고 UI의 나머지는 그대로 동작한다.
"""

from __future__ import annotations

import math

from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPainterPath
from PySide6.QtWidgets import QSizePolicy, QWidget

from so101_common import GRIPPER, JOINTS, JointCalibration

RENDER_W, RENDER_H = 800, 600          # 고정 크기로 그리고 위젯에 맞게 늘린다
DEFAULT_CAM = dict(lookat=(0.22, 0.0, 0.12), distance=1.0, azimuth=140.0, elevation=-25.0)


class MujocoView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(220, 160)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setMouseTracking(False)
        self.flips: set[str] = set()
        self.values: dict[str, float] = {}
        self.status = ""
        self.error = None
        self.image: QImage | None = None
        self._dirty = True
        self._drag = None
        self._last_pose = None
        try:
            import mujoco
            from mujoco_arm import DEFAULT_XML, ArmModel, raw_to_qpos
            self.mj = mujoco
            self._raw_to_qpos = raw_to_qpos
            self.arm = ArmModel(DEFAULT_XML, list(JOINTS))
            self.renderer = mujoco.Renderer(self.arm.model, RENDER_H, RENDER_W)
            self.cam = mujoco.MjvCamera()
            self.reset_view()
        except Exception as e:  # ImportError, GL 초기화 실패, 모델 파일 없음 등
            self.arm = None
            self.error = f"3D 미리보기를 사용할 수 없습니다\n{type(e).__name__}: {e}\n\n(uv pip install mujoco)"
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._render_if_dirty)
        self._timer.start(33)

    # ------------------------------------------------------------------ 외부 API
    @property
    def available(self) -> bool:
        return self.arm is not None

    def reset_view(self):
        if not self.available:
            return
        self.cam.lookat[:] = DEFAULT_CAM["lookat"]
        self.cam.distance = DEFAULT_CAM["distance"]
        self.cam.azimuth = DEFAULT_CAM["azimuth"]
        self.cam.elevation = DEFAULT_CAM["elevation"]
        self._dirty = True

    def set_flips(self, flips: set[str]):
        self.flips = set(flips)
        self._last_pose = None  # 다음 update_motors에서 다시 계산
        self._dirty = True

    def update_motors(self, motors: list[dict], connected: bool):
        """controller.snapshot()['motors']를 받아 자세를 갱신한다."""
        if not self.available:
            return
        if not connected:
            pose_key = "disconnected"
            if pose_key == self._last_pose:
                return
            q = {n: 0.0 for n in JOINTS}
            self.values = {}
            self.status = "연결 안 됨 · 0 rad 자세 (= 캘리브레이션 가운데 자세)"
        else:
            pose_key = tuple((m["id"], m["pos"], m["lo"], m["hi"], m.get("drive_mode", 0)) for m in motors)
            if pose_key == self._last_pose:
                return
            q, self.values, missing = {}, {}, []
            for m in motors:
                name = m["name"]
                if name not in self.arm.qadr:
                    continue
                if m["pos"] is None:
                    missing.append(name)
                    continue
                c = JointCalibration(id=m["id"], drive_mode=m.get("drive_mode", 0), homing_offset=0,
                                     range_min=m["lo"], range_max=m["hi"])
                q[name], self.values[name] = self._raw_to_qpos(name, m["pos"], c, self.arm.range[name],
                                                               name in self.flips)
            self.status = "실제 자세" + (f" · 읽기 실패: {', '.join(missing)}" if missing else "")
        self._last_pose = pose_key
        self.arm.set_pose(q)
        self._dirty = True

    # ------------------------------------------------------------------ 렌더링
    def _render_if_dirty(self):
        if not self.available or not self._dirty or not self.isVisible():
            return
        self._dirty = False
        try:
            self.renderer.update_scene(self.arm.data, self.cam)
            rgb = self.renderer.render()
        except Exception as e:
            self.error = f"렌더링 오류: {e}"
            self.arm = None
            self.update()
            return
        h, w, _ = rgb.shape
        self.image = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888).copy()
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHints(QPainter.SmoothPixmapTransform | QPainter.Antialiasing)
        r = self.rect()
        path = QPainterPath()
        path.addRoundedRect(QRectF(r), 6, 6)
        p.setClipPath(path)
        p.fillRect(r, QColor("#1c1c1c"))
        if self.error:
            p.setPen(QColor("#d0d6de"))
            p.drawText(r.adjusted(16, 16, -16, -16), Qt.AlignCenter | Qt.TextWordWrap, self.error)
            return
        if self.image is not None:
            # 위젯 비율에 맞게 가운데를 잘라서 꽉 채운다
            iw, ih = self.image.width(), self.image.height()
            scale = max(r.width() / iw, r.height() / ih)
            sw, sh = r.width() / scale, r.height() / scale
            src = QRectF((iw - sw) / 2, (ih - sh) / 2, sw, sh)
            p.drawImage(QRectF(r), self.image, src)

        # 관절 값 표시
        f = QFont(self.font())
        f.setPixelSize(12)
        p.setFont(f)
        lines = [self.status]
        for n in JOINTS:
            if n in self.values:
                unit = "%" if n == GRIPPER else "°"
                mark = "  ⇄" if n in self.flips else ""
                lines.append(f"{n:<14}{self.values[n]:7.1f}{unit}{mark}")
        fm = p.fontMetrics()
        box_w = max(fm.horizontalAdvance(s) for s in lines) + 16
        box_h = fm.height() * len(lines) + 10
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(0, 0, 0, 120))
        p.drawRoundedRect(QRectF(8, 8, box_w, box_h), 6, 6)
        p.setPen(QColor("#f0f3f6"))
        for i, s in enumerate(lines):
            p.drawText(QPointF(16, 8 + 5 + fm.ascent() + i * fm.height()), s)
        p.setPen(QColor(255, 255, 255, 140))
        hint = "드래그: 회전 · 오른쪽 드래그: 이동 · 휠: 확대 · 더블클릭: 초기화"
        p.drawText(r.adjusted(8, 0, -8, -6), Qt.AlignBottom | Qt.AlignRight | Qt.TextWordWrap, hint)

    # ------------------------------------------------------------------ 마우스로 시점 조작
    def mousePressEvent(self, e):
        self._drag = (e.button(), e.position())

    def mouseReleaseEvent(self, _):
        self._drag = None

    def mouseMoveEvent(self, e):
        if not self._drag or not self.available:
            return
        button, last = self._drag
        d = e.position() - last
        self._drag = (button, e.position())
        if button == Qt.LeftButton:
            self.cam.azimuth -= d.x() * 0.4
            self.cam.elevation = max(-89.0, min(89.0, self.cam.elevation - d.y() * 0.4))
        elif button in (Qt.RightButton, Qt.MiddleButton):
            # 화면 방향으로 lookat 이동
            k = self.cam.distance * 0.0015
            az = math.radians(self.cam.azimuth)
            right = (math.sin(az), -math.cos(az))  # 시선(cos az, sin az, ·) × 위쪽(z)
            self.cam.lookat[0] -= right[0] * d.x() * k
            self.cam.lookat[1] -= right[1] * d.x() * k
            self.cam.lookat[2] += d.y() * k
        self._dirty = True

    def wheelEvent(self, e):
        if not self.available:
            return
        steps = e.angleDelta().y() / 120
        self.cam.distance = max(0.25, min(3.0, self.cam.distance * (0.9 ** steps)))
        self._dirty = True

    def mouseDoubleClickEvent(self, _):
        self.reset_view()

    def close_renderer(self):
        if self.available:
            try:
                self.renderer.close()
            except Exception:
                pass
