"""
카메라와 로봇의 좌표를 자동으로 맞추기 (04·05번이 사용). 종이도, 손으로 대는 일도 필요 없다.

원리: 팔이 책상 위에서 여러 자세로 조금씩 움직인다. 그동안 화면에서 팔과 함께 움직이는 점들을 따라간다.
      팔이 어떻게 움직였는지는 모터 값으로 알고 있으므로, 점들이 화면에서 그렇게 보이려면 카메라가
      어디에 있어야 하는지 계산할 수 있다. 카메라를 옮겼든 받침대를 옮겼든 똑같이 동작한다.

  Tracker       화면의 점을 따라가다가, 팔이 멈출 때마다 점의 위치와 모터 값을 함께 적어 둔다
  solve_camera  적어 둔 값으로 카메라 위치를 계산하고, 스스로 오차를 추정한다
  poses         따라가기 좋은 자세들 (모두 책상에서 떨어진 높이)
  align_job     Mover가 실행하는 동작 순서

LENS와 ARM_ZERO는 시연 영상 10편(data/so101_snack_pick)을 한꺼번에 풀어서 얻은 값이다.
front 카메라를 다른 제품으로 바꾸거나 팔로워 캘리브레이션을 새로 하면 다시 구해야 한다.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from motion import AXIS_X, CLEAR, GRIP, ROLL, TRAVEL, Planner, PlanError
from table_map import ARM_ZERO, BASE_BOTTOM_MM, HERE, LENS, RAW_PER_DEG, Camera, TableMap

AUTO_FILE = HERE / "calibration" / "auto_map.json"
LINKS = ("shoulder", "upper_arm", "lower_arm", "wrist", "gripper")
USUAL = np.array([2.026, 2.068, -0.269, -110.0, -370.0, 560.0])  # 늘 쓰던 카메라 자리 (계산의 출발점)
MAX_POINTS = 700
MIN_TRACKS = 40        # 쓸 수 있는 점이 이보다 적으면 실패로 본다
SEEN_TRACKS = 10       # 멈춘 자세에서 팔의 점이 이보다 적게 보이면 팔이 화면 밖에 있던 것으로 본다
MAX_ERR_MM = 8.0       # 추정한 오차가 이보다 크면 실패로 본다
JOINT_DEG = 0.3        # 멈췄을 때 모터 값과 실제 관절 각도의 차이 (도, 유격 어림)
WORK = [(130, 60), (130, 120), (130, 180), (190, 60), (190, 120), (190, 180), (250, 60), (250, 120), (250, 180)]


class AlignError(ValueError):
    pass


# --- 화면의 점 따라가기 ------------------------------------------------------------
class Tracker(threading.Thread):
    """새 화면이 올 때마다 점을 따라간다. mark()를 부르면 다음 새 화면에서 위치를 적는다."""

    def __init__(self, get_frame, planner: Planner | None = None, start_cam=None):
        """planner는 이 스레드 전용 복사본, start_cam은 지난번 카메라 위치."""
        super().__init__(daemon=True)
        self.get_frame, self.planner, self.start_cam = get_frame, planner, start_cam
        self.prev, self.live, self.done = None, [], []
        self.raws: list[np.ndarray] = []
        self.shots: list[np.ndarray] = []   # 멈출 때마다의 화면 (흑백)
        self.want, self.after = None, 0
        self.finish, self.stop_ev = threading.Event(), threading.Event()
        self.result, self.error = None, ""

    def run(self):
        last = None
        try:
            while not self.stop_ev.is_set() and not self.finish.is_set():
                f = self.get_frame()
                if f is None or f is last:
                    self.stop_ev.wait(0.004)
                    continue
                last = f
                self.feed(f)
            if self.finish.is_set() and not self.stop_ev.is_set():
                self.result = self.compute()
        except AlignError as e:
            self.error = str(e)
        except Exception as e:  # 이유를 창에 보여준다
            self.error = f"{type(e).__name__}: {e}"

    def compute(self):
        tracks = self.tracks()
        try:
            return solve_camera(link_poses(self.planner, self.raws), tracks, self.start_cam)
        except AlignError as e:
            raise AlignError(why_failed(self.shots, tracks) or str(e)) from None

    def mark(self, raw):
        """팔이 멈춘 지금의 모터 값. 이 뒤에 온 화면부터 적도록 두 장을 건너뛴다."""
        self.after, self.want = 2, np.asarray(raw, float).copy()

    def feed(self, rgb):
        g = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        h, w = g.shape
        if self.prev is not None and self.live:
            p = np.float32([x["p"] for x in self.live]).reshape(-1, 1, 2)
            opt = dict(winSize=(21, 21), maxLevel=3)
            q, s1, _ = cv2.calcOpticalFlowPyrLK(self.prev, g, p, None, **opt)
            r, s2, _ = cv2.calcOpticalFlowPyrLK(g, self.prev, q, None, **opt)  # 거꾸로도 따라가 같은 점인지 확인
            ok = (s1[:, 0] & s2[:, 0]).astype(bool) & (np.linalg.norm(p - r, axis=2)[:, 0] < 0.5)
            keep = []
            for x, o, z in zip(self.live, ok, q[:, 0]):
                if o and 8 < z[0] < w - 8 and 8 < z[1] < h - 8:
                    x["p"] = z
                    keep.append(x)
                else:
                    self.done.append(x)
            self.live = keep
        self.prev = g
        if self.want is not None:
            if self.after > 0:
                self.after -= 1
                return
            k = len(self.raws)
            for x in self.live:
                x["o"].append((k, *x["p"]))
            self.add_points(g, k)
            self.raws.append(self.want)
            self.shots.append(g)
            self.want = None

    def add_points(self, g, k):
        need = MAX_POINTS - len(self.live)
        if need < 20:
            return
        m = np.full(g.shape, 255, np.uint8)
        for x in self.live:
            cv2.circle(m, (int(x["p"][0]), int(x["p"][1])), 6, 0, -1)
        c = cv2.goodFeaturesToTrack(g, need, 0.005, 6, mask=m)
        if c is not None:
            self.live += [{"p": z, "o": [(k, *z)]} for z in c[:, 0]]

    def tracks(self) -> list[np.ndarray]:
        """3번 이상 보였고 화면에서 20픽셀 넘게 움직인 점 (책상처럼 가만히 있는 것은 빠진다)."""
        out = [np.array(x["o"], float) for x in self.done + self.live if len(x["o"]) >= 3]
        out = [x for x in out if np.ptp(x[:, 1:], axis=0).max() > 15]
        out = [x for x in register(self.shots, out) if len(x) >= 3]
        return [x for x in out if np.ptp(x[:, 1:], axis=0).max() > 20]


def why_failed(shots, tracks) -> str:
    """계산에 실패한 진짜 이유를 화면에서 찾는다. 모르면 빈 글."""
    if len(shots) < 2:
        return ""
    if camera_moved(shots):
        return "맞추는 동안 카메라가 움직였습니다. 단단히 고정한 뒤 다시 하세요."
    seen = np.zeros(len(shots), int)
    for t in tracks:
        seen[t[:, 0].astype(int)] += 1
    lost = int((seen < SEEN_TRACKS).sum())
    if lost < len(shots) / 4:
        return ""
    text = f"팔이 front 카메라 화면을 벗어났습니다 (멈춘 {len(shots)}번 중 {lost}번은 거의 안 보임). "
    side = arm_side(shots[0].shape, tracks)
    return text + (f"팔이 화면 {side} 끝에 있습니다. 화면을 보면서 카메라를 {side}쪽으로 옮기고 다시 하세요." if side
                   else "팔이 움직이는 곳이 화면에 다 들어오게 카메라를 옮기고 다시 하세요.")


def arm_side(shape, tracks) -> str:
    """팔의 점들이 화면의 어느 쪽에 몰려 있는가. 가운데면 빈 글."""
    if not tracks:
        return ""
    x, y = np.median(np.concatenate([t[:, 1:] for t in tracks]), axis=0) / (shape[1], shape[0])
    return " ".join(n for n, on in (("왼쪽", x < 0.35), ("오른쪽", x > 0.65), ("위", y < 0.35), ("아래", y > 0.65)) if on)


def camera_moved(shots) -> bool:
    """멈출 때마다의 화면에서 배경이 움직였는가. 카메라가 그대로면 책상 위의 점들은 제자리에 있다."""
    p = cv2.goodFeaturesToTrack(shots[0], 200, 0.02, 8)
    if p is None or len(p) < 20:
        return False                        # 볼 것이 없어 알 수 없다
    for s in shots[1:]:
        q, ok, _ = cv2.calcOpticalFlowPyrLK(shots[0], s, p, None, winSize=(21, 21), maxLevel=3)
        still = (ok[:, 0] == 1) & (np.linalg.norm(q - p, axis=2)[:, 0] < 1.5)
        if still.mean() < 0.25:
            return True
    return False


def register(shots, tracks, half=10, good=0.9):
    """이어서 따라간 점은 조금씩 흘러간다. 처음 보인 모양을 돌리고 늘여(아핀 변환) 직접 맞춰 바로잡는다.
    모양이 달라진 곳에서는 끊고, 거기서부터 새 점으로 본다."""
    g = np.arange(-half, half + 1)
    u, v = [a.ravel().astype(float) for a in np.meshgrid(g, g)]
    win = np.exp(-(u ** 2 + v ** 2) / (2 * (half * 0.6) ** 2))
    win /= win.sum()
    soft = [cv2.GaussianBlur(s, (0, 0), 1.0).astype(np.float32) for s in shots]
    gx = [cv2.Sobel(s, cv2.CV_32F, 1, 0, scale=0.125) for s in soft]
    gy = [cv2.Sobel(s, cv2.CV_32F, 0, 1, scale=0.125) for s in soft]

    def cut(im, a, c):
        x = a[:, 0, :1] * u + a[:, 0, 1:] * v + c[:, :1]
        y = a[:, 1, :1] * u + a[:, 1, 1:] * v + c[:, 1:]
        return cv2.remap(im, x.astype(np.float32), y.astype(np.float32), cv2.INTER_LINEAR).astype(float)

    def norm(p):
        p = p - (p * win).sum(1, keepdims=True)
        sd = np.sqrt((p ** 2 * win).sum(1, keepdims=True))
        return p / np.maximum(sd, 1e-6), sd

    by = {}                                          # 자세 → [(점, 화면 위치)]
    for i, t in enumerate(tracks):
        for k, x, y in t:
            by.setdefault(int(k), []).append((i, x, y))
    tem, aff, cur, out = {}, {}, {}, []
    for k in sorted(by):
        fresh = [(i, x, y) for i, x, y in by[k] if i not in tem]
        old = [(i, x, y) for i, x, y in by[k] if i in tem]
        if old:
            ids = [o[0] for o in old]
            a, c0 = np.array([aff[i] for i in ids]), np.array([o[1:] for o in old])
            c, want = c0.copy(), np.array([tem[i] for i in ids])
            for _ in range(15):
                p, sd = norm(cut(soft[k], a, c))
                dx, dy = cut(gx[k], a, c) / sd, cut(gy[k], a, c) / sd
                j = np.stack([dx * u, dx * v, dy * u, dy * v, dx, dy], -1)
                j -= np.einsum("npc,p->nc", j, win)[:, None]
                h = np.einsum("npc,npd,p->ncd", j, j, win) + np.eye(6) * 1e-3
                d = np.linalg.solve(h, np.einsum("npc,np,p->nc", j, want - p, win)[..., None])[..., 0]
                a = a + np.clip(d[:, :4], -0.1, 0.1).reshape(-1, 2, 2)
                c = c + np.clip(d[:, 4:], -2, 2)
            same = (norm(cut(soft[k], a, c))[0] * want * win).sum(1)   # 1이면 똑같은 모양
            size = np.linalg.det(a)
            ok = (same > good) & (np.linalg.norm(c - c0, axis=1) < 6) & (size > 0.4) & (size < 2.5)
            for n, (i, x, y) in enumerate(old):
                if ok[n]:
                    aff[i] = a[n]
                    cur[i].append((k, *c[n]))
                else:
                    out.append(cur.pop(i))
                    tem.pop(i)
                    fresh.append((i, x, y))
        if fresh:
            t = norm(cut(soft[k], np.tile(np.eye(2), (len(fresh), 1, 1)), np.array([f[1:] for f in fresh])))[0]
            for (i, x, y), p in zip(fresh, t):
                tem[i], aff[i], cur[i] = p, np.eye(2), [(k, x, y)]
    return [np.array(t, float) for t in [*out, *cur.values()]]


# --- 카메라 위치 계산 -----------------------------------------------------------------
@dataclass
class Poses:
    """자세마다 팔 마디의 방향과 위치 (받침대 기준, mm)."""
    rot: np.ndarray  # (자세, 마디, 3, 3)
    pos: np.ndarray  # (자세, 마디, 3)
    axis: np.ndarray    # (자세, 관절, 3) 관절의 회전축 방향. 관절 j는 j번째 마디부터 끝까지를 돌린다
    anchor: np.ndarray  # (자세, 관절, 3) 회전축이 지나는 점


def link_poses(pl: Planner, raws) -> Poses:
    arm = pl.r.arm
    ids = [arm.mj.mj_name2id(arm.model, arm.mj.mjtObj.mjOBJ_BODY, n) for n in LINKS]
    joints = [int(arm.model.body_jntadr[b]) for b in ids]
    rot, pos, axis, anchor = [], [], [], []
    for raw in raws:
        pl.r.tip_of(raw)
        d = arm.data
        r0, p0 = d.site_xmat[pl.r.base].reshape(3, 3).copy(), d.site_xpos[pl.r.base].copy()
        rot.append([r0.T @ d.xmat[b].reshape(3, 3) for b in ids])
        pos.append([r0.T @ (d.xpos[b] - p0) * 1000 for b in ids])
        axis.append(d.xaxis[joints] @ r0)
        anchor.append((d.xanchor[joints] - p0) @ r0 * 1000)
    return Poses(*(np.array(v) for v in (rot, pos, axis, anchor)))


class _Problem:
    """점마다 '어느 마디의 어디에 붙어 있는지'는 모른다. 카메라를 정하면 그 답은 바로 풀리므로 카메라만 찾는다."""

    def __init__(self, poses: Poses, tracks):
        n, m = len(tracks), max(len(t) for t in tracks)
        self.poses = poses
        self.k, self.n, self.w = np.zeros((n, m), int), np.zeros((n, m, 2)), np.zeros((n, m))
        for i, t in enumerate(tracks):
            self.k[i, :len(t)] = t[:, 0]
            self.n[i, :len(t)] = LENS.unproject(t[:, 1:])
            self.w[i, :len(t)] = 1

    def residual(self, cam, link, idx, spots=False):
        """픽셀 오차 (점, 관측, 2). spots면 마디에서 점이 붙은 자리 (점, 3)"""
        k, w, n = self.k[idx], self.w[idx], self.n[idx]
        rc, tc = Rotation.from_rotvec(cam[:3]).as_matrix(), cam[3:]
        a = rc @ self.poses.rot[k, link[:, None]]
        b = self.poses.pos[k, link[:, None]] @ rc.T + tc
        jac = np.stack([a[..., 0, :] - n[..., :1] * a[..., 2, :], a[..., 1, :] - n[..., 1:] * a[..., 2, :]], -2)
        y = np.stack([n[..., 0] * b[..., 2] - b[..., 0], n[..., 1] * b[..., 2] - b[..., 1]], -1)
        lhs = np.einsum("nmij,nmik,nm->njk", jac, jac, w) + np.eye(3) * 1e-3
        x = np.linalg.solve(lhs, np.einsum("nmij,nmi,nm->nj", jac, y, w)[..., None])[..., 0]
        if spots:
            return x
        p = np.einsum("nmij,nj->nmi", a, x) + b
        return (p[..., :2] / np.maximum(p[..., 2:], 50) - n) * LENS.f * w[..., None]

    def assign(self, cam, idx):
        """점마다 가장 잘 맞는 마디와 그때의 오차."""
        e = np.stack([np.sqrt((self.residual(cam, np.full(len(idx), j), idx) ** 2).sum((1, 2)) / self.w[idx].sum(1))
                      for j in range(len(LINKS))], 1)
        return e.argmin(1), e.min(1)

    def fit(self, cam, idx, rounds=10):
        """(카메라, 쓴 점 번호, 오차 중앙값, 정보 행렬)"""
        cam = cam.copy()
        step = np.array([1e-3] * 3 + [1.0] * 3)
        for it in range(rounds):
            link, err = self.assign(cam, idx)
            if it < 3:
                use = err <= np.percentile(err, (90, 80, 70)[it])
            else:
                s = np.sort(err)
                use = err < max(1.0, 2.5 * np.median(s[:max(1, len(s) * 2 // 3)]))
            good, gl = idx[use], link[use]
            sg = (12.0, 8.0, 5.0, 3.0, 2.0)[min(it, 4)]
            lam, cost = 1e-3, None
            for _ in range(8):
                r0 = self.residual(cam, gl, good)
                norm = np.linalg.norm(r0, axis=2)
                w = self.w[good] * np.where(norm < sg, 1, sg / np.maximum(norm, 1e-9))
                loss = lambda n: float((np.where(n < sg, n ** 2 / 2, sg * (n - sg / 2)) * self.w[good]).sum())
                cost = loss(norm)
                jac = np.stack([(self.residual(cam + step * (np.arange(6) == j), gl, good) - r0) / step[j]
                                for j in range(6)], -1)
                info = np.einsum("nmic,nmid,nm->cd", jac, jac, w)
                g = np.einsum("nmic,nmi,nm->c", jac, r0, w)
                for _ in range(6):
                    d = np.linalg.solve(info + np.diag(np.diag(info)) * lam + np.eye(6) * 1e-9, -g)
                    if loss(np.linalg.norm(self.residual(cam + d, gl, good), axis=2)) < cost:
                        cam, lam = cam + d, max(lam / 5, 1e-6)
                        break
                    lam *= 8
                else:
                    break
                if np.abs(d / step).max() < 0.05:
                    break
        return cam, good, float(np.median(err[use]))

    def refine(self, cam, idx, rounds=8):
        """카메라, 점의 자리, 자세마다의 관절 오차(유격·처짐, JOINT_DEG 정도)를 한꺼번에 푼다.
        (카메라, 카메라의 공분산, 픽셀 오차 중앙값)"""
        link, _ = self.assign(cam, idx)
        x = self.residual(cam, link, idx, spots=True)
        i, m = np.nonzero(self.w[idx])                       # 관측 하나가 한 줄
        k, n, l = self.k[idx][i, m], self.n[idx][i, m], link[i]
        ps, rows = self.poses, np.arange(len(i))
        nk, nj, nx = len(ps.rot), len(LINKS), len(idx)
        delta, cx = np.zeros((nk, nj)), 6 + nk * nj
        moves = l[:, None] >= np.arange(nj)                  # 이 관절이 움직이면 이 점도 움직이는가
        rot, eye = ps.rot[k, l], np.eye(3)

        def see(cam, delta, x):
            base = np.einsum("nij,nj->ni", rot, x[i]) + ps.pos[k, l]
            arm = np.cross(ps.axis[k], base[:, None] - ps.anchor[k]) * moves[..., None]   # 관절 오차 1rad에 움직이는 양
            world = base + np.einsum("nj,njc->nc", delta[k], arm)
            rc = Rotation.from_rotvec(cam[:3]).as_matrix()
            q = world @ rc.T + cam[3:]
            return (q[:, :2] / np.maximum(q[:, 2:], 50) - n) * LENS.f, q, rc, arm

        prior = np.full(nk * nj, np.radians(JOINT_DEG))
        lam, last = 1e-4, None
        for it in range(rounds + 1):
            res, q, rc, arm = see(cam, delta, x)
            norm = np.linalg.norm(res, axis=1)
            w = np.where(norm < 2.0, 1, 2.0 / np.maximum(norm, 1e-9))
            z = np.maximum(q[:, 2], 50)
            dq = np.zeros((len(i), 2, 3))
            dq[:, 0, 0] = dq[:, 1, 1] = LENS.f / z
            dq[:, :, 2] = -q[:, :2] / z[:, None] ** 2 * LENS.f
            jac = np.zeros((len(i), 2, cx + 3 * nx))
            turned = q - cam[3:]                             # 카메라 회전은 지금 회전에 작은 회전을 더한 것으로 푼다
            skew = -np.cross(turned[:, None], eye[None])     # d(R p)/dθ 의 열: e_c × p
            jac[:, :, :3] = np.einsum("nab,ncb->nac", dq, skew)
            jac[:, :, 3:6] = dq
            jw = dq @ rc
            jd = np.einsum("nab,njb->naj", jw, arm)
            for j in range(nj):
                jac[rows, :, 6 + k * nj + j] = jd[:, :, j]
            jx = jw @ rot
            for c in range(3):
                jac[rows, :, cx + 3 * i + c] = jx[:, :, c]
            sw = np.sqrt(w)
            a, b = (jac * sw[:, None, None]).reshape(-1, cx + 3 * nx), (res * sw[:, None]).ravel()
            info, g = a.T @ a, a.T @ b
            d = np.arange(6, cx)
            info[d, d] += 1 / prior ** 2
            g[6:cx] += delta.ravel() / prior ** 2
            d = np.arange(cx, cx + 3 * nx)
            info[d, d] += 1e-4
            if it == rounds:
                break
            step = -np.linalg.solve(info + np.diag(np.diag(info)) * lam, g)
            rv = Rotation.from_rotvec(step[:3]) * Rotation.from_rotvec(cam[:3])
            cam = np.r_[rv.as_rotvec(), cam[3:] + step[3:6]]
            delta = delta + step[6:cx].reshape(nk, nj)
            x = x + step[cx:].reshape(nx, 3)
        size = max(1.0, float((w * norm ** 2).sum() + ((delta.ravel() / prior) ** 2).sum()) / max(1, 2 * len(i) - 6 - 3 * nx))
        each = np.sqrt(np.bincount(i, norm ** 2, nx) / np.bincount(i, minlength=nx))
        return cam, np.linalg.inv(info)[:6, :6] * size, float(np.median(norm)), each


def _starts(first):
    """계산의 출발점: 지난번 자리 → 늘 쓰던 자리 → 둘레를 돌아가며."""
    out = [first] if first is not None else []
    out.append(USUAL)
    for height in (560.0, 420.0):
        for deg in range(0, 360, 30):  # 작업하는 곳을 내려다보는 카메라를 화면 방향만 바꿔 가며
            a = np.radians(deg)
            right = np.array([np.cos(a), np.sin(a), 0])
            down = np.array([np.sin(a), -np.cos(a), 0])
            r = np.array([right, down, [0, 0, -1.0]])
            out.append(np.r_[Rotation.from_matrix(r).as_rotvec(), -r @ [190, 130, height]])
    return out


def solve_camera(poses: Poses, tracks, start=None, seed=0) -> tuple[Camera, float, int]:
    """(카메라, 예상 오차 mm, 쓴 점 수). 믿을 수 없으면 AlignError."""
    if len(tracks) < MIN_TRACKS:
        raise AlignError(f"카메라에 팔이 잘 보이지 않습니다 (따라간 점 {len(tracks)}개). "
                         "카메라가 팔이 움직이는 곳을 내려다보게 하고 다시 하세요.")
    pb, rng = _Problem(poses, tracks), np.random.default_rng(seed)
    every = np.arange(len(tracks))
    few = rng.choice(every, min(120, len(every)), replace=False)
    best = None
    for i, s in enumerate(_starts(start)):
        cam, _, err = pb.fit(np.asarray(s, float), few, rounds=5)
        if not _sane(cam):
            continue
        if best is None or err < best[0]:
            best = (err, cam)
        if best[0] < 3.0 and i >= 1:  # 지난번 자리에서 잘 풀렸으면 더 찾지 않는다
            break
    if best is None:
        raise AlignError("카메라 위치를 계산하지 못했습니다. 카메라가 팔과 책상을 위에서 내려다보게 하세요.")
    cam, good, err = pb.fit(best[1], every)
    if len(good) < MIN_TRACKS or err > 6.0 or not _sane(cam):
        raise AlignError("화면의 점과 팔의 움직임이 맞지 않습니다. 맞추는 동안 카메라나 받침대가 흔들리지 않게 하고 다시 하세요.")
    # 도중에 카메라가 움직였으면 그 앞이나 뒤의 점들만 답과 맞는다
    n_stop, fits = len(poses.rot), set(good.tolist())
    share = []
    for part in np.array_split(np.arange(n_stop), 4):
        seen = [i for i in every if np.isin(tracks[i][:, 0], part).sum() >= 2]
        share.append(np.mean([i in fits for i in seen]) if len(seen) >= 5 else np.nan)
    if np.nanmin(share) < 0.4 * np.nanmax(share):
        raise AlignError("맞추는 동안 카메라나 받침대가 움직인 것 같습니다. 고정한 뒤 다시 하세요.")
    for _ in range(3):  # 관절 오차까지 풀고 나면 잘못 따라간 점이 드러난다. 빼고 다시 푼다
        cam, cov, err, each = pb.refine(cam, good)
        keep = good[each < max(0.6, 2 * np.median(each))]
        if len(keep) < MIN_TRACKS:
            break
        good = keep
    cam, cov, err, _ = pb.refine(cam, good)
    out = Camera(cam)
    if not _sane(cam):
        raise AlignError("카메라 위치를 계산하지 못했습니다. 다시 해 보세요.")
    px, jac = out.to_pixel(WORK), []
    for j, d in enumerate(np.diag([1e-4] * 3 + [0.1] * 3)):
        rv = Rotation.from_rotvec(d[:3]) * Rotation.from_rotvec(cam[:3])
        jac.append((Camera(np.r_[rv.as_rotvec(), cam[3:] + d[3:]]).to_robot(px) - WORK) / d[j])
    jac = np.array(jac)                                      # 카메라가 조금 틀리면 책상 위치가 얼마나 틀리는가
    diff = 2 * float(np.sqrt(np.einsum("ipc,ij,jpc->p", jac, cov, jac)).mean())   # 시험에서 실제 오차가 계산값의 2배쯤까지 나왔다
    if not diff <= MAX_ERR_MM:
        raise AlignError(f"계산 결과가 정확하지 않습니다 (예상 오차 {diff:.0f}mm). 다시 해 보세요.")
    return out, diff, len(good)


def _sane(cam) -> bool:
    """카메라가 책상 위쪽에서 작업하는 곳을 보고 있는가."""
    c = Camera(cam)
    return np.isfinite(cam).all() and 150 < c.position()[2] < 1500 and bool((c.depth(WORK) > 100).all())


def make_map(cam: Camera, size, err: float, roll: float) -> TableMap:
    """카메라 위치 → 04·05번이 쓰는 좌표 결과. 점은 팔이 닿고 화면에도 보이는 책상 위의 격자다."""
    xy = np.array([(x, y) for x in range(100, 301, 25) for y in range(-200, 226, 25)
                   if 110 < np.hypot(x - AXIS_X, y) < 290], float)
    px = cam.to_pixel(xy)
    ok = (px > 25).all(1) & (px < np.array(size) - 25).all(1)
    if ok.sum() < 6 or cv2.contourArea(cv2.convexHull(np.float32(px[ok]))) < 0.08 * size[0] * size[1]:
        raise AlignError("화면에 보이는 책상 중 팔이 닿는 곳이 너무 좁습니다. 카메라가 팔 앞쪽을 보게 옮겨 주세요.")
    xy, px = xy[ok], px[ok]
    h, _ = cv2.findHomography(px, xy, 0)
    pts = [{"px": p.tolist(), "tip": [*q.tolist(), BASE_BOTTOM_MM], "raw": [0, 0, 0, 0, roll, 0]} for p, q in zip(px, xy)]
    return TableMap(h, tuple(size), BASE_BOTTOM_MM, [err], 0.0, pts, time.strftime("%Y-%m-%dT%H:%M:%S"),
                    dict(ARM_ZERO), None, cam)


# --- 팔 움직이기 ------------------------------------------------------------------------
# (앞 mm, 왼쪽 mm, 책상 위 높이 mm, 손목 돌리기 도). 높이와 방향이 골고루 달라야 카메라 위치가 정확히 정해진다
SPOTS = [(160, 60, 150, 0), (170, 110, 115, -20), (160, 150, 150, 0), (200, 140, 170, 20), (220, 100, 120, 0),
         (205, 60, 150, -20), (180, 100, 185, 0), (190, 125, 120, 20)]
# 책상에 캔·컵이 서 있을 때: 치지 않게 15cm보다 위에서만 (높이가 덜 달라 정확도는 조금 떨어진다)
HIGH_SPOTS = [(160, 60, 165, 0), (170, 110, 150, -20), (160, 150, 165, 0), (200, 140, 195, 20), (220, 100, 150, 0),
              (205, 60, 170, -20), (180, 100, 210, 0), (190, 125, 150, 20)]
LEG = 11.0             # 멈추는 자세 사이의 간격 (도). 넓으면 점을 놓친다


def poses(pl: Planner, now, high: bool = False) -> tuple[list, list]:
    """(시작 자세에서 들어 올리기, 재는 자세들). 모두 책상과의 간격을 검사한다. 안 되면 PlanError."""
    from pick import lift_path
    rise = lift_path(pl, now)
    out, near = [], rise[-1]
    for x, y, h, turn in HIGH_SPOTS if high else SPOTS:
        try:
            q = pl.ik((x, y), h, near)
        except PlanError:
            continue
        q[ROLL], q[GRIP] = pl.roll + turn * RAW_PER_DEG, now[GRIP]
        try:
            pl.check([near, q], CLEAR)
        except PlanError:
            continue
        out.append(q)
        near = q
    if len(out) < 6:
        raise PlanError("좌표를 맞추는 동작을 만들지 못했습니다. 팔을 접은 자세로 두고 다시 하세요.")
    pl.check([near, rise[-1]], CLEAR)
    stops = out[:1]
    for a, b in zip(out, out[1:]):
        n = int(np.ceil(np.abs(b - a)[:GRIP].max() / RAW_PER_DEG / LEG))
        stops += [a + (b - a) * i / n for i in range(1, n + 1)]
    return rise, stops


def align_job(mv, rise, spots, home, tracker: Tracker):
    """들어 올리기(rise) → 자세마다 멈춰서 재기(spots) → 처음 자세(home)로. 결과는 tracker.result에 남는다."""
    try:
        for q in rise[1:]:
            mv.phase = "좌표 맞추기: 팔을 들어 올리는 중"
            yield from mv.glide(q)
        tracker.start()
        for i, q in enumerate(spots, 1):
            mv.phase = f"좌표 맞추는 중 ({i}/{len(spots)})"
            yield from mv.glide(q)
            yield from mv.wait(0.35)       # 흔들림이 멎을 때까지
            seen = []
            for _ in range(5):
                seen.append(mv.present.copy())
                yield
            tracker.mark(np.mean(seen, axis=0))
            t0 = time.monotonic()
            while tracker.want is not None:
                if time.monotonic() - t0 > 3 or not tracker.is_alive():
                    raise PlanError("카메라 화면이 들어오지 않아 좌표를 맞추지 못했습니다.")
                yield
        mv.phase = "좌표 맞추기: 처음 자세로 돌아가는 중"
        yield from mv.glide(rise[-1])
        yield from mv.glide(home)
        mv.phase = "좌표 맞추기: 계산하는 중"
        tracker.finish.set()               # 계산이 무거워 팔이 멈춘 뒤에 시작한다
        t0 = time.monotonic()
        while tracker.is_alive() and time.monotonic() - t0 < 60:
            yield
        if tracker.result is None:
            return tracker.error or "계산이 끝나지 않았습니다. 다시 해 보세요."
        return "좌표를 맞췄습니다."
    finally:
        tracker.stop_ev.set()
