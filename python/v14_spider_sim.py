"""
СӨЖ №3, 14-нұсқа: DWA және TEB алгоритмдері.
4 дөңгелекті роботтың (ESP32, L298N + 4 x DC мотор, радар: SG90 + VL53L0X, MPU-6050) жергілікті навигациясын модельдеу.

Не модельденеді:
  * 4WD кинематикасы (skid-steer): сол жақтың 2 моторы және оң жақтың 2 моторы бірге басқарылады,
    v_L = v - w*b/2, v_R = v + w*b/2 (b — тиімді жол ені). Шектеу: |v| + |w|*b/2 <= v_max.
  * Радар: алдыңғы SG90 сервосына орнатылған VL53L0X лазер датчигі. Серво -60..+60 градус аралығында
    15 градус қадаммен ары-бері бұрылады (20 Гц), сәуле ені 25 градус, көру 1.2 м, шуы 1 см.
  * Сценарийлер 3 x 2 м негізінде құрылып, робот өлшеміне сай 1.5 есе үлкейтілген (4.5 x 3 м).
  * Глобалды маршрут: белгілі картадағы A* (тек статикалық, картаға енгізілген кедергілер).
  * Жергілікті жоспарлау: DWA және TEB (жеңілдетілген, уақыт аралықтары бар серпімді таспа).
  * 3 сценарий: S1 қойма (статикалық), S2 динамикалық орта, S3 тар өткел.
  * Көрсеткіштер: L, T_m, t_p, d_min, N_c, e_g, R_s, e_tr, eta_L, тегістік.

PyCharm-да іске қосу (Terminal):
    python v14_spider_sim.py                      -> 3 сценарийді модельдеп, анимацияны ашады
    python v14_spider_sim.py --scenario 2         -> анимация 2-сценарийден басталады
    python v14_spider_sim.py --perception ideal   -> сенсорсыз, "бәрін көретін" режим
    python v14_spider_sim.py --batch              -> 10 қайталама сынақ, CSV + PNG графиктер + анимация
    python v14_spider_sim.py --batch --runs 20    -> 20 қайталама сынақ

Нәтижелер скрипт жанындағы results/ папкасына сақталады.
Қажетті кітапханалар: pip install numpy matplotlib
"""
import argparse
import csv
import heapq
import json
import math
import os
import subprocess
import sys
import time
import webbrowser
from pathlib import Path

import numpy as np

# =====================================================================
# 1. ПАРАМЕТРЛЕР (нақты роботтан өлшеген соң осы жерде түзетіледі)
# =====================================================================
ROBOT = dict(
    R=0.14,            # соқтығысу радиусы (шасси 26 x 19 см), м
    b=0.17,            # тиімді жол ені (skid-steer бұрылғанда сырғанайды), м
    vmax=0.25,         # ең жоғары сызықтық жылдамдық, м/с
    vmin=-0.10,        # артқа жүру жылдамдығы, м/с
    wmax=2.0,          # ең жоғары бұрыштық жылдамдық, рад/с
    av=0.40,           # сызықтық үдеу шегі, м/с^2
    aw=3.0,            # бұрыштық үдеу шегі, рад/с^2
    wheel=0.0325,      # дөңгелек радиусы, м
)
SIM = dict(dt=0.1, t_max=120.0, rec_every=2, goal_tol=0.08)
SCALE = 1.5            # сценарийлер 3 x 2 м негізінде, осы есе үлкейтіледі
ARENA = (4.5, 3.0)     # бөлме өлшемі, м

US = dict(             # радар: SG90 + VL53L0X
    radar=dict(x=0.12, y=0.0, span=math.radians(60), step=math.radians(15), per_tick=2),  # алдыңғы орны және сканерлеу
    fov=math.radians(25),   # лазер сәулесінің толық бұрышы
    rmin=0.03, rmax=1.2,    # көру қашықтығы, м
    noise=0.01,             # өлшеу шуы (стандартты ауытқу), м
    rays=5,                 # сәуле ішіндегі сәулелер саны (модельдеу үшін)
    memory=6.0,             # сенсор нүктелерін есте сақтау уақыты, с
    use_range=0.9,          # жергілікті картаға тек осы қашықтықтағы өлшемдер қосылады, м
)
DWA = dict(nv=7, nw=15, horizon=2.0, lookahead=0.6,
           alpha=1.0, beta=0.6, gamma=0.8, delta=1.2, safety=0.03)
TEB = dict(n=12, lookahead=1.3, iters=12, d_safe=0.16, w_obs=0.8, w_smooth=0.35, w_path=0.15,
           step=0.5, k_w=2.5)
ASTAR = dict(res=0.04, inflate=0.03, soft=0.12)

SCENARIOS = {
    1: ("S1 Қойма: статикалық кедергілер", "Сөрелер, жүк жәшіктері және картада жоқ екі кедергі"),
    2: ("S2 Динамикалық орта", "Қозғалып жүрген үш нысан, роботтың жолын кесіп өтеді"),
    3: ("S3 Тар өткел және күрделі қозғалыс", "Ені 34 см екі есік, зигзаг маршрут, картада жоқ кедергі"),
}
ALGS = ("DWA", "TEB")


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# =====================================================================
# 2. ОРТА
# =====================================================================
class World:
    """Кедергілер: тіктөртбұрыштар (сөре, қабырға), шеңберлер (бөшке, жәшік), қозғалмалы нысандар."""

    def __init__(self, sid, jitter=False, rng=None):
        rng = rng or np.random.default_rng(0)
        K = SCALE
        W, H = ARENA[0] / K, ARENA[1] / K
        self.sid = sid
        boxes = [  # (cx, cy, hw, hh, mapped)
            (W / 2, -0.02, W / 2 + 0.04, 0.02, 1), (W / 2, H + 0.02, W / 2 + 0.04, 0.02, 1),
            (-0.02, H / 2, 0.02, H / 2 + 0.04, 1), (W + 0.02, H / 2, 0.02, H / 2 + 0.04, 1),
        ]
        circles = []   # (x, y, r, mapped)
        dyn = []       # (ax, ay, bx, by, speed, r, phase)
        j = 0.05 if jitter else 0.0
        jit = lambda: rng.uniform(-j, j)
        if sid == 1:
            self.start, self.goal = (0.25, 0.25, 0.5), (2.75, 1.75)
            boxes += [(0.90, 1.35, 0.07, 0.65, 1), (1.85, 0.65, 0.07, 0.65, 1), (2.45, 1.20, 0.07, 0.30, 1),
                      (1.30, 0.30, 0.10, 0.10, 1), (2.15, 1.75, 0.08, 0.08, 1),
                      (0.45 + jit(), 1.00 + jit(), 0.07, 0.07, 0)]
            circles += [(1.35 + jit(), 1.00 + jit(), 0.07, 0)]
        elif sid == 2:
            self.start, self.goal = (0.25, 0.25, 0.6), (2.75, 1.75)
            boxes += [(1.00, 1.40, 0.15, 0.15, 1), (2.05, 0.55, 0.15, 0.15, 1)]
            k = 0.2 if jitter else 0.0
            sp = lambda s: s * (1 + rng.uniform(-k, k))
            ph = lambda: rng.uniform(0, 1) if jitter else 0.0
            dyn += [(1.50, 0.15, 1.50, 1.85, sp(0.045), 0.08, (ph() + 0.3) % 1),
                    (0.40, 1.00, 2.60, 1.00, sp(0.04), 0.07, (ph() + 0.5) % 1),
                    (2.30, 1.90, 2.30, 0.95, sp(0.035), 0.08, ph())]
        else:
            self.start, self.goal = (0.30, 1.60, -0.6), (2.70, 0.40)
            boxes += [(1.00, 0.165, 0.04, 0.165, 1), (1.00, 1.335, 0.04, 0.665, 1),
                      (2.00, 0.665, 0.04, 0.665, 1), (2.00, 1.835, 0.04, 0.165, 1),
                      (1.50 + jit(), 1.00 + jit(), 0.07, 0.07, 0)]
            circles += [(0.45, 0.45, 0.10, 1), (2.55, 1.55, 0.10, 1)]
        # 3 x 2 м негізіндегі сценарийді нақты өлшемге келтіру
        self.start = (self.start[0] * K, self.start[1] * K, self.start[2])
        self.goal = (self.goal[0] * K, self.goal[1] * K)
        self.B = np.array([b[:4] for b in boxes], float) * K
        self.Bm = np.array([b[4] for b in boxes], bool)
        self.C = np.array([c[:3] for c in circles], float).reshape(-1, 3) * K
        self.Cm = np.array([c[3] for c in circles], bool)
        self.dyn = [[d[0] * K, d[1] * K, d[2] * K, d[3] * K, d[4] * K * 1.5, d[5] * K, d[6]] for d in dyn]
        self.t = 0.0
        self.D = np.zeros((len(dyn), 5))  # x, y, r, vx, vy
        self._update_dyn()

    def _update_dyn(self):
        for i, (ax, ay, bx, by, sp, r, ph) in enumerate(self.dyn):
            L = math.hypot(bx - ax, by - ay)
            s = (ph * 2 * L + sp * self.t) % (2 * L)           # ары-бері қозғалыс
            fwd = s < L
            u = s / L if fwd else 2 - s / L
            dx, dy = (bx - ax) / L, (by - ay) / L
            sign = 1 if fwd else -1
            self.D[i] = (ax + (bx - ax) * u, ay + (by - ay) * u, r, sign * sp * dx, sign * sp * dy)

    def step(self, dt):
        self.t += dt
        self._update_dyn()

    # --- Таңбалы қашықтық функциясы (SDF): нүктеден ең жақын кедергі бетіне дейін ---
    @staticmethod
    def sdf_boxes(px, py, B):
        if len(B) == 0:
            return np.full(px.shape, 9.0)
        dx = np.abs(px[:, None] - B[:, 0]) - B[:, 2]
        dy = np.abs(py[:, None] - B[:, 1]) - B[:, 3]
        d = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0)
        return d.min(axis=1)

    @staticmethod
    def sdf_circles(px, py, C, t=0.0):
        """C: (n, 5) -> x, y, r, vx, vy. t секундтан кейінгі болжанған орын."""
        if len(C) == 0:
            return np.full(px.shape, 9.0)
        t = np.asarray(t, float)
        if t.ndim:
            t = t.ravel()[:, None]
        cx = C[:, 0] + C[:, 3] * t
        cy = C[:, 1] + C[:, 4] * t
        return (np.hypot(px[:, None] - cx, py[:, None] - cy) - C[:, 2]).min(axis=1)

    def static_circles(self, mapped_only):
        C = self.C if not mapped_only else self.C[self.Cm]
        return np.hstack([C, np.zeros((len(C), 2))]) if len(C) else np.zeros((0, 5))

    def sdf_true(self, px, py):
        """Нақты әлем (сенсорлар көретін): барлық кедергілер, ағымдағы сәтте."""
        px = np.asarray(px, float).ravel(); py = np.asarray(py, float).ravel()
        d = self.sdf_boxes(px, py, self.B)
        d = np.minimum(d, self.sdf_circles(px, py, self.static_circles(False)))
        return np.minimum(d, self.sdf_circles(px, py, self.D))

    def sdf_map(self, px, py):
        """Тек картадағы статикалық кедергілер (глобалды жоспарлауға)."""
        px = np.asarray(px, float).ravel(); py = np.asarray(py, float).ravel()
        d = self.sdf_boxes(px, py, self.B[self.Bm])
        return np.minimum(d, self.sdf_circles(px, py, self.static_circles(True)))


# =====================================================================
# 3. ГЛОБАЛДЫ МАРШРУТ: A* (белгілі карта бойынша)
# =====================================================================
def astar_path(sdf, start, goal):
    """sdf(px, py) -> кедергіге дейінгі қашықтық. Жол табылмаса None қайтарады."""
    W, H = ARENA
    res = ASTAR["res"]
    nx, ny = int(round(W / res)), int(round(H / res))
    gx, gy = np.meshgrid((np.arange(nx) + 0.5) * res, (np.arange(ny) + 0.5) * res, indexing="ij")
    d = np.asarray(sdf(gx.ravel(), gy.ravel())).reshape(nx, ny)
    occ = d < ROBOT["R"] + ASTAR["inflate"]
    occ &= ~((np.hypot(gx - start[0], gy - start[1]) < 0.15) & (d > 0))   # робот тұрған аймақ
    penalty = np.clip((ROBOT["R"] + ASTAR["soft"] - d) / ASTAR["soft"], 0, 1) * 3.0
    cell = lambda p: (min(nx - 1, max(0, int(p[0] / res))), min(ny - 1, max(0, int(p[1] / res))))
    s, g = cell(start), cell(goal)
    occ[g] = False
    h = lambda c: math.hypot(c[0] - g[0], c[1] - g[1])
    openq = [(h(s), 0.0, s)]
    came, cost = {s: None}, {s: 0.0}
    moves = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
             (1, 1, 1.414), (1, -1, 1.414), (-1, 1, 1.414), (-1, -1, 1.414)]
    found = False
    while openq:
        _, c0, cur = heapq.heappop(openq)
        if cur == g:
            found = True
            break
        if c0 > cost[cur]:
            continue
        for dx, dy, w in moves:
            n = (cur[0] + dx, cur[1] + dy)
            if not (0 <= n[0] < nx and 0 <= n[1] < ny) or occ[n]:
                continue
            nc = cost[cur] + w * (1 + penalty[n])
            if nc < cost.get(n, 1e18):
                cost[n] = nc; came[n] = cur
                heapq.heappush(openq, (nc + h(n), nc, n))
    if not found:
        return None
    path, c = [], g
    while c is not None:
        path.append(((c[0] + 0.5) * res, (c[1] + 0.5) * res)); c = came[c]
    path = np.array(path[::-1])
    if len(path) < 2:
        path = np.array([start[:2], goal])
    path[0], path[-1] = start[:2], goal
    for _ in range(25):  # тегістеу
        path[1:-1] = 0.5 * path[1:-1] + 0.25 * (path[:-2] + path[2:])
    return resample(path, 0.03)


def resample(P, step):
    seg = np.hypot(*np.diff(P, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    if s[-1] < 1e-9:
        return P[:1].copy()
    q = np.linspace(0, s[-1], max(2, int(s[-1] / step) + 1))
    return np.column_stack([np.interp(q, s, P[:, 0]), np.interp(q, s, P[:, 1])])


# =====================================================================
# 4. ҚАБЫЛДАУ: HC-SR04 және жергілікті кедергілер моделі
# =====================================================================
class Perception:
    """
    'sensor' режимі: робот картадағы статикалық кедергілерді біледі, ал картада жоқ және
    қозғалмалы нысандарды тек радар (HC-SR04) арқылы көреді (нүктелер жады).
    'ideal' режимі: робот барлық кедергілерді және олардың жылдамдығын біледі.
    """

    def __init__(self, world, mode, rng, noise):
        self.w, self.mode, self.rng, self.noise = world, mode, rng, noise
        self.pts = np.zeros((0, 3))           # x, y, уақыт
        self.Bmap = world.B[world.Bm]
        self.Cmap = world.static_circles(True)

    def raycast(self, ox, oy, ang):
        n = US["rays"]
        a = ang + np.linspace(-US["fov"] / 2, US["fov"] / 2, n)
        c, s = np.cos(a), np.sin(a)
        d = np.full(n, US["rmin"])
        active = np.ones(n, bool)
        for _ in range(60):                    # sphere tracing
            if not active.any():
                break
            sd = self.w.sdf_true(ox + c * d, oy + s * d)
            hit = sd < 0.002
            active &= ~hit
            d = np.where(active, d + np.maximum(sd, 0.003), d)
            active &= d < US["rmax"]
        return float(d.min())

    def sense(self, robot, ma, t):
        mx, my = US["radar"]["x"], US["radar"]["y"]
        c, s = math.cos(robot.th), math.sin(robot.th)
        ox, oy = robot.x + c * mx - s * my, robot.y + s * mx + c * my
        ang = robot.th + ma
        r = self.raycast(ox, oy, ang)
        if self.noise:
            r += self.rng.normal(0, US["noise"])
        # Бос кеңістікті тазарту: конус ішінде өлшенген қашықтықтан жақын тұрған ескі нүктелер өшіріледі
        if len(self.pts):
            dx, dy = self.pts[:, 0] - ox, self.pts[:, 1] - oy
            inside = (np.abs(wrap(np.arctan2(dy, dx) - ang)) < US["fov"] / 4) & (np.hypot(dx, dy) < r - 0.08)
            self.pts = self.pts[~inside]
        self.pts = self.pts[self.pts[:, 2] > t - US["memory"]][-300:]
        if r >= US["rmax"] - 1e-3:
            return US["rmax"], []
        if r > US["use_range"]:
            return r, []
        # Эхоны картадағы кедергі түсіндіре ме? Конустың кез келген сәулесі r қашықтықта картадағы бетке тисе - белгілі кедергі
        ra = ang + np.linspace(-US["fov"] / 2, US["fov"] / 2, US["rays"])
        qx, qy = ox + r * np.cos(ra), oy + r * np.sin(ra)
        if (np.minimum(World.sdf_boxes(qx, qy, self.Bmap), World.sdf_circles(qx, qy, self.Cmap)) < 0.04).any():
            return r, []
        # Ультрадыбыс бағытты дәл білмейді: өлшенген қашықтықта конус доғасына 3 нүкте қоямыз
        arc = ang + np.array([-0.33, 0.0, 0.33]) * US["fov"] / 2
        px, py = ox + r * np.cos(arc), oy + r * np.sin(arc)
        # Картада бар кедергіге сәйкес келетін нүктелерді алып тастаймыз (ол бұрыннан белгілі)
        dm = np.minimum(World.sdf_boxes(px, py, self.Bmap), World.sdf_circles(px, py, self.Cmap))
        keep = dm > 0.12
        new = np.column_stack([px[keep], py[keep], np.full(keep.sum(), t)])
        if len(new):
            self.pts = np.vstack([self.pts, new])[-300:]
        return r, new[:, :2].tolist()

    def sdf(self, px, py, t=0.0):
        """Жоспарлаушыға арналған кедергі өрісі (t - болжау уақыты)."""
        shape = np.shape(px)
        px = np.asarray(px, float).ravel(); py = np.asarray(py, float).ravel()
        if np.ndim(t):
            t = np.broadcast_to(np.asarray(t, float), shape).ravel()
        d = np.minimum(World.sdf_boxes(px, py, self.Bmap), World.sdf_circles(px, py, self.Cmap))
        if self.mode == "ideal":
            w = self.w
            d = np.minimum(d, World.sdf_boxes(px, py, w.B[~w.Bm]))
            d = np.minimum(d, World.sdf_circles(px, py, w.static_circles(False)[~w.Cm]))
            d = np.minimum(d, World.sdf_circles(px, py, w.D, t))
        elif len(self.pts):
            P = np.hstack([self.pts[:, :2], np.full((len(self.pts), 1), 0.015), np.zeros((len(self.pts), 2))])
            d = np.minimum(d, World.sdf_circles(px, py, P))
        return d.reshape(shape)

    def sdf_static(self, px, py):
        """Глобалды қайта жоспарлауға: қозғалмалы нысандарсыз."""
        px = np.asarray(px, float).ravel(); py = np.asarray(py, float).ravel()
        d = np.minimum(World.sdf_boxes(px, py, self.Bmap), World.sdf_circles(px, py, self.Cmap))
        if self.mode == "ideal":
            w = self.w
            d = np.minimum(d, World.sdf_boxes(px, py, w.B[~w.Bm]))
            d = np.minimum(d, World.sdf_circles(px, py, w.static_circles(False)[~w.Cm]))
        elif len(self.pts):
            Q = self.confirmed()
            if len(Q):
                P = np.hstack([Q, np.full((len(Q), 1), 0.015), np.zeros((len(Q), 2))])
                d = np.minimum(d, World.sdf_circles(px, py, P))
        return d

    def confirmed(self):
        """Расталған нүктелер: сол жерден әртүрлі уақытта кемінде екі рет эхо келген (жалған эхоны сүзу)."""
        p = self.pts
        if len(p) < 2:
            return np.zeros((0, 2))
        near = np.hypot(p[:, None, 0] - p[None, :, 0], p[:, None, 1] - p[None, :, 1]) < 0.05
        later = np.abs(p[:, None, 2] - p[None, :, 2]) > 0.25
        return p[(near & later).any(axis=1), :2]


# =====================================================================
# 5. ПАУК-РОБОТ және ЖЕРГІЛІКТІ ЖОСПАРЛАУШЫЛАР
# =====================================================================
def radar_seq():
    """Радардың сканерлеу реті: -span ... +span ... (ары-бері)."""
    R = US["radar"]
    n = max(1, round(R["span"] / R["step"]))
    a = [i * R["span"] / n for i in range(-n, n + 1)]
    return a + a[-2:0:-1]


def leg_limit(v, w):
    """Дөңгелек шегі: жылдамырақ жақтың дөңгелегі vmax-тан аспауы керек."""
    s = abs(v) + abs(w) * ROBOT["b"] / 2
    if s > ROBOT["vmax"]:
        k = ROBOT["vmax"] / s
        v, w = v * k, w * k
    return v, w


def strides(v, w):
    """(v, w) -> сол және оң жақ дөңгелектердің жылдамдығы, vmax-тан пайызбен (main.py: L298N PWM)."""
    return 100 * (v - w * ROBOT["b"] / 2) / ROBOT["vmax"], 100 * (v + w * ROBOT["b"] / 2) / ROBOT["vmax"]


class Spider:
    def __init__(self, alg, world, path, mode, rng, noise):
        self.alg, self.w = alg, world
        self.rng, self.noise = rng, noise
        self.x, self.y, self.th = world.start
        self.v = self.wz = 0.0
        self.phL = self.phR = 0.0
        self.rk = 0
        self.per = Perception(world, mode, rng, noise)
        self.path = path if mode == "sensor" else (astar_path(self.per.sdf_static, world.start, world.goal)
                                                   if path is not None else None)
        if self.path is None:
            self.path = path
        self.pidx = 0
        self.last_replan = -9.0
        self.prog_idx, self.prog_t = 0, 0.0
        self.rotating = False
        self.recover_until = -1.0
        self.recoveries = 0
        self.safety_count = 0
        self.replans = 0
        self.new_path = False
        self.band = None
        self.t_band = None
        self.us = [US["rmax"]]
        self.seq = radar_seq()
        self.ra = 0.0
        self.hits = []
        self.viz = {}
        self.L = self.T = self.tp = 0.0
        self.k = self.nc = 0
        self.dmin, self.clear = 9.0, 9.0
        self.etr_sum = 0.0
        self.smooth = 0.0
        self.in_col = self.done = self.ok = False
        self.log = []   # (t, v, w, clearance)

    # --- глобалды маршрутты қайта жоспарлау (жолды картада жоқ кедергі жапса) ---
    def maybe_replan(self):
        if self.T - self.last_replan < 2.0:
            return
        if self.pidx > self.prog_idx + 3:
            self.prog_idx, self.prog_t = self.pidx, self.T
        ahead = self.path[self.pidx:self.pidx + 20]          # алдағы ~0.6 м
        blocked = len(ahead) > 1 and (self.per.sdf_static(ahead[:, 0], ahead[:, 1]) < ROBOT["R"]).any()
        stuck = self.T - self.prog_t > 6.0                    # 6 с бойы маршрут бойымен алға жылжымады
        if stuck:
            self.recover_until = self.T + 1.5                 # қалпына келу: 1.5 с артқа шегіну
            self.recoveries += 1
        if blocked or stuck:
            self.last_replan = self.T
            p = astar_path(self.per.sdf_static, (self.x, self.y), self.w.goal)
            if p is not None:
                self.path, self.pidx, self.band, self.t_band = p, 0, None, None
                self.prog_idx, self.prog_t = 0, self.T
                self.replans += 1
                self.new_path = True

    # --- маршрут бойынша алдыңғы нүкте ---
    def lookahead(self, dist):
        P = self.path
        lo, hi = self.pidx, min(len(P), self.pidx + 40)
        d = np.hypot(P[lo:hi, 0] - self.x, P[lo:hi, 1] - self.y)
        self.pidx = lo + int(np.argmin(d))
        j = min(len(P) - 1, self.pidx + int(dist / 0.03))
        return P[j], j

    # --- DWA ---
    def plan_dwa(self):
        dt, R, b = SIM["dt"], ROBOT["R"], ROBOT["b"]
        H = int(DWA["horizon"] / dt)
        vs = np.linspace(max(ROBOT["vmin"], self.v - ROBOT["av"] * dt), min(ROBOT["vmax"], self.v + ROBOT["av"] * dt), DWA["nv"])
        ws = np.linspace(max(-ROBOT["wmax"], self.wz - ROBOT["aw"] * dt), min(ROBOT["wmax"], self.wz + ROBOT["aw"] * dt), DWA["nw"])
        V, Wz = [a.ravel() for a in np.meshgrid(vs, ws)]
        feas = np.abs(V) + np.abs(Wz) * b / 2 <= ROBOT["vmax"] + 1e-9
        x = np.full(V.shape, self.x); y = np.full(V.shape, self.y); th = np.full(V.shape, self.th)
        clear = np.full(V.shape, 9.0)
        xs, ys = [], []
        for k in range(1, H + 1):
            th = th + Wz * dt
            x = x + V * np.cos(th) * dt; y = y + V * np.sin(th) * dt
            clear = np.minimum(clear, self.per.sdf(x, y, k * dt) - R)
            xs.append(x); ys.append(y)
        g, j = self.lookahead(DWA["lookahead"])
        gd = math.hypot(self.w.goal[0] - self.x, self.w.goal[1] - self.y)
        heading = (np.pi - np.abs(wrap(np.arctan2(g[1] - y, g[0] - x) - th))) / np.pi
        seg = self.path[self.pidx:min(len(self.path), self.pidx + 60)]
        pdist = np.hypot(x[:, None] - seg[:, 0], y[:, None] - seg[:, 1]).min(axis=1)
        vcap = min(ROBOT["vmax"], math.sqrt(2 * ROBOT["av"] * gd) + 0.005)
        adm = feas & (clear > DWA["safety"]) & (V <= np.sqrt(2 * np.maximum(clear, 0) * ROBOT["av"]) + 1e-6) & (V <= vcap)
        score = (DWA["alpha"] * heading + DWA["beta"] * np.minimum(clear, 0.3) / 0.3
                 + DWA["gamma"] * V / ROBOT["vmax"] - DWA["delta"] * np.minimum(pdist, 0.3) / 0.3)
        score[~adm] = -np.inf
        X, Y = np.array(xs), np.array(ys)  # (H, n)
        sel = np.linspace(0, len(V) - 1, 21).astype(int)
        fan = [[int(adm[i])] + np.round(np.column_stack([X[::4, i], Y[::4, i]]).ravel(), 3).tolist() for i in sel]
        if not adm.any():   # қалпына келу: орнында бұрылу
            e = wrap(math.atan2(g[1] - self.y, g[0] - self.x) - self.th)
            self.viz = dict(fan=fan, best=[])
            return 0.0, math.copysign(ROBOT["wmax"] * 0.5, e)
        i = int(np.argmax(score))
        self.viz = dict(fan=fan, best=np.round(np.column_stack([X[::2, i], Y[::2, i]]).ravel(), 3).tolist())
        return float(V[i]), float(Wz[i])

    # --- TEB (жеңілдетілген) ---
    def timing(self, B, final, t_prev=None):
        seg = np.diff(B, axis=0)
        Ls = np.maximum(np.hypot(seg[:, 0], seg[:, 1]), 1e-4)
        hd = np.arctan2(seg[:, 1], seg[:, 0])
        dth = np.abs(wrap(np.diff(np.concatenate([[self.th], hd]))))
        kap = dth / Ls
        tq = 0.0 if t_prev is None else np.minimum(t_prev[1:], 3.0)
        clear = self.per.sdf(B[1:, 0], B[1:, 1], tq) - ROBOT["R"]    # кедергінің сол уақыттағы болжамды орны
        vlim = ROBOT["vmax"] / (1 + kap * ROBOT["b"] / 2)            # дөңгелек шегі
        vlim = np.minimum(vlim, ROBOT["wmax"] / np.maximum(kap, 1e-6))
        vlim = np.minimum(vlim, 0.015 + np.sqrt(2 * ROBOT["av"] * np.maximum(clear, 0)))
        n = len(Ls)
        vp = np.zeros(n + 1)
        vp[0] = max(self.v, 0.0)
        for i in range(n):                                            # үдеу шегі (алға өту)
            vp[i + 1] = min(vlim[i], math.sqrt(vp[i] ** 2 + 2 * ROBOT["av"] * Ls[i]))
        if final:
            vp[-1] = 0.0
        for i in range(n - 1, -1, -1):                                # тежелу шегі (кері өту)
            vp[i] = min(vp[i], math.sqrt(vp[i + 1] ** 2 + 2 * ROBOT["av"] * Ls[i]))
        vp[0] = max(self.v, 0.0)
        dT = 2 * Ls / np.maximum(vp[:-1] + vp[1:], 1e-3)
        return np.concatenate([[0], np.cumsum(dT)]), vp

    def plan_teb(self):
        N = TEB["n"]
        g, j = self.lookahead(TEB["lookahead"])
        final = j >= len(self.path) - 1
        if self.band is None:
            seg = self.path[self.pidx:j + 1]
            if len(seg) < 2:
                seg = np.array([[self.x, self.y], g])
            self.band = resample_n(seg, N)
        B = self.band
        B[0] = (self.x, self.y); B[-1] = g
        B = resample_n(B, N)
        e = 0.01
        seg = self.path[self.pidx:min(len(self.path), j + 10)]
        for it in range(TEB["iters"]):
            if it % 4 == 0:                                     # уақыт аралықтарын жаңарту
                t, _ = self.timing(B, final, self.t_band)
            P = B[1:-1]; tt = np.minimum(t[1:-1], 3.0)
            F = TEB["w_smooth"] * ((B[:-2] + B[2:]) / 2 - P)
            if len(seg) > 1:                                    # глобалды маршрутқа тартылу (via-points)
                dd = np.hypot(P[:, 0, None] - seg[:, 0], P[:, 1, None] - seg[:, 1])
                F += TEB["w_path"] * (seg[np.argmin(dd, axis=1)] - P)
            qx = np.concatenate([P[:, 0], P[:, 0] + e, P[:, 0]])
            qy = np.concatenate([P[:, 1], P[:, 1], P[:, 1] + e])
            sv = self.per.sdf(qx, qy, np.tile(tt, 3)).reshape(3, -1)
            s, sx, sy = sv
            grad = np.column_stack([(sx - s) / e, (sy - s) / e])
            gn = np.maximum(np.hypot(grad[:, 0], grad[:, 1]), 1e-6)[:, None]
            c = s - ROBOT["R"]
            m = (c < TEB["d_safe"])[:, None]
            F += m * TEB["w_obs"] * (TEB["d_safe"] - c)[:, None] * grad / gn
            B[1:-1] = P + TEB["step"] * F
        self.band = B
        t, vp = self.timing(B, final, self.t_band)
        self.t_band = t
        # таспа өтпейтін тар жерге тұрып қалса - келесі циклде маршруттан қайта құрылады
        if (self.per.sdf(B[1:, 0], B[1:, 1], 0.0) - ROBOT["R"] < 0.005).any() or t[-1] > 4 * TEB["lookahead"] / ROBOT["vmax"]:
            self.band, self.t_band = None, None
        # Таспаның бас жағындағы нүктеге бағыттау
        k = 1
        while k < N - 1 and math.hypot(B[k, 0] - self.x, B[k, 1] - self.y) < 0.08:
            k += 1
        e_ang = wrap(math.atan2(B[k, 1] - self.y, B[k, 0] - self.x) - self.th)
        if abs(e_ang) > 1.0:
            self.rotating = True
        elif abs(e_ang) < 0.5:
            self.rotating = False
        if self.rotating:
            v, w = 0.0, float(np.clip(TEB["k_w"] * e_ang, -ROBOT["wmax"], ROBOT["wmax"]))
        else:
            v = float(vp[1]) * math.cos(e_ang)
            c0 = float(self.per.sdf(np.array([self.x]), np.array([self.y]))[0]) - ROBOT["R"]
            v *= min(1.0, max(0.3, c0 / 0.10))                # кедергіге жақын баяулау
            w = float(np.clip(TEB["k_w"] * e_ang, -ROBOT["wmax"], ROBOT["wmax"]))
        self.viz = dict(band=np.round(np.column_stack([B, t]), 3).tolist())
        return v, w

    # --- қауіпсіздік қабаты (екі алгоритмге ортақ, nav2 "collision monitor" сияқты) ---
    def rollout_clear(self, V, Wz, T=1.5):
        dt = SIM["dt"]
        x = np.full(V.shape, self.x); y = np.full(V.shape, self.y); th = np.full(V.shape, self.th)
        c = np.full(V.shape, 9.0)
        for k in range(1, int(T / dt) + 1):
            th = th + Wz * dt; x = x + V * np.cos(th) * dt; y = y + V * np.sin(th) * dt
            c = np.minimum(c, self.per.sdf(x, y, k * dt) - ROBOT["R"])
        return c

    def safety(self, v, w):
        if self.rollout_clear(np.array([v]), np.array([w]))[0] >= 0.0:
            return v, w
        vs = [ROBOT["vmin"], 0.0, ROBOT["vmax"] / 2, ROBOT["vmax"]]
        ws = np.linspace(-ROBOT["wmax"], ROBOT["wmax"], 7)
        cand = np.array([leg_limit(a, b) for a in vs for b in ws])
        c = self.rollout_clear(cand[:, 0], cand[:, 1])
        score = np.minimum(c, 0.05) - 0.05 * np.hypot((cand[:, 0] - v) / ROBOT["vmax"], (cand[:, 1] - w) / ROBOT["wmax"])
        i = int(np.argmax(score))
        self.safety_count += 1
        return float(cand[i, 0]), float(cand[i, 1])

    # --- бір қадам ---
    def step(self, tick):
        if self.done:
            return
        dt = SIM["dt"]
        gd = math.hypot(self.w.goal[0] - self.x, self.w.goal[1] - self.y)
        if gd < SIM["goal_tol"]:
            self.done, self.ok, self.v, self.wz = True, self.nc == 0, 0.0, 0.0
            return
        hits = []
        for q in range(US["radar"].get("per_tick", 1)):    # радар бір қадамда per_tick бұрышты өлшейді
            self.ra = self.seq[self.rk % len(self.seq)]
            self.rk += 1
            self.us[0], h = self.per.sense(self, self.ra, self.w.t)
            hits += h
        self.hits = hits
        self.maybe_replan()
        t0 = time.perf_counter()
        v, w = self.plan_dwa() if self.alg == "DWA" else self.plan_teb()
        if self.T < self.recover_until:
            v, w = ROBOT["vmin"], 0.0
        v, w = leg_limit(v, w)
        v, w = self.safety(v, w)
        self.tp += (time.perf_counter() - t0) * 1000; self.k += 1
        v, w = leg_limit(v, w)
        w_prev = self.wz
        self.v = float(np.clip(v, self.v - ROBOT["av"] * dt, self.v + ROBOT["av"] * dt))
        self.wz = float(np.clip(w, self.wz - ROBOT["aw"] * dt, self.wz + ROBOT["aw"] * dt))
        self.v, self.wz = leg_limit(self.v, self.wz)
        va, wa = self.v, self.wz
        if self.noise:                                  # дөңгелектің сырғанауы
            va *= 1 + self.rng.normal(0, 0.03); wa *= 1 + self.rng.normal(0, 0.03)
        self.th = float(wrap(self.th + wa * dt))
        self.x += va * math.cos(self.th) * dt; self.y += va * math.sin(self.th) * dt
        sl, sr = strides(self.v, self.wz)
        self.phL = (self.phL + sl / 100 * ROBOT["vmax"] * dt / ROBOT["wheel"]) % (2 * math.pi)
        self.phR = (self.phR + sr / 100 * ROBOT["vmax"] * dt / ROBOT["wheel"]) % (2 * math.pi)
        self.L += abs(va) * dt; self.T += dt
        self.smooth += abs(self.wz - w_prev)
        c = float(self.w.sdf_true(self.x, self.y)[0]) - ROBOT["R"]
        self.clear = c
        self.dmin = min(self.dmin, c)
        if c < 0:
            if not self.in_col:
                self.nc += 1
            self.in_col = True
        else:
            self.in_col = False
        self.etr_sum += float(np.hypot(self.path[:, 0] - self.x, self.path[:, 1] - self.y).min())
        self.log.append((round(self.T, 2), self.v, self.wz, c))
        if self.T >= SIM["t_max"]:
            self.done, self.ok = True, False

    def metrics(self):
        k = max(self.k, 1)
        direct = math.hypot(self.w.goal[0] - self.w.start[0], self.w.goal[1] - self.w.start[1])
        return dict(L=self.L, Tm=self.T, tp=self.tp / k, dmin=max(self.dmin, -1.0) if self.dmin < 9 else 0.0,
                    Nc=self.nc, eg=math.hypot(self.w.goal[0] - self.x, self.w.goal[1] - self.y),
                    Rs=100.0 if self.ok else 0.0, etr=self.etr_sum / k,
                    eta=100.0 * direct / max(self.L, 1e-6) if self.ok else 0.0, smooth=self.smooth / max(self.T, 1e-6))


def resample_n(P, n):
    seg = np.hypot(*np.diff(P, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    if s[-1] < 1e-9:
        return np.repeat(P[:1], n, axis=0)
    q = np.linspace(0, s[-1], n)
    return np.column_stack([np.interp(q, s, P[:, 0]), np.interp(q, s, P[:, 1])])


# =====================================================================
# 6. МОДЕЛЬДЕУ
# =====================================================================
def simulate(sid, mode="sensor", jitter=False, seed=0, record=False):
    rng = np.random.default_rng(seed)
    world = World(sid, jitter, rng)
    if jitter:
        x, y, th = world.start
        world.start = (x + rng.uniform(-0.04, 0.04), y + rng.uniform(-0.04, 0.04), th + rng.uniform(-0.15, 0.15))
    path = astar_path(world.sdf_map, world.start, world.goal)
    bots = [Spider(a, world, path, mode, np.random.default_rng(seed * 7 + i + 1), jitter) for i, a in enumerate(ALGS)]
    frames, tick = [], 0
    max_ticks = int(SIM["t_max"] / SIM["dt"]) + 5
    while tick < max_ticks and not all(b.done for b in bots):
        for b in bots:
            b.step(tick)
        if record and tick % SIM["rec_every"] == 0:
            frames.append(make_frame(world, bots))
        world.step(SIM["dt"]); tick += 1
    if record:
        frames.append(make_frame(world, bots))
    return world, path, bots, frames


def make_frame(world, bots):
    f = dict(t=round(world.t, 2), d=np.round(world.D[:, :2], 3).tolist())
    for b in bots:
        m = b.metrics()
        sl, sr = strides(b.v, b.wz)
        r = dict(x=round(b.x, 4), y=round(b.y, 4), th=round(b.th, 3), v=round(b.v, 4), w=round(b.wz, 3),
                 pL=round(b.phL, 2), pR=round(b.phR, 2), sl=round(sl), sr=round(sr), c=round(b.clear, 3),
                 us=[round(u, 3) for u in b.us], ra=round(b.ra, 3), hit=[[round(p[0], 3), round(p[1], 3)] for p in b.hits],
                 m=[round(m["L"], 3), round(m["Tm"], 1), round(m["tp"], 2), round(m["dmin"], 3), m["Nc"], round(m["eg"], 3)],
                 done=int(b.done), ok=int(b.ok))
        if not b.done:
            r.update(b.viz)
        if b.new_path:
            r["gp"] = np.round(b.path[::2], 3).tolist()
            b.new_path = False
        f[b.alg] = r
    return f


def scenario_static(world, path):
    return dict(
        arena=list(ARENA),
        boxes=[[round(v, 3) for v in b] + [int(m)] for b, m in zip(world.B[4:], world.Bm[4:])],
        circles=[[round(v, 3) for v in c] + [int(m)] for c, m in zip(world.C, world.Cm)],
        dyn=[[d[0], d[1], d[2], d[3], d[5]] for d in world.dyn],
        path=np.round(path[::2], 3).tolist(), start=list(world.start), goal=list(world.goal),
    )


# =====================================================================
# 7. ТӘЖІРИБЕ СЕРИЯСЫ, КЕСТЕ, ГРАФИКТЕР
# =====================================================================
KEYS = [("L", "L, м"), ("Tm", "T_m, с"), ("tp", "t_p, мс"), ("dmin", "d_min, м"), ("Nc", "N_c"),
        ("eg", "e_g, м"), ("Rs", "R_s, %"), ("etr", "e_tr, м"), ("eta", "η_L, %"), ("smooth", "Тегістік, рад/с²")]


def _one_run(args):
    sid, mode, seed = args
    _, _, bots, _ = simulate(sid, mode, jitter=True, seed=seed)
    return {b.alg: b.metrics() for b in bots}


def batch(runs, modes):
    """Әр сценарийде runs рет қайталама сынақ (кездейсоқ ауытқулар: кедергілер, бастапқы орын, шу)."""
    from concurrent.futures import ProcessPoolExecutor
    jobs = [(sid, mode, 1000 * sid + r) for mode in modes for sid in SCENARIOS for r in range(runs)]
    print(f"\nСынақтар сериясы: {len(jobs)} модельдеу, процессор ядролары: {os.cpu_count()}")
    t0 = time.time()
    with ProcessPoolExecutor() as ex:
        outs = list(ex.map(_one_run, jobs, chunksize=1))
    print(f"Уақыты: {time.time() - t0:.0f} с")
    res = {}
    for mode in modes:
        for sid in SCENARIOS:
            ms = [o for (s_, m_, _), o in zip(jobs, outs) if s_ == sid and m_ == mode]
            key = f"{mode}|{sid}"
            res[key] = {a: {k: float(np.mean([m[a][k] for m in ms])) for k, _ in KEYS} for a in ALGS}
            res[key]["_std"] = {a: {k: float(np.std([m[a][k] for m in ms])) for k, _ in KEYS} for a in ALGS}
            print_table(f"{SCENARIOS[sid][0]} | режим: {mode} | {runs} сынақтың орташасы", res[key])
    return res


def print_table(title, r):
    print(f"\n{title}\n{'Көрсеткіш':<18}{'DWA':>10}{'TEB':>10}")
    for k, name in KEYS:
        print(f"{name:<18}{r['DWA'][k]:>10.3f}{r['TEB'][k]:>10.3f}")


def save_outputs(out, runs_data, batch_res, runs):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle
    plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 9})
    col = {"DWA": "#2563eb", "TEB": "#ea580c"}

    # 1) траекториялар
    fig, axes = plt.subplots(1, 3, figsize=(16, 4.4))
    for ax, sid in zip(axes, SCENARIOS):
        world, path, bots = runs_data[sid]
        ax.set_xlim(0, ARENA[0]); ax.set_ylim(0, ARENA[1]); ax.set_aspect("equal")
        ax.set_title(SCENARIOS[sid][0]); ax.grid(alpha=.25)
        for b, m in zip(world.B[4:], world.Bm[4:]):
            ax.add_patch(Rectangle((b[0] - b[2], b[1] - b[3]), 2 * b[2], 2 * b[3],
                                   fc="#64748b" if m else "#d97706", ec="none", alpha=.9 if m else .7))
        for c, m in zip(world.C, world.Cm):
            ax.add_patch(Circle(c[:2], c[2], fc="#64748b" if m else "#d97706", alpha=.9 if m else .7))
        for d in world.dyn:
            ax.plot([d[0], d[2]], [d[1], d[3]], c="#a855f7", ls="--", lw=1)
        ax.plot(path[:, 0], path[:, 1], c="#16a34a", ls=":", lw=1.2, label="A* маршрут (карта)")
        for b in bots:
            ax.plot(*np.array(b.trail).T, c=col[b.alg], lw=1.8, label=b.alg)
        ax.plot(*world.start[:2], "ko", ms=4); ax.add_patch(Circle(world.goal, .06, fc="#16a34a", alpha=.5))
        ax.legend(loc="lower right", fontsize=8)
    fig.tight_layout(); fig.savefig(out / "v14_trajectories.png", dpi=160); plt.close(fig)

    # 2) жылдамдық және қашықтық профилі
    fig, axes = plt.subplots(2, 3, figsize=(16, 6), sharex="col")
    for j, sid in enumerate(SCENARIOS):
        _, _, bots = runs_data[sid]
        for b in bots:
            lg = np.array(b.log)
            axes[0, j].plot(lg[:, 0], lg[:, 1] * 100, c=col[b.alg], label=b.alg)
            axes[1, j].plot(lg[:, 0], lg[:, 3] * 100, c=col[b.alg], label=b.alg)
        axes[0, j].set_title(SCENARIOS[sid][0]); axes[0, j].set_ylabel("v, см/с")
        axes[1, j].set_ylabel("Кедергіге дейін, см"); axes[1, j].set_xlabel("t, с")
        axes[1, j].axhline(0, c="#dc2626", lw=.8)
        for a in axes[:, j]:
            a.grid(alpha=.25); a.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(out / "v14_profiles.png", dpi=160); plt.close(fig)

    if batch_res:
        # 3) көрсеткіштер диаграммасы
        show = [k for k in KEYS if k[0] in ("L", "Tm", "tp", "dmin", "Nc", "Rs", "etr", "smooth")]
        modes = sorted({k.split("|")[0] for k in batch_res})
        for mode in modes:
            fig, axes = plt.subplots(2, 4, figsize=(16, 6.5))
            xs = np.arange(3)
            for ax, (k, name) in zip(axes.ravel(), show):
                for o, a in enumerate(ALGS):
                    mu = [batch_res[f"{mode}|{s}"][a][k] for s in SCENARIOS]
                    sd = [batch_res[f"{mode}|{s}"]["_std"][a][k] for s in SCENARIOS]
                    ax.bar(xs + (o - .5) * .38, mu, .38, yerr=sd, capsize=3, color=col[a], label=a, alpha=.9)
                ax.set_xticks(xs, ["S1", "S2", "S3"]); ax.set_title(name); ax.grid(axis="y", alpha=.25)
            axes[0, 0].legend()
            fig.suptitle(f"DWA және TEB: {runs} сынақтың орташасы (режим: {'сенсорлар' if mode == 'sensor' else 'идеал'})")
            fig.tight_layout(); fig.savefig(out / f"v14_metrics_{mode}.png", dpi=160); plt.close(fig)
        with open(out / "v14_metrics.csv", "w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f, delimiter=";")
            w.writerow(["Режим", "Сценарий", "Алгоритм"] + [n for _, n in KEYS])
            for key, r in batch_res.items():
                mode, sid = key.split("|")
                for a in ALGS:
                    w.writerow([mode, SCENARIOS[int(sid)][0], a] + [f"{r[a][k]:.4f}".replace(".", ",") for k, _ in KEYS])


# =====================================================================
# 8. HTML АНИМАЦИЯ
# =====================================================================
def build_viewer(out, scen_data, batch_res, mode, default_sid, runs):
    tpl = (Path(__file__).resolve().parent / "v14_viewer_template.html").read_text(encoding="utf-8")
    data = dict(
        meta=dict(mode=mode, robot=ROBOT, us=US, dwa=DWA, teb=TEB, scale=SCALE,
                  sim=SIM, runs=runs, generated=time.strftime("%Y-%m-%d %H:%M"), default=str(default_sid)),
        scen={str(k): dict(v, title=SCENARIOS[k][0], sub=SCENARIOS[k][1]) for k, v in scen_data.items()},
        batch=batch_res,
        keys=KEYS,
    )
    html = tpl.replace("/*__DATA__*/null", json.dumps(data, ensure_ascii=False, separators=(",", ":")))
    path = out / "v14_viewer.html"
    path.write_text(html, encoding="utf-8")
    return path


def open_window(path):
    url = path.resolve().as_uri()
    for b in [r"C:\Program Files\Google\Chrome\Application\chrome.exe",
              r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
              r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
              r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
              "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"]:
        if os.path.exists(b):
            subprocess.Popen([b, f"--app={url}", "--window-size=1440,900"])
            return
    webbrowser.open_new(url)


def main():
    ap = argparse.ArgumentParser(description="СӨЖ №3, 14-нұсқа: 4 дөңгелекті роботтағы DWA және TEB")
    ap.add_argument("--scenario", type=int, default=1, choices=[1, 2, 3])
    ap.add_argument("--perception", default="sensor", choices=["sensor", "ideal"])
    ap.add_argument("--batch", action="store_true", help="қайталама сынақтар сериясы (екі режимде)")
    ap.add_argument("--runs", type=int, default=10)
    ap.add_argument("--no-open", action="store_true")
    a = ap.parse_args()

    out = Path(__file__).resolve().parent / "results"
    out.mkdir(exist_ok=True)
    scen_data, runs_data = {}, {}
    for sid in SCENARIOS:
        t0 = time.time()
        world, path, bots, frames = simulate(sid, a.perception, record=True)
        for b in bots:
            b.trail = [(f[b.alg]["x"], f[b.alg]["y"]) for f in frames]
        scen_data[sid] = dict(scenario_static(world, path), frames=frames)
        runs_data[sid] = (world, path, bots)
        print(f"{SCENARIOS[sid][0]}: {time.time() - t0:.1f} с")
        print_table("  нәтиже (1 сынақ)", {b.alg: b.metrics() for b in bots})

    batch_res = None
    if a.batch:
        batch_res = batch(a.runs, ["sensor", "ideal"])
        (out / "v14_batch.json").write_text(json.dumps(batch_res, ensure_ascii=False, indent=1), encoding="utf-8")
    elif (out / "v14_batch.json").exists():
        batch_res = json.loads((out / "v14_batch.json").read_text(encoding="utf-8"))
    save_outputs(out, runs_data, batch_res if a.batch else None, a.runs)
    path = build_viewer(out, scen_data, batch_res, a.perception, a.scenario, a.runs)
    print(f"\nСақталды: {out}")
    if not a.no_open:
        open_window(path)


if __name__ == "__main__":
    main()
