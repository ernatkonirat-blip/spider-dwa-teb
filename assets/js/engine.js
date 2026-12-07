/*
 * СӨЖ №3, 14-нұсқа — DWA және TEB. 4 дөңгелекті роботтың (4 × DC мотор, L298N, ESP32,
 * SG90 үстіндегі VL53L0X лазер радары, MPU-6050) жергілікті навигациясын модельдеу қозғалтқышы.
 * python/v14_spider_sim.py файлының браузерлік нұсқасы (алгоритмдер мен параметрлер бірдей).
 * Браузерде де, Web Worker-де де жұмыс істейді.
 */
(function (root) {
  "use strict";

  // ===================== 1. ПАРАМЕТРЛЕР =====================
  const DEFAULTS = {
    // 4WD шасси: ұзыны 26 см, ені 19 см (дөңгелектермен), b — тиімді жол ені (skid-steer), wheel — дөңгелек радиусы
    ROBOT: { R: 0.14, b: 0.17, vmax: 0.25, vmin: -0.10, wmax: 2.0, av: 0.40, aw: 3.0, wheel: 0.0325, len: 0.26, wid: 0.19 },
    SIM: { dt: 0.1, t_max: 120.0, goal_tol: 0.08 },
    SCALE: 1.5,                         // сценарийлер 3 × 2 м негізінде құрылып, 1.5 есе үлкейтіледі
    ARENA: [4.5, 3.0],
    // VL53L0X лазер датчигі алдыңғы SG90 сервосының үстінде: ±span аралығында step қадаммен сканерлейді (20 Гц)
    US: { radar: { x: 0.12, y: 0.0, span: 60 * Math.PI / 180, step: 15 * Math.PI / 180, per_tick: 2 },
          fov: 25 * Math.PI / 180, rmin: 0.03, rmax: 1.2, noise: 0.01, rays: 5, memory: 6.0, use_range: 0.9 },
    // Үш аймақты гибрид навигация: аймақтар (м, датчиктен), айналу қашықтығы, күйлердегі жылдамдық шегі
    NAV: { on: true, z1: 0.15, z_t: 0.6, clear: 0.15, v_free: 0.25, v_obs: 0.15, v_avoid: 0.10, still: 5.0, dyn_v: 0.09,
           ttc: 3.0, cpa: 0.30, max_esc: 8, stuck_t: 5.0, focus: true },
    REAR: { on: true, x: -0.13, rmax: 0.8 },     // артқы HC-SR04
    DWA: { nv: 7, nw: 15, horizon: 2.0, lookahead: 0.6, alpha: 1.0, beta: 0.6, gamma: 0.8, delta: 1.2, safety: 0.03 },
    TEB: { n: 12, lookahead: 1.3, iters: 12, d_safe: 0.16, w_obs: 0.8, w_smooth: 0.35, w_path: 0.15, step: 0.5, k_w: 2.5 },
    ASTAR: { res: 0.04, inflate: 0.03, soft: 0.12 },
    DYN_SPEED: 1.0,
  };
  const SCENARIOS = {
    1: { title: "S1 Қойма: статикалық кедергілер", short: "S1 · Қойма", sub: "Сөрелер, жүк жәшіктері және картада жоқ екі кедергі" },
    2: { title: "S2 Динамикалық орта", short: "S2 · Динамикалық", sub: "Қозғалып жүрген үш нысан роботтың жолын кесіп өтеді" },
    3: { title: "S3 Тар өткел және күрделі қозғалыс", short: "S3 · Тар өткел", sub: "Ені 50 см екі есік, зигзаг маршрут, картада жоқ кедергі" },
    4: { title: "S4 Тұйық", short: "S4 · Тұйық", sub: "Картада жоқ U пішінді тұйық тура маршруттың үстінде: шегініп, айналып өту керек" },
  };
  const ALGS = ["DWA", "TEB"];
  const clone = o => JSON.parse(JSON.stringify(o));
  const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const wrap = a => { a = (a + Math.PI) % (2 * Math.PI); if (a < 0) a += 2 * Math.PI; return a - Math.PI; };
  const hyp = Math.hypot;

  // Кездейсоқ сандар (seed бойынша қайталанатын)
  function RNG(seed) {
    let s = (seed >>> 0) || 1;
    const next = () => { s |= 0; s = (s + 0x6D2B79F5) | 0; let t = Math.imul(s ^ (s >>> 15), 1 | s);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
    return { uniform: (a, b) => a + (b - a) * next(),
             normal: (m, sd) => m + sd * Math.sqrt(-2 * Math.log(next() + 1e-12)) * Math.cos(2 * Math.PI * next()) };
  }

  // ===================== 2. ОРТА =====================
  function sdfBoxes(px, py, B) {
    let d = 9;
    for (const b of B) {
      const dx = Math.abs(px - b.cx) - b.hw, dy = Math.abs(py - b.cy) - b.hh;
      const v = hyp(Math.max(dx, 0), Math.max(dy, 0)) + Math.min(Math.max(dx, dy), 0);
      if (v < d) d = v;
    }
    return d;
  }
  function sdfCircles(px, py, C, t) {
    let d = 9;
    for (const c of C) {
      const v = hyp(px - c.x - (c.vx || 0) * t, py - c.y - (c.vy || 0) * t) - c.r;
      if (v < d) d = v;
    }
    return d;
  }

  class World {
    constructor(sid, cfg, jitter, rnd, custom) {
      const K = cfg.SCALE || 1, W = cfg.ARENA[0] / K, H = cfg.ARENA[1] / K;
      this.cfg = cfg;
      rnd = rnd || RNG(0);
      const j = jitter ? 0.05 : 0, jit = () => rnd.uniform(-j, j);
      const boxes = [
        [W / 2, -0.02, W / 2 + 0.04, 0.02, 1], [W / 2, H + 0.02, W / 2 + 0.04, 0.02, 1],
        [-0.02, H / 2, 0.02, H / 2 + 0.04, 1], [W + 0.02, H / 2, 0.02, H / 2 + 0.04, 1]];
      const circles = [], dyn = [];
      if (sid === 0) {                    // бос бөлме (нақты робот режимі)
        this.start = [0.3, 0.3, 0]; this.goal = [W - 0.3, H - 0.3];
      } else if (sid === 1) {
        this.start = [0.25, 0.25, 0.5]; this.goal = [2.75, 1.75];
        boxes.push([0.90, 1.35, 0.07, 0.65, 1], [1.85, 0.65, 0.07, 0.65, 1], [2.45, 1.20, 0.07, 0.30, 1],
                   [1.30, 0.30, 0.10, 0.10, 1], [2.15, 1.75, 0.08, 0.08, 1], [0.45 + jit(), 1.00 + jit(), 0.07, 0.07, 0]);
        circles.push([1.35 + jit(), 1.00 + jit(), 0.07, 0]);
      } else if (sid === 2) {
        this.start = [0.25, 0.25, 0.6]; this.goal = [2.75, 1.75];
        boxes.push([1.00, 1.40, 0.15, 0.15, 1], [2.05, 0.55, 0.15, 0.15, 1]);
        const k = jitter ? 0.2 : 0, sp = s => s * (1 + rnd.uniform(-k, k)) * (cfg.DYN_SPEED || 1),
              ph = () => jitter ? rnd.uniform(0, 1) : 0;
        dyn.push([1.50, 0.15, 1.50, 1.85, sp(0.045), 0.08, (ph() + 0.3) % 1],
                 [0.40, 1.00, 2.60, 1.00, sp(0.04), 0.07, (ph() + 0.5) % 1],
                 [2.30, 1.90, 2.30, 0.95, sp(0.035), 0.08, ph()]);
      } else if (sid === 4) {
        this.start = [0.30, 1.00, 0]; this.goal = [2.70, 1.00];
        boxes.push([1.45 + jit(), 1.33, 0.27, 0.02, 0], [1.45 + jit(), 0.67, 0.27, 0.02, 0], [1.70, 1.00, 0.02, 0.35, 0],
                   [0.60, 1.85, 0.12, 0.08, 1], [2.40, 0.15, 0.12, 0.08, 1]);
      } else {
        this.start = [0.30, 1.60, -0.6]; this.goal = [2.70, 0.40];
        boxes.push([1.00, 0.165, 0.04, 0.165, 1], [1.00, 1.335, 0.04, 0.665, 1],
                   [2.00, 0.665, 0.04, 0.665, 1], [2.00, 1.835, 0.04, 0.165, 1], [1.50 + jit(), 1.00 + jit(), 0.07, 0.07, 0]);
        circles.push([0.45, 0.45, 0.10, 1], [2.55, 1.55, 0.10, 1]);
      }
      // 3 × 2 м негізіндегі сценарийді нақты өлшемге келтіру
      this.start = [this.start[0] * K, this.start[1] * K, this.start[2]]; this.goal = [this.goal[0] * K, this.goal[1] * K];
      this.B = boxes.map(b => ({ cx: b[0] * K, cy: b[1] * K, hw: b[2] * K, hh: b[3] * K, m: !!b[4] }));
      this.C = circles.map(c => ({ x: c[0] * K, y: c[1] * K, r: c[2] * K, m: !!c[3], vx: 0, vy: 0 }));
      this.dyn = dyn.map(d => ({ ax: d[0] * K, ay: d[1] * K, bx: d[2] * K, by: d[3] * K, sp: d[4] * K * 1.5, r: d[5] * K, ph: d[6] }));
      if (custom) {                       // қолданушы қосқан кедергілер және мақсат/старт
        for (const o of custom.obstacles || []) {
          if (o.type === "box") this.B.push({ cx: o.x, cy: o.y, hw: o.hw, hh: o.hh, m: !!o.m });
          else this.C.push({ x: o.x, y: o.y, r: o.r, m: !!o.m, vx: 0, vy: 0 });
        }
        if (custom.goal) this.goal = custom.goal.slice();
        if (custom.start) this.start = custom.start.slice();
      }
      this.t = 0;
      this.D = this.dyn.map(() => ({ x: 0, y: 0, r: 0, vx: 0, vy: 0 }));
      this.updateDyn();
    }
    updateDyn() {
      this.dyn.forEach((d, i) => {
        const L = hyp(d.bx - d.ax, d.by - d.ay);
        const s = ((d.ph * 2 * L + d.sp * this.t) % (2 * L) + 2 * L) % (2 * L);
        const fwd = s < L, u = fwd ? s / L : 2 - s / L, sg = fwd ? 1 : -1;
        const ux = (d.bx - d.ax) / L, uy = (d.by - d.ay) / L;
        Object.assign(this.D[i], { x: d.ax + (d.bx - d.ax) * u, y: d.ay + (d.by - d.ay) * u, r: d.r, vx: sg * d.sp * ux, vy: sg * d.sp * uy });
      });
    }
    step(dt) { this.t += dt; this.updateDyn(); }
    addObstacle(o) {                      // жүріп тұрған кезде картада жоқ кедергі қосу
      if (o.type === "box") this.B.push({ cx: o.x, cy: o.y, hw: o.hw, hh: o.hh, m: false });
      else this.C.push({ x: o.x, y: o.y, r: o.r, m: false, vx: 0, vy: 0 });
    }
    sdfTrue(px, py) { return Math.min(sdfBoxes(px, py, this.B), sdfCircles(px, py, this.C, 0), sdfCircles(px, py, this.D, 0)); }
    mappedB() { return this.B.filter(b => b.m); }
    mappedC() { return this.C.filter(c => c.m); }
    sdfMap(px, py) { return Math.min(sdfBoxes(px, py, this._mb || (this._mb = this.mappedB())), sdfCircles(px, py, this._mc || (this._mc = this.mappedC()), 0)); }
  }

  // ===================== 3. A* (белгілі карта бойынша) =====================
  function resample(P, step) {
    const s = [0];
    for (let i = 1; i < P.length; i++) s.push(s[i - 1] + hyp(P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]));
    const L = s[s.length - 1];
    if (L < 1e-9) return [P[0].slice()];
    const n = Math.max(2, Math.floor(L / step) + 1), out = [];
    let k = 0;
    for (let i = 0; i < n; i++) {
      const q = L * i / (n - 1);
      while (k < s.length - 2 && s[k + 1] < q) k++;
      const u = (q - s[k]) / Math.max(s[k + 1] - s[k], 1e-12);
      out.push([P[k][0] + (P[k + 1][0] - P[k][0]) * u, P[k][1] + (P[k + 1][1] - P[k][1]) * u]);
    }
    return out;
  }
  function resampleN(P, n) {
    const s = [0];
    for (let i = 1; i < P.length; i++) s.push(s[i - 1] + hyp(P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]));
    const L = s[s.length - 1];
    if (L < 1e-9) return Array.from({ length: n }, () => P[0].slice());
    const out = []; let k = 0;
    for (let i = 0; i < n; i++) {
      const q = L * i / (n - 1);
      while (k < s.length - 2 && s[k + 1] < q) k++;
      const u = clamp((q - s[k]) / Math.max(s[k + 1] - s[k], 1e-12), 0, 1);
      out.push([P[k][0] + (P[k + 1][0] - P[k][0]) * u, P[k][1] + (P[k + 1][1] - P[k][1]) * u]);
    }
    return out;
  }

  function astar(sdf, start, goal, cfg) {
    const [W, H] = cfg.ARENA, res = cfg.ASTAR.res, R = cfg.ROBOT.R;
    const nx = Math.round(W / res), ny = Math.round(H / res), N = nx * ny;
    const occ = new Uint8Array(N), pen = new Float32Array(N);
    for (let i = 0; i < nx; i++) for (let j = 0; j < ny; j++) {
      const x = (i + 0.5) * res, y = (j + 0.5) * res, d = sdf(x, y), id = i * ny + j;
      occ[id] = d < R + cfg.ASTAR.inflate && !(hyp(x - start[0], y - start[1]) < 0.15 && d > 0) ? 1 : 0;
      pen[id] = clamp((R + cfg.ASTAR.soft - d) / cfg.ASTAR.soft, 0, 1) * 3;
    }
    const cell = p => [clamp(Math.floor(p[0] / res), 0, nx - 1), clamp(Math.floor(p[1] / res), 0, ny - 1)];
    const [si, sj] = cell(start), [gi, gj] = cell(goal), sId = si * ny + sj, gId = gi * ny + gj;
    occ[gId] = 0;
    const cost = new Float64Array(N).fill(Infinity), came = new Int32Array(N).fill(-1), closed = new Uint8Array(N);
    const heap = []; // [f, id]
    const push = (f, id) => { heap.push([f, id]); let i = heap.length - 1; while (i > 0) { const p = (i - 1) >> 1; if (heap[p][0] <= heap[i][0]) break; [heap[p], heap[i]] = [heap[i], heap[p]]; i = p; } };
    const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let i = 0; for (;;) { const l = 2 * i + 1, r = l + 1; let m = i; if (l < heap.length && heap[l][0] < heap[m][0]) m = l; if (r < heap.length && heap[r][0] < heap[m][0]) m = r; if (m === i) break; [heap[m], heap[i]] = [heap[i], heap[m]]; i = m; } } return top; };
    const h = (i, j) => hyp(i - gi, j - gj);
    cost[sId] = 0; push(h(si, sj), sId);
    const mv = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, 1.414], [1, -1, 1.414], [-1, 1, 1.414], [-1, -1, 1.414]];
    let found = false;
    while (heap.length) {
      const [, id] = pop();
      if (closed[id]) continue;
      closed[id] = 1;
      if (id === gId) { found = true; break; }
      const ci = Math.floor(id / ny), cj = id % ny;
      for (const [dx, dy, w] of mv) {
        const ni = ci + dx, nj = cj + dy;
        if (ni < 0 || nj < 0 || ni >= nx || nj >= ny) continue;
        const nid = ni * ny + nj;
        if (occ[nid] || closed[nid]) continue;
        const nc = cost[id] + w * (1 + pen[nid]);
        if (nc < cost[nid]) { cost[nid] = nc; came[nid] = id; push(nc + h(ni, nj), nid); }
      }
    }
    if (!found) return null;
    let path = [], c = gId;
    while (c !== -1) { path.push([(Math.floor(c / ny) + 0.5) * res, (c % ny + 0.5) * res]); if (c === sId) break; c = came[c]; }
    path.reverse();
    if (path.length < 2) path = [[start[0], start[1]], [goal[0], goal[1]]];
    path[0] = [start[0], start[1]]; path[path.length - 1] = [goal[0], goal[1]];
    for (let it = 0; it < 25; it++) {
      const q = path.map(p => p.slice());
      for (let i = 1; i < path.length - 1; i++) {
        q[i][0] = 0.5 * path[i][0] + 0.25 * (path[i - 1][0] + path[i + 1][0]);
        q[i][1] = 0.5 * path[i][1] + 0.25 * (path[i - 1][1] + path[i + 1][1]);
      }
      path = q;
    }
    return resample(path, 0.03);
  }

  // ===================== 4. ҚАБЫЛДАУ: РАДАР (SG90 + HC-SR04) =====================
  class Perception {
    constructor(world, mode, rnd, noise, cfg) {
      this.w = world; this.mode = mode; this.rnd = rnd; this.noise = noise; this.cfg = cfg;
      this.pts = []; this._conf = null;
      this.perm = [];         // тұрақты деп танылған кедергілердің нүктелері (бос кеңістікті көргенде ғана өшеді)
      this.reads = [];        // соңғы өлшемдердің центрлері (картада жоқ кедергілерден): топтау және өлшем үшін
      this.tracks = [];       // навигатордың қозғалмалы кедергі болжамы (sdf-ке қосылады)
    }
    refreshMap() { this.Bmap = this.w.B.filter(b => b.m); this.Cmap = this.w.C.filter(c => c.m); }
    raycast(ox, oy, ang) {
      const U = this.cfg.US, n = U.rays; let best = U.rmax;
      for (let k = 0; k < n; k++) {
        const a = ang - U.fov / 2 + U.fov * k / (n - 1), c = Math.cos(a), s = Math.sin(a);
        let d = U.rmin;
        for (let it = 0; it < 60 && d < U.rmax; it++) {
          const sd = this.w.sdfTrue(ox + c * d, oy + s * d);
          if (sd < 0.002) break;
          d += Math.max(sd, 0.003);
        }
        if (d < best) best = d;
      }
      return best;
    }
    // Радардан бір өлшеу (серво бұрышы ma): нақты әлемге сәуле жібереміз, нүктелер жадын жаңартамыз
    sense(rb, ma, t) {
      const U = this.cfg.US, mx = U.radar.x, my = U.radar.y;
      const c = Math.cos(rb.th), s = Math.sin(rb.th);
      const ox = rb.x + c * mx - s * my, oy = rb.y + s * mx + c * my, ang = rb.th + ma;
      let r = this.raycast(ox, oy, ang);
      if (this.noise) r += this.rnd.normal(0, U.noise);
      return this.integrate(ox, oy, ang, r, t);
    }
    // Өлшеуді жергілікті картаға енгізу (нақты робот режимінде де қолданылады)
    integrate(ox, oy, ang, r, t) {
      const U = this.cfg.US;
      const freeRay = p => { const dx = p.x - ox, dy = p.y - oy; return Math.abs(wrap(Math.atan2(dy, dx) - ang)) < U.fov / 4 && hyp(dx, dy) < r - 0.08; };
      this.pts = this.pts.filter(p => !freeRay(p)).filter(p => p.t > t - U.memory);     // бос кеңістікті тазарту
      if (this.perm.length) this.perm = this.perm.filter(p => !freeRay(p));
      this._conf = null;
      if (r >= U.rmax - 1e-3) return { r: U.rmax, hits: [] };
      if (r > U.use_range) return { r, hits: [] };
      // Эхоны картадағы кедергі түсіндіре ме? Конустың кез келген сәулесі r қашықтықта картадағы бетке тисе — бұл белгілі кедергі
      for (let k = 0; k < U.rays; k++) {
        const a = ang - U.fov / 2 + U.fov * k / (U.rays - 1), qx = ox + r * Math.cos(a), qy = oy + r * Math.sin(a);
        if (Math.min(sdfBoxes(qx, qy, this.Bmap), sdfCircles(qx, qy, this.Cmap, 0)) < 0.04) return { r, hits: [] };
      }
      const hits = [];
      this.reads.push({ x: ox + r * Math.cos(ang), y: oy + r * Math.sin(ang), t, r, ox, oy });
      if (this.reads.length > 200) this.reads = this.reads.slice(-200);
      for (const f of [-0.33, 0, 0.33]) {
        const a = ang + f * U.fov / 2, px = ox + r * Math.cos(a), py = oy + r * Math.sin(a);
        if (Math.min(sdfBoxes(px, py, this.Bmap), sdfCircles(px, py, this.Cmap, 0)) > 0.12) { hits.push([px, py]); this.pts.push({ x: px, y: py, t }); }
      }
      if (this.pts.length > 300) this.pts = this.pts.slice(-300);
      return { r, hits };
    }
    addPerm(P, t) {
      for (const p of P) if (!this.perm.some(q => hyp(q.x - p.x, q.y - p.y) < 0.04)) this.perm.push({ x: p.x, y: p.y, t });
      if (this.perm.length > 600) this.perm = this.perm.slice(-600);
      this._conf = null;
    }
    confirmed() {
      if (this._conf) return this._conf;
      const p = this.pts, out = this.perm.slice();
      for (let i = 0; i < p.length; i++) for (let j = 0; j < p.length; j++)
        if (i !== j && Math.abs(p[i].t - p[j].t) > 0.25 && hyp(p[i].x - p[j].x, p[i].y - p[j].y) < 0.05) { out.push(p[i]); break; }
      return (this._conf = out);
    }
    sdfStaticPart(px, py) {
      let d = Math.min(sdfBoxes(px, py, this.Bmap), sdfCircles(px, py, this.Cmap, 0));
      if (this.mode === "ideal") {
        for (const b of this.w.B) if (!b.m) d = Math.min(d, sdfBoxes(px, py, [b]));
        for (const c of this.w.C) if (!c.m) d = Math.min(d, hyp(px - c.x, py - c.y) - c.r);
      }
      return d;
    }
    // Жоспарлаушыға арналған кедергі өрісі (t — болжау уақыты)
    sdf(px, py, t) {
      let d = this.sdfStaticPart(px, py);
      if (this.mode === "ideal") d = Math.min(d, sdfCircles(px, py, this.w.D, t || 0));
      else {
        for (const p of this.pts) { const v = hyp(px - p.x, py - p.y) - 0.015; if (v < d) d = v; }
        for (const p of this.perm) { const v = hyp(px - p.x, py - p.y) - 0.015; if (v < d) d = v; }
        for (const k of this.tracks) if (k.dyn) {                        // қозғалмалы кедергінің болжанған орны
          const v = hyp(px - k.x - k.vx * (t || 0), py - k.y - k.vy * (t || 0)) - k.r; if (v < d) d = v;
        }
      }
      return d;
    }
    sdfStatic(px, py) {
      let d = this.sdfStaticPart(px, py);
      if (this.mode !== "ideal") for (const p of this.confirmed()) { const v = hyp(px - p.x, py - p.y) - 0.015; if (v < d) d = v; }
      return d;
    }
  }

  // ===================== 5. ПАУК-РОБОТ, DWA және TEB =====================
  function legLimit(v, w, RB) {
    const s = Math.abs(v) + Math.abs(w) * RB.b / 2;
    if (s > RB.vmax) { const k = RB.vmax / s; v *= k; w *= k; }
    return [v, w];
  }
  // Радардың сканерлеу реті: -span ... +span ... -span (ары-бері)
  function radarSeq(U) {
    const n = Math.max(1, Math.round(U.radar.span / U.radar.step)), a = [];
    for (let i = -n; i <= n; i++) a.push(i * U.radar.span / n);
    return a.concat(a.slice(1, -1).reverse());
  }
  // (v, ω) -> сол және оң жақ дөңгелектердің жылдамдығы, vmax-тан пайызбен (main.py: L298N PWM)
  function wheels(v, w, RB) {
    const vl = v - w * RB.b / 2, vr = v + w * RB.b / 2;
    return [100 * vl / RB.vmax, 100 * vr / RB.vmax];
  }

  class Spider {
    constructor(alg, world, path, mode, rnd, noise, cfg) {
      this.alg = alg; this.w = world; this.cfg = cfg; this.rnd = rnd; this.noise = noise;
      [this.x, this.y, this.th] = world.start;
      this.v = 0; this.wz = 0; this.phase = 0;
      this.per = new Perception(world, mode, rnd, noise, cfg); this.per.refreshMap();
      this.path = mode === "sensor" ? path : (astar((x, y) => this.per.sdfStatic(x, y), world.start, world.goal, cfg) || path);
      this.pidx = 0; this.band = null; this.tBand = null;
      this.lastReplan = -9; this.progIdx = 0; this.progT = 0; this.rotating = false;
      this.recoverUntil = -1; this.recoveries = 0; this.safetyCount = 0; this.replans = 0;
      this.seq = radarSeq(cfg.US); this.rk = 0; this.radarAng = 0; this.scan = {};
      this.us = [cfg.US.rmax]; this.hits = []; this.viz = {};
      this.L = 0; this.T = 0; this.tp = 0; this.k = 0; this.nc = 0; this.dmin = 9; this.clear = 9;
      this.etrSum = 0; this.smooth = 0; this.inCol = false; this.done = false; this.ok = false;
      this.trail = [[this.x, this.y]]; this.log = [];
      this.nav = cfg.NAV && cfg.NAV.on ? new Nav3(this) : null; this.scanSeq = [];
    }
    maybeReplan() {
      if (this.nav && this.nav.lock) return;                    // навигатор өз маршрутымен жүріп жатыр
      if (this.T - this.lastReplan < 2.0) return;
      if (this.pidx > this.progIdx + 3) { this.progIdx = this.pidx; this.progT = this.T; }
      const R = this.cfg.ROBOT.R, end = Math.min(this.path.length, this.pidx + 20);
      let blocked = false;
      for (let i = this.pidx; i < end; i++) if (this.per.sdfStatic(this.path[i][0], this.path[i][1]) < R) { blocked = true; break; }
      const stuck = !this.nav && this.T - this.progT > 6.0;          // навигатор болса, тұрып қалуды өзі шешеді
      if (stuck) { this.recoverUntil = this.T + 1.5; this.recoveries++; }
      if (blocked || stuck) {
        this.lastReplan = this.T;
        const p = astar((x, y) => this.per.sdfStatic(x, y), [this.x, this.y], this.w.goal, this.cfg);
        if (p) { this.path = p; this.pidx = 0; this.progIdx = 0; this.progT = this.T; this.replans++; this.band = null; this.tBand = null; }
      }
    }
    lookahead(dist) {
      const P = this.path, lo = this.pidx, hi = Math.min(P.length, lo + 40);
      let bi = lo, bd = Infinity;
      for (let i = lo; i < hi; i++) { const d = hyp(P[i][0] - this.x, P[i][1] - this.y); if (d < bd) { bd = d; bi = i; } }
      this.pidx = bi;
      const j = Math.min(P.length - 1, bi + Math.floor(dist / 0.03));
      return [P[j], j];
    }

    // --- DWA: жылдамдықтар кеңістігінде іріктеу ---
    planDWA() {
      const RB = this.cfg.ROBOT, D = this.cfg.DWA, dt = this.cfg.SIM.dt, H = Math.round(D.horizon / dt);
      const vs = [], ws = [];
      const v0 = Math.max(RB.vmin, this.v - RB.av * dt), v1 = Math.min(RB.vmax, this.v + RB.av * dt);
      const w0 = Math.max(-RB.wmax, this.wz - RB.aw * dt), w1 = Math.min(RB.wmax, this.wz + RB.aw * dt);
      for (let i = 0; i < D.nv; i++) vs.push(v0 + (v1 - v0) * i / Math.max(D.nv - 1, 1));
      for (let i = 0; i < D.nw; i++) ws.push(w0 + (w1 - w0) * i / Math.max(D.nw - 1, 1));
      const [g] = this.lookahead(D.lookahead);
      const gd = hyp(this.w.goal[0] - this.x, this.w.goal[1] - this.y);
      const vcap = Math.min(RB.vmax, Math.sqrt(2 * RB.av * gd) + 0.005);
      const seg = this.path.slice(this.pidx, Math.min(this.path.length, this.pidx + 60));
      const cands = [];
      let best = null, bestS = -Infinity;
      for (const w of ws) for (const v of vs) {
        const feas = Math.abs(v) + Math.abs(w) * RB.b / 2 <= RB.vmax + 1e-9;
        let x = this.x, y = this.y, th = this.th, clear = 9; const pts = [];
        for (let k = 1; k <= H; k++) {
          th += w * dt; x += v * Math.cos(th) * dt; y += v * Math.sin(th) * dt;
          const c = this.per.sdf(x, y, k * dt) - RB.R; if (c < clear) clear = c;
          if (k % 2 === 0) pts.push(x, y);
        }
        const head = (Math.PI - Math.abs(wrap(Math.atan2(g[1] - y, g[0] - x) - th))) / Math.PI;
        let pd = Infinity; for (const p of seg) { const d = hyp(x - p[0], y - p[1]); if (d < pd) pd = d; }
        const adm = feas && clear > D.safety && v <= Math.sqrt(2 * Math.max(clear, 0) * RB.av) + 1e-6 && v <= vcap;
        const s = D.alpha * head + D.beta * Math.min(clear, 0.3) / 0.3 + D.gamma * v / RB.vmax - D.delta * Math.min(pd, 0.3) / 0.3;
        cands.push({ adm, pts });
        if (adm && s > bestS) { bestS = s; best = { v, w, pts }; }
      }
      const step = Math.max(1, Math.floor(cands.length / 21));
      const fan = cands.filter((_, i) => i % step === 0).map(c => [c.adm ? 1 : 0].concat(c.pts));
      if (!best) {
        const e = wrap(Math.atan2(g[1] - this.y, g[0] - this.x) - this.th);
        this.viz = { fan, best: [] };
        return [0, Math.sign(e || 1) * RB.wmax * 0.5];
      }
      this.viz = { fan, best: best.pts };
      return [best.v, best.w];
    }

    // --- TEB: уақыт аралықтары бар серпімді таспа ---
    timing(B, final, tPrev) {
      const RB = this.cfg.ROBOT, n = B.length - 1, Ls = [], vlim = [];
      let prevH = this.th;
      for (let i = 0; i < n; i++) {
        const dx = B[i + 1][0] - B[i][0], dy = B[i + 1][1] - B[i][1];
        const L = Math.max(hyp(dx, dy), 1e-4), hd = Math.atan2(dy, dx);
        const kap = Math.abs(wrap(hd - prevH)) / L; prevH = hd;
        const tq = tPrev ? Math.min(tPrev[i + 1], 3) : 0;
        const clear = this.per.sdf(B[i + 1][0], B[i + 1][1], tq) - RB.R;
        let vl = RB.vmax / (1 + kap * RB.b / 2);                         // аяқ қадамы шегі
        vl = Math.min(vl, RB.wmax / Math.max(kap, 1e-6), 0.015 + Math.sqrt(2 * RB.av * Math.max(clear, 0)));
        Ls.push(L); vlim.push(vl);
      }
      const vp = new Array(n + 1).fill(0);
      vp[0] = Math.max(this.v, 0);
      for (let i = 0; i < n; i++) vp[i + 1] = Math.min(vlim[i], Math.sqrt(vp[i] ** 2 + 2 * RB.av * Ls[i]));   // үдеу
      if (final) vp[n] = 0;
      for (let i = n - 1; i >= 0; i--) vp[i] = Math.min(vp[i], Math.sqrt(vp[i + 1] ** 2 + 2 * RB.av * Ls[i])); // тежелу
      vp[0] = Math.max(this.v, 0);
      const t = [0];
      for (let i = 0; i < n; i++) t.push(t[i] + 2 * Ls[i] / Math.max(vp[i] + vp[i + 1], 1e-3));
      return [t, vp];
    }
    planTEB() {
      const RB = this.cfg.ROBOT, T = this.cfg.TEB, N = T.n;
      const [g, j] = this.lookahead(T.lookahead), final = j >= this.path.length - 1;
      if (!this.band) {
        let seg = this.path.slice(this.pidx, j + 1);
        if (seg.length < 2) seg = [[this.x, this.y], g];
        this.band = resampleN(seg, N);
      }
      let B = this.band; B[0] = [this.x, this.y]; B[N - 1] = [g[0], g[1]];
      B = resampleN(B, N);
      const seg = this.path.slice(this.pidx, Math.min(this.path.length, j + 10)), e = 0.01;
      let t = null;
      for (let it = 0; it < T.iters; it++) {
        if (it % 4 === 0) [t] = this.timing(B, final, this.tBand);
        const NB = B.map(p => p.slice());
        for (let i = 1; i < N - 1; i++) {
          const P = B[i], tt = Math.min(t[i], 3);
          let fx = T.w_smooth * ((B[i - 1][0] + B[i + 1][0]) / 2 - P[0]);
          let fy = T.w_smooth * ((B[i - 1][1] + B[i + 1][1]) / 2 - P[1]);
          if (seg.length > 1) {                                   // глобалды маршрутқа тартылу
            let bd = Infinity, q = null;
            for (const s of seg) { const d = hyp(P[0] - s[0], P[1] - s[1]); if (d < bd) { bd = d; q = s; } }
            fx += T.w_path * (q[0] - P[0]); fy += T.w_path * (q[1] - P[1]);
          }
          const s0 = this.per.sdf(P[0], P[1], tt), sx = this.per.sdf(P[0] + e, P[1], tt), sy = this.per.sdf(P[0], P[1] + e, tt);
          let gx = (sx - s0) / e, gy = (sy - s0) / e; const gn = Math.max(hyp(gx, gy), 1e-6); gx /= gn; gy /= gn;
          const c = s0 - RB.R;
          if (c < T.d_safe) { fx += T.w_obs * (T.d_safe - c) * gx; fy += T.w_obs * (T.d_safe - c) * gy; }
          NB[i] = [P[0] + T.step * fx, P[1] + T.step * fy];
        }
        B = NB;
      }
      this.band = B;
      const [tt, vp] = this.timing(B, final, this.tBand); this.tBand = tt;
      // таспа өтпейтін жерге тұрып қалса (аралық тым тар) - келесі циклде маршруттан қайта құрылады
      let bad = false;
      for (let i = 1; i < N; i++) if (this.per.sdf(B[i][0], B[i][1], 0) - RB.R < 0.005) { bad = true; break; }
      if (bad || tt[N - 1] > 4 * T.lookahead / RB.vmax) { this.band = null; this.tBand = null; }
      let k = 1; while (k < N - 1 && hyp(B[k][0] - this.x, B[k][1] - this.y) < 0.08) k++;
      const eA = wrap(Math.atan2(B[k][1] - this.y, B[k][0] - this.x) - this.th);
      if (Math.abs(eA) > 1.0) this.rotating = true; else if (Math.abs(eA) < 0.5) this.rotating = false;
      let v, w = clamp(T.k_w * eA, -RB.wmax, RB.wmax);
      if (this.rotating) v = 0;
      else {
        v = vp[1] * Math.cos(eA);
        const c0 = this.per.sdf(this.x, this.y, 0) - RB.R;
        v *= Math.min(1, Math.max(0.3, c0 / 0.10));                          // кедергіге жақын баяулау
      }
      this.viz = { band: B.map((p, i) => [p[0], p[1], tt[i]]) };
      return [v, w];
    }

    // --- қауіпсіздік қабаты (екі алгоритмге ортақ) ---
    rolloutClear(v, w, T) {
      const dt = this.cfg.SIM.dt, R = this.cfg.ROBOT.R;
      let x = this.x, y = this.y, th = this.th, c = 9;
      for (let k = 1; k <= Math.round((T || 1.5) / dt); k++) {
        th += w * dt; x += v * Math.cos(th) * dt; y += v * Math.sin(th) * dt;
        c = Math.min(c, this.per.sdf(x, y, k * dt) - R);
      }
      return c;
    }
    safety(v, w) {
      const RB = this.cfg.ROBOT;
      if (this.rolloutClear(v, w) >= 0) return [v, w];
      let best = [v, w], bs = -Infinity;
      for (const a of [RB.vmin, 0, RB.vmax / 2, RB.vmax]) for (let i = 0; i < 7; i++) {
        const [cv, cw] = legLimit(a, -RB.wmax + 2 * RB.wmax * i / 6, RB);
        const s = Math.min(this.rolloutClear(cv, cw), 0.05) - 0.05 * hyp((cv - v) / RB.vmax, (cw - w) / RB.wmax);
        if (s > bs) { bs = s; best = [cv, cw]; }
      }
      this.safetyCount++;
      return best;
    }

    step(tick) {
      if (this.done) return;
      const RB = this.cfg.ROBOT, dt = this.cfg.SIM.dt;
      if (hyp(this.w.goal[0] - this.x, this.w.goal[1] - this.y) < this.cfg.SIM.goal_tol) {
        this.done = true; this.ok = this.nc === 0; this.v = 0; this.wz = 0; return;
      }
      if (this.nav && this.nav.scanReq) { this.scanSeq = this.nav.scanReq.seq.slice(); this.nav.scanReq = null; }
      for (let q = 0; q < (this.cfg.US.radar.per_tick || 1); q++) {   // радар бір қадамда per_tick бұрышты өлшейді
        const ra = this.scanSeq.length ? this.scanSeq.shift() : this.seq[this.rk++ % this.seq.length];
        const m = this.per.sense(this, ra, this.w.t); this.radarAng = ra; this.us[0] = m.r;
        this.hits = q ? this.hits.concat(m.hits) : m.hits;
        this.scan[ra.toFixed(3)] = m.r;
      }
      if (this.cfg.REAR && this.cfg.REAR.on && this.per.mode !== "ideal") {   // артқы HC-SR04
        const c = Math.cos(this.th), s = Math.sin(this.th), Rr = this.cfg.REAR;
        const ox = this.x + c * Rr.x, oy = this.y + s * Rr.x, r = Math.min(Rr.rmax, this.per.raycast(ox, oy, this.th + Math.PI));
        this.rear = r;
        if (r < Rr.rmax - 1e-3) this.per.integrate(ox, oy, this.th + Math.PI, r, this.w.t);
      }
      const t0 = performance.now();
      let [v, w] = this.decide();
      this.tp += performance.now() - t0; this.k++;
      if (this.nav && this.nav.st === "NOPATH") { this.done = true; this.ok = false; }
      const wPrev = this.wz;
      this.v = clamp(v, this.v - RB.av * dt, this.v + RB.av * dt);
      this.wz = clamp(w, this.wz - RB.aw * dt, this.wz + RB.aw * dt);
      [this.v, this.wz] = legLimit(this.v, this.wz, RB);
      let va = this.v, wa = this.wz;
      if (this.noise) { va *= 1 + this.rnd.normal(0, 0.03); wa *= 1 + this.rnd.normal(0, 0.03); }
      this.th = wrap(this.th + wa * dt);
      this.x += va * Math.cos(this.th) * dt; this.y += va * Math.sin(this.th) * dt;
      const [pl, pr] = wheels(this.v, this.wz, RB);
      this.sl = pl; this.sr = pr;                                   // дөңгелек жылдамдығы, %
      this.phL = ((this.phL || 0) + pl / 100 * RB.vmax * dt / RB.wheel) % (2 * Math.PI);   // дөңгелек айналу бұрышы (сурет үшін)
      this.phR = ((this.phR || 0) + pr / 100 * RB.vmax * dt / RB.wheel) % (2 * Math.PI);
      this.L += Math.abs(va) * dt; this.T += dt; this.smooth += Math.abs(this.wz - wPrev);
      const c = this.w.sdfTrue(this.x, this.y) - RB.R;
      this.clear = c; this.dmin = Math.min(this.dmin, c);
      if (c < 0) { if (!this.inCol) this.nc++; this.inCol = true; } else this.inCol = false;
      let pd = Infinity; for (const p of this.path) { const d = hyp(p[0] - this.x, p[1] - this.y); if (d < pd) pd = d; }
      this.etrSum += pd;
      if (tick % 2 === 0) this.trail.push([this.x, this.y]);
      this.log.push([this.T, this.v, this.wz, c]);
      if (this.T >= this.cfg.SIM.t_max) { this.done = true; this.ok = false; }
    }
    // Шешім: навигатор (үш аймақ) + DWA/TEB + қауіпсіздік қабаты. Нақты робот режимінде де осы қолданылады
    decide() {
      const RB = this.cfg.ROBOT;
      const cmd = this.nav ? this.nav.update() : null;
      if (cmd && cmd.v !== undefined) {                            // навигатордың тікелей командасы (сканерлеу, бұрылу, шегіну)
        let v = cmd.v, w = cmd.w;
        if (v > 0 || w !== 0) [v, w] = this.safety(v, w);
        if (v === 0 && w === 0) { this.viz = { fan: [], best: [] }; }
        return legLimit(v, w, RB);
      }
      this.maybeReplan();
      let [v, w] = this.alg === "DWA" ? this.planDWA() : this.planTEB();
      if (this.T < this.recoverUntil) { v = RB.vmin; w = 0; }
      if (cmd && cmd.vcap !== undefined && v > cmd.vcap) v = cmd.vcap;
      [v, w] = legLimit(v, w, RB);
      return this.safety(v, w);
    }
    metrics() {
      const k = Math.max(this.k, 1), w = this.w;
      const direct = hyp(w.goal[0] - w.start[0], w.goal[1] - w.start[1]);
      return { L: this.L, Tm: this.T, tp: this.tp / k, dmin: this.dmin < 9 ? Math.max(this.dmin, -1) : 0, Nc: this.nc,
               eg: hyp(w.goal[0] - this.x, w.goal[1] - this.y), Rs: this.ok ? 100 : 0, etr: this.etrSum / k,
               eta: this.ok ? 100 * direct / Math.max(this.L, 1e-6) : 0, smooth: this.smooth / Math.max(this.T, 1e-6),
               esc: this.nav ? this.nav.escapes : 0, esz: sizeErr(this.nav) };
    }
  }

  // ===================== 5б. ҮШ АЙМАҚТЫ ГИБРИД НАВИГАЦИЯ =====================
  // Робот алдындағы жол дәлізінде (ені = робот + 2 × 3 см) ең жақын кедергіге дейінгі қашықтық dF өлшенеді (датчиктен).
  // Аймақтар: Z1 = max(15 см, v·1 с + 5 см), Z2 = 2·Z1, Z3 = Z2 + 20 см. Күйлер:
  //   FREE  (ЕРКІН)       — DWA/TEB A* маршрутымен жүреді
  //   OBS   (БАЙҚАУ)      — кедергі Z3-те: картаға белгілеу, қозғала ма тексеру, баяулау
  //   AVOID (АЙНАЛУ)      — тұрақты кедергі Z2-де: нысаналап сканерлеу -> енін өлшеу -> жақ таңдау -> A, B аралық мақсаттары
  //   YIELD (ЖОЛ БЕРУ)    — қозғалмалы кедергі: TTC < 3 с және CPA < 30 см
  //   SCAN  (ТОҚТА–ІЗДЕ)  — Z1-ге кірді не тұрып қалды: 180° сканерлеу -> ең бос бағыт -> бұрылу -> жүру
  //   BACK  (ШЕГІН)       — алдыңғы 180°-та бос бағыт жоқ: артқы HC-SR04-ке қарап шегіну
  //   NOPATH (ЖОЛ ЖОҚ)    — шығу әрекеттері шектен асты
  const NAV_NAMES = { FREE: "ЕРКІН", OBS: "БАЙҚАУ", AVOID: "АЙНАЛУ", YIELD: "ЖОЛ БЕРУ", SCAN: "ТОҚТА–ІЗДЕ", BACK: "ШЕГІН", NOPATH: "ЖОЛ ЖОҚ" };

  // Нүктелерді қашықтық бойынша топтау (бір кедергі = бір топ)
  function clusterPts(P, thr) {
    const lab = new Array(P.length).fill(-1), out = [];
    for (let i = 0; i < P.length; i++) {
      if (lab[i] >= 0) continue;
      const q = [i]; lab[i] = out.length; const g = [];
      while (q.length) {
        const a = q.pop(); g.push(P[a]);
        for (let j = 0; j < P.length; j++) if (lab[j] < 0 && hyp(P[a].x - P[j].x, P[a].y - P[j].y) < thr) { lab[j] = out.length; q.push(j); }
      }
      out.push(g);
    }
    return out;
  }
  // Нүктелер бұлтының бағдарланған тіктөртбұрышы (PCA). Сәуле енінің «жайылуы» көру бағытына перпендикуляр осьтен алынады
  function sizeOf(P, view, rmean, fov) {
    const n = P.length; let cx = 0, cy = 0;
    for (const p of P) { cx += p.x; cy += p.y; } cx /= n; cy /= n;
    let sxx = 0, syy = 0, sxy = 0;
    for (const p of P) { const dx = p.x - cx, dy = p.y - cy; sxx += dx * dx; syy += dy * dy; sxy += dx * dy; }
    const a = 0.5 * Math.atan2(2 * sxy, sxx - syy), ux = Math.cos(a), uy = Math.sin(a);
    let a0 = 9, a1 = -9, b0 = 9, b1 = -9;
    for (const p of P) {
      const dx = p.x - cx, dy = p.y - cy, u = dx * ux + dy * uy, v = -dx * uy + dy * ux;
      a0 = Math.min(a0, u); a1 = Math.max(a1, u); b0 = Math.min(b0, v); b1 = Math.max(b1, v);
    }
    const smear = 2 * rmean * Math.tan(fov / 2);
    const sa = Math.abs(Math.sin(view - a)), sb = Math.abs(Math.cos(view - a));      // осьтің көру бағытына перпендикулярлығы
    const L = Math.max(0.03, a1 - a0 - smear * sa), W = Math.max(0.03, b1 - b0 - smear * sb);
    return { x: cx + ux * (a0 + a1) / 2 - uy * (b0 + b1) / 2, y: cy + uy * (a0 + a1) / 2 + ux * (b0 + b1) / 2, a, L, W };
  }

  class Nav3 {
    constructor(bot) {
      this.b = bot; this.N = bot.cfg.NAV; this.st = "FREE"; this.sub = ""; this.t0 = 0; this.side = 0;
      this.escapes = 0; this.tracks = []; this.objs = []; this.lastSweep = -9; this.scanReq = null; this.scanUntil = 0;
      this.prog = { t: 0, d: 9, x: bot.x, y: bot.y }; this.lock = false; this.A = null; this.Bp = null;
      this.time = {}; this.events = []; this.dF = 9; this.zones = [0.15, 0.3, 0.5]; this.threat = null; this.yieldClear = 0;
    }
    get name() { return NAV_NAMES[this.st] || this.st; }
    go(st, msg, sub) {
      if (st !== this.st || (sub || "") !== this.sub) { this.st = st; this.sub = sub || ""; this.t0 = this.b.T; if (msg) this.events.push([this.b.T, NAV_NAMES[st], msg]); }
    }
    // Роботтың алдындағы дәлізде ең жақын кедергіге дейінгі қашықтық (датчиктен), м
    frontDist(zmax) {
      const b = this.b, RB = b.cfg.ROBOT, hw = RB.wid / 2 + 0.03, c = Math.cos(b.th), s = Math.sin(b.th), f = RB.len / 2;
      for (let d = 0; d <= zmax; d += 0.02) {
        const fx = b.x + c * (f + d), fy = b.y + s * (f + d);
        for (const o of [-hw, 0, hw]) if (b.per.sdf(fx - s * o, fy + c * o, 0) < 0.01) return d;
      }
      return 9;
    }
    freeLen(ang, maxL) {
      const b = this.b, R = b.cfg.ROBOT.wid / 2 + 0.03; let L = 0;
      for (let q = 0.05; q <= (maxL || 1.0) + 1e-9; q += 0.05) {
        if (b.per.sdf(b.x + Math.cos(ang) * q, b.y + Math.sin(ang) * q, 0) - R < 0.02) break;
        L = q;
      }
      return L;
    }
    // Әр сканерлеуде (0,8 с) кедергілерді топтап, алдыңғы сканерлеумен салыстыру: қозғалмалы ма, өлшемі қандай
    track() {
      const b = this.b, T = b.T, N = this.N, w = b.w;
      if (b.per.mode === "ideal") {
        this.tracks = w.D.map(d => ({ x: d.x, y: d.y, vx: d.vx, vy: d.vy, r: d.r, dyn: hyp(d.vx, d.vy) > 0.01 }));
        return;
      }
      if (T - this.lastSweep < 0.8) return;
      const dt = T - this.lastSweep; this.lastSweep = T;
      const R = b.per.reads.filter(p => p.t > b.w.t - 0.85);
      const cl = clusterPts(R, 0.08).filter(g => g.length >= 2);
      const used = new Set();
      for (const g of cl) {
        let cx = 0, cy = 0, rr = 0; for (const p of g) { cx += p.x; cy += p.y; } cx /= g.length; cy /= g.length;
        for (const p of g) rr = Math.max(rr, hyp(p.x - cx, p.y - cy));
        let best = null, bd = 0.3;
        for (const k of this.tracks) { if (used.has(k)) continue; const d = hyp(k.x - cx, k.y - cy); if (d < bd) { bd = d; best = k; } }
        if (best && dt < 2) {
          // қозғалыс өлшемі: жаңа нүктелердің ескі нүктелерге дейінгі қашықтығының медианасы (ұзын қабырғаның центрі жылжығанын қозғалыс деп санамау үшін)
          const md = [];
          for (const p of g) { let m = 9; for (const q of (best.last || [])) m = Math.min(m, hyp(p.x - q.x, p.y - q.y)); md.push(m); }
          md.sort((a, b) => a - b);
          const moved = md.length ? md[md.length >> 1] : 0;
          let vx = (cx - best.x) / dt, vy = (cy - best.y) / dt;
          if (moved < 0.05) { vx = 0; vy = 0; }
          const sp = hyp(vx, vy);
          best.vx = 0.5 * best.vx + 0.5 * vx; best.vy = 0.5 * best.vy + 0.5 * vy;
          best.score = clamp(best.score + (sp > N.dyn_v ? 1 : -1), 0, 3); best.dyn = best.score >= 2;
          if (!best.dyn) { best.vx *= 0.5; best.vy *= 0.5; }
          Object.assign(best, { x: cx, y: cy, r: Math.max(0.04, rr), seen: T, last: g });
          if (!best.dyn) { best.still = best.still || T; best.pts = (best.pts || []).concat(g).slice(-160); } else { best.still = 0; best.pts = []; }
          used.add(best);
        } else {
          const k = { x: cx, y: cy, vx: 0, vy: 0, r: Math.max(0.04, rr), score: 0, dyn: false, seen: T, born: T, still: T, pts: g.slice(), last: g };
          this.tracks.push(k); used.add(k);
        }
      }
      for (const k of this.tracks) if (!used.has(k) && k.dyn) { k.x += k.vx * dt; k.y += k.vy * dt; }   // көрінбесе де болжаймыз
      this.tracks = this.tracks.filter(k => T - k.seen < (k.dyn ? 3.0 : 2.0));
      for (const k of this.tracks) if (k.dyn)                         // қозғалмалы кедергінің ескі нүктелері картада «қабырға» болып қалмасын
        b.per.pts = b.per.pts.filter(p => hyp(p.x - k.x, p.y - k.y) > k.r + 0.06 || p.t > b.w.t - 0.3);
      b.per.tracks = this.tracks;
      // Өлшем: 5 с бойы орнынан жылжымаған кедергі "тұрақты" болып, өлшемі есептеледі
      for (const k of this.tracks) {
        if (k.dyn || !k.pts || k.pts.length < 6) continue;
        k.static = T - (k.still || T) >= N.still;
        if (k.static) b.per.addPerm(k.pts, b.w.t);                    // 5 с қозғалмаған кедергі картаға тұрақты жазылады
        // Объект: әр түрлі бұрыштан көрген нүктелерді жинап, өлшемін есептейміз (бір кедергі = бір объект)
        const near = o => k.pts.some(p => o.pts.some(q => hyp(p.x - q.x, p.y - q.y) < 0.07));
        const hit = this.objs.filter(near);
        let o = hit[0];
        for (const h of hit.slice(1)) { o.pts = o.pts.concat(h.pts); this.objs.splice(this.objs.indexOf(h), 1); }   // бір кедергінің бөліктерін біріктіру
        if (!o) { o = { id: this.objs.length + 1, pts: [] }; this.objs.push(o); }
        for (const p of k.pts) if (!o.pts.some(q => hyp(q.x - p.x, q.y - p.y) < 0.015)) o.pts.push(p);
        if (o.pts.length > 300) o.pts = o.pts.slice(-300);
        const rm = o.pts.reduce((a, p) => a + p.r, 0) / o.pts.length;
        const sz = sizeOf(o.pts, Math.atan2(k.y - b.y, k.x - b.x), rm, b.cfg.US.fov);
        Object.assign(o, sz, { n: o.pts.length, static: k.static, t: T });
        o.major = Math.max(sz.L, sz.W); o.minor = Math.min(sz.L, sz.W); o.depthSeen = o.minor > 0.05;
        if (b.per.mode !== "robot") o.truth = trueSize(b.w, sz.x, sz.y);
      }
    }
    // Қозғалмалы кедергілер: соқтығысуға дейінгі уақыт (TTC) және ең жақын өту қашықтығы (CPA)
    threats() {
      const b = this.b, N = this.N, vx = b.v * Math.cos(b.th), vy = b.v * Math.sin(b.th); let worst = null;
      for (const k of this.tracks) {
        if (!k.dyn) continue;
        const px = k.x - b.x, py = k.y - b.y, rvx = k.vx - vx, rvy = k.vy - vy, v2 = rvx * rvx + rvy * rvy;
        const dist = hyp(px, py) - k.r - b.cfg.ROBOT.R;
        if (dist > this.zones[2] + 0.4) continue;
        const ttc = v2 > 1e-6 ? -(px * rvx + py * rvy) / v2 : 99;
        const cpa = ttc > 0 ? hyp(px + rvx * ttc, py + rvy * ttc) - k.r - b.cfg.ROBOT.R : dist;
        const ov2 = k.vx * k.vx + k.vy * k.vy, ts = ov2 > 1e-6 ? -(px * k.vx + py * k.vy) / ov2 : 99;   // робот тоқтап тұрса
        const cpaStill = ts > 0 ? hyp(px + k.vx * ts, py + k.vy * ts) - k.r - b.cfg.ROBOT.R : dist;
        if ((ttc > 0 && ttc < N.ttc && cpa < N.cpa) || dist < this.zones[0]) {
          if (!worst || dist < worst.dist) worst = { k, ttc, cpa, dist, cpaStill };
        }
      }
      return worst;
    }
    // Алдағы кедергінің роботқа қатысты жиектері (x — алға, y — солға), торлап іздеу
    obstacleAhead(zmax) {
      const b = this.b, RB = b.cfg.ROBOT, c = Math.cos(b.th), s = Math.sin(b.th), f = RB.len / 2, cells = [];
      for (let x = 0; x <= zmax; x += 0.03) for (let y = -0.7; y <= 0.7001; y += 0.03) {
        const wx = b.x + c * (f + x) - s * y, wy = b.y + s * (f + x) + c * y;
        if (b.per.sdf(wx, wy, 0) < 0.015) cells.push({ x, y });
      }
      if (!cells.length) return null;
      const hw = RB.wid / 2 + 0.03;
      let seed = null; for (const q of cells) if (Math.abs(q.y) <= hw && (!seed || q.x < seed.x)) seed = q;
      if (!seed) return null;
      const g = clusterPts(cells, 0.05).find(gr => gr.includes(seed));
      let yL = -9, yR = 9, xn = 9, xf = -9;
      for (const q of g) { yL = Math.max(yL, q.y); yR = Math.min(yR, q.y); xn = Math.min(xn, q.x); xf = Math.max(xf, q.x); }
      return { yL, yR, xn, xf, wide: yL > 0.68 || yR < -0.68, width: yL - yR, depth: xf - xn };
    }
    toWorld(px, py) { const b = this.b, c = Math.cos(b.th), s = Math.sin(b.th), f = b.cfg.ROBOT.len / 2; return [b.x + c * (f + px) - s * py, b.y + s * (f + px) + c * py]; }
    segFree(P, need) {
      for (let i = 0; i + 1 < P.length; i++) {
        const L = hyp(P[i + 1][0] - P[i][0], P[i + 1][1] - P[i][1]), n = Math.max(1, Math.ceil(L / 0.04));
        for (let k = (i ? 0 : 3); k <= n; k++) {
          const x = P[i][0] + (P[i + 1][0] - P[i][0]) * k / n, y = P[i][1] + (P[i + 1][1] - P[i][1]) * k / n;
          if (this.b.per.sdf(x, y, 0) < need) return false;
        }
      }
      return true;
    }
    // Жақ таңдау: екі жиектің қайсысы бос (кемінде 50 см) және мақсатқа жақын; бұрынғы жақ артық бағаланады
    planAvoid() {
      const b = this.b, RB = b.cfg.ROBOT, N = this.N, ob = this.obstacleAhead(this.zones[1] + 0.35);
      if (!ob) return false;
      const c = RB.wid / 2 + N.clear, need = RB.wid / 2 + 0.03, cand = [];
      for (const sd of [1, -1]) {
        const ye = sd > 0 ? ob.yL : ob.yR, ya = ye + sd * c;
        if (Math.abs(ya) > 0.9) continue;
        const A = this.toWorld(Math.max(ob.xn - 0.02, 0.02), ya), B = this.toWorld(ob.xf + c, ya);
        const P = [[b.x, b.y], A, B];
        if (!this.segFree(P, need)) continue;
        const sc = -hyp(b.w.goal[0] - B[0], b.w.goal[1] - B[1]) + (sd === this.side ? 0.15 : 0);
        cand.push({ sd, A, B, sc, ob });
      }
      if (!cand.length) return false;
      cand.sort((p, q) => q.sc - p.sc);
      const k = cand[0];
      this.side = k.sd; this.A = k.A; this.Bp = k.B; this.ob = k.ob;
      const tail = astar((x, y) => b.per.sdfStatic(x, y), k.B, b.w.goal, b.cfg) || [k.B, b.w.goal];
      b.path = resample([[b.x, b.y], k.A, k.B], 0.03).concat(tail.slice(1));
      b.pidx = 0; b.progIdx = 0; b.progT = b.T; b.band = null; b.tBand = null; b.replans++;
      this.lock = true;
      return true;
    }
    bestHeading() {
      const b = this.b, gA = Math.atan2(b.w.goal[1] - b.y, b.w.goal[0] - b.x), rearSeen = typeof b.rear === "number";
      let best = null;
      for (let a = -180; a < 180; a += 10) {
        const ang = wrap(b.th + a * Math.PI / 180), L = this.freeLen(ang, 1.0);
        if (L < 0.35) continue;
        const behind = Math.abs(a) > 100 ? (rearSeen ? 0.15 : 0.6) : 0;
        const sc = Math.min(L, 1) + 0.45 * Math.cos(wrap(ang - gA)) - behind - 0.002 * Math.abs(a);
        if (!best || sc > best.s) best = { s: sc, ang, L, a };
      }
      return best;
    }
    replan() {
      const b = this.b;
      const p = astar((x, y) => b.per.sdfStatic(x, y), [b.x, b.y], b.w.goal, b.cfg);
      if (p) { b.path = p; b.pidx = 0; b.progIdx = 0; b.progT = b.T; b.band = null; b.tBand = null; b.replans++; }
      b.lastReplan = b.T; this.lock = false; this.A = this.Bp = null;
    }
    requestScan(a0, a1, step) {
      const seq = []; for (let a = a0; a <= a1 + 1e-9; a += step) seq.push(a * Math.PI / 180);
      this.scanReq = { a0, a1, step, seq }; this.scanUntil = this.b.T + seq.length * 0.075 + 0.5;
    }
    escStart(why) {
      this.escapes++;
      if (this.escapes > this.N.max_esc) { this.go("NOPATH", `${this.N.max_esc} рет шығуға тырыстым, жол табылмады`); return; }
      this.go("SCAN", why + ": 180° сканерлеймін", "scan"); this.requestScan(-90, 90, 10); this.lock = true;
    }
    // Негізгі қадам: команда {v, w} не null (null — DWA/TEB жоспарласын), vcap — жылдамдық шегі
    update() {
      const b = this.b, N = this.N, RB = b.cfg.ROBOT, T = b.T, el = T - this.t0;
      this.time[this.st] = (this.time[this.st] || 0) + b.cfg.SIM.dt;
      const z1 = Math.max(N.z1, Math.abs(b.v) * N.z_t + 0.05), z2 = 2 * z1, z3 = z2 + 0.2;
      this.zones = [z1, z2, z3];
      this.track();
      const dF = this.dF = this.frontDist(z3 + 0.15), dg = hyp(b.w.goal[0] - b.x, b.w.goal[1] - b.y);
      const goalFirst = dF < 9 && dg < dF + RB.len / 2 + 0.05;                   // мақсат кедергіден бұрын: аймақтар елемейді
      if (this.st === "NOPATH") return { v: 0, w: 0, stop: true };
      const th = this.threats();
      if (th && th.cpaStill < 0.06 && (this.st === "SCAN" || this.st === "BACK" || (this.st === "AVOID" && this.sub === "focus"))) {
        this.replan(); this.go("YIELD", "қозғалмалы кедергі келе жатыр: тоқтамай қашамын");   // тұрып қалсақ соғады
      }
      // --- арнайы күйлер (командамен басқарылады) ---
      if (this.st === "SCAN") {
        if (this.sub === "scan") {
          if (T < this.scanUntil) return { v: 0, w: 0 };
          const h = this.bestHeading();
          if (!h) { this.go("BACK", "алдыңғы жақтың бәрі жабық: шегінемін"); return { v: 0, w: 0 }; }
          this.head = h; this.go("SCAN", `бос бағыт ${h.a > 0 ? "солға " : h.a < 0 ? "оңға " : "алға "}${Math.abs(h.a)}°, бос жол ${(h.L * 100).toFixed(0)} см`, "turn");
          return { v: 0, w: 0 };
        }
        if (this.sub === "turn") {
          const e = wrap(this.head.ang - b.th);
          if (Math.abs(e) < 0.12 || el > 6) { this.go("SCAN", "", "go"); this.x0 = b.x; this.y0 = b.y; return { v: 0, w: 0 }; }
          return { v: 0, w: Math.sign(e) * clamp(Math.abs(2 * e), 0.7, Math.min(1.4, RB.wmax)) };
        }
        if (this.sub === "go") {
          const gone = hyp(b.x - this.x0, b.y - this.y0), need = clamp(this.head.L - 0.15, 0.2, 0.4);
          if (gone >= need || dF < z1 * 0.8 || el > 5) {
            this.replan(); this.go("FREE", "шықтым: маршрут қайта құрылды"); this.prog = { t: T, d: dg, x: b.x, y: b.y }; return null;
          }
          return { v: Math.min(0.10, N.v_free), w: clamp(1.5 * wrap(this.head.ang - b.th), -0.8, 0.8) };
        }
      }
      if (this.st === "BACK") {
        const blocked = typeof b.rear === "number" && b.rear < 0.15;
        if (el > 1.5 || blocked) { this.go("SCAN", blocked ? "артта кедергі: қайта сканерлеймін" : "шегіндім: қайта сканерлеймін", "scan"); this.requestScan(-90, 90, 10); return { v: 0, w: 0 }; }
        return { v: -0.08, w: 0 };
      }
      // --- қозғалмалы кедергі ---
      if (th && !goalFirst) {
        this.threat = th;
        if (this.st !== "YIELD") this.go("YIELD", `қозғалмалы кедергі: TTC ${th.ttc > 50 ? "—" : th.ttc.toFixed(1) + " с"}, CPA ${(Math.max(th.cpa, 0) * 100).toFixed(0)} см`);
        this.yieldClear = 0;
        if (T - this.t0 > 8) { this.escStart("жол берудің уақыты бітті"); return { v: 0, w: 0 }; }
        if (T >= this.scanUntil) {                                     // радар қозғалмалы кедергіні бақылайды
          const brg = Math.round(wrap(Math.atan2(th.k.y - b.y, th.k.x - b.x) - b.th) * 180 / Math.PI / 5) * 5;
          if (Math.abs(brg) < 100) this.requestScan(clamp(brg - 30, -90, 60), clamp(brg + 30, -60, 90), 10);
        }
        if (th.cpaStill < 0.06) return { vcap: N.v_free };          // тоқтап тұрсақ та соғады: DWA/TEB болжаммен қашады
        if (b.alg === "TEB") return { vcap: 0.06 };                    // TEB кедергінің болжанған орнын айналып өтеді
        return { v: 0, w: 0 };                                          // DWA тоқтап, жол береді
      }
      if (this.st === "YIELD") {
        this.yieldClear += b.cfg.SIM.dt;
        if (this.yieldClear < 1.5) return { v: 0, w: 0 };
        this.go("FREE", "кедергі өтіп кетті"); this.prog = { t: T, d: dg, x: b.x, y: b.y };
      }
      // --- тұрып қалу ---
      if (T - this.prog.t > N.stuck_t) {
        const moved = hyp(b.x - this.prog.x, b.y - this.prog.y), stuck = this.prog.d - dg < 0.08 && moved < 0.2;
        this.prog = { t: T, d: dg, x: b.x, y: b.y };
        if (stuck) { this.escStart("ілгері жылжымай тұр"); return { v: 0, w: 0 }; }
      }
      if (goalFirst) { if (this.st !== "FREE" && this.st !== "AVOID") this.go("FREE", "мақсат жақын"); return { vcap: N.v_free }; }
      // --- аймақтар ---
      if (dF < z2) {                                                   // алдағы кедергі қозғалмалы болса — тоқтамай, DWA/TEB болжаммен айналады
        const c = Math.cos(b.th), s = Math.sin(b.th), fx = b.x + c * (RB.len / 2 + dF), fy = b.y + s * (RB.len / 2 + dF);
        if (this.tracks.some(k => k.dyn && hyp(k.x - fx, k.y - fy) < k.r + 0.12)) return { vcap: N.v_avoid };
      }
      if (dF < z1) { this.escStart(`алдында ${(dF * 100).toFixed(0)} см`); return { v: 0, w: 0 }; }
      if (this.st === "AVOID") {
        if (this.sub === "focus") {
          if (T < this.scanUntil) return { v: 0, w: 0 };
          if (!this.planAvoid()) { this.escStart("айналатын жақ табылмады"); return { v: 0, w: 0 }; }
          const o = this.ob;
          this.go("AVOID", `кедергі ені ≈ ${(Math.max(0.03, o.width - 0) * 100).toFixed(0)} см: ${this.side > 0 ? "солынан" : "оңынан"} айналамын`, "go");
          return { v: 0, w: 0 };
        }
        const passed = this.Bp && hyp(b.x - this.Bp[0], b.y - this.Bp[1]) < 0.12;
        if (passed || el > 15) { this.replan(); this.go("FREE", passed ? "кедергіні айналып өттім" : "айналу уақыты бітті: қайта жоспарладым"); this.prog = { t: T, d: dg, x: b.x, y: b.y }; return { vcap: N.v_free }; }
        return { vcap: N.v_avoid };
      }
      if (dF < z2) {
        if (N.focus) { this.go("AVOID", `кедергі ${(dF * 100).toFixed(0)} см: нысаналап сканерлеймін`, "focus"); this.requestScan(-45, 45, 5); return { v: 0, w: 0 }; }
        if (!this.planAvoid()) { this.escStart("айналатын жақ табылмады"); return { v: 0, w: 0 }; }
        this.go("AVOID", `${this.side > 0 ? "солынан" : "оңынан"} айналамын`, "go"); return { vcap: N.v_avoid };
      }
      if (dF < z3) { if (this.st !== "OBS") this.go("OBS", `кедергі ${(dF * 100).toFixed(0)} см: байқаймын`); return { vcap: N.v_obs }; }
      if (this.st === "OBS" && dF < z3 + 0.1) return { vcap: N.v_obs };     // гистерезис
      if (this.st !== "FREE") this.go("FREE", "");
      return { vcap: N.v_free };
    }
  }
  // Модельдеуде бағалау үшін: нүктеге ең жақын картада жоқ кедергінің шын өлшемі
  function trueSize(w, x, y) {
    let best = null, bd = 0.25;
    for (const q of w.B) if (!q.m) { const d = sdfBoxes(x, y, [q]); if (d < bd) { bd = d; best = { L: 2 * Math.max(q.hw, q.hh), W: 2 * Math.min(q.hw, q.hh) }; } }
    for (const q of w.C) if (!q.m) { const d = hyp(x - q.x, y - q.y) - q.r; if (d < bd) { bd = d; best = { L: 2 * q.r, W: 2 * q.r }; } }
    return best;
  }

  // ===================== 6. МОДЕЛЬДЕУ =====================
  class Sim {
    constructor(sid, cfg, opts) {
      opts = opts || {};
      this.sid = sid; this.cfg = cfg; this.mode = opts.mode || "sensor";
      const seed = opts.seed || 0, jitter = !!opts.jitter, rnd = RNG(seed * 7919 + 13);
      this.world = new World(sid, cfg, jitter, rnd, opts.custom);
      if (jitter) { const [x, y, th] = this.world.start;
        this.world.start = [x + rnd.uniform(-0.04, 0.04), y + rnd.uniform(-0.04, 0.04), th + rnd.uniform(-0.15, 0.15)]; }
      this.path = astar((x, y) => this.world.sdfMap(x, y), this.world.start, this.world.goal, cfg) ||
                  [[this.world.start[0], this.world.start[1]], this.world.goal.slice()];
      this.bots = ALGS.map((a, i) => new Spider(a, this.world, this.path, this.mode, RNG(seed * 31 + i + 1), jitter, cfg));
      this.tick = 0;
    }
    get done() { return this.bots.every(b => b.done) || this.tick > this.cfg.SIM.t_max / this.cfg.SIM.dt + 5; }
    step() {
      if (this.done) return;
      for (const b of this.bots) b.step(this.tick);
      this.world.step(this.cfg.SIM.dt); this.tick++;
    }
    addObstacle(o) { this.world.addObstacle(o); }
    runToEnd() { while (!this.done) this.step(); return this; }
  }

  // Кедергі өлшемінің қатесі, см: бағаланған ені (ұзын жағы) мен шын өлшемнің айырмасы (орташа)
  function sizeErr(nav) {
    if (!nav) return 0;
    const o = nav.objs.filter(o => o.truth && o.n >= 10);
    if (!o.length) return 0;
    let s = 0; for (const q of o) s += Math.abs(q.major - q.truth.L);          // көрінген беттің ені (тереңдігі көбіне көрінбейді)
    return 100 * s / o.length;
  }
  const KEYS = [["L", "L, м"], ["Tm", "T_m, с"], ["tp", "t_p, мс"], ["dmin", "d_min, м"], ["Nc", "N_c"],
                ["eg", "e_g, м"], ["Rs", "R_s, %"], ["etr", "e_tr, м"], ["eta", "η_L, %"], ["smooth", "Тегістік, рад/с²"], ["esc", "Шығу саны"], ["esz", "Өлшем қатесі, см"]];

  root.V14 = { DEFAULTS, SCENARIOS, ALGS, KEYS, clone, wrap, clamp, RNG, World, Perception, Spider, Sim, astar, Nav3, NAV_NAMES, sizeOf,
               legLimit, wheels, strides: wheels, sdfBoxes, sdfCircles, resample, radarSeq };
})(typeof self !== "undefined" ? self : this);
