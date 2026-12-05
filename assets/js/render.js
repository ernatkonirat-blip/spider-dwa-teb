/* Канвасқа сурет салу: орта, паук-робот, сенсор конустары, DWA кандидаттары, TEB таспасы, графиктер. */
(function (root) {
  "use strict";
  const COL = { DWA: "#4f8cff", TEB: "#ff8a3d" };
  const SOFT = { DWA: "rgba(79,140,255,", TEB: "rgba(255,138,61," };

  function roundRect(g, x, y, w, h, r) {
    g.beginPath(); g.moveTo(x + r, y); g.arcTo(x + w, y, x + w, y + h, r); g.arcTo(x + w, y + h, x, y + h, r);
    g.arcTo(x, y + h, x, y, r); g.arcTo(x, y, x + w, y, r); g.closePath();
  }

  class Scene {
    constructor(canvas) { this.cv = canvas; this.g = canvas.getContext("2d"); this.PAD = 28; this.W = 3; this.H = 2; this.hatch = null; }
    fit(W, H) {
      this.W = W; this.H = H;
      const w = this.cv.parentElement.clientWidth, dpr = window.devicePixelRatio || 1;
      if (w <= 2 * this.PAD) return;                     // бет жасырын (ені 0) — өлшемді өзгертпейміз
      this.S = (w - 2 * this.PAD) / W;
      const h = H * this.S + 2 * this.PAD;
      this.cv.width = Math.round(w * dpr); this.cv.height = Math.round(h * dpr); this.cv.style.height = h + "px";
      this.g.setTransform(dpr, 0, 0, dpr, 0, 0); this.dpr = dpr;
    }
    X(x) { return this.PAD + x * this.S; }
    Y(y) { return this.PAD + (this.H - y) * this.S; }
    toWorld(px, py) { return [(px - this.PAD) / this.S, this.H - (py - this.PAD) / this.S]; }
    pattern() {
      if (this.hatch) return this.hatch;
      const p = document.createElement("canvas"); p.width = p.height = 8;
      const g = p.getContext("2d"); g.fillStyle = "#f3c58a"; g.fillRect(0, 0, 8, 8);
      g.strokeStyle = "#d97706"; g.lineWidth = 3;
      for (const [a, b, c, d] of [[-2, 10, 10, -2], [6, 10, 10, 6], [-2, 2, 2, -2]]) { g.beginPath(); g.moveTo(a, b); g.lineTo(c, d); g.stroke(); }
      return (this.hatch = this.g.createPattern(p, "repeat"));
    }
    floor() {
      const g = this.g, { W, H } = this;
      g.fillStyle = "#e7ebf2"; g.fillRect(0, 0, this.cv.width, this.cv.height);
      g.fillStyle = "#f8f9fc"; g.fillRect(this.X(0), this.Y(H), W * this.S, H * this.S);
      g.lineWidth = 1;
      for (let x = 0; x <= W + 1e-6; x += 0.25) { g.strokeStyle = Math.abs(x - Math.round(x)) < 1e-6 ? "#cfd6e2" : "#e5e9f0"; g.beginPath(); g.moveTo(this.X(x), this.Y(0)); g.lineTo(this.X(x), this.Y(H)); g.stroke(); }
      for (let y = 0; y <= H + 1e-6; y += 0.25) { g.strokeStyle = Math.abs(y - Math.round(y)) < 1e-6 ? "#cfd6e2" : "#e5e9f0"; g.beginPath(); g.moveTo(this.X(0), this.Y(y)); g.lineTo(this.X(W), this.Y(y)); g.stroke(); }
      g.strokeStyle = "#334155"; g.lineWidth = 3; g.strokeRect(this.X(0), this.Y(H), W * this.S, H * this.S);
      g.fillStyle = "#64748b"; g.font = "11px Segoe UI, sans-serif"; g.textAlign = "center";
      for (let x = 0; x <= W + 1e-6; x += 0.5) g.fillText(x.toFixed(1), this.X(x), this.Y(0) + 17);
      g.textAlign = "right";
      for (let y = 0.5; y <= H + 1e-6; y += 0.5) g.fillText(y.toFixed(1), this.X(0) - 7, this.Y(y) + 4);
    }
    obstacles(world, showDynPath) {
      const g = this.g, S = this.S;
      for (const b of world.B.slice(4)) {
        g.fillStyle = b.m ? "#475569" : this.pattern();
        roundRect(g, this.X(b.cx - b.hw), this.Y(b.cy + b.hh), 2 * b.hw * S, 2 * b.hh * S, 3); g.fill();
        if (!b.m) { g.strokeStyle = "#b45309"; g.lineWidth = 1.5; g.stroke(); }
      }
      for (const c of world.C) {
        g.beginPath(); g.arc(this.X(c.x), this.Y(c.y), c.r * S, 0, 2 * Math.PI);
        g.fillStyle = c.m ? "#475569" : this.pattern(); g.fill();
        if (!c.m) { g.strokeStyle = "#b45309"; g.lineWidth = 1.5; g.stroke(); }
      }
      if (showDynPath) for (const d of world.dyn) {
        g.setLineDash([6, 6]); g.strokeStyle = "rgba(168,85,247,.45)"; g.lineWidth = 1.5;
        g.beginPath(); g.moveTo(this.X(d.ax), this.Y(d.ay)); g.lineTo(this.X(d.bx), this.Y(d.by)); g.stroke(); g.setLineDash([]);
      }
      for (const d of world.D) {
        const x = this.X(d.x), y = this.Y(d.y), r = d.r * S;
        const gr = g.createRadialGradient(x - r * .3, y - r * .3, 2, x, y, r);
        gr.addColorStop(0, "#c084fc"); gr.addColorStop(1, "#7e22ce");
        g.beginPath(); g.arc(x, y, r, 0, 2 * Math.PI); g.fillStyle = gr; g.fill();
        const n = Math.hypot(d.vx, d.vy);
        if (n > 1e-6) this.arrow(this.X(d.x + d.vx / n * d.r * .2), this.Y(d.y + d.vy / n * d.r * .2), this.X(d.x + d.vx / n * (d.r + .07)), this.Y(d.y + d.vy / n * (d.r + .07)), "#7e22ce");
      }
    }
    arrow(x1, y1, x2, y2, c) {
      const g = this.g; g.strokeStyle = c; g.fillStyle = c; g.lineWidth = 2;
      g.beginPath(); g.moveTo(x1, y1); g.lineTo(x2, y2); g.stroke();
      const a = Math.atan2(y2 - y1, x2 - x1);
      g.beginPath(); g.moveTo(x2, y2); g.lineTo(x2 - 8 * Math.cos(a - .45), y2 - 8 * Math.sin(a - .45)); g.lineTo(x2 - 8 * Math.cos(a + .45), y2 - 8 * Math.sin(a + .45)); g.closePath(); g.fill();
    }
    goalStart(goal, start, R) {
      const g = this.g, S = this.S, [gx, gy] = goal;
      for (let k = 3; k >= 1; k--) { g.beginPath(); g.arc(this.X(gx), this.Y(gy), (0.02 + 0.03 * k) * S, 0, 2 * Math.PI); g.fillStyle = `rgba(22,163,74,${0.08 * k})`; g.fill(); }
      g.beginPath(); g.arc(this.X(gx), this.Y(gy), 0.025 * S, 0, 2 * Math.PI); g.fillStyle = "#16a34a"; g.fill();
      g.fillStyle = "#14532d"; g.font = "600 12px Segoe UI, sans-serif"; g.textAlign = "center";
      g.fillText("Мақсат", this.X(gx), this.Y(gy) - 0.11 * S);
      if (start) {
        g.strokeStyle = "#0f172a"; g.lineWidth = 1.5; g.setLineDash([3, 3]);
        g.beginPath(); g.arc(this.X(start[0]), this.Y(start[1]), R * S, 0, 2 * Math.PI); g.stroke(); g.setLineDash([]);
        g.fillStyle = "#334155"; g.fillText("Старт", this.X(start[0]), this.Y(start[1]) + R * S + 14);
      }
    }
    path(P, dash, alpha) {
      if (!P || P.length < 2) return;
      const g = this.g; g.strokeStyle = `rgba(22,163,74,${alpha || .8})`; g.lineWidth = 2; g.setLineDash(dash || [2, 5]);
      g.beginPath(); P.forEach((p, i) => i ? g.lineTo(this.X(p[0]), this.Y(p[1])) : g.moveTo(this.X(p[0]), this.Y(p[1]))); g.stroke(); g.setLineDash([]);
    }
    trail(T, alg) {
      if (T.length < 2) return;
      const g = this.g; g.strokeStyle = COL[alg]; g.lineWidth = 2.6; g.lineJoin = "round";
      g.beginPath(); T.forEach((p, i) => i ? g.lineTo(this.X(p[0]), this.Y(p[1])) : g.moveTo(this.X(p[0]), this.Y(p[1]))); g.stroke();
    }
    points(pts, t, memory, alg) {
      const g = this.g;
      for (const p of pts) {
        const a = Math.max(0.15, 0.95 - 0.8 * (t - p.t) / memory);
        g.fillStyle = SOFT[alg] + a.toFixed(2) + ")";
        g.beginPath(); g.arc(this.X(p.x), this.Y(p.y), 3, 0, 2 * Math.PI); g.fill();
      }
    }
    // Радар: кеудедегі SG90 үстіндегі бір HC-SR04. Соңғы толық сканерлеудің әр бұрышы күңгірт сектор,
    // ағымдағы сәуле жарқын, эхо доғамен белгіленеді
    cones(rb, us, U, alg) {
      const g = this.g, S = this.S, c = Math.cos(rb.th), s = Math.sin(rb.th), R = U.radar;
      const ox = rb.x + c * R.x - s * R.y, oy = rb.y + s * R.x + c * R.y, X = this.X(ox), Y = this.Y(oy);
      const half = Math.min(U.fov, R.step) / 2;
      for (const k in (rb.scan || {})) {
        const ma = +k, d = rb.scan[k], ang = rb.th + ma, L = Math.min(d, U.rmax), echo = d < U.rmax - 1e-3;
        g.beginPath(); g.moveTo(X, Y); g.arc(X, Y, L * S, -(ang + half), -(ang - half)); g.closePath();
        g.fillStyle = SOFT[alg] + ".07)"; g.fill();
        if (echo) { g.beginPath(); g.arc(X, Y, d * S, -(ang + half), -(ang - half)); g.strokeStyle = SOFT[alg] + ".55)"; g.lineWidth = 1.6; g.stroke(); }
      }
      const ang = rb.th + (rb.radarAng || 0), d = (us && us[0] != null) ? us[0] : U.rmax, echo = d < U.rmax - 1e-3, L = Math.min(d, U.rmax);
      g.beginPath(); g.moveTo(X, Y); g.arc(X, Y, L * S, -(ang + U.fov / 2), -(ang - U.fov / 2)); g.closePath();
      const gr = g.createRadialGradient(X, Y, 0, X, Y, L * S);
      gr.addColorStop(0, SOFT[alg] + ".38)"); gr.addColorStop(1, SOFT[alg] + ".06)");
      g.fillStyle = gr; g.fill();
      g.beginPath(); g.moveTo(X, Y); g.lineTo(X + Math.cos(ang) * L * S, Y - Math.sin(ang) * L * S);
      g.strokeStyle = SOFT[alg] + ".7)"; g.lineWidth = 1.2; g.stroke();
      if (echo) { g.beginPath(); g.arc(X, Y, d * S, -(ang + U.fov / 2), -(ang - U.fov / 2)); g.strokeStyle = COL[alg]; g.lineWidth = 2.5; g.stroke(); }
    }
    fan(rb, viz) {
      if (!viz || !viz.fan) return;
      const g = this.g;
      for (const tr of viz.fan) {
        g.strokeStyle = tr[0] ? "rgba(37,99,235,.38)" : "rgba(239,68,68,.35)"; g.lineWidth = 1.3;
        g.beginPath(); g.moveTo(this.X(rb.x), this.Y(rb.y));
        for (let i = 1; i < tr.length; i += 2) g.lineTo(this.X(tr[i]), this.Y(tr[i + 1]));
        g.stroke();
      }
      if (viz.best && viz.best.length) {
        g.strokeStyle = "#1d4ed8"; g.lineWidth = 3.2; g.beginPath(); g.moveTo(this.X(rb.x), this.Y(rb.y));
        for (let i = 0; i < viz.best.length; i += 2) g.lineTo(this.X(viz.best[i]), this.Y(viz.best[i + 1]));
        g.stroke();
      }
    }
    band(viz) {
      if (!viz || !viz.band) return;
      const g = this.g, B = viz.band, T = B[B.length - 1][2] || 1;
      g.strokeStyle = "rgba(234,88,12,.75)"; g.lineWidth = 2;
      g.beginPath(); B.forEach((p, i) => i ? g.lineTo(this.X(p[0]), this.Y(p[1])) : g.moveTo(this.X(p[0]), this.Y(p[1]))); g.stroke();
      B.forEach((p, i) => {
        const u = p[2] / T;
        g.beginPath(); g.arc(this.X(p[0]), this.Y(p[1]), i === 0 || i === B.length - 1 ? 4.5 : 3.6, 0, 2 * Math.PI);
        g.fillStyle = `hsl(${28 + 22 * u},95%,${50 + 12 * u}%)`; g.fill(); g.strokeStyle = "#7c2d12"; g.lineWidth = 1; g.stroke();
      });
      const l = B[B.length - 1];
      g.fillStyle = "#9a3412"; g.font = "600 11px ui-monospace, Consolas, monospace"; g.textAlign = "left";
      g.fillText("t=" + l[2].toFixed(1) + " с", this.X(l[0]) + 7, this.Y(l[1]) - 6);
    }
    robot(rb, alg, R, collided) {
      const g = this.g, S = this.S;
      if (collided) { g.beginPath(); g.arc(this.X(rb.x), this.Y(rb.y), (R + .02) * S, 0, 2 * Math.PI); g.fillStyle = "rgba(239,68,68,.25)"; g.fill(); }
      g.beginPath(); g.arc(this.X(rb.x), this.Y(rb.y), R * S, 0, 2 * Math.PI);
      g.strokeStyle = SOFT[alg] + ".6)"; g.lineWidth = 1.2; g.setLineDash([4, 3]); g.stroke(); g.setLineDash([]);
      drawSpider(g, this.X(rb.x), this.Y(rb.y), rb.th, rb.phase || 0, rb.sl || 0, rb.sr || 0, COL[alg], S, rb.radarAng || 0);
    }
  }

  // Паук-робот: дене (ESP32), 4 аяқ (иық + тізе SG90), кеудесінде радар: SG90 + бір HC-SR04 (ra — серво бұрышы)
  function drawSpider(g, x, y, th, ph, sl, sr, color, k, ra) {
    g.save(); g.translate(x, y); g.rotate(-th);
    const legs = [[0.035, 0.03, Math.PI * 0.28, "L", 0], [0.035, -0.03, -Math.PI * 0.28, "R", 1],
                  [-0.035, 0.03, Math.PI * 0.72, "L", 1], [-0.035, -0.03, -Math.PI * 0.72, "R", 0]];
    for (const [hx, hy, rest, side, pair] of legs) {
      const stride = (side === "L" ? sl : sr) * Math.PI / 180, p = ph + (pair ? Math.PI : 0);
      const swing = stride * Math.sin(p), lift = Math.max(0, Math.cos(p));
      const a = side === "L" ? rest - swing : rest + swing;
      const L1 = 0.045, L2 = 0.035 * (1 - 0.35 * lift);
      const kx = hx + Math.cos(a) * L1, ky = hy + Math.sin(a) * L1, fx = kx + Math.cos(a) * L2, fy = ky + Math.sin(a) * L2;
      g.lineCap = "round"; g.strokeStyle = "#1e293b"; g.lineWidth = 0.016 * k;
      g.beginPath(); g.moveTo(hx * k, -hy * k); g.lineTo(kx * k, -ky * k); g.stroke();
      g.lineWidth = 0.011 * k; g.strokeStyle = lift > .2 ? "#64748b" : "#0f172a";
      g.beginPath(); g.moveTo(kx * k, -ky * k); g.lineTo(fx * k, -fy * k); g.stroke();
      g.fillStyle = "#2563eb"; g.fillRect((hx - 0.011) * k, (-hy - 0.008) * k, 0.022 * k, 0.016 * k);
      g.beginPath(); g.arc(fx * k, -fy * k, 0.0065 * k, 0, 2 * Math.PI); g.fillStyle = lift > .2 ? "#94a3b8" : "#0f172a"; g.fill();
    }
    g.fillStyle = color; roundRect(g, -0.05 * k, -0.04 * k, 0.1 * k, 0.08 * k, 0.014 * k); g.fill();
    g.strokeStyle = "rgba(15,23,42,.55)"; g.lineWidth = 1.2; g.stroke();
    g.fillStyle = "rgba(15,23,42,.55)"; g.fillRect(-0.03 * k, -0.022 * k, 0.045 * k, 0.044 * k);
    g.fillStyle = "#ef4444"; g.beginPath(); g.arc(-0.012 * k, 0, 0.004 * k, 0, 2 * Math.PI); g.fill();
    g.fillStyle = "#1e3a8a"; g.fillRect(0.04 * k, -0.012 * k, 0.026 * k, 0.024 * k);          // радар сервосы (SG90)
    g.save(); g.translate(0.058 * k, 0); g.rotate(-(ra || 0));
    g.fillStyle = "#0e7490"; g.fillRect(0.002 * k, -0.02 * k, 0.012 * k, 0.04 * k);           // HC-SR04 тақтасы
    g.fillStyle = "#cbd5e1";
    g.beginPath(); g.arc(0.016 * k, -0.01 * k, 0.0062 * k, 0, 2 * Math.PI); g.fill();
    g.beginPath(); g.arc(0.016 * k, 0.01 * k, 0.0062 * k, 0, 2 * Math.PI); g.fill();
    g.restore();
    g.restore();
  }

  function miniSpider(canvas, rb, alg) {
    const g = canvas.getContext("2d"), w = canvas.width;
    g.clearRect(0, 0, w, w); g.strokeStyle = "#24304d"; g.lineWidth = 1;
    for (let i = w / 8; i < w; i += w / 8) { g.beginPath(); g.moveTo(i, 0); g.lineTo(i, w); g.stroke(); g.beginPath(); g.moveTo(0, i); g.lineTo(w, i); g.stroke(); }
    drawSpider(g, w / 2, w / 2, Math.PI / 2, rb.phase || 0, rb.sl || 0, rb.sr || 0, COL[alg], w * 5.7, rb.radarAng || 0);
  }

  // Уақыт графигі: series = [{color, t:[], y:[]}]
  function lineChart(canvas, series, lo, hi, tEnd, opts) {
    opts = opts || {};
    const dpr = window.devicePixelRatio || 1;
    if (canvas.width !== Math.round(canvas.clientWidth * dpr)) { canvas.width = Math.round(canvas.clientWidth * dpr); canvas.height = Math.round(canvas.clientHeight * dpr); }
    const g = canvas.getContext("2d"), w = canvas.width, h = canvas.height, p = 8 * dpr;
    g.clearRect(0, 0, w, h);
    const xx = t => p + (w - 2 * p) * t / Math.max(tEnd, 1e-6), yy = v => h - p - (h - 2 * p) * (Math.max(lo, Math.min(hi, v)) - lo) / (hi - lo);
    g.strokeStyle = "#24304d"; g.lineWidth = dpr;
    for (let i = 0; i <= 4; i++) { const v = lo + (hi - lo) * i / 4; g.beginPath(); g.moveTo(p, yy(v)); g.lineTo(w - p, yy(v)); g.stroke(); }
    g.strokeStyle = opts.zeroRed ? "#ef4444" : "#3b4a70"; g.beginPath(); g.moveTo(p, yy(0)); g.lineTo(w - p, yy(0)); g.stroke();
    g.fillStyle = "#8b97b3"; g.font = (10 * dpr) + "px Segoe UI, sans-serif"; g.textAlign = "left";
    g.fillText(String(+hi.toFixed(1)), p + 2, yy(hi) + 10 * dpr); g.fillText(String(+lo.toFixed(1)), p + 2, yy(lo) - 3 * dpr);
    for (const s of series) {
      if (!s.t.length) continue;
      g.strokeStyle = s.color; g.lineWidth = 2 * dpr; g.beginPath();
      s.t.forEach((t, i) => i ? g.lineTo(xx(t), yy(s.y[i])) : g.moveTo(xx(t), yy(s.y[i]))); g.stroke();
    }
  }

  // Бағаналы диаграмма: groups = ["S1","S2","S3"], data = {DWA:[..], TEB:[..]}, err = {DWA:[..],..}
  function barChart(canvas, title, groups, data, err) {
    const dpr = window.devicePixelRatio || 1;
    canvas.width = Math.round(canvas.clientWidth * dpr); canvas.height = Math.round(canvas.clientHeight * dpr);
    const g = canvas.getContext("2d"), w = canvas.width, h = canvas.height, pl = 34 * dpr, pb = 20 * dpr, pt = 34 * dpr, pr = 8 * dpr;
    const all = Object.keys(data).flatMap(k => data[k].map((v, i) => v + ((err && err[k][i]) || 0)));
    let hi = Math.max(1e-6, ...all), lo = Math.min(0, ...Object.values(data).flat());
    hi = hi * 1.1;
    const yy = v => h - pb - (h - pb - pt) * (v - lo) / (hi - lo);
    g.clearRect(0, 0, w, h);
    g.fillStyle = "#e6ebf5"; g.font = `600 ${12 * dpr}px Segoe UI, sans-serif`; g.textAlign = "left"; g.fillText(title, 4 * dpr, 14 * dpr);
    g.strokeStyle = "#24304d"; g.lineWidth = dpr; g.fillStyle = "#8b97b3"; g.font = `${10 * dpr}px Segoe UI, sans-serif`; g.textAlign = "right";
    for (let i = 0; i <= 3; i++) { const v = lo + (hi - lo) * i / 3; g.beginPath(); g.moveTo(pl, yy(v)); g.lineTo(w - pr, yy(v)); g.stroke(); g.fillText(Math.abs(v) >= 10 ? v.toFixed(0) : v.toFixed(2), pl - 4 * dpr, yy(v) + 3 * dpr); }
    const gw = (w - pl - pr) / groups.length, bw = gw * 0.3;
    groups.forEach((gname, i) => {
      ["DWA", "TEB"].forEach((a, j) => {
        const v = data[a][i], x = pl + gw * i + gw * 0.18 + j * (bw + gw * 0.04);
        g.fillStyle = COL[a]; g.fillRect(x, Math.min(yy(v), yy(0)), bw, Math.abs(yy(0) - yy(v)));
        if (err && err[a][i] > 0) { g.strokeStyle = "#cbd5e1"; g.beginPath(); g.moveTo(x + bw / 2, yy(v - err[a][i])); g.lineTo(x + bw / 2, yy(v + err[a][i])); g.stroke(); }
      });
      g.fillStyle = "#8b97b3"; g.textAlign = "center"; g.fillText(gname, pl + gw * i + gw / 2, h - 5 * dpr);
    });
  }

  root.Render = { Scene, drawSpider, miniSpider, lineChart, barChart, COL, SOFT };
})(window);
