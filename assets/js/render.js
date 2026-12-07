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
    // Үш аймақты навигация: дәліздегі Z1/Z2/Z3, күй белгісі, аралық мақсаттар A/B, кедергі өлшемдері, қозғалмалы кедергілер
    nav(rb, alg, RB) {
      const n = rb.nav; if (!n) return;
      const g = this.g, S = this.S, c = Math.cos(rb.th), s = Math.sin(rb.th), f = RB.len / 2, hw = RB.wid / 2 + 0.03;
      const P = (fx, fy) => [this.X(rb.x + c * fx - s * fy), this.Y(rb.y + s * fx + c * fy)];
      // Аймақтар радар орнынан шығатын секторлар болып салынады (±span): Z3 жасыл, Z2 сары, Z1 қызыл
      const zc = ["rgba(34,197,94,.14)", "rgba(245,158,11,.22)", "rgba(239,68,68,.30)"], zs = ["rgba(34,197,94,.6)", "rgba(245,158,11,.7)", "rgba(239,68,68,.8)"];
      const span = (rb.cfg && rb.cfg.US.radar.span) || Math.PI / 3, [ox, oy] = P(f, 0);
      for (let i = 2; i >= 0; i--) {
        const L = n.zones[i] * S;
        g.beginPath(); g.moveTo(ox, oy); g.arc(ox, oy, L, -(rb.th + span), -(rb.th - span)); g.closePath();
        g.fillStyle = zc[2 - i]; g.fill(); g.strokeStyle = zs[2 - i]; g.lineWidth = 1; g.setLineDash([4, 3]); g.stroke(); g.setLineDash([]);
      }
      if (n.dF < 9) {                                                   // ең жақын кедергі: дәліздегі қашықтық
        g.beginPath(); g.arc(ox, oy, n.dF * S, -(rb.th + 0.25), -(rb.th - 0.25)); g.strokeStyle = "#ef4444"; g.lineWidth = 2.5; g.stroke();
      }
      for (const [pt, lab] of [[n.A, "A"], [n.Bp, "B"]]) if (pt && n.st === "AVOID") {
        const x = this.X(pt[0]), y = this.Y(pt[1]);
        g.beginPath(); g.moveTo(x, y - 7); g.lineTo(x + 7, y); g.lineTo(x, y + 7); g.lineTo(x - 7, y); g.closePath();
        g.fillStyle = "#a855f7"; g.fill();
        g.fillStyle = "#e9d5ff"; g.font = "700 11px Segoe UI, sans-serif"; g.textAlign = "left"; g.fillText(lab, x + 9, y + 4);
      }
      for (const o of n.objs) {
        if (o.n < 10) continue;
        const ux = Math.cos(o.a), uy = Math.sin(o.a), q = [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([a, b]) =>
          [this.X(o.x + ux * a * o.L / 2 - uy * b * o.W / 2), this.Y(o.y + uy * a * o.L / 2 + ux * b * o.W / 2)]);
        g.beginPath(); g.moveTo(...q[0]); for (const p of q.slice(1)) g.lineTo(...p); g.closePath();
        g.strokeStyle = "#c084fc"; g.lineWidth = 1.5; g.setLineDash([5, 3]); g.stroke(); g.setLineDash([]);
        const txt = o.depthSeen ? `${(o.major * 100).toFixed(0)}×${(o.minor * 100).toFixed(0)} см` : `ені ${(o.major * 100).toFixed(0)} см`;
        g.font = "600 11px Segoe UI, sans-serif"; g.textAlign = "center";
        const tx = this.X(o.x), ty = this.Y(o.y) - Math.max(o.L, o.W) * S / 2 - 8, tw = g.measureText(txt).width + 8;
        g.fillStyle = "rgba(20,14,40,.85)"; g.fillRect(tx - tw / 2, ty - 11, tw, 15);
        g.fillStyle = "#e9d5ff"; g.fillText(txt, tx, ty);
      }
      for (const k of n.tracks) if (k.dyn) {
        const x = this.X(k.x), y = this.Y(k.y);
        g.beginPath(); g.arc(x, y, Math.max(4, k.r * S), 0, 2 * Math.PI); g.strokeStyle = "#f43f5e"; g.lineWidth = 1.5; g.stroke();
        g.beginPath(); g.moveTo(x, y); g.lineTo(x + k.vx * 2 * S, y - k.vy * 2 * S); g.strokeStyle = "#f43f5e"; g.lineWidth = 2; g.stroke();
      }
      const lab = n.name + (n.st === "AVOID" && n.side ? (n.side > 0 ? " · сол" : " · оң") : "");
      g.font = "700 11px Segoe UI, sans-serif"; g.textAlign = "center";
      const bx = this.X(rb.x), by = this.Y(rb.y) - RB.R * S - 12, bw = g.measureText(lab).width + 12;
      const bc = { FREE: "#16a34a", OBS: "#22c55e", AVOID: "#d97706", YIELD: "#e11d48", SCAN: "#dc2626", BACK: "#b91c1c", NOPATH: "#6b7280" }[n.st] || "#334155";
      roundRect(g, bx - bw / 2, by - 12, bw, 17, 8); g.fillStyle = bc; g.fill();
      g.fillStyle = "#fff"; g.fillText(lab, bx, by + 1);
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
      drawRover(g, this.X(rb.x), this.Y(rb.y), rb.th, rb.phL || 0, rb.phR || 0, COL[alg], S, rb.radarAng || 0);
    }
  }

  // 4 дөңгелекті робот (суреттегідей): мөлдір акрил шасси, 4 сары мотор + қара дөңгелек, артында батарея қорабы
  // мен L298N, ортасында ESP32 шилдпен, алдында SG90 үстіндегі VL53L0X (ra — серво бұрышы), оң алдында MPU-6050.
  // phL / phR — сол / оң дөңгелектің айналу бұрышы, color — алгоритм түсі (шассидің жиегі)
  function drawRover(g, x, y, th, phL, phR, color, k, ra) {
    g.save(); g.translate(x, y); g.rotate(-th);
    const R = (x0, y0, w, h, c, r) => { g.fillStyle = c; if (r) { roundRect(g, x0 * k, -(y0 + h) * k, w * k, h * k, r * k); g.fill(); } else g.fillRect(x0 * k, -(y0 + h) * k, w * k, h * k); };
    // дөңгелектер (протекторы айналады)
    for (const [wx, wy, ph] of [[0.072, 0.083, phL], [-0.072, 0.083, phL], [0.072, -0.083, phR], [-0.072, -0.083, phR]]) {
      R(wx - 0.033, wy - 0.014, 0.066, 0.028, "#111827", 0.006);
      g.strokeStyle = "#4b5563"; g.lineWidth = Math.max(1, 0.002 * k);
      const step = 0.011, off = ((ph || 0) * 0.0325) % step;
      for (let t = -0.033 + ((off + step) % step); t < 0.033; t += step) {
        g.beginPath(); g.moveTo((wx + t) * k, -(wy - 0.012) * k); g.lineTo((wx + t) * k, -(wy + 0.012) * k); g.stroke();
      }
    }
    // шасси: акрил тақта, алды дөңгелектенген
    g.beginPath();
    g.moveTo(-0.13 * k, -0.068 * k); g.lineTo(0.07 * k, -0.068 * k);
    g.quadraticCurveTo(0.135 * k, -0.068 * k, 0.135 * k, 0); g.quadraticCurveTo(0.135 * k, 0.068 * k, 0.07 * k, 0.068 * k);
    g.lineTo(-0.13 * k, 0.068 * k); g.closePath();
    g.fillStyle = "rgba(222,190,140,.92)"; g.fill();
    g.strokeStyle = color; g.lineWidth = Math.max(1.5, 0.004 * k); g.stroke();
    // сары моторлар
    for (const [mx, my] of [[0.072, 0.05], [-0.072, 0.05], [0.072, -0.05], [-0.072, -0.05]]) R(mx - 0.024, my - 0.012, 0.048, 0.024, "#facc15", 0.003);
    R(-0.128, -0.05, 0.05, 0.1, "#18181b", 0.004);                                   // батарея қорабы
    R(-0.075, -0.024, 0.044, 0.048, "#dc2626", 0.003);                               // L298N
    R(-0.068, -0.014, 0.016, 0.028, "#111827");                                      //   радиатор
    R(-0.02, -0.036, 0.075, 0.072, "#1f2937", 0.004);                                // ESP32 шилд
    R(-0.008, -0.022, 0.05, 0.044, "#0b1220", 0.002);                                //   ESP32
    g.fillStyle = color; g.beginPath(); g.arc(0.017 * k, 0, 0.008 * k, 0, 2 * Math.PI); g.fill();
    g.fillStyle = "#ef4444"; g.beginPath(); g.arc(0.045 * k, 0.026 * k, 0.003 * k, 0, 2 * Math.PI); g.fill();
    R(0.08, -0.058, 0.02, 0.016, "#7c3aed", 0.002);                                  // MPU-6050
    R(0.085, -0.012, 0.024, 0.024, "#1d4ed8", 0.002);                                // SG90
    g.save(); g.translate(0.112 * k, 0); g.rotate(-(ra || 0));                        // VL53L0X сервода
    g.fillStyle = "#f8fafc"; g.fillRect(-0.004 * k, -0.016 * k, 0.012 * k, 0.032 * k);
    g.fillStyle = "#6d28d9"; g.fillRect(0.004 * k, -0.011 * k, 0.008 * k, 0.022 * k);
    g.fillStyle = "#020617"; g.beginPath(); g.arc(0.012 * k, 0, 0.0035 * k, 0, 2 * Math.PI); g.fill();
    g.restore();
    g.restore();
  }
  const drawSpider = drawRover;

  function miniRover(canvas, rb, alg) {
    const g = canvas.getContext("2d"), w = canvas.width;
    g.clearRect(0, 0, w, w); g.strokeStyle = "#24304d"; g.lineWidth = 1;
    for (let i = w / 8; i < w; i += w / 8) { g.beginPath(); g.moveTo(i, 0); g.lineTo(i, w); g.stroke(); g.beginPath(); g.moveTo(0, i); g.lineTo(w, i); g.stroke(); }
    drawRover(g, w / 2, w / 2, Math.PI / 2, rb.phL || 0, rb.phR || 0, COL[alg], w * 2.6, rb.radarAng || 0);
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

  root.Render = { Scene, drawRover, drawSpider, miniRover, miniSpider: miniRover, lineChart, barChart, COL, SOFT };
})(window);
