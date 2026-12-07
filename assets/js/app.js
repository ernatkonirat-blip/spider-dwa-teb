/* Сайттың негізгі логикасы: беттер, симуляция, параметрлер, тәжірибелер сериясы. */
(function () {
  "use strict";
  const V = window.V14, R = window.Render, $ = id => document.getElementById(id);
  const ALGS = V.ALGS, COL = R.COL;

  // ===================== Беттер (hash бойынша) =====================
  const views = ["sim", "exp", "robot", "theory"];
  function route() {
    const v = (location.hash || "#sim").slice(1);
    const cur = views.includes(v) ? v : "sim";
    views.forEach(x => { $("view-" + x).hidden = x !== cur; });
    document.querySelectorAll("#nav a").forEach(a => a.classList.toggle("on", a.dataset.view === cur));
    if (cur === "sim") { resize(); }
    if (cur === "robot" && window.RobotPanel) window.RobotPanel.show();
    if (cur === "theory" && window.Theory) window.Theory.render();
    if (cur === "exp") resizeBars();
  }
  window.addEventListener("hashchange", route);

  // ===================== Параметрлер =====================
  const PARAMS = [
    ["4WD робот", "#4f8cff", [
      ["ROBOT", "vmax", "v max, см/с", 0.08, 0.50, 0.01, v => (v * 100).toFixed(0)],
      ["ROBOT", "wmax", "ω max, рад/с", 0.5, 4.0, 0.1, v => v.toFixed(1)],
      ["ROBOT", "av", "Үдеу a_v, м/с²", 0.1, 1.0, 0.05, v => v.toFixed(2)],
      ["ROBOT", "b", "Жол ені b, см", 0.10, 0.30, 0.005, v => (v * 100).toFixed(1)]]],
    ["Радар: SG90 + VL53L0X", "#0e7490", [
      ["US.radar", "span", "Сканерлеу ±, °", 20 * Math.PI / 180, 90 * Math.PI / 180, 5 * Math.PI / 180, v => (v * 180 / Math.PI).toFixed(0)],
      ["US.radar", "step", "Серво қадамы, °", 10 * Math.PI / 180, 45 * Math.PI / 180, 5 * Math.PI / 180, v => (v * 180 / Math.PI).toFixed(0)],
      ["US", "fov", "Сәуле бұрышы, °", 5 * Math.PI / 180, 40 * Math.PI / 180, Math.PI / 180, v => (v * 180 / Math.PI).toFixed(0)],
      ["US", "noise", "Шу σ, см", 0, 0.03, 0.001, v => (v * 100).toFixed(1)],
      ["US", "memory", "Нүктелер жады, с", 1, 15, 0.5, v => v.toFixed(1)],
      ["US", "rmax", "Көру қашықтығы, м", 0.3, 2.0, 0.05, v => v.toFixed(2)],
      ["US", "use_range", "Картаға қосу қашықтығы, м", 0.2, 1.5, 0.05, v => v.toFixed(2)]]],
    ["DWA", "#4f8cff", [
      ["DWA", "alpha", "α — бағыт", 0, 3, 0.05, v => v.toFixed(2)],
      ["DWA", "beta", "β — кедергіден қашықтық", 0, 3, 0.05, v => v.toFixed(2)],
      ["DWA", "gamma", "γ — жылдамдық", 0, 3, 0.05, v => v.toFixed(2)],
      ["DWA", "delta", "δ — маршруттан ауытқу", 0, 3, 0.05, v => v.toFixed(2)],
      ["DWA", "horizon", "Болжау горизонты, с", 0.5, 4, 0.1, v => v.toFixed(1)]]],
    ["TEB", "#ff8a3d", [
      ["TEB", "n", "Таспа нүктелері", 6, 24, 1, v => v.toFixed(0)],
      ["TEB", "lookahead", "Таспа ұзындығы, м", 0.4, 1.6, 0.05, v => v.toFixed(2)],
      ["TEB", "d_safe", "Қауіпсіз қашықтық, м", 0.04, 0.25, 0.01, v => v.toFixed(2)],
      ["TEB", "w_obs", "Кедергі салмағы", 0.1, 2, 0.05, v => v.toFixed(2)],
      ["TEB", "iters", "Итерация саны", 2, 30, 1, v => v.toFixed(0)]]],
    ["Орта", "#a855f7", [
      ["", "DYN_SPEED", "Нысандар жылдамдығы, ×", 0.2, 2.5, 0.1, v => v.toFixed(1)]]],
  ];
  let cfg = V.clone(V.DEFAULTS);
  const grp = g => g.split(".").reduce((o, k) => o[k], cfg);
  const getP = (g, k) => g ? grp(g)[k] : cfg[k];
  const setP = (g, k, v) => { if (g) grp(g)[k] = v; else cfg[k] = v; };
  function buildParams() {
    const box = $("paramBox"); box.innerHTML = "";
    for (const [title, color, rows] of PARAMS) {
      const grp = document.createElement("div"); grp.className = "pgroup";
      grp.innerHTML = `<h3><i style="background:${color}"></i>${title}</h3>`;
      for (const [g, k, label, mn, mx, st, fmt] of rows) {
        const row = document.createElement("div"); row.className = "prow";
        row.innerHTML = `<span>${label}</span><input type="range" min="${mn}" max="${mx}" step="${st}" value="${getP(g, k)}"><b>${fmt(getP(g, k))}</b>`;
        const inp = row.querySelector("input"), out = row.querySelector("b");
        inp.oninput = () => { out.textContent = fmt(+inp.value); };
        inp.onchange = () => { setP(g, k, +inp.value); restart(); };
        grp.appendChild(row);
      }
      box.appendChild(grp);
    }
  }
  $("bDefaults").onclick = () => { cfg = V.clone(V.DEFAULTS); buildParams(); restart(); };

  // ===================== Симуляция =====================
  let sid = 1, mode = "sensor", sim = null, playing = true, speed = 4, acc = 0, last = 0, tool = "view";
  const custom = { 1: { obstacles: [] }, 2: { obstacles: [] }, 3: { obstacles: [] } };
  const layers = { cones: true, pts: true, fan: true, band: true, path: true, trail: true, dynpath: true, zones: true };
  const show = { DWA: true, TEB: true };
  const scene = new R.Scene($("cv"));

  const tabs = $("scenTabs");
  for (const k of [1, 2, 3, 4]) {
    const b = document.createElement("button"); b.textContent = V.SCENARIOS[k].short; b.title = V.SCENARIOS[k].title;
    b.onclick = () => { sid = k; restart(); }; tabs.appendChild(b);
  }
  const spSeg = $("speedSeg");
  for (const s of [1, 4, 10, 20]) {
    const b = document.createElement("button"); b.textContent = s + "×"; b.dataset.s = s; b.title = s === 1 ? "Нақты уақыт" : s + " есе жылдам";
    b.onclick = () => { speed = s; [...spSeg.children].forEach(x => x.classList.toggle("on", +x.dataset.s === s)); };
    spSeg.appendChild(b);
  }
  [...spSeg.children].forEach(x => x.classList.toggle("on", +x.dataset.s === speed));

  document.querySelectorAll("#percSeg button").forEach(b => b.onclick = () => {
    mode = b.dataset.mode; document.querySelectorAll("#percSeg button").forEach(x => x.classList.toggle("on", x === b)); restart();
  });
  const hints = { view: "", obst: "Картаны бас: картада жоқ кедергі пайда болады. Робот оны тек VL53L0X радары арқылы көреді",
                  goal: "Картаны бас: мақсат нүктесі ауысады", start: "Картаны бас: старт нүктесі ауысады" };
  document.querySelectorAll("#tools button").forEach(b => b.onclick = () => {
    tool = b.dataset.tool; document.querySelectorAll("#tools button").forEach(x => x.classList.toggle("on", x === b));
    $("hint").textContent = hints[tool]; $("hint").classList.toggle("show", !!hints[tool]);
    $("cv").style.cursor = tool === "view" ? "default" : "crosshair";
  });
  $("bClear").onclick = () => { custom[sid] = { obstacles: [] }; restart(); };

  $("cv").addEventListener("click", e => {
    if (tool === "view" || !sim) return;
    const r = $("cv").getBoundingClientRect();
    const [x, y] = scene.toWorld(e.clientX - r.left, e.clientY - r.top);
    const [W, H] = cfg.ARENA;
    if (x < 0.05 || y < 0.05 || x > W - 0.05 || y > H - 0.05) return;
    if (tool === "obst") {
      const o = { type: "box", x, y, hw: 0.07, hh: 0.07, m: false };
      custom[sid].obstacles.push(o); sim.addObstacle(o); render();
    } else if (tool === "goal") { custom[sid].goal = [x, y]; restart(); }
    else if (tool === "start") { const th = sim.world.start[2]; custom[sid].start = [x, y, th]; restart(); }
  });

  const chipDefs = [["DWA", "DWA роботы", "i-rover"], ["TEB", "TEB роботы", "i-rover"], ["zones", "Аймақтар және күй", "i-target"], ["cones", "Сенсор конустары", "i-radar"],
    ["pts", "Сенсор нүктелері", "i-dots"], ["fan", "DWA кандидаттары", "i-fan"], ["band", "TEB таспасы", "i-band"],
    ["path", "Глобалды маршрут", "i-route"], ["trail", "Жүрген ізі", "i-trail"], ["dynpath", "Нысандар жолы", "i-route"]];
  for (const [key, label, icon] of chipDefs) {
    const c = document.createElement("span"); c.className = "chip on";
    c.innerHTML = `<svg class="i"><use href="#${icon}"/></svg>${label}`;
    c.onclick = () => { if (key in show) show[key] = !show[key]; else layers[key] = !layers[key]; c.classList.toggle("on"); render(); };
    $("chips").appendChild(c);
  }

  for (const a of ALGS) {
    $("card-" + a).innerHTML = `
      <div class="rhead"><div class="rname"><i style="background:${COL[a]}"></i>${a}<small>${a === "DWA" ? "Dynamic Window Approach" : "Timed Elastic Band"}</small></div><span class="pill run" id="st-${a}">Жүруде</span></div>
      <div class="metrics">
        <div class="m"><span>Маршрут L</span><b id="${a}-L">0</b></div><div class="m"><span>Уақыт T<sub>m</sub></span><b id="${a}-T">0</b></div>
        <div class="m"><span>Жоспарлау t<sub>p</sub></span><b id="${a}-tp">0</b></div><div class="m"><span>d<sub>min</sub></span><b id="${a}-dm">0</b></div>
        <div class="m"><span>Соқтығысу N<sub>c</sub></span><b id="${a}-nc">0</b></div><div class="m"><span>Мақсатқа e<sub>g</sub></span><b id="${a}-eg">0</b></div>
      </div>
      <div class="hw"><canvas class="mini" id="mini-${a}" width="192" height="192"></canvas>
        <div class="bars">
          <div class="bar"><span>Сол дөңгелектер</span><div class="track mid"><div class="fill" id="${a}-bl"></div></div><b id="${a}-sl">0%</b></div>
          <div class="bar"><span>Оң дөңгелектер</span><div class="track mid"><div class="fill" id="${a}-br"></div></div><b id="${a}-sr">0%</b></div>
          <div class="navline"><span>Навигация күйі</span><b id="${a}-nv">—</b></div>
          <div class="navline"><span>Алдыңғы кедергі (дәліз)</span><b id="${a}-df">—</b></div>
          <div class="navline"><span>Кедергі өлшемі</span><b id="${a}-sz">—</b></div>
          <div class="navmsg" id="${a}-ev"></div>
          <div class="bar"><span>Радар бұрышы</span><div class="track mid"><div class="fill" id="${a}-ra"></div></div><b id="${a}-rA">0°</b></div>
          <div class="bar"><span>VL53L0X</span><div class="track"><div class="fill" id="${a}-ul"></div></div><b id="${a}-uL">—</b></div>
          <div class="vw" id="${a}-vw"></div>
        </div></div>`;
  }

  function restart() {
    sim = new V.Sim(sid, cfg, { mode, custom: custom[sid] });
    [...tabs.children].forEach((b, i) => b.classList.toggle("on", i + 1 === sid));
    acc = 0; setPlay(true); resize();
  }
  function resize() { if ($("view-sim").hidden || !sim) return; scene.fit(cfg.ARENA[0], cfg.ARENA[1]); render(); }
  window.addEventListener("resize", () => { resize(); resizeBars(); });

  function setPlay(p) {
    playing = p;
    $("bPlay").innerHTML = p ? '<svg class="i"><use href="#i-pause"/></svg><span>Тоқтату</span>' : '<svg class="i"><use href="#i-play"/></svg><span>Бастау</span>';
  }
  $("bPlay").onclick = () => { if (!playing && sim.done) restart(); else setPlay(!playing); };
  $("bRestart").onclick = restart;
  $("bStep").onclick = () => { setPlay(false); sim.step(); render(); };
  document.addEventListener("keydown", e => {
    if ($("view-sim").hidden || /INPUT|TEXTAREA/.test(document.activeElement.tagName)) return;
    if (e.code === "Space") { e.preventDefault(); $("bPlay").click(); }
    else if (e.code === "ArrowRight") $("bStep").click();
    else if (e.key === "r" || e.key === "R") restart();
    else if (["1", "2", "3"].includes(e.key)) { sid = +e.key; restart(); }
  });

  function loop(ts) {
    const dt = Math.min(0.1, (ts - last) / 1000 || 0); last = ts;
    if (playing && sim && !$("view-sim").hidden) {
      acc += dt * speed; let n = 0;
      while (acc >= cfg.SIM.dt && n < 40) { sim.step(); acc -= cfg.SIM.dt; n++; }
      if (sim.done) setPlay(false);
      render();
    }
    requestAnimationFrame(loop);
  }

  function render() {
    if (!sim) return;
    const w = sim.world;
    scene.floor();
    if (layers.path) sim.bots.forEach(b => { if (show[b.alg]) scene.path(b.path, b.alg === "DWA" ? [2, 5] : [8, 5], b.alg === "DWA" ? .85 : .55); });
    scene.obstacles(w, layers.dynpath);
    scene.goalStart(w.goal, w.start, cfg.ROBOT.R);
    for (const b of sim.bots) if (show[b.alg]) {
      if (layers.trail) scene.trail(b.trail.concat([[b.x, b.y]]), b.alg);
      if (!b.done && layers.cones) scene.cones(b, b.us, cfg.US, b.alg);
      if (layers.pts) scene.points(b.per.pts.concat(b.per.perm.map(p => ({ x: p.x, y: p.y, t: w.t }))), w.t, cfg.US.memory, b.alg);
      if (!b.done && layers.zones) scene.nav(b, b.alg, cfg.ROBOT);
      if (!b.done && b.alg === "DWA" && layers.fan) scene.fan(b, b.viz);
      if (!b.done && b.alg === "TEB" && layers.band) scene.band(b.viz);
    }
    for (const b of sim.bots) if (show[b.alg]) scene.robot(b, b.alg, cfg.ROBOT.R, b.clear < 0);
    $("clock").textContent = w.t.toFixed(1);
    panels(); charts();
  }

  function panels() {
    for (const b of sim.bots) {
      const a = b.alg, m = b.metrics();
      $(a + "-L").textContent = m.L.toFixed(2) + " м";
      $(a + "-T").textContent = m.Tm.toFixed(1) + " с";
      $(a + "-tp").textContent = m.tp.toFixed(2) + " мс";
      $(a + "-dm").textContent = b.dmin < 9 ? (m.dmin * 100).toFixed(1) + " см" : "—";
      $(a + "-nc").textContent = m.Nc;
      $(a + "-eg").textContent = (m.eg * 100).toFixed(1) + " см";
      const st = $("st-" + a);
      if (b.done) { st.className = "pill " + (b.ok ? "ok" : "bad"); st.textContent = b.ok ? "Мақсатқа жетті" : (m.eg < 0.09 ? "Жетті, соқтығысу болды" : "Уақыт бітті"); }
      else if (b.clear < 0) { st.className = "pill col"; st.textContent = "Соқтығысу"; }
      else { st.className = "pill run"; st.textContent = sim.tick ? "Жүруде" : "Дайын"; }
      if (b.nav) {
        const n = b.nav, last = n.events[n.events.length - 1], obj = n.objs.filter(o => o.n >= 10).sort((p, q) => q.t - p.t)[0];
        $(a + "-nv").textContent = n.name + (n.escapes ? ` · шығу ${n.escapes}` : "");
        $(a + "-df").textContent = n.dF < 9 ? (n.dF * 100).toFixed(0) + " см" : "бос";
        $(a + "-sz").textContent = obj ? (obj.depthSeen ? `${(obj.major * 100).toFixed(0)} × ${(obj.minor * 100).toFixed(0)} см` : `ені ${(obj.major * 100).toFixed(0)} см`) : "—";
        $(a + "-ev").textContent = last ? `${last[0].toFixed(1)} с · ${last[1]}: ${last[2]}` : "";
      }
      const sm = 100;
      for (const [side, val] of [["l", b.sl || 0], ["r", b.sr || 0]]) {
        const el = $(a + "-b" + side), u = V.clamp(val / sm, -1, 1);
        el.style.background = COL[a]; el.style.left = (u >= 0 ? 50 : 50 + 50 * u) + "%"; el.style.width = Math.abs(50 * u) + "%";
        $(a + "-s" + side).textContent = val.toFixed(0) + "%";
      }
      { const ra = b.radarAng || 0, u = V.clamp(ra / cfg.US.radar.span, -1, 1), el = $(a + "-ra");
        el.style.background = "#0e7490"; el.style.left = (u >= 0 ? 50 : 50 + 50 * u) + "%"; el.style.width = Math.max(2, Math.abs(50 * u)) + "%";
        $(a + "-rA").textContent = (ra * 180 / Math.PI).toFixed(0) + "°"; }
      { const d = b.us[0], echo = d < cfg.US.rmax - 1e-3, el = $(a + "-ul");
        el.style.left = "0"; el.style.width = (echo ? Math.min(1, d / cfg.US.rmax) * 100 : 100) + "%";
        el.style.background = echo ? (d < 0.3 ? "#ef4444" : "#22c55e") : "#334155";
        $(a + "-uL").textContent = echo ? (d * 100).toFixed(0) + " см" : "эхо жоқ"; }
      $(a + "-vw").textContent = `v = ${(b.v * 100).toFixed(1)} см/с   ω = ${b.wz.toFixed(2)} рад/с`;
      R.miniRover($("mini-" + a), b, a);
    }
  }

  function charts() {
    const tEnd = Math.max(20, sim.world.t * 1.05);
    const ser = idx => sim.bots.filter(b => show[b.alg]).map(b => ({ color: COL[b.alg], t: b.log.map(r => r[0]), y: b.log.map(r => r[idx] * (idx === 1 || idx === 3 ? 100 : 1)) }));
    R.lineChart($("chV"), ser(1), -4, cfg.ROBOT.vmax * 100 + 1, tEnd);
    R.lineChart($("chW"), ser(2), -cfg.ROBOT.wmax, cfg.ROBOT.wmax, tEnd);
    R.lineChart($("chC"), ser(3), -5, 60, tEnd, { zeroRed: true });
  }

  // ===================== Тәжірибелер сериясы (Web Worker) =====================
  let runs = 10, expRes = null, worker = null, expShowMode = null;
  const rs = $("runsSeg");
  for (const n of [5, 10, 20]) {
    const b = document.createElement("button"); b.textContent = n; b.classList.toggle("on", n === runs);
    b.onclick = () => { runs = n; [...rs.children].forEach(x => x.classList.toggle("on", x === b)); }; rs.appendChild(b);
  }
  document.querySelectorAll("#expMode button").forEach(b => b.onclick = () => {
    b.classList.toggle("on");
    if (!document.querySelector("#expMode button.on")) b.classList.add("on");
  });
  $("bRun").onclick = () => {
    if (worker) { worker.terminate(); worker = null; setRunBtn(false); $("progTxt").textContent = "Тоқтатылды."; return; }
    const modes = [...document.querySelectorAll("#expMode button.on")].map(b => b.dataset.m);
    try { worker = new Worker("assets/js/worker.js?v=15.1"); }
    catch (e) { $("progTxt").textContent = "Web Worker іске қосылмады. Сайтты GitHub Pages арқылы (http/https) ашыңыз."; return; }
    setRunBtn(true); $("prog").style.width = "0%";
    const t0 = performance.now();
    worker.onmessage = e => {
      const d = e.data;
      if (d.type === "progress") {
        $("prog").style.width = (100 * d.done / d.total).toFixed(1) + "%";
        const el = (performance.now() - t0) / 1000, eta = el / d.done * (d.total - d.done);
        $("progTxt").textContent = `${d.done} / ${d.total} модельдеу · ${d.label} · қалған уақыт ≈ ${eta.toFixed(0)} с`;
      } else if (d.type === "done") {
        worker.terminate(); worker = null; setRunBtn(false);
        expRes = { res: d.res, runs, modes, cfg: V.clone(cfg), time: new Date().toLocaleString("kk-KZ") };
        $("progTxt").textContent = `Дайын: ${d.total} модельдеу, ${((performance.now() - t0) / 1000).toFixed(0)} с.`;
        showExp();
      }
    };
    worker.onerror = e => { $("progTxt").textContent = "Қате: " + e.message; setRunBtn(false); worker = null; };
    worker.postMessage({ cfg, runs, modes });
  };
  function setRunBtn(busy) {
    $("bRun").innerHTML = busy ? '<svg class="i"><use href="#i-stop"/></svg><span>Тоқтату</span>' : '<svg class="i"><use href="#i-play"/></svg><span>Іске қосу</span>';
    $("bCsv").disabled = busy || !expRes;
  }
  function showExp() {
    $("expOut").hidden = false; $("bCsv").disabled = false;
    $("expTitle").textContent = `Нәтижелер: әр сценарийде ${expRes.runs} сынақтың орташасы`;
    const seg = $("expShow"); seg.innerHTML = "";
    expShowMode = expRes.modes[0];
    expRes.modes.forEach(m => {
      const b = document.createElement("button"); b.textContent = m === "sensor" ? "Радар VL53L0X" : "Идеал"; b.classList.toggle("on", m === expShowMode);
      b.onclick = () => { expShowMode = m; [...seg.children].forEach(x => x.classList.toggle("on", x === b)); drawExp(); };
      seg.appendChild(b);
    });
    drawExp();
  }
  function drawExp() {
    const res = expRes.res, m = expShowMode;
    const lower = { L: 1, Tm: 1, tp: 1, Nc: 1, eg: 1, etr: 1, smooth: 1, esc: 1, esz: 1 }, higher = { dmin: 1, Rs: 1, eta: 1 };
    let h = "<thead><tr><th>Көрсеткіш</th>" + [1, 2, 3, 4].map(s => `<th class="dwa">S${s} · DWA</th><th class="teb">S${s} · TEB</th>`).join("") + "</tr></thead><tbody>";
    const fmt = (k, v) => (k === "Nc" || k === "esc" || k === "esz") ? v.toFixed(1) : (k === "Rs" || k === "eta") ? v.toFixed(0) : Math.abs(v) < 10 ? v.toFixed(3) : v.toFixed(1);
    for (const [k, name] of V.KEYS) {
      h += `<tr><td>${name}</td>`;
      for (const s of [1, 2, 3, 4]) {
        const r = res[m + "|" + s], d = r.mean.DWA[k], t = r.mean.TEB[k];
        let bd = false, bt = false;
        if (Math.abs(d - t) > 1e-9) { if (lower[k]) { bd = d < t; bt = t < d; } if (higher[k]) { bd = d > t; bt = t > d; } }
        h += `<td class="${bd ? "best" : ""}">${fmt(k, d)}</td><td class="${bt ? "best" : ""}">${fmt(k, t)}</td>`;
      }
      h += "</tr>";
    }
    $("expTable").innerHTML = h + "</tbody>";
    const bars = $("bars"); bars.innerHTML = "";
    for (const [k, name] of V.KEYS.filter(x => ["L", "Tm", "tp", "dmin", "Nc", "Rs", "etr", "smooth"].includes(x[0]))) {
      const f = document.createElement("figure"); const c = document.createElement("canvas"); f.appendChild(c); bars.appendChild(f);
      c._draw = () => R.barChart(c, name, ["S1", "S2", "S3", "S4"],
        { DWA: [1, 2, 3, 4].map(s => res[m + "|" + s].mean.DWA[k]), TEB: [1, 2, 3, 4].map(s => res[m + "|" + s].mean.TEB[k]) },
        { DWA: [1, 2, 3, 4].map(s => res[m + "|" + s].std.DWA[k]), TEB: [1, 2, 3, 4].map(s => res[m + "|" + s].std.TEB[k]) });
    }
    resizeBars();
  }
  function resizeBars() { if ($("view-exp").hidden) return; document.querySelectorAll("#bars canvas").forEach(c => c._draw && c._draw()); }
  $("bCsv").onclick = () => {
    if (!expRes) return;
    const rows = [["Режим", "Сценарий", "Алгоритм"].concat(V.KEYS.flatMap(([, n]) => [n, n + " σ"]))];
    for (const m of expRes.modes) for (const s of [1, 2, 3, 4]) for (const a of ALGS) {
      const r = expRes.res[m + "|" + s];
      rows.push([m === "sensor" ? "Радар VL53L0X" : "Идеал", V.SCENARIOS[s].title, a].concat(V.KEYS.flatMap(([k]) => [r.mean[a][k], r.std[a][k]].map(v => v.toFixed(4).replace(".", ",")))));
    }
    const blob = new Blob(["﻿" + rows.map(r => r.join(";")).join("\r\n")], { type: "text/csv;charset=utf-8" });
    const a = document.createElement("a"); a.href = URL.createObjectURL(blob); a.download = `v14_dwa_teb_${expRes.runs}runs.csv`; a.click();
  };

  // ===================== Іске қосу =====================
  buildParams(); restart(); route();
  requestAnimationFrame(loop);
  window.App = { getCfg: () => cfg };
})();
