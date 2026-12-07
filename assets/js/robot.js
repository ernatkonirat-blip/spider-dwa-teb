/*
 * Нақты 4WD робот (ESP32, L298N, 4 × DC мотор, SG90 + VL53L0X, MPU-6050):
 * байланыс (Bluetooth LE / Wi-Fi / Демо) және сайттағы «ми» (DWA / TEB).
 *
 * Хаттама — JSON жолдары, әрқайсысы "\n"-мен аяқталады.
 *   Сайт -> робот:
 *     {"c":"vw","v":0.05,"w":0.30}   жылдамдық командасы (м/с, рад/с) — автономды режимде
 *     {"c":"m","k":"F"}               қолмен: F алға, B артқа, L солға, R оңға, S тоқта
 *     {"c":"spd","v":2}               жүріс жылдамдығы 1..3
 *     {"c":"act","k":"SPIN"}          әрекет: SPIN 360° айналу, EIGHT сегіздік, SCAN радар 180°, GYRO гироскопты нөлдеу
 *     {"c":"pose","x":0.3,"y":0.3,"th":0}   одометрияны нөлдеу
 *     {"c":"usr","r":1.2}             VL53L0X көру қашықтығы, м (одан алыс эхо есептелмейді)
 *     {"c":"cfg","v":{...}}           баптау: rmax, rmin, span, rstep, trim, rsign, vmax, wmax, vfull, dead, bal, turn, yaw
 *     {"c":"stop"}                    бәрін тоқтату
 *   Робот -> сайт (10 Гц):
 *     {"x":..,"y":..,"th":..,"v":..,"w":..,"rs":[[-15,0.42],[0,1.10]],"ra":0,"pl":45,"pr":60,"imu":1,"fw":"14.1"}
 *     pl / pr — сол / оң жақ моторлардың PWM-і, % (теріс — артқа)
 *     rs — соңғы пакеттен бергі радар өлшемдері: [серво бұрышы °, қашықтық м], бұрыш роботқа қатысты (+ солға)
 *
 * Bluetooth: Nordic UART Service (NUS). Wi-Fi: робот http://IP/bridge көпір бетін ашады,
 * ол роботпен WebSocket арқылы сөйлеседі және хабарламаларды осы бетке postMessage арқылы береді
 * (HTTPS беттен http:// мекенжайға тікелей қосылуға браузер рұқсат бермейді).
 */
(function () {
  "use strict";
  const V = window.V14, R = window.Render, $ = id => document.getElementById(id);
  const NUS = "6e400001-b5a3-f393-e0a9-e50e24dcca9e", NUS_RX = "6e400002-b5a3-f393-e0a9-e50e24dcca9e", NUS_TX = "6e400003-b5a3-f393-e0a9-e50e24dcca9e";

  // ===================== Байланыс түрлері =====================
  class BleLink {
    constructor(onMsg, onState) { this.onMsg = onMsg; this.onState = onState; this.buf = ""; this.queue = []; this.busy = false; }
    async connect() {
      if (!navigator.bluetooth) throw new Error("Бұл браузерде Web Bluetooth жоқ. Chrome немесе Edge қолданыңыз.");
      this.onState("wait", "Құрылғы таңдалуда…");
      this.dev = await navigator.bluetooth.requestDevice({ filters: [{ namePrefix: "Rover" }], optionalServices: [NUS] });
      this.dev.addEventListener("gattserverdisconnected", () => this.onState("off", "Байланыс үзілді"));
      this.onState("wait", "Қосылуда…");
      const srv = await this.dev.gatt.connect(), svc = await srv.getPrimaryService(NUS);
      this.rx = await svc.getCharacteristic(NUS_RX);
      this.tx = await svc.getCharacteristic(NUS_TX);
      await this.tx.startNotifications();
      this.tx.addEventListener("characteristicvaluechanged", e => this.feed(new TextDecoder().decode(e.target.value)));
      this.onState("on", "Bluetooth: " + (this.dev.name || "Rover14"));
    }
    feed(s) {
      this.buf += s; let i;
      while ((i = this.buf.indexOf("\n")) >= 0) { const line = this.buf.slice(0, i).trim(); this.buf = this.buf.slice(i + 1); if (line) this.onMsg(line); }
    }
    // Кезек: жылдамдық / қолмен командасының тек соңғысы сақталады, STOP кезектің басына шығып, ескі қозғалыс командаларын өшіреді
    send(obj) {
      if (!this.rx) return;
      const q = this.queue;
      if (obj.c === "stop") { this.queue = q.filter(o => o.c !== "vw" && o.c !== "m"); this.queue.unshift(obj); }
      else if (obj.c === "vw" || obj.c === "m") { const i = q.findIndex(o => o.c === obj.c); if (i >= 0) q[i] = obj; else q.push(obj); }
      else q.push(obj);
      this.pump();
    }
    async pump() {
      if (this.busy) return;
      this.busy = true;
      const wr = chunk => Promise.race([
        this.rx.writeValueWithoutResponse ? this.rx.writeValueWithoutResponse(chunk) : this.rx.writeValue(chunk),
        new Promise(res => setTimeout(res, 400))]);                // жазу ілініп қалса, кезек тұрып қалмасын
      try {
        while (this.queue.length && this.rx) {
          const data = new TextEncoder().encode(JSON.stringify(this.queue.shift()) + "\n");
          for (let i = 0; i < data.length; i += 20) { try { await wr(data.slice(i, i + 20)); } catch (e) {} }
        }
      } finally { this.busy = false; }
    }
    disconnect() { try { this.dev && this.dev.gatt.connected && this.dev.gatt.disconnect(); } catch (e) {} this.onState("off", "Қосылмаған"); }
  }

  class WifiLink {
    constructor(onMsg, onState, ip) { this.onMsg = onMsg; this.onState = onState; this.ip = ip; this.origin = "http://" + ip; }
    connect() {
      this.onState("wait", "Көпір терезесі ашылуда…");
      this.win = window.open(this.origin + "/bridge", "roverbridge", "width=380,height=260");
      if (!this.win) throw new Error("Қалқымалы терезеге рұқсат беріңіз (браузер бұғаттады).");
      this.h = e => {
        if (e.origin !== this.origin) return;
        const d = e.data;
        if (d && d.type === "ready") this.onState("on", "Wi-Fi: " + this.ip);
        else if (d && d.type === "msg") this.onMsg(d.line);
        else if (d && d.type === "closed") this.onState("off", "Wi-Fi байланысы үзілді");
      };
      window.addEventListener("message", this.h);
      this.poll = setInterval(() => { if (this.win && this.win.closed) { this.onState("off", "Көпір терезесі жабылды"); this.cleanup(); } }, 1000);
    }
    send(obj) { if (this.win && !this.win.closed) this.win.postMessage({ type: "cmd", line: JSON.stringify(obj) }, this.origin); }
    cleanup() { clearInterval(this.poll); window.removeEventListener("message", this.h); }
    disconnect() { this.cleanup(); try { this.win && this.win.close(); } catch (e) {} this.onState("off", "Қосылмаған"); }
  }

  // Виртуалды робот: нақты робот жоқ кезде панельді тексеруге арналған (нақты робот сияқты телеметрия жібереді)
  class DemoLink {
    constructor(onMsg, onState, room) {
      this.onMsg = onMsg; this.onState = onState;
      this.cfg = V.clone(V.DEFAULTS); this.cfg.ARENA = room.slice();
      const [W, H] = room;
      this.world = new V.World(0, this.cfg, false);
      [[W * 0.35, H * 0.45, 0.08], [W * 0.62, H * 0.7, 0.07]].forEach(([x, y, r]) => this.world.C.push({ x, y, r, m: false, vx: 0, vy: 0 }));
      this.world.B.push({ cx: W * 0.55, cy: H * 0.25, hw: 0.08, hh: 0.12, m: false });
      this.per = new V.Perception(this.world, "sensor", V.RNG(5), true, this.cfg); this.per.refreshMap();
      this.s = { x: this.world.start[0], y: this.world.start[1], th: 0, v: 0, w: 0, phase: 0 }; this.cmd = { v: 0, w: 0 }; this.spd = 2; this.us = [2]; this.k = 0; this.seq = V.radarSeq(this.cfg.US);
    }
    connect() {
      this.onState("on", "Демо: виртуалды 4WD робот");
      this.timer = setInterval(() => this.tick(), 100);
    }
    send(o) {
      const RB = this.cfg.ROBOT, f = [0, 0.4, 0.7, 1][this.spd];
      if (o.c === "vw") this.cmd = { v: o.v, w: o.w };
      else if (o.c === "m") this.cmd = { F: { v: RB.vmax * f, w: 0 }, B: { v: RB.vmin, w: 0 }, L: { v: 0, w: RB.wmax * f }, R: { v: 0, w: -RB.wmax * f }, S: { v: 0, w: 0 } }[o.k] || { v: 0, w: 0 };
      else if (o.c === "spd") this.spd = o.v;
      else if (o.c === "act" && o.k === "SCAN") { this.cmd = { v: 0, w: 0 }; this.scanSeq = []; for (let a = -90; a <= 90; a += 10) this.scanSeq.push(a * Math.PI / 180); }
      else if (o.c === "stop") this.cmd = { v: 0, w: 0 };
      else if (o.c === "pose") Object.assign(this.s, { x: o.x, y: o.y, th: o.th });
      else if (o.c === "usr") this.cfg.US.rmax = o.r;
      else if (o.c === "cfg") {
        const v = o.v || {};
        if (v.rmax) this.cfg.US.rmax = v.rmax; if (v.vmax) this.cfg.ROBOT.vmax = v.vmax; if (v.wmax) this.cfg.ROBOT.wmax = v.wmax;
        if (v.span) this.cfg.US.radar.span = v.span * Math.PI / 180; if (v.rstep) this.cfg.US.radar.step = v.rstep * Math.PI / 180;
        this.seq = V.radarSeq(this.cfg.US); this.k = 0;
        setTimeout(() => this.onMsg(JSON.stringify({ log: "Баптау роботта сақталды (демо)", cfg: v })), 50);
      }
    }
    tick() {
      const RB = this.cfg.ROBOT, dt = 0.1, s = this.s;
      let [v, w] = V.legLimit(this.cmd.v, this.cmd.w, RB);
      s.v = V.clamp(v, s.v - RB.av * dt, s.v + RB.av * dt); s.w = V.clamp(w, s.w - RB.aw * dt, s.w + RB.aw * dt);
      s.th = V.wrap(s.th + s.w * dt); s.x += s.v * Math.cos(s.th) * dt; s.y += s.v * Math.sin(s.th) * dt;
      const [pl, pr] = V.wheels(s.v, s.w, RB), R = this.cfg.US.radar, c = Math.cos(s.th), sn = Math.sin(s.th), rs = [];
      let deg = 0;
      for (let q = 0; q < (R.per_tick || 1); q++) {                 // VL53L0X: 100 мс ішінде 2 өлшем
        const ma = this.scanSeq && this.scanSeq.length ? this.scanSeq.shift() : this.seq[this.k++ % this.seq.length];
        const r = Math.min(this.cfg.US.rmax, this.per.raycast(s.x + c * R.x - sn * R.y, s.y + sn * R.x + c * R.y, s.th + ma) + (Math.random() - 0.5) * 0.02);
        deg = Math.round(ma * 180 / Math.PI); rs.push([deg, +r.toFixed(3)]);
      }
      const rb = Math.min(0.8, this.per.raycast(s.x - c * 0.13, s.y - sn * 0.13, s.th + Math.PI));
      this.onMsg(JSON.stringify({ x: s.x, y: s.y, th: s.th, v: s.v, w: s.w, rs, ra: deg, rb: +rb.toFixed(3), pl: Math.round(pl), pr: Math.round(pr), imu: 1, fw: "демо" }));
    }
    disconnect() { clearInterval(this.timer); this.onState("off", "Қосылмаған"); }
  }

  // ===================== Панель =====================
  const scene = new R.Scene($("rcv"));
  let link = null, linkType = "ble", alg = "DWA", auto = false, tool = "view", spd = 2;
  // ===== Баптау және калибровка: браузерде сақталады, роботқа {"c":"cfg"} болып жіберіледі =====
  const CAL_KEY = "rover14_cal_v1";
  const CAL_DEF = { rmax: 1.2, use: 0.9, rmin: 0.04, span: 60, rstep: 15, trim: 0, rsign: 1, self: {}, memory: 6, vmax: 0.25, wmax: 2.0, R: 0.14, goal: 0.10,
                    vfull: 0.5, dead: 0.35, tmin: 0.6, bal: 0, turn: 1.0, yaw: 1, linv: false, rinv: true };
  let cal = Object.assign({}, CAL_DEF);
  try { Object.assign(cal, JSON.parse(localStorage.getItem(CAL_KEY) || "{}")); } catch (e) {}
  const CAL_UI = [
    ["Радар: SG90 + VL53L0X (алдыңғы жақта)", "#0e7490", [
      ["rmax", "Көру қашықтығы", 0.3, 2.0, 0.05, v => (v * 100).toFixed(0) + " см"],
      ["use", "Картаға қосу қашықтығы", 0.2, 1.5, 0.05, v => (v * 100).toFixed(0) + " см"],
      ["rmin", "Жақын шектеу (одан жақынын елемеу)", 0, 0.25, 0.01, v => (v * 100).toFixed(0) + " см"],
      ["memory", "Нүктелер жады", 1, 15, 0.5, v => v.toFixed(1) + " с"],
      ["span", "Сканерлеу бұрышы (±)", 20, 90, 5, v => "±" + v.toFixed(0) + "°"],
      ["rstep", "Серво қадамы", 5, 30, 5, v => v.toFixed(0) + "°"],
      ["trim", "Серво ортасын түзету (тура алға)", -30, 30, 1, v => (v > 0 ? "+" : "") + v.toFixed(0) + "°"],
      ["rsign", "Серво бағытын кері ету", "bool"]]],
    ["Қозғалыс", "#4f8cff", [
      ["vmax", "Ең жоғары жылдамдық", 0.08, 0.5, 0.01, v => (v * 100).toFixed(0) + " см/с"],
      ["wmax", "Ең жоғары бұрылу", 0.5, 4, 0.1, v => v.toFixed(1) + " рад/с"],
      ["R", "Робот радиусы (қауіпсіздік)", 0.10, 0.25, 0.005, v => (v * 100).toFixed(1) + " см"],
      ["goal", "Мақсатқа жету дәлдігі", 0.04, 0.25, 0.01, v => (v * 100).toFixed(0) + " см"]]],
    ["Моторлар және одометрия", "#22c55e", [
      ["linv", "Сол жақ моторлардың бағытын кері ету", "bool"],
      ["rinv", "Оң жақ моторлардың бағытын кері ету", "bool"],
      ["vfull", "PWM 100% кездегі жылдамдық", 0.2, 1.2, 0.01, v => (v * 100).toFixed(0) + " см/с"],
      ["dead", "Моторлар қозғала бастайтын PWM", 0, 0.7, 0.01, v => (v * 100).toFixed(0) + "%"],
      ["tmin", "Орнында бұрылудың ең аз PWM-і", 0.3, 1, 0.01, v => (v * 100).toFixed(0) + "%"],
      ["bal", "Сол / оң теңгерім (түзу жүру)", -0.2, 0.2, 0.01, v => (v > 0 ? "оң +" : v < 0 ? "сол +" : "") + (Math.abs(v) * 100).toFixed(0) + "%"],
      ["turn", "Бұрылу коэффициенті (гироскопсыз)", 0.5, 3, 0.05, v => v.toFixed(2)],
      ["yaw", "Гироскоп бағытын кері ету (YAW −1)", "bool"]]],
  ];
  function calToCfg() {
    if (!cfg) return;
    cfg.US.rmax = cal.rmax; cfg.US.use_range = Math.min(cal.use, cal.rmax); cfg.US.memory = cal.memory;
    cfg.US.radar.span = cal.span * Math.PI / 180; cfg.US.radar.step = cal.rstep * Math.PI / 180;
    cfg.ROBOT.vmax = cal.vmax; cfg.ROBOT.wmax = cal.wmax; cfg.ROBOT.R = cal.R; cfg.SIM.goal_tol = cal.goal;
  }
  function calToRobot() {
    return { rmax: cal.rmax, rmin: cal.rmin, span: cal.span, rstep: cal.rstep, trim: cal.trim, rsign: cal.rsign, vmax: cal.vmax, wmax: cal.wmax,
             vfull: cal.vfull, dead: cal.dead, tmin: cal.tmin, bal: cal.bal, turn: cal.turn, yaw: cal.yaw, linv: cal.linv ? 1 : 0, rinv: cal.rinv ? 1 : 0 };
  }
  let calTimer = null;
  function calChanged() {
    try { localStorage.setItem(CAL_KEY, JSON.stringify(cal)); } catch (e) {}
    calToCfg();
    if (bot) bot.scan = {};
    if (bot) bot.per.pts = bot.per.pts.filter(p => Math.hypot(p.x - bot.x, p.y - bot.y) < cfg.US.use_range + 0.1);
    clearTimeout(calTimer);
    calTimer = setTimeout(() => { if (link) { link.send({ c: "cfg", v: calToRobot() }); $("calNote").textContent = "Роботқа жіберілді…"; } }, 400);
    draw(); telemetry();
  }
  function buildCal() {
    const box = $("calBox"); box.innerHTML = "";
    for (const [title, color, rows] of CAL_UI) {
      const grp = document.createElement("div"); grp.className = "pgroup";
      grp.innerHTML = `<h3><i style="background:${color}"></i>${title}</h3>`;
      for (const r of rows) {
        const [k, label] = r, row = document.createElement("div"); row.className = "prow";
        if (r[2] === "bool") {
          const checked = (k === "yaw" || k === "rsign") ? cal[k] < 0 : !!cal[k];
          row.innerHTML = `<span>${label}</span><span></span><input type="checkbox" ${checked ? "checked" : ""}>`;
          row.querySelector("input").onchange = e => { if (k === "yaw" || k === "rsign") cal[k] = e.target.checked ? -1 : 1; else cal[k] = e.target.checked; calChanged(); };
        } else {
          const [, , mn, mx, st, fmt] = r;
          row.innerHTML = `<span>${label}</span><input type="range" min="${mn}" max="${mx}" step="${st}" value="${cal[k]}"><b>${fmt(cal[k])}</b>`;
          const inp = row.querySelector("input"), out = row.querySelector("b");
          inp.oninput = () => { cal[k] = +inp.value; out.textContent = fmt(cal[k]); if (k === "rmax" || k === "use") { calToCfg(); draw(); } };
          inp.onchange = () => { cal[k] = +inp.value; calChanged(); };
        }
        grp.appendChild(row);
      }
      box.appendChild(grp);
    }
    $("stepInfo").textContent = `Қазіргі PWM 100% жылдамдығы = ${(cal.vfull * 100).toFixed(0)} см/с, өлі аймақ ${(cal.dead * 100).toFixed(0)}%. Модель бойынша тест кезінде робот 100 см жүруі керек.`;
  }
  let learn = null, rec = null, recT0 = 0;
  function selfText() {
    const k = Object.keys(cal.self || {}).map(Number).sort((a, b) => b - a);
    $("selfInfo").textContent = k.length ? "Елемейтін эхолар: " + k.map(d => `${d > 0 ? "+" : ""}${d}° < ${(cal.self[d] * 100).toFixed(0)} см`).join(", ")
                                         : "Әзірге үйретілмеген: барлық эхо есептеледі.";
  }
  let cfg, room, world, bot, tel = null, lastTel = 0, rate = 0, rateCnt = 0, rateT = performance.now(), held = null, heldTimer = null;

  function log(s) {
    const el = $("rlog"), t = new Date().toLocaleTimeString("kk-KZ");
    el.textContent = (`[${t}] ${s}\n` + el.textContent).slice(0, 8000);
  }
  function setupWorld() {
    cfg = V.clone(window.App ? window.App.getCfg() : V.DEFAULTS);
    room = [+$("roomW").value || 3, +$("roomH").value || 2]; cfg.ARENA = room;
    calToCfg();
    world = new V.World(0, cfg, false);
    world.goal = [V.clamp(+$("gx").value, 0.1, room[0] - 0.1), V.clamp(+$("gy").value, 0.1, room[1] - 0.1)];
    const pose = bot ? [bot.x, bot.y, bot.th] : world.start;
    world.start = pose;
    bot = new V.Spider(alg, world, [[pose[0], pose[1]], world.goal.slice()], "sensor", V.RNG(1), false, cfg);
    replanGlobal();
  }
  function replanGlobal() {
    const p = V.astar((x, y) => bot.per.sdfStatic(x, y), [bot.x, bot.y], world.goal, cfg);
    bot.path = p || [[bot.x, bot.y], world.goal.slice()]; bot.pidx = 0; bot.band = null; bot.tBand = null;
  }

  function onState(st, txt) {
    $("linkDot").className = "dot" + (st === "on" ? " on" : st === "wait" ? " wait" : "");
    $("linkTxt").textContent = txt;
    const on = st === "on";
    $("bLink").innerHTML = on || st === "wait" ? '<svg class="i"><use href="#i-unlink"/></svg><span>Ажырату</span>' : '<svg class="i"><use href="#i-link"/></svg><span>Қосылу</span>';
    if (st === "off") { if (auto) setAuto(false); link = null; }
    log(txt);
  }

  function onMsg(line) {
    let d; try { d = JSON.parse(line); } catch (e) { log("Робот: " + line); return; }
    if (d.log) { log("Робот: " + d.log); if (d.cfg) $("calNote").textContent = "Роботта сақталды: " + new Date().toLocaleTimeString("kk-KZ"); return; }
    if (d.cfg && typeof d.x !== "number") { log("Роботтағы баптау: " + JSON.stringify(d.cfg)); return; }
    tel = d; rateCnt++;
    const now = performance.now(), dt = Math.min(0.5, (now - lastTel) / 1000 || 0.1); lastTel = now;
    if (now - rateT > 1000) { rate = rateCnt * 1000 / (now - rateT); rateCnt = 0; rateT = now; }
    if (typeof d.x === "number") { bot.x = d.x; bot.y = d.y; bot.th = d.th; }
    else { bot.th = V.wrap(bot.th + (d.w || 0) * dt); bot.x += (d.v || 0) * Math.cos(bot.th) * dt; bot.y += (d.v || 0) * Math.sin(bot.th) * dt; }
    bot.v = d.v || 0; bot.wz = d.w || 0; bot.sl = d.pl || 0; bot.sr = d.pr || 0;
    { const [wl, wr] = V.wheels(bot.v, bot.wz, cfg.ROBOT);                       // дөңгелектердің айналу бұрышы (сурет үшін)
      bot.phL = ((bot.phL || 0) + wl / 100 * cfg.ROBOT.vmax * dt / cfg.ROBOT.wheel) % (2 * Math.PI);
      bot.phR = ((bot.phR || 0) + wr / 100 * cfg.ROBOT.vmax * dt / cfg.ROBOT.wheel) % (2 * Math.PI); }
    bot.T += dt; world.t += dt;
    // Радар өлшемдері: [бұрыш °, қашықтық м]. Ескі прошивка (us: [..]) болса, алғашқы мәнді тура алға деп аламыз
    const rs = Array.isArray(d.rs) ? d.rs : (Array.isArray(d.us) && typeof d.us[0] === "number" ? [[0, d.us[0]]] : []);
    const RD = cfg.US.radar, c = Math.cos(bot.th), s = Math.sin(bot.th);
    if (rec) rec.push({ t: +((now - recT0) / 1000).toFixed(2), tel: d });
    for (const it of rs) {
      if (!Array.isArray(it) || typeof it[1] !== "number") continue;
      const ma = it[0] * Math.PI / 180, deg = Math.round(it[0]);
      let r = it[1];
      if (learn) (learn[deg] = learn[deg] || []).push(r);                          // өз корпусын үйрену
      const selfR = (cal.self || {})[deg];
      if (selfR && r < selfR) r = cfg.US.rmax;                                     // бұл — роботтың өз корпусы
      if (r < cal.rmin) r = cfg.US.rmax;                                         // тым жақын — елемейміз
      r = Math.min(r, cfg.US.rmax);
      bot.us[0] = r; bot.radarAng = ma; bot.scan[ma.toFixed(3)] = r;
      bot.per.integrate(bot.x + c * RD.x - s * RD.y, bot.y + s * RD.x + c * RD.y, bot.th + ma, r, world.t);
    }
    if (typeof d.ra === "number") bot.radarAng = d.ra * Math.PI / 180;
    // Артқы HC-SR04: робот артқа жүргенде көреді (сайттағы картаға артқы нүкте болып түседі)
    if (typeof d.rb === "number") {
      bot.rear = d.rb;
      if (d.rb > 0.03 && d.rb < 0.8) bot.per.integrate(bot.x - c * 0.13, bot.y - s * 0.13, bot.th + Math.PI, d.rb, world.t);
    }
    if (bot.trail.length === 0 || Math.hypot(bot.x - bot.trail[bot.trail.length - 1][0], bot.y - bot.trail[bot.trail.length - 1][1]) > 0.01) bot.trail.push([bot.x, bot.y]);
    if (bot.trail.length > 3000) bot.trail.shift();
    if (auto) brain();
    draw(); telemetry();
  }

  // Сайттағы «ми»: әр телеметрия келгенде DWA немесе TEB арқылы (v, ω) есептеп, роботқа жібереміз
  // ===== Кедергіден шығу (нақты робот үшін): DWA/TEB жергілікті минимумға тұрып қалса =====
  // 1) тоқтап, радармен 180° толық сканерлеу; 2) ең бос және мақсатқа жақын бағытты таңдау;
  // 3) гироскоппен сол бағытқа орнында бұрылу; 4) 25–40 см түзу жүру; 5) A* маршрутын қайта құрып, DWA/TEB-ке оралу.
  let esc = null, prog = { t: 0, d: 9 }, frontT = 0, escCount = 0;
  function freeLen(ang) {
    const R = cfg.ROBOT.R; let L = 0;
    for (let q = 0.05; q <= 1.0001; q += 0.05) {
      if (bot.per.sdf(bot.x + Math.cos(ang) * q, bot.y + Math.sin(ang) * q, world.t) - R < 0.03) break;
      L = q;
    }
    return L;
  }
  function bestHeading() {
    const gA = Math.atan2(world.goal[1] - bot.y, world.goal[0] - bot.x);
    const rearSeen = typeof bot.rear === "number";
    let best = null;
    for (let a = -180; a < 180; a += 10) {
      const ang = V.wrap(bot.th + a * Math.PI / 180), L = freeLen(ang);
      if (L < 0.35) continue;
      const behind = Math.abs(a) > 100 ? (rearSeen ? 0.15 : 0.6) : 0;  // артты радар көрмейді
      const sc = Math.min(L, 1) + 0.45 * Math.cos(V.wrap(ang - gA)) - behind - 0.002 * Math.abs(a);
      if (!best || sc > best.s) best = { s: sc, ang, L, a };
    }
    return best;
  }
  function escStart(why) {
    escCount++;
    if (escCount > 5) { link && link.send({ c: "stop" }); setAuto(false); log("Жол табылмады: 5 рет шығуға тырыстым. Кедергіні жылжытып, қайта бастаңыз"); return; }
    esc = { st: "scan", t0: bot.T };
    link && link.send({ c: "act", k: "SCAN" });
    log(`Кедергіден шығу (${why}): радар 180° сканерлейді`);
  }
  function escStep() {
    const el = bot.T - esc.t0;
    if (esc.st === "scan") {
      if (el < 3.2) return true;
      const b = bestHeading();
      if (!b) { esc = { st: "back", t0: bot.T }; log("Бос бағыт жоқ: артқа шегінемін"); return true; }
      esc = { st: "turn", t0: bot.T, ang: b.ang, L: b.L };
      log(`Бос бағыт: ${b.a > 0 ? "солға " : b.a < 0 ? "оңға " : "алға "}${Math.abs(b.a)}°, бос жол ${(b.L * 100).toFixed(0)} см`);
      return true;
    }
    if (esc.st === "back") {
      const blocked = typeof bot.rear === "number" && bot.rear < 0.18;
      if (el > 1.5 || blocked) { esc = { st: "scan", t0: bot.T }; link && link.send({ c: "act", k: "SCAN" }); return true; }
      link && link.send({ c: "vw", v: -0.08, w: 0 }); return true;
    }
    if (esc.st === "turn") {
      const e = V.wrap(esc.ang - bot.th);
      if (Math.abs(e) < 0.15 || el > 6) { esc = { st: "go", t0: bot.T, x0: bot.x, y0: bot.y, ang: esc.ang, L: esc.L }; return true; }
      const w = Math.sign(e) * V.clamp(Math.abs(2 * e), 0.7, 1.4);
      link && link.send({ c: "vw", v: 0, w: +w.toFixed(3) }); return true;
    }
    if (esc.st === "go") {
      const gone = Math.hypot(bot.x - esc.x0, bot.y - esc.y0), need = V.clamp(esc.L - 0.15, 0.2, 0.4);
      const front = bot.us[0] < 0.2 && Math.abs(bot.radarAng || 0) < 0.35;
      if (gone >= need || front || el > 5) {
        esc = null; bot.lastReplan = -9; bot.band = null; replanGlobal(); prog = { t: bot.T, d: Math.hypot(world.goal[0] - bot.x, world.goal[1] - bot.y), x: bot.x, y: bot.y };
        log("Шықтым: маршрут қайта құрылды, " + alg + " жалғастырады"); return false;
      }
      const w = V.clamp(1.5 * V.wrap(esc.ang - bot.th), -0.8, 0.8);
      link && link.send({ c: "vw", v: 0.12, w: +w.toFixed(3) }); return true;
    }
    esc = null; return false;
  }

  let goalBest = 9;
  function brain() {
    const dg = Math.hypot(world.goal[0] - bot.x, world.goal[1] - bot.y);
    if (dg < cfg.SIM.goal_tol + 0.02) {
      link && link.send({ c: "stop" }); setAuto(false); log(`Мақсатқа жетті (${(dg * 100).toFixed(0)} см)`); return;
    }
    goalBest = Math.min(goalBest, dg);
    if (esc && escStep()) return;
    // тұрып қалуды тану: 4 с ішінде мақсатқа 8 см-ге де жақындамаса, не алды 1,5 с бойы жабық болса
    if (bot.T - prog.t > 4) {
      const moved = Math.hypot(bot.x - (prog.x ?? bot.x), bot.y - (prog.y ?? bot.y));
      const stuck = prog.d - dg < 0.08 && moved < 0.2;
      prog = { t: bot.T, d: dg, x: bot.x, y: bot.y };
      if (stuck) { escStart("ілгері жылжымай тұр"); return; }
    }
    if (bot.us[0] < 0.17 && Math.abs(bot.radarAng || 0) < 0.35) { if (!frontT) frontT = bot.T; else if (bot.T - frontT > 1.5) { frontT = 0; escStart("алды жабық"); return; } }
    else if (bot.us[0] > 0.25) frontT = 0;
    if (goalBest < 0.25 && dg > goalBest + 0.06) {                 // мақсаттың жанынан өтіп, алыстай бастады
      link && link.send({ c: "stop" }); setAuto(false); log(`Мақсатқа жетті: жанынан ${(goalBest * 100).toFixed(0)} см қашықтықта өтті`); return;
    }
    bot.alg = alg;
    bot.maybeReplan();
    const t0 = performance.now();
    let [v, w] = alg === "DWA" ? bot.planDWA() : bot.planTEB();
    if (bot.T < bot.recoverUntil) { v = cfg.ROBOT.vmin; w = 0; }
    [v, w] = V.legLimit(v, w, cfg.ROBOT);
    [v, w] = bot.safety(v, w);
    if (dg < 0.35) v = Math.min(v, 0.04 + 0.6 * dg);              // мақсатқа жақындағанда баяулау
    bot.tp += performance.now() - t0; bot.k++;
    link && link.send({ c: "vw", v: +v.toFixed(4), w: +w.toFixed(3) });
    bot.cmd = [v, w];
    if (rec) rec.push({ t: +((performance.now() - recT0) / 1000).toFixed(2), cmd: [+v.toFixed(4), +w.toFixed(3)], path: bot.replans, conf: bot.per.confirmed().length });
  }

  function setAuto(on) {
    auto = on;
    if (!on) esc = null;
    $("bAuto").innerHTML = on ? '<svg class="i"><use href="#i-pause"/></svg><span>Тоқтату</span>' : '<svg class="i"><use href="#i-play"/></svg><span>Бастау</span>';
    if (!on && link) link.send({ c: "vw", v: 0, w: 0 });
  }

  function draw() {
    if ($("view-robot").hidden) return;
    scene.floor();
    if (link instanceof DemoLink) {                         // демо режимде нақты кедергілерді әлсіз көрсетеміз
      const g = scene.g; g.save(); g.globalAlpha = .28; scene.obstacles({ B: link.world.B, C: link.world.C, dyn: [], D: [] }, false); g.restore();
    }
    scene.path(bot.path, [2, 5], .85);
    scene.goalStart(world.goal, null, cfg.ROBOT.R);
    scene.trail(bot.trail, alg);
    if (tel) scene.cones(bot, bot.us, cfg.US, alg);
    scene.points(bot.per.pts, world.t, cfg.US.memory, alg);
    if (auto && alg === "DWA") scene.fan(bot, bot.viz);
    if (auto && alg === "TEB") scene.band(bot.viz);
    scene.robot(bot, alg, cfg.ROBOT.R, false);
  }

  function bar(label, val, max, txt, color, mid) {
    const u = mid ? V.clamp(val / max, -1, 1) : V.clamp(val / max, 0, 1);
    const st = mid ? `left:${u >= 0 ? 50 : 50 + 50 * u}%;width:${Math.abs(50 * u)}%` : `left:0;width:${100 * u}%`;
    return `<div class="bar"><span>${label}</span><div class="track${mid ? " mid" : ""}"><div class="fill" style="${st};background:${color}"></div></div><b>${txt}</b></div>`;
  }
  function telemetry() {
    const t = tel || {}, us = bot.us, rmax = cfg.US.rmax, col = d => d >= rmax - 1e-3 ? "#334155" : d < 0.3 ? "#ef4444" : "#22c55e";
    const ust = d => d >= rmax - 1e-3 ? "эхо жоқ" : (d * 100).toFixed(0) + " см";
    const ra = bot.radarAng || 0;
    $("tele").innerHTML =
      bar("Радар бұрышы", ra, cfg.US.radar.span, (ra * 180 / Math.PI).toFixed(0) + "°", "#0e7490", true) + bar("VL53L0X", us[0], rmax, ust(us[0]), col(us[0])) +
      (typeof bot.rear === "number" ? bar("Артқы HC-SR04", bot.rear, 0.8, bot.rear >= 0.8 ? "эхо жоқ" : (bot.rear * 100).toFixed(0) + " см", bot.rear < 0.18 ? "#ef4444" : "#22c55e") : "") +
      bar("Сол моторлар", bot.sl || 0, 100, (bot.sl || 0).toFixed(0) + "% PWM", R.COL[alg], true) +
      bar("Оң моторлар", bot.sr || 0, 100, (bot.sr || 0).toFixed(0) + "% PWM", R.COL[alg], true) +
      `<div class="kv"><span>Орны (x, y)</span><b>${bot.x.toFixed(2)}, ${bot.y.toFixed(2)} м</b><span>Бағыты θ</span><b>${(bot.th * 180 / Math.PI).toFixed(0)}°</b>
       <span>v / ω</span><b>${(bot.v * 100).toFixed(1)} см/с · ${bot.wz.toFixed(2)} рад/с</b>
       <span>Гироскоп</span><b>${t.imu === undefined ? "—" : t.imu ? "бар" : "жоқ"}</b><span>Нұсқа</span><b>${t.fw || "—"}</b>
       <span>Телеметрия</span><b>${rate.toFixed(1)} Гц</b></div>`;
    $("autoInfo").innerHTML = `<span>Режим</span><b>${auto ? alg + " (автономды)" : "қолмен / күту"}</b>
      <span>Мақсатқа дейін</span><b>${(Math.hypot(world.goal[0] - bot.x, world.goal[1] - bot.y) * 100).toFixed(0)} см</b>
      <span>Жоспарлау t<sub>p</sub></span><b>${(bot.tp / Math.max(bot.k, 1)).toFixed(2)} мс</b><span>Қайта жоспарлау</span><b>${bot.replans}</b>`;
  }

  // ===================== Басқару элементтері =====================
  const notes = {
    ble: "Bluetooth: Chrome немесе Edge (Windows, Android, macOS). Робот «Rover14» атымен көрінеді.",
    wifi: "Wi-Fi: компьютерді алдымен «Rover14» желісіне қос, сосын «Қосылу» бас. Ашылған кішкентай көпір терезесін жаппа.",
    demo: "Демо: виртуалды 4WD робот. Нақты робот жоқ кезде панельді, DWA мен TEB жұмысын тексеруге арналған."
  };
  document.querySelectorAll("#linkSeg button").forEach(b => b.onclick = () => {
    if (link) return;
    linkType = b.dataset.l; document.querySelectorAll("#linkSeg button").forEach(x => x.classList.toggle("on", x === b));
    $("wifiBox").hidden = linkType !== "wifi"; $("linkNote").textContent = notes[linkType];
  });
  $("bLink").onclick = async () => {
    if (link) { link.disconnect(); link = null; return; }
    try {
      link = linkType === "ble" ? new BleLink(onMsg, onState) : linkType === "wifi" ? new WifiLink(onMsg, onState, $("wifiIp").value.trim()) : new DemoLink(onMsg, onState, room);
      if (linkType === "demo") { bot.x = 0.3; bot.y = 0.3; bot.th = 0; bot.trail = []; bot.per.pts = []; }
      await link.connect();
      link.send({ c: "spd", v: spd });
      link.send({ c: "cfg", v: calToRobot() });
    } catch (e) { log("Қате: " + e.message); onState("off", "Қосылмаған"); }
  };
  $("bSelfLearn").onclick = () => {
    if (!link) { log("Алдымен роботқа қосылыңыз"); return; }
    if (learn) return;
    setAuto(false); link.send({ c: "stop" });
    learn = {}; $("bSelfLearn").querySelector("span").textContent = "Үйренуде…";
    log("Өз аяғын үйрену: 5 с, роботты қозғалтпа");
    setTimeout(() => {
      const res = {};
      for (const k in learn) {
        const a = learn[k], short = a.filter(r => r < 0.30);
        if (a.length >= 2 && short.length >= 0.5 * a.length) res[k] = Math.min(0.35, Math.max(...short) + 0.05);
      }
      learn = null; cal.self = res; $("bSelfLearn").querySelector("span").textContent = "Үйрену: 5 с";
      bot.per.pts = []; bot.scan = {};
      try { localStorage.setItem(CAL_KEY, JSON.stringify(cal)); } catch (e) {}
      selfText(); replanGlobal(); draw();
      log(Object.keys(res).length ? "Үйрендім. " + $("selfInfo").textContent : "Үйрендім: өз аяғы көрінбейді, сүзгі керек емес");
    }, 5000);
  };
  $("bSelfClear").onclick = () => { cal.self = {}; try { localStorage.setItem(CAL_KEY, JSON.stringify(cal)); } catch (e) {} selfText(); log("Өз аяғын сүзу тазартылды"); };
  $("bRec").onclick = () => {
    if (rec) { $("bRec").querySelector("span").textContent = "Жазу"; $("bRecDl").disabled = false; log(`Жазба тоқтады: ${rec.length} жол`); recDone = rec; rec = null; return; }
    rec = []; recT0 = performance.now(); $("bRec").querySelector("span").textContent = "Тоқтату"; $("bRecDl").disabled = true; log("Жазу басталды");
  };
  let recDone = null;
  $("bRecDl").onclick = () => {
    if (!recDone) return;
    const blob = new Blob([JSON.stringify({ fw: tel && tel.fw, alg, goal: world.goal, room, cal, rows: recDone })], { type: "application/json" });
    const a = document.createElement("a"), ts = new Date().toISOString().slice(0, 16).replace(/[-:T]/g, "");
    a.href = URL.createObjectURL(blob); a.download = `rover_log_${ts}.json`; a.click(); URL.revokeObjectURL(a.href);
  };
  $("bCalDef").onclick = () => { cal = Object.assign({}, CAL_DEF); buildCal(); calChanged(); log("Баптау әдепкі мәндерге қайтарылды"); };
  // Жылдамдық калибровкасы: 4 с бойы v = 0.25 м/с командасы, сосын нақты жолды өлшеп енгізу
  let stepTimer = null;
  $("bStepTest").onclick = () => {
    if (!link) { log("Алдымен роботқа қосылыңыз"); return; }
    if (stepTimer) { clearInterval(stepTimer); stepTimer = null; link.send({ c: "stop" }); $("bStepTest").querySelector("span").textContent = "Тест: 4 с алға"; return; }
    setAuto(false);
    const t0 = performance.now();
    $("bStepTest").querySelector("span").textContent = "Тоқтату";
    log("Жылдамдық тесті басталды: 4 с, v = 25 см/с");
    stepTimer = setInterval(() => {
      const el = (performance.now() - t0) / 1000;
      if (el >= 4) { clearInterval(stepTimer); stepTimer = null; link.send({ c: "stop" }); $("bStepTest").querySelector("span").textContent = "Тест: 4 с алға"; log("Тест бітті. Робот жүрген жолды өлшеп, см-мен жаз (күтілген: 100 см)."); return; }
      link.send({ c: "vw", v: 0.25, w: 0 });
    }, 100);
  };
  $("bStepApply").onclick = () => {
    const d = +$("stepMeas").value / 100;
    if (!(d > 0)) { log("Робот жүрген жолды см-мен жаз"); return; }
    const old = cal.vfull;
    cal.vfull = Math.min(1.2, Math.max(0.2, old * d / (0.25 * 4)));
    buildCal(); calChanged();
    log(`PWM 100% жылдамдығы: ${(old * 100).toFixed(0)} → ${(cal.vfull * 100).toFixed(0)} см/с (өлшенген жол ${(d * 100).toFixed(1)} см, күтілген 100 см)`);
  };
  document.querySelectorAll("#algSeg button").forEach(b => b.onclick = () => {
    alg = b.dataset.a; document.querySelectorAll("#algSeg button").forEach(x => x.classList.toggle("on", x === b)); bot.band = null; draw();
  });
  $("bAuto").onclick = () => {
    if (!link) { log("Алдымен роботқа қосылыңыз (немесе Демо режимін таңдаңыз)"); return; }
    if (auto) { setAuto(false); return; }
    world.goal = [V.clamp(+$("gx").value, 0.1, room[0] - 0.1), V.clamp(+$("gy").value, 0.1, room[1] - 0.1)];
    world.start = [bot.x, bot.y, bot.th];
    bot.done = false; bot.lastReplan = -9; bot.progT = bot.T; bot.progIdx = 0; goalBest = 9;
    esc = null; escCount = 0; frontT = 0; prog = { t: bot.T, d: Math.hypot(world.goal[0] - bot.x, world.goal[1] - bot.y), x: bot.x, y: bot.y };
    replanGlobal(); setAuto(true); log(`Автономды режим: ${alg}, мақсат (${world.goal[0].toFixed(2)}, ${world.goal[1].toFixed(2)})`);
  };
  $("bStopAll").onclick = () => { setAuto(false); link && link.send({ c: "stop" }); log("STOP"); };
  $("bResetPose").onclick = () => {
    const p0 = 0.35;                                                   // робот радиусы 14 см: қабырғадан 35 см
    bot.x = p0; bot.y = p0; bot.th = 0; bot.trail = []; bot.per.pts = [];
    link && link.send({ c: "pose", x: p0, y: p0, th: 0 }); replanGlobal(); draw(); log("Одометрия нөлденді: (0.35, 0.35), θ = 0°");
  };
  ["roomW", "roomH"].forEach(id => $(id).onchange = () => { setupWorld(); show(); });
  ["gx", "gy"].forEach(id => $(id).onchange = () => { world.goal = [+$("gx").value, +$("gy").value]; replanGlobal(); draw(); });
  document.querySelectorAll("#rTools button").forEach(b => b.onclick = () => {
    tool = b.dataset.tool; document.querySelectorAll("#rTools button").forEach(x => x.classList.toggle("on", x === b));
    $("rhint").classList.toggle("show", tool === "goal"); $("rcv").style.cursor = tool === "goal" ? "crosshair" : "default";
  });
  $("rcv").addEventListener("click", e => {
    if (tool !== "goal") return;
    const r = $("rcv").getBoundingClientRect(), [x, y] = scene.toWorld(e.clientX - r.left, e.clientY - r.top);
    if (x < 0.05 || y < 0.05 || x > room[0] - 0.05 || y > room[1] - 0.05) return;
    $("gx").value = x.toFixed(2); $("gy").value = y.toFixed(2); world.goal = [x, y]; replanGlobal(); draw();
  });
  // Қолмен басқару: басып тұрғанда жүреді, жібергенде тоқтайды
  document.querySelectorAll(".pad button").forEach(b => {
    const k = b.dataset.k;
    const go = e => { e.preventDefault(); if (!link) return; if (auto) setAuto(false); held = k; b.classList.add("on"); link.send({ c: "m", k });
      clearInterval(heldTimer); if (k !== "S") heldTimer = setInterval(() => link && link.send({ c: "m", k }), 300); };
    const stop = () => { if (held !== k) return; held = null; clearInterval(heldTimer); b.classList.remove("on"); link && link.send({ c: "m", k: "S" }); };
    b.addEventListener("pointerdown", e => { b.setPointerCapture(e.pointerId); go(e); });
    ["pointerup", "pointercancel", "lostpointercapture"].forEach(ev => b.addEventListener(ev, stop));
  });
  document.querySelectorAll("#spdSeg button").forEach(b => b.onclick = () => {
    spd = +b.dataset.s; document.querySelectorAll("#spdSeg button").forEach(x => x.classList.toggle("on", x === b)); link && link.send({ c: "spd", v: spd });
  });
  document.querySelectorAll(".acts button").forEach(b => b.onclick = () => { if (!link) return; setAuto(false); link.send({ c: "act", k: b.dataset.a }); });
  const keymap = { ArrowUp: "F", ArrowDown: "B", ArrowLeft: "L", ArrowRight: "R" };
  document.addEventListener("keydown", e => {
    if (!$("view-robot").hidden && (e.code === "Escape" || e.code === "Space") && !/INPUT/.test(document.activeElement.tagName)) {
      e.preventDefault(); $("bStopAll").click(); return;                 // Esc / Space — апаттық тоқтату
    }
    if ($("view-robot").hidden || !keymap[e.code] || e.repeat || /INPUT/.test(document.activeElement.tagName)) return;
    e.preventDefault(); const b = document.querySelector(`.pad button[data-k="${keymap[e.code]}"]`); b && b.dispatchEvent(new PointerEvent("pointerdown", { pointerId: 1 }));
  });
  document.addEventListener("keyup", e => {
    if ($("view-robot").hidden || !keymap[e.code]) return;
    const b = document.querySelector(`.pad button[data-k="${keymap[e.code]}"]`); b && b.dispatchEvent(new PointerEvent("pointerup", { pointerId: 1 }));
  });
  document.addEventListener("visibilitychange", () => { if (document.hidden && link && !auto) link.send({ c: "m", k: "S" }); });

  function show() { scene.fit(room[0], room[1]); draw(); telemetry(); }
  window.addEventListener("resize", () => { if (!$("view-robot").hidden) show(); });

  buildCal();
  selfText();
  setupWorld();
  log("Панель дайын. Байланыс түрін таңдап, «Қосылу» батырмасын бас.");
  window.RobotPanel = { show };
})();
