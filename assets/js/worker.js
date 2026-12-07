/* Тәжірибелер сериясын фондық ағында орындау (бет қатып қалмауы үшін). */
importScripts("engine.js?v=15.1");
self.onmessage = e => {
  const { cfg, runs, modes } = e.data, V = self.V14;
  const jobs = [];
  for (const mode of modes) for (const s of [1, 2, 3, 4]) for (let r = 0; r < runs; r++) jobs.push([mode, s, 1000 * s + r]);
  const acc = {};
  jobs.forEach(([mode, s, seed], i) => {
    const sim = new V.Sim(s, cfg, { mode, jitter: true, seed }).runToEnd();
    const key = mode + "|" + s;
    acc[key] = acc[key] || { DWA: [], TEB: [] };
    for (const b of sim.bots) acc[key][b.alg].push(b.metrics());
    self.postMessage({ type: "progress", done: i + 1, total: jobs.length, label: (mode === "sensor" ? "Радар VL53L0X" : "идеал") + ", " + V.SCENARIOS[s].short });
  });
  const res = {};
  for (const key in acc) {
    res[key] = { mean: {}, std: {} };
    for (const a of V.ALGS) {
      res[key].mean[a] = {}; res[key].std[a] = {};
      for (const [k] of V.KEYS) {
        const xs = acc[key][a].map(m => m[k]), mu = xs.reduce((p, q) => p + q, 0) / xs.length;
        res[key].mean[a][k] = mu;
        res[key].std[a][k] = Math.sqrt(xs.reduce((p, q) => p + (q - mu) ** 2, 0) / xs.length);
      }
    }
  }
  self.postMessage({ type: "done", res, total: jobs.length });
};
