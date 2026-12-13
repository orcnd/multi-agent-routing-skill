// EECBS-style bounded-suboptimal multi-agent path finding on the 8-connected grid of grid.js (+ wait), one move per step.
//   cost       : distance driven (straight 1, diagonal √2) + 1 per wait step
//   high level : explicit-estimation selection (CLEANUP by lower bound, OPEN by estimated cost, FOCAL by conflict count)
//   low level  : focal search over (cell, time) preferring paths with fewer conflicts; returns path + its lower bound
//   guarantee  : returned sum of costs ≤ w × (sum of per-agent lower bounds) ≤ w × optimum.  w = 1 → exact CBS.
//   distances  : the per-goal distance table (the heuristic) comes from a pluggable single-source solver (Dijkstra, BMSSP)
// Conflicts: vertex, swap, and cross (two diagonal moves through the same 2 × 2 square). Agents rest on their goal.
// Not included from full EECBS: bypassing, cardinal-conflict prioritisation, symmetry reasoning.
import { STEP, moveOK, dirOf, pathCost, dijkstra } from './grid.js';

class Heap {
  constructor(less) { this.a = []; this.less = less; }
  get size() { return this.a.length; }
  peek() { return this.a[0]; }
  push(v) { const a = this.a; a.push(v); let i = a.length - 1; while (i) { const p = (i - 1) >> 1; if (!this.less(v, a[p])) break; a[i] = a[p]; i = p; } a[i] = v; }
  pop() { const a = this.a, top = a[0], last = a.pop(); if (a.length) { let i = 0; for (;;) { let c = 2 * i + 1; if (c >= a.length) break; if (c + 1 < a.length && this.less(a[c + 1], a[c])) c++; if (!this.less(a[c], last)) break; a[i] = a[c]; i = c; } a[i] = last; } return top; }
}
const at = (p, t) => p[t < p.length ? t : p.length - 1];

function lowLevel(P, ag, cons, others, w) {
  const { N, grid } = P, NN = N * N, h = P.h[ag], s = P.S[ag], g = P.G[ag];
  const vc = new Set(), ec = new Set(); let lastGoal = -1;
  for (const c of cons) if (c.a === ag) { if (c.e) ec.add(c.t * NN * 9 + c.from * 9 + c.dir); else { vc.add(c.t * NN + c.v); if (c.v === g) lastGoal = Math.max(lastGoal, c.t); } }
  const occ = new Map(), mv = new Set(), leave = new Map(), rest = [];
  for (const p of others) { for (let t = 0; t < p.length; t++) { const k = t * NN + p[t]; occ.set(k, (occ.get(k) || 0) + 1); if (t) { mv.add(t * NN * NN + p[t - 1] * NN + p[t]); if (p[t] !== p[t - 1]) leave.set(t * NN + p[t - 1], p[t] - p[t - 1]); } } rest.push([p[p.length - 1], p.length - 1]); }
  const clash = (from, to, t) => {
    let n = occ.get(t * NN + to) || 0; for (const [c, te] of rest) if (c === to && t > te) n++;
    if (from !== to && mv.has(t * NN * NN + to * NN + from)) n++;
    const dx = (to % N) - (from % N), dy = Math.floor(to / N) - Math.floor(from / N);
    if (dx && dy) { const a = from + dx, b = from + dy * N; if (mv.has(t * NN * NN + a * NN + b) || mv.has(t * NN * NN + b * NN + a)) n++; }
    const lv = leave.get(t * NN + to); if (lv !== undefined && lv !== to - from) n++;                  // following into a cell left at an angle
    return n;
  };
  const maxT = lastGoal + 2 + Math.ceil(h(s)) + 2 * N;
  const byF = (a, b) => a.f < b.f || (a.f === b.f && a.g > b.g);
  const open = new Heap(byF), pending = new Heap(byF), focal = new Heap((a, b) => a.c < b.c || (a.c === b.c && byF(a, b)));
  const best = new Map(); let expanded = 0;
  const add = (n) => { const k = n.t * NN + n.v, o = best.get(k); if (o && o.g <= n.g + 1e-9) return; if (o) o.dead = true; best.set(k, n); open.push(n); pending.push(n); };
  add({ v: s, t: 0, g: 0, f: h(s), c: 0, p: null });
  for (;;) {
    while (open.size && (open.peek().closed || open.peek().dead)) open.pop();
    if (!open.size) return null;
    const fmin = open.peek().f;
    while (pending.size && pending.peek().f <= w * fmin + 1e-9) { const q = pending.pop(); if (!q.closed && !q.dead) focal.push(q); }
    const n = focal.pop(); if (!n) return null; if (n.closed || n.dead) continue; n.closed = true; expanded++;
    if (n.v === g && n.t > lastGoal) { const path = []; for (let q = n; q; q = q.p) path.push(q.v); path.reverse(); return { path, lb: Math.min(fmin, n.f), expanded }; }
    if (n.t >= maxT) continue;
    const t = n.t + 1;
    for (let d = 0; d < 9; d++) {
      const to = moveOK(N, grid, n.v, d); if (to < 0) continue; const ht = h(to); if (!(ht < 1e9)) continue;
      if (vc.has(t * NN + to) || ec.has(t * NN * 9 + n.v * 9 + d)) continue;
      const gg = n.g + STEP[d]; add({ v: to, t, g: gg, f: gg + ht, c: n.c + clash(n.v, to, t), p: n });
    }
  }
}

// conflict = during one step two vehicles (moving straight between cell centres) come closer than minD,
// or end in the same cell. Covers vertex, swap, cross and "follow at an angle" in one closed-form test.
function stepGap(N, a0, a, b0, b) {
  const ax = a0 % N, ay = (a0 - ax) / N, bx = b0 % N, by = (b0 - bx) / N;
  const dx0 = ax - bx, dy0 = ay - by, vx = (a % N - ax) - (b % N - bx), vy = (Math.floor(a / N) - ay) - (Math.floor(b / N) - by);
  const vv = vx * vx + vy * vy, s = vv ? Math.max(0, Math.min(1, -(dx0 * vx + dy0 * vy) / vv)) : 0;
  return Math.hypot(dx0 + vx * s, dy0 + vy * s);
}
export function conflicts(N, paths, minD = 0.7, window = Infinity) {
  const T = Math.min(Math.max(...paths.map((p) => p.length)), window + 1), out = [];
  for (let t = 1; t < T; t++) for (let i = 0; i < paths.length; i++) for (let j = i + 1; j < paths.length; j++) {
    const a0 = at(paths[i], t - 1), a = at(paths[i], t), b0 = at(paths[j], t - 1), b = at(paths[j], t);
    if (a === b) { out.push({ i, j, t, v: a }); continue; }
    if (stepGap(N, a0, a, b0, b) < minD - 1e-9) out.push({ i, j, t, e: [[a0, a], [b0, b]] });
  }
  return out;
}

export function solve({ N, grid, starts, goals, w = 1.05, timeLimitMs = 10000, sssp = dijkstra, heur = null, minD = 0.7, window = Infinity }) {
  const T0 = performance.now(), stats = { hlNodes: 0, llCalls: 0, llExpanded: 0, ssspMs: 0 };
  // heuristic per agent: a full distance table from a single-source solver (grid graph is symmetric: distance from the
  // goal = distance to it), or a cheap admissible estimate such as ALT landmarks (heur: goal → (cell → lower bound))
  const ts = performance.now(), h = goals.map((g) => { if (heur) return heur(g); const D = sssp(N, grid, g); return (v) => D[v]; }); stats.ssspMs = performance.now() - ts;
  const P = { N, grid, S: starts, G: goals, h };
  if (!heur) for (let i = 0; i < starts.length; i++) if (!(h[i](starts[i]) < 1e9)) return { ok: false, reason: `agent ${i} cannot reach its goal`, stats };
  const root = { cons: [], paths: [], lbs: [] };
  for (let i = 0; i < starts.length; i++) {
    const r = lowLevel(P, i, [], root.paths, w); stats.llCalls++; if (!r) return { ok: false, reason: 'no root path', stats };
    stats.llExpanded += r.expanded; root.paths.push(r.path); root.lbs.push(r.lb);
  }
  const finish = (n) => { n.cost = n.paths.reduce((a, p) => a + pathCost(N, p), 0); n.LB = n.lbs.reduce((a, b) => a + b, 0); n.conf = conflicts(N, n.paths, minD, window); n.d = n.conf.length; };
  finish(root);
  let err = 0, errN = 0; const hat = (n) => n.cost + n.d * (errN ? Math.max(0, err / errN) : 1);
  const open = [root];
  while (open.length) {
    if (performance.now() - T0 > timeLimitMs) return { ok: false, reason: 'time limit', stats, ms: performance.now() - T0 };
    let bLB = open[0], bHat = open[0];
    for (const n of open) { if (n.LB < bLB.LB) bLB = n; if (hat(n) < hat(bHat)) bHat = n; }
    let bF = null; for (const n of open) if (hat(n) <= w * hat(bHat) && (!bF || n.d < bF.d || (n.d === bF.d && n.cost < bF.cost))) bF = n;
    const n = bF.cost <= w * bLB.LB + 1e-9 ? bF : bHat.cost <= w * bLB.LB + 1e-9 ? bHat : bLB;
    open.splice(open.indexOf(n), 1); stats.hlNodes++;
    if (!n.d) {
      const lb = Math.min(n.cost, bLB.LB);
      return { ok: true, paths: n.paths, soc: n.cost, makespan: Math.max(...n.paths.map((p) => p.length - 1)), lowerBound: lb, w, ms: performance.now() - T0, stats };
    }
    const c = n.conf[0];
    const branch = c.v !== undefined
      ? [{ a: c.i, v: c.v, t: c.t }, { a: c.j, v: c.v, t: c.t }]
      : [{ a: c.i, e: true, from: c.e[0][0], dir: dirOf(N, ...c.e[0]), t: c.t }, { a: c.j, e: true, from: c.e[1][0], dir: dirOf(N, ...c.e[1]), t: c.t }];
    for (const k of branch) {
      const cons = [...n.cons, k], ag = k.a;
      const r = lowLevel(P, ag, cons, n.paths.filter((_, q) => q !== ag), w); stats.llCalls++;
      if (!r) continue; stats.llExpanded += r.expanded;
      const ch = { cons, paths: [...n.paths], lbs: [...n.lbs] }; ch.paths[ag] = r.path; ch.lbs[ag] = Math.max(n.lbs[ag], r.lb);
      finish(ch);
      if (ch.d < n.d) { err += (ch.cost - n.cost) / Math.max(1, n.d - ch.d); errN++; }
      open.push(ch);
    }
  }
  return { ok: false, reason: 'no solution', stats };
}

// 4 corners → opposite corners, nObs random rectangles in the middle
export function scenario(N = 100, nObs = 15, seed = 1) {
  let s = seed >>> 0 || 1; const rnd = () => ((s = (s * 16807) % 2147483647) / 2147483647);
  const grid = new Uint8Array(N * N), obs = [];
  for (let k = 0; k < nObs; k++) {
    const w = 3 + Math.floor(rnd() * 12), h = 3 + Math.floor(rnd() * 12), x = Math.floor(N * 0.12 + rnd() * (N * 0.76 - w)), y = Math.floor(N * 0.12 + rnd() * (N * 0.76 - h));
    obs.push([x, y, w, h]); for (let i = x; i < x + w; i++) for (let j = y; j < y + h; j++) grid[j * N + i] = 1;
  }
  const c = [0, N - 1, N * (N - 1), N * N - 1];
  return { N, grid, obs, starts: c, goals: [c[3], c[2], c[1], c[0]], seed };
}
