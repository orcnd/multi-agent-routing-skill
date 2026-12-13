// Windowed EECBS for mixed agents (grid robots, trucks on a fixed curve, vehicles busy on the spot).
// An agent is { start, goal, succ(state) → [[to, cost], …], h(state) }, states are integers < 2^20.
// conflict(i, a0, a1, j, b0, b1) is the geometric test for one time step (true = too close).
//   high level : explicit-estimation selection (CLEANUP / OPEN / FOCAL), branch = forbid one agent's step at time t
//   low level  : focal search over (state, time), counting conflicts with the other agents' current plans
//   window     : conflicts are only resolved for the next `window` steps (the plan is renewed long before then)
// Guarantee within the window: sum of costs ≤ w × lower bound.
const SH = 2 ** 20;
class Heap {
  constructor(less) { this.a = []; this.less = less; }
  get size() { return this.a.length; } peek() { return this.a[0]; }
  push(v) { const a = this.a; a.push(v); let i = a.length - 1; while (i) { const p = (i - 1) >> 1; if (!this.less(v, a[p])) break; a[i] = a[p]; i = p; } a[i] = v; }
  pop() { const a = this.a, top = a[0], last = a.pop(); if (a.length) { let i = 0; for (;;) { let c = 2 * i + 1; if (c >= a.length) break; if (c + 1 < a.length && this.less(a[c + 1], a[c])) c++; if (!this.less(a[c], last)) break; a[i] = a[c]; i = c; } a[i] = last; } return top; }
}
export const at = (p, t) => p[t < p.length ? t : p.length - 1];

function lowLevel(A, ag, cons, paths, w, window, conflict, budget) {
  const me = A[ag], vc = new Map(), tc = new Set(); let lastGoal = -1;   // vc: state → [[t0, t1], …] (state banned for that time range)
  for (const c of cons) if (c.a === ag) {
    if (c.v !== undefined) { let L = vc.get(c.v); if (!L) vc.set(c.v, (L = [])); L.push([c.t0, c.t1]); if (c.v === me.goal) lastGoal = Math.max(lastGoal, c.t1); }
    else { tc.add(c.t * SH * SH + c.from * SH + c.to); if (c.from === me.goal && c.to === me.goal) lastGoal = Math.max(lastGoal, c.t); }
  }
  const banned = (v, t) => { const L = vc.get(v); if (L) for (const [a, b] of L) if (t >= a && t <= b) return true; return false; };
  const clash = (s0, s1, t) => { if (t > window) return 0; let n = 0; for (let j = 0; j < A.length; j++) if (j !== ag && paths[j] && conflict(ag, s0, s1, j, at(paths[j], t - 1), at(paths[j], t))) n++; return n; };
  const maxT = lastGoal + 2 + Math.ceil(me.h(me.start) * 2) + 200;
  const byF = (a, b) => a.f < b.f || (a.f === b.f && a.g > b.g);
  const open = new Heap(byF), pending = new Heap(byF), focal = new Heap((a, b) => a.c < b.c || (a.c === b.c && byF(a, b)));
  const best = new Map(); let n0 = 0;
  const add = (n) => { const k = n.t * SH + n.s, o = best.get(k); if (o && o.g <= n.g + 1e-9) return; if (o) o.dead = true; best.set(k, n); open.push(n); pending.push(n); };
  add({ s: me.start, t: 0, g: 0, f: me.h(me.start), c: 0, p: null });
  for (;;) {
    while (open.size && (open.peek().closed || open.peek().dead)) open.pop();
    if (!open.size || ++n0 > budget) return null;
    const fmin = open.peek().f;
    while (pending.size && pending.peek().f <= w * fmin + 1e-9) { const q = pending.pop(); if (!q.closed && !q.dead) focal.push(q); }
    const n = focal.pop(); if (!n) return null; if (n.closed || n.dead) continue; n.closed = true;
    if (n.s === me.goal && n.t > lastGoal) { const path = []; for (let q = n; q; q = q.p) path.push(q.s); path.reverse(); return { path, lb: Math.min(fmin, n.f) }; }
    if (n.t >= maxT) continue;
    const t = n.t + 1;
    for (const [to, cost] of me.succ(n.s)) {
      if (banned(to, t) || tc.has(t * SH * SH + n.s * SH + to)) continue;
      const hv = me.h(to); if (!(hv < 1e9)) continue;
      const g = n.g + cost; add({ s: to, t, g, f: g + hv, c: n.c + clash(n.s, to, t), p: n });
    }
  }
}

export function findConflicts(A, paths, conflict, window, from = 1) {
  const T = Math.min(Math.max(...paths.map((p) => p.length)), window + 1), out = [];
  for (let t = from; t < T; t++) for (let i = 0; i < A.length; i++) for (let j = i + 1; j < A.length; j++)
    if (conflict(i, at(paths[i], t - 1), at(paths[i], t), j, at(paths[j], t - 1), at(paths[j], t))) out.push({ i, j, t });
  return out;
}

export function solve(A, conflict, { w = 1.05, window = 60, timeLimitMs = 300, budget = 60000 } = {}) {
  const T0 = performance.now(), st = { hl: 0, ll: 0 };
  const cost = (p, ag) => { let c = 0; for (let k = 1; k < p.length; k++) { const e = A[ag].succ(p[k - 1]).find(([to]) => to === p[k]); c += e ? e[1] : 1; } return c; };
  const root = { cons: [], paths: new Array(A.length).fill(null), lbs: [] };
  for (let i = 0; i < A.length; i++) { const r = lowLevel(A, i, [], root.paths, w, window, conflict, budget); st.ll++; if (!r) return { ok: false, reason: `no path for agent ${i}`, st }; root.paths[i] = r.path; root.lbs[i] = r.lb; }
  const finish = (n) => { n.cost = n.paths.reduce((a, p, i) => a + cost(p, i), 0); n.LB = n.lbs.reduce((a, b) => a + b, 0); n.conf = findConflicts(A, n.paths, conflict, window); n.d = n.conf.length; };
  finish(root);
  let err = 0, errN = 0; const hat = (n) => n.cost + n.d * (errN ? Math.max(0, err / errN) : 1);
  const open = [root];
  while (open.length) {
    if (performance.now() - T0 > timeLimitMs) return { ok: false, reason: 'time limit', st, ms: performance.now() - T0 };
    let bLB = open[0], bHat = open[0];
    for (const n of open) { if (n.LB < bLB.LB) bLB = n; if (hat(n) < hat(bHat)) bHat = n; }
    let bF = null; for (const n of open) if (hat(n) <= w * hat(bHat) && (!bF || n.d < bF.d || (n.d === bF.d && n.cost < bF.cost))) bF = n;
    const n = bF.cost <= w * bLB.LB + 1e-9 ? bF : bHat.cost <= w * bLB.LB + 1e-9 ? bHat : bLB;
    open.splice(open.indexOf(n), 1); st.hl++;
    if (!n.d) return { ok: true, paths: n.paths, cost: n.cost, lb: Math.min(n.cost, bLB.LB), ms: performance.now() - T0, st };
    const c = n.conf[0];
    for (const [ag, other] of [[c.i, c.j], [c.j, c.i]]) {
      // unsafe interval (as in CCBS): if standing still in its state at t already clashes with the other's plan, ban that
      // state for as long as the clash would last; otherwise ban just this one step
      const p = n.paths[ag], q = n.paths[other], v = at(p, c.t), stays = (tt) => conflict(ag, v, v, other, at(q, tt - 1), at(q, tt));
      let k;
      if (stays(c.t)) { let t1 = c.t; while (t1 < c.t + window && stays(t1 + 1)) t1++; k = { a: ag, v, t0: c.t, t1 }; }
      else k = { a: ag, t: c.t, from: at(p, c.t - 1), to: v };
      const cons = [...n.cons, k], r = lowLevel(A, ag, cons, n.paths, w, window, conflict, budget); st.ll++;
      if (!r) continue;
      const ch = { cons, paths: [...n.paths], lbs: [...n.lbs] }; ch.paths[ag] = r.path; ch.lbs[ag] = Math.max(n.lbs[ag], r.lb);
      finish(ch); if (ch.d < n.d) { err += (ch.cost - n.cost) / Math.max(1, n.d - ch.d); errN++; }
      open.push(ch);
    }
  }
  return { ok: false, reason: 'no solution', st, ms: performance.now() - T0 };
}
