// Windowed Priority-Based Search (PBS, Ma et al. 2019; windowed as in RHCR, Li et al. 2021).
// A conflict between i and j is settled by an order: either i goes first (j plans around i's whole path) or j does.
// Search is depth-first over these orders; each agent's path is found by A* over (state, time) that treats every
// higher-priority path as a hard obstacle. One branch settles a whole crossing, so long vehicles do not cause the
// step-by-step branching that conflict-based search suffers from.
// Agents: { start, goal, succ(state) → [[to, cost]], h(state), fixed?: true }. Fixed agents (busy on the spot) are
// above everyone. Conflicts are only resolved within `window` steps.
import { at } from './hcbs.js';
const SH = 2 ** 20;
class Heap {
  constructor(less) { this.a = []; this.less = less; }
  get size() { return this.a.length; }
  push(v) { const a = this.a; a.push(v); let i = a.length - 1; while (i) { const p = (i - 1) >> 1; if (!this.less(v, a[p])) break; a[i] = a[p]; i = p; } a[i] = v; }
  pop() { const a = this.a, top = a[0], last = a.pop(); if (a.length) { let i = 0; for (;;) { let c = 2 * i + 1; if (c >= a.length) break; if (c + 1 < a.length && this.less(a[c + 1], a[c])) c++; if (!this.less(a[c], last)) break; a[i] = a[c]; i = c; } a[i] = last; } return top; }
}

// SIPP for one agent among moving obstacles (the higher-priority paths): states are (cell, safe interval) instead of
// (cell, time step), so waiting costs no extra states. Cost = metres driven + 1 per step spent waiting.
// positions of the higher agents over the window, computed once; agents whose whole window stays far from the box
// around this agent's start and goal are dropped (they cannot matter for this search)
function relevant(A, ag, hs, paths, window) {
  const me = A[ag], ps = me.pos(me.start), pg = me.pos(me.goal), slack = Math.hypot(ps.x - pg.x, ps.y - pg.y) * 0.6 + 30;
  const bx0 = Math.min(ps.x, pg.x) - slack, bx1 = Math.max(ps.x, pg.x) + slack, by0 = Math.min(ps.y, pg.y) - slack, by1 = Math.max(ps.y, pg.y) + slack;
  const keep = [], P = new Map();
  for (const h of hs) {
    const f = A[h].pos || A[h].posT, arr = []; let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
    for (let t = 0; t <= window + 1; t++) { const q = f(at(paths[h], t)); arr.push(q); x0 = Math.min(x0, q.x); x1 = Math.max(x1, q.x); y0 = Math.min(y0, q.y); y1 = Math.max(y1, q.y); }
    const r = A[h].rad + me.rad + 2; if (x1 + r < bx0 || x0 - r > bx1 || y1 + r < by0 || y0 - r > by1) continue;
    keep.push(h); P.set(h, arr);
  }
  return { keep, P };
}
function sipp1(A, ag, hs0, paths, conflict, window, budget) {
  const me = A[ag], INF = 1e9, reach = me.rad + 0.31, { keep: hs, P } = relevant(A, ag, hs0, paths, window);
  // every cell each higher agent may come close to, per time step: cell → [[h, t], …] (built once, then only these are checked)
  const cand = new Map();
  for (const h of hs) { const r = reach + A[h].rad + 1.5, arr = P.get(h);
    for (let t = 1; t <= window + 1; t++) { const q = arr[t], q0 = arr[t - 1], cx = (q.x + q0.x) / 2, cy = (q.y + q0.y) / 2, rr = r + Math.hypot(q.x - q0.x, q.y - q0.y) / 2;
      for (let y = Math.floor(cy - rr); y <= Math.floor(cy + rr); y++) for (let x = Math.floor(cx - rr); x <= Math.floor(cx + rr); x++) { const c = me.cellOf(x, y); if (c < 0) continue; let L = cand.get(c); if (!L) cand.set(c, (L = [])); L.push(h, t); } } }
  const ivCache = new Map();
  const intervals = (s) => {                         // safe intervals of a state over [0, window], the last one open-ended if safe at the window's end
    let L = ivCache.get(s); if (L) return L; L = [];
    const C = cand.get(s), bad = new Set(); if (C) for (let k = 0; k < C.length; k += 2) { const h = C[k], t = C[k + 1]; if (!bad.has(t) && conflict(ag, s, s, h, at(paths[h], t - 1), at(paths[h], t))) bad.add(t); }
    let a = -1; for (let t = 0; t <= window; t++) { const b = bad.has(t); if (!b && a < 0) a = t; if (b && a >= 0) { L.push([a, t - 1]); a = -1; } }
    L.push([a >= 0 ? a : window + 1, INF]); ivCache.set(s, L); return L;   // beyond the window nobody is planned: free from then on
  };
  const moveOK = (s, to, t) => { if (t > window) return true; for (const c of [s, to]) { const C = cand.get(c); if (C) for (let k = 0; k < C.length; k += 2) if (C[k + 1] === t && conflict(ag, s, to, C[k], at(paths[C[k]], t - 1), at(paths[C[k]], t))) return false; } return true; };
  const I0 = intervals(me.start); if (!I0.length || I0[0][0] > 0) return null;
  const open = new Heap((x, y) => x.f < y.f || (x.f === y.f && x.t < y.t)), best = new Map(); let n = 0;
  open.push({ s: me.start, iv: 0, t: 0, g: 0, f: me.h(me.start), p: null }); best.set(me.start * 64, 0);
  while (open.size) {
    const c = open.pop(); if (++n > budget) return null;
    const I = intervals(c.s)[c.iv];
    if (c.s === me.goal && I[1] === INF) { const seq = []; for (let q = c; q; q = q.p) seq.push(q); seq.reverse(); const path = [seq[0].s]; for (let k = 1; k < seq.length; k++) { while (path.length < seq[k].t) path.push(seq[k - 1].s); path.push(seq[k].s); } return path; }
    for (const [to, cost] of me.succ(c.s)) {
      if (to === c.s) continue;
      const hv = me.h(to); if (!(hv < 1e9)) continue;
      const J = intervals(to);
      for (let j = 0; j < J.length; j++) {
        const [a, b] = J[j]; let t = Math.max(c.t + 1, a);
        if (t - 1 > I[1] || t > b) continue;            // must leave before our interval ends and arrive inside theirs
        while (t <= b && t - 1 <= I[1] && !moveOK(c.s, to, t)) t++;
        if (t > b || t - 1 > I[1]) continue;
        const key = to * 64 + j, g = c.g + cost + (t - c.t - 1);
        if ((best.get(key) ?? INF) <= t) continue; best.set(key, t);
        open.push({ s: to, iv: j, t, g, f: g + hv, p: c });
      }
    }
  }
  return null;
}
export function plan1(A, ag, higher, paths, conflict, window, budget) {
  if (A[ag].pos && !A[ag].fixed) return sipp1(A, ag, [...higher], paths, conflict, window, budget);
  const me = A[ag], hs = [...higher];
  const hit = (s0, s1, t) => { if (t > window) return false; for (const h of hs) if (conflict(ag, s0, s1, h, at(paths[h], t - 1), at(paths[h], t))) return true; return false; };
  const restOK = (s, t) => { for (let u = t + 1; u <= window; u++) if (hit(s, s, u)) return false; return true; };   // may it stay here from t on?
  const maxT = Math.ceil(me.h(me.start) * 3) + window + 60;
  const open = new Heap((a, b) => a.f < b.f || (a.f === b.f && a.g > b.g)), seen = new Set(); let n = 0;
  open.push({ s: me.start, t: 0, g: 0, f: me.h(me.start), p: null });
  while (open.size) {
    const c = open.pop(); if (++n > budget) return null;
    if (c.s === me.goal && restOK(c.s, c.t)) { const path = []; for (let q = c; q; q = q.p) path.push(q.s); return path.reverse(); }
    if (c.t >= maxT) continue;
    const t = c.t + 1;
    for (const [to, cost] of me.succ(c.s)) {
      const key = Math.min(t, window + 1) * SH + to;      // beyond the window time no longer matters
      if (seen.has(key)) continue;
      const hv = me.h(to); if (!(hv < 1e9)) continue;
      if (hit(c.s, to, t)) continue;
      seen.add(key); open.push({ s: to, t, g: c.g + cost, f: c.g + cost + hv, p: c });
    }
  }
  return null;
}
export function findConflict(A, paths, conflict, window, S = null) {
  const T = Math.min(Math.max(...paths.map((p) => p.length)), window + 1), ids = S ? [...S] : A.map((_, i) => i);
  for (let t = 1; t < T; t++) for (let x = 0; x < ids.length; x++) for (let y = x + 1; y < ids.length; y++) { const i = ids[x], j = ids[y];
    if (conflict(i, at(paths[i], t - 1), at(paths[i], t), j, at(paths[j], t - 1), at(paths[j], t))) return { i, j, t }; }
  return null;
}

// subset: the agents to plan (default all); the others keep `given` paths and are above everyone in the subset
export function solve(A, conflict, { window = 60, timeLimitMs = 800, budget = 40000, subset = null, given = null } = {}) {
  const T0 = performance.now(), n = A.length, st = { hl: 0, ll: 0 };
  const cost = (p) => p.length - 1;
  const S = subset ? new Set(subset) : new Set(A.map((_, i) => i)), ext = A.map((_, i) => i).filter((i) => !S.has(i));
  // above[i] = set of agents i must avoid (transitive closure of the order)
  const fixed = [...S].filter((i) => A[i].fixed);
  // traffic rule: a vehicle idling (waiting for work) gives way to every busy one in this search
  const busy = [...S].filter((i) => !A[i].fixed && !A[i].idle);
  const root = { above: A.map((a, i) => new Set(S.has(i) ? [...(a.fixed ? [] : fixed), ...ext, ...(a.idle && !a.fixed ? busy : [])] : [])), paths: A.map((_, i) => (S.has(i) ? null : given[i])) };
  for (const i of [...fixed, ...busy, ...[...S].filter((i) => !A[i].fixed && A[i].idle)]) {
    const p = plan1(A, i, root.above[i], root.paths, conflict, window, budget); st.ll++;
    if (!p) return { ok: false, reason: `no path for agent ${i}`, st };
    root.paths[i] = p;
  }
  const stack = [root];
  while (stack.length) {
    if (performance.now() - T0 > timeLimitMs) return { ok: false, reason: 'time limit', st, ms: performance.now() - T0 };
    const node = stack.pop(); st.hl++;
    const c = findConflict(A, node.paths, conflict, window, S);
    if (!c) return { ok: true, paths: node.paths, cost: node.paths.reduce((a, p) => a + cost(p), 0), ms: performance.now() - T0, st };
    const kids = [];
    for (const [hi, lo] of [[c.i, c.j], [c.j, c.i]]) {
      if (A[lo].fixed || node.above[hi].has(lo) || (A[hi].idle && !A[lo].idle)) continue;   // would make a cycle, lo cannot move, or an idle one would go first
      const above = node.above.map((s) => new Set(s));
      // lo and everyone below lo now also avoid hi and everything above hi
      const add = [hi, ...above[hi]];
      for (let k = 0; k < n; k++) if (k === lo || above[k].has(lo)) for (const x of add) if (x !== k) above[k].add(x);
      const paths = [...node.paths];
      // replan lo, then every agent below it that now clashes with someone above it (in an order that respects priorities)
      const order = [...S].filter((k) => k === lo || above[k].has(lo)).sort((x, y) => above[x].size - above[y].size);
      let ok = true;
      for (const k of order) {
        let clash = k === lo;
        if (!clash) for (const h of above[k]) { const T = Math.min(Math.max(paths[k].length, paths[h].length), window + 1); for (let t = 1; t < T && !clash; t++) if (conflict(k, at(paths[k], t - 1), at(paths[k], t), h, at(paths[h], t - 1), at(paths[h], t))) clash = true; if (clash) break; }
        if (!clash) continue;
        const p = plan1(A, k, above[k], paths, conflict, window, budget); st.ll++;
        if (!p) { ok = false; break; } paths[k] = p;
      }
      if (ok) kids.push({ above, paths, cost: paths.reduce((a, p) => a + cost(p), 0) });
    }
    kids.sort((a, b) => b.cost - a.cost); for (const k of kids) stack.push(k);  // cheaper child on top (depth first)
  }
  return { ok: false, reason: 'no order works', st, ms: performance.now() - T0 };
}

// Independence detection (Standley 2010) on top of PBS: plan everyone alone, then solve only the groups of agents
// that actually clash, each group around everyone else's paths. Groups that touch are merged.
export function solveID(A, conflict, { window = 60, timeLimitMs = 800, budget = 40000 } = {}) {
  const T0 = performance.now(), n = A.length, st = { hl: 0, ll: 0, groups: 0, biggest: 0 };
  const fixed = A.map((a, i) => (a.fixed ? i : -1)).filter((i) => i >= 0);
  const paths = new Array(n).fill(null);
  for (const i of [...fixed, ...A.map((_, i) => i).filter((i) => !A[i].fixed)]) {
    const p = plan1(A, i, new Set(A[i].fixed ? [] : fixed), paths, conflict, window, budget); st.ll++;
    if (!p) return { ok: false, reason: `no path for agent ${i}`, st };
    paths[i] = p;
  }
  const parent = A.map((_, i) => i), find = (x) => (parent[x] === x ? x : (parent[x] = find(parent[x])));
  for (let round = 0; round < 50; round++) {
    // all clashing pairs → groups
    const T = Math.min(Math.max(...paths.map((p) => p.length)), window + 1), clash = [];
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) { for (let t = 1; t < T; t++) if (conflict(i, at(paths[i], t - 1), at(paths[i], t), j, at(paths[j], t - 1), at(paths[j], t))) { clash.push([i, j]); break; } }
    if (!clash.length) return { ok: true, paths, ms: performance.now() - T0, st };
    for (const [i, j] of clash) parent[find(i)] = find(j);
    const groups = new Map(); for (const [i, j] of clash) for (const k of [i, j]) { const r = find(k); if (!groups.has(r)) groups.set(r, new Set()); }
    for (let k = 0; k < n; k++) if (groups.has(find(k))) groups.get(find(k)).add(k);
    for (const G of groups.values()) {
      const left = timeLimitMs - (performance.now() - T0); if (left <= 0) return { ok: false, reason: 'time limit', st, ms: performance.now() - T0 };
      const r = solve(A, conflict, { window, timeLimitMs: left, budget, subset: [...G], given: paths }); st.hl += r.st.hl; st.ll += r.st.ll; st.groups++; st.biggest = Math.max(st.biggest, G.size);
      if (!r.ok) return { ok: false, reason: `group of ${G.size} [${[...G].join(',')}]: ${r.reason}`, group: [...G], st, ms: performance.now() - T0 };
      for (const k of G) paths[k] = r.paths[k];
    }
  }
  return { ok: false, reason: 'groups did not settle', st, ms: performance.now() - T0 };
}
