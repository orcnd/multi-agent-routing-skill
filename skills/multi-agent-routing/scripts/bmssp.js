// Single-source shortest paths after Duan, Mao, Mao, Shu, Yin, "Breaking the Sorting Barrier for Directed
// Single-Source Shortest Paths" (arXiv 2504.17033): bounded multi-source shortest path (BMSSP) recursion with
// FindPivots (k rounds of Bellman-Ford relaxation), a mini-Dijkstra base case and the block data structure D
// (Insert / BatchPrepend / Pull). k = ⌊log^{1/3} n⌋, t = ⌊log^{2/3} n⌋, top level ⌈log n / t⌉.
// Departures from the paper, all for brevity: block splits sort (O(M log M)) instead of linear-time median
// selection, and the graph is not reduced to constant degree (the grid already has degree ≤ 8). Ties are broken
// by the per-edge tie-breaker in wOf, standing in for the paper's lexicographic path order.
import { moveOK, wOf } from './grid.js';

class BlockDS {                                          // Lemma 3.3
  constructor(M, B) { this.M = M; this.B = B; this.cur = new Map(); this.D0 = []; this.D1 = [{ ub: B, it: [] }]; }
  get size() { return this.cur.size; }
  insert(a, b) {
    const c = this.cur.get(a); if (c !== undefined && c <= b) return; this.cur.set(a, b);
    const D1 = this.D1; let lo = 0, hi = D1.length - 1; while (lo < hi) { const m = (lo + hi) >> 1; if (D1[m].ub >= b) hi = m; else lo = m + 1; }
    const blk = D1[lo]; blk.it.push(a, b);
    if (blk.it.length > 2 * this.M) {                    // split around the median
      const live = this.live(blk.it); if (live.length <= 2 * this.M) { blk.it = live; return; }
      const pairs = []; for (let i = 0; i < live.length; i += 2) pairs.push([live[i], live[i + 1]]); pairs.sort((p, q) => p[1] - q[1]);
      const h = pairs.length >> 1, low = pairs.slice(0, h), high = pairs.slice(h);
      D1.splice(lo, 1, { ub: low[low.length - 1][1], it: low.flat() }, { ub: blk.ub, it: high.flat() });
    }
  }
  live(it) { const o = []; for (let i = 0; i < it.length; i += 2) if (this.cur.get(it[i]) === it[i + 1]) o.push(it[i], it[i + 1]); return o; }
  batchPrepend(L) {                                     // every value in L is below everything already in D
    const best = new Map(); for (const [a, b] of L) { const c = best.get(a); if (c === undefined || b < c) best.set(a, b); }
    const keep = []; for (const [a, b] of best) { const c = this.cur.get(a); if (c === undefined || b < c) { this.cur.set(a, b); keep.push([a, b]); } }
    if (!keep.length) return;
    if (keep.length <= this.M) { this.D0.unshift({ it: keep.flat() }); return; }
    keep.sort((p, q) => p[1] - q[1]); const sz = Math.max(1, Math.ceil(this.M / 2)), blocks = [];
    for (let i = 0; i < keep.length; i += sz) blocks.push({ it: keep.slice(i, i + sz).flat() });
    this.D0.unshift(...blocks);
  }
  pull() {                                               // the ≤ M smallest keys and a bound separating them from the rest
    const got = [];
    const take = (list, isD1) => { let i = 0; for (; i < list.length && got.length < 2 * this.M + 2; i++) { const L = this.live(list[i].it); for (let j = 0; j < L.length; j += 2) got.push([L[j], L[j + 1]]); } return i; };
    const n0 = take(this.D0, false), n1 = got.length < 2 * this.M + 2 ? take(this.D1, true) : 0;
    got.sort((p, q) => p[1] - q[1]);
    const S = got.slice(0, this.M); for (const [a] of S) this.cur.delete(a);
    let x = this.B;
    if (got.length > this.M) x = got[this.M][1];
    else {                                               // everything we looked at is taken: the bound is the next live value, if any
      for (const list of [this.D0, this.D1]) for (const blk of list) for (let j = 0; j < blk.it.length; j += 2) if (this.cur.get(blk.it[j]) === blk.it[j + 1] && blk.it[j + 1] < x) x = blk.it[j + 1];
    }
    // drop emptied blocks (D1 keeps its last block, whose bound is B)
    this.D0 = this.D0.filter((b) => (b.it = this.live(b.it)).length);
    this.D1 = this.D1.filter((b, i, A) => (b.it = this.live(b.it)).length || i === A.length - 1);
    return { Bi: x, Si: S.map((p) => p[0]) };
  }
}

export function bmssp(N, grid, src, stats = null) {
  const n = N * N, db = new Float64Array(n).fill(Infinity), pred = new Int32Array(n).fill(-1), pw = new Float64Array(n);
  let free = 0; for (let i = 0; i < n; i++) if (!grid[i]) free++;
  const LG = Math.log2(Math.max(4, free)), k = Math.max(1, Math.floor(Math.cbrt(LG))), t = Math.max(1, Math.floor(LG ** (2 / 3))), top = Math.ceil(LG / t);
  db[src] = 0;
  const relax = (u, each) => { for (let d = 1; d < 9; d++) { const v = moveOK(N, grid, u, d); if (v >= 0) each(v, wOf(u, d)); } };

  function findPivots(B, S) {
    const W = new Set(S); let prev = S;
    for (let i = 0; i < k; i++) {
      const cur = new Set();
      for (const u of prev) relax(u, (v, w) => { const nd = db[u] + w; if (nd <= db[v]) { db[v] = nd; pred[v] = u; pw[v] = w; if (nd < B) cur.add(v); } });
      for (const v of cur) W.add(v);
      if (W.size > k * S.length) return { P: S, W };
      prev = cur;
    }
    // forest F of tight edges inside W; pivots = roots in S whose tree has ≥ k vertices
    const root = new Map(), Sset = new Set(S), size = new Map();
    const findRoot = (v) => { const chain = []; let x = v; while (!root.has(x)) { chain.push(x); const p = pred[x]; if (p < 0 || !W.has(p) || Sset.has(x) || Math.abs(db[p] + pw[x] - db[x]) > 1e-12) { root.set(x, x); break; } x = p; } const r = root.get(x); for (const c of chain) root.set(c, r); return r; };
    for (const v of W) { const r = findRoot(v); size.set(r, (size.get(r) || 0) + 1); }
    return { P: S.filter((u) => (size.get(u) || 0) >= k), W };
  }
  function baseCase(B, x) {
    const U0 = new Set(), h = [[db[x], x]];
    const pop = () => { let bi = 0; for (let i = 1; i < h.length; i++) if (h[i][0] < h[bi][0]) bi = i; return h.splice(bi, 1)[0]; };   // k is tiny (≈ 2): a list is enough
    while (h.length && U0.size < k + 1) {
      const [du, u] = pop(); if (du > db[u] || U0.has(u)) continue; U0.add(u);
      relax(u, (v, w) => { const nd = db[u] + w; if (nd <= db[v] && nd < B) { db[v] = nd; pred[v] = u; pw[v] = w; h.push([nd, v]); } });
    }
    if (U0.size <= k) return { Bp: B, U: [...U0] };
    let mx = -Infinity; for (const v of U0) mx = Math.max(mx, db[v]);
    return { Bp: mx, U: [...U0].filter((v) => db[v] < mx) };
  }
  function rec(l, B, S) {
    if (stats) stats.calls++;
    if (!S.length) return { Bp: B, U: [] };
    if (l === 0) return baseCase(B, S[0]);
    const { P, W } = findPivots(B, S);
    const D = new BlockDS(2 ** ((l - 1) * t), B);
    for (const x of P) D.insert(x, db[x]);
    let Bpi = P.length ? Math.min(...P.map((x) => db[x])) : B; const U = []; const limit = k * 2 ** (l * t);
    while (U.length < limit && D.size) {
      const { Bi, Si } = D.pull();
      const r = rec(l - 1, Bi, Si); Bpi = r.Bp; for (const u of r.U) U.push(u);
      const K = [];
      for (const u of r.U) relax(u, (v, w) => { const nd = db[u] + w; if (nd <= db[v]) { db[v] = nd; pred[v] = u; pw[v] = w; if (nd >= Bi && nd < B) D.insert(v, nd); else if (nd >= r.Bp && nd < Bi) K.push([v, nd]); } });
      for (const x of Si) if (db[x] >= r.Bp && db[x] < Bi) K.push([x, db[x]]);
      D.batchPrepend(K);
    }
    const Bp = Math.min(Bpi, B), out = new Set(U); for (const x of W) if (db[x] < Bp) out.add(x);
    return { Bp, U: [...out] };
  }
  rec(top, Infinity, [src]);
  if (stats) Object.assign(stats, { k, t, top });
  return db;
}
