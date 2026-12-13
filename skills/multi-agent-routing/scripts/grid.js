// Grid graph shared by every planner here: N × N cells, 8-connected, straight step 1, diagonal √2,
// no corner cutting (a diagonal move needs both side cells free). Cell (x, y) has id y·N + x, centre (x + .5, y + .5).
export const S2 = Math.SQRT2;
export const DIRS = [[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]];
export const STEP = [1, 1, 1, 1, 1, S2, S2, S2, S2];
export function moveOK(N, grid, v, d) {
  const [dx, dy] = DIRS[d], x = v % N, y = (v - x) / N, X = x + dx, Y = y + dy;
  if (X < 0 || Y < 0 || X >= N || Y >= N || grid[Y * N + X]) return -1;
  if (dx && dy && (grid[y * N + X] || grid[Y * N + x])) return -1;
  return Y * N + X;
}
export const dirOf = (N, a, b) => { const dx = (b % N) - (a % N), dy = Math.floor(b / N) - Math.floor(a / N); return DIRS.findIndex(([p, q]) => p === dx && q === dy); };
export function pathCost(N, p) { let c = 0; for (let k = 1; k < p.length; k++) c += STEP[dirOf(N, p[k - 1], p[k])]; return c; }
// edge weight for the single-source solvers: the true length plus a tiny per-edge tie-breaker (the paper assumes all
// path lengths differ). The tie-breaker is below 1e-9 per edge, so distances stay exact to 1e-6.
export const wOf = (v, d) => STEP[d] + ((((v * 9 + d) * 2654435761) >>> 0) % 1000) * 1e-12;

// typed-array binary heap keyed by float
export class FHeap {
  constructor(cap = 1024) { this.k = new Float64Array(cap); this.v = new Int32Array(cap); this.n = 0; }
  push(key, val) {
    if (this.n === this.k.length) { const k = new Float64Array(this.n * 2), v = new Int32Array(this.n * 2); k.set(this.k); v.set(this.v); this.k = k; this.v = v; }
    let i = this.n++; const K = this.k, V = this.v; while (i) { const p = (i - 1) >> 1; if (K[p] <= key) break; K[i] = K[p]; V[i] = V[p]; i = p; } K[i] = key; V[i] = val;
  }
  pop() {
    const K = this.k, V = this.v, top = V[0], lk = K[--this.n], lv = V[this.n]; let i = 0;
    for (;;) { let c = 2 * i + 1; if (c >= this.n) break; if (c + 1 < this.n && K[c + 1] < K[c]) c++; if (K[c] >= lk) break; K[i] = K[c]; V[i] = V[c]; i = c; }
    K[i] = lk; V[i] = lv; return top;
  }
  get topKey() { return this.k[0]; }
}

// Dijkstra (binary heap): distance from src to every cell
export function dijkstra(N, grid, src) {
  const d = new Float64Array(N * N).fill(Infinity), h = new FHeap(4096); d[src] = 0; h.push(0, src);
  while (h.n) {
    const du = h.topKey, u = h.pop(); if (du > d[u]) continue;
    for (let k = 1; k < 9; k++) { const v = moveOK(N, grid, u, k); if (v < 0) continue; const nd = du + wOf(u, k); if (nd < d[v]) { d[v] = nd; h.push(nd, v); } }
  }
  return d;
}

// A* point to point with the octile heuristic
export function astar(N, grid, s, g) {
  const G = new Float64Array(N * N).fill(Infinity), P = new Int32Array(N * N).fill(-1), h = new FHeap(4096), gx = g % N, gy = Math.floor(g / N);
  const H = (v) => { const dx = Math.abs(v % N - gx), dy = Math.abs(Math.floor(v / N) - gy); return Math.max(dx, dy) + (S2 - 1) * Math.min(dx, dy); };
  G[s] = 0; h.push(H(s), s); let exp = 0;
  while (h.n) {
    const u = h.pop(); if (u === g) break; exp++;
    for (let k = 1; k < 9; k++) { const v = moveOK(N, grid, u, k); if (v < 0) continue; const nd = G[u] + STEP[k]; if (nd < G[v] - 1e-12) { G[v] = nd; P[v] = u; h.push(nd + H(v), v); } }
  }
  const path = []; if (G[g] < Infinity) for (let v = g; v >= 0; v = P[v]) path.push(v);
  return { length: G[g], path: path.reverse(), expanded: exp };
}

// exact cell walk (DDA) of a straight line; crossing a cell corner needs both side cells free
function lineFree(N, grid, x0, y0, x1, y1) {
  const bad = (x, y) => x < 0 || y < 0 || x >= N || y >= N || grid[y * N + x];
  let cx = Math.floor(x0), cy = Math.floor(y0); const ex = Math.floor(x1), ey = Math.floor(y1);
  if (bad(cx, cy)) return false;
  const dx = x1 - x0, dy = y1 - y0, sx = Math.sign(dx), sy = Math.sign(dy);
  const tDx = dx ? Math.abs(1 / dx) : Infinity, tDy = dy ? Math.abs(1 / dy) : Infinity;
  let tMx = dx ? (sx > 0 ? cx + 1 - x0 : x0 - cx) * tDx : Infinity, tMy = dy ? (sy > 0 ? cy + 1 - y0 : y0 - cy) * tDy : Infinity;
  for (let guard = 0; (cx !== ex || cy !== ey) && guard < 4 * N; guard++) {
    if (Math.abs(tMx - tMy) < 1e-12) { if (bad(cx + sx, cy) || bad(cx, cy + sy)) return false; cx += sx; cy += sy; tMx += tDx; tMy += tDy; }
    else if (tMx < tMy) { cx += sx; tMx += tDx; } else { cy += sy; tMy += tDy; }
    if (bad(cx, cy)) return false;
  }
  return true;
}
// a body of radius r can drive the straight segment: the centre line and both edge lines are clear
export function segClear(N, grid, ax, ay, bx, by, r = 0.2) {
  const L = Math.hypot(bx - ax, by - ay); if (L < 1e-9) return lineFree(N, grid, ax, ay, ax, ay);
  const nx = -(by - ay) / L * r, ny = (bx - ax) / L * r;
  return lineFree(N, grid, ax, ay, bx, by) && lineFree(N, grid, ax + nx, ay + ny, bx + nx, by + ny) && lineFree(N, grid, ax - nx, ay - ny, bx - nx, by - ny);
}
const ctr = (N, v) => [v % N + 0.5, Math.floor(v / N) + 0.5];
export const losCells = (N, grid, a, b) => { const [ax, ay] = ctr(N, a), [bx, by] = ctr(N, b); return segClear(N, grid, ax, ay, bx, by); };

// Theta*: any-angle A* (a node may take its grandparent as parent when the straight line is clear)
export function thetaStar(N, grid, s, g) {
  const G = new Float64Array(N * N).fill(Infinity), P = new Int32Array(N * N).fill(-1), closed = new Uint8Array(N * N), h = new FHeap(4096);
  const [gx, gy] = ctr(N, g), H = (v) => { const [x, y] = ctr(N, v); return Math.hypot(x - gx, y - gy); }, E = (a, b) => { const [ax, ay] = ctr(N, a), [bx, by] = ctr(N, b); return Math.hypot(ax - bx, ay - by); };
  G[s] = 0; P[s] = s; h.push(H(s), s); let exp = 0;
  while (h.n) {
    const u = h.pop(); if (closed[u]) continue; closed[u] = 1; if (u === g) break; exp++;
    for (let k = 1; k < 9; k++) {
      const v = moveOK(N, grid, u, k); if (v < 0 || closed[v]) continue;
      const pu = P[u];
      if (pu !== u && losCells(N, grid, pu, v)) { const nd = G[pu] + E(pu, v); if (nd < G[v] - 1e-12) { G[v] = nd; P[v] = pu; h.push(nd + H(v), v); } }
      else { const nd = G[u] + STEP[k]; if (nd < G[v] - 1e-12) { G[v] = nd; P[v] = u; h.push(nd + H(v), v); } }
    }
  }
  const path = []; if (G[g] < Infinity) for (let v = g; ; v = P[v]) { path.push(v); if (v === P[v]) break; }
  return { length: G[g], path: path.reverse(), expanded: exp };
}
