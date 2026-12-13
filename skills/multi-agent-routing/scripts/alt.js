// ALT heuristic (A*, Landmarks, Triangle inequality): the trick road-navigation engines use. Distances from a few
// landmarks are computed once on the fixed map; then for any goal g and cell v, |d(L,g) − d(L,v)| ≤ d(v,g).
// New walls only make distances longer, so the estimate stays a valid lower bound without recomputing anything.
import { dijkstra, S2 } from './grid.js';
export function makeALT(N, grid, nL = 12) {
  const T0 = performance.now(), free = []; for (let i = 0; i < N * N; i++) if (!grid[i]) free.push(i);
  const L = [], D = [];
  let pick = free[0];                                    // farthest-point landmarks: each new one as far as possible from the others
  const far = new Float64Array(N * N).fill(Infinity);
  for (let k = 0; k < nL; k++) {
    const d = dijkstra(N, grid, pick); L.push(pick); D.push(d);
    let best = -1, bv = -1; for (const v of free) { if (d[v] < far[v]) far[v] = d[v]; if (far[v] < Infinity && far[v] > bv) { bv = far[v]; best = v; } }
    pick = best;
  }
  const oct = (a, b) => { const dx = Math.abs(a % N - b % N), dy = Math.abs(Math.floor(a / N) - Math.floor(b / N)); return Math.max(dx, dy) + (S2 - 1) * Math.min(dx, dy); };
  const make = (g) => { const dg = D.map((d) => d[g]); return (v) => { let m = oct(v, g); for (let k = 0; k < D.length; k++) { const a = D[k][v]; if (a < Infinity) { const x = Math.abs(dg[k] - a); if (x > m) m = x; } } return m - 1e-6; }; };
  return { heur: make, ms: performance.now() - T0, landmarks: L };
}
