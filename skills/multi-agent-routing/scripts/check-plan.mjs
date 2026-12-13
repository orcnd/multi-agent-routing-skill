#!/usr/bin/env node
// Independent checker and route audit for a discrete-time grid plan. Run it on every plan before you hand it over.
//
//   node check-plan.mjs <map.txt> <plan.json> [--agents agents.json] [--moves 4|8] [--from T]
//                       [--block x,y@t ...] [--min-gap d] [--render] [--json]
//
// Checks (each one is a hard failure):
//   - every step is a wait or one move to a neighbour (4 or 8 neighbours; diagonals may not cut a blocked corner)
//   - no position is off the map or on a blocked cell (static map, plus --block cells from their time on)
//   - vertex conflict: two agents on one cell at one time, INCLUDING agents resting at their goal after their path ends
//   - edge (swap) conflict: two agents exchange cells in one step
//   - cross conflict (8 moves): two diagonal moves through the same 2x2 square at the same step
//   - with --agents: each path starts at the agent's start and ends at its goal; no agent missing or extra
//   - with --min-gap d: centres of two moving agents never closer than d during a step (closest approach of two
//     straight moves; use it when agents have a body, e.g. d = 2 * radius + margin)
// --from T: only conflicts and blocks at times >= T are checked (the steps before T are history in a replanning case).
//
// Audit (not a failure, printed for you to read): makespan and its lower bound, sum of costs and its lower bound,
// and per agent: arrival time, shortest possible, waits, revisits (back on a cell left earlier), detour.
// The agents listed under "look at" took clearly longer than needed: find out why before calling the plan good.
//
// Last line: "VERDICT: VALID ..." (exit 0) or "VERDICT: INVALID ..." (exit 1).
import { readMap, readAgents, readPlan, at, parseBlocks, args, bfsFrom } from './gridio.mjs';


const A = args(process.argv.slice(2));
if (A._.length < 2) { console.error('usage: node check-plan.mjs <map> <plan.json> [--agents agents.json] [--moves 4|8] [--from T] [--block x,y@t] [--min-gap d] [--render] [--json]'); process.exit(2); }
const { W, H, blocked, lines } = readMap(A._[0]);
const { paths } = readPlan(A._[1]);
const agents = A.agents ? readAgents(A.agents) : null;
const from = Number(A.from ?? 0), minGap = A['min-gap'] ? Number(A['min-gap']) : 0;
const blocks = parseBlocks(A.block);
const ids = [...paths.keys()], P = ids.map((id) => paths.get(id));
let moves = Number(A.moves || 0);
if (!moves) moves = P.some((p) => p.some((q, t) => t && Math.abs(q[0] - p[t - 1][0]) === 1 && Math.abs(q[1] - p[t - 1][1]) === 1)) ? 8 : 4;

const problems = [], push = (s) => problems.push(s);
const isBlocked = (x, y, t) => x < 0 || y < 0 || x >= W || y >= H || blocked[y * W + x] || blocks.some((b) => b.x === x && b.y === y && t >= b.t);
const T = Math.max(...P.map((p) => p.length)) - 1;   // last time step anyone moves; everyone rests on its last cell after its path ends

// agents file: starts, goals, missing/extra
if (agents) {
  const byId = new Map(agents.map((a) => [a.id, a]));
  for (const a of agents) if (!paths.has(a.id)) push(`agent ${a.id}: no path in the plan`);
  for (const id of ids) {
    const a = byId.get(id), p = paths.get(id); if (!a) { push(`plan has a path for unknown agent ${id}`); continue; }
    if (!p.length) { push(`agent ${id}: empty path`); continue; }
    if (from === 0 && (p[0][0] !== a.start[0] || p[0][1] !== a.start[1])) push(`agent ${id}: starts at ${p[0]} but its start is ${a.start}`);
    const e = p[p.length - 1]; if (e[0] !== a.goal[0] || e[1] !== a.goal[1]) push(`agent ${id}: ends at ${e} but its goal is ${a.goal}`);
  }
}

// single-agent checks
P.forEach((p, i) => {
  if (!p.length) return;
  for (let t = 0; t < p.length; t++) {
    const [x, y] = p[t];
    if (!Number.isInteger(x) || !Number.isInteger(y)) { push(`agent ${ids[i]} t=${t}: non-integer position ${p[t]}`); continue; }
    if (t >= from && isBlocked(x, y, t)) push(`agent ${ids[i]} t=${t}: on a blocked cell (${x},${y})`);
    if (!t) continue;
    const [x0, y0] = p[t - 1], dx = x - x0, dy = y - y0;
    if (Math.abs(dx) > 1 || Math.abs(dy) > 1 || (moves === 4 && dx && dy)) push(`agent ${ids[i]} t=${t}: jumps from (${x0},${y0}) to (${x},${y})`);
    else if (dx && dy && t >= from && (isBlocked(x, y0, t) || isBlocked(x0, y, t))) push(`agent ${ids[i]} t=${t}: diagonal cuts a blocked corner (${x0},${y0})->(${x},${y})`);
  }
  // an agent resting on its last cell must not sit on a cell that gets blocked later
  const e = p[p.length - 1]; for (const b of blocks) if (b.x === e[0] && b.y === e[1] && b.t >= p.length) push(`agent ${ids[i]}: rests at (${e}) which is blocked from t=${b.t}`);
});

// pairwise conflicts, over the whole horizon (resting agents included)
const key = (q) => q[1] * W + q[0];
for (let t = Math.max(from, 0); t <= T; t++) {
  const seen = new Map();
  for (let i = 0; i < P.length; i++) {
    if (!P[i].length) continue; const k = key(at(P[i], t));
    if (seen.has(k)) push(`vertex conflict t=${t}: ${ids[seen.get(k)]} and ${ids[i]} both at (${at(P[i], t)})`); else seen.set(k, i);
  }
  if (t === 0 || (from > 0 && t <= from)) continue;   // the move into time `from` is history
  for (let i = 0; i < P.length; i++) for (let j = i + 1; j < P.length; j++) {
    if (!P[i].length || !P[j].length) continue;
    const a0 = at(P[i], t - 1), a1 = at(P[i], t), b0 = at(P[j], t - 1), b1 = at(P[j], t);
    if (key(a0) !== key(a1) && key(a0) === key(b1) && key(a1) === key(b0)) { push(`swap conflict t=${t - 1}->${t}: ${ids[i]} and ${ids[j]} exchange (${a0}) and (${a1})`); continue; }
    const da = [a1[0] - a0[0], a1[1] - a0[1]], db = [b1[0] - b0[0], b1[1] - b0[1]];
    if (da[0] && da[1] && db[0] && db[1] && Math.min(a0[0], a1[0]) === Math.min(b0[0], b1[0]) && Math.min(a0[1], a1[1]) === Math.min(b0[1], b1[1]) && key(a0) !== key(b0))
      { push(`cross conflict t=${t - 1}->${t}: ${ids[i]} and ${ids[j]} cross diagonally in one 2x2 square`); continue; }
    if (minGap) {
      const dx = a0[0] - b0[0], dy = a0[1] - b0[1], vx = da[0] - db[0], vy = da[1] - db[1], vv = vx * vx + vy * vy;
      const s = vv ? Math.max(0, Math.min(1, -(dx * vx + dy * vy) / vv)) : 0, d = Math.hypot(dx + vx * s, dy + vy * s);
      if (d < minGap - 1e-9) push(`gap ${d.toFixed(2)} < ${minGap} at t=${t - 1}->${t}: ${ids[i]} and ${ids[j]}`);
    }
  }
}

// audit
const arrival = (p) => { let k = p.length - 1; while (k > 0 && key(p[k - 1]) === key(p[k])) k--; return k; };
const rows = P.map((p, i) => {
  if (!p.length) return null;
  const goal = agents?.find((a) => a.id === ids[i])?.goal ?? p[p.length - 1], start = p[0];
  const D = bfsFrom(W, H, blocked, goal[1] * W + goal[0], moves), sp = D[key(start)];
  const arr = arrival(p); let waits = 0, revisits = 0; const left = new Map();
  for (let t = 1; t <= arr; t++) {
    if (key(p[t]) === key(p[t - 1])) { waits++; continue; }
    left.set(key(p[t - 1]), t - 1); if (left.has(key(p[t]))) revisits++;
  }
  return { id: ids[i], arrival: arr, shortest: sp, waits, revisits, detour: sp >= 0 ? arr - sp : null };
}).filter(Boolean);
const makespan = Math.max(...rows.map((r) => r.arrival)), soc = rows.reduce((s, r) => s + r.arrival, 0);
const lbMk = Math.max(...rows.map((r) => r.shortest)), lbSoc = rows.reduce((s, r) => s + Math.max(0, r.shortest), 0);
const lookAt = rows.filter((r) => r.detour > Math.max(3, Math.ceil(0.25 * r.shortest)) || r.revisits > 1).map((r) => r.id);

if (A.render) {
  // ASCII frames: one letter per agent (a, b, c ... in plan order), '#' walls, 'x' blocks active at that time
  for (let t = Math.max(0, from); t <= T; t++) {
    const g = Array.from({ length: H }, (_, y) => Array.from({ length: W }, (_, x) => (blocked[y * W + x] ? '#' : '.')));
    for (const b of blocks) if (t >= b.t && g[b.y]) g[b.y][b.x] = 'x';
    P.forEach((p, i) => { if (p.length) { const [x, y] = at(p, t); if (g[y] && g[y][x] !== undefined) g[y][x] = String.fromCharCode(97 + (i % 26)); } });
    console.log(`t=${t}\n${g.map((r) => r.join('')).join('\n')}\n`);
  }
}

const verdict = problems.length ? `VERDICT: INVALID (${problems.length} problem${problems.length > 1 ? 's' : ''})` : 'VERDICT: VALID';
if (A.json) {
  console.log(JSON.stringify({ valid: !problems.length, problems, moves, makespan, lowerBoundMakespan: lbMk, sumOfCosts: soc, lowerBoundSoc: lbSoc, agents: rows, lookAt }, null, 1));
} else {
  console.log(`map ${W}x${H}, ${P.length} agents, ${moves}-connected, checked t>=${from}`);
  console.log(`makespan ${makespan} (lower bound ${lbMk}), sum of costs ${soc} (lower bound ${lbSoc})`);
  console.log('agent      arrival shortest waits revisits detour');
  for (const r of rows) console.log(`${r.id.padEnd(10)} ${String(r.arrival).padStart(7)} ${String(r.shortest).padStart(8)} ${String(r.waits).padStart(5)} ${String(r.revisits).padStart(8)} ${String(r.detour).padStart(6)}`);
  if (lookAt.length) console.log(`look at: ${lookAt.join(', ')} (much longer than their shortest way; find out who or what held them)`);
  for (const s of problems.slice(0, 40)) console.log(`  ${s}`);
  if (problems.length > 40) console.log(`  ... ${problems.length - 40} more`);
}
console.log(verdict);
process.exit(problems.length ? 1 : 0);
