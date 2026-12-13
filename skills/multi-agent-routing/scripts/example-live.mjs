// Minimal live multi-agent planner on a grid, built from the bundled modules. Run: node example-live.mjs [--agents=30] [--n=60]
// Shows the loop that worked at full scale: plan once, move one step per tick, check the plan every 6 ticks (2 s at 1/3 s
// steps) and when someone gets a new goal; repair locally first (only the agents with new goals, around everyone else),
// else independence detection + windowed PBS with SIPP; if no plan in time, keep the previous plan while it is still clean,
// else everybody holds. Every agent here gets a new random goal on arrival, so the plan keeps changing.
import { solveID, plan1 } from './pbs.js';
import { findConflicts, at } from './hcbs.js';

const arg = (k, d) => { const a = process.argv.find((x) => x.startsWith(`--${k}=`)); return a ? +a.split('=')[1] : d; };
const N = arg('n', 60), NA = arg('agents', 30), TICKS = arg('ticks', 900), WIN = 40, R = 0.3, GAP = 0.2;   // centres ≥ 0.8 m apart: two agents may stand in neighbouring 1 m cells
let seed = 3; const rnd = () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; };
const grid = new Uint8Array(N * N); for (let i = 0; i < N * N * 0.12; i++) grid[Math.floor(rnd() * N * N)] = 1;   // 12 % static blocks
// a free cell that is not walled in (reachable from the first free cell) and that no other agent stands on or aims at
const reach = new Uint8Array(N * N); { const q = [grid.indexOf(0)]; reach[q[0]] = 1; while (q.length) { const c = q.pop(), x = c % N, y = (c - x) / N;
  for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1]]) { const X = x + dx, Y = y + dy, v = Y * N + X; if (X >= 0 && Y >= 0 && X < N && Y < N && !grid[v] && !reach[v]) { reach[v] = 1; q.push(v); } } } }
const taken = () => new Set(agents.flatMap((a) => [a.s, a.goal]));
const freeCell = () => { const T = taken(); for (;;) { const c = Math.floor(rnd() * N * N); if (reach[c] && !T.has(c)) return c; } };
const P = (s) => ({ x: (s % N) + 0.5, y: Math.floor(s / N) + 0.5 });

const agents = [];
for (let i = 0; i < NA; i++) { const a = { s: -1, goal: -1, arrived: 0 }; agents.push(a); a.s = freeCell(); a.goal = freeCell(); }

// the agent model the planners take: start, goal, succ(state) → [[to, cost]], h(state), pos(state), rad, cellOf
const model = (a) => ({
  start: a.s, goal: a.goal, rad: R, pos: P, cellOf: (x, y) => (x < 0 || y < 0 || x >= N || y >= N ? -1 : y * N + x),
  h: (s) => { const dx = Math.abs((s % N) - (a.goal % N)), dy = Math.abs(Math.floor(s / N) - Math.floor(a.goal / N)); return Math.max(dx, dy) + 0.41421356 * Math.min(dx, dy); },
  succ: (s) => { const o = [], x = s % N, y = (s - x) / N;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const X = x + dx, Y = y + dy; if (X < 0 || Y < 0 || X >= N || Y >= N) continue; const v = Y * N + X;
      if (v !== s && grid[v]) continue; if (dx && dy && (grid[y * N + X] || grid[Y * N + x])) continue;   // no corner cutting
      o.push([v, dx && dy ? Math.SQRT2 : 1]); }
    return o; },
  idle: a.s === a.goal,
});
// one time step of two agents: closest approach of two straight moves (closed form), ≥ 2R + GAP or it is a conflict
const conflict = (i, a0, a1, j, b0, b1) => {
  const p0 = P(a0), p1 = P(a1), q0 = P(b0), q1 = P(b1);
  const dx = p0.x - q0.x, dy = p0.y - q0.y, vx = p1.x - p0.x - (q1.x - q0.x), vy = p1.y - p0.y - (q1.y - q0.y), vv = vx * vx + vy * vy;
  const t = vv ? Math.max(0, Math.min(1, -(dx * vx + dy * vy) / vv)) : 0;
  return Math.hypot(dx + vx * t, dy + vy * t) < 2 * R + GAP;
};

let plan = null, base = 0; const stats = { local: 0, full: 0, fail: 0, hold: 0, ms: [] }; let minGap = Infinity, arrivals = 0;
const valid = (step) => { const off = step - base, ahead = plan.map((p) => p.slice(Math.min(off, p.length - 1))); return ahead.every((p, i) => p[0] === agents[i].s) && findConflicts(agents.map(() => null), ahead, conflict, WIN).length === 0; };
function replan(step, newGoal) {
  const M = agents.map(model), t0 = performance.now();
  if (plan && newGoal.size) {                                 // local repair: only the agents with a new goal, around everyone else
    const off = step - base, cur = plan.map((p, i) => (newGoal.has(i) ? [agents[i].s] : p.slice(Math.min(off, p.length - 1))));
    const higher = new Set(agents.map((_, i) => i).filter((i) => !newGoal.has(i) && !M[i].idle)); let ok = true;
    for (const i of newGoal) { const p = plan1(M, i, higher, cur, conflict, WIN, 20000); if (!p) { ok = false; break; } cur[i] = p; higher.add(i); }
    if (ok && !findConflicts(agents.map(() => null), cur, conflict, WIN).length) { plan = cur; base = step; stats.local++; stats.ms.push(performance.now() - t0); return true; }
  }
  const r = solveID(M, conflict, { window: WIN, timeLimitMs: 500 }); stats.ms.push(performance.now() - t0);
  if (r.ok) { plan = r.paths; base = step; stats.full++; return true; }
  stats.fail++; if (!stats.why) stats.why = r.reason;
  if (plan && valid(step)) return false;                    // keep the previous plan while it is still clean (and try again next step)
  stats.hold++; plan = agents.map((a) => [a.s]); base = step; return false;   // else everybody holds this step
}
let pending = true;
for (let step = 0; step < TICKS; step++) {
  const newGoal = new Set();
  agents.forEach((a, i) => { if (a.s === a.goal && step - a.arrived > 3) { a.goal = freeCell(); newGoal.add(i); arrivals++; } });
  if (pending || newGoal.size) pending = !replan(step, newGoal); else if (step % 6 === 0 && !valid(step)) pending = !replan(step, newGoal);
  const off = step - base, prev = agents.map((a) => a.s);
  agents.forEach((a, i) => { a.s = at(plan[i], off + 1); if (a.s === a.goal && prev[i] !== a.s) a.arrived = step; });
  for (let i = 0; i < NA; i++) for (let j = i + 1; j < NA; j++) { const p = P(agents[i].s), q = P(agents[j].s); minGap = Math.min(minGap, Math.hypot(p.x - q.x, p.y - q.y) - 2 * R); }
}
const ms = stats.ms.sort((a, b) => a - b);
console.log(JSON.stringify({ grid: N, agents: NA, ticks: TICKS, goalsReached: arrivals, local: stats.local, full: stats.full, failed: stats.fail, holds: stats.hold,
  medianMs: +ms[ms.length >> 1].toFixed(1), worstMs: +ms[ms.length - 1].toFixed(0), minGap: +minGap.toFixed(2), firstFailure: stats.why || null }));
