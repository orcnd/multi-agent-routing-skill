#!/usr/bin/env node
// Collision-free plan for many agents on a grid map, from the command line, always under a time limit.
//
//   node plan-grid.mjs --map map.txt --agents agents.json --out plan.json
//        [--moves 4|8] [--time-limit 10000] [--objective makespan|soc] [--seed 1]
//   replanning from time T (live change: new goals in agents.json, new obstacles via --block):
//   node plan-grid.mjs --map map.txt --agents new_agents.json --prefix old_plan.json --at T --block x,y@T --out plan2.json
//
// Agents file: {"agents":[{"id":"r1","start":[x,y],"goal":[x,y]}, ...]} ([x,y] = [column,row]); in replanning mode
// the starts are ignored: every agent starts where the old plan has it at time T.
//
// What it does (and why):
//   1. exact BFS distance tables per goal as heuristics (respects walls, so no hopeless searches)
//   2. replanning only: local repair first. Agents whose goal is unchanged and whose remaining path stays clear of the
//      new obstacles keep that path; only the others are planned (SIPP) around them. Least disruption, a few ms.
//   3. otherwise / if repair fails: PBS with independence detection (pbs.js solveID), then prioritized planning with
//      SIPP over several agent orders (longest trip first, then random) until the time limit; keeps the best plan
//      by the objective (makespan by default, then sum of costs).
//   4. every candidate is checked over the whole horizon (resting agents included) before it is accepted.
//   --methods prio,pbs,ecbs,lns picks the stages (default all), for comparing them.
// Output: {"moves","algorithm","makespan","sum_of_costs","lower_bound_makespan","paths":{id:[[x,y],...]}}, every path
// padded to the makespan (agents wait on their goal). Validate it with check-plan.mjs anyway.
import { writeFileSync } from 'node:fs';
import { readMap, readAgents, readPlan, at, parseBlocks, args, bfsFrom } from './gridio.mjs';
import { plan1, solveID } from './pbs.js';
import { solve as ecbs } from './hcbs.js';

const A = args(process.argv.slice(2));
if (!A.map || !A.agents) { console.error('usage: node plan-grid.mjs --map map.txt --agents agents.json --out plan.json [--moves 4|8] [--time-limit ms] [--objective makespan|soc] [--prefix old.json --at T] [--block x,y@t]'); process.exit(2); }
const t0 = performance.now();
const { W, H, blocked: staticBlocked } = readMap(A.map);
const moves = Number(A.moves || 4), timeLimit = Number(A['time-limit'] || 10000), objective = A.objective || 'makespan';
const agentsIn = readAgents(A.agents), blocks = parseBlocks(A.block);
const T0 = Number(A.at || 0), old = A.prefix ? readPlan(A.prefix).paths : null;
let seed = Number(A.seed || 1); const rnd = () => ((seed = (seed * 1664525 + 1013904223) >>> 0) / 4294967296);

// the map the new plan runs on: static walls + every --block cell (a block that appears later is treated as there now)
const blocked = staticBlocked.slice(); for (const b of blocks) blocked[b.y * W + b.x] = 1;
const id = (p) => p[1] * W + p[0], xy = (s) => [s % W, (s - (s % W)) / W];
const agents = agentsIn.map((a) => {
  const start = old ? (() => { const p = old.get(a.id); if (!p) throw new Error(`agent ${a.id} missing in --prefix plan`); return at(p, T0); })() : a.start;
  return { ...a, start };
});
for (const a of agents) {
  if (blocked[id(a.goal)]) { console.error(`agent ${a.id}: goal ${a.goal} is blocked`); process.exit(1); }
  if (staticBlocked[id(a.start)]) { console.error(`agent ${a.id}: start ${a.start} is a wall`); process.exit(1); }
}
{ const g = new Set(); for (const a of agents) { if (g.has(id(a.goal))) { console.error(`two agents share goal ${a.goal}: no plan can rest both there`); process.exit(1); } g.add(id(a.goal)); } }

const D = agents.map((a) => bfsFrom(W, H, blocked, id(a.goal), moves));
agents.forEach((a, i) => { if (D[i][id(a.start)] < 0) { console.error(`agent ${a.id}: goal unreachable from ${a.start}`); process.exit(1); } });
const dirs = moves === 8 ? [[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]] : [[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1]];
const pos = (s) => ({ x: (s % W) + 0.5, y: Math.floor(s / W) + 0.5 });
const model = (a, i) => ({
  start: id(a.start), goal: id(a.goal), rad: 0.3, pos, idle: id(a.start) === id(a.goal),
  cellOf: (x, y) => (x < 0 || y < 0 || x >= W || y >= H ? -1 : y * W + x),
  h: (s) => (D[i][s] < 0 ? 1e9 : D[i][s]),
  succ: (s) => { const o = [], [x, y] = xy(s);
    for (const [dx, dy] of dirs) { const X = x + dx, Y = y + dy; if (X < 0 || Y < 0 || X >= W || Y >= H) continue; const v = Y * W + X;
      if (v !== s && blocked[v]) continue; if (dx && dy && (blocked[y * W + X] || blocked[Y * W + x])) continue; o.push([v, dx && dy ? Math.SQRT2 : 1]); }
    return o; },
});
const M = agents.map(model);
// one step of two agents: closest approach of two straight moves; < 0.7 catches vertex, swap and diagonal cross
const conflict = (i, a0, a1, j, b0, b1) => {
  if (a1 === b1) return true; const p0 = pos(a0), p1 = pos(a1), q0 = pos(b0), q1 = pos(b1);
  const dx = p0.x - q0.x, dy = p0.y - q0.y, vx = p1.x - p0.x - (q1.x - q0.x), vy = p1.y - p0.y - (q1.y - q0.y), vv = vx * vx + vy * vy;
  const t = vv ? Math.max(0, Math.min(1, -(dx * vx + dy * vy) / vv)) : 0; return Math.hypot(dx + vx * t, dy + vy * t) < 0.7;
};
const clean = (paths) => { if (paths.some((p) => !p)) return false; const T = Math.max(...paths.map((p) => p.length));
  for (let t = 1; t < T; t++) for (let i = 0; i < paths.length; i++) for (let j = i + 1; j < paths.length; j++)
    if (conflict(i, at(paths[i], t - 1), at(paths[i], t), j, at(paths[j], t - 1), at(paths[j], t))) return false; return true; };
const arrival = (p) => { let k = p.length - 1; while (k > 0 && p[k - 1] === p[k]) k--; return k; };
const score = (paths) => { const arr = paths.map(arrival), mk = Math.max(...arr), soc = arr.reduce((a, b) => a + b, 0); return objective === 'soc' ? [soc, mk] : [mk, soc]; };
const better = (a, b) => !b || a[0] < b[0] || (a[0] === b[0] && a[1] < b[1]);
const maxD = Math.max(...agents.map((a, i) => D[i][id(a.start)]));
const lbSoc = agents.reduce((s, a, i) => s + D[i][id(a.start)], 0);
let window = Math.min(4 * W * H, 3 * maxD + 2 * agents.length + 20);
const left = () => timeLimit - (performance.now() - t0);

let best = null, bestScore = null, algo = '';
const offer = (paths, name) => { if (!paths || !clean(paths)) return false; const s = score(paths); if (better(s, bestScore)) { best = paths; bestScore = s; algo = name; } return true; };

// 1. local repair (replanning only)
const use = new Set(String(A.methods || 'prio,pbs,ecbs,lns,joint').split(','));   // --methods to compare stages
let movable = null;   // after a successful local repair, only these agents may change in the search below
if (old) {
  const rem = agents.map((a) => { const p = old.get(a.id).slice(T0).map(id); return p.length ? p : [id(a.start)]; });
  const affected = new Set(agents.map((a, i) => i).filter((i) => rem[i][rem[i].length - 1] !== M[i].goal || rem[i].some((s) => blocked[s])));
  const paths = agents.map((_, i) => (affected.has(i) ? null : rem[i]));
  const higher = new Set(agents.map((_, i) => i).filter((i) => !affected.has(i)));
  let ok = true;
  for (const i of [...affected].sort((a, b) => M[b].h(M[b].start) - M[a].h(M[a].start))) {
    const p = plan1(M, i, higher, paths, conflict, window, 200000); if (!p) { ok = false; break; } paths[i] = p; higher.add(i);
  }
  if (ok && offer(paths, `local repair (${affected.size} agent${affected.size === 1 ? '' : 's'} replanned)`)) movable = affected;
  if (movable) console.error(`local repair ok, replanned: ${[...affected].map((i) => agents[i].id).join(', ') || 'none'}`);
  else console.error('local repair failed, planning everyone from their current cells');
}
// 1b. small group after a local repair: exact joint search over the replanned agents (everyone else keeps its path).
//     A* over the joint positions with time as cost and max(distance to goal) as heuristic, so it minimises the
//     makespan of the group; the replanned agents may yield to each other in ways no priority order allows.
function jointSearch(group, fixedPaths, budgetMs) {
  const k = group.length, Tf = Math.max(0, ...fixedPaths.filter(Boolean).map((p) => p.length - 1)), tEnd = performance.now() + budgetMs;
  const others = fixedPaths.map((p, i) => (p && !group.includes(i) ? i : -1)).filter((i) => i >= 0);
  const hJ = (ps) => Math.max(...ps.map((s, a) => M[group[a]].h(s)));
  const restSafe = (ps, t) => { for (let u = t + 1; u <= Tf + 1; u++) for (let a = 0; a < k; a++) for (const o of others) if (conflict(group[a], ps[a], ps[a], o, at(fixedPaths[o], u - 1), at(fixedPaths[o], u))) return false; return true; };
  const open = [[hJ(group.map((i) => M[i].start)), 0, group.map((i) => M[i].start), null]], seen = new Set();
  let n = 0;
  while (open.length) {
    if ((++n & 255) === 0 && performance.now() > tEnd) return null;
    let bi = 0; for (let q = 1; q < open.length; q++) if (open[q][0] < open[bi][0] || (open[q][0] === open[bi][0] && open[q][1] > open[bi][1])) bi = q;
    const node = open[bi]; open[bi] = open[open.length - 1]; open.pop();
    const [, t, ps] = node;
    if (ps.every((s, a) => s === M[group[a]].goal) && restSafe(ps, t)) {
      const seq = []; for (let q = node; q; q = q[3]) seq.push(q[2]); seq.reverse();
      return group.map((_, a) => seq.map((p) => p[a]));
    }
    const key = ps.join(',') + '|' + Math.min(t, Tf + 1); if (seen.has(key)) continue; seen.add(key);
    if (t > Tf + 4 * maxD + 20) continue;
    // expand agent by agent so a bad move is pruned early
    const nt = t + 1, partial = [[]];
    for (let a = 0; a < k; a++) {
      const next = [];
      for (const pre of partial) for (const [to] of M[group[a]].succ(ps[a])) {
        if (M[group[a]].h(to) >= 1e9) continue;
        let bad = false;
        for (const o of others) if (conflict(group[a], ps[a], to, o, at(fixedPaths[o], t), at(fixedPaths[o], nt))) { bad = true; break; }
        for (let b = 0; b < pre.length && !bad; b++) if (conflict(group[a], ps[a], to, group[b], ps[b], pre[b])) bad = true;
        if (!bad) next.push([...pre, to]);
      }
      partial.length = 0; partial.push(...next);
      if (!partial.length) break;
    }
    for (const nps of partial) open.push([nt + hJ(nps), nt, nps, node]);
  }
  return null;
}
if (movable && movable.size && movable.size <= 3 && !A.full && use.has('joint')) {
  const group = [...movable], r = jointSearch(group, best, Math.min(left(), 0.5 * timeLimit));
  if (r) { const paths = best.slice(); group.forEach((i, a) => { paths[i] = r[a]; }); offer(paths, `local repair + joint search over ${group.map((i) => agents[i].id).join(', ')}`); }
}
// 2-4 run only when there was no replanning or the local repair failed (or --full).
const full = !best || A.full;
const elapsed = () => performance.now() - t0;
const primLB = () => bestScore && bestScore[0] === (objective === 'soc' ? lbSoc : maxD);
const enough = () => primLB() && (bestScore[1] === (objective === 'soc' ? maxD : lbSoc) || elapsed() > 0.3 * timeLimit);
const shuffled = () => { const o = agents.map((_, i) => i); for (let k = o.length - 1; k > 0; k--) { const r = Math.floor(rnd() * (k + 1)); [o[k], o[r]] = [o[r], o[k]]; } return o; };
// 2. prioritized planning (SIPP) over several orders: longest trip first, the given order, then random orders
const orders = [agents.map((_, i) => i).sort((a, b) => M[b].h(M[b].start) - M[a].h(M[a].start)), agents.map((_, i) => i)];
let tried = 0;
while (full && use.has('prio') && left() > 0 && tried < 400 && (elapsed() < 0.25 * timeLimit || !best) && !enough()) {
  const order = orders[tried] || shuffled(); tried++;
  const paths = agents.map(() => null), higher = new Set(); let ok = true;
  for (const i of order) { if (left() <= 0) { ok = false; break; } const p = plan1(M, i, higher, paths, conflict, window, 100000); if (!p) { ok = false; break; } paths[i] = p; higher.add(i); }
  if (ok) offer(paths, 'prioritized SIPP');
}
if (algo === 'prioritized SIPP') algo = `prioritized SIPP (best of ${tried} orders)`;
// 3. PBS + independence detection, then EECBS for small fleets: they settle crossings that no fixed order can
if (full && use.has('pbs') && !enough()) {
  for (let tries = 0; tries < 3 && left() > 0; tries++) {
    const r = solveID(M, conflict, { window, timeLimitMs: Math.max(50, Math.min(left(), 0.15 * timeLimit)), budget: 200000 });
    if (r.ok && offer(r.paths, 'PBS + independence detection')) break;
    if (r.ok) { window *= 2; continue; }                       // clean inside the window only: widen and retry
    if (process.env.DEBUG) console.error(`PBS: ${r.reason}`); break;
  }
}
if (full && use.has('ecbs') && agents.length <= 30 && !enough()) {
  const stop = elapsed() + 0.15 * timeLimit;
  for (const w of [1.0, 1.1]) {
    if (left() <= 0 || elapsed() >= stop) break;
    const r = ecbs(M, conflict, { w, window, timeLimitMs: Math.max(20, Math.min(left(), stop - elapsed())), budget: 200000 });
    if (process.env.DEBUG) console.error('EECBS', w, r.ok ? score(r.paths) : r.reason);
    if (r.ok && offer(r.paths, `EECBS w=${w}`)) break;
  }
}
// 4. large neighbourhood search (MAPF-LNS style): take the agent that arrives last plus a few agents in its way, drop
//    their paths, replan them around everyone else. Keep the new plan when it is no worse (moving sideways on a
//    plateau lets later rounds find the real improvement). This closes most of the gap between a greedy
//    prioritized plan and the optimum in narrow corridors.
let lnsIt = 0, lnsWin = 0, cur = best, curScore = bestScore;
const shortestCells = (i) => { const c = new Set(); let s = M[i].start; c.add(s); while (s !== M[i].goal) { s = M[i].succ(s).map(([v]) => v).reduce((a, b) => (D[i][b] >= 0 && D[i][b] < D[i][a] ? b : a), s); if (c.has(s)) break; c.add(s); } return c; };
const canMove = (j) => !movable || full || movable.has(j);
while ((full || (movable && movable.size)) && use.has('lns') && cur && agents.length > 1 && left() > 0 && !enough()) {
  lnsIt++;
  const arr = cur.map((p, i) => (canMove(i) ? arrival(p) : -1)), worst = Math.max(...arr), lates = arr.map((a, i) => (a === worst ? i : -1)).filter((i) => i >= 0);
  const movers = agents.map((_, j) => j).filter(canMove);
  const late = objective === 'soc' || rnd() < 0.2 ? movers[Math.floor(rnd() * movers.length)] : lates[Math.floor(rnd() * lates.length)];
  const cells = shortestCells(late), inWay = movers.filter((j) => j !== late && cur[j].some((s) => cells.has(s)));
  const pool = rnd() < 0.7 && inWay.length ? inWay : movers.filter((j) => j !== late);
  if (!pool.length && movers.length < 2 && lnsIt > 50) break;
  const k = Math.floor(rnd() * Math.min(4, pool.length)) + (pool.length ? 1 : 0), pick = new Set([late]);
  while (pick.size < k + 1 && pick.size < pool.length + 1) pick.add(pool[Math.floor(rnd() * pool.length)]);
  const rest = [...pick].filter((i) => i !== late); for (let q = rest.length - 1; q > 0; q--) { const r = Math.floor(rnd() * (q + 1)); [rest[q], rest[r]] = [rest[r], rest[q]]; }
  const order = rnd() < 0.5 ? [late, ...rest] : [...rest, late];
  const paths = cur.map((p, i) => (pick.has(i) ? null : p)), higher = new Set(agents.map((_, i) => i).filter((i) => !pick.has(i)));
  let ok = true;
  for (const i of order) { const p = plan1(M, i, higher, paths, conflict, window, 100000); if (!p) { ok = false; break; } paths[i] = p; higher.add(i); }
  if (!ok || !clean(paths)) continue;
  const s = score(paths);
  if (s[0] <= curScore[0]) { cur = paths; curScore = s; }
  if (better(s, bestScore)) { best = paths; bestScore = s; lnsWin++; }
}
if (process.env.DEBUG) console.error('LNS', lnsIt, lnsWin);
if (lnsWin) algo = `${algo} + LNS (${lnsWin} improvements in ${lnsIt} rounds)`;

if (!best) { console.error(`no conflict-free plan within ${timeLimit} ms. Try a longer --time-limit, check for agents that block a corridor at their goal, or plan in windows.`); process.exit(1); }
// output: prefix (history up to T) + new part, everyone padded to the makespan
const mk = Math.max(...best.map((p) => p.length - 1));
const out = {};
agents.forEach((a, i) => {
  const pre = old ? old.get(a.id).slice(0, T0).map((q) => [q[0], q[1]]) : [];
  while (old && pre.length < T0) pre.push(pre[pre.length - 1]);
  const p = best[i].map(xy); while (p.length <= mk) p.push(p[p.length - 1]);
  out[a.id] = [...pre, ...p];
});
const res = { moves, algorithm: algo, makespan: mk + T0, sum_of_costs: best.reduce((s, p) => s + arrival(p), 0) + (old ? T0 * agents.length : 0),
  lower_bound_makespan: maxD + T0, planning_ms: Math.round(performance.now() - t0), ...(old ? { replanned_from: T0 } : {}), paths: out };
const json = JSON.stringify(res, (k, v) => (Array.isArray(v) && v.length === 2 && typeof v[0] === 'number' ? `@@${v[0]},${v[1]}@@` : v), 1).replace(/"@@(-?\d+),(-?\d+)@@"/g, '[$1,$2]');
if (A.out) writeFileSync(A.out, json + '\n'); else console.log(json);
console.error(`${algo}: makespan ${res.makespan} (lower bound ${res.lower_bound_makespan}), sum of costs ${res.sum_of_costs}, ${res.planning_ms} ms`);
