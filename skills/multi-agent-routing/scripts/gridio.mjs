// Shared input/output helpers for plan-grid.mjs and check-plan.mjs: read a grid map, an agents file and a plan in the
// shapes people actually hand over, and write plans in one canonical shape. No dependencies.
//
// Coordinates are [x, y] = [column, row], row 0 = first line of the map. Cell id = y * W + x.
// Map text: '#', '@', 'T', 'O', 'X' are blocked; anything else ('.', ' ', letters for stations) is free.
// MovingAI .map files (header "type octile / height / width / map") are read too.
import { readFileSync } from 'node:fs';

const BLOCKED = new Set(['#', '@', 'T', 'O', 'X']);

export function readMap(file) {
  let lines = readFileSync(file, 'utf8').replace(/\r/g, '').split('\n');
  const mi = lines.findIndex((l) => l.trim() === 'map');
  if (lines[0]?.startsWith('type') && mi >= 0) lines = lines.slice(mi + 1);
  while (lines.length && lines[lines.length - 1].trim() === '') lines.pop();
  const H = lines.length, W = Math.max(...lines.map((l) => l.length));
  const blocked = new Uint8Array(W * H);
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const ch = lines[y][x];
    if (ch === undefined || BLOCKED.has(ch)) blocked[y * W + x] = 1;   // short lines are padded with walls
  }
  return { W, H, blocked, lines };
}

const pt = (p) => {
  if (Array.isArray(p)) return [Number(p[0]), Number(p[1])];
  if (p && typeof p === 'object' && 'x' in p) return [Number(p.x), Number(p.y)];
  throw new Error(`cannot read point ${JSON.stringify(p)}`);
};

// agents: {agents:[{id,start,goal}]} | [{id,start,goal}] | {id:{start,goal}}
export function readAgents(file) {
  const j = JSON.parse(readFileSync(file, 'utf8'));
  let arr = Array.isArray(j) ? j : Array.isArray(j.agents) ? j.agents : Array.isArray(j.robots) ? j.robots : null;
  if (!arr) arr = Object.entries(j).map(([id, v]) => ({ id, ...v }));
  return arr.map((a, i) => ({ id: String(a.id ?? a.name ?? i), start: pt(a.start), goal: pt(a.goal) }));
}

// plan: {paths:{id:[[x,y],...]}} | {paths:[[...]]} | {agents:[{id,path}]} | {id:[[x,y],...]}
// a point may be [x,y], {x,y} or {t,x,y}; with t given, the list is sorted by t and gaps are filled by waiting.
export function readPlan(file) {
  const j = JSON.parse(readFileSync(file, 'utf8'));
  let entries;
  if (j.paths && !Array.isArray(j.paths)) entries = Object.entries(j.paths);
  else if (Array.isArray(j.paths)) entries = j.paths.map((p, i) => [String(i), p]);
  else if (Array.isArray(j.agents)) entries = j.agents.map((a, i) => [String(a.id ?? i), a.path ?? a.route]);
  else if (Array.isArray(j)) entries = j.map((p, i) => [String(p.id ?? i), p.path ?? p]);
  else entries = Object.entries(j).filter(([, v]) => Array.isArray(v));
  const paths = new Map();
  for (const [id, raw] of entries) {
    if (!Array.isArray(raw)) throw new Error(`path of ${id} is not a list`);
    if (raw.length && raw[0] && typeof raw[0] === 'object' && !Array.isArray(raw[0]) && 't' in raw[0]) {
      const s = [...raw].sort((a, b) => a.t - b.t), out = [];
      for (const q of s) { while (out.length && out.length < q.t) out.push(out[out.length - 1]); out[q.t] = pt(q); }
      paths.set(id, out);
    } else paths.set(id, raw.map(pt));
  }
  return { paths, meta: j };
}

export const at = (p, t) => p[t < p.length ? t : p.length - 1];

// "x,y@t" or "x,y" (blocked from t = 0); several separated by ';' or given as repeated flags
export function parseBlocks(list) {
  const out = [];
  for (const item of list.flatMap((s) => s.split(';')).filter(Boolean)) {
    const [xy, t] = item.split('@'); const [x, y] = xy.split(',').map(Number);
    out.push({ x, y, t: t === undefined ? 0 : Number(t) });
  }
  return out;
}

export function args(argv) {
  const a = { _: [], block: [] };
  for (let k = 0; k < argv.length; k++) {
    const s = argv[k];
    if (!s.startsWith('--')) { a._.push(s); continue; }
    const [key, val] = s.slice(2).split('=');
    const v = val ?? (argv[k + 1] && !argv[k + 1].startsWith('--') ? argv[++k] : true);
    if (key === 'block') a.block.push(String(v)); else a[key] = v;
  }
  return a;
}

// shortest number of time steps from every cell to `goal` (BFS, unit time per move, 4 or 8 neighbours, no corner cutting)
export function bfsFrom(W, H, blocked, goal, moves = 4) {
  const D = new Int32Array(W * H).fill(-1), q = [goal]; D[goal] = 0;
  const dirs = moves === 8 ? [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]] : [[1, 0], [-1, 0], [0, 1], [0, -1]];
  for (let h = 0; h < q.length; h++) {
    const c = q[h], x = c % W, y = (c - x) / W;
    for (const [dx, dy] of dirs) {
      const X = x + dx, Y = y + dy; if (X < 0 || Y < 0 || X >= W || Y >= H) continue;
      const v = Y * W + X; if (blocked[v] || D[v] >= 0) continue;
      if (dx && dy && (blocked[y * W + X] || blocked[Y * W + x])) continue;
      D[v] = D[c] + 1; q.push(v);
    }
  }
  return D;
}
