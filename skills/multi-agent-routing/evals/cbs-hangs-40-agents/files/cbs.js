// Conflict-Based Search (Sharon et al. 2015), 4-connected grid, unit moves and waits.
// High level: best-first over a constraint tree ordered by sum of costs. Low level: A* over (cell, time).
'use strict';

function key(x, y) { return x + ',' + y; }

function lowLevel(grid, start, goal, constraints) {
  // constraints: [{t, x, y}] vertex constraints and [{t, x, y, fx, fy}] edge constraints for this agent
  const H = grid.length, W = grid[0].length;
  const banned = new Set(constraints.map((c) => c.fx === undefined ? `${c.t}|${c.x},${c.y}` : `${c.t}|${c.fx},${c.fy}>${c.x},${c.y}`));
  const h = (x, y) => Math.abs(x - goal[0]) + Math.abs(y - goal[1]);
  const open = [{ x: start[0], y: start[1], t: 0, g: 0, f: h(start[0], start[1]), parent: null }];
  const closed = new Set();
  while (open.length) {
    open.sort((a, b) => a.f - b.f || b.g - a.g);
    const n = open.shift();
    if (n.x === goal[0] && n.y === goal[1]) {
      const path = []; for (let p = n; p; p = p.parent) path.push([p.x, p.y]); return path.reverse();
    }
    const k = `${n.t}|${n.x},${n.y}`; if (closed.has(k)) continue; closed.add(k);
    for (const [dx, dy] of [[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1]]) {
      const x = n.x + dx, y = n.y + dy, t = n.t + 1;
      if (x < 0 || y < 0 || x >= W || y >= H || grid[y][x] === '#') continue;
      if (banned.has(`${t}|${x},${y}`) || banned.has(`${t}|${n.x},${n.y}>${x},${y}`)) continue;
      open.push({ x, y, t, g: n.g + 1, f: n.g + 1 + h(x, y), parent: n });
    }
  }
  return null;
}

const at = (p, t) => p[Math.min(t, p.length - 1)];

function firstConflict(paths) {
  const T = Math.max(...paths.map((p) => p.length));
  for (let t = 0; t < T; t++) {
    for (let i = 0; i < paths.length; i++) for (let j = i + 1; j < paths.length; j++) {
      const a = at(paths[i], t), b = at(paths[j], t);
      if (a[0] === b[0] && a[1] === b[1]) return { type: 'v', i, j, t, x: a[0], y: a[1] };
      if (t > 0) {
        const a0 = at(paths[i], t - 1), b0 = at(paths[j], t - 1);
        if (a0[0] === b[0] && a0[1] === b[1] && b0[0] === a[0] && b0[1] === a[1])
          return { type: 'e', i, j, t, ax: a[0], ay: a[1], afx: a0[0], afy: a0[1], bx: b[0], by: b[1], bfx: b0[0], bfy: b0[1] };
      }
    }
  }
  return null;
}

function cbs(grid, starts, goals) {
  const root = { cons: starts.map(() => []), paths: [] };
  for (let i = 0; i < starts.length; i++) { root.paths[i] = lowLevel(grid, starts[i], goals[i], []); if (!root.paths[i]) return null; }
  root.cost = root.paths.reduce((s, p) => s + p.length - 1, 0);
  const open = [root];
  let expanded = 0;
  while (open.length) {
    open.sort((a, b) => a.cost - b.cost);
    const node = open.shift(); expanded++;
    const c = firstConflict(node.paths);
    if (!c) return { paths: node.paths, cost: node.cost, expanded };
    for (const side of [0, 1]) {
      const ag = side ? c.j : c.i;
      const con = c.type === 'v' ? { t: c.t, x: c.x, y: c.y }
        : side ? { t: c.t, x: c.bx, y: c.by, fx: c.bfx, fy: c.bfy } : { t: c.t, x: c.ax, y: c.ay, fx: c.afx, fy: c.afy };
      const cons = node.cons.map((l) => l.slice()); cons[ag].push(con);
      const p = lowLevel(grid, starts[ag], goals[ag], cons[ag]);
      if (!p) continue;
      const paths = node.paths.slice(); paths[ag] = p;
      open.push({ cons, paths, cost: paths.reduce((s, q) => s + q.length - 1, 0) });
    }
  }
  return null;
}

module.exports = { cbs, lowLevel, firstConflict };
