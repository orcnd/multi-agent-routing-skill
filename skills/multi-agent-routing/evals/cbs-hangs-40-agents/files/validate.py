#!/usr/bin/env python3
"""Check a multi-robot grid plan. Usage:
  python3 validate.py map.txt robots.json plan.json [--from T --base old_plan.json] [--block x,y@t ...]

map.txt: '#' = wall, '.' = free. Coordinates are [x, y] = [column, row], row 0 = first line.
robots.json: {"agents":[{"id","start":[x,y],"goal":[x,y]}]}
plan.json: {"paths": {"<id>": [[x,y], [x,y], ...]}}  (position at t = 0, 1, 2, ...; 4-connected moves or waits).
A robot that reaches the end of its list stays on its last cell for ever.
--from T --base old.json: replanning check; positions for t <= T must equal the old plan (history), starts are not
checked against robots.json, and blocks/conflicts are checked from T on.
--block x,y@t: cell becomes blocked from time t.
--goal id=x,y: override a robot's goal (after a goal change).
Prints the makespan and VALID or INVALID with the problems. Exit code 0 when valid."""
import json, sys

def main():
    a = sys.argv[1:]
    blocks, frm, base, goals_over = [], 0, None, {}
    pos = []
    i = 0
    while i < len(a):
        if a[i] == '--block':
            xy, t = a[i + 1].split('@'); x, y = map(int, xy.split(',')); blocks.append((x, y, int(t))); i += 2
        elif a[i] == '--goal':
            gid, xy = a[i + 1].split('='); goals_over[gid] = list(map(int, xy.split(','))); i += 2
        elif a[i] == '--from':
            frm = int(a[i + 1]); i += 2
        elif a[i] == '--base':
            base = a[i + 1]; i += 2
        else:
            pos.append(a[i]); i += 1
    mapf, robf, planf = pos
    rows = [l.rstrip('\n') for l in open(mapf) if l.strip()]
    def wall(x, y, t):
        if y < 0 or y >= len(rows) or x < 0 or x >= len(rows[y]) or rows[y][x] != '.':
            return True
        return any(bx == x and by == y and t >= bt for bx, by, bt in blocks)
    robots = {r['id']: r for r in json.load(open(robf))['agents']}
    for gid, g in goals_over.items():
        robots[gid]['goal'] = g
    plan = json.load(open(planf))
    paths = plan.get('paths', plan)
    paths = {k: [tuple(p) for p in v] for k, v in paths.items()}
    old = None
    if base:
        ob = json.load(open(base)); old = {k: [tuple(p) for p in v] for k, v in ob.get('paths', ob).items()}
    errs = []
    for rid in robots:
        if rid not in paths or not paths[rid]:
            errs.append(f'{rid}: no path')
    for rid in paths:
        if rid not in robots:
            errs.append(f'{rid}: unknown robot')
    paths = {k: v for k, v in paths.items() if k in robots and v}
    at = lambda p, t: p[t] if t < len(p) else p[-1]
    T = max(len(p) for p in paths.values()) - 1
    for rid, p in paths.items():
        r = robots[rid]
        if not frm and p[0] != tuple(r['start']):
            errs.append(f'{rid}: starts at {p[0]}, expected {tuple(r["start"])}')
        if p[-1] != tuple(r['goal']):
            errs.append(f'{rid}: ends at {p[-1]}, goal is {tuple(r["goal"])}')
        if old is not None:
            for t in range(frm + 1):
                if at(p, t) != at(old[rid], t):
                    errs.append(f'{rid}: history changed at t={t} ({at(p, t)} vs old {at(old[rid], t)})'); break
        for t in range(len(p)):
            if t >= frm and wall(p[t][0], p[t][1], t):
                errs.append(f'{rid}: on wall/obstacle {p[t]} at t={t}')
            if t and abs(p[t][0] - p[t - 1][0]) + abs(p[t][1] - p[t - 1][1]) > 1:
                errs.append(f'{rid}: illegal move {p[t-1]}->{p[t]} at t={t}')
        for bx, by, bt in blocks:
            if p[-1] == (bx, by):
                errs.append(f'{rid}: rests on obstacle {p[-1]}')
    ids = list(paths)
    for t in range(max(frm, 0), T + 1):
        seen = {}
        for rid in ids:
            c = at(paths[rid], t)
            if c in seen:
                errs.append(f'vertex conflict t={t}: {seen[c]} and {rid} at {c}')
            seen[c] = rid
        if t == 0 or t <= frm:
            continue
        for x in range(len(ids)):
            for y in range(x + 1, len(ids)):
                p, q = paths[ids[x]], paths[ids[y]]
                if at(p, t - 1) == at(q, t) and at(p, t) == at(q, t - 1) and at(p, t) != at(p, t - 1):
                    errs.append(f'swap conflict t={t-1}->{t}: {ids[x]} and {ids[y]}')
    def arrival(p):
        k = len(p) - 1
        while k > 0 and p[k - 1] == p[k]:
            k -= 1
        return k
    mk = max(arrival(p) for p in paths.values())
    print(f'robots {len(paths)}/{len(robots)}, makespan {mk}')
    for e in errs[:30]:
        print('  ' + e)
    print('INVALID' if errs else 'VALID', f'({len(errs)} problems)' if errs else '')
    sys.exit(1 if errs else 0)

main()
