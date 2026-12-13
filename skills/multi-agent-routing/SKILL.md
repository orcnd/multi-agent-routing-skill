---
name: multi-agent-routing
description: Plan and coordinate routes for many moving things at once (robots, AGVs, trucks, drones, game units, warehouse or yard vehicles, pedestrians in a sim) so they reach their goals without touching, and keep doing so while goals and obstacles change. Covers choosing the algorithm (A*, Theta*, Hybrid A*, ALT, CBS/EECBS, PBS, SIPP, independence detection, windowed/rolling-horizon planning), live replanning loops, local reactive avoidance (brake / dodge / re-route request), safety checks, and ready-to-run JavaScript planners. Use this skill whenever the user mentions path finding, shortest path, route optimisation, collision-free motion, traffic or fleet coordination, multi-robot or multi-vehicle scheduling, MAPF, deadlocks between moving agents, or a simulation where several agents move on a map, even if they never say "multi-agent". Also use it when a planner or simulation loop is slow, stuck, or produces collisions.
---

# Multi-agent routing

A toolkit and a set of hard-won rules from building a live planner for a fleet of 8 trucks and 16 robots on a
1 km x 1 km pad (0 collisions, plan updates in ~7 ms median, 1.5 % CPU). The code in `scripts/` is plain ES-module
JavaScript (Node 18+) with no dependencies; run it directly or copy what you need into the user's project.

## The short path for grid problems

When the user hands over a grid map plus starts and goals (a warehouse, a game level, a MAPF benchmark), do not write
a planner from scratch first. The bundled CLI already does the hard parts (agents resting on their goals, swaps,
ordering, time limits) and an independent checker proves the result:

```
node <skill>/scripts/plan-grid.mjs  --map map.txt --agents agents.json --out plan.json [--moves 4|8] [--time-limit 10000]
node <skill>/scripts/check-plan.mjs map.txt plan.json --agents agents.json        # last line: VERDICT: VALID / INVALID
```

Live change (a goal moves, an obstacle appears at time T): replan from where everyone is at T, keep history fixed:

```
node <skill>/scripts/plan-grid.mjs --map map.txt --agents new_goals.json --prefix old_plan.json --at T --block x,y@T --out plan2.json
node <skill>/scripts/check-plan.mjs map.txt plan2.json --agents new_goals.json --from T --block x,y@T
```

It tries local repair first (only agents whose goal changed or whose remaining path hits the new obstacle are
replanned; the rest keep their routes), then an exact joint search over up to 3 replanned agents (they may yield to
each other, which no priority order allows), and falls back to planning everyone. Users who run a live fleet care
about two things here, say both: which agents got new routes, and how much later the last one arrives. Formats: map text with `#` walls (MovingAI
`.map` also works), points `[x, y]` = `[column, row]`, plan `{"paths": {"id": [[x,y], ...]}}` with one entry per time
step. If the user wants another format, convert the output; keep the planner's semantics (position at t = list index,
agents stay on their last cell). Read the planner's stderr line: `makespan M (lower bound L)`; if M is well above L,
give it a longer `--time-limit` (its large neighbourhood search keeps improving) and say how far from the bound you are.
Report the result against the bound in the answer ("makespan 13, equal to the lower bound 13, so optimal").

**Validate every plan you hand over, whoever made it** (the CLI, your own code, the user's solver): run
`check-plan.mjs`, and also any checker the user supplies. Quote the verdict line. A plan is only "collision-free" once
an independent check says so over the whole horizon, including agents that have already arrived and stand on their
goals; that is the conflict hand-written checkers most often miss.

## First: name the problem

Most "make them not crash" requests are one of these. Pick before coding, because the right algorithm differs a lot.

| Situation | Problem class | Start with |
|---|---|---|
| One agent, fixed map, shortest way | single-source / point-to-point shortest path | A* with octile heuristic (`grid.js` `astar`), Theta* for any-angle smooth lines |
| One agent, many queries on the same map | repeated shortest paths | ALT landmarks heuristic (`alt.js`): precompute once, stays valid when walls are added |
| Car-like vehicle (turning radius, long body) | kinodynamic planning | Hybrid A* over (x, y, heading) + exact body-vs-obstacle check; then follow the curve at a speed profile (path–velocity decomposition) |
| Several agents, all known up front, need a good joint answer | MAPF (multi-agent path finding) | EECBS (`eecbs.js`) for ≤ ~20 grid agents; bounded-suboptimal with weight w |
| Many agents, mixed kinds, plan must be renewed constantly | lifelong / online MAPF | windowed PBS + SIPP + independence detection (`pbs.js`), inside the live loop below |
| Things the planner cannot know (animals, debris, people) | reactive avoidance | local layer on each agent: predict, brake, dodge, ask for a new route (see references/live-replanning.md) |

Read `references/algorithms.md` when choosing or explaining an algorithm (what each guarantees, where it broke for us,
measured behaviour). Read `references/live-replanning.md` before building any loop where agents move while the plan
changes. Read `references/working-method.md` when a run is slow, stuck, or its results look wrong; it is the debugging
playbook that saved most of the time in this project. Read `references/solver-hangs.md` when a MAPF solver (CBS
and friends) hangs, times out, or runs forever on more agents. Read `references/route-audit.md` when the plan is
valid but routes look wrong, too long, or the user asks whether they are optimal.

## The architecture that worked

Three layers, each with its own job and clock:

1. **Fleet planner (central, event + periodic).** Knows every agent's plan. Replans when someone gets a new goal or when
   the 2-second check finds a blocked cell or a clash in the next window. First tries *local repair* (plan only the
   agents with new goals around everybody else's current paths); falls back to independence detection + windowed PBS;
   if that fails in its time budget, keeps the previous plan while it is still clean, otherwise everyone holds.
2. **Local layer (each agent, every step).** Senses what the fleet planner does not know, predicts it (constant
   velocity is enough to start), and checks its own next seconds of plan: follow → brake → step aside → ask the fleet
   planner for a route round it. Any override rebases the joint plan (overridden agents stand) and asks for a replan.
3. **Safety layer (each agent, simplest code).** Stops outright when anything is inside stopping distance. Keep it
   deterministic and separate; it is the part a certifier will read (ISO 3691-4 for driverless industrial vehicles).

Learned models are fine for *perception* (what is that object?), not for the decision layer: you cannot prove an RL
policy always brakes. Vehicles in the same fleet share plans, so they are never surprises to each other.

## Bundled code (`scripts/`)

| File | What it gives you |
|---|---|
| `plan-grid.mjs` | CLI planner for grid maps: prioritized SIPP over many orders, PBS, EECBS, then large neighbourhood search, all under `--time-limit`; replanning mode with local repair and a small exact joint search |
| `check-plan.mjs` | independent checker + route audit: moves, walls, timed obstacles, vertex / swap / cross conflicts incl. resting agents, starts and goals; makespan and sum of costs against lower bounds, per-agent detours; `--render` prints ASCII frames |
| `gridio.mjs` | readers for maps, agents and plans in common shapes; BFS distance tables |
| `grid.js` | 8-connected grid helpers (no corner cutting), `FHeap`, `dijkstra`, `astar`, DDA line of sight, `thetaStar` |
| `alt.js` | `makeALT(N, grid, nL)` landmark heuristic for fast repeated A* |
| `bmssp.js` | Duan et al. 2025 single-source shortest paths (arXiv 2504.17033). Correct (matches Dijkstra to 1M cells) but not faster in practice: keep it for study, use Dijkstra/A* |
| `eecbs.js` | `solve({ N, grid, starts, goals, w, timeLimitMs, minD, window })` bounded-suboptimal MAPF on a grid; `conflicts()` with vertex, swap, cross and step-gap checks |
| `hcbs.js` | windowed EECBS for mixed agents behind a generic agent model; exports `at(path, t)` and `findConflicts` |
| `pbs.js` | `plan1` (SIPP for one agent among moving obstacles), `solve` (windowed PBS), `solveID` (independence detection on top) |
| `../references/local-layer-example.js` | the local layer and surprise handling from the full-size planner (excerpt to adapt: brake/dodge/stop, shared map, truck detour, robot lifting a box) |
| `example-live.mjs` | runnable live loop: `node example-live.mjs --agents=30 --n=60`. Prints goals reached, local vs full replans, median/worst ms, min gap |

The generic agent model used by `hcbs.js` and `pbs.js`:

```js
{ start, goal,                       // integer states (< 2^20): grid cell index, or index along a fixed curve
  succ: (s) => [[to, cost], ...],    // include [s, 1] to allow waiting
  h: (s) => lowerBoundToGoal,
  pos: (s) => ({ x, y }), rad,       // robots: SIPP needs pos + cellOf; trucks may give posT instead
  cellOf: (x, y) => cellIndex | -1,
  fixed: true?,                      // busy on the spot: everyone plans around it
  idle: true? }                      // waiting for work: yields to busy agents
conflict(i, a0, a1, j, b0, b1)       // true if agent i moving a0→a1 and j moving b0→b1 in one step come too close
```

Write `conflict` from real geometry (closest approach of the two straight moves, or body rectangles for long
vehicles), never from "same cell": diagonal moves that cross, and agents following each other at an angle, slip
through cell-equality checks.

Run `example-live.mjs` once in the user's environment before adapting it; it is the quickest proof the modules load.
