# When a MAPF solver hangs

"It works with 5 agents and never finishes with 40" has a short list of causes. Check them in this order, because the
first three are bugs (the solver would hang even with infinite time) and the last is the algorithm's nature.

## 1. No wall-clock limit or node budget

Any search over joint plans can run for ever. Every solver call gets `timeLimitMs` and a node budget, checked inside
the loop, and returns `{ok: false, reason}` instead of spinning. The caller then has a fallback (see 5). Print a
progress line (nodes expanded, open list size, conflicts in the best node) every N nodes: a conflict count that does
not fall is a loop, not slow progress.

## 2. Goal constraints after arrival (the classic CBS bug)

The low-level search returns as soon as the agent first reaches its goal. If the constraint tree holds a vertex
constraint "agent i not at its goal at time t" for some t later than that arrival, the returned path ends early,
the agent is assumed to stand on its goal at t anyway, the same conflict comes back, the same child is generated, and
the high level loops for ever. Fix: the goal test must be `cell == goal && t > latest constraint on the goal cell for
this agent` (see `lastGoal` in `scripts/eecbs.js` / `scripts/hcbs.js`). The conflict detector and the low level
must agree that an arrived agent keeps occupying its goal.

## 3. Unbounded time dimension in the low level

A* over (cell, time) without a horizon never fails: when constraints make the goal unreachable it keeps waiting in
place, t grows, and the open list grows for ever. Bound time (`maxT = latest constraint + map size` or similar) and
return null past it. Same for duplicate detection: key closed states on (cell, t), and cap t.

## 4. The constraint tree is exponential

CBS branches on one conflict at a time; with k independent conflicts the tree has up to 2^k nodes before it even
reaches the solution depth, and corridor swaps add symmetric conflicts that CBS resolves one time step at a time.
Optimal MAPF is NP-hard; plain CBS is fine for roughly 5-20 agents on open maps and hopeless at 40 in tight spaces.
Measure before deciding: count high-level nodes per second and the conflict count at the root.

## 5. What to switch to (keep the old solver behind a flag for comparison)

| Need | Use | Bundled |
|---|---|---|
| Any valid plan fast, many agents | prioritized planning with SIPP, longest trip first, retry other orders | `plan-grid.mjs`, `pbs.js` `plan1` |
| Better quality, still fast | PBS (branches on who goes first) + independence detection | `pbs.js` `solveID` |
| Bounded-suboptimal guarantee | EECBS with w = 1.05-1.2 | `eecbs.js`, `hcbs.js` |
| Improve a valid plan while time remains | large neighbourhood search: replan the latest agent and those in its way | `plan-grid.mjs` |
| Hundreds of agents, or plan keeps changing | windowed / rolling-horizon PBS: resolve conflicts only in the next W steps, replan often | `pbs.js` with `window`, `example-live.mjs` |

When you explain the fix, say in plain words why CBS itself cannot scale, not only "too many conflicts": every
conflict it branches on doubles the constraint tree, so the work grows exponentially with the number of conflicts
(40 agents on a small map start with dozens), while bugs 1-3 make it loop even on easy inputs.

Whatever you switch to: keep a time limit, keep a fallback order (best plan so far, else a faster method, else
"everyone holds"), and validate the final plan with an independent checker (`check-plan.mjs`). Report what was
wrong (bugs 1-3 separately from the scaling limit 4), the measured run time before and after, and what was given up
(optimality guarantee) in exchange.
