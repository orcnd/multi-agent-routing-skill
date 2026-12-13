# Algorithms: what to use, what each promises, where it broke

## Single agent

- **Dijkstra / A\***: the baseline. On an 8-connected grid use costs 1 and √2 and the octile heuristic
  `max(dx,dy) + (√2−1)·min(dx,dy)`. With 4-connected moves the agents hug walls and take staircase corners, which
  looks wrong to people ("they all go via the corners"), so use 8 neighbours without corner cutting.
- **Theta\***: any-angle A* (line-of-sight shortcuts to the grandparent). Use a DDA line walk for line of sight, not
  sampling; sampling was the slow part. Check the line with the body width (centre line plus two edge lines).
- **Smoothed paths**: smoothing after planning can cut a corner into an obstacle or another agent's slot; keep the
  smoothing only if the smoothed segment passes the same clearance and conflict checks, otherwise revert it.
- **ALT (A\*, Landmarks, Triangle inequality)**: what road-navigation engines use. Dijkstra from ~12 farthest-point
  landmarks once; then `|d(L,g) − d(L,v)|` is a lower bound for any goal. New walls only lengthen distances, so the
  heuristic stays admissible without recomputation, which suits maps that gain obstacles over time.
- **BMSSP (Duan et al., "Breaking the Sorting Barrier", arXiv 2504.17033)**: O(m log^{2/3} n) single-source shortest
  paths. A theoretical result: the implementation matches Dijkstra exactly but loses on constant factors at every
  size we tried (up to 1M cells). The practical win for repeated queries is ALT, and for many agents it is avoiding
  full recomputation at all.
- **Hybrid A\*** for car-like vehicles: states (x, y, heading), motion primitives of a few curvatures, a heuristic from
  a 2D Dijkstra over cells with enough clearance, and an analytic finish (Hermite curve) when close to the goal. Check
  the body exactly (rectangle vs obstacle segments); a raster with padding misses thin lines that lie between cell
  centres. If the search fails, retry with a larger node budget and a greedier weight before giving up (U-turns far
  from the goal need it). Start/goal exemption zones must be small, or the vehicle is allowed to start through things.

## Several agents (MAPF)

Conflict types to check every step: vertex (same place), swap (exchange places), cross (two diagonals through one 2×2
square), follow-at-an-angle (closest approach during the step). One closed-form test covers all of them: minimum
distance of two linear motions over t ∈ [0,1] against `rA + rB + gap`.

- **CBS (Conflict-Based Search)**: optimal; high level branches on one conflict by forbidding one agent's move.
  Fine for a handful of agents; explodes with long vehicles, because one crossing of an 18 m truck is dozens of
  step-conflicts and CBS branches on them one by one.
- **EECBS**: bounded-suboptimal CBS (focal search + explicit estimation). Sum of costs ≤ w × optimum. The practical
  choice for ≤ ~20 grid agents planned in one go. Use w ≈ 1.05.
- **CCBS**: continuous-time CBS with unsafe intervals; the idea that carries over is interval constraints (forbid
  [t0, t1] in one branch) instead of single time steps.
- **PBS (Priority-Based Search)**: branches on *who goes first* for a conflicting pair, and the lower agent plans
  around the higher one's whole path. One branch settles a whole crossing, so it is the right tool for mixed fleets
  with long vehicles. Not complete (no order may exist), so pair it with a fallback.
- **SIPP (Safe Interval Path Planning)**: the low-level search for one agent among moving obstacles; states are
  (cell, safe interval), so waiting costs no extra states. Two details matter: precompute which cells each higher
  agent can come near (cell → list of (agent, t)), and always add an open-ended last interval beyond the planning
  window (checking one step past the window made parking spots look occupied forever and locked vehicles).
- **Independence detection (Standley)**: plan everyone alone, then jointly solve only the groups that actually clash;
  merge groups that touch. Turned an 8-truck joint search that timed out into many tiny ones.
- **Windowed / rolling horizon (RHCR)**: resolve conflicts only for the next W steps (we used 60 steps = 20 s) and
  replan long before the window runs out. Watch for livelock: an agent's move can be postponed past the window
  forever (see live-replanning.md).

## A perfect synchronised optimum?

Optimal MAPF is NP-hard (makespan or sum of costs); exact joint planning over the whole time horizon does not scale
past a few dozen agents, and it is obsolete the moment anything unplanned happens. What works in practice, and what
air-traffic and warehouse systems do: bounded-suboptimal joint planning over a short window, replanning on events and
on a fixed clock, plus local reactive control. Spend effort on fast replanning, not on a perfect first plan.

## Measured behaviour (this project, Node.js, one core)

- Full build, 8 trucks + 16 robots, 1 km pad, ~30 min of sim time: 3089 replans (1768 of them local repairs),
  median 6.9 ms, worst 0.5 s, planning = 1.5 % of simulated time; whole run 66 s wall clock.
- `example-live.mjs`, 30 agents on a 60×60 grid with 12 % blocks, new goal on every arrival: 774 goals in 900 steps,
  445 local repairs, 75 full replans, 0 failures, median 6 ms.
- Same build with surprises the fleet planner did not know (blown boxes, animals crossing; 12 or 24 per run, five
  seeds): all five completed, build time 25.6-26.5 min vs 25.6 without, 0 contacts with obstacles, 3-8 truck
  re-routes and 0-2 boxes lifted by robots per run. The cost of a good local layer is close to zero; the cost of a bad one was a
  fleet-wide deadlock.
- Replanning periodically (every 2 s) and on events gave the same quality as replanning every step for a fraction
  of the CPU; local repair carried most events.
