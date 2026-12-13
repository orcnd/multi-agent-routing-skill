# Working method: how to get a planner or simulation to the goal fast

These habits carry over to any long-running search, simulation, optimiser, or batch job, not only routing.

## Never let a run spin

- Give every run a wall-clock limit and a no-progress watchdog (e.g. "no event in 500 s of sim time → stop").
- When the watchdog fires, dump the state: every agent's mode, current job, position, goal, how often it was held.
  One dump showed robots trapped by a net hooked over their cells; it would have taken hours to guess.
- Print a compact progress line every N steps (sim time, wall time, work done, replans, failures, one letter per
  agent mode). A frozen mode string is a deadlock at a glance.
- If you see a run looping, stop it yourself, fix, and rerun. Do not wait on it. Keep iterating until the goal metric
  is met, not until the code runs.

## Find the real bottleneck before optimising

- Measure where time goes per phase and per agent before changing algorithms. The longest total time in this project
  was not the trucks or the planner: four painting robots were waiting 1700 s behind a robot they met head-on and
  behind a "wait at the gate" rule. Fixing the right agent cut 36 minutes.
- Log *who blocks whom* at the moment a wait starts (agent, time, blocker). Two log lines found each cause.
- CPU-profile hot loops once; the hotspot is rarely where you think (here: a proximity check and a per-agent
  full-map Dijkstra).

## Classic failure patterns

- **Waiting in place cannot fix a head-on meeting.** A planner that only delays an agent where it stands will wait
  forever if the other agent's path runs through that spot. Plan the whole job as a unit: if it had to wait too
  long, take it back and start it later from the previous safe spot (try growing delays, keep the earliest finish).
- **Sequential planning artefacts.** When agents are planned one after another, a not-yet-planned agent looks like it
  stands at its last known pose forever, and earlier agents route around a ghost. Ignore pending agents beyond the
  end of their plan; they will plan around the earlier ones.
- **Assumptions written in comments.** "The gate area dries long before the trucks drive back" was true for the old
  schedule and false for the faster one. When an upstream change makes something faster, re-check the assumptions of
  everything downstream. Better: give the planner alternatives (gate-first vs gate-last order) and let it pick the
  earliest finish under the current conditions.
- **Two thresholds for one question loop forever.** If "does the route touch the obstacle?" uses 1.7 m but a new
  route is accepted at 1.1 m, every accepted route is rejected again on the next tick (we saw 1981 re-routes in one
  run); the reverse (accept stricter than detect) rejects good routes forever. Define the margins once, in one place:
  local guard (0.3 m) < accept margin (0.5 m) < detect margin (0.6 m), and re-check a new plan with the same detector before using it.
- **Float32 distance tables** can make `nd < d[v]` true forever through rounding (an infinite Dijkstra). Use Float64.
- **An exact check vs a raster.** Padding a raster by r misses lines lying between cell centres; check segments exactly.
- **Single-line code with `//` comments**: a comment in the middle of a long one-line expression swallows the rest of
  the line. Put comments on their own line.
- **Fixes that tighten rules raise times.** Making a rule more correct (e.g. "no vehicle may cross any wet line") can
  reveal that the old baseline was cheating. Keep the comparison fair: change one rule at a time and report both.

## Keep it comparable and reversible

- Keep the old behaviour behind a switch (URL hash, CLI flag) so every change can be A/B'd in the same harness.
- Report results as a before/after table with the same metrics: completion, total time, minimum gap, contacts,
  planning time (median, worst), fallbacks, failures.
- Verify in the real consumer (the 3D scene, the UI), not only in the planner's own summary.
