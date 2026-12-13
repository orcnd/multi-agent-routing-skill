# Route audit loop

A plan with zero collisions can still send a robot 2.3 km for a 0.8 km trip. Run this loop after any change to how
agents are planned, and whenever someone says a route looks wrong (zig-zags, loops, detours, agents waiting for no
reason) or asks whether the plan is optimal or the agents are in sync.

## 1. Produce the plan

Run the planner the way production runs it, in the background if it takes more than a minute, with a wall-clock limit
and a no-progress watchdog (references/working-method.md). A run that stops making progress is a bug to fix, not
something to wait out.

## 2. Measure every drive

For each agent's drive, compare against the shortest way round the obstacles standing when the drive began (other
agents ignored). For grid plans `check-plan.mjs` prints this table; for continuous sims compute the same numbers:

- arrival time vs shortest possible, metres driven vs shortest, straight-line distance
- waits (and why: who held the agent), revisits (back on a cell it left), reversals, total turning
- fleet: makespan and sum of costs against their lower bounds (max and sum of the single-agent shortest times)
- time use per agent: driving / working / waiting by reason / unaccounted. Unaccounted time means some code path does
  not log what the agent does; fix that first or the other numbers lie.
- for teams that work together: who waits for whom. The side that never waits is the bottleneck.

Set a gate and keep it: e.g. fail any drive more than max(3 steps, 25 %) over its shortest way, or with more than one
loop; warn on long waits. Group similar lines so 40 identical warnings read as one.

## 3. Look at the worst ones

Numbers find the drive, a picture shows the cause. Render the worst agents over their time window
(`check-plan.mjs --render` prints ASCII frames; for real maps plot the path coloured by time with the other agents
dashed). Check: detour against the shortest way, spikes off a straight line, back-and-forth, waits that could be
spent where the agent already stands, first trips (arrival vs when the agent is first needed), trips home.

## 4. Fix the cause, not the symptom

Write a failing test for the case first, fix, rerun steps 1-2, and put a before/after table next to each change
(drive length, makespan, sum of costs, conflicts, planning time). Typical causes:

| Symptom | Usual cause | Fix |
|---|---|---|
| Agent waits long, then drives the long way | planned after an agent that parks in its corridor | change the order (longest trip first, or PBS), or replan that pair (LNS) |
| Spikes off a straight drive at regular spacing | rolling subgoal is a single point the agent must touch | make the subgoal a region (any state some distance nearer along the coarse route) |
| Agent dances around a spot "giving way" | step-aside fires too early | step aside only after a longer hold; check whether the blocker is about to clear |
| Long vehicle snakes | few fixed curvatures in the motion primitives | shortcut smoothing pass, accepted only if never longer and still clear |
| Routes ignore a gap that opened | heuristic or coarse map computed on an old map | recompute it, or use one that stays admissible when walls change (ALT) |

Keep a list of things tried and reverted with the reason, so nobody retries them blindly. Some detours are geometry,
not waste (a turning loop at the end of a dead end, leaving through the only gate): say so instead of "fixing" them.

## 5. Loop and report

Repeat until the gate passes and every warning is fixed or explained. Never trade safety or total time for prettier
routes: if the makespan rises or any check reports a conflict, the change is not done. Report what looked wrong, the
cause, the fix, the before/after table, and what is left and why.
