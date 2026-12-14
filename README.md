<p align="center"><img src="assets/header.svg" alt="multi-agent-routing: collision-free routes for whole fleets. Replans when goals move. Checks every plan." width="100%"></p>

Many robots share one map. Left alone, an agent writes a fresh A* loop that forgets parked robots, swaps and time limits.
This Claude skill gives it a working planner, a replanning loop and an independent plan checker instead.
Every route it hands over has passed that check.

It covers warehouse robots, AGVs, trucks, drones and game units. The rules come from building a live planner for a mixed
fleet of trucks and robots. The bundled code is plain JavaScript (Node 18+, no dependencies).

## Install

1. As a plugin from this repository:
   ```
   /plugin marketplace add orcnd/multi-agent-routing-skill
   /plugin install multi-agent-routing@multi-agent-routing-skill
   ```
2. With the skills CLI:
   ```
   npx skills add orcnd/multi-agent-routing-skill
   ```
3. By hand: copy `skills/multi-agent-routing` to `~/.claude/skills/`.

## Where you can board

- "Here is my warehouse map and 6 robots with starts and goals. Give me collision-free paths with the lowest makespan, as plan.json."
- "At t=5 robot r4 gets a new goal and a pallet blocks a corridor. Replan from t=5 without touching the other robots."
- "My CBS solver hangs with 40 agents. Why, and how do I make it finish in 30 seconds?"
- "Our drones in the sim keep deadlocking at the charger. How should the replanning loop work?"
- "The plan has no collisions but some robots drive weird detours. Are the routes optimal?"

## The route

<p align="center"><img src="assets/how-it-works.svg" alt="Four stations: name the problem, plan with plan-grid.mjs, repair on change, check with check-plan.mjs" width="100%"></p>

| Station | What happens |
|---|---|
| Name the problem | Single agent, one-shot MAPF, lifelong or online MAPF, or reactive avoidance. The algorithm comes from a table with measured behaviour. |
| Plan | `scripts/plan-grid.mjs` runs prioritized planning with SIPP over many agent orders, PBS with independence detection, EECBS for small fleets, then large neighbourhood search until the time limit. |
| Repair on change | `--prefix old.json --at T` replans from time T. Local repair first: only affected agents get new routes. Then an exact joint search over a small affected group. |
| Check | `scripts/check-plan.mjs` prints a verdict and a route audit: makespan and sum of costs against lower bounds, and per-agent detours. |

<details>
<summary>The two commands</summary>

```
node <skill>/scripts/plan-grid.mjs  --map map.txt --agents agents.json --out plan.json [--moves 4|8] [--time-limit 10000]
node <skill>/scripts/check-plan.mjs map.txt plan.json --agents agents.json        # last line: VERDICT: VALID / INVALID
```

Replanning after a change at time T:

```
node <skill>/scripts/plan-grid.mjs --map map.txt --agents new_goals.json --prefix old_plan.json --at T --block x,y@T --out plan2.json
node <skill>/scripts/check-plan.mjs map.txt plan2.json --agents new_goals.json --from T --block x,y@T
```

</details>

## Signals: what the checker catches

<p align="center"><img src="assets/conflicts.svg" alt="Four conflict types: vertex, swap, cross, and driving through an agent parked on its goal" width="100%"></p>

The checker also tests moves, walls and timed obstacles. A plan counts as collision-free only after it passes over the whole horizon.

## When the line jams

A hanging solver gets its own checklist in `references/solver-hangs.md`:

1. Missing time limit.
2. The goal-constraint bug.
3. Unbounded time in the low level.
4. The exponential constraint tree, and what to switch to.

## Live fleets: three lines

<p align="center"><img src="assets/layers.svg" alt="Three layers: fleet planner, local layer on each agent, safety layer on each agent" width="100%"></p>

The rules for this loop are in `references/live-replanning.md`.

## Test ride

<p align="center"><img src="assets/results.svg" alt="Test results: 100% with the skill, 93% without, over three cases" width="100%"></p>

Three cases, each with its own input files and an independent Python validator.
Claude Sonnet ran them (`claude -p --model sonnet`) and a second Sonnet run graded them. One run per case and configuration.
Sonnet alone already handles small grid MAPF well, so the gap is small.
With the skill, the agent calls the bundled planner and checker instead of writing its own. The one assertion only it passed:
explaining why CBS cannot scale (exponential constraint tree) next to the actual bugs.

<details>
<summary>Cases and both iterations</summary>

| Case | With skill | Without skill |
|---|---|---|
| warehouse-six-robots: 6 robots, one-wide aisles, optimal makespan, independent validator | 4/4 | 4/4 |
| live-replan-goal-and-obstacle: goal change and new obstacle at t=5, local repair, lower-bound finish | 5/5 | 5/5 |
| cbs-hangs-40-agents: find why CBS hangs, bound it, valid plan in under 30 s | 5/5 | 4/5 |

Overall pass rate: iteration 1, 93 % with and without the skill. Iteration 2, 100 % with the skill, 93 % without
(and 93 % for the version before this repository's changes). Per-iteration tables are in `results/`.

Re-run them with `claude plugin eval skills/multi-agent-routing`.

</details>

## End of the line

- The bundled planners work on discrete time steps. Continuous-time or kinodynamic planning (Hybrid A*) is described, not shipped as a CLI.
- `plan-grid.mjs` is anytime and bounded, not optimal. In long one-wide corridors where many agents must pass each other it can stay well above the optimum. It reports the lower bound so you can see the gap.
- The tests are small and use one model. They show the workflow works, not that it holds for every map.

## Credits

Algorithms from the literature: CBS (Sharon et al. 2015), ECBS/EECBS (Barer et al. 2014; Li, Ruml, Koenig 2021),
PBS (Ma et al. 2019), RHCR windowed planning (Li et al. 2021), SIPP (Phillips and Likhachev 2011), independence
detection (Standley 2010), MAPF-LNS (Li et al. 2021), ALT (Goldberg and Harrelson 2005), BMSSP (Duan et al. 2025,
arXiv 2504.17033). The implementations here are original and MIT licensed.

## License

MIT. See [LICENSE](LICENSE).
