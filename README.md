# Multi-agent routing skill

![demo](docs/demo.gif)

A Claude skill for planning routes for many moving things at once (warehouse robots, AGVs, trucks, drones, game
units) so that they reach their goals without touching, and keep doing so while goals and obstacles change. It
covers picking the algorithm, live replanning, local reactive avoidance and safety checks, and it ships a
ready-to-run grid planner plus an independent plan checker in plain JavaScript (Node 18+, no dependencies). The rules
in it come from building a live planner for a mixed fleet of trucks and robots; the point of the skill is that the
agent starts from what worked there instead of writing a fresh A* loop that forgets parked robots, swaps or time
limits.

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

## Usage examples

- "Here is my warehouse map and 6 robots with starts and goals. Give me collision-free paths with the lowest makespan, as plan.json."
- "At t=5 robot r4 gets a new goal and a pallet blocks a corridor. Replan from t=5 without touching the other robots."
- "My CBS solver hangs with 40 agents. Why, and how do I make it finish in 30 seconds?"
- "Our drones in the sim keep deadlocking at the charger. How should the replanning loop work?"
- "The plan has no collisions but some robots drive weird detours. Are the routes optimal?"

## How it works

1. Names the problem first (single agent, one-shot MAPF, lifelong/online MAPF, reactive avoidance) and picks the
   algorithm from a table with measured behaviour.
2. For grid problems, runs the bundled planner: `scripts/plan-grid.mjs` tries prioritized planning with SIPP over
   many agent orders, PBS with independence detection, EECBS for small fleets, then a large neighbourhood search that
   keeps improving the makespan until the time limit. With `--prefix old.json --at T` it replans from time T, first
   by local repair (only affected agents get new routes), then an exact joint search over a small affected group.
3. Validates every plan it hands over with `scripts/check-plan.mjs` (moves, walls, timed obstacles, vertex, swap and
   cross conflicts including agents parked on their goals) and prints a verdict plus a route audit: makespan and sum
   of costs against lower bounds, and per-agent detours.
4. For solvers that hang, works through `references/solver-hangs.md`: missing time limit, the goal-constraint bug,
   unbounded time in the low level, then the exponential constraint tree and what to switch to.
5. For live systems, follows the three-layer architecture (fleet planner, local layer, safety layer) and the
   replanning rules in `references/live-replanning.md`.

## Tests

Three cases in `skills/multi-agent-routing/evals/`, each with its own input files and an independent Python
validator. Run with Claude Sonnet (`claude -p --model sonnet`), graded by Sonnet against the assertions.

| Case | With skill | Without skill |
|---|---|---|
| warehouse-six-robots: 6 robots, one-wide aisles, optimal makespan, independent validator | 4/4 | 4/4 |
| live-replan-goal-and-obstacle: goal change and new obstacle at t=5, local repair, lower-bound finish | 5/5 | 5/5 |
| cbs-hangs-40-agents: find why CBS hangs, bound it, valid plan in under 30 s | 5/5 | 4/5 |

Model: Claude Sonnet, one run per case and configuration. Overall pass rate: iteration 1 93 % with and without the
skill; iteration 2 100 % with the skill, 93 % without (and 93 % for the version before this repository's changes).
Sonnet alone is already good at small grid MAPF, so the gap is small: with the skill the agent calls the bundled
planner and checker instead of writing its own, and the one assertion it alone passed was explaining why CBS cannot
scale (exponential constraint tree) next to the actual bugs.
Per-iteration tables are in `results/`.

Re-run them with `claude plugin eval skills/multi-agent-routing`.

## Credits

Algorithms from the literature: CBS (Sharon et al. 2015), ECBS/EECBS (Barer et al. 2014; Li, Ruml, Koenig 2021),
PBS (Ma et al. 2019), RHCR windowed planning (Li et al. 2021), SIPP (Phillips and Likhachev 2011), independence
detection (Standley 2010), MAPF-LNS (Li et al. 2021), ALT (Goldberg and Harrelson 2005), BMSSP (Duan et al. 2025,
arXiv 2504.17033). The implementations here are original and MIT licensed.

## Limitations

- The bundled planners work on discrete time steps; continuous-time or kinodynamic planning (Hybrid A*) is described,
  not shipped as a CLI.
- `plan-grid.mjs` is anytime and bounded, not optimal: in long one-wide corridors where many agents must pass each
  other it can stay well above the optimum. It reports the lower bound so you can see the gap.
- The tests are small and use one model; they show the workflow works, not that it holds for every map.
