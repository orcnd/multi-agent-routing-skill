# Live replanning: the loop, the rules, the traps

## The loop (one tick = one time step, e.g. 1/3 s)

```
advance jobs (who got a new goal, who finished, who must wait for an event)
if someone got a new goal or a retry is pending:  replan('new destination')
elif tick % 6 == 0 and not valid(plan):           replan('2 s check failed')
local layer may override next steps (see below)
move every agent one step along the plan
```

`valid(plan)` = every agent is where the plan says, no planned cell ahead is blocked on the current map, and no
conflict within the window. `replan`:

1. **Local repair**: if only some agents have new goals and everyone else's remaining plan is conflict-free, plan
   just the new ones (SIPP) around the others, highest priority first, idle agents not treated as obstacles. Most
   events end here in a few ms.
2. **Full**: independence detection + windowed PBS with a time limit (we used 1 s; 20 s for the first plan).
3. **Fallback**: a short-window solve; if that fails too, keep the previous plan while `valid`, else every agent
   holds this tick and we retry next tick. Never let a fallback produce an unchecked plan: a short window once drove
   two trucks into a crossing deadlock.
4. **Agent with no path at all** (its goal is temporarily walled in): hold that agent for ~10 s and solve without it,
   instead of letting one agent freeze the whole fleet.

## Traffic rules that the planner needed

- **Idle yields to busy.** Waiting agents sit below working ones in the priority order, and no branch may lift an idle
  agent above a busy one. Without this, a rolling window kept postponing a truck's move past its end forever
  (livelock: everyone "planned" but nothing moved).
- **Who stands there may leave.** When a new no-go area appears (a barrier placed, a net hooked) any agent currently
  inside it is allowed to drive out; otherwise it is trapped and the joint search fails.
- **Long trips use rolling subgoals.** For a 1 km trip, plan to a waypoint ~60 m ahead on a coarse (2 m) Dijkstra
  map, then the next one. A fine-grid search across the whole map per agent was the cost hotspot.
- **Heuristics must respect the current map,** including cells some agents may use and others may not; otherwise the
  heuristic says "infinite" for a reachable goal and the search gives up.
- **Exclusive lanes for long vehicles' return trips**: routes home must treat lanes still in use by working vehicles
  as obstacles, and pull straight away from the work line before searching (a wide start exemption let a truck
  swing its body over finished work).

## Local layer (per agent, every tick)

Working code for everything in this section: `references/local-layer-example.js` (excerpt, host-specific names).

For each obstacle the fleet planner does not know (animal, blown debris, a person), within sensor range:

1. Predict its position over a short horizon (robots 3 s, trucks 6 s) with constant velocity.
2. Gap along *the agent's planned next states* ≥ safety margin → follow the plan.
3. Else gap if *holding* stays ≥ margin → brake (hold).
4. Else (something is coming at it) a robot steps to the free neighbour cell that keeps the largest gap; a truck brakes.
   (In our runs the step-aside never fired: animals that shy away from vehicles plus braking were always enough. Keep
   it, but do not claim it was exercised without a scenario that forces it.)
5. Safety layer: actual gap < stop distance → stop regardless, and log it.
6. Held up ≥ 3 s by the same thing → ask the fleet planner for a way round it (temporarily block cells around the
   obstacle and its predicted track for the robots' planner).
7. A static obstacle goes onto the **shared map** the moment any agent sees it: the fleet planner routes everyone
   round it; long vehicles whose route crosses it get a new curve (Hybrid A* from where they stand to past it).

Then make the overrides safe for everyone: if an overridden agent's next step conflicts with someone else's planned
step, that someone holds too; repeat until nothing conflicts (holding everyone is always safe from a clean state).
Rebase the joint plan (overridden agents stand) and request a replan within ~1 s.

When nothing can get round a static obstacle (it sits in the only passage), have it removed: send the nearest robot
that has finished its work (or one waiting close by) to lift it, and make the blocked vehicle wait where it stands.
Three details each cost a deadlock before they were right:
- pick the remover by an actual grid path to a lifting spot, with the waiting vehicle's body *plus the planner's
  clearance* blocked, and lift from the side away from that vehicle (else the remover arrives behind it in the same
  narrow lane and neither can move);
- the waiting vehicle must be a *fixed* agent in the fleet planner too, not only held by the local layer (else the
  planner keeps reserving its forward motion and the remover yields to a vehicle that never comes);
- long-trip heuristics (coarse maps, rolling subgoals) must include that stationary vehicle as a wall.

Hysteresis: a brake/plan decision that flips every tick lets an agent creep towards the obstacle one step at a time.
Once braking, hold at least ~1 s and require a wider margin (+0.5 m) before returning to the plan.

Margins form one chain, defined once: safety stop < local guard < accept margin of a new route < "route touches"
detector. Any pair out of order made a loop or a freeze (re-routing 1981 times; braking forever beside an obstacle
the fleet planner already avoided; an emergency stop inside a route the planner had just accepted).

Trap we hit: once an obstacle is on the shared map, the fleet planner already keeps agents clear of it. If the
local layer still treats it as a threat with a wide margin, agents brake forever beside it and the whole fleet
deadlocks. The local layer watches what the fleet planner cannot know; for mapped static things it only guards
against an actual touch.

## Making the planner's shapes match what is drawn

Going from 737 contacts in the 3D checker to 27 took these, in order of effect:
- **Model every part that sticks out, for as long as it sticks out.** The truck's side door and ramp stood 3.5 m out of
  its centre line for its whole unloading trip; the planner had a bare 1.3 m body. Robots carry forks 1.2 m ahead: count
  a robot as a 1.2 m disc against trucks. Remove "may touch its own X" exemptions; make the job wait instead.
- **"Whoever stands there may drive out" must open only the way out,** not the whole new no-go area. Giving the occupant
  the whole band let it roam on top of the barrier. Open its cell plus the shortest path out of the band, nothing else.
- **Snap job targets to safe cells.** Rounding an exact work spot to its 1 m cell put the cell centre inside the barrier
  body; pick the nearest cell on the same side that keeps the required distance.
- **Free movement keeps clear at any heading; approach only through work lanes.** Band = barrier half width + the
  agent's full reach (forks); narrow lanes where the job needs to come closer, and a cell open to everyone whose lane
  covers it (lanes overlap; the last writer must not win).
- **Heading is part of the plan.** A differential-drive robot can reverse: choose forwards or backwards per step so the
  forks never point into a barrier at the start *or end* of the step, prefer the smaller turn, and check the sweep of
  the turn itself; standing next to a line, face along it.
- **Close a landing spot before the drop** and let the drop wait until no robot is inside.

## After-run checks (always, independent of the planner)

Compute from the driven trajectories, not from the plan: minimum gap between every pair (sampled at half steps),
agents inside no-go areas, long-vehicle bodies against obstacles with exact geometry, and minimum gap to surprise
obstacles. A planner that "succeeds" with a simplified body model can still touch things: in this project the planner
used 0.4 m circles while the 3D model had forks reaching 1.2 m ahead and a side door; an independent oriented-box
checker found hundreds of touches the planner's own checks could not see. Model the shape that touches (heading,
attachments, doors) in the planner, or keep the checker as the source of truth.
