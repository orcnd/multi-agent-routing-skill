---
tags: [multi-agent-routing]
max_turns: 25
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

Our 6 warehouse robots are executing plan.json right now (map in warehouse.txt, '#' = wall, robots and their original goals in robots.json, [x, y] = [column, row], one cell per step, 4 directions or wait, robots stay parked at their goal). Two things just happened at t=5, see event.json: r4 got a new goal, and a pallet was dropped on a corridor cell, which is blocked from t=5 on. Robots are already where plan.json says they are at t=5 and that can't change. Give me an updated plan from t=5 onwards that is collision-free, gets everyone to their (current) goals, and finishes as early as possible. Please don't reroute robots that aren't affected if you can avoid it, operators don't like surprises. Save it as plan_updated.json in the same format as plan.json (full timeline from t=0, the first 6 positions unchanged) and list which robots got new routes.

Input files: warehouse.txt, robots.json, plan.json, event.json, validate.py
