---
tags: [multi-agent-routing]
max_turns: 25
timeout_seconds: 600
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

I've got a small warehouse (warehouse.txt, '#' is shelving/wall, '.' is floor; the aisles between shelves are one robot wide) and 6 robots with start and goal cells in robots.json (coordinates are [x, y] = [column, row], row 0 is the top line). Robots move one cell up/down/left/right per time step or wait, and stay parked on their goal once they get there. Give me collision-free paths for all of them, and keep the makespan (time step when the last robot arrives) as low as you can. Write the result to plan.json as {"paths": {"r1": [[x,y], ...], ...}} with one position per time step starting at t=0, and tell me the makespan.

Input files: warehouse.txt, robots.json, validate.py
