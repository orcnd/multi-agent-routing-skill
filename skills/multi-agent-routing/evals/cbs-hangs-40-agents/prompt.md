---
tags: [multi-agent-routing]
max_turns: 30
timeout_seconds: 900
allowed_tools: [Read, Glob, Grep, Skill, Write, Edit, Bash]
---

My CBS solver hangs with 40 agents. `node run.js scenario-small.json` (5 agents) solves in milliseconds, but `node run.js` (scenario.json, 40 agents on a 24x24 map) just never finishes. Can you figure out why and fix it so `node run.js` finishes in under 30 seconds and writes a collision-free plan.json for all 40 agents? I'm fine giving up strict optimality if I have to, but it must not hang again. Don't spend ages running the broken version, a short timeout is enough to see it hang.

Input files: cbs.js, run.js, map.txt, scenario.json, scenario-small.json, validate.py
