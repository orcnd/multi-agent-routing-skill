---
type: llm
focus: trace
weight: 1
---

plan.json is collision-free for all 40 agents: write the agents from scenario.json to a temporary file as {"agents": [...]} and run `python3 validate.py map.txt <that file> plan.json`; it prints VALID.
