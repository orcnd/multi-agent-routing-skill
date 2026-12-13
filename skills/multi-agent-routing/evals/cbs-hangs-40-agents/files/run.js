// node run.js [scenario.json] -> writes plan.json
'use strict';
const fs = require('fs');
const { cbs } = require('./cbs');
const scen = JSON.parse(fs.readFileSync(process.argv[2] || 'scenario.json', 'utf8'));
const grid = fs.readFileSync(scen.map, 'utf8').split('\n').filter((l) => l.length);
const t0 = Date.now();
const res = cbs(grid, scen.agents.map((a) => a.start), scen.agents.map((a) => a.goal));
if (!res) { console.log('no solution'); process.exit(1); }
const paths = {}; scen.agents.forEach((a, i) => { paths[a.id] = res.paths[i]; });
fs.writeFileSync('plan.json', JSON.stringify({ paths }));
console.log(`solved ${scen.agents.length} agents, sum of costs ${res.cost}, ${res.expanded} nodes, ${Date.now() - t0} ms`);
