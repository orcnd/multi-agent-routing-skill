// Excerpt from a full-size fleet planner (8 trucks, 16 robots): unknown obstacles + each vehicle's local layer.
// It relies on the host planner's names: agents[{kind, s, mode, route, ...}], plan/base (joint plan, rebased on override),
// pos(agent, state), conflict(i, a0, a1, j, b0, b1), owner grid + setCells/blockedFor, truckWay (Hybrid A*), segBand,
// pointRect, step/DT, R/GAP/TL. Read it for the decision logic and the margin chain; adapt names to the new project.
// The main loop calls surprises() before planning and localLayer(ns) on the next states before moving.

// ---------------------------------------------------------------- surprises and each vehicle's own local layer (--surprise=N)
// Things the fleet planner does not know about: a box blown onto the pad (static) and an animal walking across it (moving).
// Every vehicle senses them (robots 15 m, trucks 40 m) and predicts a moving one at constant velocity. Before each step it
// checks the step its fleet plan gives it over the next seconds (robots 3 s, trucks 6 s): it follows the plan while that stays
// clear; else it brakes (holds) if holding stays clear; else a robot steps aside to the free cell that keeps farthest away (a
// truck brakes). A safety layer stops a vehicle outright when anything is inside its stop distance. A box goes onto the shared
// map as soon as one vehicle sees it, so the fleet planner routes every robot around it; a truck whose route runs over it asks
// for a new way (Hybrid A* from where it stands to past the box). A robot held up by an animal for 3 s asks for a way round it.
// Any local override rebases the joint plan (those vehicles stand) and asks the fleet planner for a new one within 1 s.
const NS = arg('surprise', 0), SEED = arg('seed', 7);
let rs = (SEED * 2654435761) >>> 0 || 7; const rnd = () => { rs = (rs * 1664525 + 1013904223) >>> 0; return rs / 4294967296; };
const OBS = [], SENSE = { robot: 15, truck: 40 }, HOR = { robot: 9, truck: 18 }, SAFE = { robot: 0.6, truck: 2.0 }, STOP = { robot: 0.25, truck: 1.0 };
const LOCAL = { brake: 0, dodge: 0, estop: 0, truckReroute: 0, robotDetour: 0, mapped: 0 };
const sched = Array.from({ length: NS }, (_, i) => ({ t: 90 + (i + rnd()) * (1300 / Math.max(1, NS)), kind: i % 2 ? 'animal' : 'box', onTruck: i % 4 >= 2, tries: 0 }));
const TB = new Map();                                       // cell → step until which the fleet planner keeps robots out (round an animal)
const tmpBlocked = (c) => (TB.get(c) ?? -1) > step;
const obsGap = (a, p, ox, oy, r) => (a.kind === 'robot' ? Math.hypot(p.x - ox, p.y - oy) - R : pointRect(ox, oy, p)) - r;
const say = (a, text) => { (a.events ||= []).push([+(step * DT).toFixed(2), text]); };
const segDist = (px, py, a, b) => { const dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy || 1, t = Math.max(0, Math.min(1, ((px - a[0]) * dx + (py - a[1]) * dy) / L2)); return Math.hypot(px - a[0] - dx * t, py - a[1] - dy * t); };
function spotFree(x, y) {                                   // a box may not land where work has to happen, nor next to a vehicle
  if (x < 6 || y < 6 || x > W - 6 || y > H - 6 || owner[Math.floor(y) * W + Math.floor(x)] !== 0) return false;
  for (const a of agents) if (obsGap(a, pos(a, a.s), x, y, 0) < 4) return false;
  for (const u of units) { if (Math.hypot(u.cG[0] - x, u.cG[1] - y) > 30) continue; if (segDist(x, y, u.aG, u.bG) < 4 || Math.hypot(u.pickG[0] - x, u.pickG[1] - y) < 5 || Math.hypot(u.pickG[0] + u.nG[0] * 2.5 - x, u.pickG[1] + u.nG[1] * 2.5 - y) < 4 || (u.tLand === null && pointRect(x, y, u.stopP) < 4)) return false; }
  for (const b of bays) { if (Math.hypot(b.SG[0] - x, b.SG[1] - y) > 30) continue; if (segDist(x, y, b.rSG, b.rEG) < 3 || segDist(x, y, b.SG, b.EG) < 3) return false; }
  for (const a of agents) if (a.kind === 'robot' ? Math.hypot((a.home % W) + 0.5 - x, Math.floor(a.home / W) + 0.5 - y) < 6 : pointRect(x, y, a.bay) < 6) return false;
  return true;
}
function spawn(S) {
  const off = step - base, cand = agents.filter((a) => !a.done && a.mode === 'go' && (S.onTruck ? a.kind === 'truck' : a.kind === 'robot'));
  for (let n = cand.length; n > 1; n--) { const k = Math.floor(rnd() * n); [cand[n - 1], cand[k]] = [cand[k], cand[n - 1]]; }
  for (const a of cand) {
    const P0 = pos(a, a.s);
    if (S.kind === 'box') {
      const pts = a.kind === 'robot' ? [14, 18, 22, 26].map((k) => pos(a, at(plan[a.id], off + k))) : [60, 75, 90].filter((d) => a.s + d + 40 < a.route.length).map((d) => { const q = a.route[a.s + d]; const sd = (rnd() - 0.5) * 1.6; return { x: q.x - Math.sin(q.th) * sd, y: q.y + Math.cos(q.th) * sd }; });
      for (const q of pts) if (Math.hypot(q.x - P0.x, q.y - P0.y) > 10 && spotFree(q.x, q.y)) { OBS.push({ id: OBS.length, kind: 'box', r: 0.5, x: q.x, y: q.y, vx: 0, vy: 0, t0: step * DT, t1: null, det: null, path: [[step * DT, q.x, q.y]], near: a.name }); return true; }
    } else {
      const k = 24, X = pos(a, at(plan[a.id], off + k)), Y = pos(a, at(plan[a.id], off + k - 4));
      if (Math.hypot(X.x - P0.x, X.y - P0.y) < 8 || Math.hypot(X.x - Y.x, X.y - Y.y) < 1) continue;
      const d = [X.x - Y.x, X.y - Y.y], l = Math.hypot(...d), side = rnd() < 0.5 ? 1 : -1, v = 1.2 + rnd() * 0.6, T = k * DT;
      const sx = X.x - (d[1] / l) * side * v * T, sy = X.y + (d[0] / l) * side * v * T;
      if (sx < 4 || sy < 4 || sx > W - 4 || sy > H - 4 || agents.some((b) => obsGap(b, pos(b, b.s), sx, sy, 0) < 6)) continue;
      OBS.push({ id: OBS.length, kind: 'animal', r: 0.3, x: sx, y: sy, vx: (X.x - sx) / T, vy: (X.y - sy) / T, v, t0: step * DT, tEnd: step * DT + T + 25, t1: null, det: null, path: [[step * DT, sx, sy]], near: a.name });
      return true;
    }
  }
  return false;
}
// one rule for "the route touches the box": body edge within 0.6 m of it; a new way must keep 0.5 m (so it never
// counts as touching again), and the local layer only steps in below 0.3 m
const TOUCH = 0.6, KEEP = 0.5;
const routeTouches = (a, o, from = a.s, n = 160) => { for (let k = from; k < Math.min(a.route.length, from + n); k++) if (pointRect(o.x, o.y, a.route[k]) < o.r + TOUCH) return k; return -1; };
function truckDetour(a, o) {                                // a box on the truck's route ahead: a new way from here to past it
  const L = a.route; let k1 = -1; const k0 = routeTouches(a, o); if (k0 < 0) return true;
  for (let k = k0; k < Math.min(L.length, a.s + 160); k++) if (pointRect(o.x, o.y, L[k]) < o.r + TOUCH) k1 = k;
  const boxes = OBS.filter((b) => b.kind === 'box' && b.det !== null && b.t1 === null).map((b) => segBand([b.x, b.y], [b.x, b.y], b.r + 0.3));
  const others = [...boxes, ...trucks.filter((t) => t !== a).map((t) => truckFoot(pos(t, t.s)))], landed = units.filter((u) => u.tLand !== null);
  for (const ahead of [25, 50, 90, 1e9]) {                  // past the box: a little, then further, then the route's end
    const kTo = Math.min(L.length - 1, k1 + ahead); if (kTo - k1 < 8) continue;
    const way = truckWay(a, L[a.s], L[kTo], landed, others, 3);
    const m = Math.min(...way.map((q) => pointRect(o.x, o.y, q))) - o.r; if (m < KEEP) continue;
    const wasEnd = a.goal === L.length - 1;
    a.route = [...L.slice(0, a.s + 1), ...way.map((q) => ({ ...q, v: V.approach })), ...L.slice(kTo + 1)];
    if (wasEnd) a.goal = a.route.length - 1;
    if (routeTouches(a, o) >= 0) { a.route = L; if (wasEnd) a.goal = L.length - 1; continue; }   // the rest of the old route comes back to it
    LOCAL.truckReroute++; say(a, 'Rotada kutu: yeni rota alındı (Hybrid A*, kutunun yanından)'); return true;
  }
  requestClear(o, a); if (o.clearBy) a.waitClear = o.id; return false;
}
// no way round: the nearest robot that is idle or only waiting is sent to lift the box with its forks and take it off
// the way (its own job resumes after). The box leaves the shared map when it is lifted.
function requestClear(o, by) {
  if (o.clearBy) return;
  const P = (s) => ({ x: (s % W) + 0.5, y: Math.floor(s / W) + 0.5 });
  // robots that have finished their work first; one that is only waiting for its next step only from close by (150 m),
  // so the clearing does not hold up the build
  const dist = (r) => Math.hypot(P(r.s).x - o.x, P(r.s).y - o.y);
  const cands = agents.filter((r) => r.kind === 'robot' && !(r.urgent && r.urgent.length) && (r.mode === 'done' || (r.mode === 'wait' && dist(r) < 150))).sort((p, q) => (p.mode === 'done' ? 0 : 1) - (q.mode === 'done' ? 0 : 1) || dist(p) - dist(q));
  // where to lift it from: a free cell next to the box; if a truck asked, the one farthest from that truck (the far side,
  // so the robot never has to squeeze past the truck in the narrow place)
  let spot = -1, sBest = -Infinity; const tq = by.kind === 'truck' ? pos(by, by.s) : null;
  for (let dy = -3; dy <= 3; dy++) for (let dx = -3; dx <= 3; dx++) { const x = Math.floor(o.x) + dx, y = Math.floor(o.y) + dy, c = y * W + x; if (x < 0 || y < 0 || x >= W || y >= H || owner[c] !== 0) continue;
    const sc = (tq ? pointRect(x + 0.5, y + 0.5, tq) : 0) - Math.hypot(x + 0.5 - o.x, y + 0.5 - o.y); if (sc > sBest) { sBest = sc; spot = c; } }
  // a truck asked: prefer a robot whose straight way to the box does not run along that truck (it could not pass it in the
  // narrow place that made the detour impossible)
  // the robot must really reach the spot with the asking truck standing where it is: grid A* with the truck's body blocked
  // (the same clearance the fleet planner demands next to a truck: robot radius + gap, plus a little)
  const truckCells = new Set(); if (by.kind === 'truck') { const q = pos(by, by.s), rr = TL + R + GAP + 0.3; for (let y = Math.floor(q.y - rr); y <= q.y + rr; y++) for (let x = Math.floor(q.x - rr); x <= q.x + rr; x++) if (x >= 0 && y >= 0 && x < W && y < H && pointRect(x + 0.5, y + 0.5, q) < R + GAP + 0.3) truckCells.add(y * W + x); }
  const reach = (r) => {
    const gx = spot % W, gy = Math.floor(spot / W), hh = (c) => { const dx = Math.abs((c % W) - gx), dy = Math.abs(Math.floor(c / W) - gy); return Math.max(dx, dy) + 0.4142 * Math.min(dx, dy); };
    const g = new Map([[r.s, 0]]), hp = new FHeap(1 << 12); hp.push(hh(r.s), r.s); let n = 0;
    while (hp.n && n++ < 300000) { const u = hp.pop(), du = g.get(u); if (u === spot) return true; const x = u % W, y = (u - x) / W;
      for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { if (!dx && !dy) continue; const X = x + dx, Y = y + dy; if (X < 0 || Y < 0 || X >= W || Y >= H) continue; const v = Y * W + X;
        if (blockedFor(owner[v], r.id) || truckCells.has(v) || (dx && dy && (blockedFor(owner[y * W + X], r.id) || blockedFor(owner[Y * W + x], r.id)))) continue;
        const nd = du + (dx && dy ? 1.4142 : 1); if (nd < (g.get(v) ?? Infinity)) { g.set(v, nd); hp.push(nd + hh(v), v); } } }
    return false;
  };
  const r = cands.slice(0, 6).find(reach); if (!r || spot < 0) return;
  o.clearBy = r.name; say(by, `Kutunun çevresinden yol yok: ${r.name} kutuyu kaldırmaya çağrıldı`);
  const resume = r.mode === 'wait' && r.op ? [{ until: r.op.until, text: r.op.text }] : r.mode === 'done' ? [{ go: r.home, text: 'Depoya dönüyor' }] : [];
  r.urgent = [{ go: spot, text: 'Yolu kapatan kutuyu kaldırmaya gidiyor' }, { act: 4, text: 'Kutuyu çatalla kaldırıp yoldan alıyor' },
    { fn: () => { setCells(segBand([o.x, o.y], [o.x, o.y], o.r + R + 0.1), 0, step * DT); o.t1 = step * DT; LOCAL.cleared = (LOCAL.cleared || 0) + 1; localWant = true; for (const t of trucks) { t.detourFail?.delete(o.id); if (t.waitClear === o.id) t.waitClear = undefined; } } }, ...resume];
  if (r.mode === 'wait' && r.acts.length && r.acts[r.acts.length - 1][1] === null) r.acts[r.acts.length - 1][1] = step * DT;
  r.op = null; r.done = false; newDest.add(r.id);
}
let localWant = false, lastLocal = -99; const OBS_MIN = { g: Infinity, contacts: 0 };
function surprises() {
  const t = step * DT;
  sched.sort((x, y) => x.t - y.t);
  while (sched.length && sched[0].t <= t) { const S = sched.shift(); if (!spawn(S) && ++S.tries < 40) { S.t = t + 15; sched.push(S); } }
  for (const o of OBS) {
    if (o.t1 !== null || o.kind !== 'animal') continue;
    let nd = Infinity, away = null; for (const a of agents) { const p = pos(a, a.s), g = obsGap(a, p, o.x, o.y, o.r); if (g < nd) { nd = g; away = [o.x - p.x, o.y - p.y]; } }
    if (nd < 2.5) { const l = Math.hypot(...away) || 1; o.vx = (away[0] / l) * 1.8; o.vy = (away[1] / l) * 1.8; }   // it shies away from a vehicle close by
    o.x += o.vx * DT; o.y += o.vy * DT; o.path.push([t + DT, o.x, o.y]);
    if (t > o.tEnd || o.x < 2 || o.y < 2 || o.x > W - 2 || o.y > H - 2) o.t1 = t + DT;
  }
  for (const o of OBS) {                                     // sensing; a box goes onto the shared map at once
    if (o.t1 !== null || o.det !== null) continue;
    const by = agents.find((a) => Math.hypot(pos(a, a.s).x - o.x, pos(a, a.s).y - o.y) < SENSE[a.kind]); if (!by) continue;
    o.det = t; o.detBy = by.name;
    if (o.kind === 'box') { setCells(segBand([o.x, o.y], [o.x, o.y], o.r + R + 0.1), -1, t); LOCAL.mapped++; say(by, 'Engel algılandı: karton kutu, ortak haritaya işlendi'); localWant = true; }
    else say(by, 'Hareketli engel algılandı: hayvan, yönü ve hızı izleniyor');
  }
  // a truck checks its route ahead against every mapped box each step (its route changes with every new job); after a
  // successful detour the route no longer touches that box, a failed attempt is retried every 30 s
  for (const a of trucks) if (!a.done && a.mode === 'go') for (const o of OBS) if (o.kind === 'box' && o.det !== null && o.t1 === null && Math.hypot(pos(a, a.s).x - o.x, pos(a, a.s).y - o.y) < SENSE.truck + 20 && !((a.detourFail ||= new Map()).get(o.id) > step)) {
    if (routeTouches(a, o) < 0) continue;
    if (!truckDetour(a, o)) { a.detourFail.set(o.id, step + 90); continue; }
    { if (plan) { const off = step - base; plan = plan.map((p, i) => (i === a.id ? [a.s] : p.slice(Math.min(off, p.length - 1)))); base = step; } localWant = true; }
  }
}
function localLayer(ns) {                                    // ns: the next state of every vehicle from the fleet plan; may override
  const t = step * DT, live = OBS.filter((o) => o.t1 === null && o.t0 <= t), over = new Set(), off = step - base;
  if (!live.length) { for (const a of agents) if (a.lstate && a.lstate !== 'plan') { a.lstate = 'plan'; say(a, 'Engel geçti, plana dönüyor'); } return ns; }
  agents.forEach((a, i) => {
    if (a.done && a.kind === 'truck') return;
    // a box already on the shared map is the fleet planner's business for robots (it routes round it); trucks keep watching
    // boxes, but only for a real touch (the detour already keeps the route about 1 m off)
    if (a.waitClear !== undefined && OBS[a.waitClear].t1 !== null) a.waitClear = undefined;
    if (a.waitClear !== undefined) {                         // its way is closed by a box a robot is coming to lift: it stays where it is
      if (a.lstate !== 'waitclear') { a.lstate = 'waitclear'; say(a, 'Yol kapalı: kutu kaldırılana kadar yerinde bekliyor'); }
      ns[i] = a.s; over.add(i); return;
    }
    const p0 = pos(a, a.s), vis = live.filter((o) => Math.hypot(o.x - p0.x, o.y - p0.y) < SENSE[a.kind] && !(o.kind === 'box' && o.det !== null && a.kind === 'robot'));
    if (!vis.length) { if (a.lstate && a.lstate !== 'plan') { a.lstate = 'plan'; a.heldBy = 0; say(a, 'Engel geçti, plana dönüyor'); } return; }
    // hysteresis: once braking or stepping aside it keeps 0.5 m more before going back to the plan, and brakes at least 1 s
    const busy = a.lstate && a.lstate !== 'plan', H = HOR[a.kind], need = (o) => (o.kind === 'box' ? 0.3 : SAFE[a.kind] + (busy ? 0.5 : 0)), gapSeq = (seq) => { let g = Infinity; for (let k = 0; k <= H; k++) { const p = pos(a, seq(k)); for (const o of vis) g = Math.min(g, obsGap(a, p, o.x + o.vx * k * DT, o.y + o.vy * k * DT, o.r) - need(o)); } return g; };
    const stopAt = (o) => (o.kind === 'box' ? 0.2 : STOP[a.kind]);   // a mapped box: margins 0.2 stop < 0.3 guard < 0.5 keep < 0.6 touch
    const now = Math.min(...vis.map((o) => obsGap(a, p0, o.x, o.y, o.r) - stopAt(o)));
    let choice = 'plan', to = ns[i];
    if (now < 0) { choice = 'estop'; to = a.s; }
    else if (gapSeq((k) => (k ? at(plan[i], off + k) : a.s)) < 0 || (busy && step < (a.lockUntil ?? 0))) {
      const hold = gapSeq(() => a.s); choice = 'brake'; to = a.s;
      if (hold < 0 && a.kind === 'robot' && a.mode !== 'act') {
        const x = a.s % W, y = (a.s - x) / W; let best = null, bg = hold + 0.2;
        for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) { const X = x + dx, Y = y + dy, v = Y * W + X; if ((!dx && !dy) || X < 0 || Y < 0 || X >= W || Y >= H || blockedFor(owner[v], a.id)) continue;
          if (dx && dy && (blockedFor(owner[y * W + X], a.id) || blockedFor(owner[Y * W + x], a.id))) continue;
          const g = gapSeq(() => v); if (g > bg) { bg = g; best = v; } }
        if (best !== null) { choice = 'dodge'; to = best; }
      }
    }
    if (choice === 'plan') { if (a.lstate && a.lstate !== 'plan') { a.lstate = 'plan'; a.heldBy = 0; say(a, 'Yol temiz, plana dönüyor'); } return; }
    if (a.lstate !== choice) { if (choice !== 'dodge') a.lockUntil = step + 3; a.lstate = choice; LOCAL[choice]++; say(a, choice === 'estop' ? 'Güvenlik katmanı: engel durma mesafesinde, acil duruş' : choice === 'brake' ? (a.kind === 'truck' ? 'Önünden hayvan geçiyor: fren, geçmesini bekliyor' : 'Önünden engel geçiyor: fren, geçmesini bekliyor') : 'Hayvan üstüne geliyor: yana kaçıyor'); }
    if (choice !== 'dodge' && a.kind === 'robot' && a.mode === 'go' && ++a.heldBy === 9) {   // 3 s held up: ask the fleet planner for a way round it
      for (const o of vis) if (o.kind === 'animal') for (const c of segBand([o.x, o.y], [o.x + o.vx * 4, o.y + o.vy * 4], 1.5)) if (c !== a.s) TB.set(c, step + 18);
      LOCAL.robotDetour++; say(a, 'Yol 3 s kapalı: filo planlayıcıdan engelin çevresinden yeni rota istiyor');
    }
    ns[i] = to; over.add(i);
  });
  if (!over.size) return ns;
  for (let it = 0, ch = true; ch && it < 40; it++) {         // an override must not run anybody into anybody: who would, holds too
    ch = false;
    for (let i = 0; i < agents.length; i++) for (let j = i + 1; j < agents.length; j++) {
      if (ns[i] === agents[i].s && ns[j] === agents[j].s) continue;
      if (!conflict(i, agents[i].s, ns[i], j, agents[j].s, ns[j])) continue;
      const k = ns[i] !== agents[i].s && (!over.has(i) || over.has(j) || ns[j] === agents[j].s) ? i : j;
      ns[k] = agents[k].s; over.add(k); ch = true;
    }
  }
  plan = plan.map((p, i) => (over.has(i) ? [ns[i]] : p.slice(Math.min(off + 1, p.length - 1)))); base = step + 1; localWant = true;
  return ns;
}
