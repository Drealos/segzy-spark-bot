// segzy-spark — original battle.training Armor controller by Segzy.
// Ideas: Dijkstra distance fields per objective (building-safe pathing), role assignment,
// focus fire on the weakest contact, lead shots, halt-to-fire accuracy, range-band kiting,
// artillery dodge, contact memory, late-game objective play. No starter code copied.
const FP = 65536, FULL = 4096;
let rules, map, side, fields = [], spawnField = null, centreIdx = -1, spawnPt = null;
let memory = new Map(); // id -> {x,y,kind,hpFrac,tick}
let tickNow = 0;

function dist(ax, ay, bx, by) { return Math.hypot(bx - ax, by - ay); }
function angleTo(ax, ay, bx, by) { return Math.round(Math.atan2(by - ay, bx - ax) / (2 * Math.PI) * FULL) & (FULL - 1); }
function angDiff(a, b) { let d = (b - a) & (FULL - 1); return d > FULL / 2 ? d - FULL : d; }
function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }
function passableTile(tx, ty) {
  if (tx < 0 || ty < 0 || tx >= map.width || ty >= map.height) return false;
  return (rules.terrainSpeed[map.terrain[ty * map.width + tx]] ?? 0) > 0;
}
function passableAt(x, y) { return passableTile(Math.floor(x / FP), Math.floor(y / FP)); }

// BFS distance fields from each objective (4-connected, building-safe).
// Plain queue BFS: hello() has a tight CPU budget on the ladder, Dijkstra was too heavy.
let passGrid = null, clearGrid = null;
function buildGrids() {
  const W = map.width, H = map.height, N = W * H;
  passGrid = new Uint8Array(N); clearGrid = new Uint8Array(N);
  for (let i = 0; i < N; i++) passGrid[i] = (rules.terrainSpeed[map.terrain[i]] ?? 0) > 0 ? 1 : 0;
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const i = y * W + x; let c = 0;
    if (x + 1 >= W || !passGrid[i + 1]) c++;
    if (x === 0 || !passGrid[i - 1]) c++;
    if (y + 1 >= H || !passGrid[i + W]) c++;
    if (y === 0 || !passGrid[i - W]) c++;
    clearGrid[i] = c;
  }
}
function makeField(gx, gy, radiusTiles, inflated) {
  const W = map.width, H = map.height, N = W * H;
  const d = new Int32Array(N).fill(-1);
  const q = new Int32Array(N);
  let qh = 0, qt = 0;
  const r = Math.max(0, Math.round(radiusTiles));
  const cx = Math.floor(gx / FP), cy = Math.floor(gy / FP);
  for (let ty = cy - r; ty <= cy + r; ty++) for (let tx = cx - r; tx <= cx + r; tx++) {
    if (tx < 0 || ty < 0 || tx >= W || ty >= H) continue;
    const idx = ty * W + tx;
    if (!passGrid[idx] || d[idx] >= 0 || (inflated && clearGrid[idx] > 0)) continue;
    if (Math.hypot(tx - cx, ty - cy) <= r + 0.5) { d[idx] = 0; q[qt++] = idx; }
  }
  while (qh < qt) {
    const idx = q[qh++], dv = d[idx] + 1;
    const x = idx % W, y = (idx / W) | 0;
    if (x + 1 < W && passGrid[idx + 1] && !(inflated && clearGrid[idx + 1] > 0) && d[idx + 1] < 0) { d[idx + 1] = dv; q[qt++] = idx + 1; }
    if (x > 0 && passGrid[idx - 1] && !(inflated && clearGrid[idx - 1] > 0) && d[idx - 1] < 0) { d[idx - 1] = dv; q[qt++] = idx - 1; }
    if (y + 1 < H && passGrid[idx + W] && !(inflated && clearGrid[idx + W] > 0) && d[idx + W] < 0) { d[idx + W] = dv; q[qt++] = idx + W; }
    if (y > 0 && passGrid[idx - W] && !(inflated && clearGrid[idx - W] > 0) && d[idx - W] < 0) { d[idx - W] = dv; q[qt++] = idx - W; }
  }
  return d;
}
function fieldDist(field, x, y) {
  const tx = clamp(Math.floor(x / FP), 0, map.width - 1), ty = clamp(Math.floor(y / FP), 0, map.height - 1);
  return field[ty * map.width + tx];
}
// waypoint: walk the field gradient downhill a few tiles (4-connected, no corner cutting)
function fieldWaypoint(field, u) {
  const W = map.width;
  let tx = clamp(Math.floor(u.x / FP), 0, map.width - 1), ty = clamp(Math.floor(u.y / FP), 0, map.height - 1);
  let cur = field[ty * W + tx];
  if (cur < 0) return null;
  let moved = false;
  for (let step = 0; step < 4; step++) {
    let bx = tx, by = ty, bv = cur, bs = Infinity;
    for (const [dx, dy] of [[1,0],[-1,0],[0,1],[0,-1]]) {
      const nx = tx + dx, ny = ty + dy;
      if (!passableTile(nx, ny)) continue;
      const fv = field[ny * W + nx];
      if (fv < 0 || fv >= cur) continue;
      const score = fv + clearGrid[ny * W + nx] * 1.6;
      if (score < bs) { bs = score; bv = fv; bx = nx; by = ny; }
    }
    if (bx === tx && by === ty) break;
    tx = bx; ty = by; cur = bv; moved = true;
    if (cur === 0) break;
  }
  if (!moved) return null;
  return [tx * FP + FP / 2, ty * FP + FP / 2];
}

function safeAngle(u,want){for(const off of [0,256,-256,512,-512,853,-853,1280,-1280]){const a=(want+off)&(FULL-1),r=a/FULL*2*Math.PI;if(passableAt(u.x+Math.cos(r)*FP*1.8,u.y+Math.sin(r)*FP*1.8))return a;}return want;}
function drive(order, u, spec, wantAngle, throttleFrac) {
  const d = angDiff(u.heading, wantAngle);
  order.steer = clamp(Math.round(d / Math.max(1, spec.turnRate) * FP), -FP, FP);
  let t = throttleFrac;
  if (Math.abs(d) > 700) t *= 0.25; else if (Math.abs(d) > 350) t *= 0.6;
  order.throttle = clamp(Math.round(t * FP), -FP, FP);
}
// steer toward a point, fanning around impassable tiles (buildings included via terrainSpeed)
function driveTo(order, u, spec, gx, gy, throttleFrac, safePath) {
  let want = angleTo(u.x, u.y, gx, gy);
  for (const off of safePath ? [0] : [0, 256, -256, 512, -512, 853, -853, 1280, -1280]) {
    const a = (want + off) & (FULL - 1), rad = a / FULL * 2 * Math.PI;
    if (passableAt(u.x + Math.cos(rad) * FP * 1.6, u.y + Math.sin(rad) * FP * 1.6)) { want = a; break; }
  }
  drive(order, u, spec, want, throttleFrac);
}

const KIND_VALUE = { mbt: 5, artillery: 5, missile: 5, apc: 3, engineer: 3, scout: 2, drone: 1 };
const DESIRED_RANGE = { mbt: 14, scout: 14, apc: 12, engineer: 7, artillery: 34, missile: 30, drone: 16 };

globalThis.controller = {
  draft(h) {
    const d = h.draft;
    if (!d) return undefined;
    const fam = h.map && h.map.family; const pick = fam === "city" ? ["mbt","mbt","scout","scout"] : ["mbt","mbt","mbt"];
    const cost = pick.reduce((c, k) => c + (d.costs[k] ?? 99), 0);
    return cost <= d.budget && pick.every(k => d.roster.includes(k)) ? pick : undefined;
  },

  hello(h) {
    rules = h.rules; map = h.map; side = h.side; memory = new Map(); buildGrids();
    const objs = h.objectives || [];
    const sp0 = (map.spawns && map.spawns[side]) || [map.width / 2, map.height / 2];
    fields = objs.map(o => {
      const f = makeField(o.x, o.y, (o.radius || FP * 4) / FP, true);
      const si = clamp(Math.floor(sp0[1]),0,map.height-1) * map.width + clamp(Math.floor(sp0[0]),0,map.width-1);
      return f[si] >= 0 ? f : makeField(o.x, o.y, (o.radius || FP * 4) / FP, false);
    });
    const cx = map.width * FP / 2, cy = map.height * FP / 2;
    centreIdx = -1; let bd = Infinity;
    objs.forEach((o, i) => { const dd = dist(o.x, o.y, cx, cy); if (dd < bd) { bd = dd; centreIdx = i; } });
    const sp = (map.spawns && map.spawns[side]) || [map.width / 2, map.height / 2];
    spawnPt = [sp[0] * FP + FP / 2, sp[1] * FP + FP / 2];
    spawnField = null;
  },

  tick(o) {
    tickNow = o.tick;
    const alive = o.units.filter(u => u.alive);
    // contact memory
    for (const c of o.contacts) memory.set(c.id, { x: c.x, y: c.y, kind: c.kind, hpFrac: c.hpFrac, tick: o.tick });
    for (const [id, m] of memory) if (o.tick - m.tick > 400) memory.delete(id);

    const objs = o.objectives || [];
    const centreOpens = rules.centreOpensAt || 0;
    const myScore = o.score[side], enScore = o.score[1 - side];
    const late = o.tick > 3200, veryLate = o.tick > 4000;

    // objective priority: weight, not already held alone, centre locked early
    const objScore = objs.map((ob, i) => {
      let s = ob.weight * 10;
      if (ob.owner === side && ob.state === "held") s -= 14;
      if (ob.owner === (1 - side)) s += 6;
      if (i === centreIdx && o.tick < centreOpens) s -= 30;
      return s;
    });
    const ranked = objs.map((_, i) => i).sort((a, b) => objScore[b] - objScore[a]);

    // focus target: weakest valuable contact near the squad
    let focus = null, focusScore = -Infinity;
    for (const c of o.contacts) {
      let nearest = Infinity;
      for (const u of alive) nearest = Math.min(nearest, dist(u.x, u.y, c.x, c.y));
      if (nearest > 42 * FP) continue;
      const s = (1 - c.hpFrac / FP) * 10 + (KIND_VALUE[c.kind] || 2) - nearest / FP * 0.08;
      if (s > focusScore) { focusScore = s; focus = c; }
    }

    const orders = [];
    let scoutSeen = 0, mbtSeen = 0;
    for (const u of alive) {
      const spec = rules.units[u.kind];
      const order = { id: u.id };
      const isScout = u.kind === "scout" || u.kind === "drone";
      const myIdx = isScout ? scoutSeen++ : mbtSeen++;

      // ---- target for this unit
      let target = null, targetDist = Infinity;
      const gunRange = spec.gun && spec.gun.maxRange ? spec.gun.maxRange : 0;
      for (const c of o.contacts) {
        if (c.kind === "drone" && spec.gun && !spec.gun.antiAir) continue;
        const dd = dist(u.x, u.y, c.x, c.y);
        if (dd > Math.max(gunRange * 1.25, 24 * FP)) continue;
        const s = (focus && c.id === focus.id ? 100 : 0) + (1 - c.hpFrac / FP) * 8 + (KIND_VALUE[c.kind] || 2) - dd / FP * 0.12;
        if (!target || s > target._s) { target = c; target._s = s; targetDist = dd; }
      }
      if (target) targetDist = dist(u.x, u.y, target.x, target.y);

      // ---- choose objective by role
      let objIdx = ranked.length ? ranked[0] : -1;
      // deathball: everyone pushes the best objective together; first scout
      // grabs a valuable flank early, then rejoins. Split squads die alone.
      if (ranked.length > 1 && isScout && myIdx === 0 && o.tick < 1400 && !target) {
        const flanks = ranked.filter(i => i !== centreIdx && objs[i].weight >= 2 && objs[i].owner !== side);
        if (flanks.length) objIdx = flanks[0];
      }
      if (ranked.length > 1 && !isScout && myIdx === 1 && objs[ranked[0]].owner === side && objs[ranked[0]].state === "held" && !target) {
        objIdx = ranked[1];
      }
      if (veryLate && myScore < enScore && ranked.length) objIdx = ranked[0];
      const ob = objIdx >= 0 ? objs[objIdx] : null;
      const field = objIdx >= 0 ? fields[objIdx] : null;
      const onObjective = ob && dist(u.x, u.y, ob.x, ob.y) <= (ob.radius || 4 * FP) * 0.85;

      // ---- artillery dodge overrides movement
      let dodge = null;
      for (const inc of o.incoming || []) {
        if (inc.ticks <= 30 && dist(u.x, u.y, inc.x, inc.y) < 4.5 * FP) { dodge = inc; break; }
      }

      const hpFrac = u.hp / Math.max(1, u.maxHp);
      const desired = (DESIRED_RANGE[u.kind] || 16) * FP;
      const inFight = target && targetDist < Math.max(gunRange * 1.15, desired * 1.3);

      if (o.canMove) {
        if (dodge) {
          const away = angleTo(dodge.x, dodge.y, u.x, u.y) + (u.id % 2 ? 512 : -512);
          drive(order, u, spec, away & (FULL - 1), 1);
        } else if (u.blocked) {
          order.throttle = -FP;
          order.steer = (u.id % 2 ? FP : -FP);
        } else if (inFight && targetDist < desired * 0.62 && !(onObjective && ob.owner !== (1 - side))) {
          // too close: back off while turret stays on target
          const toT = angleTo(u.x, u.y, target.x, target.y);
          drive(order, u, spec, safeAngle(u,(toT + FULL / 2) & (FULL - 1)), 0.9);
          if (Math.abs(angDiff(u.heading, toT)) < 350) order.throttle = -Math.round(FP * 0.85);
        } else if (inFight && !ob) {
          driveTo(order, u, spec, target.x, target.y, 1);
        } else if (u.ammo === 0 && !veryLate) {
          // dry gun: go home and resupply, park at spawn until rounds return
          if (dist(u.x, u.y, spawnPt[0], spawnPt[1]) < 2.5 * FP) { order.throttle = 0; order.steer = 0; }
          else driveTo(order, u, spec, spawnPt[0], spawnPt[1], 1);
        } else if (hpFrac < 0.30 && target && targetDist < 26 * FP && !onObjective) {
          driveTo(order, u, spec, spawnPt[0], spawnPt[1], 1);
        } else if (inFight && targetDist > desired * 0.62 && targetDist < desired * 1.35 && u.reload > 2 && !onObjective) {
          // combat strafe: orbit target while reloading, never sit exposed
          const toT = angleTo(u.x, u.y, target.x, target.y);
          const dir = (u.id % 2 ? 1 : -1);
          const radial = targetDist > desired ? -220 : 220;
          drive(order, u, spec, safeAngle(u,(toT + dir * 1024 + radial) & (FULL - 1)), 0.95);
        } else if (ob && field) {
          if (onObjective && (ob.owner === side || ob.state === "contested" || !target)) {
            // hold inside the ring, face the threat / map centre
            const face = target ? angleTo(u.x, u.y, target.x, target.y) : angleTo(u.x, u.y, map.width * FP / 2, map.height * FP / 2);
            order.throttle = 0;
            order.steer = clamp(Math.round(angDiff(u.heading, face) / Math.max(1, spec.turnRate) * FP), -FP, FP);
            if (dist(u.x, u.y, ob.x, ob.y) > (ob.radius || 4 * FP) * 0.55) driveTo(order, u, spec, ob.x, ob.y, 0.6);
          } else {
            const wp = fieldWaypoint(field, u);
            if (wp) driveTo(order, u, spec, wp[0], wp[1], 1, true);
            else driveTo(order, u, spec, ob.x, ob.y, 1);
          }
        } else if (target) {
          driveTo(order, u, spec, target.x, target.y, 1);
        }
        // separation: do not stack hulls
        for (const a of alive) {
          if (a.id === u.id) continue;
          const dd = dist(u.x, u.y, a.x, a.y);
          if (dd < 2.2 * FP && order.throttle > 0) {
            const away = angleTo(a.x, a.y, u.x, u.y);
            if (Math.abs(angDiff(u.heading, away)) > 600) order.throttle = Math.round(order.throttle * 0.4);
          }
        }
      }

      // halt to fire: moving hull spreads direct shots, halted is exact
      if (target && spec.gun && spec.gun.mode === "direct" && u.reload === 0 && targetDist <= gunRange * 0.95 && !dodge && !u.blocked) {
        if (u.kind === "mbt" || targetDist < desired * 1.1) order.throttle = 0;
      }

      // ---- weapons
      if (target && spec.gun) {
        if (spec.gun.mode === "direct") {
          // lead the target
          const shellSpeed = spec.gun.shellSpeed || FP * 2;
          const travel = targetDist / Math.max(1, shellSpeed);
          const tvx = Math.cos(target.heading / FULL * 2 * Math.PI) * (target.speed || 0);
          const tvy = Math.sin(target.heading / FULL * 2 * Math.PI) * (target.speed || 0);
          const aimX = Math.round(target.x + tvx * travel * 0.85);
          const aimY = Math.round(target.y + tvy * travel * 0.85);
          order.aimAt = [aimX, aimY];
          const aimed = Math.abs(angDiff(u.turret, angleTo(u.x, u.y, aimX, aimY))) <= (spec.gun.aimTolerance || 100);
          let laneClear = true;
          if (rules.friendlyFire) {
            for (const a of alive) {
              if (a.id === u.id || a.kind === "drone") continue;
              const ad = dist(u.x, u.y, a.x, a.y);
              if (ad < targetDist && ad > FP) {
                const cross = Math.abs((a.x - u.x) * (target.y - u.y) - (a.y - u.y) * (target.x - u.x)) / Math.max(1, targetDist);
                const dot = (a.x - u.x) * (target.x - u.x) + (a.y - u.y) * (target.y - u.y);
                if (cross < 1.1 * FP && dot > 0) { laneClear = false; break; }
              }
            }
          }
          let ammoOk = u.ammo !== 0;
          if (u.kind === "mbt" && u.ammo > 0) {
            const valuable = ["mbt","artillery","missile","apc"].includes(target.kind);
            if (targetDist > 28 * FP && u.ammo <= 8) ammoOk = false;
            if (u.ammo <= 3 && !valuable && target.hpFrac > FP * 0.5 && targetDist > 16 * FP) ammoOk = false;
            if (u.ammo <= 2 && target.hpFrac > FP * 0.35 && targetDist > 14 * FP) ammoOk = false;
          }
          if (u.reload === 0 && aimed && laneClear && ammoOk && targetDist <= gunRange * 0.99 && targetDist >= (spec.gun.minRange || 0)) {
            order.fire = true;
          }
        } else if (spec.gun.mode === "indirect") {
          if (u.reload === 0 && targetDist >= spec.gun.minRange && targetDist <= spec.gun.maxRange) order.fire = [target.x, target.y];
        } else if (spec.gun.mode === "lock") {
          order.target = target.id;
          if (u.reload === 0 && u.lockTarget === target.id && (u.lockTicks || 0) >= (spec.gun.lockTicks || 40) && targetDist <= gunRange) order.fire = true;
        } else if (spec.secondary && u.reload2 === 0 && targetDist <= spec.secondary.maxRange) {
          order.fire = true;
        }
      }
      orders.push(order);
    }
    return { units: orders };
  },
};
