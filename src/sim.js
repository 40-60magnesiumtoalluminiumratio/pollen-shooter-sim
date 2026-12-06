// ===== physics core (meters, seconds, kg, rad). World: x toward hive, y up, tiles at y=0.
// Shooter geometry is measured from the hole centre: the midpoint between the two wheel axles, on the turret axis.
// Each ball leaves the wheels a little above that, at its own exit point (higher for a bigger ball).
const G = 9.81, RHO = 1.2;
const DEFAULTS = {
  rpm: 4900, eta: 0.32, rightPct: 100, gear: 1, exitTilt: 0, rollerD: 72, growth: 5, wheelC: 141,
  defAngle: 76, defLen: 104, defPx: -55, defPy: 79, eDef: 0.55, muDef: 0.35,
  ball: 'pollen', ballD: 71, ballM: 25, nectD: 91, nectM: 41, nectEta: 0.32, Cd: 0.47, magnus: 1, eHive: 0.45,
  dist: 95, aimOff: 43.2, exitH: 20.8, side: 1,
  J: 575, motFree: 5914, motStall: 0.189, motFric: 0.0245, vbat: 12, drainK: 0.26, kP: 12, kI: 20, tol: 30, gateDelay: 0.3, vT: 1.0, nBalls: 4,
};

function rot(x, y, a) { const c = Math.cos(a), s = Math.sin(a); return [x * c - y * s, x * s + y * c]; }

// the ball being shot: pollen (71 mm, yellow) or nectar (91 mm, red); each has its own size, mass and grip
function ballOf(p) { return p.ball === 'nectar' ? { kind: 'nectar', D: p.nectD, M: p.nectM, eta: p.nectEta } : { kind: 'pollen', D: p.ballD, M: p.ballM, eta: p.eta }; }
// how far above the hole centre a ball of diameter D (mm) loses contact with the wheels (m): where axle-to-ball-centre = wheel radius + ball radius
function exitRise(p, D) { const R = p.rollerD / 2 + D / 2, h = (p.wheelC || 141) / 2; return Math.sqrt(Math.max(0, R * R - h * h)) / 1000; }

function makeWorld(p) {
  const bo = ballOf(p), r = bo.D / 2000, m = bo.M / 1000, holeY = p.exitH / 100;
  const w = { p, r, m, eta: bo.eta, kind: bo.kind, I: (2 / 3) * m * r * r, k: 0.5 * RHO * p.Cd * Math.PI * r * r / m, holeY, exitY: holeY + exitRise(p, bo.D), segs: [] };
  const a = p.defAngle * Math.PI / 180, A = [p.defPx / 1000, holeY + p.defPy / 1000];
  const B = [A[0] + Math.cos(a) * p.defLen / 1000, A[1] + Math.sin(a) * p.defLen / 1000];
  w.def = { A, B };
  w.segs.push({ a: A, b: B, e: p.eDef, mu: p.muDef, tag: 'def' });
  // BIOBUZZ hive from the field STEP (am-5853): pivot 1.1165 m up at the hive centre, beam tilted 30 deg.
  // Cell frame: u along the beam (outward), v across it. Each cell spans u 0.240..0.543, v -0.045..0.330
  // (centre section of the pentagon profile); closed at u=0.240 (back skin), mouth open at u=0.543.
  // dist = exit → aim point (the TeleOp's orbit point, e.g. Y55); aimOff = aim point → hive centre
  const HX = (p.dist + (p.aimOff || 0)) / 100, sg = p.side, PZ = 1.1165, th = Math.PI / 6, cu = Math.cos(th), su = Math.sin(th);
  const toW = (uu, vv) => { const s = uu * cu - vv * su, z = PZ + uu * su + vv * cu; return [HX - sg * s, z]; };
  w.hx = HX; w.sg = sg; w.toW = toW;
  w.cell = { U0: 0.240, U1: 0.543, V0: -0.045, V1: 0.330, PZ, cu, su };
  const cellSegs = sgn => [[[0.24, -0.045], [0.543, -0.045]], [[0.24, 0.33], [0.543, 0.33]], [[0.24, -0.045], [0.24, 0.33]]]
    .map(([a, b]) => [toW(sgn * a[0], a[1]), toW(sgn * b[0], b[1])]);
  w.up = cellSegs(1); w.down = cellSegs(-1);
  const beam = [toW(-0.24, -0.056), toW(0.24, -0.056)];
  const acm = [[HX - 0.11, 0.865], [HX - 0.11, 1.125], [HX + 0.11, 1.125], [HX + 0.11, 0.865]];
  w.acm = acm; w.beam = beam;
  for (const sgm of w.up) w.segs.push({ a: sgm[0], b: sgm[1], e: p.eHive, mu: 0.4, tag: 'cell' });
  for (const sgm of w.down) w.segs.push({ a: sgm[0], b: sgm[1], e: p.eHive, mu: 0.4, tag: 'hive' });
  w.segs.push({ a: beam[0], b: beam[1], e: p.eHive, mu: 0.4, tag: 'hive' });
  for (let i = 0; i < 3; i++) w.segs.push({ a: acm[i], b: acm[i + 1], e: 0.3, mu: 0.4, tag: 'hive' });
  w.mouth = { c: toW(0.543, 0.1425), lo: toW(0.543, -0.045), hi: toW(0.543, 0.33) };
  return w;
}

// 30A wheels grow when spun: diameter = rest diameter + growth·(rpm/4500)² (centrifugal stretch ∝ speed²)
function wheelD(rpm, p) { return p.rollerD + (p.growth || 0) * (rpm / 4500) ** 2; }
function surf(rpm, p) { return rpm * 2 * Math.PI / 60 * wheelD(rpm, p) / 2000; }

// ball state leaving the nip; rpmL/rpmR = roller speeds at that instant
function launch(w, rpmL, rpmR) {
  const p = w.p, vL = surf(rpmL, p), vR = surf(rpmR, p);
  const v0 = w.eta * (vL + vR) / 2, tl = p.exitTilt * Math.PI / 180;
  return { x: 0, y: w.exitY, vx: -v0 * Math.sin(tl), vy: v0 * Math.cos(tl), om: w.eta * (vR - vL) / (2 * w.r),
    t: 0, v0, apex: w.exitY, hits: {}, inT: 0, entered: false, out: false, done: false, cross: null, entryAng: null, after: null };
}

function collide(w, b, s) {
  const r = w.r, ax = s.a[0], ay = s.a[1], dx = s.b[0] - ax, dy = s.b[1] - ay;
  let q = ((b.x - ax) * dx + (b.y - ay) * dy) / (dx * dx + dy * dy); q = Math.max(0, Math.min(1, q));
  const qx = ax + q * dx, qy = ay + q * dy; let nx = b.x - qx, ny = b.y - qy; const d = Math.hypot(nx, ny);
  if (d >= r || d < 1e-9) return false;
  nx /= d; ny /= d; b.x += nx * (r - d); b.y += ny * (r - d);
  const vn = b.vx * nx + b.vy * ny; if (vn >= 0) return true;
  const rcx = -nx * r, rcy = -ny * r, tx = -ny, ty = nx;
  const vt = (b.vx - b.om * rcy) * tx + (b.vy + b.om * rcx) * ty;
  const Jn = -(1 + s.e) * w.m * vn, meff = 1 / (1 / w.m + r * r / w.I);
  let Jt = -vt * meff; const lim = s.mu * Jn; Jt = Math.max(-lim, Math.min(lim, Jt));
  b.vx += (Jn * nx + Jt * tx) / w.m; b.vy += (Jn * ny + Jt * ty) / w.m;
  b.om += (rcx * Jt * ty - rcy * Jt * tx) / w.I;
  b.hits[s.tag] = (b.hits[s.tag] || 0) + 1;
  if (s.tag === 'def') b.after = { v: Math.hypot(b.vx, b.vy), ang: Math.atan2(b.vy, b.vx) * 180 / Math.PI, om: b.om };
  return true;
}

function step(w, b, dt) {
  if (b.done) return;
  const sp = Math.hypot(b.vx, b.vy); let ax = -w.k * sp * b.vx, ay = -G - w.k * sp * b.vy;
  if (w.p.magnus && sp > 0.1 && Math.abs(b.om) > 1) {
    const S = w.r * Math.abs(b.om) / sp, CL = S / (0.5 + 2 * S), f = 0.5 * RHO * CL * Math.PI * w.r * w.r * sp * sp / w.m;
    const sg = Math.sign(b.om); ax += f * sg * -b.vy / sp; ay += f * sg * b.vx / sp;
  }
  const py = b.y;
  b.vx += ax * dt; b.vy += ay * dt; b.x += b.vx * dt; b.y += b.vy * dt; b.om *= 1 - 0.3 * dt; b.t += dt;
  for (const s of w.segs) collide(w, b, s);
  if (b.y > b.apex) b.apex = b.y;
  const c = w.cell, ss = w.sg * (w.hx - b.x), zz = b.y - c.PZ, lu = ss * c.cu + zz * c.su, lv = -ss * c.su + zz * c.cu;
  if (b.pu !== undefined && b.cross === null && b.pu >= c.U1 && lu < c.U1) {
    b.cross = lv - 0.1425; const vu = -w.sg * b.vx * c.cu + b.vy * c.su, vv = w.sg * b.vx * c.su + b.vy * c.cu;
    b.entryAng = Math.atan2(Math.abs(vv), -vu) * 180 / Math.PI;
  }
  b.pu = lu;
  const inside = lu > c.U0 && lu < c.U1 - w.r * 0.5 && lv > c.V0 && lv < c.V1;
  if (inside) { b.entered = true; b.inT += dt; if (b.inT > 0.35) return finish(b, 'Scored'); }
  else if (b.entered && lu > c.U1 + w.r) { b.out = true; b.entered = false; b.inT = 0; }
  if (b.y < w.r) { b.y = w.r; return finish(b, classify(w, b)); }
  if (b.t > 3.5) finish(b, classify(w, b));
}

function classify(w, b) {
  if (b.out) return 'Bounced out';
  if (b.hits.cell) return 'Hit rim / wall';
  if (b.hits.hive) return 'Hit hive frame';
  if (b.apex < w.mouth.lo[1] - w.r) return 'Too low';
  return (b.x - w.hx) * w.sg < 0 ? 'Short' : 'Long';
}
function finish(b, res) { b.done = true; b.result = res; }

// full headless shot; returns ball with optional trajectory
function simulate(p, rpmL, rpmR, keepPath) {
  const w = makeWorld(p), b = launch(w, rpmL, rpmR ?? rpmL), dt = 0.0005, path = keepPath ? [] : null; let i = 0;
  while (!b.done) { step(w, b, dt); if (path && (i++ % 6 === 0)) path.push(b.x, b.y); }
  if (path) { path.push(b.x, b.y); b.path = path; }
  return b;
}

// ----- roller + motor dynamics (one REV HD Hex per roller, velocity PIDF approximated by F + P + I)
function rollerStep(rl, p, dt, on) {
  const J = p.J * 1e-7, wf = p.motFree * Math.PI / 30, tgt = p.rpm * Math.PI / 30;
  for (const k of ['L', 'R']) {
    const tg = (k === 'R' ? p.rightPct / 100 : 1) * tgt / p.gear;  // motor-side target
    const wm = rl[k] / p.gear;
    let tau = 0;
    const ik = 'i' + k;   // integral term, like the hub's velocity PIDF (removes the friction offset)
    if (on) {
      const vb = (p.vbat || 12) / 12, err = (tg - wm) / wf;
      const raw = (tg / wf + p.kP * err + (rl[ik] || 0)) / vb, u = Math.max(-1, Math.min(1, raw));
      if (raw === u || Math.sign(err) !== Math.sign(raw)) rl[ik] = Math.max(-1, Math.min(1, (rl[ik] || 0) + (p.kI ?? 20) * err * dt));   // anti-windup
      tau = p.motStall * (u * vb - wm / wf);
    } else rl[ik] = 0;
    const tr = tau / p.gear - p.motFric * Math.sign(rl[k]);
    rl[k] = Math.max(0, rl[k] + tr / J * dt);
  }
}
// energy pulled out of the rollers by one ball (slip losses scale with 1/eta)
// drainK > 0: measured burst load factor from ShooterIdent, energy per ball (both wheels) = drainK · m · surface speed²
function rollerDrain(rl, p, v0, om) {
  const bo = ballOf(p), m = bo.M / 1000, r = bo.D / 2000, vs = v0 / bo.eta, J = p.J * 1e-7;
  const E = p.drainK > 0 ? p.drainK * m * vs * vs : (0.5 * m * v0 * v0 + 0.5 * (2 / 3) * m * r * r * om * om) / bo.eta;
  for (const k of ['L', 'R']) rl[k] = Math.sqrt(Math.max(0, rl[k] * rl[k] - E / J));
}
const rpmOf = w => w * 30 / Math.PI;

if (typeof module !== 'undefined') module.exports = { DEFAULTS, ballOf, exitRise, makeWorld, launch, step, simulate, rollerStep, rollerDrain, rpmOf, surf, wheelD };
