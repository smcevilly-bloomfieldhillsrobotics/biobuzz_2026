// ------------------------------------------------------------------ geometry (inches, field frame)
// Measured 2026-11-18: intake (with the black bumpers) to shooter 16 7/8, width 15.25, highest point 12 7/8,
// flower remover DOWN to shooter 20 1/8 (so the remover reaches 3.25 in past the intake). Remover width and side are
// guesses (armWidth, armOffset = how far its middle is to the robot's LEFT of the centre line).
const ROBOT = { length: 16.875, width: 15.25, extrusion: 0, extrusionLong: 2, armOut: 3.25, armWidth: 6, armOffset: 0 };
const FIELD = 144;
// Approximate, read off Competition Manual Figures 9-2 / 9-3 / 9-5. Not measured.
const ZONES = {
  redLoading:  { x: 0, y: 96.5, w: 11, h: 23, color: '#e33', label: 'RED LOADING ZONE' },
  blueLoading: { x: 133, y: 24.5, w: 11, h: 23, color: '#36e', label: 'BLUE LOADING ZONE' },
  redGarden:   { x: 0, y: 0, w: 23, h: 2, color: '#e33', label: 'RED GARDEN' },
  blueGarden:  { x: 121, y: 142, w: 23, h: 2, color: '#36e', label: 'BLUE GARDEN' },
};
// FLOWERS are mounted ON the perimeter wall and stick OUT into the field (they are not in the wall). Middle of each
// along its wall, measured off the manual's top view (Figure 9-14): rear wall x 48, blue wall y 96, audience wall
// x 96, red wall y 48. Size from Competition Manual Figure 9-12 (FLOWER details): the top ring is 2.40 in from its
// centre to the field side, the bottom ring with its wall-side extrusion is about 4.9 in from the wall, and the ring is
// about 5.9 in wide along the wall (the last two read off the drawing's scale). The Retrieval Opening at the floor is
// 3.57 in deep (from the field side toward the wall) and 3.55 in tall.
const FLOWERS = [ { wall: 'rear', at: 48 }, { wall: 'blue', at: 96 }, { wall: 'audience', at: 96 }, { wall: 'red', at: 48 } ];
const FIELDSIZE = { flowerDepth: 4.9, flowerWidth: 5.9, retrievalDepth: 3.57 };
/** The rectangle a FLOWER covers on the floor, [x0, y0, x1, y1] in field inches. */
function flowerRect(f) {
  const d = FIELDSIZE.flowerDepth, w = FIELDSIZE.flowerWidth / 2;
  switch (f.wall) {
    case 'rear': return [f.at - w, FIELD - d, f.at + w, FIELD];
    case 'audience': return [f.at - w, 0, f.at + w, d];
    case 'red': return [0, f.at - w, d, f.at + w];
    default: return [FIELD - d, f.at - w, FIELD, f.at + w];
  }
}
const HIVE = { x: 47, y: 46, w: 50, h: 52 };                     // frame footprint, approx
// At the START of every MATCH (Field Reset guide, step E.i): the RED HIVE has its AUDIENCE cell up, the BLUE HIVE
// its REAR cell up. The down cells point at the flowers on the audience and rear walls. Every TIP swaps a HIVE's cells.
const CELLS = [
  { x: 50, y: 80, w: 19, h: 17.5, color: '#e33', up: false, tags: '30-33', label: 'red rear cell' },
  { x: 49, y: 52.5, w: 19.5, h: 17.5, color: '#e33', up: true,  tags: '34-37', label: 'red audience cell' },
  { x: 74.5, y: 74, w: 21, h: 18.5, color: '#36e', up: true,  tags: '42-45', label: 'blue rear cell' },
  { x: 74.5, y: 47, w: 21, h: 17, color: '#36e', up: false, tags: '38-41', label: 'blue audience cell' },
];
const STARTS = {
  park:   () => ({ x: 7.2, y: 84, h: 90 }),
  second: () => ({ x: 60, y: FIELD - ROBOT.length / 2, h: 90 }),
  first:  () => ({ x: 60, y: ROBOT.length / 2, h: -90 }),
};

const KINDS = {
  drive:       { name: 'Drive to',            fields: [['x','x'],['y','y'],['timeout','timeout s']] },
  turn:        { name: 'Turn',                fields: [['deg','degrees (+ left)'],['timeout','timeout s']] },
  push:        { name: 'Push forward to wall',fields: [['inches','max in (- = back)'],['timeout','timeout s']] },
  waitCell:    { name: 'Wait for up CELL',    fields: [['timeout','timeout s'],['skip','if not seen skip next']] },
  ifCell:      { name: 'IF up CELL seen (wait)', fields: [['timeout','wait up to s']] },
  else:        { name: 'ELSE (CELL not seen)', fields: [] },
  endif:       { name: 'END IF',              fields: [] },
  end:         { name: 'End (stop here)',     fields: [] },
  aim:         { name: 'Aim at CELL',         fields: [['timeout','timeout s']] },
  undoAim:     { name: 'Undo aim',            fields: [['timeout','timeout s']] },
  waitShooter: { name: 'Wait shooter speed',  fields: [['timeout','timeout s']] },
  feed:        { name: 'Shoot (feed)',        fields: [['seconds','seconds']] },
  shooterOn:   { name: 'Shooter on',  fields: [] }, shooterOff: { name: 'Shooter off', fields: [] },
  intakeOn:    { name: 'Intake on',   fields: [] }, intakeOff:  { name: 'Intake off',  fields: [] },
  servoDown:   { name: 'Right servo down', fields: [['seconds','wait s']] },
  servoUp:     { name: 'Right servo up',   fields: [['seconds','wait s']] },
  wiggle:      { name: 'Wiggle',      fields: [['seconds','seconds']] },
  pause:       { name: 'Pause',       fields: [['seconds','seconds']] },
};
const DEFAULTS = {
  turn: { deg: -90, timeout: 4 }, push: { inches: 12, timeout: 4 }, waitCell: { timeout: 10, skip: 0 }, ifCell: { timeout: 10 },
  aim: { timeout: 3 }, undoAim: { timeout: 3 }, waitShooter: { timeout: 2 }, feed: { seconds: 2 }, servoDown: { seconds: 0.5 },
  servoUp: { seconds: 0.5 }, wiggle: { seconds: 1 }, pause: { seconds: 0.5 },
};

const rad = d => d * Math.PI / 180;
const r1 = v => Math.round(v * 10) / 10;

/** Robot outline corners (body and extrusion) in field inches, for a pose. */
function robotPolys(p, armDown) {
  const c = Math.cos(rad(p.h)), s = Math.sin(rad(p.h));
  const tf = (f, l) => [p.x + f * c - l * s, p.y + f * s + l * c];   // robot forward / left -> field
  const L = ROBOT.length / 2, W = ROBOT.width / 2, e = ROBOT.extrusionLong / 2;
  return {
    body: [tf(L, W), tf(L, -W), tf(-L, -W), tf(-L, W)],
    ext:  [tf(e, W), tf(e, W + ROBOT.extrusion), tf(-e, W + ROBOT.extrusion), tf(-e, W)],
    nose: [tf(L + 3, 0), tf(L - 2, 3), tf(L - 2, -3)],
    arm: armDown ? [tf(L + ROBOT.armOut, ROBOT.armOffset + ROBOT.armWidth / 2), tf(L + ROBOT.armOut, ROBOT.armOffset - ROBOT.armWidth / 2),
                    tf(L, ROBOT.armOffset - ROBOT.armWidth / 2), tf(L, ROBOT.armOffset + ROBOT.armWidth / 2)] : null,
  };
}

/** Problems with a pose: outside the walls or inside the HIVE frame. */
function poseProblems(p) {
  const armDown = !!p.arm;
  const out = [];
  const rp = robotPolys(p, armDown);
  const pts = [...rp.body, ...rp.ext, ...(rp.arm || [])];
  const tol = 0.3;
  if (pts.some(([x, y]) => x < -tol || y < -tol || x > FIELD + tol || y > FIELD + tol)) out.push('through a wall');
  const inHive = ([x, y]) => x > HIVE.x && x < HIVE.x + HIVE.w && y > HIVE.y && y < HIVE.y + HIVE.h;
  if (pts.some(inHive) || inHive([p.x, p.y])) out.push('in the HIVE frame (approx)');
  for (const f of FLOWERS) {
    const fr = rectPoly(flowerRect(f));
    if (overlap(rp.body, fr) > 0.25) out.push('into the ' + f.wall + ' wall FLOWER');
    if (rp.arm && overlap(rp.arm, fr) > FIELDSIZE.retrievalDepth + 0.25) out.push('flower remover deeper than the ' + f.wall + ' wall FLOWER opening');
  }
  return out;
}

/** True notes about a pose that are not errors: the flower remover reaching into a FLOWER. */
function poseNotes(p) {
  if (!p.arm) return [];
  const rp = robotPolys(p, true);
  const out = [];
  for (const f of FLOWERS) {
    const o = overlap(rp.arm, rectPoly(flowerRect(f)));
    if (o > 0.1) out.push('flower remover ' + r1(o) + ' in into the ' + f.wall + ' wall FLOWER (opening is ' + FIELDSIZE.retrievalDepth + ' in deep)');
  }
  return out;
}

function rectPoly([x0, y0, x1, y1]) { return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]; }

/**
 * How far two convex shapes overlap, in inches (0 = they do not touch): the smallest push along any edge direction
 * that would separate them.
 */
function overlap(a, b) {
  let least = Infinity;
  for (const poly of [a, b]) {
    for (let i = 0; i < poly.length; i++) {
      const [x1, y1] = poly[i], [x2, y2] = poly[(i + 1) % poly.length];
      let nx = y1 - y2, ny = x2 - x1; const len = Math.hypot(nx, ny); if (!len) continue; nx /= len; ny /= len;
      const proj = q => q.map(([x, y]) => x * nx + y * ny);
      const pa = proj(a), pb = proj(b);
      const o = Math.min(Math.max(...pa), Math.max(...pb)) - Math.max(Math.min(...pa), Math.min(...pb));
      if (o <= 0) return 0;
      least = Math.min(least, o);
    }
  }
  return least;
}

/** Kinds that only switch something on or off, so they can run alongside the step before them. */
const PARALLEL_OK = ['servoDown', 'servoUp', 'shooterOn', 'shooterOff', 'intakeOn', 'intakeOff'];

/**
 * The step list as a tree. Each "IF up CELL seen" starts a block: the steps after it run when the CELL was seen,
 * the steps after its "ELSE" run when it was not, and "END IF" closes the block (without it the block runs to the end).
 * An ELSE belongs to the nearest IF before it. A step marked "with previous" is moved in front of the step before it
 * and does not wait (its seconds become 0), so it happens while that step runs. Every step keeps its table number n.
 */
function parse(steps) {
  let i = 0;
  function seq(stopAt) {
    const out = [];
    while (i < steps.length && !stopAt.includes(steps[i].kind)) {
      const st = { ...steps[i], n: i + 1 };
      i++;
      if (st.kind === 'ifCell') {
        const block = { kind: 'if', wait: st, then: seq(['else', 'endif']), els: null, elseStep: null, endStep: null };
        if (i < steps.length && steps[i].kind === 'else') {
          block.elseStep = { ...steps[i], n: i + 1 }; i++;
          block.els = seq(['else', 'endif']);
        }
        if (i < steps.length && steps[i].kind === 'endif') { block.endStep = { ...steps[i], n: i + 1 }; i++; }
        out.push(block);
        continue;
      }
      const last = out[out.length - 1];
      if (st.parallel && PARALLEL_OK.includes(st.kind) && last && last.kind !== 'if' && !['else', 'endif'].includes(last.kind)) {
        if ('seconds' in st) st.seconds = 0;
        let at = out.length - 1;
        while (at > 0 && out[at].parallel && out[at - 1].kind !== 'if') at--;   // several go in front of the same step
        out.splice(at, 0, st);
      } else {
        if (st.parallel) st.parallel = false;   // nothing to run alongside (first step, or right after a block)
        out.push(st);
      }
    }
    return out;
  }
  const top = seq([]);
  return top;
}

/** Pose before and after every step (in table order), the time per step, problems, and the worst-case total time. */
function simulate(start, steps) {
  const res = new Array(steps.length);
  const tree = parse(steps);

  function one(st, p, branch) {
    const before = { ...p };
    let est = 0, msg = [], note = [];
    if (p.ended) {
      res[st.n - 1] = { from: before, pose: before, est: 0, msg: [], note: ['never runs: an End step comes before it'], branch };
      return p;
    }
    switch (st.kind) {
      case 'drive': {
        const d = Math.hypot(st.x - p.x, st.y - p.y);
        p = { ...p, x: st.x, y: st.y };
        est = d / 25 + 0.6;
        const mid = { ...p, x: (before.x + p.x) / 2, y: (before.y + p.y) / 2 };
        if (poseProblems(mid).length) msg.push('the drive passes ' + poseProblems(mid).join(', '));
        if (d < 1) note.push('less than 1 in away: only turns back to its heading');
        break;
      }
      case 'turn': {
        p = { ...p, h: p.h + st.deg };
        est = Math.abs(st.deg) / 150 + 0.5;
        for (let a = 0; a <= Math.abs(st.deg); a += 5) {
          if (poseProblems({ ...before, h: before.h + Math.sign(st.deg) * a }).length) { msg.push('the corners hit something while turning'); break; }
        }
        break;
      }
      case 'push': {
        const c = Math.cos(rad(p.h)), s = Math.sin(rad(p.h));
        const x = p.x + st.inches * c, y = p.y + st.inches * s;
        let q = { ...p };
        const n = Math.ceil(Math.abs(st.inches) * 4);
        for (let k = 1; k <= n; k++) {
          const t = { ...p, x: p.x + st.inches * c * k / n, y: p.y + st.inches * s * k / n };
          if (poseProblems(t).some(m => m === 'through a wall' || m.endsWith('FLOWER'))) break;
          q = t;
        }
        p = q;
        est = Math.hypot(q.x - before.x, q.y - before.y) / 20 + 0.4;
        if (Math.hypot(x - q.x, y - q.y) > 0.5) note.push('stops at the wall or a FLOWER after ' + r1(Math.hypot(q.x - before.x, q.y - before.y)) + ' in');
        break;
      }
      case 'waitCell': case 'ifCell': est = st.timeout; break;
      case 'aim': est = Math.min(st.timeout, 1.5); p = { ...p, aimed: true }; break;
      case 'undoAim':
        est = Math.min(st.timeout, 0.8);
        note.push(p.aimed ? 'turns back to the heading the robot had before the last Aim' : 'no Aim before it: does nothing');
        p = { ...p, aimed: false };
        break;
      case 'waitShooter': est = Math.min(st.timeout, 0.5); break;
      case 'servoDown': p = { ...p, arm: true }; est = st.seconds; break;
      case 'servoUp': p = { ...p, arm: false }; est = st.seconds; break;
      case 'feed': case 'wiggle': case 'pause': est = st.seconds; break;
      case 'end': p = { ...p, ended: true }; note.push('Autonomous stops here'); break;
      case 'else': case 'endif': msg.push('no "IF up CELL seen" before it'); break;
      default: est = 0.02;
    }
    if (!['push', 'else', 'endif', 'end'].includes(st.kind) && poseProblems(p).length) msg.push('ends ' + poseProblems(p).join(', '));
    if (['drive', 'turn', 'push', 'servoDown'].includes(st.kind)) note.push(...poseNotes(p));
    if (st.parallel) { est = 0; note.push('runs while step ' + (st.n - 1) + ' runs'); }
    res[st.n - 1] = { from: before, pose: { ...p }, est, msg, note, branch };
    return p;
  }

  // Returns [pose at the end, worst-case seconds].
  function run(seq, p, branch) {
    let t = 0;
    for (const it of seq) {
      if (it.kind !== 'if') { p = one(it, p, branch); t += res[it.n - 1].est; continue; }
      p = one(it.wait, p, branch);
      let headingWarn = '';
      const [pThen, tThen] = run(it.then, p, branch);
      let pNext = pThen, tBranch = tThen;
      if (it.elseStep) {
        res[it.elseStep.n - 1] = { from: p, pose: p, est: 0, msg: [], note: ['the steps below run when the CELL was NOT seen'], branch: 'else' };
        const [pElse, tElse] = run(it.els, p, 'else');
        tBranch = Math.max(tThen, tElse);
        if (pThen.ended && !pElse.ended) pNext = pElse;
        if (it.endStep) {
          const differ = !pThen.ended && !pElse.ended &&
            (Math.hypot(pThen.x - pElse.x, pThen.y - pElse.y) > 1 || Math.abs(pThen.h - pElse.h) > 2);
          const hd = (((pThen.h - pElse.h) % 360) + 540) % 360 - 180;
          if (!pThen.ended && !pElse.ended && Math.abs(hd) > 2) {
            headingWarn = 'the CELL-seen path ends facing ' + r1(pThen.h) + ' and the ELSE path facing ' + r1(pElse.h) +
              ': drives after END IF keep whichever heading the robot has, so add a Turn to make them match';
          }
          res[it.endStep.n - 1] = { from: pNext, pose: pNext, est: 0, msg: headingWarn ? [headingWarn] : [], branch,
            note: [pThen.ended && pElse.ended ? 'both paths end with End: the steps below never run'
                 : pElse.ended ? 'the ELSE path ends with End; the CELL-seen path goes on from here'
                 : pThen.ended ? 'the CELL-seen path ends with End; the ELSE path goes on from here'
                 : differ ? 'the two paths end in different places; the steps below are drawn from the CELL-seen end'
                 : 'both paths go on from here'] };
        }
      } else if (it.endStep) {
        res[it.endStep.n - 1] = { from: pThen, pose: pThen, est: 0, msg: [], note: ['end of the CELL-seen steps (no ELSE: if the CELL is not seen they are skipped)'], branch };
      }
      t += res[it.wait.n - 1].est + tBranch;
      p = pNext;
    }
    return [p, t];
  }

  const [, total] = run(tree, { ...start }, 'main');
  let last = { from: start, pose: start };
  for (let i = 0; i < res.length; i++) {
    if (!res[i]) res[i] = { from: last.pose, pose: last.pose, est: 0, msg: [], note: [], branch: 'main' };
    last = res[i];
  }
  res.total = total;
  return res;
}

/** How deep each step sits in IF blocks, for indenting the table. */
function depths(steps) {
  let d = 0;
  return steps.map(st => {
    if (st.kind === 'ifCell') return d++;
    if (st.kind === 'else') return Math.max(0, d - 1);
    if (st.kind === 'endif') { d = Math.max(0, d - 1); return d; }
    return d;
  });
}

/** One Java line for a plain step: a PlanStep (plain data, see PlanStep.java). */
function stepLine(st, q) {
  const lab = q(st.n + ': ' + (st.label || KINDS[st.kind].name.toLowerCase()) + (st.parallel ? ' (with ' + (st.n - 1) + ')' : ''));
  const add = t => `s.add(PlanStep.${t});`;
  switch (st.kind) {
    // A drive keeps the heading the robot has when it starts: after an IF / ELSE the two paths can arrive facing
    // different ways, and a fixed heading would make the robot turn while driving (that drifts). The heading in the
    // step is only the one the planner expects at that point.
    case 'drive': return add(`drive(${lab}, ${r1(st.x)}, ${r1(st.y)}, ${r1(st.h)}, ${st.timeout})`);
    case 'turn': return add(`turn(${lab}, ${st.deg}, ${st.timeout})`);
    case 'push': return add(`push(${lab}, ${st.inches}, ${st.timeout})`);
    case 'aim': return add(`aim(${lab}, ${st.timeout})`);
    case 'undoAim': return add(`undoAim(${lab}, ${st.timeout})`);
    case 'waitShooter': return add(`waitForShooter(${lab}, ${st.timeout})`);
    case 'feed': return add(`feed(${lab}, ${st.seconds})`);
    case 'shooterOn': return add(`shooter(${lab}, true)`);
    case 'shooterOff': return add(`shooter(${lab}, false)`);
    case 'intakeOn': return add(`intake(${lab}, true)`);
    case 'intakeOff': return add(`intake(${lab}, false)`);
    case 'servoDown': return add(`servoDown(${lab}, ${st.seconds})`);
    case 'servoUp': return add(`servoUp(${lab}, ${st.seconds})`);
    case 'wiggle': return add(`wiggle(${lab}, ${st.seconds})`);
    case 'pause': return add(`pause(${lab}, ${st.seconds})`);
    case 'end': return add(`end(${lab})`);
  }
  return null;   // ELSE / END IF with no IF before them: nothing to run
}

/**
 * The Java lines for a sequence. An IF block becomes: wait for the CELL (on timeout jump over the CELL-seen steps),
 * the CELL-seen steps, a jump over the ELSE steps, the ELSE steps.
 */
function emit(seq, q) {
  const lines = [];
  const wait = (label, timeout, skip) => `s.add(PlanStep.waitForCell(${label}, ${timeout}, ${skip}));`;
  for (const it of seq) {
    if (it.kind !== 'if') {
      if (it.kind === 'waitCell') { lines.push(wait(q(it.n + ': ' + (it.label || 'wait for up cell')), it.timeout, it.skip | 0)); continue; }
      const l = stepLine(it, q); if (l) lines.push(l); continue;
    }
    const w = it.wait;
    const wl = q(w.n + ': ' + (w.label || 'wait for up cell'));
    const thenL = emit(it.then, q);
    if (it.elseStep) {
      const elseL = emit(it.els, q);
      lines.push(wait(wl, w.timeout, thenL.length + 1) + `   // not seen: go to step ${it.elseStep.n}`);
      lines.push(...thenL.map(l => '    ' + l));
      lines.push(`s.add(PlanStep.skip(${q(it.elseStep.n + ': cell was seen, jump over the else steps')}, ${elseL.length}));`);
      lines.push(...elseL.map(l => '    ' + l));
    } else {
      lines.push(wait(wl, w.timeout, thenL.length) + '   // not seen: skip to END IF');
      lines.push(...thenL.map(l => '    ' + l));
    }
  }
  return lines;
}

/** A Java class name part from the plan name: "shoot second" -> "ShootSecond". */
function className(name) {
  const c = String(name || 'Plan').replace(/[^A-Za-z0-9 ]/g, ' ').trim().split(/\s+/)
    .map(w => w[0].toUpperCase() + w.slice(1)).join('');
  return /^[A-Za-z]/.test(c) ? c : 'Plan' + c;
}

/** The three helper classes the plans need. Made by the planner and written again on every save; never edit them. */
function supportFiles(pkg) {
  const head = `package ${pkg};

`;
  const made = ` * MADE BY THE AUTONOMOUS PLANNER (doc/auto_planner). Written again on every save: do not edit it.`;
  const PlanStep = head + `/**
 * One step of a plan made by the Autonomous planner. Only data: what to do and with which numbers. What a step does on
 * the robot is up to the code that runs the plan (PlanRunner with your TeamPlanActions, or your own code).
 *
${made}
 *
 * <p>Field frame: inches, origin at the corner of tile A1 (audience side, RED half), +X toward column F, +Y toward
 * the rear wall; headings in degrees, 0 = facing +X, counter-clockwise positive. Plans are written for RED: use
 * {@link #forAlliance} to get a step for BLUE.
 */
public final class PlanStep {

    /** What a step does. */
    public enum Kind {
        DRIVE, TURN, PUSH, WAIT_CELL, SKIP, AIM, UNDO_AIM, WAIT_SHOOTER, FEED, SHOOTER, INTAKE,
        SERVO_DOWN, SERVO_UP, WIGGLE, PAUSE, END
    }

    /** The field is 144 x 144 in. */
    public static final double FIELD = 144;

    public final Kind kind;
    /** Shown on the Driver Station while the step runs. */
    public final String label;
    /** DRIVE: the spot to drive to (field inches) and the heading the robot is expected to have there (degrees). */
    public final double x, y, heading;
    /** TURN: degrees (+ = left). PUSH: inches (- = backward). FEED, SERVO_DOWN, SERVO_UP, WIGGLE, PAUSE: seconds. */
    public final double value;
    /** The longest the step may take, seconds (steps that wait for something). */
    public final double timeout;
    /** SHOOTER, INTAKE: true = on. */
    public final boolean on;
    /** WAIT_CELL: how many of the next steps to skip when the CELL is not seen. SKIP: how many to skip, always. */
    public final int skip;

    private PlanStep(Kind kind, String label, double x, double y, double heading, double value, double timeout,
                     boolean on, int skip) {
        this.kind = kind;
        this.label = label;
        this.x = x;
        this.y = y;
        this.heading = heading;
        this.value = value;
        this.timeout = timeout;
        this.on = on;
        this.skip = skip;
    }

    private static PlanStep of(Kind kind, String label, double value, double timeout) {
        return new PlanStep(kind, label, 0, 0, 0, value, timeout, false, 0);
    }

    /** Drive straight to x, y, keeping the heading the robot already has. */
    public static PlanStep drive(String label, double x, double y, double headingDegrees, double timeout) {
        return new PlanStep(Kind.DRIVE, label, x, y, headingDegrees, 0, timeout, false, 0);
    }

    /** Turn on the spot, + = left. */
    public static PlanStep turn(String label, double degrees, double timeout) { return of(Kind.TURN, label, degrees, timeout); }

    /** Drive forward (- = backward) up to this many inches; stop when the robot stalls against a wall. */
    public static PlanStep push(String label, double inches, double timeout) { return of(Kind.PUSH, label, inches, timeout); }

    /** Wait for the alliance's up CELL to be seen and still; when it is not seen in time, skip the next skip steps. */
    public static PlanStep waitForCell(String label, double timeout, int skip) {
        return new PlanStep(Kind.WAIT_CELL, label, 0, 0, 0, 0, timeout, false, skip);
    }

    /** Always skip the next count steps. */
    public static PlanStep skip(String label, int count) {
        return new PlanStep(Kind.SKIP, label, 0, 0, 0, 0, 0, false, count);
    }

    public static PlanStep aim(String label, double timeout) { return of(Kind.AIM, label, 0, timeout); }
    public static PlanStep undoAim(String label, double timeout) { return of(Kind.UNDO_AIM, label, 0, timeout); }
    public static PlanStep waitForShooter(String label, double timeout) { return of(Kind.WAIT_SHOOTER, label, 0, timeout); }
    public static PlanStep feed(String label, double seconds) { return of(Kind.FEED, label, seconds, 0); }
    public static PlanStep servoDown(String label, double seconds) { return of(Kind.SERVO_DOWN, label, seconds, 0); }
    public static PlanStep servoUp(String label, double seconds) { return of(Kind.SERVO_UP, label, seconds, 0); }
    public static PlanStep wiggle(String label, double seconds) { return of(Kind.WIGGLE, label, seconds, 0); }
    public static PlanStep pause(String label, double seconds) { return of(Kind.PAUSE, label, seconds, 0); }
    public static PlanStep end(String label) { return of(Kind.END, label, 0, 0); }

    public static PlanStep shooter(String label, boolean on) {
        return new PlanStep(Kind.SHOOTER, label, 0, 0, 0, 0, 0, on, 0);
    }

    public static PlanStep intake(String label, boolean on) {
        return new PlanStep(Kind.INTAKE, label, 0, 0, 0, 0, 0, on, 0);
    }

    /** This step for the given alliance. BLUE = the field turned half a turn about its centre; turns are relative. */
    public PlanStep forAlliance(boolean blue) {
        if (!blue || kind != Kind.DRIVE) return this;
        double[] p = pose(new double[] {x, y, heading}, true);
        return new PlanStep(kind, label, p[0], p[1], p[2], value, timeout, on, skip);
    }

    /** A RED pose {x, y, headingDegrees}, or the same pose for BLUE. */
    public static double[] pose(double[] red, boolean blue) {
        return blue ? new double[] {FIELD - red[0], FIELD - red[1], red[2] + 180} : red.clone();
    }

    @Override
    public String toString() {
        return label;
    }
}
`;
  const PlanActions = head + `import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * What the robot does for each kind of plan step. Every method here only shows "not supported" on the Driver Station
 * and returns at once, so a plan always runs to the end even when the robot cannot do a step (it fails softly).
 *
${made}
 *
 * <p><b>To make your robot do the steps:</b> write a class named <b>TeamPlanActions</b> in this same package that
 * extends this one, has a constructor taking a LinearOpMode, and overrides the steps your robot can do. PlanRunner
 * finds it by name, so nothing else needs changing. Each method is called from the OpMode's own thread and should
 * return when the step is done (or its timeout has passed). Steps it does not override keep failing softly.
 */
public class PlanActions {

    protected final LinearOpMode opMode;

    public PlanActions(LinearOpMode opMode) {
        this.opMode = opMode;
    }

    /** Called during INIT: where the robot stands (field inches and degrees, already for this alliance). */
    public void init(double x, double y, double headingDegrees, boolean blue) {
    }

    public void drive(PlanStep s) { notSupported(s); }
    public void turn(PlanStep s) { notSupported(s); }
    public void push(PlanStep s) { notSupported(s); }

    /**
     * Wait for the alliance's up CELL to be seen and still. Return true when it was seen, false when the timeout ran
     * out. Not supported: true, so the plan carries on as if it was seen.
     */
    public boolean waitForCell(PlanStep s) {
        notSupported(s);
        return true;
    }

    public void aim(PlanStep s) { notSupported(s); }
    public void undoAim(PlanStep s) { notSupported(s); }
    public void waitForShooter(PlanStep s) { notSupported(s); }
    public void feed(PlanStep s) { notSupported(s); }
    public void shooter(PlanStep s) { notSupported(s); }
    public void intake(PlanStep s) { notSupported(s); }
    public void servoDown(PlanStep s) { notSupported(s); }
    public void servoUp(PlanStep s) { notSupported(s); }
    public void wiggle(PlanStep s) { notSupported(s); }

    /** The plan has ended (or an End step ran): stop everything. */
    public void stop() {
    }

    /** Shows that a step was skipped because this robot cannot do it. */
    protected void notSupported(PlanStep s) {
        String text = "not supported, skipped: " + s.label + " (" + s.kind + ")";
        RobotLog.ww("Plan", text);
        opMode.telemetry.addLine(text);
        opMode.telemetry.update();
    }
}
`;
  const PlanRunner = head + `import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.util.List;

/**
 * Runs a plan made by the Autonomous planner, one step after the other, from a LinearOpMode.
 *
${made}
 *
 * <p>The robot's side is a class named TeamPlanActions in this package (see PlanActions). Without it, every step is
 * only shown on the Driver Station, which is a safe way to check a plan.
 */
public final class PlanRunner {

    private PlanRunner() {
    }

    /** TeamPlanActions if this package has one, otherwise the soft-failing PlanActions. */
    public static PlanActions actionsFor(LinearOpMode opMode) {
        String name = PlanRunner.class.getName();
        name = name.substring(0, name.lastIndexOf('.') + 1) + "TeamPlanActions";
        try {
            Class<?> c = Class.forName(name);
            return (PlanActions) c.getConstructor(LinearOpMode.class).newInstance(opMode);
        } catch (ClassNotFoundException e) {
            opMode.telemetry.addLine("Plan: no TeamPlanActions class, the steps are only shown");
        } catch (ReflectiveOperationException | ClassCastException e) {
            opMode.telemetry.addLine("Plan: TeamPlanActions could not be made (" + e + "), the steps are only shown");
        }
        return new PlanActions(opMode);
    }

    /** INIT, wait for the start button, run every step, stop. */
    public static void run(LinearOpMode opMode, double[] redStart, List<PlanStep> steps, boolean blue) {
        PlanActions robot = actionsFor(opMode);
        double[] start = PlanStep.pose(redStart, blue);
        robot.init(start[0], start[1], start[2], blue);
        opMode.telemetry.update();
        opMode.waitForStart();

        int i = 0;
        while (i < steps.size() && opMode.opModeIsActive()) {
            PlanStep s = steps.get(i++).forAlliance(blue);
            opMode.telemetry.addData("Plan step", "%d of %d: %s", i, steps.size(), s.label);
            opMode.telemetry.update();
            switch (s.kind) {
                case WAIT_CELL: if (!robot.waitForCell(s)) i += s.skip; break;
                case SKIP: i += s.skip; break;
                case END: i = steps.size(); break;
                case PAUSE: opMode.sleep(Math.round(s.value * 1000)); break;
                case DRIVE: robot.drive(s); break;
                case TURN: robot.turn(s); break;
                case PUSH: robot.push(s); break;
                case AIM: robot.aim(s); break;
                case UNDO_AIM: robot.undoAim(s); break;
                case WAIT_SHOOTER: robot.waitForShooter(s); break;
                case FEED: robot.feed(s); break;
                case SHOOTER: robot.shooter(s); break;
                case INTAKE: robot.intake(s); break;
                case SERVO_DOWN: robot.servoDown(s); break;
                case SERVO_UP: robot.servoUp(s); break;
                case WIGGLE: robot.wiggle(s); break;
                default: break;
            }
        }
        robot.stop();
    }
}
`;
  return { 'PlanStep.java': PlanStep, 'PlanActions.java': PlanActions, 'PlanRunner.java': PlanRunner };
}

/**
 * The Java files for a plan: the plan (BioBuzzPlan<Name>, plain data), one OpMode per alliance
 * (BioBuzzAutoPlanRed<Name>, BioBuzzAutoPlanBlue<Name>), and the helper classes (PlanStep, PlanActions, PlanRunner).
 *
 * opts.pkg = the Java package. opts.style = how the OpModes run the plan:
 *   'generic' (default): a LinearOpMode that runs it with PlanRunner and the team's TeamPlanActions.
 *   'biobuzz14790': team 14790's own Autonomous engine, through its hand-written BioBuzzPlanAdapter.
 */
function toJava(name, start, steps, extra, opts) {
  opts = opts || {};
  const pkg = opts.pkg || 'org.firstinspires.ftc.teamcode';
  const style = opts.style || 'generic';
  const N = className(name);
  const q = s => '"' + String(s).replace(/\\/g, '\\\\').replace(/"/g, '\\"') + '"';
  const lines = emit(parse(steps), q);
  const body = lines.map(l => '        ' + l).join('\n');
  const plan = `package ${pkg};

import java.util.ArrayList;
import java.util.List;

/**
 * The "${name}" Autonomous plan, MADE BY THE AUTONOMOUS PLANNER (doc/auto_planner). Do not edit by hand: change the
 * plan in the planner and save it again. (The plan text at the bottom loads it back into the planner.)
 * Run by the OpModes BioBuzzAutoPlanRed${N} and BioBuzzAutoPlanBlue${N}.
 *
 * <p>Plain data (PlanStep), written for RED; BLUE is the same plan turned half a turn about the field centre.
 * Drives go to fixed spots on the field, so the robot has to be placed exactly on the start pose.
 */
public final class BioBuzzPlan${N} {

    private BioBuzzPlan${N}() {
    }

    /** The plan's name in the planner. */
    public static final String NAME = ${q(name)};

    /** Where the robot is placed before the MATCH starts, for RED: x, y (inches), heading (degrees). */
    public static final double[] START = {${r1(start.x)}, ${r1(start.y)}, ${r1(start.h)}};

    /** The steps, for RED. */
    public static List<PlanStep> steps() {
        List<PlanStep> s = new ArrayList<>();
${body}
        return s;
    }
}

/* PLAN TEXT (paste into the planner and press Load):
${JSON.stringify({ name, start, steps, ...(extra || {}) })}
*/
`;
  const opMode = (color, blue) => style === 'biobuzz14790' ? `package ${pkg};

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.coding.cobra.core.RobotStartMode;

/**
 * BioBuzz Auto ${color} alliance, running the "${name}" plan (BioBuzzPlan${N}) on team 14790's Autonomous engine.
 * MADE BY THE AUTONOMOUS PLANNER (doc/auto_planner): do not edit by hand.
 *
 * <p><b>Place the robot exactly on the plan's start pose</b> (BioBuzzPlan${N}.START): the drives go to fixed spots on
 * the field, measured from there.${blue ? ' BLUE is the RED plan turned half a turn about the field centre.' : ''}
 */
@Autonomous(name = "BioBuzz Plan ${color} ${name}", group = "BioBuzz 2026")
public class BioBuzzAutoPlan${color}${N} extends AbstractBioBuzzAuto {

    @Override
    public void runOpMode() {
        startMode = RobotStartMode.AUTO_${color.toUpperCase()};
        startPosition = BioBuzzPlanAdapter.startPose(BioBuzzPlan${N}.START, ${blue});
        plannedSteps = b -> BioBuzzPlanAdapter.toAutoSteps(BioBuzzPlan${N}.steps(), b);

        initialize();

        operateRunMode();
    }
}
` : `package ${pkg};

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/**
 * Autonomous ${color} alliance, running the "${name}" plan (BioBuzzPlan${N}) with PlanRunner. What the robot does for
 * each step is in your TeamPlanActions class (see PlanActions); steps it cannot do are skipped and shown.
 * MADE BY THE AUTONOMOUS PLANNER (doc/auto_planner): do not edit by hand.
 *
 * <p><b>Place the robot exactly on the plan's start pose</b> (BioBuzzPlan${N}.START).
 */
@Autonomous(name = "BioBuzz Plan ${color} ${name}", group = "Planner")
public class BioBuzzAutoPlan${color}${N} extends LinearOpMode {

    @Override
    public void runOpMode() {
        PlanRunner.run(this, BioBuzzPlan${N}.START, BioBuzzPlan${N}.steps(), ${blue});
    }
}
`;
  return {
    ['BioBuzzPlan' + N + '.java']: plan,
    ['BioBuzzAutoPlanRed' + N + '.java']: opMode('Red', false),
    ['BioBuzzAutoPlanBlue' + N + '.java']: opMode('Blue', true),
    ...supportFiles(pkg),
  };
}

if (typeof module !== 'undefined') module.exports = { supportFiles, KINDS, FIELDSIZE, flowerRect, overlap, simulate, toJava, parse, emit, depths, className, poseProblems, robotPolys, STARTS, ROBOT };

// ------------------------------------------------------------------ page
if (typeof document !== 'undefined') {
  const S = 5, M = 40;                         // pixels per inch, margin
  const X = x => M + x * S, Y = y => M + (FIELD - y) * S;
  const fromPx = (px, py) => ({ x: (px - M) / S, y: FIELD - (py - M) / S });
  const svg = document.getElementById('field');
  const NS = 'http://www.w3.org/2000/svg';
  const el = (tag, attrs, parent = svg) => {
    const e = document.createElementNS(NS, tag);
    for (const k in attrs) e.setAttribute(k, attrs[k]);
    parent.appendChild(e);
    return e;
  };
  const poly = (pts, attrs, parent) => el('polygon', { points: pts.map(([x, y]) => X(x) + ',' + Y(y)).join(' '), ...attrs }, parent);

  let state = load() || { start: STARTS.second(), steps: [] };
  const SERVER = location.protocol.startsWith('http');
  let savedPlans = [];        // [{ id, name, plan }] from the robot code
  let javaOpts = null;        // { pkg, style } from the planner server (null = no server: generic, package typed in)
  let savedJson = null;       // the plan as last loaded or saved ('' = never saved), for "unsaved changes"
  const ROBOT_FIELDS = { rl: 'length', rw: 'width', re: 'extrusion', rel: 'extrusionLong', ra: 'armOut', raw: 'armWidth', rao: 'armOffset' };
  function applyRobot() {
    state.robot = Object.assign({ ...ROBOT }, state.robot || {});
    Object.assign(ROBOT, state.robot);
    for (const id in ROBOT_FIELDS) document.getElementById(id).value = ROBOT[ROBOT_FIELDS[id]];
  }
  applyRobot();
  function applyField() {
    state.field = Object.assign({ ...FIELDSIZE }, state.field || {});
    Object.assign(FIELDSIZE, state.field);
    document.getElementById('fd').value = FIELDSIZE.flowerDepth;
    document.getElementById('fw').value = FIELDSIZE.flowerWidth;
  }
  applyField();
  [['fd', 'flowerDepth'], ['fw', 'flowerWidth']].forEach(([id, k]) => document.getElementById(id).addEventListener('change', e => {
    state.field[k] = parseFloat(e.target.value) || 0; applyField(); render();
  }));
  for (const id in ROBOT_FIELDS) document.getElementById(id).addEventListener('change', e => {
    state.robot[ROBOT_FIELDS[id]] = parseFloat(e.target.value) || 0; applyRobot(); render();
  });
  let selected = -1, driveMode = true, drag = null;

  function save() {
    localStorage.setItem('biobuzzPlan', JSON.stringify(state));
    showPlanList();
  }
  function load() { try { return JSON.parse(localStorage.getItem('biobuzzPlan')); } catch (e) { return null; } }

  function drawStatic(g) {
    el('rect', { x: X(-8), y: M - 0, width: 8 * S, height: FIELD * S, fill: '#fdd' }, g);
    el('rect', { x: X(FIELD), y: M, width: 8 * S, height: FIELD * S, fill: '#dde' }, g);
    el('rect', { x: X(0), y: Y(FIELD), width: FIELD * S, height: FIELD * S, fill: '#bbb', stroke: '#222', 'stroke-width': 3 }, g);
    const cols = 'ABCDEF';
    for (let i = 0; i <= 6; i++) {
      el('line', { x1: X(i * 24), y1: Y(0), x2: X(i * 24), y2: Y(FIELD), stroke: '#888', 'stroke-dasharray': '4 3' }, g);
      el('line', { x1: X(0), y1: Y(i * 24), x2: X(FIELD), y2: Y(i * 24), stroke: '#888', 'stroke-dasharray': '4 3' }, g);
    }
    for (let i = 0; i < 6; i++) {
      el('text', { x: X(i * 24 + 12), y: Y(0) + 26, 'text-anchor': 'middle', 'font-size': 14 }, g).textContent = cols[i] + '  (' + (i * 24) + '-' + (i * 24 + 24) + ')';
      el('text', { x: X(-2.5), y: Y(i * 24 + 12) + 5, 'text-anchor': 'middle', 'font-size': 14 }, g).textContent = (i + 1);
    }
    el('text', { x: X(72), y: Y(0) + 40, 'text-anchor': 'middle', 'font-size': 14, fill: '#555' }, g).textContent = 'AUDIENCE';
    el('text', { x: X(72), y: Y(FIELD) - 12, 'text-anchor': 'middle', 'font-size': 14, fill: '#555' }, g).textContent = 'REAR';
    el('text', { x: X(-6), y: Y(72), 'text-anchor': 'middle', 'font-size': 12, fill: '#c00', transform: `rotate(-90 ${X(-6)} ${Y(72)})` }, g).textContent = 'RED ALLIANCE AREA';
    el('text', { x: X(FIELD + 4), y: Y(72), 'text-anchor': 'middle', 'font-size': 12, fill: '#33c', transform: `rotate(90 ${X(FIELD + 4)} ${Y(72)})` }, g).textContent = 'BLUE ALLIANCE AREA';
    for (const z of Object.values(ZONES)) {
      el('rect', { x: X(z.x), y: Y(z.y + z.h), width: z.w * S, height: z.h * S, fill: z.color, 'fill-opacity': 0.35, stroke: z.color, 'stroke-width': 2 }, g);
    }
    for (const f of FLOWERS) {
      const [x0, y0, x1, y1] = flowerRect(f);
      el('rect', { x: X(x0), y: Y(y1), width: (x1 - x0) * S, height: (y1 - y0) * S, fill: '#4c4', 'fill-opacity': 0.8, stroke: '#260', 'stroke-width': 2 }, g);
      el('circle', { cx: X((x0 + x1) / 2), cy: Y((y0 + y1) / 2), r: 1.4 * S, fill: '#ee3', stroke: '#880' }, g);   // pollen
    }
    el('rect', { x: X(HIVE.x), y: Y(HIVE.y + HIVE.h), width: HIVE.w * S, height: HIVE.h * S, fill: 'none', stroke: '#555', 'stroke-width': 2, 'stroke-dasharray': '6 4' }, g);
    for (const c of CELLS) {
      el('rect', { x: X(c.x), y: Y(c.y + c.h), width: c.w * S, height: c.h * S, fill: c.color, 'fill-opacity': c.up ? 0.55 : 0.15, stroke: c.color, 'stroke-width': c.up ? 3 : 1 }, g);
      el('text', { x: X(c.x + c.w / 2), y: Y(c.y + c.h / 2) + 4, 'text-anchor': 'middle', 'font-size': 11, 'font-weight': c.up ? 'bold' : 'normal' }, g).textContent = (c.up ? 'UP' : 'down') + ' tags ' + c.tags;
    }
    el('text', { x: X(72), y: Y(75), 'text-anchor': 'middle', 'font-size': 11 }, g).textContent = 'HIVE frame (approx)';
    el('text', { x: X(12), y: Y(2) - 4, 'font-size': 10, fill: '#900' }, g).textContent = 'garden';
    el('text', { x: X(1), y: Y(108) + 3, 'font-size': 10, fill: '#900' }, g).textContent = 'load';
    el('text', { x: X(134), y: Y(36) + 3, 'font-size': 10, fill: '#009' }, g).textContent = 'load';
    el('text', { x: X(124), y: Y(142) - 4, 'font-size': 10, fill: '#009' }, g).textContent = 'garden';
    FLOWERS.forEach(f => {
      const [x0, y0, x1, y1] = flowerRect(f), cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
      const off = { rear: [0, -FIELDSIZE.flowerDepth / 2 - 3], audience: [0, FIELDSIZE.flowerDepth / 2 + 2], red: [FIELDSIZE.flowerDepth / 2 + 6, 0], blue: [-FIELDSIZE.flowerDepth / 2 - 6, 0] }[f.wall];
      el('text', { x: X(cx + off[0]), y: Y(cy + off[1]) + 4, 'text-anchor': 'middle', 'font-size': 10 }, g).textContent = 'flower';
    });
  }

  function drawRobot(p, g, opts) {
    const r = robotPolys(p, !!p.arm);
    if (r.arm) poly(r.arm, { fill: '#e2367a', 'fill-opacity': Math.min(1, opts.opacity + 0.3), stroke: '#900' }, g);
    poly(r.body, { fill: opts.fill, 'fill-opacity': opts.opacity, stroke: opts.stroke, 'stroke-width': 1.5 }, g);
    poly(r.ext, { fill: opts.stroke, 'fill-opacity': opts.opacity }, g);
    poly(r.nose, { fill: '#000', 'fill-opacity': Math.min(1, opts.opacity + 0.3) }, g);
  }

  function render() {
    svg.innerHTML = '';
    drawStatic(el('g', {}));
    const sim = simulate(state.start, state.steps);
    const gRobots = el('g', {}), gPath = el('g', {}), gDots = el('g', {});
    drawRobot(state.start, gRobots, { fill: '#ff0', opacity: 0.8, stroke: '#860' });
    const view = (document.querySelector('input[name=view]:checked') || {}).value || 'all';
    const shown = i => view === 'all' || selected < 0 || (view === 'upto' ? i <= selected : i === selected);
    const order = sim.map((r, i) => i).filter(shown);
    if (selected >= 0 && order.includes(selected)) { order.splice(order.indexOf(selected), 1); order.push(selected); }   // selected on top
    order.forEach(i => {
      const r = sim[i];
      const st = state.steps[i];
      const prev = r.from;
      const isElse = r.branch === 'else';
      const moved = Math.hypot(r.pose.x - prev.x, r.pose.y - prev.y) > 0.01 || Math.abs(r.pose.h - prev.h) > 0.01 || !!r.pose.arm !== !!prev.arm;
      if (moved) {
        el('line', { x1: X(prev.x), y1: Y(prev.y), x2: X(r.pose.x), y2: Y(r.pose.y), stroke: r.msg.length ? '#c00' : isElse ? '#e80' : '#06c',
          'stroke-width': 2, 'stroke-dasharray': isElse ? '6 4' : 'none' }, gPath);
        drawRobot(r.pose, gRobots, { fill: i === selected ? '#fc0' : isElse ? '#fc9' : '#9cf', opacity: i === selected ? 0.75 : 0.35, stroke: r.msg.length ? '#c00' : isElse ? '#a50' : '#036' });
        if (st.kind === 'turn') el('circle', { cx: X(r.pose.x), cy: Y(r.pose.y), r: Math.hypot(ROBOT.length / 2, ROBOT.width / 2) * S, fill: 'none', stroke: '#c60', 'stroke-dasharray': '3 3' }, gPath);
      }
      if (st.kind === 'drive') {
        const d = el('circle', { cx: X(st.x), cy: Y(st.y), r: 9, fill: i === selected ? '#fc0' : isElse ? '#e80' : '#06c', stroke: '#fff', 'stroke-width': 2, style: 'cursor:move' }, gDots);
        d.addEventListener('mousedown', ev => { ev.stopPropagation(); drag = { type: 'step', i }; selected = i; });
        el('text', { x: X(st.x), y: Y(st.y) + 4, 'text-anchor': 'middle', 'font-size': 11, fill: '#fff', 'pointer-events': 'none' }, gDots).textContent = i + 1;
      }
    });
    const sd = el('circle', { cx: X(state.start.x), cy: Y(state.start.y), r: 8, fill: '#860', stroke: '#fff', 'stroke-width': 2, style: 'cursor:move' }, gDots);
    sd.addEventListener('mousedown', ev => { ev.stopPropagation(); drag = { type: 'start' }; });
    renderTable(sim);
    document.getElementById('sx').value = r1(state.start.x);
    document.getElementById('sy').value = r1(state.start.y);
    document.getElementById('sh').value = r1(state.start.h);
    save();
  }

  function renderTable(sim) {
    const tb = document.querySelector('#steps tbody');
    tb.innerHTML = '';
    const total = sim.total || 0;
    const dep = depths(state.steps);
    state.steps.forEach((st, i) => {
      const tr = document.createElement('tr');
      if (i === selected) tr.className = 'sel';
      if (sim[i].msg.length) tr.className += ' warn';
      if (sim[i].branch === 'else' && i !== selected) tr.style.background = '#fff0e0';
      const k = KINDS[st.kind];
      const block = ['ifCell', 'else', 'endif'].includes(st.kind);
      const vals = (k.fields || []).map(([key, name]) =>
        `${name} <input type="number" step="0.5" data-i="${i}" data-k="${key}" value="${st[key]}">`).join(' ');
      tr.innerHTML = `<td>${i + 1}</td><td style="padding-left:${4 + dep[i] * 18}px;${block ? 'font-weight:bold' : ''}">${k.name}${st.kind === 'drive' ? ' (heading ' + r1(st.h) + ')' : ''}</td>
        <td>${vals}<div class="msg">${sim[i].msg.join('; ')}</div><div class="hint">${sim[i].note.join('; ')}</div></td>
        <td><input class="lbl" data-i="${i}" data-k="label" value="${(st.label || '').replace(/"/g, '&quot;')}">
          ${PARALLEL_OK.includes(st.kind) && i > 0 ? `<label class="hint"><input type="checkbox" data-i="${i}" data-k="parallel" ${st.parallel ? 'checked' : ''}> with ${i}</label>` : ''}</td>
        <td>${sim[i].est.toFixed(1)}</td>
        <td><button data-up="${i}">&uarr;</button><button data-down="${i}">&darr;</button><button data-del="${i}">x</button></td>`;
      tr.addEventListener('click', ev => { if (ev.target.tagName === 'TD') { selected = i; render(); } });
      tb.appendChild(tr);
    });
    const t = document.getElementById('total');
    t.innerHTML = `Estimated time: <b>${total.toFixed(1)} s</b> (waits at their full timeout, the longer of each IF / ELSE) of 28 s` +
      (total > 28 ? ' <span class="bad">over the AUTO limit, the robot stops wherever it is at 28 s</span>' : '');
  }

  function headingAt(i) {
    if (i < 0) return state.start.h;
    return simulate(state.start, state.steps)[i].pose.h;
  }

  function insert(step) {
    const at = selected >= 0 ? selected + 1 : state.steps.length;
    state.steps.splice(at, 0, step);
    selected = at;
    render();
  }

  svg.addEventListener('mousedown', ev => {
    if (!driveMode) return;
    const pt = fromPx(ev.offsetX, ev.offsetY);
    if (pt.x < 0 || pt.y < 0 || pt.x > FIELD || pt.y > FIELD) return;
    const at = selected >= 0 ? selected : state.steps.length - 1;
    insert({ kind: 'drive', x: r1(pt.x), y: r1(pt.y), h: headingAt(at), timeout: 4, label: '' });
    drag = { type: 'step', i: selected };
  });
  svg.addEventListener('mousemove', ev => {
    const pt = fromPx(ev.offsetX, ev.offsetY);
    const col = 'ABCDEF'[Math.floor(pt.x / 24)] || '?', row = Math.floor(pt.y / 24) + 1;
    document.getElementById('readout').textContent =
      `x ${pt.x.toFixed(1)} in   y ${pt.y.toFixed(1)} in   tile ${col}${row}`;
    if (!drag) return;
    if (drag.type === 'start') { state.start.x = r1(pt.x); state.start.y = r1(pt.y); }
    else { state.steps[drag.i].x = r1(pt.x); state.steps[drag.i].y = r1(pt.y); }
    render();
  });
  window.addEventListener('mouseup', () => { drag = null; });

  document.getElementById('mDrive').addEventListener('click', e => {
    driveMode = !driveMode; e.target.classList.toggle('on', driveMode);
  });
  document.querySelectorAll('[data-add]').forEach(b => b.addEventListener('click', () => {
    const kind = b.dataset.add;
    insert({ kind, ...(DEFAULTS[kind] || {}), label: '' });
  }));
  document.querySelectorAll('[data-start]').forEach(b => b.addEventListener('click', () => {
    state.start = STARTS[b.dataset.start](); render();
  }));
  ['sx', 'sy', 'sh'].forEach((id, n) => document.getElementById(id).addEventListener('change', e => {
    state.start[['x', 'y', 'h'][n]] = parseFloat(e.target.value) || 0; render();
  }));
  document.querySelector('#steps').addEventListener('change', e => {
    const i = +e.target.dataset.i, k = e.target.dataset.k;
    if (isNaN(i)) return;
    state.steps[i][k] = k === 'label' ? e.target.value : k === 'parallel' ? e.target.checked : (parseFloat(e.target.value) || 0);
    render();
  });
  document.querySelector('#steps').addEventListener('click', e => {
    const d = e.target.dataset;
    if (d.del !== undefined) { state.steps.splice(+d.del, 1); selected = -1; }
    else if (d.up !== undefined && +d.up > 0) { const i = +d.up; [state.steps[i - 1], state.steps[i]] = [state.steps[i], state.steps[i - 1]]; selected = i - 1; }
    else if (d.down !== undefined && +d.down < state.steps.length - 1) { const i = +d.down; [state.steps[i + 1], state.steps[i]] = [state.steps[i], state.steps[i + 1]]; selected = i + 1; }
    else return;
    fixHeadings(); render();
  });
  // A drive keeps the heading the robot has when it starts, so recompute after reordering.
  function fixHeadings() {
    const sim = simulate(state.start, state.steps);
    state.steps.forEach((st, i) => { if (st.kind === 'drive') st.h = sim[i].from.h; });
  }
  // ---------------------------------------------------------------- scenarios (saved plans)
  // Opened through the planner server (node doc/auto_planner/serve.js), the page can list the plans that are in the
  // robot code and save straight into it. Opened as a plain file, it can only download the files.
  function planText() { return JSON.stringify({ name: state.name, start: state.start, steps: state.steps, robot: state.robot, field: state.field }); }
  function isDirty() { return savedJson !== null && (savedJson === '' ? state.steps.length > 0 : planText() !== savedJson); }
  function status(t, bad) { const e = document.getElementById('status'); e.textContent = t; e.style.color = bad ? '#c00' : '#060'; }

  function showPlanList() {
    const sel = document.getElementById('plans');
    if (!SERVER) {
      sel.innerHTML = '<option>(start the planner server to see saved plans)</option>';
      sel.disabled = true;
      document.getElementById('savePlan').disabled = true;
      return;
    }
    const cur = className(state.name);
    const esc = t => String(t).replace(/&/g, '&amp;').replace(/</g, '&lt;');
    const opts = savedPlans.map(p => `<option value="${p.id}" ${p.id === cur ? 'selected' : ''}>${esc(p.name)}${p.id === cur && isDirty() ? ' *' : ''}</option>`);
    if (!savedPlans.some(p => p.id === cur)) opts.unshift(`<option value="" selected>${esc(state.name || 'unnamed')} (not saved yet)</option>`);
    sel.innerHTML = opts.join('');
  }

  async function refreshPlans() {
    if (!SERVER) { showPlanList(); return; }
    try {
      if (!javaOpts) {
        javaOpts = await (await fetch('api/config')).json();
        document.getElementById('jpkgRow').style.display = 'none';
        document.getElementById('saveWhere').textContent = 'saves into ' + javaOpts.codeDir + ' (' + javaOpts.style + ')';
      }
      savedPlans = await (await fetch('api/plans')).json();
      showPlanList();
    } catch (e) { status('could not reach the planner server: ' + e.message, true); }
  }

  /** Make {@code p} the plan on the page. {@code json} = what counts as "saved" ('' = nothing saved yet). */
  function usePlan(p, json) {
    state = { ...p };
    state.name = state.name || 'Plan';
    selected = -1;
    applyRobot(); applyField();
    document.getElementById('pname').value = state.name;
    render();
    savedJson = json === undefined ? planText() : json;
    showPlanList();
  }

  document.getElementById('plans').addEventListener('change', e => {
    const p = savedPlans.find(q => q.id === e.target.value);
    if (!p) return;
    if (isDirty() && !confirm('"' + state.name + '" has changes that are not saved. Switch anyway and lose them?')) { showPlanList(); return; }
    usePlan(JSON.parse(JSON.stringify(p.plan)));
    status('loaded "' + p.name + '"');
  });
  document.getElementById('newPlan').addEventListener('click', () => {
    if (isDirty() && !confirm('"' + state.name + '" has changes that are not saved. Start a new plan anyway?')) return;
    const name = prompt('Name for the new plan (for example "Shoot First Garden"):', '');
    if (!name) return;
    usePlan({ name, start: { ...state.start }, steps: [], robot: state.robot, field: state.field }, '');
    status('new plan "' + name + '": add steps, then Save');
  });
  document.getElementById('copyPlan').addEventListener('click', () => {
    const name = prompt('Name for the copy:', state.name + ' copy');
    if (!name) return;
    usePlan({ ...JSON.parse(planText()), name }, '');
    status('copy "' + name + '" made: Save to put it in the robot code');
  });
  document.getElementById('savePlan').addEventListener('click', async () => {
    fixHeadings();
    state.name = document.getElementById('pname').value.trim() || 'Plan';
    const id = className(state.name);
    const other = savedPlans.find(p => p.id === id);
    let loadedId = null;
    try { loadedId = savedJson ? className(JSON.parse(savedJson).name) : null; } catch (e) { /* nothing loaded */ }
    if (other && loadedId !== id && !confirm('A saved plan "' + other.name + '" already uses these file names. Replace it?')) return;
    try {
      const r = await fetch('api/save', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: planText() });
      const j = await r.json();
      if (!r.ok) throw new Error(j.error || r.statusText);
      savedJson = planText();
      await refreshPlans();
      status('saved ' + j.files.join(', ') + '. Build and deploy to put it on the robot.');
    } catch (e) { status('not saved: ' + e.message, true); }
  });
  window.addEventListener('beforeunload', e => { if (isDirty()) { e.preventDefault(); e.returnValue = ''; } });

  document.getElementById('pname').value = state.name || 'Shoot Second';
  document.getElementById('pname').addEventListener('change', e => { state.name = e.target.value; save(); showPlanList(); });
  document.getElementById('exportJava').addEventListener('click', () => {
    fixHeadings();
    state.name = document.getElementById('pname').value;
    const opts = javaOpts || { pkg: document.getElementById('jpkg').value.trim() || 'org.firstinspires.ftc.teamcode', style: 'generic' };
    const files = toJava(state.name, state.start, state.steps, { robot: state.robot, field: state.field }, opts);
    const dir = 'TeamCode/src/main/java/' + opts.pkg.split('.').join('/') + '/';
    document.getElementById('out').value = Object.entries(files)
      .map(([f, txt]) => '// ===== FILE: ' + dir + f + ' =====\n' + txt).join('\n');
    const box = document.getElementById('downloads');
    box.innerHTML = 'Download: ';
    for (const [f, txt] of Object.entries(files)) {
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob([txt], { type: 'text/plain' }));
      a.download = f; a.textContent = f; a.style.marginRight = '10px';
      box.appendChild(a);
    }
  });
  document.getElementById('exportJson').addEventListener('click', () => { document.getElementById('out').value = JSON.stringify(state, null, 1); });
  document.getElementById('importJson').addEventListener('click', () => {
    let t = document.getElementById('out').value;
    const m = t.match(/PLAN TEXT[^\n]*\n([\s\S]*?)\n\*\//); if (m) t = m[1];
    try { usePlan(JSON.parse(t), ''); status('loaded from text: Save to put it in the robot code'); } catch (e) { alert('That is not plan text: ' + e.message); }
  });
  document.getElementById('clear').addEventListener('click', () => { if (confirm('Remove all steps?')) { state.steps = []; selected = -1; render(); } });
  document.querySelector('#steps').addEventListener('change', e => { if (e.target.dataset.k === 'deg') { fixHeadings(); render(); } });

  document.querySelectorAll('input[name=view]').forEach(r => r.addEventListener('change', render));
  const stepBy = d => {
    if (!state.steps.length) return;
    selected = selected < 0 ? (d > 0 ? 0 : state.steps.length - 1) : Math.max(0, Math.min(state.steps.length - 1, selected + d));
    render();
  };
  document.getElementById('prevStep').addEventListener('click', () => stepBy(-1));
  document.getElementById('nextStep').addEventListener('click', () => stepBy(1));
  window.addEventListener('keydown', e => {
    if (['INPUT', 'TEXTAREA'].includes((e.target.tagName || '').toUpperCase())) return;
    if (e.key === 'ArrowLeft') stepBy(-1);
    if (e.key === 'ArrowRight') stepBy(1);
  });

  render();
  refreshPlans().then(() => {
    // Opened fresh: compare the working copy against the saved plan of the same name, if there is one.
    const p = savedPlans.find(q => q.id === className(state.name));
    savedJson = p ? JSON.stringify({ name: p.plan.name, start: p.plan.start, steps: p.plan.steps, robot: state.robot, field: state.field }) : '';
    showPlanList();
  });
}
