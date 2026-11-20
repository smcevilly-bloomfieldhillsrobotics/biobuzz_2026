#!/usr/bin/env node
/*
 * BioBuzz Autonomous Planner server.
 *
 * Serves the planner page and lets it list and save the planned Autonomous OpModes straight into TeamCode, so there
 * is nothing to download and move by hand.
 *
 *   node doc/auto_planner/serve.js        then open http://127.0.0.1:8765
 *
 * Only this computer can reach it (it listens on 127.0.0.1). It never writes what the browser sends: it checks the
 * plan, makes the Java itself with the same code the page uses (planner.js), and only writes files named
 * BioBuzzPlan<Name>.java, BioBuzzAutoPlanRed<Name>.java, BioBuzzAutoPlanBlue<Name>.java and the helper classes
 * PlanStep.java, PlanActions.java and PlanRunner.java, in the folder set by planner.config.json.
 */
'use strict';

const http = require('http');
const fs = require('fs');
const path = require('path');
const PLANNER = require.resolve('./planner.js');
/** The planner code, read fresh every time, so changes to planner.js work without restarting this server. */
function planner() {
  delete require.cache[PLANNER];
  return require(PLANNER);
}

const HOST = '127.0.0.1';
const PORT = Number(process.env.PORT) || 8765;
const HERE = __dirname;
// Settings, from planner.config.json next to this file (optional) or the environment:
//   codeDir: the OpMode folder the Java goes in, relative to this folder or absolute (PLANNER_CODE_DIR)
//   style:   'generic' (PlanRunner + your TeamPlanActions) or 'biobuzz14790' (team 14790's engine) (PLANNER_STYLE)
let CONFIG = {};
try { CONFIG = JSON.parse(fs.readFileSync(path.join(HERE, 'planner.config.json'), 'utf8')); } catch (e) { /* none */ }
const CODE_DIR = path.resolve(HERE, process.env.PLANNER_CODE_DIR || CONFIG.codeDir || '../../TeamCode/src/main/java/org/firstinspires/ftc/teamcode');
const STYLE = process.env.PLANNER_STYLE || CONFIG.style || 'generic';
if (!fs.existsSync(CODE_DIR)) {
  console.error('The Java folder does not exist: ' + CODE_DIR + '\nSet codeDir in planner.config.json, or PLANNER_CODE_DIR (see README.md).');
  process.exit(1);
}
// The Java package is the folder's path after .../java/ (the usual Android Studio layout), or a "package" setting.
const PKG = CONFIG.package || (CODE_DIR.split(path.sep).join('/').match(/\/java\/(.+)$/) || [, ''])[1].split('/').join('.');
if (!/^[a-zA-Z_][\w]*(\.[a-zA-Z_][\w]*)*$/.test(PKG)) {
  console.error('Cannot work out the Java package from ' + CODE_DIR + ': set "package" in planner.config.json.');
  process.exit(1);
}
const STATIC = { '/': 'index.html', '/index.html': 'index.html', '/planner.js': 'planner.js', '/field.png': 'field.png' };
const TYPES = { '.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8', '.png': 'image/png' };
const PLAN_FILE = /^BioBuzzPlan([A-Za-z][A-Za-z0-9]*)\.java$/;
const WRITE_OK = /^(BioBuzz(Plan|AutoPlanRed|AutoPlanBlue)[A-Za-z][A-Za-z0-9]*|PlanStep|PlanActions|PlanRunner)\.java$/;
const MAX_BODY = 1024 * 1024;

function send(res, code, body, type) {
  res.writeHead(code, { 'Content-Type': type || 'application/json; charset=utf-8', 'Cache-Control': 'no-store' });
  res.end(typeof body === 'string' || Buffer.isBuffer(body) ? body : JSON.stringify(body));
}

/** The plans in the robot code: the plan text at the bottom of every BioBuzzPlan<Name>.java. */
function listPlans() {
  const out = [];
  for (const f of fs.readdirSync(CODE_DIR).sort()) {
    const m = f.match(PLAN_FILE);
    if (!m) continue;
    const src = fs.readFileSync(path.join(CODE_DIR, f), 'utf8');
    const t = src.match(/PLAN TEXT[^\n]*\n([\s\S]*?)\n\*\//);
    if (!t) continue;
    try {
      const plan = JSON.parse(t[1]);
      out.push({ id: m[1], name: plan.name || m[1], plan, file: f });
    } catch (e) {
      out.push({ id: m[1], name: m[1] + ' (plan text unreadable)', plan: null, file: f });
    }
  }
  return out.filter(p => p.plan);
}

const finite = v => typeof v === 'number' && Number.isFinite(v);

/** Checks a plan from the browser. Returns an error message, or '' when it is fine. */
function checkPlan(p, KINDS) {
  if (!p || typeof p !== 'object') return 'no plan';
  if (typeof p.name !== 'string' || !p.name.trim() || p.name.length > 60) return 'the plan needs a name (up to 60 letters)';
  if (!p.start || !['x', 'y', 'h'].every(k => finite(p.start[k]))) return 'the start pose is not three numbers';
  if (!Array.isArray(p.steps) || p.steps.length > 300) return 'the steps are missing or too many';
  for (let i = 0; i < p.steps.length; i++) {
    const st = p.steps[i];
    const kind = st && KINDS[st.kind];
    if (!kind) return 'step ' + (i + 1) + ' has an unknown kind';
    for (const [k] of kind.fields) if (!finite(st[k])) return 'step ' + (i + 1) + ': "' + k + '" is not a number';
    if (st.kind === 'drive' && !finite(st.h)) return 'step ' + (i + 1) + ': heading is not a number';
    if (st.label !== undefined && (typeof st.label !== 'string' || st.label.length > 80)) return 'step ' + (i + 1) + ': label too long';
  }
  return '';
}

function save(p) {
  const P = planner();
  const err = checkPlan(p, P.KINDS);
  if (err) return { code: 400, body: { error: err } };
  const extra = {};
  if (p.robot && typeof p.robot === 'object') extra.robot = p.robot;
  if (p.field && typeof p.field === 'object') extra.field = p.field;
  const files = P.toJava(p.name.trim(), p.start, p.steps, extra, { pkg: PKG, style: STYLE });
  for (const name of Object.keys(files)) {
    if (!WRITE_OK.test(name)) return { code: 400, body: { error: 'refusing to write ' + name } };
  }
  for (const [name, text] of Object.entries(files)) fs.writeFileSync(path.join(CODE_DIR, name), text);
  console.log(new Date().toLocaleTimeString() + ' saved ' + Object.keys(files).join(', '));
  return { code: 200, body: { ok: true, files: Object.keys(files) } };
}

const server = http.createServer((req, res) => {
  // Only answer pages from this server, so another web site in the browser cannot save plans.
  const okHosts = [HOST + ':' + PORT, 'localhost:' + PORT];
  if (!okHosts.includes(req.headers.host)) return send(res, 403, { error: 'wrong host' });
  const url = new URL(req.url, 'http://' + req.headers.host);

  if (req.method === 'GET' && STATIC[url.pathname]) {
    const f = path.join(HERE, STATIC[url.pathname]);
    return fs.readFile(f, (e, data) => e ? send(res, 404, { error: 'not found' }) : send(res, 200, data, TYPES[path.extname(f)]));
  }
  if (req.method === 'GET' && url.pathname === '/api/config') {
    return send(res, 200, { pkg: PKG, style: STYLE, codeDir: path.relative(path.resolve(HERE, '../..'), CODE_DIR) });
  }
  if (req.method === 'GET' && url.pathname === '/api/plans') {
    try { return send(res, 200, listPlans()); } catch (e) { return send(res, 500, { error: e.message }); }
  }
  if (req.method === 'POST' && url.pathname === '/api/save') {
    const origin = req.headers.origin;
    if (origin && !okHosts.some(h => origin === 'http://' + h)) return send(res, 403, { error: 'wrong origin' });
    if (!(req.headers['content-type'] || '').startsWith('application/json')) return send(res, 415, { error: 'send JSON' });
    let body = '', size = 0;
    req.on('data', c => { size += c.length; if (size > MAX_BODY) { req.destroy(); } else body += c; });
    req.on('end', () => {
      let plan;
      try { plan = JSON.parse(body); } catch (e) { return send(res, 400, { error: 'that is not plan text' }); }
      try { const r = save(plan); return send(res, r.code, r.body); } catch (e) { return send(res, 500, { error: e.message }); }
    });
    return;
  }
  send(res, 404, { error: 'not found' });
});

server.listen(PORT, HOST, () => {
  console.log('BioBuzz planner: open http://' + HOST + ':' + PORT);
  console.log('  saves into ' + CODE_DIR + '  (package ' + PKG + ', style ' + STYLE + ')');
  console.log('Press Ctrl+C to stop.');
});
