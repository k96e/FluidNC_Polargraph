#!/usr/bin/env node
/*
  End-to-end test of the /polargraph page against the Linux simulator.

  Drives the page in a headless browser through the whole workflow: first-time
  setup, reference, grid calibration (operator alignment simulated against a
  "true" machine whose geometry differs from the config), solve, apply, save,
  check marks, and drawing jobs uploaded to the SD card: run to the end, paused,
  resumed and stopped.

    pio run -e linux_x86_64
    node tools/polargraph_ui/ui_sim_test.js [--quadratic] [--shots DIR] [--keep]

  Needs Node with the playwright package and its Chromium.  The simulator
  serves HTTP on port 80 of this machine, so nothing else may use that port.
*/
'use strict';
const { chromium } = require('playwright');
const { spawn } = require('child_process');
const fs = require('fs');
const os = require('os');
const path = require('path');

const REPO = path.resolve(__dirname, '..', '..');
const args = process.argv.slice(2);
const opt = (k) => { const i = args.indexOf(k); return i >= 0 ? args[i + 1] : null; };
const QUAD = args.includes('--quadratic');
const SHOTS = opt('--shots');
const KEEP = args.includes('--keep');
const PROGRAM = opt('--program') || path.join(REPO, '.pio/build/linux_x86_64/program');
const URL = 'http://127.0.0.1/polargraph';

// ---- The cord model (same as FluidNC/src/Kinematics/PolargraphModel.h) ----
const QS = 1e-6;
const c2a = (p, x, y) => { const c = Math.cos(p.th), s = Math.sin(p.th); return [p.ox + c * x - s * y, p.oy + s * x + c * y]; };
const a2c = (p, X, Y) => { const c = Math.cos(p.th), s = Math.sin(p.th), dx = X - p.ox, dy = Y - p.oy; return [c * dx + s * dy, -s * dx + c * dy]; };
const m2l = (p, i, m) => p.c[i] + p.a[i] * m + p.b[i] * QS * m * m;
const l2m = (p, i, L) => { const a = p.a[i], d = L - p.c[i]; return 2 * d / (a + Math.sqrt(a * a + 4 * p.b[i] * QS * d)); };
const inverse = (p, x, y) => { const [X, Y] = c2a(p, x, y); return [l2m(p, 0, Math.hypot(X, Y)), l2m(p, 1, Math.hypot(X - p.D, Y))]; };
const forward = (p, m0, m1) => {
  const L0 = m2l(p, 0, m0), L1 = m2l(p, 1, m1), X = (L0 * L0 - L1 * L1 + p.D * p.D) / (2 * p.D);
  return a2c(p, X, -Math.sqrt(Math.max(0, L0 * L0 - X * X)));
};
const fwParams = (info) => { const q = info.params; return { D: q.D, ox: q.ox, oy: q.oy, th: q.rot * Math.PI / 180, c: q.c, a: q.a, b: q.b }; };

// The physical machine.  Firmware motor position = physical spool position + off.
const TRUTH = { D: 1203.7, ox: 148.2, oy: -1012.5, th: 0.012, c: [650, 980], a: [1.0123, 0.9917], b: QUAD ? [60, -50] : [0, 0] };
const ROUGH = { D: 1250, ox: 140, oy: -1050, th: 0, c: [0, 0], a: [1, 1], b: [0, 0] };
const COLS = 3, ROWS = 3, PX = 300, PY = 250;
const REF = [0, (ROWS - 1) * PY];

let seed = 7;
const rnd = () => { seed = (seed * 1103515245 + 12345) % 2147483648; return seed / 2147483648; };
const gauss = (s) => s * Math.sqrt(-2 * Math.log(rnd() + 1e-12)) * Math.cos(2 * Math.PI * rnd());

const CONFIG = `name: Polargraph UI test
board: none
kinematics:
  Polargraph:
    anchor_distance_mm: ${ROUGH.D}
    origin_x_mm: ${ROUGH.ox}
    origin_y_mm: ${ROUGH.oy}
    grid_cols: ${COLS}
    grid_rows: ${ROWS}
    grid_pitch_x_mm: ${PX}
    grid_pitch_y_mm: ${PY}
    cal_feed_mm_per_min: 6000
axes:
  x:
    steps_per_mm: 80
    max_rate_mm_per_min: 12000
    acceleration_mm_per_sec2: 2000
    max_travel_mm: 2000
    motor0:
      standard_stepper:
        step_pin: gpio.2
        direction_pin: gpio.4
  y:
    steps_per_mm: 80
    max_rate_mm_per_min: 12000
    acceleration_mm_per_sec2: 2000
    max_travel_mm: 2000
    motor0:
      standard_stepper:
        step_pin: gpio.12
        direction_pin: gpio.13
  z:
    steps_per_mm: 100
    max_rate_mm_per_min: 3000
    acceleration_mm_per_sec2: 500
    max_travel_mm: 10
    motor0:
      standard_stepper:
        step_pin: gpio.14
        direction_pin: gpio.15
`;

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
let failures = 0;
function check(ok, what) { console.log(`  ${ok ? 'ok  ' : 'FAIL'} ${what}`); if (!ok) failures++; }

(async () => {
  const work = fs.mkdtempSync(path.join(os.tmpdir(), 'polargraph_ui_'));
  fs.mkdirSync(path.join(work, 'native_localfs'));
  fs.mkdirSync(path.join(work, 'native_sd'));
  fs.writeFileSync(path.join(work, 'native_localfs', 'config.yaml'), CONFIG);
  if (SHOTS) fs.mkdirSync(SHOTS, { recursive: true });
  console.log('work directory: ' + work);

  const simLog = fs.createWriteStream(path.join(work, 'sim.log'));
  const sim = spawn(PROGRAM, [], { cwd: work, stdio: ['pipe', 'pipe', 'pipe'] });
  sim.stdout.pipe(simLog); sim.stderr.pipe(simLog);
  await sleep(2500);

  const browser = await chromium.launch();
  const page = await browser.newPage({ viewport: { width: 1280, height: 860 } });
  const consoleErrors = [];
  page.on('console', (m) => { if (m.type() === 'error') consoleErrors.push(m.text()); });
  page.on('pageerror', (e) => consoleErrors.push(e.message));
  page.on('dialog', (d) => d.accept());
  const shot = async (name) => { if (SHOTS) await page.screenshot({ path: path.join(SHOTS, name + '.png') }); };

  const state = () => page.evaluate(() => ({ st: M.state, sub: M.sub, mpos: M.mpos, info: M.info, busy: !!link.cur || link.q.length > 0 }));
  async function waitFor(fn, what, timeout = 30000) {
    const t0 = Date.now();
    while (Date.now() - t0 < timeout) { if (await fn()) return true; await sleep(100); }
    throw new Error('timed out waiting for ' + what);
  }
  async function idle() {
    await sleep(400);
    await waitFor(async () => { const s = await state(); return s.st === 'Idle' && !s.busy; }, 'idle', 60000);
    await page.evaluate(() => refresh());
  }
  const info = async () => (await state()).info;
  let off = [0, 0];
  // $Cal/Ref renumbers the motors: keep the physical relation.
  async function clickRef(sel) {
    const before = (await info()).motors;
    await page.click(sel);
    await waitFor(async () => (await info()).referenced, 'referenced');
    const after = (await info()).motors;
    off = [off[0] + after[0] - before[0], off[1] + after[1] - before[1]];
  }
  // Where the pen physically is.
  async function penTruth() { const m = (await info()).motors; return forward(TRUTH, m[0] - off[0], m[1] - off[1]); }

  try {
    await page.goto(URL);
    await waitFor(async () => { const s = await state(); return s.info && s.mpos && s.st === 'Idle'; }, 'page connected');
    // Power-up: the firmware takes the pen to be at the reference point, as it is.
    const mb = inverse(ROUGH, ...REF), ub = inverse(TRUTH, ...REF);
    off = [mb[0] - ub[0], mb[1] - ub[1]];

    console.log('Power-up');
    check(/未定位/.test(await page.textContent('#banner')), 'banner says not referenced');
    check((await page.textContent('#refb')) === '未定位', 'header badge says not referenced');
    await shot('01_boot');

    console.log('Setup (first-time geometry from the page)');
    await page.click('.tabs button[data-tab=cal]');
    await page.fill('#sD', '1240');
    await page.fill('#sMargin', '15');
    await page.click('#bSetup');
    await waitFor(async () => Math.abs((await info()).params.D - 1240) < 1e-3, 'setup applied');
    let I = await info();
    check(!I.referenced && I.area[0] === -15 && I.area[3] === 515, 'setup applied: D 1240, margin 15, not referenced');
    check(Math.abs(I.params.oy - (-1050)) < 1e-3 && Math.abs(I.params.ox - 140) < 1e-3, 'top-left position kept (ox/oy unchanged)');
    await clickRef('#banner button[data-act=ref]');
    check((await page.textContent('#banner')).trim() === '', 'referenced: banner gone');
    const pt = await penTruth();
    check(Math.hypot(pt[0] - REF[0], pt[1] - REF[1]) < 0.01, 'pen still physically at the reference point');

    console.log('Calibration: record every grid point through the page');
    await page.click('#steps button[data-step="2"]');
    await page.click('#bCalStart');
    await waitFor(async () => (await info()).calibrating, 'calibrating');
    check(await page.isVisible('#jogHome-cal #jogBox'), 'jog pad moved into the calibration step');
    const N = COLS * ROWS;
    for (let k = 0; k < N; k++) {
      const target = await page.evaluate(() => W.target);
      if (k === 0) await page.click('#bGoto');  // later points: the page goes there after Record
      const g = await page.evaluate((n) => gridPt(n), target);
      await waitFor(async () => {
        const s = await state();
        return s.st === 'Idle' && !s.busy && s.mpos && Math.hypot(s.mpos[0] - g[0], s.mpos[1] - g[1]) < 0.05;
      }, 'arrival at point #' + (target + 1));
      if (k === 0) {  // fine jog: 0.1 mm right then back
        await page.click('#stepChips button[data-st="0.1"]');
        await page.click('#jogBox button[data-j="1,0"]'); await idle();
        const s1 = await state();
        check(Math.abs(s1.mpos[0] - g[0] - 0.1) < 0.01, 'fine jog moved 0.1 mm');
        await page.click('#jogBox button[data-j="-1,0"]'); await idle();
      }
      // The operator lines the pen up with the mark (within ~0.2 mm).
      const aim = [g[0] + gauss(0.2), g[1] + gauss(0.2)];
      const ut = inverse(TRUTH, ...aim);
      const mt = [ut[0] + off[0], ut[1] + off[1]];
      const xy = forward(fwParams(await info()), ...mt);
      await page.evaluate(([x, y]) => moveTo(x, y), xy);
      await idle();
      const before = (await info()).points.length;
      await page.click('#bRecord');
      await waitFor(async () => (await info()).points.length === before + 1, 'point recorded');
    }
    I = await info();
    check(I.points.length === N, `all ${N} points recorded`);
    check((await page.textContent('#recCount')) === `${N}/${N}`, 'page shows the count');
    await idle();
    await shot('02_recorded');

    console.log('Solve');
    await page.click('#bToSolve');
    await page.click('#bSolve');
    await waitFor(async () => !!(await info()).result, 'solve result', 60000);
    I = await info();
    const r = I.result;
    console.log(`  RMS ${r.rms.toFixed(3)} mm, ${r.n_params} parameters, max ${r.max.toFixed(3)} at #${r.worst}`);
    check(r.accepted && r.rms < 0.4, 'accepted with RMS < 0.4 mm');
    check(QUAD ? r.n_params === 10 : r.n_params === 8, `${QUAD ? 10 : 8}-parameter model`);
    const out = await page.textContent('#solveOut');
    check(/通过验收/.test(out), 'page shows the verdict');
    check((await page.$$('#solveOut tbody tr')).length === N, 'residual table has a row per point');
    check((await page.$$('#lyRes line')).length === N, 'residual arrows drawn on the canvas');
    await shot('03_solved');

    console.log('Apply, accuracy, save');
    await page.click('#bApply');
    await waitFor(async () => { const i = await info(); return !i.calibrating && i.referenced; }, 'applied');
    check(await page.isVisible('[data-s="4"]'), 'wizard moved to the save step');
    let worst = 0;
    for (const [x, y] of [[0, 0], [600, 0], [300, 250], [0, 500], [600, 500], [150, 375], [450, 125]]) {
      await page.evaluate(([x, y]) => cmds([`G90G1X${x}Y${y}F8000`, 'G4P0']), [x, y]);
      await idle();
      const p = await penTruth();
      worst = Math.max(worst, Math.hypot(p[0] - x, p[1] - y));
    }
    console.log(`  worst pen error after calibration: ${worst.toFixed(3)} mm`);
    check(worst < 0.8, 'pen accuracy over the area < 0.8 mm');
    await page.click('#bSave');
    await waitFor(async () => fs.existsSync(path.join(work, 'native_localfs', 'config.yaml.bak')), 'config saved');
    await sleep(300);
    const cfg = fs.readFileSync(path.join(work, 'native_localfs', 'config.yaml'), 'utf8');
    check(cfg.includes('anchor_distance_mm: ' + I.result.params.D.toFixed(3).slice(0, -1)) || /anchor_distance_mm: 120[0-9]\./.test(cfg), 'config has the fitted anchor distance');
    check(/work_margin_mm: 15/.test(cfg), 'config has the margin set from the page');

    console.log('Check marks');
    await page.click('#bCross');
    await page.waitForFunction(() => /十字已全部下发/.test(document.querySelector('#toast').textContent), null, { timeout: 120000 });
    await idle();
    const p2 = await penTruth();
    check(Math.hypot(p2[0] - REF[0], p2[1] - REF[1]) < 0.8, 'ends back at the reference point');

    console.log('Drawing job');
    await page.click('.tabs button[data-tab=draw]');
    const job = path.join(work, 'square.gcode');
    let g = 'G21 G90\nG0 Z0\nG0 X100 Y100\nG0 Z-5\nG1 X400 Y100 F1500\nG3 X400 Y300 I0 J100\nG1 X100 Y300\n';
    for (let i = 0; i < 30; i++) g += `G1 X${100 + (i % 2) * 5} Y${300 - i * 6}\n`;
    g += 'G1 X100 Y100\nG0 Z0\n';
    fs.writeFileSync(job, g);
    await page.setInputFiles('#file', job);
    await waitFor(async () => /完全在工作区内/.test(await page.textContent('#jobInfo')), 'job fits');
    check(/X 100\.0…500\.0，Y 100\.0…300\.0/.test(await page.textContent('#jobInfo')), 'job extent includes the arc (X up to 500)');
    await shot('04_job');
    await page.click('#bUpRun');
    // The simulated steppers finish a move at once, so a job of plain moves
    // is over within a report or two: wait for the end, not for Run.
    await page.waitForFunction(() => /绘图完成：square\.gcode/.test(document.querySelector('#toast').textContent), null, { timeout: 60000 });
    const up = path.join(work, 'native_sd', 'square.gcode');
    check(fs.existsSync(up) && fs.readFileSync(up, 'utf8') === g, 'file uploaded to the SD card intact');
    await idle();
    let s = await state();
    check(Math.hypot(s.mpos[0] - 100, s.mpos[1] - 100) < 0.05, 'job ran to its last move');
    check(!(await page.isVisible('#runBox')), 'progress box gone after the job');

    console.log('Job control: progress, pause, resume, stop');
    // Dwells take real time in the simulator too, and a status report during
    // a dwell reads Idle with the SD field: the page must still treat the
    // job as running.
    let slow = 'G21 G90\nG0 Z0\nG0 X150 Y150\nG0 Z-5\n';
    for (let i = 0; i < 25; i++) slow += `G1 X${150 + i * 10} Y${150 + (i % 2) * 20} F1500\nG4 P0.4\n`;
    slow += 'G0 Z0\n';
    const slowFile = path.join(work, 'slow.gcode');
    fs.writeFileSync(slowFile, slow);
    await page.setInputFiles('#file', slowFile);
    await waitFor(async () => /完全在工作区内/.test(await page.textContent('#jobInfo')), 'slow job fits');
    await page.click('#bUpRun');
    await waitFor(async () => await page.isVisible('#runBox'), 'progress shown', 10000);
    await waitFor(async () => parseFloat((await page.textContent('#runTxt')).split(/\s+/)[1]) > 5, 'progress moving', 10000);
    check(/^slow\.gcode\s+[\d.]+%/.test((await page.textContent('#runTxt')).trim()), 'progress names the file and percentage');
    check(await page.isDisabled('#bUpRun') && await page.isDisabled('#jogBox button[data-j="1,0"]'), 'upload and jog locked while the job runs');
    check(/绘图中|运行/.test(await page.textContent('#st')), 'header does not read idle during the job');
    check(/slow\.gcode/.test(await page.textContent('#files')), 'file list shows the new file while it runs');
    await shot('05_running');
    await page.click('#bRunHold');
    await waitFor(async () => (await state()).st === 'Hold', 'paused', 10000);
    const pct0 = parseFloat((await page.textContent('#runTxt')).split(/\s+/)[1]);
    await sleep(1500);
    check(parseFloat((await page.textContent('#runTxt')).split(/\s+/)[1]) === pct0 && /已暂停/.test(await page.textContent('#runTxt')), 'pause holds the job');
    await page.click('#bRunResume');
    await waitFor(async () => parseFloat((await page.textContent('#runTxt')).split(/\s+/)[1]) > pct0, 'resumed', 10000);
    check(true, 'resume continues the job');
    await page.click('#bRunStop');
    await page.waitForFunction(() => /已停止：slow\.gcode/.test(document.querySelector('#toast').textContent), null, { timeout: 20000 });
    await idle();
    I = await info();
    check(I.referenced, 'still referenced after the stop');
    s = await state();
    const p3 = await penTruth();
    check(Math.hypot(p3[0] - s.mpos[0], p3[1] - s.mpos[1]) < 0.8, 'reported position still matches the pen');
    check(s.mpos[0] < 150 + 24 * 10 - 1, 'stopped before the end of the job');
    check(Math.abs(s.mpos[2]) < 1e-3, 'pen lifted after the stop');
    check(!(await page.isVisible('#runBox')), 'progress box gone after the stop');

    console.log('Run again from the file list');
    await page.click('#bList');
    await page.waitForSelector('#files button[data-run="square.gcode"]');
    await page.click('#files button[data-run="square.gcode"]');
    await page.waitForFunction(() => /绘图完成：square\.gcode/.test(document.querySelector('#toast').textContent), null, { timeout: 60000 });
    check(true, 'file list runs a file');
    await idle();

    console.log('Out-of-area file');
    const bad = path.join(work, 'big.gcode');
    fs.writeFileSync(bad, 'G0 X0 Y0\nG1 X700 Y100 F3000\n');
    await page.setInputFiles('#file', bad);
    await waitFor(async () => /超出工作区/.test(await page.textContent('#jobInfo')), 'out-of-area warning');
    check(true, 'out-of-area file is flagged before upload');
    check(/第 2 行/.test(await page.textContent('#jobInfo')), 'first out-of-area line is named');

    // A work offset left in G54 (e.g. from zeroing in another sender) shifts
    // every file: the page shows it, checks the file with it, and clears it.
    console.log('Work offset');
    const small = path.join(work, 'small.gcode');
    fs.writeFileSync(small, 'G0 X10 Y10\nG1 X100 Y100 F3000\nG1 X100 Y120\nG0 X0 Y0\n');
    await page.setInputFiles('#file', small);
    await waitFor(async () => /完全在工作区内/.test(await page.textContent('#jobInfo')), 'small file fits');
    await page.evaluate(() => cmd('G10 L2 P1 X-0.002 Y399.997'));
    await waitFor(async () => /有工件坐标偏移/.test(await page.textContent('#jobInfo')), 'offset shown', 20000);
    const jt = await page.textContent('#jobInfo');
    check(/超出工作区/.test(jt) && /第 3 行/.test(jt), 'file is checked with the offset applied');
    await page.click('#bClrWco');
    await waitFor(async () => !/有工件坐标偏移/.test(await page.textContent('#jobInfo')), 'offset cleared from the page');
    check(/完全在工作区内/.test(await page.textContent('#jobInfo')), 'file fits after clearing the offset');
    const ngc = await page.evaluate(() => cmd('$#', { quiet: true, silent: true }));
    check(ngc.lines.some(l => /^\[G54:0\.000,0\.000,/.test(l)), 'G54 cleared on the controller');

    check(consoleErrors.length === 0, 'no console errors' + (consoleErrors.length ? ': ' + consoleErrors.join(' | ') : ''));
  } catch (e) {
    failures++;
    console.log('FAIL ' + e.message);
    await shot('99_failure');
  } finally {
    await browser.close();
    sim.kill();
    if (!KEEP && !failures) fs.rmSync(work, { recursive: true, force: true });
  }
  console.log(failures ? `${failures} FAILED (work directory ${work})` : 'ALL PASSED');
  process.exit(failures ? 1 : 0);
})();
