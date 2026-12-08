// PIVOT web debug page. Plain canvas, no chart libraries.
// CoP comes from the board (the only on-board calculation); sway area and
// sway speed are computed here over a rolling window.
(function () {
  'use strict';
  const HALF_SPAN_MM = 200;      // same placeholder as the board/server
  const TRAIL = 40;
  const WINDOW_MS = 10000;
  const CHI2_95 = 5.991;         // 2 dof, 95 %

  const $ = (id) => document.getElementById(id);
  const canvas = $('polar');
  const ctx = canvas.getContext('2d');
  const trail = [];
  const win = [];                // {t, x, y}

  function css(name) { return getComputedStyle(document.documentElement).getPropertyValue(name).trim(); }

  function drawPolar() {
    const w = canvas.width, h = canvas.height, cx = w / 2, cy = h / 2, r = w / 2 - 10;
    const s = r / HALF_SPAN_MM;
    ctx.clearRect(0, 0, w, h);
    ctx.strokeStyle = '#2f3742';
    ctx.lineWidth = 1;
    for (let k = 1; k <= 4; k++) { ctx.beginPath(); ctx.arc(cx, cy, (r * k) / 4, 0, 2 * Math.PI); ctx.stroke(); }
    ctx.beginPath(); ctx.moveTo(cx - r, cy); ctx.lineTo(cx + r, cy); ctx.moveTo(cx, cy - r); ctx.lineTo(cx, cy + r); ctx.stroke();
    ctx.fillStyle = css('--muted'); ctx.font = '11px system-ui';
    ctx.fillText('front', cx + 4, 14); ctx.fillText('back', cx + 4, h - 6);
    ctx.fillText('L', 4, cy - 4); ctx.fillText('R', w - 12, cy - 4);
    trail.forEach((p, i) => {
      const last = i === trail.length - 1;
      ctx.globalAlpha = last ? 1 : 0.15 + (0.6 * i) / trail.length;
      ctx.fillStyle = last ? css('--warn') : css('--accent');
      ctx.beginPath();
      ctx.arc(cx + p.x * s, cy - p.y * s, last ? 7 : 3, 0, 2 * Math.PI);
      ctx.fill();
    });
    ctx.globalAlpha = 1;
  }

  function swayMetrics() {
    if (win.length < 3) return null;
    let mx = 0, my = 0;
    win.forEach((p) => { mx += p.x; my += p.y; });
    mx /= win.length; my /= win.length;
    let sxx = 0, syy = 0, sxy = 0, path = 0;
    for (let i = 0; i < win.length; i++) {
      const dx = win[i].x - mx, dy = win[i].y - my;
      sxx += dx * dx; syy += dy * dy; sxy += dx * dy;
      if (i > 0) path += Math.hypot(win[i].x - win[i - 1].x, win[i].y - win[i - 1].y);
    }
    const n = win.length - 1;
    sxx /= n; syy /= n; sxy /= n;
    const det = Math.max(0, sxx * syy - sxy * sxy);
    const areaMm2 = Math.PI * CHI2_95 * Math.sqrt(det);
    const dtS = (win[win.length - 1].t - win[0].t) / 1000;
    return { areaCm2: areaMm2 / 100, speed: dtS > 0 ? path / dtS : 0 };
  }

  function row(k, v) { return '<tr><td>' + k + '</td><td>' + v + '</td></tr>'; }

  // ---- strip charts (last CHART_MS, plain canvas). series: {label, color, dash, fixed:[lo,hi]}
  const CHART_MS = 10000;
  function Chart(id, legendId, series, opts) {
    const cv = $(id), c = cv.getContext('2d'), pts = [];
    opts = opts || {};
    if (legendId) {
      $(legendId).innerHTML = series.map((sr) =>
        '<span><i class="' + (sr.dash ? 'dash' : '') + '" style="background:' + sr.color + ';color:' + sr.color + '"></i>' + sr.label + '</span>').join('');
    }
    function push(t, vals) {
      pts.push({ t: t, v: vals });
      while (pts.length && t - pts[0].t > CHART_MS) pts.shift();
    }
    function draw() {
      const dpr = window.devicePixelRatio || 1;
      const w = Math.round(cv.clientWidth * dpr), h = Math.round(cv.clientHeight * dpr);
      if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
      c.clearRect(0, 0, w, h);
      if (!w || !h) return;
      let lo = Infinity, hi = -Infinity;
      if (opts.fixed) { lo = opts.fixed[0]; hi = opts.fixed[1]; } else {
        pts.forEach((p) => p.v.forEach((v) => { if (v !== null) { lo = Math.min(lo, v); hi = Math.max(hi, v); } }));
        if (!isFinite(lo)) { lo = -1; hi = 1; }
        const span = Math.max(hi - lo, opts.minSpan || 1), mid = (hi + lo) / 2;
        lo = mid - span * 0.6; hi = mid + span * 0.6;
      }
      const padL = 44 * dpr, padR = 6 * dpr, padT = 6 * dpr, padB = 6 * dpr;
      const X = (t) => padL + (w - padL - padR) * (1 - (pts[pts.length - 1].t - t) / CHART_MS);
      const Y = (v) => padT + (h - padT - padB) * (1 - (v - lo) / (hi - lo));
      c.font = (11 * dpr) + 'px system-ui'; c.fillStyle = css('--muted'); c.strokeStyle = '#262c35'; c.lineWidth = dpr;
      for (let k = 0; k <= 4; k++) {
        const v = lo + ((hi - lo) * k) / 4, y = Y(v);
        c.beginPath(); c.moveTo(padL, y); c.lineTo(w - padR, y); c.stroke();
        c.fillText(v.toFixed(Math.abs(hi - lo) < 4 ? 2 : 1), 2 * dpr, y + 4 * dpr);
      }
      if (lo < 0 && hi > 0) { c.strokeStyle = '#3a4350'; c.beginPath(); c.moveTo(padL, Y(0)); c.lineTo(w - padR, Y(0)); c.stroke(); }
      if (pts.length < 2) return;
      series.forEach((sr, i) => {
        c.strokeStyle = sr.color; c.lineWidth = 1.6 * dpr; c.setLineDash(sr.dash ? [5 * dpr, 4 * dpr] : []);
        c.beginPath(); let on = false;
        pts.forEach((p) => {
          const v = p.v[i];
          if (v === null || v === undefined) { on = false; return; }
          const x = X(p.t), y = Y(Math.min(hi, Math.max(lo, v)));
          if (on) c.lineTo(x, y); else c.moveTo(x, y);
          on = true;
        });
        c.stroke();
      });
      c.setLineDash([]);
      if (opts.title) { c.fillStyle = css('--text'); c.fillText(opts.title, padL + 6 * dpr, padT + 12 * dpr); }
    }
    return { push: push, draw: draw };
  }
  const COL = { a: '#4fb3ff', b: '#ffb347', c: '#5cd67a', d: '#c39bff', mute: '#8b95a3' };
  const chAhrs = Chart('c_ahrs', 'lg_ahrs', [
    { label: 'roll', color: COL.a }, { label: 'pitch', color: COL.b },
    { label: 'true roll (sim)', color: COL.a, dash: true }, { label: 'true pitch (sim)', color: COL.b, dash: true }], { minSpan: 1 });
  const ADRC_SERIES = [{ label: 'setpoint r', color: COL.mute, dash: true }, { label: 'measured y', color: COL.a },
    { label: 'ESO x1', color: COL.c }];
  const chRoll = Chart('c_roll', 'lg_adrc', ADRC_SERIES, { minSpan: 1, title: 'roll °' });
  const chPitch = Chart('c_pitch', null, ADRC_SERIES, { minSpan: 1, title: 'pitch °' });
  const chU = Chart('c_u', 'lg_u', [{ label: 'u roll', color: COL.a }, { label: 'u pitch', color: COL.b }],
    { fixed: [-1, 1], title: 'command u' });

  const deg = (v) => v.toFixed(2) + '°';
  function renderControl(d, now) {
    const a = d.ahrs, r = d.adrc, sm = d.sim;
    if (a) {
      for (let i = 0; i < 3; i++) { $('a_e' + i).textContent = deg(a.e[i]); $('a_w' + i).textContent = a.w[i].toFixed(2) + '°/s'; }
      chAhrs.push(now, [a.e[0], a.e[1], sm ? sm.tilt[0] : null, sm ? sm.tilt[1] : null]);
    }
    if (r) {
      const en = !!r.en;
      $('adrc_en').textContent = en ? 'running' : 'idle'; $('adrc_en').className = 'tag ' + (en ? 'on' : 'off');
      for (let i = 0; i < 2; i++) {
        $('d_r' + i).textContent = en ? deg(r.r[i]) : '-';
        $('d_y' + i).textContent = deg(r.y[i]);
        $('d_x1' + i).textContent = en ? deg(r.x1[i]) : '-';
        $('d_x2' + i).textContent = en ? r.x2[i].toFixed(2) + '°/s' : '-';
        $('d_u' + i).textContent = en ? r.u[i].toFixed(3) : '-';
      }
      chRoll.push(now, [en ? r.r[0] : null, r.y[0], en ? r.x1[0] : null]);
      chPitch.push(now, [en ? r.r[1] : null, r.y[1], en ? r.x1[1] : null]);
      chU.push(now, [r.u[0], r.u[1]]);
    }
    [chAhrs, chRoll, chPitch, chU].forEach((ch) => ch.draw());
    renderSim(sm);
  }

  // ---- simulator controls (env:sim). Inputs post to /api/sim; the push echoes the state.
  let simTouched = 0, simTimer = null;
  function simPost(fields) {
    simTouched = performance.now();
    clearTimeout(simTimer);
    simTimer = setTimeout(() => {
      fetch('/api/sim', { method: 'POST', body: new URLSearchParams(fields) }).catch(() => {});
    }, 120);
  }
  function simFields() {
    return { person: $('s_person').checked ? 1 : 0, mass: $('s_mass').value, x: $('s_x').value, y: $('s_y').value,
      sway: $('s_sway').checked ? 1 : 0, rate: $('s_rate').value };
  }
  ['s_person', 's_mass', 's_sway', 's_x', 's_y', 's_rate'].forEach((id) => $(id).addEventListener('input', () => {
    $('o_x').textContent = $('s_x').value + ' mm'; $('o_y').textContent = $('s_y').value + ' mm';
    $('o_rate').textContent = $('s_rate').value + '°/s';
    simPost(simFields());
  }));
  $('estop').addEventListener('click', () => {
    const held = !$('estop').classList.contains('held');
    $('estop').classList.toggle('held', held);
    $('estop').textContent = held ? 'Release E-stop' : 'Press E-stop';
    simPost({ estop: held ? 1 : 0 });
  });
  function renderSim(sm) {
    $('simsec').hidden = !sm; $('simbadge').hidden = !sm; $('simlink').hidden = !sm;
    if (!sm) return;
    $('t_tilt').textContent = deg(sm.tilt[0]) + ' / ' + deg(sm.tilt[1]);
    $('t_act').textContent = sm.act[0].toFixed(3) + ' / ' + sm.act[1].toFixed(3);
    $('t_cop').textContent = sm.person ? sm.cop[0].toFixed(1) + ' / ' + sm.cop[1].toFixed(1) + ' mm' : 'nobody on the board';
    if (performance.now() - simTouched < 1500) return;   // don't fight the user's edits
    $('s_person').checked = !!sm.person; $('s_sway').checked = !!sm.sway;
    if (document.activeElement !== $('s_mass')) $('s_mass').value = sm.mass;
    $('s_x').value = sm.lean[0]; $('s_y').value = sm.lean[1];
    $('o_x').textContent = sm.lean[0] + ' mm'; $('o_y').textContent = sm.lean[1] + ' mm';
    $('s_rate').value = sm.aspd; $('o_rate').textContent = Math.round(sm.aspd) + '°/s';
    $('estop').classList.toggle('held', !!sm.estop);
    $('estop').textContent = sm.estop ? 'Release E-stop' : 'Press E-stop';
  }

  // ---- mode buttons (PIVOT_WEB_CONTROL). Commands go through the board's op
  // state machine; the result comes back in the push as cmd: [id, ok, reason].
  const REASONS = ['ok', 'not allowed in this state', 'bad arguments', 'unknown command', 'board busy',
    'not implemented', 'failed'];
  const LABELS = {};
  let opNow = '', pending = null, armTimer = null, lastResId = 0;
  const buttons = Array.from(document.querySelectorAll('#modes button'));
  buttons.forEach((b) => { LABELS[b.dataset.c] = b.textContent; });

  function say(t, cls) { $('cmdmsg').textContent = t; $('cmdmsg').className = cls || ''; }

  function updateButtons() {
    buttons.forEach((b) => {
      b.disabled = !!pending || !b.dataset.in.split(' ').includes(opNow);
    });
  }

  function disarm() {
    clearTimeout(armTimer); armTimer = null;
    const a = document.querySelector('#modes button.arm');
    if (a) { a.classList.remove('arm'); a.textContent = LABELS[a.dataset.c]; }
  }

  async function send(c) {
    pending = { c: c, id: 0 }; updateButtons();
    say(LABELS[c] + ': sending…');
    try {
      const r = await fetch('/api/cmd', { method: 'POST', body: new URLSearchParams({ c: c }) });
      if (!r.ok) throw new Error((await r.text()) || ('HTTP ' + r.status));
      pending.id = (await r.json()).id;
      setTimeout(() => {   // no result in 3 s: give the buttons back
        if (pending && pending.c === c) { pending = null; say(LABELS[c] + ': no answer from the board.', 'bad'); updateButtons(); }
      }, 3000);
    } catch (err) {
      pending = null; say(LABELS[c] + ': ' + err.message, 'bad'); updateButtons();
    }
  }

  buttons.forEach((b) => b.addEventListener('click', () => {
    const c = b.dataset.c;
    if (c === 'active' && !b.classList.contains('arm')) {   // actuators move: ask twice
      disarm(); b.classList.add('arm'); b.textContent = 'Confirm Active';
      say('Active mode drives the platform. Click again within 3 s to confirm.');
      armTimer = setTimeout(() => { disarm(); say(''); }, 3000);
      return;
    }
    disarm(); send(c);
  }));

  function controlFrom(d) {
    $('modes').hidden = !d.ctl; $('otalink').hidden = !d.ota;
    if (!d.ctl) return;
    opNow = d.op;
    const [id, ok, reason] = d.cmd || [0, 0, 0];
    if (id && id !== lastResId) {
      lastResId = id;
      if (pending && pending.id === id) {
        say(LABELS[pending.c] + (ok ? ': accepted, now ' + d.op + '.' : ': rejected (' + (REASONS[reason] || reason) + ').'), ok ? 'ok' : 'bad');
        pending = null;
      }
    }
    updateButtons();
  }

  // ---- hardware bring-up: jog, identification, IMU check, magnetometer calibration
  const JOG_STATES = ['IDLE', 'READY', 'FAULT', 'MAINTENANCE'];
  const ACT_FAULTS = ['', 'actuator 1 stalled (driven, encoder not moving)', 'actuator 2 stalled (driven, encoder not moving)', 'homing timed out'];
  let last = null, jogOk = false, jog = null;   // jog: {ch, dir, v, timer, start}
  const idRes = [null, null];
  const jogBtns = Array.from(document.querySelectorAll('.jog button'));

  function jogSpeed() { return Number($('jogspd').value) / 100; }
  function jogPost(ch, v) {
    return fetch('/api/jog', { method: 'POST', body: new URLSearchParams({ ch: ch + 1, v: v.toFixed(3) }) }).catch(() => {});
  }
  function startJog(ch, dir, btn) {
    if (!jogOk || jog || !last) return;
    const v = dir * jogSpeed();
    jog = { ch: ch, dir: dir, v: v, btn: btn,
      start: { c: last.act.c.slice(), roll: last.ahrs.e[0], pitch: last.ahrs.e[1] } };
    btn.classList.add('on');
    jogPost(ch, v);
    jog.timer = setInterval(() => jogPost(ch, v), 100);
  }
  function stopJog() {
    if (!jog) return;
    const j = jog; jog = null;
    clearInterval(j.timer); j.btn.classList.remove('on');
    jogPost(j.ch, 0);
    setTimeout(() => identify(j), 600);   // let the platform and the AHRS settle
  }
  jogBtns.forEach((b) => {
    const ch = Number(b.dataset.ch), dir = Number(b.dataset.dir);
    b.addEventListener('pointerdown', (e) => { e.preventDefault(); b.setPointerCapture(e.pointerId); startJog(ch, dir, b); });
    ['pointerup', 'pointercancel', 'lostpointercapture'].forEach((ev) => b.addEventListener(ev, stopJog));
    b.addEventListener('keydown', (e) => { if ((e.key === ' ' || e.key === 'Enter') && !e.repeat) { e.preventDefault(); startJog(ch, dir, b); } });
    b.addEventListener('keyup', (e) => { if (e.key === ' ' || e.key === 'Enter') stopJog(); });
    b.addEventListener('contextmenu', (e) => e.preventDefault());
  });
  window.addEventListener('blur', stopJog);
  document.addEventListener('visibilitychange', () => { if (document.hidden) stopJog(); });
  $('jogspd').addEventListener('input', () => { $('o_jogspd').textContent = $('jogspd').value + ' %'; renderJogV(); });
  function renderJogV() {
    if (last) $('o_jogv').textContent = '= ' + (jogSpeed() * last.act.cfg.cap).toFixed(1) + ' V of the ' + last.act.cfg.cap.toFixed(0) + ' V cap';
  }
  $('zero').addEventListener('click', () => {
    fetch('/api/zero', { method: 'POST' }).catch(() => {});
    $('jogmsg').textContent = 'Centre set: both positions are now 0 and the soft limits apply around here.';
    $('jogmsg').className = 'okc';
  });

  const sgn = (v) => (v > 0 ? 1 : v < 0 ? -1 : 0);
  // One jog -> which axis this actuator tilts, which way, encoder sign, counts per degree.
  function identify(j) {
    if (!last) return;
    const ch = j.ch, cfg = last.act.cfg;
    const dc = last.act.c[ch] - j.start.c[ch];
    const dr = last.ahrs.e[0] - j.start.roll, dp = last.ahrs.e[1] - j.start.pitch;
    const big = Math.max(Math.abs(dr), Math.abs(dp)), small = Math.min(Math.abs(dr), Math.abs(dp));
    let txt;
    if (Math.abs(dc) < 20 && big < 0.2) {
      txt = '<span class="bad">nothing moved</span> (' + dc + ' counts, ' + big.toFixed(2) + '°): check power, EN, wiring, or raise the speed';
      idRes[ch] = null;
    } else if (Math.abs(dc) < 20) {
      txt = '<span class="bad">tilted ' + big.toFixed(2) + '° but the encoder did not count</span>: check the encoder wiring / pull-ups';
      idRes[ch] = null;
    } else if (big < 0.2) {
      txt = '<span class="bad">encoder counted ' + dc + ' but the IMU saw no tilt</span>: hold longer, or check the IMU';
      idRes[ch] = null;
    } else {
      const axis = Math.abs(dr) >= Math.abs(dp) ? 'roll' : 'pitch';
      const da = axis === 'roll' ? dr : dp;
      const r = { axis: axis, dir: sgn(da) * j.dir, enc: cfg.es[ch] * sgn(dc * j.dir), cpd: Math.abs(dc / da) };
      idRes[ch] = r;
      const what = axis === 'roll' ? (r.dir > 0 ? 'right side down' : 'left side down') : (r.dir > 0 ? 'front up' : 'front down');
      txt = '<b>' + axis.toUpperCase() + '</b>: "+" tilts ' + what + '; ' + Math.round(r.cpd) + ' counts/°' +
        ' <span class="note">(' + dc + ' counts, roll ' + dr.toFixed(2) + '°, pitch ' + dp.toFixed(2) + '°)</span>';
      if (small > 0.4 * big) txt += ' <span class="warnc">both axes moved a lot: is the IMU square to the platform axes?</span>';
    }
    $('id' + ch).innerHTML = txt;
    renderCfg();
  }
  function renderCfg() {
    const a = idRes[0], b = idRes[1];
    if (!a && !b) { $('cfgbox').hidden = true; return; }
    $('cfgbox').hidden = false;
    if (!a || !b) { $('cfgnote').textContent = 'Test the other actuator too.'; $('cfgtext').textContent = ''; return; }
    if (a.axis === b.axis) {
      $('cfgnote').innerHTML = '<span class="bad">Both actuators seem to tilt ' + a.axis + '.</span> Repeat the tests with larger moves; if it persists, the IMU axes are probably wrong.';
      $('cfgtext').textContent = ''; return;
    }
    const rollCh = a.axis === 'roll' ? 1 : 2, R = rollCh === 1 ? a : b, P = rollCh === 1 ? b : a;
    const cfg = last.act.cfg, pm = (v) => (v > 0 ? '+1' : '-1');
    const same = cfg.rc === rollCh && cfg.rd === R.dir && cfg.pd === P.dir && cfg.es[0] === a.enc && cfg.es[1] === b.enc;
    $('cfgnote').innerHTML = same ? '<span class="okc">Matches the configuration in this firmware.</span> Counts per degree below are measured; copy them if they differ.'
      : '<span class="warnc">Differs from this firmware.</span> Paste into include/build_config.h (Axis mapping), rebuild and upload:';
    $('cfgtext').textContent =
      'constexpr uint8_t  ACT_ROLL_CHANNEL       = ' + rollCh + 'U;\n' +
      'constexpr int8_t   ACT_ROLL_DIR           = ' + pm(R.dir) + ';\n' +
      'constexpr int8_t   ACT_PITCH_DIR          = ' + pm(P.dir) + ';\n' +
      'constexpr int8_t   ACT_ENC_SIGN[2]        = {' + pm(a.enc) + ', ' + pm(b.enc) + '};\n' +
      'constexpr float    ACT_ROLL_COUNTS_PER_DEG  = ' + R.cpd.toFixed(1) + 'F;\n' +
      'constexpr float    ACT_PITCH_COUNTS_PER_DEG = ' + P.cpd.toFixed(1) + 'F;';
  }
  $('cfgcopy').addEventListener('click', () => { navigator.clipboard && navigator.clipboard.writeText($('cfgtext').textContent); });

  // Magnetometer: min/max of the raw chip-frame field -> hard iron + diagonal soft iron.
  let mag = null;
  $('magstart').addEventListener('click', () => {
    mag = { n: 0, lo: [Infinity, Infinity, Infinity], hi: [-Infinity, -Infinity, -Infinity] };
    $('magstart').disabled = true; $('magstop').disabled = false; $('magtext').hidden = true;
  });
  $('magstop').addEventListener('click', () => {
    $('magstart').disabled = false; $('magstop').disabled = true;
    if (!mag || mag.n < 50) { $('magstat').textContent = 'Too few samples: run it longer.'; mag = null; return; }
    const hard = [0, 1, 2].map((i) => (mag.hi[i] + mag.lo[i]) / 2);
    const rad = [0, 1, 2].map((i) => (mag.hi[i] - mag.lo[i]) / 2);
    const avg = (rad[0] + rad[1] + rad[2]) / 3;
    const soft = rad.map((r) => (r > 1 ? avg / r : 1));
    const weak = rad.some((r) => r < 15);
    $('magstat').innerHTML = mag.n + ' samples, field ≈ ' + avg.toFixed(1) + ' µT (about 50 expected)' +
      (weak ? ' <span class="warnc">one axis barely changed: turn it through more orientations</span>' : '');
    const f = (v) => v.toFixed(3) + 'F';
    $('magtext').hidden = false;
    $('magtext').textContent =
      'constexpr float    MAG_HARD_IRON[3]       = {' + hard.map((v) => v.toFixed(2) + 'F').join(', ') + '};\n' +
      'constexpr float    MAG_SOFT_IRON[3][3]    = {{' + f(soft[0]) + ', 0.0F, 0.0F}, {0.0F, ' + f(soft[1]) +
      ', 0.0F}, {0.0F, 0.0F, ' + f(soft[2]) + '}};\n#define IMU_USE_MAG 1   // (replace the default 0)';
    mag = null;
  });

  function renderHw(d) {
    last = d;
    const a = d.act, im = d.imu;
    $('hwsec').hidden = !a || !d.ctl; $('imusec').hidden = !im;
    if (a && d.ctl) {
      const cfg = a.cfg;
      jogOk = JOG_STATES.includes(d.op) && !a.hm;
      jogBtns.forEach((b) => { b.disabled = !jogOk; });
      $('zero').disabled = !JOG_STATES.includes(d.op);
      if (!jogOk && jog) stopJog();
      if (!jogOk) {
        $('jogmsg').textContent = a.hm ? 'Homing in progress: jog is off.' :
          'Jog works in IDLE, READY, FAULT and MAINTENANCE (now ' + d.op + '): press Stop first.';
        $('jogmsg').className = 'note';
      } else if ($('jogmsg').className !== 'okc') {
        $('jogmsg').textContent = 'Hold a button to move; release to stop. The board stops by itself if this page goes away.';
        $('jogmsg').className = 'note';
      }
      for (let ch = 0; ch < 2; ch++) {
        const isRoll = cfg.rc === ch + 1, dir = isRoll ? cfg.rd : cfg.pd;
        $('map' + ch).textContent = 'set as ' + (isRoll ? 'ROLL' : 'PITCH') + ', "+" = ' + (isRoll ? 'roll' : 'pitch') + (dir > 0 ? ' +' : ' −');
        const c = a.c[ch], atLim = a.h && Math.abs(c) >= cfg.lim;
        $('ac' + ch).innerHTML = c + ' counts = ' + (c * cfg.mmpc).toFixed(1) + ' mm from ' + (a.h ? 'centre' : 'power-up') +
          (atLim ? ' <span class="warnc">at the soft limit</span>' : '');
        const v = a.v[ch];
        $('av' + ch).textContent = v === 0 ? 'off' : (v > 0 ? '+' : '−') + Math.abs(v).toFixed(1) + ' V (' + (v > 0 ? 'RPWM' : 'LPWM') + ')';
      }
      const st = [];
      st.push(a.h ? '<span class="okc">homed</span>' : '<span class="warnc">not homed: soft limits off</span>');
      if (a.hm) st.push('<span class="warnc">homing</span>');
      if (a.f) st.push('<span class="bad">' + (ACT_FAULTS[a.f] || 'fault ' + a.f) + ': Clear fault</span>');
      if (!cfg.real) st.push('<span class="note">simulated</span>');
      $('actstate').innerHTML = st.join(' · ');
      $('hw_tilt').textContent = d.ahrs.e[0].toFixed(2) + '° / ' + d.ahrs.e[1].toFixed(2) + '°';
      renderJogV();
    }
    if (im) {
      for (let i = 0; i < 3; i++) {
        $('ia' + i).textContent = im.a[i].toFixed(2);
        $('ig' + i).textContent = (im.g[i] * 57.29578).toFixed(2);
        $('im' + i).textContent = im.m[i].toFixed(1);
      }
      $('imlbl').textContent = im.um ? 'mag µT' : 'mag µT (synthetic)';
      $('imutag').textContent = 'mount {' + im.mount.join(', ') + '}' + (im.um ? ', magnetometer on' : ', magnetometer off');
      const g = Math.hypot(im.a[0], im.a[1], im.a[2]);
      const flat = Math.abs(im.a[0]) < 1 && Math.abs(im.a[1]) < 1;
      $('imucheck').innerHTML = '|accel| = ' + g.toFixed(2) + ' m/s² ' + (Math.abs(g - 9.81) < 0.6 ? '<span class="okc">ok</span>' : '<span class="warnc">expected ≈ 9.81</span>') +
        (flat ? (im.a[2] > 0 ? ' · <span class="okc">z points down</span>' : ' · <span class="bad">z is negative while flat: chip Z sign is wrong</span>') : '');
      $('magsec').hidden = !im.mr;
      if (mag && im.mr) {
        mag.n++;
        for (let i = 0; i < 3; i++) { mag.lo[i] = Math.min(mag.lo[i], im.mr[i]); mag.hi[i] = Math.max(mag.hi[i], im.mr[i]); }
        $('magstat').textContent = mag.n + ' samples · span x ' + (mag.hi[0] - mag.lo[0]).toFixed(0) + ', y ' + (mag.hi[1] - mag.lo[1]).toFixed(0) +
          ', z ' + (mag.hi[2] - mag.lo[2]).toFixed(0) + ' µT (aim for about 100 each)';
      }
    }
  }

  function render(d) {
    $('op').textContent = d.op; $('cn').textContent = d.conn;
    controlFrom(d);
    renderHw(d);
    const now = performance.now();
    renderControl(d, now);
    if (d.cop.v) {
      trail.push({ x: d.cop.x, y: d.cop.y });
      if (trail.length > TRAIL) trail.shift();
      win.push({ t: now, x: d.cop.x, y: d.cop.y });
    } else {
      trail.length = 0;
    }
    while (win.length && now - win[0].t > WINDOW_MS) win.shift();
    drawPolar();
    const m = d.cop.v ? swayMetrics() : null;
    $('area').textContent = m ? m.areaCm2.toFixed(2) + ' cm²' : 'nobody on the board';
    $('speed').textContent = m ? m.speed.toFixed(1) + ' mm/s' : '-';
    $('cop').textContent = d.cop.v ? d.cop.x.toFixed(1) + ' / ' + d.cop.y.toFixed(1) + ' mm' : '-';

    const maxKg = Math.max(40, ...d.lc.map(Math.abs));
    d.lc.forEach((kg, i) => {
      $('b' + i).style.height = Math.max(2, (Math.abs(kg) / maxKg) * 120) + 'px';
      $('l' + i).textContent = ['FL', 'FR', 'BL', 'BR'][i] + ' ' + kg.toFixed(1);
    });

    $('tbl').innerHTML =
      row('roll / pitch', d.roll.toFixed(2) + '° / ' + d.pitch.toFixed(2) + '°') +
      row('raw counts', d.raw.join(', ')) +
      row('disruption %BW', d.off.map((v) => v.toFixed(2)).join(', ')) +
      row('Wi-Fi RSSI', d.rssi + ' dBm') +
      row('ring buffer', d.ring[0] + ' / ' + d.ring[1]) +
      row('last ACK', d.ack) +
      row('UDP packets/s', d.pps) +
      row('streaming / BLE', (d.stream ? 'yes' : 'no') + ' / ' + (d.ble ? 'on' : 'off')) +
      row('seq / flags / fault', d.seq + ' / 0x' + d.flags.toString(16) + ' / ' + d.fault) +
      row('loop µs last / max', d.loop.last + ' / ' + d.loop.max) +
      row('overruns / drops', d.loop.over + ' / ' + d.loop.drops);
  }

  function connect() {
    const ws = new WebSocket('ws://' + location.host + '/ws');
    ws.onopen = () => { $('conn').textContent = 'live'; $('conn').className = ''; };
    ws.onclose = () => { $('conn').textContent = 'socket closed'; $('conn').className = 'off'; setTimeout(connect, 1000); };
    ws.onmessage = (e) => { try { render(JSON.parse(e.data)); } catch (err) { /* ignore bad frame */ } };
  }
  drawPolar();
  connect();
})();
