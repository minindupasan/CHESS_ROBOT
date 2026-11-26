/* CSE Chess - the admin panel. Every manual setting of the robot: source (sim / real), axes, gripper,
   motor settings, board calibration, vision, tests, game control and the raw serial console. */
(function () {
  'use strict';
  var React = window.React, C = window.CSEChess, A = window.CSEApp, h = A.h, M = A.M;
  var useState = React.useState, useEffect = React.useEffect, useRef = React.useRef;
  var AX = ['X', 'Y', 'Z'], AXL = ['x', 'y', 'z'];
  var SPM_DEFAULT = [50, 50, 400];  // X / Y at 1/8 microstep

  function num(v, d) { var n = Number(v); return isFinite(n) ? n : d; }
  function fmt(v, d) { return v == null || !isFinite(v) ? '–' : Number(v).toFixed(d == null ? 1 : d); }
  function useCal() {
    var st = useState(null);
    function load() { return A.api.get('/api/calibration').then(function (c) { st[1](c); return c; }).catch(function () {}); }
    useEffect(function () { load(); }, []);
    return [st[0], st[1], load];
  }
  function spmOf(cal) { return (cal && Array.isArray(cal.spm) && cal.spm.length === 3) ? cal.spm.map(function (v, i) { return num(v, SPM_DEFAULT[i]) || SPM_DEFAULT[i]; }) : SPM_DEFAULT; }

  /* results log for the tests card */
  var results = { lines: [], subs: new Set() };
  function result(text, cls) { results.lines.push({ text: text, cls: cls || (text.indexOf('—') === 0 ? 'head' : '') }); results.subs.forEach(function (f) { f(); }); }
  function useResults() {
    var f = React.useReducer(function (x) { return x + 1; }, 0)[1];
    useEffect(function () { results.subs.add(f); return function () { results.subs.delete(f); }; }, []);
    return results.lines;
  }

  /* wait for the twin to finish an /api/goto */
  function gotoCell(cell, lower) {
    return A.api.post('/api/goto', { cell: cell, lower: !!lower }).then(function () {
      return new Promise(function (resolve, reject) {
        var started = false, t0 = Date.now(), off = A.onPose(function (p) {
          var busy = p && p.nav && p.nav.busy;
          if (busy) started = true;
          if ((started && !busy) || (!started && Date.now() - t0 > 2500)) { off(); resolve(); }
          if (Date.now() - t0 > 120000) { off(); reject(new Error('timed out going to ' + cell)); }
        });
      });
    });
  }

  /* ------------------------------------------------------------ keyboard jogging
     Hold W A S D / arrows (X, Y) and Q E / PgDn PgUp (Z). Shift = full speed, 1-0 = speed 10-100 %.
     Space stops, G toggles the gripper (O open, C close). Matched on e.code so any layout works. */
  var JOG_KEYS = { KeyA: [0, -1], ArrowLeft: [0, -1], KeyD: [0, 1], ArrowRight: [0, 1], KeyS: [1, -1], ArrowDown: [1, -1], KeyW: [1, 1], ArrowUp: [1, 1],
    KeyQ: [2, -1], PageDown: [2, -1], KeyE: [2, 1], PageUp: [2, 1] };
  var jog = { timers: {}, pct: 40, busy: false, subs: new Set() };
  try { jog.pct = +localStorage.getItem('cse-jog-pct') || 40; } catch (e) {}
  function jogStart(i, dir, fast) {
    if (jog.timers[i]) return;
    if (jog.busy) { A.toast('The game is moving the robot - wait, or press E-STOP', 'warn'); return; }
    if (M.state === 'ALARM') { A.toast('Alarm: unlock first', 'warn'); return; }
    var max = (M.cfg && M.cfg.ax[i] && M.cfg.ax[i].speed) || 1000;
    var sp = Math.max(20, Math.round(max * (fast ? 100 : jog.pct) / 100));
    var go = function () { A.send('jog ' + AXL[i] + ' ' + dir + ' ' + sp, true); };
    go(); jog.timers[i] = setInterval(go, 150);       // the board stops by itself if these stop coming
    jog.subs.forEach(function (f) { f(); });
  }
  function jogStop(i) {
    if (!jog.timers[i]) return;
    clearInterval(jog.timers[i]); delete jog.timers[i];
    A.send('jog ' + AXL[i] + ' 0', true);
    jog.subs.forEach(function (f) { f(); });
  }
  function stopAllJogs() { Object.keys(jog.timers).forEach(function (i) { jogStop(+i); }); }
  function typingIn(e) { var t = e.target, tag = t && t.tagName; return (tag === 'INPUT' && t.type !== 'checkbox' && t.type !== 'range' && t.type !== 'radio') || tag === 'TEXTAREA' || tag === 'SELECT' || (t && t.isContentEditable); }
  window.addEventListener('keydown', function (e) {
    if (typingIn(e) || e.metaKey || e.ctrlKey || e.altKey) return;
    var c = e.code, k = JOG_KEYS[c];
    if (calTouching() && CAL_KEYS[c]) { e.preventDefault(); if (!e.repeat) calKey(CAL_KEYS[c]); return; }
    if (k) { e.preventDefault(); if (!e.repeat) jogStart(k[0], k[1], e.shiftKey); return; }
    if (e.repeat) return;
    if (c === 'Space') { e.preventDefault(); stopAllJogs(); A.send('stop'); }
    else if (c === 'KeyG') { var g = M.cfg && M.cfg.g, closed = g && M.gripOn && Math.abs(M.grip - g.close) < Math.abs(M.grip - g.open); A.send(closed ? 'grip open' : 'grip close'); }
    else if (c === 'KeyO') A.send('grip open');
    else if (c === 'KeyC') A.send('grip close');
    else if (/^Digit[0-9]$/.test(c)) { jog.pct = c === 'Digit0' ? 100 : +c.slice(5) * 10; try { localStorage.setItem('cse-jog-pct', jog.pct); } catch (err) {} A.toast('Jog speed ' + jog.pct + ' %'); jog.subs.forEach(function (f) { f(); }); }
  });
  window.addEventListener('keyup', function (e) { var k = JOG_KEYS[e.code]; if (k && jog.timers[k[0]]) jogStop(k[0]); });
  window.addEventListener('blur', stopAllJogs);
  document.addEventListener('visibilitychange', function () { if (document.hidden) stopAllJogs(); });
  function useJog() {
    var f = React.useReducer(function (x) { return x + 1; }, 0)[1];
    useEffect(function () { jog.subs.add(f); return function () { jog.subs.delete(f); }; }, []);
    return jog;
  }
  function JogKeys() {
    var j = useJog(), active = Object.keys(j.timers).map(function (i) { return AX[i]; });
    var Kb = function (t) { return h('kbd', { className: 'adm-kbd' }, t); };
    return h('div', { className: 'adm-keys' },
      h('div', { className: 'adm-keys__map' },
        h('span', null, Kb('A'), Kb('D'), ' or ', Kb('←'), Kb('→'), ' X'),
        h('span', null, Kb('S'), Kb('W'), ' or ', Kb('↓'), Kb('↑'), ' Y'),
        h('span', null, Kb('Q'), Kb('E'), ' or ', Kb('PgDn'), Kb('PgUp'), ' Z'),
        h('span', null, Kb('⇧'), ' full speed · ', Kb('Space'), ' stop · ', Kb('G'), ' grip')),
      h('div', { className: 'adm-keys__speed' },
        h(C.Slider, { label: 'Keyboard jog speed', min: 10, max: 100, step: 10, unit: '%', value: j.pct, onChange: function (x) {
          j.pct = num(x && x.target ? x.target.value : x, j.pct); try { localStorage.setItem('cse-jog-pct', j.pct); } catch (err) {} j.subs.forEach(function (f) { f(); }); } }),
        active.length ? h(C.Badge, { tone: 'accent' }, 'Jogging ' + active.join(' ')) : h('span', { className: 'adm-hint' }, 'Hold a key to jog · 1–0 set the speed')));
  }

  /* ------------------------------------------------------------ cards */
  function SourceCard(p) {
    var game = p.game, mode = (game && game.mode) || 'sim', g = game && game.gantry;
    var busy = useState(false);
    function setMode(v) {
      if (v === mode) return;
      if (v === 'real' && !window.confirm('Switch to the real robot? It will move for real from now on.')) return;
      busy[1](true);
      A.act(A.api.post('/api/mode', { mode: v }), v === 'real' ? 'Real robot connected' : 'Simulator on')
        .then(A.refreshGame).then(function () { busy[1](false); setTimeout(function () { A.send('cfg', true); A.send('?', true); }, 600); });
    }
    function drivers(on) {
      if (!on && M.en && !window.confirm('Turn the drivers off? The motors go limp (Z may drop) and homing is lost.')) return;
      A.send('en ' + (on ? 1 : 0));
    }
    return h(C.Card, { index: '01', eyebrow: 'Source', title: 'Simulator or real robot', order: 1 },
      h(C.SourceSwitch, { value: mode, onChange: setMode, port: mode === 'real' ? ((g && g.port) || '—') : 'virtual', simDesc: 'Virtual gantry, camera and Uno. Nothing moves.', realDesc: 'The gantry over USB serial. It moves for real.' }),
      busy[0] ? h('p', { className: 'adm-hint', style: { marginTop: 10 } }, h('span', { className: 'app-spinner', style: { width: 12, height: 12, verticalAlign: -2, marginRight: 8 } }), 'Switching…') : null,
      h('div', { className: 'adm-stack', style: { marginTop: 16 } },
        h(C.Toggle, { checked: !!M.en, onChange: function (e) { drivers(e && e.target ? e.target.checked : !M.en); }, label: 'Motor drivers', hint: M.en ? 'Energised: motors hold position' : 'Off: motors are free' }),
        h('div', { className: 'adm-kv' },
          h('span', null, 'Firmware'), h('span', null, M.boot || (g && g.boot) || '–'),
          h('span', null, 'Camera'), h('span', null, game ? game.camera + (game.fps ? ' · ' + game.fps + ' fps' : '') : '–'),
          h('span', null, 'Engine'), h('span', null, game ? game.engine : '–'),
          h('span', null, 'Game'), h('span', null, game ? game.phase : '–'))));
  }

  function LiveCard(p) {
    var pose = A.usePose(250), cell = useState(''), lower = useState(false), mode = useState('3d');
    var nav = pose && pose.nav;
    function go(c) {
      c = (c || cell[0]).trim().toLowerCase();
      if (!c) return;
      cell[1](c);
      A.act(A.api.post('/api/goto', { cell: c, lower: lower[0] }), 'Going to ' + c);
    }
    function tour() {
      A.runTask('Corner tour', function () {
        return ['a1', 'h1', 'h8', 'a8', 'a1'].reduce(function (pr, c) { return pr.then(function () { return gotoCell(c, false); }).then(function () { return A.sleep(300); }); }, Promise.resolve());
      }, p.busy);
    }
    return h(C.Card, { index: '02', eyebrow: 'Live', title: 'Twin & camera', order: 2, flush: false },
      h(A.LiveView, { height: 420, mode: mode[0], onModeChange: mode[1], pickable: true, onPick: function (n) { go(n); }, hasCamera: p.game ? p.game.has_camera : undefined, cameraText: p.game && p.game.camera, fps: p.game && p.game.fps, camSrc: '/raw.mjpg' }),
      h('form', { className: 'adm-goto', onSubmit: function (e) { e.preventDefault(); go(); } },
        h(C.Field, { label: 'Cell', placeholder: 'e4, park, grave0…', value: cell[0], onChange: function (e) { cell[1](e.target.value); } }),
        h(C.Button, { type: 'submit', variant: 'strong' }, 'Go'),
        h(C.Button, { onClick: function () { go('park'); } }, 'Park'),
        h(C.Button, { variant: 'ghost', onClick: tour }, 'Corner tour')),
      h('div', { className: 'adm-row', style: { marginTop: 10 } },
        h(C.Toggle, { checked: lower[0], onChange: function () { lower[1](!lower[0]); }, label: 'Lower to pick height on arrival' }),
        h('span', { className: 'adm__sp' }),
        h('span', { className: 'adm-hint' }, 'Click a square in the 3D view to send the gripper there.')),
      nav && nav.steps ? h('div', { className: 'adm-nav-steps' }, nav.steps.map(function (s, i) { return h(C.Badge, { key: i, tone: i < nav.step ? 'good' : i === nav.step ? 'accent' : 'neutral' }, s); })) : null);
  }

  function AxesCard(p) {
    var spm = spmOf(p.cal), step = useState(['10', '1', '1', '0.1']);
    var go = useState(['', '', '']);
    function jog(i, mm) { A.send('rel ' + AXL[i] + ' ' + Math.round(mm * spm[i])); }
    function home(i) { A.runTask('Home ' + AX[i], function () { return A.homeAxis(i); }, p.busy); }
    function goAbs(i) {
      var v = Number(go[0][i]);
      if (!isFinite(v)) return;
      A.send('move ' + AXL[i] + ' ' + Math.round(v * spm[i]));
    }
    var travel = M.cfg ? M.cfg.ax.map(function (a, i) { return a.travel ? Math.round(a.travel / spm[i] * 10) / 10 : null; }) : [null, null, null];
    return h(C.Card, { index: '03', eyebrow: 'Axes', title: 'Position & jog', order: 3,
      actions: h('div', { className: 'adm-row' },
        h(C.Button, { size: 'sm', variant: 'strong', onClick: function () { A.send('home all'); } }, 'Home all'),
        h(C.Button, { size: 'sm', onClick: function () { A.send('zero'); } }, 'Zero here'),
        h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { A.send('stop'); } }, 'Stop')) },
      h('div', { className: 'adm-g3' }, [0, 1, 2].map(function (i) {
        return h(C.AxisReadout, { key: i, axis: AXL[i], label: AX[i] + (i === 2 ? ' · lift' : i === 0 ? ' · bridge' : ' · carriage'), order: i,
            position: M.pos[i] / spm[i], target: M.tgt[i] / spm[i], max: travel[i] || undefined, unit: 'mm', decimals: i === 2 ? 2 : 1,
            homed: M.homed[i], limit: M.lim[i], speed: M.vel[i] / spm[i] },
          h(C.JogPad, { axis: AXL[i], steps: i === 2 ? [1, 0.1] : [10, 1], onJog: function (d) { jog(i, d); }, onHome: function () { home(i); } }),
          h('form', { className: 'adm-goto', onSubmit: function (e) { e.preventDefault(); goAbs(i); } },
            h(C.Field, { label: 'Go to', unit: 'mm', value: go[0][i], placeholder: 'mm', onChange: function (e) { var n = go[0].slice(); n[i] = e.target.value; go[1](n); } }),
            h(C.Button, { type: 'submit', size: 'sm' }, 'Go')));
      })),
      h(JogKeys),
      h('p', { className: 'adm-hint', style: { marginTop: 12 } }, 'Steps/mm ', h('b', null, spm.map(function (v) { return +Number(v).toFixed(3); }).join(' · ')),
        M.drift.some(function (d) { return d != null; }) ? h('span', null, '  ·  last homing drift ', h('b', null, M.drift.map(function (d) { return d == null ? '–' : d; }).join(' / ')), ' steps') : null));
  }

  function GripperCard(p) {
    var g = (M.cfg && M.cfg.g) || {}, vals = useState(null), ang = useState(90);
    var v = vals[0] || { open: g.open != null ? g.open : 40, close: g.close != null ? g.close : 120, speed: g.speed != null ? g.speed : 60 };
    useEffect(function () { if (!vals[0] && M.cfg && M.cfg.g && M.cfg.g.open != null) vals[1]({ open: M.cfg.g.open, close: M.cfg.g.close, speed: M.cfg.g.speed }); }, [M.cfg && M.cfg.g]);
    function setV(k, x) { var n = Object.assign({}, v); n[k] = x; vals[1](n); }
    function apply() {
      A.runTask('Gripper settings', function () {
        return A.cmd('set g open ' + v.open).then(function () { return A.cmd('set g close ' + v.close); }).then(function () { return A.cmd('set g speed ' + v.speed); }).then(function () { A.toast('Gripper settings applied', 'good'); });
      }, p.busy);
    }
    return h(C.Card, { index: '04', eyebrow: 'Gripper', title: 'Jaw', order: 4,
      actions: h(C.Badge, { tone: M.gripOn ? 'accent' : 'neutral' }, M.gripOn ? 'Holding ' + fmt(M.grip, 0) + '°' : 'Released') },
      h('div', { className: 'adm-row' },
        h(C.Button, { variant: 'strong', onClick: function () { A.send('grip open'); } }, 'Open'),
        h(C.Button, { variant: 'strong', onClick: function () { A.send('grip close'); } }, 'Close'),
        h(C.Button, { variant: 'ghost', onClick: function () { A.send('grip off'); } }, 'Release servo')),
      h('div', { className: 'adm-stack', style: { marginTop: 16 } },
        h(C.Slider, { label: 'Move to angle', min: 0, max: 180, step: 1, unit: '°', value: ang[0], onChange: function (x) { ang[1](num(x && x.target ? x.target.value : x, 90)); } }),
        h('div', { className: 'adm-row' }, h(C.Button, { size: 'sm', onClick: function () { A.send('grip ' + ang[0]); } }, 'Send ' + ang[0] + '°')),
        h(C.Slider, { label: 'Open angle', min: 0, max: 180, step: 1, unit: '°', value: v.open, onChange: function (x) { setV('open', num(x && x.target ? x.target.value : x, v.open)); } }),
        h(C.Slider, { label: 'Close angle', min: 0, max: 180, step: 1, unit: '°', value: v.close, onChange: function (x) { setV('close', num(x && x.target ? x.target.value : x, v.close)); } }),
        h(C.Slider, { label: 'Speed', min: 1, max: 200, step: 1, unit: '°/s', value: v.speed, onChange: function (x) { setV('speed', num(x && x.target ? x.target.value : x, v.speed)); } }),
        h('div', { className: 'adm-row' },
          h(C.Button, { variant: 'primary', size: 'sm', onClick: apply }, 'Apply'),
          h(C.Button, { size: 'sm', onClick: function () { A.send('save'); A.toast('Saved to EEPROM', 'good'); } }, 'Save to EEPROM'),
          h('span', { className: 'adm__sp' }),
          h(C.Badge, { tone: M.gripSw[0] ? 'warn' : 'neutral' }, 'SW1 ' + (M.gripSw[0] ? 'on' : 'off')),
          h(C.Badge, { tone: M.gripSw[1] ? 'warn' : 'neutral' }, 'SW2 ' + (M.gripSw[1] ? 'on' : 'off')))));
  }

  var MOTOR_FIELDS = [['speed', 'Speed', 'steps/s'], ['accel', 'Accel', 'steps/s²'], ['hspeed', 'Home speed', 'steps/s'], ['travel', 'Travel', 'steps'], ['backoff', 'Back-off', 'steps']];
  function MotorsCard(p) {
    var axis = useState('0'), i = +axis[0], edit = useState({});
    var cur = (M.cfg && M.cfg.ax[i]) || {};
    var v = Object.assign({}, cur, edit[0][i] || {});
    useEffect(function () { if (!M.cfg) A.send('cfg', true); }, []);
    function setK(k, x) { var e = Object.assign({}, edit[0]); e[i] = Object.assign({}, e[i] || {}); e[i][k] = x; edit[1](e); }
    function apply() {
      var ch = edit[0][i] || {}, keys = Object.keys(ch).filter(function (k) { return String(ch[k]) !== String(cur[k]); });
      if (!keys.length) { A.toast('Nothing changed'); return; }
      A.runTask('Motor ' + AX[i] + ' settings', function () {
        return keys.reduce(function (pr, k) { return pr.then(function () { return A.cmd('set ' + AXL[i] + ' ' + k + ' ' + Math.round(Number(ch[k]))); }); }, Promise.resolve())
          .then(function () { var e = Object.assign({}, edit[0]); delete e[i]; edit[1](e); A.send('cfg', true); A.toast(AX[i] + ': ' + keys.length + ' setting(s) applied - Save to keep them', 'good'); });
      }, p.busy);
    }
    function bool(k) { return !!Number(v[k]); }
    return h(C.Card, { index: '05', eyebrow: 'Motors', title: 'Drive settings', order: 5,
      actions: h(C.SegmentedControl, { label: 'Axis', options: [{ value: '0', label: 'X' }, { value: '1', label: 'Y' }, { value: '2', label: 'Z' }], value: axis[0], onChange: axis[1] }) },
      !M.cfg ? h('p', { className: 'adm-hint' }, 'Waiting for the board to report its settings… ', h('a', { href: '#', onClick: function (e) { e.preventDefault(); A.send('cfg'); } }, 'ask again')) : null,
      h('div', { className: 'adm-fields' }, MOTOR_FIELDS.map(function (f) {
        return h(C.Field, { key: f[0] + i, label: f[1], unit: f[2], type: 'number', value: v[f[0]] != null ? v[f[0]] : '', onChange: function (e) { setK(f[0], e.target.value); } });
      }),
        h(C.Field, { key: 'hdir' + i, label: 'Home direction', hint: '-1 = towards 0, 1 = towards travel', type: 'number', value: v.hdir != null ? v.hdir : '', onChange: function (e) { setK('hdir', e.target.value); } })),
      h('div', { className: 'adm-stack', style: { marginTop: 14 } },
        h(C.Toggle, { checked: bool('inv'), onChange: function () { setK('inv', bool('inv') ? 0 : 1); }, label: 'Invert direction' }),
        h(C.Toggle, { checked: bool('nc'), onChange: function () { setK('nc', bool('nc') ? 0 : 1); }, label: 'Limit switch is normally closed' }),
        h(C.Toggle, { checked: bool('home'), onChange: function () { setK('home', bool('home') ? 0 : 1); }, label: 'Home this axis at start-up' })),
      h('div', { className: 'adm-row', style: { marginTop: 16 } },
        h(C.Button, { variant: 'primary', size: 'sm', onClick: apply }, 'Apply'),
        h(C.Button, { size: 'sm', onClick: function () { A.send('save'); A.toast('Saved to EEPROM', 'good'); } }, 'Save'),
        h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { edit[1]({}); A.send('load'); setTimeout(function () { A.send('cfg', true); }, 300); } }, 'Load'),
        h(C.Button, { size: 'sm', variant: 'danger', onClick: function () { if (window.confirm('Reset every motor and gripper setting to the firmware defaults?')) { edit[1]({}); A.send('defaults'); setTimeout(function () { A.send('cfg', true); }, 300); } } }, 'Defaults')));
  }

  function PairField(p) {
    var v = p.value || ['', ''];
    return h('div', { className: 'adm-stack', style: { gap: 6 } },
      h('div', { className: 'adm-mini' }, p.label),
      h('div', { className: 'adm-row' },
        h(C.Field, { label: 'x', unit: 'steps', type: 'number', value: v[0] == null ? '' : v[0], onChange: function (e) { p.onChange([e.target.value, v[1]]); } }),
        h(C.Field, { label: 'y', unit: 'steps', type: 'number', value: v[1] == null ? '' : v[1], onChange: function (e) { p.onChange([v[0], e.target.value]); } }),
        h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { p.onChange([M.pos[0], M.pos[1]]); } }, '= here'),
        p.nullable ? h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { p.onChange(null); } }, 'auto') : null),
      p.nullable && p.value == null ? h('p', { className: 'adm-hint' }, 'Automatic') : null);
  }
  // Jaw offset: steps added to every square / capture slot (x, y) and grab / release height (z)
  function OffsetField(p) {
    var v = p.value || [0, 0, 0];
    function put(i, val) { var n = [v[0], v[1], v[2]]; n[i] = val; p.onChange(n); }
    return h('div', { className: 'adm-stack', style: { gap: 6 } },
      h('div', { className: 'adm-mini' }, 'Jaw offset'),
      h('div', { className: 'adm-row' },
        ['x', 'y', 'z'].map(function (a, i) {
          return h(C.Field, { key: a, label: a, unit: 'steps', type: 'number', value: v[i] == null ? '' : v[i],
            onChange: function (e) { put(i, e.target.value); } });
        }),
        h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { p.onChange([652, 0, 0]); } }, 'Default')),
      h('p', { className: 'adm-hint' }, 'Added to every square and capture slot (x, y) and to the grab and release heights (z, + = lower). Default 652, 0, 0: measured 2026-11-26.'));
  }
  function CalibrationCard(p) {
    var cal = p.cal, draft = useState(null);
    var d = draft[0] || cal;
    if (!d) return h(C.Card, { index: '06', eyebrow: 'Calibration', title: 'Board on the gantry', order: 6 }, h('p', { className: 'adm-hint' }, 'Loading…'));
    function set(k, v) { var n = Object.assign({}, d); n[k] = v; draft[1](n); }
    function zf(k, label, nullable) {
      return h('div', { key: k, className: 'adm-stack', style: { gap: 4 } },
        h(C.Field, { label: label, unit: 'steps', type: 'number', placeholder: nullable ? '= pick' : '', value: d[k] == null ? '' : d[k],
          onChange: function (e) { set(k, e.target.value === '' && nullable ? null : e.target.value); } }),
        h('div', null, h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { set(k, M.pos[2]); } }, '= here')));
    }
    function save() {
      var pair = function (v) { return v == null ? null : [Math.round(Number(v[0])), Math.round(Number(v[1]))]; };
      var out = { a1: pair(d.a1), h8: pair(d.h8), park: pair(d.park), grave0: pair(d.grave0), filesAlongY: !!d.filesAlongY,
        zTravel: Math.round(Number(d.zTravel)), zPick: Math.round(Number(d.zPick)), zPlace: d.zPlace == null || d.zPlace === '' ? null : Math.round(Number(d.zPlace)),
        jawOffset: (d.jawOffset || [0, 0, 0]).map(function (n) { return Math.round(Number(n) || 0); }) };
      A.act(A.api.post('/api/calibration', out), 'Calibration saved').then(function (c) { if (c) { p.setCal(c); draft[1](null); } });
    }
    return h(C.Card, { index: '06', eyebrow: 'Calibration', title: 'Board on the gantry', order: 6,
      actions: draft[0] ? h(C.Badge, { tone: 'warn' }, 'Unsaved') : h(C.Badge, { tone: 'good' }, p.game && p.game.mode === 'sim' ? 'Sim' : 'Saved') },
      h('div', { className: 'adm-stack' },
        h(PairField, { label: 'a1 square centre', value: d.a1, onChange: function (v) { set('a1', v); } }),
        h(PairField, { label: 'h8 square centre', value: d.h8, onChange: function (v) { set('h8', v); } }),
        h(PairField, { label: 'Park', value: d.park, onChange: function (v) { set('park', v); } }),
        h(PairField, { label: 'Capture slot 0', value: d.grave0, nullable: true, onChange: function (v) { set('grave0', v); } }),
        h('div', { className: 'adm-fields3' }, zf('zTravel', 'Z travel'), zf('zPick', 'Z pick'), zf('zPlace', 'Z place', true)),
        h(OffsetField, { value: d.jawOffset, onChange: function (v) { set('jawOffset', v); } }),
        h(C.Toggle, { checked: !!d.filesAlongY, onChange: function () { set('filesAlongY', !d.filesAlongY); }, label: 'Files a…h run along the Y axis' }),
        d.fileVec ? h('p', { className: 'adm-hint' }, 'Measured square vectors: file ', h('b', null, JSON.stringify(d.fileVec)), ' rank ', h('b', null, JSON.stringify(d.rankVec))) : null,
        h('div', { className: 'adm-row' },
          h(C.Button, { variant: 'primary', size: 'sm', onClick: save }, 'Save calibration'),
          draft[0] ? h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { draft[1](null); } }, 'Discard') : null,
          h('span', { className: 'adm__sp' }),
          h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { draft[1](null); p.reload(); } }, 'Reload'))));
  }

  var FEEDS = [{ value: '/raw.mjpg', label: 'Raw' }, { value: '/mask.mjpg', label: 'Grid' }, { value: '/warp.mjpg', label: 'Warp' }, { value: '/heatmap.mjpg', label: 'Heat' }];
  function VisionCard(p) {
    var game = p.game, feed = useState('/mask.mjpg'), v = game && game.vision, pc = v && v.pieces;
    var hasCam = game && game.has_camera;
    function detect() { A.act(A.api.get('/api/detect_board')).then(function (r) { if (r) A.toast(r.message || 'Board found', r.ok ? 'good' : 'warn'); }); }
    return h(C.Card, { index: '07', eyebrow: 'Vision', title: 'Camera & board', order: 7,
      actions: h(C.SegmentedControl, { label: 'Feed', options: FEEDS, value: feed[0], onChange: feed[1] }) },
      h('div', { className: 'adm-feed' }, hasCam ? h('img', { key: feed[0], src: feed[0], alt: 'Camera feed' })
        : h('div', { className: 'app-live__nocam' }, h('b', null, 'No camera'), h('span', null, game ? game.camera : ''))),
      h('div', { className: 'adm-row', style: { marginTop: 12 } },
        h(C.Button, { size: 'sm', variant: 'strong', onClick: detect }, 'Detect board'),
        h(C.Button, { size: 'sm', onClick: function () { A.act(A.api.get('/api/flip_board'), 'Board flipped'); } }, 'Flip a1'),
        h(C.Button, { size: 'sm', onClick: function () { A.act(A.api.get('/api/calibrate_pieces'), 'Pieces learned'); } }, 'Learn pieces'),
        h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { A.act(A.api.get('/api/capture_baseline'), 'Baseline captured').then(A.refreshGame); } }, 'Re-baseline')),
      h('div', { className: 'adm-kv', style: { marginTop: 12 } },
        h('span', null, 'a1 corner'), h('span', null, v ? String(v.a1) : '–'),
        h('span', null, 'Rotation'), h('span', null, v ? v.rotation : '–'),
        h('span', null, 'Detect'), h('span', null, v && v.detect ? v.detect.message || (v.detect.ok ? 'ok' : 'failed') : '–'),
        h('span', null, 'Pieces'), h('span', null, pc ? (pc.calibrated ? (pc.seen != null ? pc.seen + ' seen / ' + pc.want + ' expected' : 'learned') : 'not learned') : '–'),
        pc && pc.missing && pc.missing.length ? [h('span', { key: 'm' }, 'Missing'), h('span', { key: 'mv', style: { color: 'var(--crit)' } }, pc.missing.join(' '))] : null,
        pc && pc.extra && pc.extra.length ? [h('span', { key: 'e' }, 'Extra'), h('span', { key: 'ev', style: { color: 'var(--warn)' } }, pc.extra.join(' '))] : null),
      h('div', { className: 'adm-row', style: { marginTop: 12 } },
        h('span', { className: 'adm-mini' }, 'Nudge grid corner'),
        [0, 1, 2, 3].map(function (i) {
          return h('span', { key: i, className: 'adm-row', style: { gap: 2 } }, h(C.Badge, null, i + 1),
            [['←', -2, 0], ['→', 2, 0], ['↑', 0, -2], ['↓', 0, 2]].map(function (d) {
              return h(C.Button, { key: d[0], size: 'sm', variant: 'ghost', onClick: function () { fetch('/move?i=' + i + '&dx=' + d[1] + '&dy=' + d[2]); } }, d[0]);
            }));
        })));
  }

  // Where each piece really stands (piece_locator.py): learn the empty mat, then locate a square
  function PiecesCard() {
    var st = useState(null), sq = useState('e2'), res = useState(null), pic = useState(0);
    function load() { return A.api.get('/api/pieces').then(st[1]).catch(function () {}); }
    useEffect(function () { load(); var t = setInterval(load, 4000); return function () { clearInterval(t); }; }, []);
    var s = st[0], r = res[0];
    function learn() {
      if (!window.confirm('Clear every piece off the board and the capture boxes, and park the gantry where it waits between moves. Take the empty-mat picture now?')) return;
      A.act(A.api.post('/api/pieces/learn_empty', {}), 'Empty mat learned').then(load);
    }
    function locate() {
      A.act(A.api.get('/api/pieces/locate?square=' + encodeURIComponent(sq[0]))).then(function (x) { if (x) { res[1](x); pic[1](Date.now()); } });
    }
    var log = (s && s.log) || [];
    return h(C.Card, { index: '15', eyebrow: 'Pieces', title: 'Piece finder', order: 15,
      actions: s ? h(C.Badge, { tone: s.empty ? (s.active ? 'good' : 'warn') : 'warn' }, s.empty ? (s.active ? 'On' : 'Off') : 'Not learned') : null },
      h('p', { className: 'adm-hint' }, 'Before each move the camera finds every piece the robot will pick up, and the jaws aim at the piece rather than the square\'s centre. Afterwards it checks the square was emptied. Needs one picture of the empty mat, with the gantry parked.'),
      h('div', { className: 'adm-row' },
        h(C.Button, { size: 'sm', variant: 'strong', onClick: learn }, 'Learn empty mat'),
        h('span', { className: 'adm__sp' }),
        h(C.Field, { label: 'Square', value: sq[0], onChange: function (e) { sq[1](e.target.value); } }),
        h(C.Button, { size: 'sm', onClick: locate }, 'Locate')),
      s && s.empty_meta && s.empty_meta.t ? h('p', { className: 'adm-hint' }, 'Empty mat taken ' + new Date(s.empty_meta.t * 1000).toLocaleString() + (s.empty_meta.gantry ? ' with the gantry at ' + s.empty_meta.gantry.join(', ') : '')) : null,
      r ? h('div', { className: 'adm-kv', style: { marginTop: 12 } },
        h('span', null, 'Square'), h('span', null, r.square || '–'),
        h('span', null, 'Result'), h('span', null, r.error ? r.error : r.found ? (r.trusted ? 'found' : 'found, not trusted') : (r.why || 'not found')),
        r.found ? [h('span', { key: 'a' }, 'Off centre'), h('span', { key: 'b' }, r.dist_mm + ' mm  (' + r.shift_mm.join(', ') + ')')] : null,
        r.found ? [h('span', { key: 'c' }, 'Base width'), h('span', { key: 'd' }, (r.base_width_mm || '–') + ' mm')] : null) : null,
      pic[0] ? h('div', { className: 'adm-feed', style: { marginTop: 12 } }, h('img', { src: '/api/pieces/debug.jpg?t=' + pic[0], alt: 'Top-down view: blue = square centre, green = piece found' })) : null,
      log.length ? h('div', { className: 'adm-kv', style: { marginTop: 12 } },
        log.slice(-6).reverse().map(function (e, i) {
          return [h('span', { key: 'k' + i }, e.square), h('span', { key: 'v' + i }, e.result)];
        })) : null);
  }

  function LimitsCard() {
    var items = [];
    [0, 1, 2].forEach(function (i) { items.push([AX[i] + ' limit' + (M.limEnd[i] ? ' ' + M.limEnd[i] : ''), M.lim[i]]); });
    items.push(['X motor 1', M.xlim[0]], ['X motor 2', M.xlim[1]], ['Grip SW', M.gripSw[0] || M.gripSw[1]]);
    return h(C.Card, { index: '08', eyebrow: 'Switches', title: 'Limit switches', order: 8,
      actions: h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { A.send('?'); } }, 'Refresh') },
      h('div', { className: 'adm-switches' }, items.map(function (it) {
        return h('div', { key: it[0], className: 'adm-sw' + (it[1] ? ' is-on' : '') }, it[0], h(C.Badge, { tone: it[1] ? 'warn' : 'neutral' }, it[1] ? 'HIT' : 'open'));
      })),
      h('p', { className: 'adm-hint', style: { marginTop: 10 } }, 'Press a switch by hand: its tile lights up. Homed: ',
        h('b', null, [0, 1, 2].map(function (i) { return AX[i] + (M.homed[i] ? ' ✓' : ' ✗'); }).join('  '))));
  }

  function axisRange(i, range) {
    var c = M.cfg.ax[i], home = c.hdir < 0 ? 0 : c.travel, margin = c.backoff * 2;
    return c.hdir < 0 ? [home + margin, home + range] : [home - range, home - margin];
  }
  function rnd(a, b) { return Math.round(a + Math.random() * (b - a)); }
  function moveAxis(i, v) { var o = {}; o[AXL[i]] = v; return A.moveAbs(o); }

  function TestsCard(p) {
    var lines = useResults(), cur = A.useTask(), spm = spmOf(p.cal);
    var o = useState({ axis: '0', cycles: 5, range: 150, from: 1000, to: 8000, step: 500, tol: 8, dist: 100, pp: 10, tour: 'corners', grip: 5 });
    var s = o[0];
    function setO(k, v) { var n = Object.assign({}, s); n[k] = v; o[1](n); }
    var i = +s.axis;
    function need() { if (!M.cfg) throw new Error('no settings from the board yet'); }
    function liftZ() { return i < 2 && M.homed[2] && p.cal ? A.moveAbs({ z: p.cal.zTravel || 0 }) : Promise.resolve(); }
    var T = {
      repeat: function () {
        var range = Math.round(s.range * spm[i]);
        return A.runTask('Lost-step check ' + AX[i], function () {
          need(); var worst = 0;
          result('— Lost-step check ' + AX[i] + ': ' + s.cycles + ' cycles, ' + s.range + ' mm');
          var chain = liftZ().then(function () { return A.homeAxis(i); });
          var rg = null;
          for (var c = 1; c <= s.cycles; c++) (function (c) {
            chain = chain.then(function () {
              rg = rg || axisRange(i, range); var q = Promise.resolve();
              for (var k = 0; k < 6; k++) q = q.then(function () { return moveAxis(i, rnd(rg[0], rg[1])); });
              return q.then(function () { return A.homeAxis(i); }).then(function (d) {
                d = d || 0; worst = Math.max(worst, Math.abs(d));
                result('cycle ' + c + ': drift ' + (d > 0 ? '+' : '') + d + ' steps', Math.abs(d) <= 8 ? 'ok' : 'bad');
              });
            });
          })(c);
          return chain.then(function () { result('worst drift ' + worst + ' steps → ' + (worst <= 8 ? 'PASS' : 'FAIL: steps are being lost; lower speed/accel or raise driver current'), worst <= 8 ? 'ok' : 'bad'); });
        }, p.busy);
      },
      speed: function () {
        var dist = Math.round(s.dist * spm[i]);
        return A.runTask('Max speed ' + AX[i], function () {
          need(); var orig = M.cfg.ax[i].speed, lastGood = null, rg;
          result('— Max speed ' + AX[i] + ': ' + s.from + '→' + s.to + ' steps/s, tolerance ' + s.tol);
          function tryAt(sp) {
            if (sp > s.to) return Promise.resolve();
            return A.cmd('set ' + AXL[i] + ' speed ' + sp).then(function () {
              var q = Promise.resolve();
              for (var r = 0; r < 3; r++) q = q.then(function () { return moveAxis(i, rg[1]); }).then(function () { return moveAxis(i, rg[0]); });
              return q;
            }).then(function () { return A.homeAxis(i); }).then(function (d) {
              d = d || 0; var good = Math.abs(d) <= s.tol;
              result(sp + ' steps/s (' + (sp / spm[i]).toFixed(0) + ' mm/s): drift ' + d, good ? 'ok' : 'bad');
              if (good) { lastGood = sp; return tryAt(sp + Number(s.step)); }
            });
          }
          return liftZ().then(function () { return A.homeAxis(i); }).then(function () { rg = axisRange(i, dist); return tryAt(Number(s.from)); })
            .then(function () {
              if (lastGood) result('max reliable ≈ ' + lastGood + ' steps/s. Use ~70% (' + Math.round(lastGood * 0.7) + ') for daily running.', 'ok');
              else result('Lost steps even at the start speed: check current, wiring, mechanics.', 'bad');
            }).finally(function () { A.send('set ' + AXL[i] + ' speed ' + orig, true); result('speed restored to ' + orig); });
        }, p.busy);
      },
      pingpong: function () {
        var dist = Math.round(s.dist * spm[i]);
        return A.runTask('Ping-pong ' + AX[i], function () {
          var a, b, t0 = performance.now();
          return liftZ().then(function () {
            a = M.pos[i]; b = a + dist; result('— Ping-pong ' + AX[i] + ' ' + a + ' ↔ ' + b + ', ' + s.pp + ' cycles');
            var q = Promise.resolve();
            for (var c = 1; c <= s.pp; c++) (function (c) { q = q.then(function () { return moveAxis(i, b); }).then(function () { return moveAxis(i, a); }).then(function () { if (c % 5 === 0 || c === +s.pp) result(c + '/' + s.pp + ' cycles'); }); })(c);
            return q;
          }).then(function () { result('done in ' + ((performance.now() - t0) / 1000).toFixed(1) + ' s. Run the lost-step check to see nothing slipped.', 'ok'); });
        }, p.busy);
      },
      tour: function () {
        var list = [];
        if (s.tour === 'corners') list = ['a1', 'h1', 'h8', 'a8', 'a1'];
        else for (var r = 0; r < 8; r++) for (var k = 0; k < 8; k++) list.push('abcdefgh'[r % 2 ? 7 - k : k] + (r + 1));
        return A.runTask('Square tour', function () {
          result('— Square tour (' + list.length + ' stops)');
          return list.reduce(function (q, c) { return q.then(function () { return gotoCell(c); }).then(function () { return A.sleep(300); }); }, Promise.resolve())
            .then(function () { result('tour finished', 'ok'); });
        }, p.busy);
      },
      grip: function () {
        return A.runTask('Gripper cycle', function () {
          result('— Gripper cycle ×' + s.grip);
          var q = Promise.resolve();
          for (var k = 0; k < s.grip; k++) q = q.then(function () { return A.cmd('grip close'); }).then(function () { return A.sleep(400); }).then(function () { return A.cmd('grip open'); }).then(function () { return A.sleep(400); });
          return q.then(function () { result('gripper cycle finished', 'ok'); });
        }, p.busy);
      },
      coil: function () {
        return A.runTask('Slow ticks ' + AX[i], function () {
          result('— 40 single steps on ' + AX[i] + ' at 10/s: each one should tick');
          var q = Promise.resolve();
          for (var k = 0; k < 40; k++) q = q.then(function () { return A.cmd('rel ' + AXL[i] + ' 1'); }).then(function () { return A.sleep(100); });
          return q.then(function () { result('done. If it only buzzed: swap one coil pair or check the driver current.', 'ok'); });
        }, p.busy);
      },
    };
    function nf(k, label, unit) { return h(C.Field, { key: k, label: label, unit: unit, type: 'number', value: s[k], onChange: function (e) { setO(k, e.target.value); } }); }
    function test(key, title, desc, opts) {
      return h('div', { className: 'adm-test', key: key },
        h('div', null, h('b', null, title), h('span', { className: 'd' }, desc)),
        h(C.Button, { size: 'sm', variant: 'primary', disabled: !!cur, onClick: T[key] }, 'Run'),
        opts ? h('div', { className: 'adm-test__opts' }, opts) : null);
    }
    return h(C.Card, { index: '09', eyebrow: 'Tests', title: 'Machine checks', order: 9,
      actions: h('div', { className: 'adm-row' },
        h(C.SegmentedControl, { label: 'Axis', options: [{ value: '0', label: 'X' }, { value: '1', label: 'Y' }, { value: '2', label: 'Z' }], value: s.axis, onChange: function (v) { setO('axis', v); } })) },
      cur ? h(C.Banner, { tone: 'task', title: 'Running: ' + cur.name, action: h(C.Button, { size: 'sm', variant: 'danger', onClick: A.abortTask }, 'Abort') }, 'The robot is moving. Press Escape for an emergency stop.') : null,
      h('div', { className: 'adm-tests', style: { marginTop: cur ? 12 : 0 } },
        test('repeat', 'Lost-step check', 'Random moves, then home and measure drift.', [nf('cycles', 'Cycles'), nf('range', 'Range', 'mm')]),
        test('speed', 'Max speed finder', 'Raise speed until steps are lost.', [nf('from', 'From', 'st/s'), nf('to', 'To', 'st/s'), nf('step', 'Step', 'st/s'), nf('dist', 'Distance', 'mm'), nf('tol', 'Tolerance', 'steps')]),
        test('pingpong', 'Ping-pong burn-in', 'Back and forth from the current position.', [nf('dist', 'Distance', 'mm'), nf('pp', 'Cycles')]),
        test('tour', 'Square tour', 'Visit squares through the planner.', [h(C.SegmentedControl, { key: 'tm', label: 'Tour', options: [{ value: 'corners', label: '4 corners' }, { value: 'all', label: 'All 64' }], value: s.tour, onChange: function (v) { setO('tour', v); } })]),
        test('grip', 'Gripper cycle', 'Close and open the jaw.', [nf('grip', 'Cycles')]),
        test('coil', 'Slow ticks', '40 single steps: the motor should tick, not buzz.')),
      lines.length ? h('div', { className: 'adm-results' }, lines.map(function (l, k) { return h('div', { key: k, className: l.cls }, l.text); })) : null,
      lines.length ? h('div', { className: 'adm-row', style: { marginTop: 8 } }, h('span', { className: 'adm__sp' }), h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { results.lines = []; results.subs.forEach(function (f) { f(); }); } }, 'Clear results')) : null);
  }

  function GameCard(p) {
    var game = p.game;
    var moves = game ? game.moves || [] : [];
    return h(C.Card, { index: '10', eyebrow: 'Game', title: 'Game control', order: 10,
      actions: h(C.StatusPill, { state: game ? (game.phase === 'ARM_ERROR' ? 'alarm' : game.phase === 'ARM_MOVING' ? 'run' : 'idle') : 'offline' }, game ? game.phase.replace('_', ' ') : 'OFFLINE') },
      h('p', { className: 'adm-hint' }, game ? game.status : '–'),
      h('div', { className: 'adm-row', style: { margin: '12px 0' } },
        h(C.Button, { size: 'sm', variant: 'strong', onClick: function () { if (window.confirm('End this game and start a new one?')) A.act(A.api.get('/api/new_game'), 'New game').then(A.refreshGame); } }, 'New game'),
        h(C.Button, { size: 'sm', onClick: function () { A.act(A.api.get('/api/capture_baseline'), 'Baseline captured').then(A.refreshGame); } }, 'Capture baseline'),
        game && game.phase === 'ARM_ERROR' ? h(C.Button, { size: 'sm', variant: 'primary', onClick: function () { A.act(A.api.get('/api/arm_resume')); } }, 'Resume robot') : null,
        game && game.phase === 'ARM_ERROR' ? h(C.Button, { size: 'sm', onClick: function () { A.act(A.api.get('/api/arm_skip')); } }, 'Skip (done by hand)') : null,
        h('a', { href: '/', className: 'app-link' }, h(C.Button, { size: 'sm', variant: 'ghost', tabIndex: -1 }, 'Open player view'))),
      h('div', { className: 'adm-g2b' },
        h(C.Chessboard, { fen: game ? game.fen : undefined, lastMove: game && game.last_move ? [game.last_move.slice(0, 2), game.last_move.slice(2, 4)] : undefined, check: game && game.check }),
        h('div', { className: 'adm-stack' },
          h(C.MoveList, { moves: moves.map(function (m) { return m.san; }), thinking: game && game.phase === 'ENGINE_THINKING' }),
          game && game.waypoints && game.waypoints.length ? h(C.PlanSteps, { steps: game.waypoints.map(function (w, k) {
            var at = game.arm_step;
            return { label: w.desc, detail: w.action, state: game.phase === 'ARM_MOVING' ? (k < at ? 'done' : k === at ? 'active' : 'pending') : game.phase === 'ARM_ERROR' ? (k < at ? 'done' : k === at ? 'error' : 'pending') : 'done' };
          }) }) : null)));
  }

  var CHIPS = ['?', 'cfg', 'cal', 'home all', 'unlock', 'en 1', 'en 0', 'grip open', 'grip close', 'help'];
  function ConsoleCard() {
    var lines = A.serial.lines;
    return h(C.Card, { index: '11', eyebrow: 'Console', title: 'Serial', order: 11,
      actions: h(C.Badge, { tone: A.serial.connected ? 'good' : 'crit' }, A.serial.connected ? 'connected' : 'offline') },
      h('div', { className: 'adm-chipbar' }, CHIPS.map(function (c) { return h(C.Button, { key: c, size: 'sm', variant: 'ghost', onClick: function () { A.send(c); } }, c); })),
      h(C.Console, { lines: lines.slice(-200).map(function (l) { return { t: l.t, dir: l.dir, text: l.text }; }), onSend: function (t) { if (t && t.trim()) A.send(t.trim()); }, height: 320, placeholder: 'Type a firmware command, e.g. move x 500' }));
  }


  /* ------------------------------------------------------------ gantry calibration (gantry_calibrate.py on the server) */
  var calState = { st: null, lines: [], seq: 0, subs: new Set(), timer: null, users: 0 };
  function calPoll() {
    fetch('/api/gantry_cal?since=' + calState.seq).then(function (r) { return r.json(); }).then(function (st) {
      if (st.lines && st.lines.length) {
        if (st.lines[0].n <= calState.seq || (calState.seq && st.seq < calState.seq)) calState.lines = [];
        calState.lines = calState.lines.concat(st.lines).slice(-500);
        calState.seq = st.seq;
      } else if (st.seq < calState.seq) { calState.lines = []; calState.seq = 0; }
      calState.st = st;
      calState.subs.forEach(function (f) { f(); });
    }).catch(function () {}).then(function () {
      calState.timer = calState.users ? setTimeout(calPoll, calState.st && calState.st.running ? 500 : 1500) : null;
    });
  }
  function useCalib() {
    var f = React.useReducer(function (x) { return x + 1; }, 0)[1];
    useEffect(function () {
      calState.subs.add(f); calState.users++;
      if (!calState.timer) calPoll();
      return function () { calState.subs.delete(f); calState.users--; };
    }, []);
    return calState;
  }
  function calKey(k) { return fetch('/api/gantry_cal/key', { method: 'POST', body: JSON.stringify({ key: k }) }); }
  // while the touch-off waits for keys, W A S D / R F / 1 2 3 / Enter go to it instead of jogging
  var CAL_KEYS = { KeyW: 'w', KeyA: 'a', KeyS: 's', KeyD: 'd', KeyR: 'r', KeyF: 'f', Digit1: '1', Digit2: '2', Digit3: '3', Enter: 'enter',
    ArrowUp: 'w', ArrowDown: 's', ArrowLeft: 'a', ArrowRight: 'd', PageUp: 'r', PageDown: 'f' };
  function calTouching() { return !!(calState.st && calState.st.running && calState.st.touch); }

  var CAL_PHASE = { idle: ['neutral', 'Ready'], starting: ['accent', 'Starting'], homing: ['accent', 'Homing'], board: ['accent', 'Finding the board'],
    fitting: ['accent', 'Measuring'], 'touch-off': ['warn', 'Touch-off: your turn'], question: ['warn', 'Waiting for you'],
    done: ['good', 'Done'], stopped: ['neutral', 'Stopped'], failed: ['crit', 'Failed'] };

  function GantryCalCard(p) {
    var cs = useCalib(), st = cs.st || {}, running = !!st.running;
    var o = useState({ nx: 5, ny: 4, frames: 8, touch: true, redo: false, home: true, rotation: 'auto', xline: false });
    var v = o[0];
    function setO(k, x) { var n = Object.assign({}, v); n[k] = x; o[1](n); }
    var sim = p.game && p.game.mode === 'sim';
    var logRef = useRef(null);
    useEffect(function () { var el = logRef.current; if (el) el.scrollTop = el.scrollHeight; }, [cs.seq]);
    function start() {
      var msg = 'Start the gantry calibration' + (sim ? ' in the simulator' : ' on the REAL robot') + '?\n\nIt homes the machine, then drives the gripper over a ' + v.nx + ' x ' + v.ny +
        ' grid while the camera measures its markers.' + (sim ? '' : ' Clear the gantry\'s path and put Z high enough to clear the pieces.');
      if (!window.confirm(msg)) return;
      cs.lines = []; cs.seq = 0;
      A.act(A.api.post('/api/gantry_cal/start', { grid: [+v.nx, +v.ny], frames: +v.frames, no_touch: !v.touch, touch_off: v.redo, home: v.home,
        rotation: v.rotation === 'auto' ? null : +v.rotation, no_x_line: !v.xline }), 'Calibration started').then(calPoll);
    }
    function stop() { A.api.post('/api/gantry_cal/stop', {}).then(calPoll); }
    function answer(yes) { A.api.post('/api/gantry_cal/answer', { yes: yes }).then(calPoll); }
    var ph = CAL_PHASE[st.phase] || CAL_PHASE.idle;
    var res = st.result;
    function nf(k, label, unit) { return h(C.Field, { label: label, unit: unit, type: 'number', value: v[k], disabled: running, onChange: function (e) { setO(k, e.target.value); } }); }
    var padBtn = function (k, label, variant) { return h(C.Button, { key: k, size: 'sm', variant: variant || 'secondary', onClick: function () { calKey(k); } }, label); };
    return h(C.Card, { index: '12', className: 'adm-calcard', eyebrow: 'Calibrate', title: 'Gantry calibration', order: 12,
      actions: h(C.Badge, { tone: ph[0] }, ph[1]) },
      h('p', { className: 'adm-hint' }, 'Measures steps/mm, axis squareness, backlash and repeatability with the camera, then finds a1 / h8 by a touch-off and writes the board calibration to the Uno. ',
        sim ? h('b', null, 'Simulator: results stay in sim_out/.') : h('b', null, 'Real robot: the gripper markers (IDs 4, 6) and all four mat corners must be in view.')),
      h('div', { className: 'adm-fields3', style: { marginTop: 12 } }, nf('nx', 'Grid X', 'pts'), nf('ny', 'Grid Y', 'pts'), nf('frames', 'Frames', '/pt')),
      h('div', { className: 'adm-stack', style: { marginTop: 12, gap: 10 } },
        h(C.Toggle, { checked: v.home, disabled: running, onChange: function () { setO('home', !v.home); }, label: 'Home first' }),
        h(C.Toggle, { checked: v.touch, disabled: running, onChange: function () { setO('touch', !v.touch); }, label: 'Touch-off on a1 and h8', hint: 'Exact scale over 350 mm. Automatic once a hand touch-off was saved.' }),
        h(C.Toggle, { checked: v.redo, disabled: running || !v.touch, onChange: function () { setO('redo', !v.redo); }, label: 'Redo the touch-off by hand', hint: 'Centre the fingers on each square with the pad below' }),
        h(C.Toggle, { checked: v.xline, disabled: running, onChange: function () { setO('xline', !v.xline); }, label: 'Move X 0 to the corner-marker line', hint: 'Changes the X travel and re-homes X' }),
        h('div', { className: 'adm-row' }, h('span', { className: 'adm-mini' }, 'a1 corner'),
          h(C.SegmentedControl, { label: 'a1 corner', options: [{ value: 'auto', label: 'Auto' }, { value: '0', label: '0' }, { value: '1', label: '1' }, { value: '2', label: '2' }, { value: '3', label: '3' }], value: v.rotation, onChange: function (x) { if (!running) setO('rotation', x); } }))),
      h('div', { className: 'adm-row', style: { marginTop: 14 } },
        running ? h(C.Button, { variant: 'danger', onClick: stop }, 'Stop calibration') : h(C.Button, { variant: 'primary', onClick: start, disabled: !!p.busy }, 'Calibrate'),
        h('span', { className: 'adm__sp' }),
        st.started ? h('span', { className: 'adm-hint' }, (running ? 'running ' : 'took ') + Math.round(((st.finished || Date.now() / 1000) - st.started)) + ' s') : null),
      st.question ? h('div', { style: { marginTop: 12 } }, h(C.Banner, { tone: 'warn', title: 'Save the result?',
        action: h('div', { className: 'adm-row' }, h(C.Button, { size: 'sm', variant: 'primary', onClick: function () { answer(true); } }, 'Write it'), h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { answer(false); } }, 'Keep old')) },
        st.question)) : null,
      st.touch ? h('div', { className: 'adm-touch' },
        h('div', { className: 'adm-mini' }, 'Touch-off: centre the fingers on the square, then press Centred. Keyboard works too.'),
        h('div', { className: 'adm-touch__pad' },
          h('span'), padBtn('w', '▲ rank +'), h('span'), padBtn('r', 'Z up'),
          padBtn('a', '◀ file −'), padBtn('s', '▼ rank −'), padBtn('d', 'file + ▶'), padBtn('f', 'Z down')),
        h('div', { className: 'adm-row' }, h('span', { className: 'adm-mini' }, 'Step'), padBtn('1', 'Fine', 'ghost'), padBtn('2', 'Medium', 'ghost'), padBtn('3', 'Coarse', 'ghost'),
          h('span', { className: 'adm__sp' }), padBtn('esc', 'Skip', 'ghost'), padBtn('enter', 'Centred ✓', 'primary'))) : null,
      cs.lines.length ? h('div', { className: 'adm-results adm-callog', ref: logRef }, cs.lines.map(function (l) {
        var t = l.text, cls = /^✖|fail|error|refused/i.test(t) ? 'bad' : /^✔|saved|written/i.test(t) ? 'ok' : /^▶|^■|^TOUCH-OFF/.test(t) ? 'head' : '';
        return h('div', { key: l.n, className: cls }, h('span', { className: 'adm-callog__t' }, l.t), ' ', t);
      })) : null,
      res && !running ? h('div', { className: 'adm-kv', style: { marginTop: 12 } }, Object.keys(res).map(function (k) {
        return [h('span', { key: k }, k), h('span', { key: k + 'v' }, JSON.stringify(res[k]))];
      })) : null);
  }


  /* ------------------------------------------------------------ camera closed-loop calibration */
  var CAM_PHASE = { idle: ['neutral', 'Ready'], start: ['accent', 'Starting'], fit: ['accent', 'Fitting'], save: ['accent', 'Saving'],
    check: ['accent', 'Checking'], done: ['good', 'Done'], stopped: ['neutral', 'Stopped'], failed: ['crit', 'Failed'] };
  function CamCalCard(p) {
    var st = useState({}), vs = useState({}), seq = useState(0), busy = useState('');
    var Z_LOW = 13600;   // fixed lowest Z of the sweep = the height the board is calibrated at (vision_calibrate.SWEEP_Z_LOW)
    var o = useState({ squares: 'all', lift: false, table: true, tol: 0.3, levels: 4, forget: false, extId: '' });
    var v = o[0];
    function setO(k, x) { var n = Object.assign({}, v); n[k] = x; o[1](n); }
    var s = st[0], vi = vs[0], running = !!s.running;
    var real = p.game && p.game.mode !== 'sim';
    useEffect(function () {
      var alive = true, t = null;
      function tick() {
        Promise.all([A.api.get('/api/vision/calibrate').catch(function () { return null; }),
                     A.api.get('/api/vision').catch(function () { return null; })]).then(function (r) {
          if (!alive) return;
          if (r[0]) st[1](r[0]);
          if (r[1]) vs[1](r[1]);
          t = setTimeout(tick, r[0] && r[0].running ? 700 : 2500);
        });
      }
      tick();
      return function () { alive = false; clearTimeout(t); };
    }, [seq[0]]);
    function again() { seq[1](seq[0] + 1); }
    var logRef = useRef(null);
    useEffect(function () { var el = logRef.current; if (el) el.scrollTop = el.scrollHeight; }, [(s.lines || []).length]);
    function run(label, promise, done) {
      busy[1](label);
      return promise.then(function (r) { if (done) done(r); return r; })
        .catch(function (e) { A.toast(e.message, 'crit'); return null; })
        .then(function (r) { busy[1](''); again(); return r; });
    }
    function fitMsg(f) {
      if (!f) return '';
      return f.ok ? 'model ready: tips ' + f.h0_mm + ' mm at Z 0 (±' + f.h0_std_mm + '), ' + f.rms_px + ' px RMS'
        : (f.why || 'model not ready');
    }
    function teach(sq) {
      run('teach', A.api.post('/api/vision/teach', { square: sq }), function (r) {
        A.toast('Taught ' + r.square + ' (' + (r.seen || []).join(' + ') + '): ' + fitMsg(r.fit), r.fitted ? 'good' : 'warn');
      });
    }
    function measure() {
      run('measure', A.api.post('/api/vision/measure', {}), function (r) {
        if (r.error) { A.toast(r.error, 'warn'); return; }
        A.toast('Jaws at ' + r.mat[0].toFixed(1) + ', ' + r.mat[1].toFixed(1) + ' mm, tips ' + r.height_mm + ' mm high (' + r.markers.join(' + ') + ')' +
          (r.trusted ? '' : ' - not calibrated yet'), r.trusted ? 'good' : 'warn');
      });
    }
    function remeasure() {
      run('pose', A.api.post('/api/vision/board_pose', {}), function (r) {
        A.toast('Mat pose measured from the grid: corner markers ' + (r.markers_px == null ? 'not in view' : r.markers_px + ' px') +
          (r.old_pose_px != null ? ' (old pose ' + r.old_pose_px + ' px)' : ''), 'good');
      });
    }
    function refit() { run('fit', A.api.post('/api/vision/fit', {}), function (r) { A.toast(fitMsg(r), r.ok ? 'good' : 'warn'); }); }
    function forget() {
      if (!window.confirm('Forget every gripper picture logged so far?\n\nDo this after changing the gripper or moving a marker; then run the model sweep again.')) return;
      run('forget', A.api.post('/api/vision/forget', {}));
    }
    function setExt() { run('ids', A.api.post('/api/vision/ids', { extender: v.extId === '' ? null : +v.extId })); }
    function centre() {
      run('centre', A.api.post('/api/vision/center', {}), function (r) {
        var last = r.log && r.log[r.log.length - 1];
        A.toast(last ? last.what + ': ' + last.result : 'done', last && /on target|nudged/.test(last.result) ? 'good' : 'warn');
      });
    }
    function sweepText() {
      var n = +v.levels;
      return 'The gripper goes to ' + (n > 1 ? n + ' heights, from the travel height down to Z ' + Z_LOW : 'Z ' + Z_LOW) +
        '. At each height Z moves once and it visits a1, h1, h8, a8, d4 and e5 there, no lifting between squares, while the camera watches its markers.';
    }
    function auto() {
      if (!(+v.levels >= 2)) { A.toast('Heights: 2 or more (the jaw height comes from the parallax between heights)', 'warn'); return; }
      var n = v.squares === 'all' ? 64 : 9;
      if (!window.confirm('Run the whole camera calibration on the REAL robot?\n\nIt first homes all axes (Z first; this also clears an alarm).\n\n' + sweepText() +
        '\n\nThen, if the gripper model fits, it centres the jaws on ' + n + ' squares at Z ' + Z_LOW + ' and writes the new calibration to the Uno.' +
        '\n\nThe board must be CLEAR.')) return;
      run('auto', A.api.post('/api/vision/calibrate', { mode: 'auto', levels: +v.levels, forget: v.forget,
        squares: v.squares, table: v.table, tol_mm: +v.tol, lift: false }));
    }
    function sweep() {
      if (!(+v.levels >= 2)) { A.toast('Heights: 2 or more (the jaw height comes from the parallax between heights)', 'warn'); return; }
      if (!window.confirm('Run only the model sweep on the REAL robot?\n\nIt first homes all axes (Z first; this also clears an alarm).\n\n' + sweepText() + '\n\nThe board must be CLEAR.')) return;
      run('sweep', A.api.post('/api/vision/calibrate', { mode: 'model', levels: +v.levels, forget: v.forget }));
    }
    function start() {
      var n = v.squares === 'all' ? 64 : 9;
      if (!window.confirm('Start the camera calibration on the REAL robot?\n\nThe gripper visits ' + n + ' squares at its current height (Z ' + (vi.z != null ? vi.z : '?') +
        ') and the camera centres it on each, then the new calibration is written to the Uno.' +
        (v.lift ? '' : '\n\nIt stays at this height between squares: the board must be CLEAR.'))) return;
      run('start', A.api.post('/api/vision/calibrate', { squares: v.squares, lift: v.lift, table: v.table, tol_mm: +v.tol }));
    }
    function stop() { A.api.post('/api/vision/calibrate/stop', {}).then(again); }
    var ph = CAM_PHASE[s.phase] || (running ? ['accent', s.phase] : CAM_PHASE.idle);
    var f = vi.fit || null, mdl = vi.model || {}, mk = vi.markers || [], taught = vi.taught || [], res = s.result, pr = s.progress || [0, 0];
    var trusted = !!vi.trusted_here, dis = !real || running || !!busy[0] || !!p.busy;
    var last = vi.last;
    var kv = function (rows) {
      return h('div', { className: 'adm-kv', style: { marginTop: 8 } }, rows.filter(Boolean).map(function (r) {
        return [h('span', { key: r[0] }, r[0]), h('span', { key: r[0] + 'v' }, String(r[1]))];
      }));
    };
    return h(C.Card, { index: '14', className: 'adm-calcard', eyebrow: 'Closed loop', title: 'Camera calibration', order: 14,
      actions: h(C.Badge, { tone: ph[0] }, ph[1]) },
      h('p', { className: 'adm-hint' }, 'The camera tracks every gripper marker as one rigid body (positions from the gripper\'s CAD, gripper_body.json) and works out where the jaw centre is in 3D, ',
        'then nudges it onto each square\'s centre. ',
        real ? h('b', null, 'Real robot only.') : h('b', null, 'Switch to the real robot to use it.')),

      h('div', { className: 'adm-mini', style: { marginTop: 12 } }, '1 · Gripper model'),
      h('div', { className: 'adm-row', style: { marginTop: 6, gap: 6, flexWrap: 'wrap' } },
        mk.map(function (m) {
          return h(C.Badge, { key: m.role, tone: m.id == null ? 'warn' : 'neutral' }, m.role + ' #' + (m.id == null ? '?' : m.id));
        }),
        h('span', { className: 'adm__sp' }),
        h(C.Badge, { tone: f && f.ok ? (trusted ? 'good' : 'warn') : 'warn' },
          f && f.ok ? (trusted ? 'calibrated at this Z' : 'outside the calibrated Z range') : 'not calibrated')),
      kv([
        ['jaw tips at Z 0', mdl.h0 == null ? '–' : (+mdl.h0).toFixed(1) + ' mm above the mat' + (f && f.h0_std_mm != null ? ' (±' + f.h0_std_mm + ')' : '')],
        ['Z steps per mm', mdl.mm_per_step ? (1 / mdl.mm_per_step).toFixed(2) : '–'],
        vi.z_touch != null ? ['tips would touch the mat', 'Z ' + vi.z_touch] : null,
        vi.z != null ? ['here', 'Z ' + vi.z + (vi.tcp_h_here != null ? ' · tips ' + vi.tcp_h_here + ' mm above the mat' : '')] : null,
        f ? ['fit', f.n_obs + ' pictures at ' + f.n_sites + ' places · ' + f.rms_px + ' px RMS · tilt ' + f.tilt_deg + '° · ' + f.multi_marker_pictures + ' with 2+ markers'] : null,
        ['taught', (taught.length ? taught.map(function (t) { return (t.square || '?') + ' @Z' + t.z; }).join(', ') : 'none') + (f && f.n_touch ? ' · touch ✓' : '')],
        ['jaw point', vi.tcp_taught ? 'taught by hand (the jaw offset is no longer added to the camera target)' : 'not taught: the camera aims at square + jaw offset'],
        ['slip now', vi.slip_steps ? vi.slip_steps[0] + ', ' + vi.slip_steps[1] + ' steps (the camera\'s last correction; cleared on homing)' : '–'],
        ['mat pose', vi.board_pose_t ? 'measured ' + new Date(vi.board_pose_t * 1000).toLocaleString() : 'saved (old)'],
        last ? ['last look', last.error ? last.error : (last.mat[0].toFixed(1) + ', ' + last.mat[1].toFixed(1) + ' mm · ' + (last.markers || []).join(' + '))] : null
      ]),
      f && !f.ok && f.why ? h('div', { className: 'adm-hint', style: { marginTop: 6 } }, 'Next: ' + f.why) : null,
      h('div', { className: 'adm-row', style: { marginTop: 10, gap: 8, flexWrap: 'wrap', alignItems: 'flex-end' } },
        h(C.Field, { label: 'Lowest Z', unit: 'steps', type: 'number', value: Z_LOW, disabled: true }),
        h(C.Field, { label: 'Heights', type: 'number', min: 2, value: v.levels, disabled: running, onChange: function (e) { setO('levels', e.target.value); } }),
        h(C.Toggle, { checked: v.forget, disabled: running, onChange: function () { setO('forget', !v.forget); }, label: 'Forget older pictures', hint: 'New gripper or a moved marker' })),
      h('div', { className: 'adm-row', style: { marginTop: 8, gap: 6, flexWrap: 'wrap' } },
        h(C.Button, { size: 'sm', variant: 'primary', disabled: dis, onClick: auto }, busy[0] === 'auto' ? 'Starting…' : 'Run camera calibration'),
        h(C.Button, { size: 'sm', variant: 'secondary', disabled: dis, onClick: sweep }, busy[0] === 'sweep' ? 'Starting…' : 'Model sweep only')),
      h('div', { className: 'adm-row', style: { marginTop: 6, gap: 6, flexWrap: 'wrap' } },
        h(C.Button, { size: 'sm', variant: 'ghost', disabled: dis, onClick: measure }, busy[0] === 'measure' ? 'Looking…' : 'Measure now'),
        h(C.Button, { size: 'sm', variant: 'ghost', disabled: running || !!busy[0], onClick: refit }, busy[0] === 'fit' ? 'Fitting…' : 'Refit'),
        h(C.Button, { size: 'sm', variant: 'ghost', disabled: running || !!busy[0], onClick: forget }, 'Forget pictures'),
        h(C.Button, { size: 'sm', variant: 'ghost', disabled: dis, onClick: function () { teach('a1'); } }, 'Jaws on a1 ✓'),
        h(C.Button, { size: 'sm', variant: 'ghost', disabled: dis, onClick: function () { teach('h8'); } }, 'Jaws on h8 ✓'),
        h(C.Button, { size: 'sm', variant: 'ghost', disabled: dis, onClick: function () { teach(''); } }, busy[0] === 'teach' ? 'Teaching…' : 'Jaws centred here ✓'),
        h(C.Button, { size: 'sm', variant: 'ghost', disabled: !real || running || !!busy[0], onClick: remeasure }, busy[0] === 'pose' ? 'Measuring…' : 'Re-measure mat'),
        h('span', { className: 'adm__sp' }),
        h(C.Field, { label: 'Extender ID', type: 'number', value: v.extId, placeholder: 'learn', disabled: running, onChange: function (e) { setO('extId', e.target.value); } }),
        h(C.Button, { size: 'sm', variant: 'ghost', disabled: running || !!busy[0], onClick: setExt }, 'Set')),
      h('p', { className: 'adm-hint', style: { marginTop: 6 } }, 'Board clear: press Run camera calibration. It homes all axes first (no need to unlock or home by hand), then sweeps the gripper through the heights down to Z ' + Z_LOW +
        ' (one height at a time, no lifting), fits the gripper model (marker IDs, tilt, Z scale, jaw height from the parallax between heights), then calibrates the board at Z ' + Z_LOW +
        ' with the options below. Heights: 2 or more (4 is a good default). Jaws on a1 / h8 are optional: centre the jaws on that square by eye and press to fine-tune the jaw offset.'),

      h('div', { className: 'adm-mini', style: { marginTop: 14 } }, '2 · Calibrate the board'),
      h('div', { className: 'adm-stack', style: { marginTop: 6, gap: 10 } },
        h('div', { className: 'adm-row' }, h('span', { className: 'adm-mini' }, 'Squares'),
          h(C.SegmentedControl, { label: 'Squares', options: [{ value: 'all', label: 'All 64' }, { value: 'grid', label: '3 × 3 grid' }], value: v.squares,
            onChange: function (x) { if (!running) setO('squares', x); } })),
        h(C.Toggle, { checked: v.lift, disabled: running, onChange: function () { setO('lift', !v.lift); }, label: 'Lift between squares', hint: 'Slower; needed if pieces are on the board' }),
        h(C.Toggle, { checked: v.table, disabled: running || v.squares !== 'all', onChange: function () { setO('table', !v.table); }, label: 'Per-square corrections', hint: 'What the straight grid misses on each square (all 64 only)' }),
        h(C.Field, { label: 'Centre within', unit: 'mm', type: 'number', value: v.tol, disabled: running, onChange: function (e) { setO('tol', e.target.value); } })),
      h('div', { className: 'adm-row', style: { marginTop: 14 } },
        running ? h(C.Button, { variant: 'danger', onClick: stop }, 'Stop')
          : h(C.Button, { variant: 'secondary', onClick: start, disabled: dis || !trusted }, 'Board only, at this Z'),
        h(C.Button, { variant: 'ghost', onClick: centre, disabled: dis }, busy[0] === 'centre' ? 'Centring…' : 'Centre here'),
        h('span', { className: 'adm__sp' }),
        running || pr[1] ? h('span', { className: 'adm-hint' }, pr[0] + ' / ' + pr[1] + (res && res.mode === 'model' || /Z /.test(s.phase || '') ? ' stops' : ' squares')) : null),
      running && pr[1] ? h('div', { style: { marginTop: 8, height: 6, borderRadius: 3, background: 'var(--line, rgba(127,127,127,.25))', overflow: 'hidden' } },
        h('div', { style: { width: (100 * pr[0] / pr[1]) + '%', height: '100%', background: 'var(--accent, #4a8)', transition: 'width .3s' } })) : null,
      (s.lines || []).length ? h('div', { className: 'adm-results adm-callog', ref: logRef }, s.lines.map(function (t, i) {
        var cls = /^✖|fail|error|not in view|^next/i.test(t) ? 'bad' : /^✔|saved/i.test(t) ? 'ok' : /^■|^Camera calibration|^Model sweep|^grid fit|^fit:|^check/.test(t) ? 'head' : '';
        return h('div', { key: i, className: cls }, t);
      })) : null,
      res && !running && res.mode !== 'model' ? kv(
        [['squares', res.squares], ['fit RMS', res.fit_rms_mm + ' mm'], ['fit worst', res.fit_worst_mm + ' mm'],
         ['repeatability', res.repeatability_mm == null ? '–' : res.repeatability_mm + ' mm'], ['axis angle', res.angle_deg + '°'],
         ['open-loop check', Object.keys(res.check_mm || {}).map(function (k) { return k + ' ' + res.check_mm[k]; }).join(' · ') + ' mm'],
         ['a1 / h8', JSON.stringify(res.new.a1) + ' / ' + JSON.stringify(res.new.h8)], ['was', JSON.stringify(res.old.a1) + ' / ' + JSON.stringify(res.old.h8)],
         ['per-square table', res.table ? 'saved' : 'no']]) : null);
  }

  /* ------------------------------------------------------------ ArUco detector */
  function ArucoCard(p) {
    var live = useState(false), res = useState(null), busy = useState(false);
    var hasCam = p.game && p.game.has_camera;
    function detect() {
      busy[1](true);
      A.api.get('/api/aruco').then(function (r) { res[1](r); if (r && r.ok === false) A.toast(r.message, 'warn'); })
        .catch(function (e) { A.toast(e.message, 'warn'); }).then(function () { busy[1](false); });
    }
    var cs = useCalib();
    useEffect(function () { if (cs.st && cs.st.running) live[1](true); }, [cs.st && cs.st.running]);
    var r = res[0], ms = (r && r.markers) || [];
    var COLS = 'abcdefghijkl';
    return h(C.Card, { index: '13', eyebrow: 'ArUco', title: 'Marker detector', order: 13,
      actions: h('div', { className: 'adm-row' },
        h(C.Toggle, { checked: live[0], onChange: function () { live[1](!live[0]); }, label: 'Live' }),
        h(C.Button, { size: 'sm', variant: 'strong', onClick: detect, disabled: busy[0] }, busy[0] ? 'Detecting…' : 'Detect')) },
      h('div', { className: 'adm-feed' },
        !hasCam ? h('div', { className: 'app-live__nocam' }, h('b', null, 'No camera'), h('span', null, p.game ? p.game.camera : ''))
          : live[0] ? h('img', { src: '/aruco.mjpg', alt: 'ArUco markers in the camera picture' })
          : h('div', { className: 'app-live__nocam' }, h('b', null, 'Markers'), h('span', null, 'Turn on Live to see every marker outlined, or press Detect.'))),
      h('div', { className: 'adm-row', style: { marginTop: 10, gap: 6 } },
        h(C.Badge, { tone: 'accent' }, 'corner 0–3'), h(C.Badge, { tone: 'good' }, 'gripper 4 · 6 · extender'),
        r ? h(C.Badge, { tone: r.mat ? 'good' : 'warn' }, r.mat ? 'mat located' : 'mat not located (need 3 corners)') : null,
        r && r.camera_height_mm ? h('span', { className: 'adm-hint' }, 'camera ' + Math.round(r.camera_height_mm) + ' mm above the mat') : null),
      r ? (ms.length ? h('table', { className: 'adm-table' },
        h('thead', null, h('tr', null, ['ID', 'Role', 'Centre px', 'On mat mm', 'Height', 'Cell'].map(function (t) { return h('th', { key: t }, t); }))),
        h('tbody', null, ms.map(function (m) {
          return h('tr', { key: m.id },
            h('td', null, h('b', null, '#' + m.id)),
            h('td', null, h(C.Badge, { tone: m.role === 'corner' ? 'accent' : m.role === 'gripper' ? 'good' : 'neutral' }, m.role)),
            h('td', null, m.center.map(function (x) { return Math.round(x); }).join(', ')),
            h('td', null, m.mat_xy ? m.mat_xy.map(function (x) { return x.toFixed(1); }).join(', ') : '–'),
            h('td', null, m.height_mm != null ? m.height_mm.toFixed(1) + ' mm' : '–'),
            h('td', null, m.cell && m.cell[0] >= 0 && m.cell[0] < 12 && m.cell[1] >= 0 && m.cell[1] < 8 ? COLS[m.cell[0]] + (m.cell[1] + 1) : '–'));
        })))
        : h('p', { className: 'adm-hint', style: { marginTop: 10 } }, 'No markers found in this picture.')) : null,
      r ? h('p', { className: 'adm-hint', style: { marginTop: 8 } }, 'Picture ' + r.size.join(' × ') + ' · intrinsics ' + r.intrinsics) : null);
  }

  /* ------------------------------------------------------------ page */
  var SECTIONS = [{ value: 'all', label: 'All' }, { value: 'motion', label: 'Motion' }, { value: 'setup', label: 'Setup' }, { value: 'vision', label: 'Vision' }, { value: 'tests', label: 'Tests' }, { value: 'game', label: 'Game' }];
  function g2(cls, a, b) { return h('div', { className: cls }, a, b); }
  function layout(sec, c) {
    var L = function (k) { return h(LiveCard, Object.assign({ key: k }, c)); };
    if (sec === 'motion') return [L('l'), h(AxesCard, Object.assign({ key: 'a' }, c)), g2('adm-g2b', h(GripperCard, c), h(MotorsCard, c)), h(LimitsCard, { key: 's' })];
    if (sec === 'setup') return [g2('adm-g2b', h(SourceCard, c), h(CalibrationCard, c)), g2('adm-g2b', h(CamCalCard, c), h(GantryCalCard, c)), h(ArucoCard, Object.assign({ key: 'ar' }, c)), h(LimitsCard, { key: 's' })];
    if (sec === 'vision') return [g2('adm-g2b', h(VisionCard, c), h(PiecesCard)), g2('adm-g2b', h(ArucoCard, c), h(CamCalCard, c)), g2('adm-g2b', h(GantryCalCard, c), h(CalibrationCard, c))];
    if (sec === 'tests') return [h(TestsCard, Object.assign({ key: 't' }, c)), h(ConsoleCard, { key: 'c' })];
    if (sec === 'game') return [g2('adm-g2b', h(GameCard, c), h(ConsoleCard))];
    return [
      h('div', { key: 1, className: 'adm-g2' }, h('div', { className: 'adm-col' }, h(SourceCard, c), h(LimitsCard)), L('l')),
      h(AxesCard, Object.assign({ key: 2 }, c)),
      h('div', { key: 3, className: 'adm-g2b' }, h(GripperCard, c), h(MotorsCard, c)),
      h('div', { key: 4, className: 'adm-g2b' }, h(CalibrationCard, c), h(VisionCard, c)),
      h('div', { key: 45, className: 'adm-g2b' }, h(GantryCalCard, c), h(ArucoCard, c)),
      h('div', { key: 46, className: 'adm-g2b' }, h(CamCalCard, c), h(PiecesCard)),
      h(TestsCard, Object.assign({ key: 5 }, c)),
      h('div', { key: 6, className: 'adm-g2b' }, h(GameCard, c), h(ConsoleCard))];
  }
  function Admin() {
    var g = A.useGame(), game = g.game;
    A.useMachine();
    var calSt = useCal(), cal = calSt[0];
    var sec = useState('all');
    var busy = game && game.gantry && game.gantry.busy;
    jog.busy = !!busy;
    useEffect(function () { if (busy) stopAllJogs(); }, [!!busy]);
    var state = M.lastAt ? M.state : A.machineState(game);
    var lastMode = useRef(null);
    useEffect(function () { var m = game && game.mode; if (m && lastMode.current && m !== lastMode.current) calSt[2](); lastMode.current = m; }, [game && game.mode]);
    var common = { game: game, busy: busy, cal: cal, setCal: calSt[1], reload: calSt[2] };
    return h(React.Fragment, null,
      h(C.Intro, { sub: 'Admin' }),
      h(C.AppBar, { role: 'admin', status: A.PILL[state] || 'offline', animateLogo: true, engaged: state === 'ALARM',
        onEstop: function () { if (state === 'ALARM') A.send('unlock'); else A.estop(); } },
        h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { A.send('home all'); } }, 'Home all'),
        h(C.Button, { size: 'sm', variant: 'ghost', onClick: function () { A.send('stop'); } }, 'Stop'),
        h(A.ThemeButton),
        h('a', { href: '/', className: 'app-link' }, h(C.Button, { size: 'sm', variant: 'ghost', tabIndex: -1 }, 'Player view'))),
      !g.online && game ? h('div', { className: 'app-offline' }, 'Lost the robot server - reconnecting…') : null,
      h('main', { className: 'adm' },
        h('div', { className: 'adm__title' },
          h('h1', null, 'Robot ', h('em', null, 'control')),
          h(C.Badge, { tone: game && game.mode === 'real' ? 'crit' : 'accent' }, game && game.mode === 'real' ? 'REAL ROBOT' : 'SIMULATOR'),
          h('span', { className: 'adm__sp' }),
          h(C.Button, { size: 'sm', variant: 'strong', onClick: function () { sec[1]('setup'); setTimeout(function () { var el = document.querySelector('.adm-calcard'); if (el) el.scrollIntoView({ behavior: 'smooth', block: 'start' }); }, 60); } }, 'Calibrate'),
          h(C.SegmentedControl, { label: 'Sections', options: SECTIONS, value: sec[0], onChange: sec[1] })),
        state === 'ALARM' ? h(C.Banner, { tone: 'alarm', title: 'Alarm' + (M.alarm ? ': ' + M.alarm : ''), action: h(C.Button, { size: 'sm', variant: 'strong', onClick: function () { A.send('unlock'); } }, 'Unlock') }, 'Motion is locked. Check the machine, then unlock and home.') : null,
        busy ? h('div', { className: 'adm-busy' }, h(C.Banner, { tone: 'task', title: 'The game is using the robot', action: h(C.Button, { size: 'sm', variant: 'danger', onClick: A.estop }, 'E-STOP') }, String(busy) + ' - manual commands wait until it finishes.')) : null,
        layout(sec[0], common)),
      h(A.Toaster));
  }

  ReactDOM.createRoot(document.getElementById('root')).render(h(Admin));
})();
