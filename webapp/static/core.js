/* CSE Chess - shared runtime for the player page and the admin panel.
   Talks to game_server.py: /api/state (polled), /api/serial/events + /api/serial/send (the Uno),
   /api/pose/events (3D twin), and the MJPEG camera streams.
   Exposes window.CSEApp. Needs React 18 and window.CSEChess (cse-ds.js). */
(function () {
  'use strict';
  var React = window.React, h = React.createElement;
  var useState = React.useState, useEffect = React.useEffect, useRef = React.useRef, useReducer = React.useReducer;
  var C = window.CSEChess;

  function cx() { return Array.prototype.filter.call(arguments, Boolean).join(' '); }
  function pad(n) { return (n < 10 ? '0' : '') + n; }
  function now() { var d = new Date(); return pad(d.getHours()) + ':' + pad(d.getMinutes()) + ':' + pad(d.getSeconds()); }

  /* ------------------------------------------------------------ theme */
  var THEME_KEY = 'cse-chess-theme';
  function systemTheme() { return window.matchMedia && matchMedia('(prefers-color-scheme: dark)').matches ? 'night' : 'paper'; }
  function getTheme() { try { return localStorage.getItem(THEME_KEY) || systemTheme(); } catch (e) { return systemTheme(); } }
  function applyTheme(t) {
    document.documentElement.dataset.theme = t;
    window.dispatchEvent(new CustomEvent('cse-theme', { detail: t }));
  }
  applyTheme(getTheme());
  function useTheme() {
    var st = useState(getTheme());
    function set(t) { try { localStorage.setItem(THEME_KEY, t); } catch (e) {} applyTheme(t); st[1](t); }
    return [st[0], function () { set(st[0] === 'night' ? 'paper' : 'night'); }];
  }
  function ThemeButton() {
    var t = useTheme();
    return h(C.Button, { size: 'sm', variant: 'ghost', onClick: t[1], 'aria-label': 'Switch to ' + (t[0] === 'night' ? 'light' : 'dark') + ' theme', title: 'Theme' },
      h('span', { className: 'app-theme-ico', 'aria-hidden': true }, t[0] === 'night' ? '☀' : '☾'));
  }

  /* ------------------------------------------------------------ toasts */
  var toastSubs = new Set(), toastSeq = 0;
  function toast(text, tone, ms) {
    var t = { id: ++toastSeq, text: String(text), tone: tone || 'neutral' };
    toastSubs.forEach(function (f) { f(t, ms || (tone === 'crit' ? 5000 : 3000)); });
  }
  function Toaster() {
    var st = useState([]);
    useEffect(function () {
      function add(t, ms) {
        st[1](function (l) { return l.concat([t]).slice(-4); });
        setTimeout(function () { st[1](function (l) { return l.filter(function (x) { return x.id !== t.id; }); }); }, ms);
      }
      toastSubs.add(add);
      return function () { toastSubs.delete(add); };
    }, []);
    return h('div', { className: 'app-toasts', role: 'status', 'aria-live': 'polite' },
      st[0].map(function (t) { return h('div', { key: t.id, className: 'app-toast app-toast--' + t.tone }, t.text); }));
  }

  /* ------------------------------------------------------------ HTTP */
  function errText(r) {
    return r.text().then(function (t) {
      try { var j = JSON.parse(t); if (j && j.message) return j.message; } catch (e) {}
      return (t || ('HTTP ' + r.status)).replace(/^busy - /, 'Busy: ');
    });
  }
  var api = {
    get: function (path) {
      return fetch(path, { cache: 'no-store' }).then(function (r) {
        if (!r.ok) return errText(r).then(function (m) { throw new Error(m); });
        var ct = r.headers.get('Content-Type') || '';
        return ct.indexOf('json') >= 0 ? r.json() : r.text();
      });
    },
    post: function (path, body) {
      return fetch(path, { method: 'POST', body: typeof body === 'string' ? body : JSON.stringify(body || {}) }).then(function (r) {
        if (!r.ok) return errText(r).then(function (m) { throw new Error(m); });
        var ct = r.headers.get('Content-Type') || '';
        return ct.indexOf('json') >= 0 ? r.json() : r.text();
      });
    },
  };
  // fire-and-report: shows a toast on failure, resolves to the result or null
  function act(promise, okText) {
    return promise.then(function (r) { if (okText) toast(okText, 'good'); return r; })
      .catch(function (e) { toast(e.message, 'crit'); return null; });
  }

  /* ------------------------------------------------------------ game state (polled) */
  var gameStore = { data: null, online: false, subs: new Set(), timer: null, fast: false };
  function pollGame() {
    fetch('/api/state', { cache: 'no-store' }).then(function (r) { return r.json(); })
      .then(function (d) { gameStore.data = d; gameStore.online = true; })
      .catch(function () { gameStore.online = false; })
      .then(function () {
        gameStore.subs.forEach(function (f) { f(); });
        gameStore.timer = setTimeout(pollGame, document.hidden ? 2500 : 700);
      });
  }
  function refreshGame() { clearTimeout(gameStore.timer); pollGame(); }
  function useGame() {
    var f = useReducer(function (x) { return x + 1; }, 0)[1];
    useEffect(function () {
      gameStore.subs.add(f);
      if (!gameStore.timer) pollGame();
      return function () { gameStore.subs.delete(f); };
    }, []);
    return { game: gameStore.data, online: gameStore.online };
  }
  // plain subscription for non-React code (the 3D twin): fn(game) after every poll
  function onGame(fn) {
    var w = function () { if (gameStore.data) fn(gameStore.data); };
    gameStore.subs.add(w);
    if (!gameStore.timer) pollGame(); else w();
    return function () { gameStore.subs.delete(w); };
  }
  // the machine state the game server last saw (enough for the player page)
  function machineState(game) {
    var st = game && game.gantry && game.gantry.status;
    return st && st.state ? String(st.state).toUpperCase() : 'OFFLINE';
  }
  var PILL = { IDLE: 'idle', RUN: 'run', HOME: 'home', ALARM: 'alarm', OFFLINE: 'offline' };

  /* ------------------------------------------------------------ the Uno (serial relay) */
  var AXL = ['x', 'y', 'z'];
  var M = {
    state: 'OFFLINE', pos: [0, 0, 0], tgt: [0, 0, 0], vel: [0, 0, 0], lim: [false, false, false], xlim: [false, false],
    limEnd: ['', '', ''], homed: [false, false, false], grip: null, gripOn: false, en: false, gripSw: [false, false],
    cfg: null, boot: '', drift: [null, null, null], alarm: '', lastAt: 0,
  };
  var serial = { es: null, lines: [], seq: 0, subs: new Set(), waiters: new Set(), connected: false };

  function parseStatus(line) {
    var p = line.split(' ');
    if (p.length < 16) return;
    var n = function (k) { return Number(p[k]); };
    M.state = p[1];
    M.pos = [n(2), n(3), n(4)]; M.tgt = [n(5), n(6), n(7)]; M.vel = [n(8), n(9), n(10)];
    var L = n(11);
    M.lim = [0, 1, 2].map(function (i) { return !!((L >> i) & 1); });
    M.xlim = [!!(L & 8), !!(L & 16)];
    M.limEnd = [0, 1, 2].map(function (i) { return !M.lim[i] ? '' : L & (32 << i) ? '−' : L & (256 << i) ? '+' : '?'; });
    M.homed = [0, 1, 2].map(function (i) { return !!((n(12) >> i) & 1); });
    M.grip = n(13); M.gripOn = p[14] === '1'; M.en = p[15] === '1';
    M.gripSw = [!!(n(16) & 1), !!(n(16) & 2)];
    M.lastAt = Date.now();
    if (M.state !== 'ALARM') M.alarm = '';
  }
  function parseCfg(line) {
    var p = line.split(' ');
    var cfg = M.cfg ? { ax: M.cfg.ax.slice(), g: M.cfg.g } : { ax: [{}, {}, {}], g: {} };
    if (p[1] === 'G') cfg.g = { open: +p[2], close: +p[3], speed: +p[4] };
    else {
      var i = ['X', 'Y', 'Z'].indexOf(p[1]);
      if (i < 0) return;
      cfg.ax[i] = { speed: +p[2], accel: +p[3], hspeed: +p[4], travel: +p[5], backoff: +p[6], hdir: +p[7], inv: +p[8], nc: +p[9], home: +p[10] };
    }
    M.cfg = cfg;
  }
  function logLine(dir, text) {
    serial.lines.push({ t: now(), dir: dir, text: text });
    if (serial.lines.length > 400) serial.lines.splice(0, serial.lines.length - 400);
  }
  function onSerialLine(line) {
    if (!line) return;
    if (line.indexOf('@S ') === 0) parseStatus(line);
    else {
      if (line.indexOf('@C ') === 0) parseCfg(line);
      else if (line.indexOf('@BOOT') === 0) { M.boot = line.slice(6); M.drift = [null, null, null]; }
      else if (line.indexOf('@HOME ') === 0) {
        var p = line.split(' '), i = ['X', 'Y', 'Z'].indexOf(p[1]);
        if (i >= 0 && p[2] === 'ok') M.drift[i] = p[3] === '-' ? null : +p[3];
        else if (i >= 0) toast('Homing ' + p[1] + ' failed: ' + p.slice(3).join(' '), 'crit');
      } else if (line.indexOf('@ALARM') === 0) M.alarm = line.slice(7);
      else if (line.indexOf('@ERR') === 0) toast(line.slice(5), 'warn');
      if (line !== '@OK jog') logLine(line.indexOf('@ERR') === 0 || line.indexOf('@ALARM') === 0 ? 'err' : 'rx', line);
    }
    serial.seq++;
    serial.waiters.forEach(function (w) { w(line); });
    scheduleNotify();
  }
  var notifyQueued = false;
  function scheduleNotify() {
    if (notifyQueued) return;
    notifyQueued = true;
    requestAnimationFrame(function () { notifyQueued = false; serial.subs.forEach(function (f) { f(); }); });
  }
  function connectSerial() {
    if (serial.es) return;
    serial.es = new EventSource('/api/serial/events');
    serial.es.onopen = function () { serial.connected = true; scheduleNotify(); };
    serial.es.onmessage = function (e) { serial.connected = true; onSerialLine(e.data); };
    serial.es.onerror = function () { if (serial.connected) logLine('sys', 'lost the server - retrying…'); serial.connected = false; scheduleNotify(); };
    setTimeout(function () { if (!M.cfg) { send('cfg', true); send('?', true); } }, 1500);
  }
  function useMachine() {
    var f = useReducer(function (x) { return x + 1; }, 0)[1];
    useEffect(function () { connectSerial(); serial.subs.add(f); return function () { serial.subs.delete(f); }; }, []);
    return M;
  }
  // raw text to the Uno (a newline is added); resolves true when the server took it
  function send(text, quiet) {
    var body = text === '!' ? '!' : text + '\n';
    if (!quiet && text !== '?') { logLine('tx', text); scheduleNotify(); }
    return fetch('/api/serial/send', { method: 'POST', body: body }).then(function (r) {
      if (r.ok) return true;
      return r.text().then(function (t) { toast(r.status === 409 ? t.replace(/^busy - /, 'Robot busy: ') : 'Server: ' + t, 'warn'); return false; });
    }).catch(function (e) { toast('Send failed: ' + e.message, 'crit'); return false; });
  }
  function estop() { send('!'); toast('Emergency stop', 'crit'); }

  /* ------------------------------------------------------------ sequences (admin tests, settings writes) */
  var task = { cur: null, subs: new Set() };
  function taskNotify() { task.subs.forEach(function (f) { f(); }); }
  function waitFor(pred, timeout) {
    return new Promise(function (resolve, reject) {
      var timer, w = function (line) {
        var r;
        try { r = pred(line); } catch (e) { done(); reject(e); return; }
        if (r) { done(); resolve(r); }
      };
      function done() { clearTimeout(timer); serial.waiters.delete(w); if (task.cur) task.cur.abortFns.delete(onAbort); }
      function onAbort() { done(); reject(new Error('aborted')); }
      timer = setTimeout(function () { done(); reject(new Error('timed out')); }, timeout || 60000);
      serial.waiters.add(w);
      if (task.cur) task.cur.abortFns.add(onAbort);
    });
  }
  function checkAbort() { if (task.cur && task.cur.aborted) throw new Error('aborted'); }
  function cmd(text) {
    checkAbort();
    var p = waitFor(function (l) {
      if (l.indexOf('@OK') === 0) return true;
      if (l.indexOf('@ERR') === 0) throw new Error(l.slice(5));
      if (l.indexOf('@ALARM') === 0) throw new Error('alarm: ' + l.slice(7));
      return false;
    }, 5000);
    send(text);
    return p;
  }
  function waitIdle(timeout) {
    return waitFor(function (l) {
      if (l.indexOf('@ALARM') === 0) throw new Error('alarm: ' + l.slice(7));
      if (l.indexOf('@HOME') === 0 && l.indexOf(' fail ') > 0) throw new Error(l.slice(1));
      if (l.indexOf('@S ') !== 0) return false;
      var st = l.split(' ')[1];
      if (st === 'ALARM') throw new Error('machine is in ALARM');
      return st === 'IDLE';
    }, timeout || 300000);
  }
  function sleep(ms) { return new Promise(function (r) { setTimeout(r, ms); }).then(checkAbort); }
  function moveAbs(v) {
    var parts = [];
    for (var i = 0; i < 3; i++) if (v[AXL[i]] != null) parts.push(AXL[i] + ' ' + Math.round(v[AXL[i]]));
    if (!parts.length) return Promise.resolve();
    return cmd('move ' + parts.join(' ')).then(function () { return waitIdle(); });
  }
  function homeAxis(i) {
    var res = waitFor(function (l) {
      if (l.indexOf('@HOME ' + 'XYZ'[i] + ' ok') === 0) return l.split(' ')[3] || '-';
      if (l.indexOf('@HOME ' + 'XYZ'[i] + ' fail') === 0) throw new Error(l.slice(1));
      return false;
    }, 600000);
    res.catch(function () {});
    return cmd('home ' + AXL[i]).then(function () { return res; }).then(function (d) {
      return waitIdle().then(function () { return d === '-' ? null : Number(d); });
    });
  }
  function runTask(name, fn, isBusy) {
    if (task.cur) { toast('“' + task.cur.name + '” is still running', 'warn'); return Promise.resolve(); }
    if (isBusy) { toast('The game is moving the robot - wait, or press E-STOP', 'warn'); return Promise.resolve(); }
    task.cur = { name: name, aborted: false, abortFns: new Set() };
    taskNotify();
    logLine('sys', '▶ ' + name);
    return Promise.resolve().then(fn).then(function () {
      logLine('sys', '✔ ' + name + ' finished');
    }).catch(function (e) {
      if (e.message === 'aborted') logLine('sys', '■ ' + name + ' aborted');
      else { logLine('err', '✖ ' + name + ': ' + e.message); toast(name + ': ' + e.message, 'crit'); }
    }).then(function () { task.cur = null; taskNotify(); scheduleNotify(); });
  }
  function abortTask() {
    if (!task.cur) return;
    task.cur.aborted = true;
    task.cur.abortFns.forEach(function (f) { f(); });
    send('stop');
  }
  function useTask() {
    var f = useReducer(function (x) { return x + 1; }, 0)[1];
    useEffect(function () { task.subs.add(f); return function () { task.subs.delete(f); }; }, []);
    return task.cur;
  }

  /* ------------------------------------------------------------ 3D twin pose (shared stream) */
  var poseStore = { es: null, pose: null, at: 0, subs: new Set(), users: 0 };
  function connectPose() {
    if (poseStore.es) return;
    poseStore.es = new EventSource('/api/pose/events');
    poseStore.es.onmessage = function (e) {
      try { poseStore.pose = JSON.parse(e.data); poseStore.at = performance.now(); } catch (err) { return; }
      poseStore.subs.forEach(function (f) { f(poseStore.pose); });
    };
  }
  function onPose(f) { connectPose(); poseStore.subs.add(f); return function () { poseStore.subs.delete(f); }; }
  function usePose(throttleMs) {
    var st = useState(poseStore.pose);
    useEffect(function () {
      var last = 0;
      return onPose(function (p) {
        var t = performance.now();
        if (t - last < (throttleMs || 150)) return;
        last = t; st[1](p);
      });
    }, []);
    return st[0];
  }

  /* ------------------------------------------------------------ LiveView: 3D twin / camera */
  function waitTwin() {
    return new Promise(function (resolve, reject) {
      if (window.CSETwin) return resolve(window.CSETwin);
      var t = setTimeout(function () { reject(new Error('The 3D view needs three.js from cdn.jsdelivr.net - check the internet connection.')); }, 15000);
      window.addEventListener('cse-twin-ready', function () { clearTimeout(t); resolve(window.CSETwin); }, { once: true });
    });
  }
  function TwinMount(p) {
    var ref = useRef(null), ctl = useRef(null), err = useState(null), ready = useState(false);
    var pickRef = useRef(p.onPick);
    pickRef.current = p.onPick;
    useEffect(function () {
      var dead = false;
      waitTwin().then(function (T) {
        if (dead) return;
        return T.mount(ref.current, { pickable: !!p.pickable, onPick: function (n) { if (pickRef.current) pickRef.current(n); } })
          .then(function (c) { if (dead) { c.destroy(); return; } ctl.current = c; ready[1](true); });
      }).catch(function (e) { if (!dead) err[1](e.message); });
      return function () { dead = true; if (ctl.current) ctl.current.destroy(); ctl.current = null; };
    }, []);
    useEffect(function () { if (ctl.current && p.view) ctl.current.setView(p.view); }, [p.view, ready[0]]);
    return h('div', { className: 'app-twin', ref: ref },
      !ready[0] ? h('div', { className: 'app-twin__cover' }, err[0] ? h('span', null, err[0]) : h('span', { className: 'app-spinner', 'aria-label': 'Loading the 3D model' })) : null);
  }
  function Clock() {
    var t = useState(now());
    useEffect(function () { var id = setInterval(function () { t[1](now()); }, 1000); return function () { clearInterval(id); }; }, []);
    return h('span', null, t[0]);
  }
  var VIEWS = [{ value: 'front', label: 'Front' }, { value: 'cam', label: 'Cam' }, { value: 'iso', label: 'Iso' }, { value: 'follow', label: 'Follow' }];
  function LiveView(p) {
    var modeSt = useState(p.defaultMode || '3d');
    var mode = p.mode || modeSt[0];
    var view = useState('front');
    var pose = usePose(200);
    var live = pose && performance.now() - poseStore.at < 2000;
    var source = (pose && pose.mode) || p.source || 'sim';
    var camSrc = p.camSrc || '/mask.mjpg';
    var is3d = mode === '3d';
    var jaw = pose && pose.jaw;
    function setMode(v) { modeSt[1](v); if (p.onModeChange) p.onModeChange(v); }
    return h('div', { className: cx('cse-live', is3d ? 'cse-live--3d' : 'cse-live--camera', 'app-live', p.className), style: { height: p.height || 360 } },
      h('div', { className: 'cse-live__bar' },
        h(C.SegmentedControl, { label: 'Preview', options: [{ value: '3d', label: '3D twin' }, { value: 'camera', label: 'Camera' }], value: mode, onChange: setMode }),
        is3d && p.views !== false ? h(C.SegmentedControl, { label: 'View', className: 'app-live__views', options: VIEWS, value: view[0], onChange: view[1] }) : null,
        h('span', { className: 'cse-live__spacer' }),
        is3d ? h(C.StatusPill, { state: live ? 'live' : 'offline' }, live ? (source === 'real' ? 'LIVE · REAL' : 'LIVE · SIM') : 'NO SIGNAL')
             : h('span', { className: 'cse-live__rec' }, 'REC')),
      is3d ? h('div', { key: '3d', className: 'cse-live__view' }, h(TwinMount, { view: view[0], pickable: p.pickable, onPick: p.onPick }))
           : h('div', { key: 'cam:' + camSrc, className: 'cse-live__view' },
               h('div', { className: 'cse-live__cam' },
                 p.hasCamera === false ? h('div', { className: 'app-live__nocam' }, h('b', null, 'No camera'), h('span', null, p.cameraText || 'The server runs without a camera.'))
                   : h('img', { src: camSrc, alt: 'Overhead camera' }),
                 h('div', { className: 'cse-live__scan', 'aria-hidden': true }),
                 h('div', { className: 'cse-live__vignette', 'aria-hidden': true }),
                 ['tl', 'tr', 'bl', 'br'].map(function (k) { return h('i', { key: k, className: 'cse-live__corner ' + k }); }))),
      h('div', { className: 'cse-live__hud' },
        is3d ? (jaw ? h('span', null, 'x ', h('b', null, jaw[0].toFixed(1)), '  y ', h('b', null, jaw[1].toFixed(1)), '  h ', h('b', null, jaw[2].toFixed(1)), ' mm',
                         pose.nav && pose.nav.busy ? h('span', null, '  ·  → ', h('b', null, pose.nav.target)) : null)
                    : h('span', null, live ? 'waiting for position…' : 'no robot signal'))
             : h('span', null, (p.cameraText || 'CAM') + (p.fps ? ' · ' + p.fps + ' FPS' : '') + ' · ', h(Clock))));
  }

  /* ------------------------------------------------------------ misc helpers */
  function useKey(key, fn, deps) {
    useEffect(function () {
      function onKey(e) {
        var tag = (e.target && e.target.tagName) || '';
        if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || e.metaKey || e.ctrlKey || e.altKey) return;
        if (e.key === key || e.code === key) { e.preventDefault(); fn(e); }
      }
      window.addEventListener('keydown', onKey);
      return function () { window.removeEventListener('keydown', onKey); };
    }, deps || []);
  }
  // E-STOP on Escape, everywhere
  window.addEventListener('keydown', function (e) { if (e.key === 'Escape' && !e.repeat) estop(); });

  window.CSEApp = {
    h: h, cx: cx, api: api, act: act, toast: toast, Toaster: Toaster, ThemeButton: ThemeButton, useTheme: useTheme,
    useGame: useGame, onGame: onGame, refreshGame: refreshGame, machineState: machineState, PILL: PILL,
    M: M, serial: serial, useMachine: useMachine, send: send, estop: estop,
    cmd: cmd, waitIdle: waitIdle, sleep: sleep, moveAbs: moveAbs, homeAxis: homeAxis, runTask: runTask, abortTask: abortTask, useTask: useTask,
    logLine: logLine, usePose: usePose, onPose: onPose, LiveView: LiveView, useKey: useKey, now: now,
  };
})();
