/* CSE Chess - the player page. You play White against Stockfish; the robot plays Black on the real mat.
   Nothing to set up here: every manual setting lives on /admin. */
(function () {
  'use strict';
  var React = window.React, C = window.CSEChess, A = window.CSEApp, h = A.h;
  var useState = React.useState, useEffect = React.useEffect;

  var START_COUNT = { p: 8, n: 2, b: 2, r: 2, q: 1, k: 1 };
  function captured(fen) {
    var have = { w: {}, b: {} };
    (fen || '').split(' ')[0].replace(/[^a-zA-Z]/g, '').split('').forEach(function (ch) {
      var c = ch === ch.toUpperCase() ? 'w' : 'b', t = ch.toLowerCase();
      have[c][t] = (have[c][t] || 0) + 1;
    });
    var out = { w: [], b: [] };           // out.w = white pieces taken off the board
    ['q', 'r', 'b', 'n', 'p'].forEach(function (t) {
      ['w', 'b'].forEach(function (c) {
        for (var k = 0; k < Math.max(0, START_COUNT[t] - (have[c][t] || 0)); k++) out[c].push(t);
      });
    });
    return out;
  }

  var HEAD = {
    INIT: ['Getting', 'ready.'], BASELINE: ['Set up', 'the board.'], WAITING_HUMAN: ['Your', 'move.'],
    DETECTING: ['Reading', 'the board.'], CONFIRM: ['Is this', 'your move?'], ENGINE_THINKING: ['Robot is', 'thinking.'],
    ARM_MOVING: ["Robot's", 'move.'], ARM_WAITING: ['Robot', 'is calibrating.'], ARM_ERROR: ['Robot', 'stopped.'], WAIT_REBASELINE: ['Check', 'the board.'],
  };

  function Headline(p) {
    var words = p.words;
    return h('h1', { key: words.join(' '), className: 'cse-headline play__headline' },
      h('span', { className: 'w', style: { '--i': 0 } }, words[0]), ' ',
      h('em', { className: 'w', style: { '--i': 1 } }, words[1]));
  }

  function Player() {
    var g = A.useGame(), game = g.game;
    var sel = useState(null), typing = useState(false), typed = useState(''), mode = useState('3d');
    var live = useState(function () { try { return localStorage.getItem('cse-live') === '1'; } catch (e) { return false; } });
    function toggleLive() { var v = !live[0]; live[1](v); try { localStorage.setItem('cse-live', v ? '1' : '0'); } catch (e) {} }
    var phase = game ? game.phase : 'INIT';
    var robotMoves = !game || game.robot_moves_player !== false;   // the robot moves the player's pieces too
    var hasCam = !!(game && game.has_camera) && !robotMoves;
    var cal = !!(game && game.calibrating);   // the gantry calibration owns the robot: no moves until it is done
    var yourTurn = !cal && (phase === 'WAITING_HUMAN' || phase === 'CONFIRM');
    var moves = game ? game.moves || [] : [];
    var pick = useState(null);                       // game mode picked on the start screen
    var gmode = phase === 'BASELINE' ? (pick[0] || (game && game.game_mode) || 'pvc') : ((game && game.game_mode) || 'pvc');
    var pvp = gmode === 'pvp';
    var turnName = game ? game.turn : 'White';
    var lastBlack = moves.filter(function (m) { return m.side === 'Black'; }).slice(-1)[0];
    var mstate = A.machineState(game);
    var legal = (game && game.legal) || [];

    useEffect(function () { if (!yourTurn) { sel[1](null); typing[1](false); } }, [yourTurn]);

    function confirm(uci) {
      if (!uci || cal) return;
      sel[1](null); typed[1](''); typing[1](false);
      A.act(A.api.get('/api/confirm_move?uci=' + encodeURIComponent(uci.trim().toLowerCase()))).then(A.refreshGame);
    }
    function iMoved() {
      if (phase !== 'WAITING_HUMAN' || cal) return;
      A.act(A.api.get('/api/human_moved')).then(A.refreshGame);
    }
    function start() { if (cal) return; A.act(A.api.get('/api/capture_baseline' + (phase === 'BASELINE' ? '?mode=' + gmode : ''))).then(A.refreshGame); }
    function newGame() {
      if (cal) return;
      if (phase !== 'GAME_OVER' && moves.length && !window.confirm('Start a new game? This one ends here.')) return;
      A.act(A.api.get('/api/new_game'), 'New game').then(A.refreshGame);
    }
    function onSquare(sq) {
      if (!yourTurn) return;
      var s = sel[0];
      if (s && legal.some(function (m) { return m.slice(0, 2) === s && m.slice(2, 4) === sq; })) { confirm(s + sq); return; }
      var from = legal.some(function (m) { return m.slice(0, 2) === sq; });
      sel[1](from && s !== sq ? sq : null);
    }
    A.useKey(' ', function () { if (cal) return; if (phase === 'WAITING_HUMAN' && hasCam) iMoved(); else if (phase === 'BASELINE' || phase === 'WAIT_REBASELINE') start(); }, [phase, hasCam, cal]);

    // headline + message for each phase
    var head = HEAD[phase] || HEAD.INIT, msg = '', over = null;
    if (phase === 'WAITING_HUMAN' && game && game.check) head = ['Check.', 'Your move.'];
    if (pvp && (phase === 'WAITING_HUMAN' || phase === 'CONFIRM')) head = game && game.check ? ['Check.', turnName + ' to move.'] : [turnName, 'to move.'];
    if (phase === 'ARM_MOVING' && game && (pvp || game.arm_side === 'White')) head = ['Moving', pvp ? game.arm_side.toLowerCase() + "'s piece." : 'your piece.'];
    if (phase === 'BASELINE') head = ['New', 'game.'];
    if (phase === 'BASELINE') msg = robotMoves ? 'Pick who plays, check every piece is on its starting square, then press Start. The robot moves all the pieces.'
      : 'Put every piece on its starting square, then press Start.' + (hasCam ? ' The camera remembers the board.' : '');
    else if (phase === 'WAITING_HUMAN') msg = hasCam ? 'Move a white piece on the mat, then press I moved. You can also tap the move on the board here.'
      : robotMoves ? (pvp ? turnName + ': tap one of your pieces, then the square it goes to. The robot moves it - no need to touch the board.'
        : 'Tap one of your white pieces, then the square it goes to. The robot moves it for you - no need to touch the board.')
      : 'Make your move on the mat, then tap it here: the piece, then its square.';
    else if (phase === 'DETECTING') msg = 'Comparing the board with the last picture…';
    else if (phase === 'CONFIRM') {
      var c0 = game.candidates && game.candidates[0];
      msg = /illegal|not a move/i.test(game.status) ? game.status
        : c0 ? 'Looks like ' + c0.san + '. Confirm it, pick another, or tap the move on the board.' : 'Tap your move on the board, or type it.';
    } else if (phase === 'ENGINE_THINKING') msg = 'Stockfish is choosing a reply.';
    else if (phase === 'ARM_MOVING') msg = game.status.replace(/^Robot playing /, 'Playing ');
    else if (phase === 'ARM_ERROR') msg = 'The robot could not finish its move. Ask an admin to check it, or finish the move by hand.';
    else if (phase === 'WAIT_REBASELINE') msg = 'The robot played ' + (lastBlack ? lastBlack.san : 'its move') + '. Make sure the pieces sit square, then press Continue.';
    else if (phase === 'INIT') msg = game ? game.status : 'Connecting to the robot…';
    if (phase === 'GAME_OVER' && game) {
      var res = game.result;
      head = res === '1-0' ? (pvp ? ['White', 'wins.'] : ['You', 'won.']) : res === '0-1' ? (pvp ? ['Black', 'wins.'] : ['Robot', 'wins.']) : ['A', 'draw.'];
      over = h('div', { className: 'play__over' }, h('b', null, res || 'Game over'), h('span', null, game.outcome || game.status),
        h('div', { className: 'play__actions', style: { marginTop: 8 } }, h(C.Button, { variant: 'primary', size: 'lg', onClick: newGame }, 'Play again')));
    }

    // actions
    var actions = [];
    if (phase === 'BASELINE') actions.push(h('div', { key: 'gm', className: 'play__mode' },
      h('span', { className: 'play__mode-label' }, 'Game mode'),
      h(C.SegmentedControl, { label: 'Game mode', value: gmode, onChange: function (v) { pick[1](v); },
        options: [{ value: 'pvc', label: 'Player vs robot' }, { value: 'pvp', label: 'Player vs player' }] })));
    if (phase === 'BASELINE') actions.push(h(C.Button, { key: 's', variant: 'primary', size: 'lg', kbd: 'SPACE', onClick: start }, 'Start game'));
    if (phase === 'WAITING_HUMAN' && hasCam) actions.push(h(C.Button, { key: 'm', variant: 'primary', size: 'lg', kbd: 'SPACE', onClick: iMoved }, 'I moved'));
    if (phase === 'CONFIRM' && game.candidates && game.candidates.length) {
      game.candidates.forEach(function (c, i) {
        actions.push(h(C.Button, { key: c.uci, variant: i === 0 ? 'primary' : 'secondary', size: i === 0 ? 'lg' : 'md', onClick: function () { confirm(c.uci); } }, i === 0 ? 'Confirm ' + c.san : c.san));
      });
    }
    if (phase === 'WAIT_REBASELINE') actions.push(h(C.Button, { key: 'c', variant: 'primary', size: 'lg', kbd: 'SPACE', onClick: start }, 'Continue'));
    if (phase === 'ARM_ERROR') {
      actions.push(h(C.Button, { key: 'r', variant: 'strong', size: 'lg', onClick: function () { A.act(A.api.get('/api/arm_resume')); } }, 'Resume'));
      actions.push(h(C.Button, { key: 'd', size: 'lg', onClick: function () { A.act(A.api.get('/api/arm_skip')); } }, 'I finished it by hand'));
    }
    if (yourTurn && !typing[0]) actions.push(h(C.Button, { key: 't', size: phase === 'CONFIRM' ? 'md' : 'lg', variant: 'ghost', onClick: function () { typing[1](true); } }, 'Type a move'));
    if (phase === 'ENGINE_THINKING' || phase === 'DETECTING' || phase === 'INIT') actions.push(h('span', { key: 'w', className: 'play__thinking' }, h('span', { className: 'app-spinner', 'aria-hidden': true }), phase === 'INIT' ? 'Starting…' : 'One moment'));

    if (cal) {
      head = ['Hold on,', 'calibrating.'];
      msg = 'An admin is calibrating the robot. Please don\'t touch the pieces - you can play again as soon as it finishes.';
      over = null;
      actions = [h('span', { key: 'w', className: 'play__thinking' }, h('span', { className: 'app-spinner', 'aria-hidden': true }), 'Calibrating the robot…')];
    }

    var steps = (game && game.waypoints || []).map(function (w, i) {
      var at = game.arm_step, st = phase === 'ARM_MOVING' ? (i < at ? 'done' : i === at ? 'active' : 'pending') : phase === 'ARM_ERROR' ? (i < at ? 'done' : i === at ? 'error' : 'pending') : 'done';
      return { label: w.desc, state: st };
    });
    var lm = game && game.last_move ? [game.last_move.slice(0, 2), game.last_move.slice(2, 4)] : undefined;
    var cap = captured(game && game.fen);
    var ev = game && game.eval;
    var selTargets = sel[0] ? legal.filter(function (m) { return m.slice(0, 2) === sel[0]; }).map(function (m) { return m.slice(2, 4); }) : [];

    return h(React.Fragment, null,
      h(C.Intro, null),
      h(C.AppBar, { status: A.PILL[mstate] || 'offline', animateLogo: true, engaged: mstate === 'ALARM',
        onEstop: function () { if (mstate === 'ALARM') A.send('unlock'); else A.estop(); } },
        h(A.ThemeButton),
        h('a', { href: '/admin', className: 'app-link' }, h(C.Button, { size: 'sm', variant: 'ghost', tabIndex: -1 }, 'Admin'))),
      !g.online && game ? h('div', { className: 'app-offline' }, 'Lost the robot server - reconnecting…') : null,
      h('main', { className: 'play' + (live[0] ? ' has-live' : '') },
        h('section', { className: 'play__main' },
          h('div', { className: 'play__status' },
            h('div', { className: 'play__text' },
              h('div', { className: 'play__vs' }, pvp ? 'Player · White' : 'You · White', h(C.Badge, { tone: 'accent' }, 'vs'), pvp ? 'Player · Black' : 'Robot · Stockfish',
                h('span', { className: 'play__sp' }),
                h(C.Button, { size: 'sm', variant: live[0] ? 'secondary' : 'ghost', onClick: toggleLive }, live[0] ? 'Hide live view' : 'Show live view')),
              h(Headline, { words: head }),
              msg ? h('p', { className: 'play__msg', key: phase }, msg) : null),
            over,
            actions.length ? h('div', { className: 'play__actions' }, actions) : null,
            typing[0] ? h('form', { className: 'play__type', onSubmit: function (e) { e.preventDefault(); confirm(typed[0]); } },
              h(C.Field, { label: 'Your move', placeholder: 'e2e4', value: typed[0], autoFocus: true, onChange: function (e) { typed[1](e.target.value); }, hint: 'From square, then to square' }),
              h(C.Button, { type: 'submit', variant: 'strong' }, 'Play'),
              h(C.Button, { variant: 'ghost', onClick: function () { typing[1](false); } }, 'Cancel')) : null),
          h('div', { className: 'play__stage' },
            h('div', { className: 'play__cell' },
              h('div', { className: 'play__board' + (yourTurn ? ' is-pick' : '') + (cal ? ' is-locked' : '') + (ev ? ' has-eval' : '') },
                h(C.Chessboard, { fen: game ? game.fen : undefined, lastMove: lm, check: game && game.check, selected: sel[0], legal: selTargets, onSquareClick: onSquare }),
                ev ? h(C.EvalBar, { score: ev.cp, mate: ev.mate, height: '100%' }) : null)),
            live[0] ? h('div', { className: 'play__cell play__cell--live' },
              h('div', { className: 'play__square' },
                h(A.LiveView, { className: 'play__live', height: '100%', mode: mode[0], onModeChange: mode[1], hasCamera: hasCam, cameraText: game ? game.camera : '', fps: game && game.fps, source: game && game.mode }))) : null)),
        h('aside', { className: 'play__side' },
          h(C.Card, { index: '01', className: 'play__moves', eyebrow: 'Moves', order: 1, actions: h(C.Button, { size: 'sm', variant: 'ghost', onClick: newGame }, 'New game') },
            h('div', { className: 'play__scroll' }, h(C.MoveList, { moves: moves.map(function (m) { return m.san; }), thinking: phase === 'ENGINE_THINKING' })),
            h('div', { className: 'play__taken' },
              h('div', { className: 'adm-mini' }, 'Taken'),
              h('div', { className: 'play__captured' }, cap.b.map(function (t, i) { return h(C.Piece, { key: 'b' + i, type: t, color: 'b' }); })),
              h('div', { className: 'play__captured' }, cap.w.map(function (t, i) { return h(C.Piece, { key: 'w' + i, type: t, color: 'w' }); })))),
          h(C.Card, { index: '02', className: 'play__robot', eyebrow: 'Robot', order: 2 },
            h('div', { className: 'play__scroll' }, steps.length ? h(C.PlanSteps, { steps: steps }) : h('p', { className: 'adm-hint' }, 'The robot shows its plan here when it plays.')),
            h('div', { className: 'play__meta' },
              h('span', null, 'Engine ', h('b', null, game ? (game.engine === 'stockfish' ? 'Stockfish' : 'fallback') : '–')),
              h('span', null, 'Source ', h('b', null, game && game.mode === 'real' ? 'Real robot' : 'Simulator')))))),
      h(A.Toaster));
  }

  ReactDOM.createRoot(document.getElementById('root')).render(h(Player));
})();
