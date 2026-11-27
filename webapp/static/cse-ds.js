/* @ds-bundle: {"format":4,"namespace":"CSEChess","components":[{"name":"Logo"},{"name":"Intro"},{"name":"AppBar"},{"name":"Button"},{"name":"EmergencyStop"},{"name":"StatusPill"},{"name":"Badge"},{"name":"Card"},{"name":"SegmentedControl"},{"name":"Toggle"},{"name":"Slider"},{"name":"Field"},{"name":"Banner"},{"name":"SourceSwitch"},{"name":"Chessboard"},{"name":"Piece"},{"name":"MoveList"},{"name":"EvalBar"},{"name":"LivePreview"},{"name":"AxisReadout"},{"name":"JogPad"},{"name":"PlanSteps"},{"name":"Console"}]} */
(function () {
  var React = window.React, h = React.createElement;
  var useState = React.useState, useEffect = React.useEffect, useRef = React.useRef, useLayoutEffect = React.useLayoutEffect;
  function cx() { return Array.prototype.filter.call(arguments, Boolean).join(" "); }
  function omit(o, keys) { var r = {}; for (var k in o) { if (Object.prototype.hasOwnProperty.call(o, k) && keys.indexOf(k) < 0) r[k] = o[k]; } return r; }
  function useControlled(value, def) {
    var st = useState(def);
    return [value != null ? value : st[0], st[1]];
  }

  /* ---------- Logo ---------- */
  function MarkSvg(cls) {
    return h("svg", { className: cls, viewBox: "0 0 20 20", "aria-hidden": true },
      h("rect", { className: "sq a", x: 0, y: 0, width: 9, height: 9, rx: 2 }),
      h("rect", { className: "sq b", x: 11, y: 11, width: 9, height: 9, rx: 2 }),
      h("rect", { className: "disc", x: 11, y: 0, width: 9, height: 9, rx: 4.5 }));
  }
  // the CSE letters (SLIIT CSE Student Community mark), drawn inline so its white parts take the
  // theme's ink colour; "CSE" as text until it has loaded
  var cseSvg = { text: null, wait: [] };
  if (window.fetch) fetch("/static/cse-wordmark.svg").then(function (r) { return r.ok ? r.text() : null; })
    .then(function (t) { cseSvg.text = t; cseSvg.wait.splice(0).forEach(function (f) { f(t); }); }).catch(function () {});
  function CseMark() {
    var st = useState(cseSvg.text);
    useEffect(function () { if (!st[0]) cseSvg.wait.push(st[1]); }, []);
    return st[0] ? h("span", { className: "cse-logo__cse cse-logo__cse--svg", dangerouslySetInnerHTML: { __html: st[0] } })
      : h("span", { className: "cse-logo__cse" }, "CSE");
  }
  function Logo(p) {
    return h("span", { className: cx("cse-logo", p.size === "lg" && "cse-logo--lg", p.animate && "cse-logo--animate", p.className), role: "img", "aria-label": "CSE Chess" },
      MarkSvg("cse-logo__mark"),
      p.markOnly ? null : h("span", null,
        h("span", { className: "cse-logo__type" }, h(CseMark), h("span", { className: "cse-logo__chess" }, "Chess")),
        p.sub ? h("span", { className: "cse-logo__sub" }, p.sub === true ? "Computer Systems Engineering" : p.sub) : null));
  }

  /* ---------- Intro ---------- */
  function Intro(p) {
    var key = p.storageKey || "cse-chess-intro-seen";
    var show = useState(function () {
      if (p.always) return true;
      try { return !window.localStorage.getItem(key); } catch (e) { return true; }
    });
    var out = useState(false);
    var timers = useRef([]);
    function finish() {
      out[1](true);
      timers.current.push(setTimeout(function () {
        show[1](false);
        try { window.localStorage.setItem(key, "1"); } catch (e) {}
        if (p.onDone) p.onDone();
      }, 720));
    }
    useEffect(function () {
      if (!show[0]) return;
      var reduce = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
      timers.current.push(setTimeout(finish, reduce ? 400 : (p.duration || 2900)));
      return function () { timers.current.forEach(clearTimeout); timers.current = []; };
    }, [show[0]]);
    if (!show[0]) return null;
    var cells = [];
    for (var r = 0; r < 8; r++) for (var f = 0; f < 8; f++) cells.push(h("i", { key: r * 8 + f, className: cx("cse-intro__cell", (r + f) % 2 ? "d" : "l"), style: { "--d": r + f } }));
    var i = 0;
    function letters(word, cls) {
      return h("span", { className: cls }, word.split("").map(function (ch) { return h("span", { key: i, className: "cse-intro__ch", style: { "--i": i++ } }, ch); }));
    }
    return h("div", { className: cx("cse-intro", p.inline && "cse-intro--inline", out[0] && "is-out"), role: "dialog", "aria-label": "CSE Chess" },
      h("div", { className: "cse-intro__grid", "aria-hidden": true }, cells),
      h("div", { className: "cse-intro__center" },
        MarkSvg("cse-intro__mark"),
        h("h1", { className: "cse-intro__word", "aria-label": "CSE Chess" },
          h("span", { className: "cse cse-intro__ch cse-intro__cse", style: { "--i": i++ } }, h(CseMark)), (i += 2, letters("Chess", "chess"))),
        h("div", { className: "cse-intro__rule", "aria-hidden": true }),
        h("p", { className: "cse-intro__sub" }, p.sub || "Computer Systems Engineering")),
      h("button", { type: "button", className: "cse-intro__skip", onClick: finish }, "Skip"));
  }

  /* ---------- Button ---------- */
  function Button(p) {
    var rest = omit(p, ["variant", "size", "className", "icon", "kbd", "children"]);
    return h("button", Object.assign({ type: "button" }, rest, {
      className: cx("cse-btn", "cse-btn--" + (p.variant || "secondary"), "cse-btn--" + (p.size || "md"), p.className)
    }),
      p.icon ? h("span", { className: "cse-btn__icon", "aria-hidden": true }, p.icon) : null,
      p.children,
      p.kbd ? h("span", { className: "cse-kbd" }, p.kbd) : null);
  }

  /* ---------- EmergencyStop ---------- */
  function EmergencyStop(p) {
    var engaged = !!p.engaged;
    var rest = omit(p, ["engaged", "className", "children", "kbd", "size"]);
    return h("button", Object.assign({ type: "button", "aria-label": engaged ? "Unlock after emergency stop" : "Emergency stop" }, rest, {
      className: cx("cse-estop", engaged && "cse-estop--engaged", p.size === "sm" && "cse-estop--sm", p.className)
    }),
      p.children || (engaged ? "UNLOCK" : "E-STOP"),
      h("span", { className: "cse-estop__key" }, p.kbd || "ESC"));
  }

  /* ---------- StatusPill ---------- */
  var STATE_LABEL = { idle: "IDLE", run: "RUN", home: "HOMING", alarm: "ALARM", offline: "OFFLINE", live: "LIVE" };
  function StatusPill(p) {
    var s = String(p.state || "offline").toLowerCase();
    return h("span", { className: cx("cse-pill", "cse-pill--" + s, p.className), role: "status" },
      h("span", { className: "cse-pill__dot", "aria-hidden": true }),
      p.children || STATE_LABEL[s] || s.toUpperCase());
  }

  /* ---------- Badge ---------- */
  function Badge(p) {
    return h("span", { className: cx("cse-badge", "cse-badge--" + (p.tone || "neutral"), p.className) }, p.children);
  }

  /* ---------- Card ---------- */
  function Card(p) {
    var hasHead = p.eyebrow || p.title || p.actions || p.index;
    var style = Object.assign({}, p.style || {}, p.order != null ? { "--i": p.order } : {});
    return h("section", { className: cx("cse-card", p.flush && "cse-card--flush", p.className), style: style },
      hasHead ? h("header", { className: "cse-card__head" },
        h("div", null,
          (p.eyebrow || p.index) ? h("div", { className: "cse-card__eyebrow" },
            p.index ? h("span", { className: "cse-card__index" }, p.index) : null,
            p.eyebrow ? h("span", null, p.eyebrow) : null) : null,
          p.title ? h("h2", { className: "cse-card__title" }, p.title) : null),
        p.actions ? h("div", { className: "cse-card__actions" }, p.actions) : null) : null,
      h("div", { className: "cse-card__body" }, p.children));
  }

  /* ---------- SegmentedControl (sliding thumb) ---------- */
  function SegmentedControl(p) {
    var opts = (p.options || []).map(function (o) { return typeof o === "string" ? { value: o, label: o } : o; });
    var c = useControlled(p.value, p.defaultValue != null ? p.defaultValue : (opts[0] && opts[0].value));
    var ref = useRef(null), thumb = useState(null);
    function measure() {
      var el = ref.current; if (!el) return;
      var b = el.querySelector('[aria-pressed="true"]');
      if (b) thumb[1]({ x: b.offsetLeft, w: b.offsetWidth });
    }
    useLayoutEffect(measure, [c[0], opts.length]);
    useEffect(function () { if (document.fonts && document.fonts.ready) document.fonts.ready.then(measure); window.addEventListener("resize", measure); return function () { window.removeEventListener("resize", measure); }; }, []);
    return h("div", { ref: ref, className: cx("cse-seg", p.className), role: "group", "aria-label": p.label },
      h("span", { className: cx("cse-seg__thumb", thumb[0] && "is-ready"), "aria-hidden": true, style: thumb[0] ? { transform: "translateX(" + thumb[0].x + "px)", width: thumb[0].w } : undefined }),
      opts.map(function (o) {
        return h("button", {
          key: o.value, type: "button", className: "cse-seg__item", "aria-pressed": o.value === c[0] ? "true" : "false", title: o.title,
          onClick: function () { c[1](o.value); if (p.onChange) p.onChange(o.value); }
        }, o.label);
      }));
  }

  /* ---------- Toggle ---------- */
  function Toggle(p) {
    var c = useControlled(p.checked, !!p.defaultChecked);
    return h("button", { type: "button", role: "switch", "aria-checked": c[0] ? "true" : "false", disabled: p.disabled, className: cx("cse-toggle", p.className),
      onClick: function () { var v = !c[0]; c[1](v); if (p.onChange) p.onChange(v); } },
      h("span", { className: "cse-toggle__track" }, h("span", { className: "cse-toggle__knob" })),
      (p.label || p.hint) ? h("span", { className: "cse-toggle__text" }, p.label, p.hint ? h("span", { className: "cse-toggle__hint" }, p.hint) : null) : null);
  }

  /* ---------- Slider ---------- */
  var sliderSeq = 0;
  function Slider(p) {
    var min = p.min != null ? p.min : 0, max = p.max != null ? p.max : 100;
    var c = useControlled(p.value, p.defaultValue != null ? p.defaultValue : min);
    var id = useRef(p.id || ("cse-slider-" + (++sliderSeq))).current;
    var pct = (c[0] - min) / (max - min) * 100;
    return h("div", { className: cx("cse-slider", p.className) },
      h("div", { className: "cse-slider__top" },
        p.label ? h("label", { className: "cse-slider__label", htmlFor: id }, p.label) : h("span"),
        h("span", { className: "cse-slider__value" }, c[0], p.unit ? h("small", null, p.unit) : null)),
      h("input", { id: id, type: "range", className: "cse-slider__input", min: min, max: max, step: p.step || 1, value: c[0], style: { "--p": pct + "%" },
        onChange: function (e) { var v = +e.target.value; c[1](v); if (p.onChange) p.onChange(v); } }),
      p.scale !== false ? h("div", { className: "cse-slider__scale", "aria-hidden": true }, h("span", null, min), h("span", null, max)) : null);
  }

  /* ---------- Field ---------- */
  var fieldSeq = 0;
  function Field(p) {
    var id = useRef(p.id || ("cse-field-" + (++fieldSeq))).current;
    var rest = omit(p, ["label", "unit", "hint", "invalid", "className", "id", "action"]);
    return h("div", { className: cx("cse-field", p.invalid && "cse-field--invalid", p.className) },
      p.label ? h("label", { className: "cse-field__label", htmlFor: id }, p.label) : null,
      h("div", { style: { display: "flex", gap: 6 } },
        h("div", { className: "cse-field__box", style: { flex: 1 } },
          h("input", Object.assign({ type: "text" }, rest, { id: id, className: "cse-field__input", "aria-invalid": p.invalid ? "true" : undefined })),
          p.unit ? h("span", { className: "cse-field__unit" }, p.unit) : null),
        p.action || null),
      p.hint ? h("span", { className: "cse-field__hint" }, p.hint) : null);
  }

  /* ---------- Banner ---------- */
  function Banner(p) {
    return h("div", { className: cx("cse-banner", "cse-banner--" + (p.tone || "info"), p.className), role: p.tone === "alarm" ? "alert" : "status" },
      h("span", { className: "cse-banner__mark", "aria-hidden": true }),
      h("div", { className: "cse-banner__text" },
        p.title ? h("span", { className: "cse-banner__title" }, p.title) : null,
        p.children),
      p.action || null);
  }

  /* ---------- SourceSwitch ---------- */
  function SimIcon() {
    return h("svg", { className: "cse-source__icon", viewBox: "0 0 36 36", "aria-hidden": true },
      h("path", { className: "ln", d: "M18 4 31 11.5v13L18 32 5 24.5v-13z" }),
      h("path", { className: "ln", d: "M5 11.5 18 19l13-7.5M18 19v13" }),
      h("circle", { className: "ac", cx: 18, cy: 11.5, r: 3 }));
  }
  function RealIcon() {
    return h("svg", { className: "cse-source__icon", viewBox: "0 0 36 36", "aria-hidden": true },
      h("rect", { className: "ln", x: 9, y: 9, width: 18, height: 18, rx: 3 }),
      h("path", { className: "ln", d: "M14 9V4M22 9V4M14 32v-5M22 32v-5M9 14H4M9 22H4M32 14h-5M32 22h-5" }),
      h("rect", { className: "ac", x: 14, y: 14, width: 8, height: 8, rx: 4 }));
  }
  function SourceSwitch(p) {
    var c = useControlled(p.value, p.defaultValue || "sim");
    var opts = [
      { value: "sim", name: "Simulator", desc: p.simDesc || "3D world · simulated Uno", icon: SimIcon },
      { value: "real", name: "Real robot", desc: p.realDesc || "Arduino on USB · " + (p.port || "/dev/ttyACM0"), icon: RealIcon }];
    return h("div", { className: cx("cse-source", p.className), role: "radiogroup", "aria-label": p.label || "Robot source" },
      opts.map(function (o) {
        var on = c[0] === o.value;
        return h("button", { key: o.value, type: "button", role: "radio", "aria-checked": on ? "true" : "false", className: "cse-source__opt",
          onClick: function () { c[1](o.value); if (p.onChange) p.onChange(o.value); } },
          h("span", { className: "cse-source__check", "aria-hidden": true }),
          h(o.icon),
          h("span", null, h("div", { className: "cse-source__name" }, o.name), h("div", { className: "cse-source__desc" }, o.desc)));
      }));
  }

  /* ---------- Piece ---------- */
  var BASE = "M10 30.5h20a2 2 0 0 1 2 2v1a2 2 0 0 1-2 2H10a2 2 0 0 1-2-2v-1a2 2 0 0 1 2-2z";
  var SHAPES = {
    p: [BASE, "M15.5 30.5 17.5 22h5l2 8.5z", "M20 9.5a5.5 5.5 0 1 1 0 11 5.5 5.5 0 0 1 0-11z"],
    r: [BASE, "M14 30.5V15h12v15.5z", "M12 8h4v3h2.5V8h3v3H24V8h4v7H12z"],
    n: [BASE, "M13.5 30.5c0-6 1.5-9 4.5-12.5l-4.5-1.5C15 11 19.5 7 26 7.5c1.5 6 1.5 15-.5 23z"],
    b: [BASE, "M20 6.5c5 4.5 6.5 9.5 4 15.5l1.5 8.5h-11l1.5-8.5c-2.5-6-1-11 4-15.5z"],
    q: [BASE, "M11 12.5l4 18h10l4-18-5.5 7L20 10l-3.5 9.5z", "M11 8.5a2.2 2.2 0 1 1 0 4.4 2.2 2.2 0 0 1 0-4.4zM29 8.5a2.2 2.2 0 1 1 0 4.4 2.2 2.2 0 0 1 0-4.4zM20 5.5a2.2 2.2 0 1 1 0 4.4 2.2 2.2 0 0 1 0-4.4z"],
    k: [BASE, "M14 30.5l1-14.5c0-1.5 1-2.5 2.5-2.5h5c1.5 0 2.5 1 2.5 2.5l1 14.5z", "M19 3.5h2v3h3v2h-3v4h-2v-4h-3v-2h3z"]
  };
  var CUTS = { b: "M21.5 12.5 18 17", n: "M21 12h.01", k: "M16 21h8" };
  var NAMES = { p: "pawn", r: "rook", n: "knight", b: "bishop", q: "queen", k: "king" };
  function Piece(p) {
    var t = String(p.type || "p").toLowerCase(), c = p.color === "b" ? "b" : "w";
    var paths = SHAPES[t] || SHAPES.p;
    return h("svg", { className: cx("cse-piece", "cse-piece--" + c, p.className), viewBox: "0 0 40 40", role: "img",
      "aria-label": (c === "w" ? "White " : "Black ") + (NAMES[t] || "piece"), style: p.size ? { width: p.size, height: p.size } : undefined },
      paths.map(function (d, i) { return h("path", { key: i, className: "cse-piece__body", d: d }); }),
      CUTS[t] ? h("path", { className: "cse-piece__cut", d: CUTS[t] }) : null);
  }

  /* ---------- Chessboard ---------- */
  var START = "rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR";
  function parseFen(fen) {
    var rows = String(fen || START).split(" ")[0].split("/"), out = {};
    for (var r = 0; r < 8; r++) {
      var f = 0, row = rows[r] || "";
      for (var i = 0; i < row.length; i++) {
        var ch = row[i];
        if (/\d/.test(ch)) { f += +ch; continue; }
        out["abcdefgh"[f] + (8 - r)] = { type: ch.toLowerCase(), color: ch === ch.toUpperCase() ? "w" : "b" };
        f++;
      }
    }
    return out;
  }
  function Chessboard(p) {
    var pos = parseFen(p.fen), flip = p.orientation === "black";
    var last = p.lastMove || [], legal = p.legal || [], coords = p.coordinates !== false;
    var enter = p.animate !== false;
    var squares = [], n = 0;
    for (var ri = 0; ri < 8; ri++) {
      for (var fi = 0; fi < 8; fi++) {
        var file = flip ? 7 - fi : fi, rank = flip ? ri + 1 : 8 - ri;
        var name = "abcdefgh"[file] + rank, piece = pos[name];
        var light = (file + rank) % 2 === 0;
        var isLegal = legal.indexOf(name) >= 0;
        squares.push(h("div", {
          key: name, "data-square": name, style: { "--d": ri + fi },
          className: cx("cse-sq", light ? "cse-sq--light" : "cse-sq--dark", last.indexOf(name) >= 0 && "cse-sq--last",
            p.selected === name && "cse-sq--selected", p.check === name && "cse-sq--check"),
          onClick: p.onSquareClick ? (function (s) { return function () { p.onSquareClick(s); }; })(name) : undefined
        },
          coords && fi === 0 ? h("span", { className: "cse-sq__rank" }, rank) : null,
          coords && ri === 7 ? h("span", { className: "cse-sq__file" }, "abcdefgh"[file]) : null,
          piece ? h("div", { key: name + piece.type + piece.color + (last[1] === name ? last[0] : ""), className: cx("cse-sq__piece", last[1] === name && "cse-sq__piece--land") }, h(Piece, { type: piece.type, color: piece.color })) : null,
          isLegal ? h("span", { className: piece ? "cse-sq__ring" : "cse-sq__dot", style: { "--n": n++ }, "aria-hidden": true }) : null));
      }
    }
    return h("div", { className: cx("cse-board", enter && "cse-board--enter", p.className), style: p.size ? { width: p.size } : undefined, role: "grid", "aria-label": "Chessboard" }, squares);
  }

  /* ---------- MoveList ---------- */
  function MoveList(p) {
    var mv = p.moves || [], cur = p.current != null ? p.current : mv.length - 1, cells = [];
    var pairs = Math.max(1, Math.ceil((mv.length + (p.thinking ? 1 : 0)) / 2));
    for (var i = 0; i < pairs; i++) {
      cells.push(h("span", { key: "n" + i, className: "cse-moves__no" }, (i + 1) + "."));
      for (var s = 0; s < 2; s++) {
        var idx = i * 2 + s, m = mv[idx], thinking = !m && p.thinking && idx === mv.length;
        cells.push(h("span", { key: "m" + idx, className: cx("cse-moves__mv", !m && "cse-moves__mv--empty", thinking && "cse-moves__mv--thinking", idx === cur && m && "cse-moves__mv--current"),
          "aria-current": idx === cur && m ? "step" : undefined }, m || (thinking ? "…" : "")));
      }
    }
    return h("div", { className: cx("cse-moves", p.className) }, cells);
  }

  /* ---------- EvalBar ---------- */
  function EvalBar(p) {
    var height = p.height || 240, pct, label;
    if (p.mate != null) { pct = p.mate > 0 ? 100 : 0; label = "M" + Math.abs(p.mate); }
    else {
      var cp = +p.score || 0;
      pct = 50 + 50 * (2 / (1 + Math.exp(-0.004 * cp)) - 1);
      label = (cp > 0 ? "+" : cp < 0 ? "−" : "") + (Math.abs(cp) / 100).toFixed(1);
    }
    var shown = useState(50);
    useEffect(function () { var t = setTimeout(function () { shown[1](pct); }, 60); return function () { clearTimeout(t); }; }, [pct]);
    return h("div", { className: cx("cse-eval", p.className), role: "meter", "aria-valuemin": 0, "aria-valuemax": 100, "aria-valuenow": Math.round(pct), "aria-label": "Evaluation " + label },
      h("div", { className: "cse-eval__track", style: { height: height } },
        h("div", { className: "cse-eval__fill", style: { height: shown[0] + "%" } }),
        h("div", { className: "cse-eval__mid" })),
      h("span", { className: "cse-eval__label" }, label));
  }

  /* ---------- LivePreview ---------- */
  function pad(n) { return (n < 10 ? "0" : "") + n; }
  function Clock() {
    var t = useState(new Date());
    useEffect(function () { var id = setInterval(function () { t[1](new Date()); }, 1000); return function () { clearInterval(id); }; }, []);
    var d = t[0];
    return h("span", null, pad(d.getHours()) + ":" + pad(d.getMinutes()) + ":" + pad(d.getSeconds()));
  }
  function LivePreview(p) {
    var c = useControlled(p.mode, p.defaultMode || "3d");
    var pos = parseFen(p.fen);
    var height = p.height || 300, is3d = c[0] === "3d";
    var view;
    if (is3d) {
      var cells = [], tokens = [];
      for (var r = 0; r < 8; r++) for (var f = 0; f < 12; f++) {
        var board = f < 8, lt = (f + (8 - r)) % 2 === 0;
        cells.push(h("i", { key: r * 12 + f, className: cx("cse-live__cell", board ? (lt ? "l" : "d") : "g") }));
        if (board) { var pc = pos["abcdefgh"[f] + (8 - r)]; if (pc) tokens.push(h("i", { key: "t" + r + f, className: "cse-live__token " + pc.color, style: { left: ((f + .5) / 12 * 100) + "%", top: ((r + .5) / 8 * 100) + "%" } })); }
      }
      view = h("div", { key: "3d", className: "cse-live__view" },
        h("div", { className: "cse-live__scene" },
          h("div", { className: "cse-live__stage", style: { "--s": p.scale || (height / 320) } },
            h("div", { className: "cse-live__mat" }, cells),
            tokens,
            h("i", { className: "cse-live__shadow" }),
            h("i", { className: "cse-live__rail l" }), h("i", { className: "cse-live__rail r" }),
            h("div", { className: "cse-live__bridge" }, h("i", { className: "cse-live__carriage" })))));
    } else {
      var cam = [];
      for (var r2 = 0; r2 < 8; r2++) for (var f2 = 0; f2 < 12; f2++) cam.push(h("i", { key: r2 * 12 + f2, className: f2 < 8 ? ((f2 + (8 - r2)) % 2 === 0 ? "l" : "d") : "g" }));
      view = h("div", { key: "cam", className: "cse-live__view" },
        h("div", { className: "cse-live__cam" },
          p.src ? h("img", { src: p.src, alt: "Overhead camera" }) : h("div", { className: "cse-live__cam-board" }, cam),
          p.src ? null : h("div", { className: "cse-live__detect", "aria-hidden": true }),
          h("div", { className: "cse-live__scan", "aria-hidden": true }),
          h("div", { className: "cse-live__vignette", "aria-hidden": true }),
          ["tl", "tr", "bl", "br"].map(function (k) { return h("i", { key: k, className: "cse-live__corner " + k }); })));
    }
    return h("div", { className: cx("cse-live", is3d ? "cse-live--3d" : "cse-live--camera", p.animate !== false && "cse-live--animate", p.className), style: { height: height } },
      h("div", { className: "cse-live__bar" },
        h(SegmentedControl, { label: "Preview", options: [{ value: "3d", label: "3D twin" }, { value: "camera", label: "Camera" }], value: c[0], onChange: function (v) { c[1](v); if (p.onModeChange) p.onModeChange(v); } }),
        h("span", { className: "cse-live__spacer" }),
        is3d ? h(StatusPill, { state: "live" }, p.source === "real" ? "LIVE · REAL" : "LIVE · SIM") : h("span", { className: "cse-live__rec" }, "REC")),
      view,
      h("div", { className: "cse-live__hud" },
        is3d ? h("span", null, "x ", h("b", null, p.x != null ? p.x : "262.5"), "  y ", h("b", null, p.y != null ? p.y : "125.0"), "  z ", h("b", null, p.z != null ? p.z : "40.0"))
             : h("span", null, "CAM 0 · 1280×720 · 30 FPS · ", h(Clock))));
  }

  /* ---------- AxisReadout ---------- */
  var AXIS_VAR = { X: "var(--axis-x)", Y: "var(--axis-y)", Z: "var(--axis-z)" };
  function AxisReadout(p) {
    var axis = String(p.axis || "X").toUpperCase(), max = p.max || 1, pos = +p.position || 0;
    var pct = Math.max(0, Math.min(100, pos / max * 100));
    var tgt = p.target != null ? Math.max(0, Math.min(100, p.target / max * 100)) : null;
    return h("div", { className: cx("cse-axis", p.className), style: { "--axis": AXIS_VAR[axis] || AXIS_VAR.X, "--i": p.order || 0 } },
      h("div", { className: "cse-axis__head" },
        h("span", { className: "cse-axis__letter" }, axis),
        h("span", { className: "cse-axis__name" }, p.label || "Axis"),
        h("span", { className: "cse-axis__flags" },
          p.limit ? h(Badge, { tone: "warn" }, "Limit") : null,
          h(Badge, { tone: p.homed ? "good" : "neutral" }, p.homed ? "Homed" : "Not homed"))),
      h("div", { className: "cse-axis__value" },
        h("span", { className: "cse-axis__num" }, pos.toFixed(p.decimals != null ? p.decimals : 2)),
        h("span", { className: "cse-axis__unit" }, p.unit || "mm")),
      h("div", { className: "cse-axis__track" },
        h("div", { className: "cse-axis__fill", style: { width: pct + "%" } }),
        tgt != null ? h("div", { className: "cse-axis__target", style: { left: tgt + "%" } }) : null),
      h("div", { className: "cse-axis__meta" },
        p.target != null ? h("span", null, "target ", h("b", null, (+p.target).toFixed(1))) : null,
        h("span", null, "travel ", h("b", null, max)),
        p.speed != null ? h("span", null, "speed ", h("b", null, p.speed), " mm/s") : null),
      p.children || null);
  }

  /* ---------- JogPad ---------- */
  function JogPad(p) {
    var axis = String(p.axis || "X").toUpperCase(), steps = p.steps || [10, 1];
    function jog(d) { return function () { if (p.onJog) p.onJog(d); }; }
    return h("div", { className: cx("cse-jog", p.className), style: { "--axis": AXIS_VAR[axis] || AXIS_VAR.X }, role: "group", "aria-label": "Jog " + axis },
      h("button", { type: "button", className: "cse-jog__btn cse-jog__btn--big", onClick: jog(-steps[0]), "aria-label": axis + " minus " + steps[0] }, "−" + steps[0]),
      h("button", { type: "button", className: "cse-jog__btn", onClick: jog(-steps[1]), "aria-label": axis + " minus " + steps[1] }, "−" + steps[1]),
      h("button", { type: "button", className: "cse-jog__hub", onClick: p.onHome, title: "Home " + axis, "aria-label": "Home " + axis }, axis),
      h("button", { type: "button", className: "cse-jog__btn", onClick: jog(steps[1]), "aria-label": axis + " plus " + steps[1] }, "+" + steps[1]),
      h("button", { type: "button", className: "cse-jog__btn cse-jog__btn--big", onClick: jog(steps[0]), "aria-label": axis + " plus " + steps[0] }, "+" + steps[0]));
  }

  /* ---------- PlanSteps ---------- */
  function PlanSteps(p) {
    return h("ol", { className: cx("cse-plan", p.className) },
      (p.steps || []).map(function (s, i) {
        return h("li", { key: i, style: { "--i": i }, className: cx("cse-plan__step", "cse-plan__step--" + (s.state || "pending")), "aria-current": s.state === "active" ? "step" : undefined },
          h("span", { className: "cse-plan__node", "aria-hidden": true }),
          h("div", null,
            h("div", { className: "cse-plan__label" }, s.label),
            s.detail ? h("div", { className: "cse-plan__detail" }, s.detail) : null));
      }));
  }

  /* ---------- Console ---------- */
  var DIR = { tx: "→", rx: "←", sys: "·", err: "!" };
  function Console(p) {
    var lines = useState(p.lines || []), val = useState(""), logRef = useRef(null);
    var shown = p.lines && p.onSend ? p.lines : lines[0];
    useEffect(function () { var el = logRef.current; if (el) el.scrollTop = el.scrollHeight; }, [shown.length]);
    function submit(e) {
      e.preventDefault(); var v = val[0].trim(); if (!v) return;
      if (p.onSend) p.onSend(v);
      else { var d = new Date(); lines[1](lines[0].concat([{ t: pad(d.getHours()) + ":" + pad(d.getMinutes()) + ":" + pad(d.getSeconds()), dir: "tx", text: v }])); }
      val[1]("");
    }
    return h("div", { className: cx("cse-console", p.className), style: { height: p.height || 220 } },
      h("div", { className: "cse-console__log", ref: logRef, role: "log", "aria-live": "polite" },
        shown.map(function (l, i) {
          return h("div", { key: i, className: cx("cse-console__line", "cse-console__line--" + (l.dir || "sys")) },
            h("span", { className: "cse-console__t" }, l.t || ""),
            h("span", { className: "cse-console__dir" }, DIR[l.dir || "sys"]),
            h("span", { className: "cse-console__msg" }, l.text));
        })),
      h("form", { className: "cse-console__input", onSubmit: submit },
        h("span", { className: "cse-console__prompt" }, "@"),
        h("input", { className: "cse-console__field", value: val[0], placeholder: p.placeholder || "send a command — help, ?, $H", "aria-label": "Serial command", onChange: function (e) { val[1](e.target.value); } }),
        val[0] ? null : h("span", { className: "cse-console__caret", "aria-hidden": true })));
  }

  /* ---------- AppBar ---------- */
  function AppBar(p) {
    return h("header", { className: cx("cse-appbar", p.className) },
      h(Logo, { animate: p.animateLogo }),
      p.role === "admin" ? h("span", { className: "cse-appbar__role" }, "Admin") : null,
      p.status ? h(StatusPill, { state: p.status }) : null,
      h("div", { className: "cse-appbar__spacer" }),
      h("div", { className: "cse-appbar__actions" }, p.children),
      p.onEstop !== null ? h(EmergencyStop, { engaged: p.engaged, onClick: p.onEstop, size: p.role === "admin" ? "md" : "sm" }) : null);
  }

  /* ---------- Credit: CSE 2027 First Batch built this robot. Keep it on every page. ---------- */
  var CREDIT = "Proud work of CSE 2027 First Batch";
  function keepCredit() {
    var f = document.querySelector("footer[data-credit]");
    if (!f) { f = document.createElement("footer"); f.setAttribute("data-credit", ""); document.body.appendChild(f); }
    if (f.className !== "cse-credit") f.className = "cse-credit";
    if (f.textContent !== CREDIT) f.textContent = CREDIT;
    if (f.hasAttribute("hidden")) f.removeAttribute("hidden");
    if (f.getAttribute("style")) f.removeAttribute("style");
  }
  if (typeof document !== "undefined") {
    var startCredit = function () {
      keepCredit();
      new MutationObserver(keepCredit).observe(document.body, { childList: true, subtree: true, characterData: true, attributes: true, attributeFilter: ["class", "style", "hidden"] });
    };
    if (document.body) startCredit(); else document.addEventListener("DOMContentLoaded", startCredit);
  }

  var api = { Logo: Logo, Intro: Intro, AppBar: AppBar, Button: Button, EmergencyStop: EmergencyStop, StatusPill: StatusPill, Badge: Badge, Card: Card,
    SegmentedControl: SegmentedControl, Toggle: Toggle, Slider: Slider, Field: Field, Banner: Banner, SourceSwitch: SourceSwitch,
    Chessboard: Chessboard, Piece: Piece, MoveList: MoveList, EvalBar: EvalBar, LivePreview: LivePreview,
    AxisReadout: AxisReadout, JogPad: JogPad, PlanSteps: PlanSteps, Console: Console };
  window.CSEChess = Object.assign(window.CSEChess || {}, api);
})();
