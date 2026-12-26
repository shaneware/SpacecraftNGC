// SpacecraftNGC browser layer: the interactions that must feel instant run here, at frame rate.
// Python owns the state; this file only draws, listens and reports back with emitEvent().
//
//   learn bubbles   dwell on any [data-learn] element (or focus it) -> a hint with "Learn more"
//   linked charts   hover one time-series chart -> a crosshair on all of them; zoom one -> all
//   cursor          the playback time drawn as a line on every time-series chart
//   spotlight       the guided tour's coach mark: dims the page around one real control
//   shortcuts       Ctrl+K palette, Space play, arrows step, Ctrl+Z / Ctrl+Y undo / redo, ? help

(() => {
  const ngc = (window.ngc = window.ngc || {});
  ngc.hints = {};
  ngc.delay = 1500;           // ms of dwell before a learn bubble (settings can change it)
  ngc.reduceMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  let Plotly = null;
  import("nicegui-plotly").then((m) => (Plotly = m.Plotly)).catch(() => {});

  const emit = (name, args) => { if (typeof emitEvent === "function") emitEvent(name, args || {}); };
  const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

  // ---------------------------------------------------------------- learn bubbles
  let dwell = null, hideTimer = null, bubble = null, bubbleFor = null, spent = null;
  // `spent`: the element whose bubble was just shown; it stays quiet until the pointer leaves it,
  // so reading a chart never re-triggers its bubble.

  ngc.setHints = (h) => { ngc.hints = h || {}; };
  fetch("/ngc/hints.json").then((r) => r.json()).then(ngc.setHints).catch(() => {});
  ngc.setDelay = (ms) => { ngc.delay = ms; };

  function bubbleEl() {
    if (!bubble) {
      bubble = document.createElement("div");
      bubble.className = "learn-bubble";
      bubble.setAttribute("role", "tooltip");
      bubble.addEventListener("mouseenter", () => clearTimeout(hideTimer));
      bubble.addEventListener("mouseleave", () => scheduleHide());
      document.body.appendChild(bubble);
    }
    return bubble;
  }

  function showBubble(el) {
    const key = el.dataset.learn;
    const h = ngc.hints[key];
    if (!h) return;
    const b = bubbleEl();
    b.innerHTML =
      `<div class="lb-title">${esc(h.title)}</div><div class="lb-text">${esc(h.text)}</div>` +
      (h.topic ? `<a class="lb-more" href="#" data-key="${esc(key)}">Learn more <span aria-hidden="true">→</span></a>` : "");
    const more = b.querySelector(".lb-more");
    if (more) more.onclick = (e) => { e.preventDefault(); hideBubble(); emit("ngc_learn", { key }); };
    b.classList.add("show");
    bubbleFor = el;
    spent = el;
    place(b, el);
  }

  function place(b, el) {
    const r = el.getBoundingClientRect(), bw = Math.min(340, window.innerWidth - 24);
    b.style.maxWidth = bw + "px";
    const card = el.closest(".chart-card");
    let x, y;
    if (card) {                       // charts: anchor at the card's top-right corner, never over the data
      const c = card.getBoundingClientRect();
      x = c.right - bw - 8; y = c.top + 40;
    } else if (el.closest(".ngc-rail")) {   // the rail: beside it, never over the next button
      x = r.right + 10; y = r.top;
    } else {
      x = r.left; y = r.bottom + 8;
    }
    const bh = b.offsetHeight || 120;
    if (y + bh > window.innerHeight - 8) y = Math.max(8, r.top - bh - 8);
    x = Math.max(8, Math.min(x, window.innerWidth - bw - 8));
    b.style.left = x + "px"; b.style.top = y + "px";
  }

  function hideBubble() {
    clearTimeout(dwell); clearTimeout(hideTimer);
    if (bubble) bubble.classList.remove("show");
    bubbleFor = null;
  }
  function scheduleHide() { clearTimeout(hideTimer); hideTimer = setTimeout(hideBubble, 260); }
  ngc.hideBubble = hideBubble;

  document.addEventListener("mouseover", (e) => {
    const el = e.target.closest && e.target.closest("[data-learn]");
    if (!el || (bubble && bubble.contains(e.target))) return;
    if (el === bubbleFor) { clearTimeout(hideTimer); return; }
    if (el === spent) return;
    clearTimeout(dwell);
    dwell = setTimeout(() => showBubble(el), ngc.delay);
  });
  document.addEventListener("mouseout", (e) => {
    const el = e.target.closest && e.target.closest("[data-learn]");
    if (!el) return;
    if (e.relatedTarget && (el.contains(e.relatedTarget) || (bubble && bubble.contains(e.relatedTarget)))) return;
    clearTimeout(dwell);
    if (el === spent) spent = null;
    if (el === bubbleFor) scheduleHide();
  });
  document.addEventListener("mousedown", (e) => {
    if (bubble && !bubble.contains(e.target)) hideBubble();
  }, true);
  document.addEventListener("focusin", (e) => {
    const el = e.target.closest && e.target.closest("[data-learn]");
    if (!el || ngc.delay >= 1e6) return;
    let keyboard = false;
    try { keyboard = e.target.matches(":focus-visible"); } catch (err) {}
    if (!keyboard) return;            // a mouse click focuses too; only keyboard focus explains
    clearTimeout(dwell);
    dwell = setTimeout(() => showBubble(el), 700);
  });
  document.addEventListener("focusout", () => { clearTimeout(dwell); scheduleHide(); });
  // the (i) in each card title opens its bubble at once
  document.addEventListener("click", (e) => {
    const i = e.target.closest && e.target.closest(".learn-now");
    if (!i) return;
    e.preventDefault(); e.stopPropagation();
    const el = i.closest("[data-learn]");
    if (el) showBubble(el);
  });
  window.addEventListener("scroll", () => bubbleFor && place(bubble, bubbleFor), true);

  // ---------------------------------------------------------------- linked charts and cursor
  let cursorX = null, syncing = false;
  const tsPlots = () => Array.from(document.querySelectorAll(".chart-card[data-ts='1'] .js-plotly-plot"));

  function overlay(gd, cls) {
    let o = gd.querySelector(":scope > ." + cls);
    if (!o) {
      if (getComputedStyle(gd).position === "static") gd.style.position = "relative";
      o = document.createElement("div");
      o.className = "plot-vline " + cls;
      gd.appendChild(o);
    }
    return o;
  }

  function drawLine(gd, cls, x) {
    const fl = gd._fullLayout;
    const o = overlay(gd, cls);
    if (x === null || !fl || !fl.xaxis || !fl._size) { o.style.display = "none"; return; }
    const r = fl.xaxis.range;
    if (x < Math.min(r[0], r[1]) || x > Math.max(r[0], r[1])) { o.style.display = "none"; return; }
    o.style.display = "block";
    o.style.left = fl._size.l + fl.xaxis.l2p(x) + "px";
    o.style.top = fl._size.t + "px";
    o.style.height = fl._size.h + "px";
  }

  ngc.cursor = (x) => { cursorX = x; tsPlots().forEach((gd) => drawLine(gd, "cursor-line", x)); };

  function wire(gd) {
    if (gd.__ngcWired || typeof gd.on !== "function") return;
    gd.__ngcWired = true;
    gd.on("plotly_hover", (ev) => {
      const x = ev.points && ev.points.length ? ev.points[0].x : null;
      tsPlots().forEach((o) => { if (o !== gd) drawLine(o, "hover-line", x); });
    });
    gd.on("plotly_unhover", () => tsPlots().forEach((o) => drawLine(o, "hover-line", null)));
    gd.on("plotly_click", (ev) => {
      if (ev.points && ev.points.length) emit("ngc_seek", { x: ev.points[0].x });
    });
    gd.on("plotly_relayout", (ev) => {
      drawLine(gd, "cursor-line", cursorX);
      if (!Plotly) { try { Plotly = getElement(gd.id.replace(/^c/, "")).Plotly; } catch (e) {} }
      if (syncing || !Plotly || !ngc.linkZoom) return;
      const upd = {};
      if ("xaxis.range[0]" in ev) { upd["xaxis.range"] = [ev["xaxis.range[0]"], ev["xaxis.range[1]"]]; }
      else if (ev["xaxis.autorange"]) { upd["xaxis.autorange"] = true; }
      else return;
      syncing = true;
      Promise.all(tsPlots().filter((o) => o !== gd).map((o) => Plotly.relayout(o, upd)))
        .finally(() => { syncing = false; tsPlots().forEach((o) => drawLine(o, "cursor-line", cursorX)); });
    });
    gd.on("plotly_afterplot", () => drawLine(gd, "cursor-line", cursorX));
  }
  ngc.linkZoom = true;
  const watch = () => new MutationObserver(() => {
    tsPlots().forEach((gd) => { wire(gd); drawLine(gd, "cursor-line", cursorX); });
  }).observe(document.body, { childList: true, subtree: true });
  if (document.body) watch(); else document.addEventListener("DOMContentLoaded", watch);

  // ---------------------------------------------------------------- spotlight (guided tour)
  let spot = null, spotTimer = null, spotSpec = null;

  ngc.spotlight = (spec) => {
    spotSpec = spec;
    hideBubble();
    if (!spot) {
      spot = document.createElement("div");
      spot.className = "spot";
      spot.innerHTML = '<div class="spot-dim t"></div><div class="spot-dim r"></div><div class="spot-dim b"></div>' +
        '<div class="spot-dim l"></div><div class="spot-ring"></div><div class="spot-card" role="dialog" aria-modal="false"></div>';
      document.body.appendChild(spot);
    }
    const card = spot.querySelector(".spot-card");
    const dots = Array.from({ length: spec.total || 0 }, (_, i) =>
      `<span class="dot ${i < spec.step ? "done" : ""} ${i === spec.step ? "now" : ""}"></span>`).join("");
    card.innerHTML =
      `<div class="sc-head"><span class="sc-chapter">${esc(spec.chapter || "")}</span>` +
      `<button class="sc-x" title="Leave the tour (Esc)" aria-label="Leave the tour">✕</button></div>` +
      `<div class="sc-title">${esc(spec.title)}</div><div class="sc-body">${spec.body || ""}</div>` +
      (spec.demonstrates ? `<div class="sc-demo"><div class="sc-demo-h">What this demonstrates</div>${spec.demonstrates}</div>` : "") +
      (spec.waiting ? `<div class="sc-wait">${esc(spec.waiting)}</div>` : "") +
      `<div class="sc-foot"><div class="sc-dots">${dots}</div><div class="sc-btns">` +
      (spec.canBack ? '<button class="sc-btn ghost" data-a="back">Back</button>' : "") +
      (spec.doLabel ? `<button class="sc-btn ${spec.nextLabel ? "ghost" : "primary"}" data-a="do">${esc(spec.doLabel)}</button>` : "") +
      (spec.nextLabel ? `<button class="sc-btn primary" data-a="next">${esc(spec.nextLabel)}</button>` : "") +
      "</div></div>";
    card.querySelectorAll("[data-a]").forEach((b) => (b.onclick = () => emit("ngc_tour", { action: b.dataset.a })));
    card.querySelector(".sc-x").onclick = () => emit("ngc_tour", { action: "exit" });
    spot.classList.add("show");
    spot.classList.toggle("modal", !spec.selector);
    clearInterval(spotTimer);
    spotTimer = setInterval(positionSpot, 200);
    positionSpot();
    const primary = card.querySelector(".sc-btn.primary") || card.querySelector(".sc-btn");
    if (primary && !spec.selector) primary.focus({ preventScroll: true });
  };

  ngc.spotState = () => spotSpec;      // the open coach mark, for tests to observe
  ngc.spotlightOff = () => {
    clearInterval(spotTimer);
    spotSpec = null;
    if (spot) spot.classList.remove("show");
  };

  function positionSpot() {
    if (!spot || !spotSpec) return;
    const card = spot.querySelector(".spot-card");
    const ring = spot.querySelector(".spot-ring");
    const [t, r, b, l] = ["t", "r", "b", "l"].map((c) => spot.querySelector(".spot-dim." + c));
    const W = window.innerWidth, H = window.innerHeight;
    const el = spotSpec.selector ? document.querySelector(spotSpec.selector) : null;
    const visible = el && el.offsetParent !== null;
    if (!visible) {                                   // centred card; the target may appear later
      Object.assign(t.style, { left: 0, top: 0, width: W + "px", height: H + "px" });
      [r, b, l].forEach((d) => (d.style.width = d.style.height = 0));
      ring.style.display = "none";
      const cw = card.offsetWidth, ch = card.offsetHeight;
      card.style.left = (W - cw) / 2 + "px"; card.style.top = Math.max(16, (H - ch) / 2) + "px";
      return;
    }
    if (!el.__ngcScrolled) { el.scrollIntoView({ block: "nearest", behavior: ngc.reduceMotion ? "auto" : "smooth" }); el.__ngcScrolled = true; }
    const p = 6, q = el.getBoundingClientRect();
    const x0 = Math.max(0, q.left - p), y0 = Math.max(0, q.top - p), x1 = Math.min(W, q.right + p), y1 = Math.min(H, q.bottom + p);
    Object.assign(t.style, { left: 0, top: 0, width: W + "px", height: y0 + "px" });
    Object.assign(b.style, { left: 0, top: y1 + "px", width: W + "px", height: Math.max(0, H - y1) + "px" });
    Object.assign(l.style, { left: 0, top: y0 + "px", width: x0 + "px", height: y1 - y0 + "px" });
    Object.assign(r.style, { left: x1 + "px", top: y0 + "px", width: Math.max(0, W - x1) + "px", height: y1 - y0 + "px" });
    Object.assign(ring.style, { display: "block", left: x0 + "px", top: y0 + "px", width: x1 - x0 + "px", height: y1 - y0 + "px" });
    const cw = card.offsetWidth, ch = card.offsetHeight, gap = 14;
    let cx, cy;
    if (W - x1 > cw + gap) { cx = x1 + gap; cy = y0; }                 // right of the target
    else if (x0 > cw + gap) { cx = x0 - cw - gap; cy = y0; }           // left
    else if (H - y1 > ch + gap) { cx = x0; cy = y1 + gap; }            // below
    else { cx = x0; cy = Math.max(8, y0 - ch - gap); }                 // above
    card.style.left = Math.max(8, Math.min(cx, W - cw - 8)) + "px";
    card.style.top = Math.max(8, Math.min(cy, H - ch - 8)) + "px";
  }
  window.addEventListener("resize", positionSpot);

  // ---------------------------------------------------------------- shortcuts
  // Space plays.  Switches, checkboxes, options and sliders keep Space for themselves (they toggle with it);
  // buttons don't, because Enter activates a focused button and a button left focused by a mouse click
  // would otherwise swallow or double the key.  Capture phase, so Quasar's own handlers never see it.
  const KEEPS_SPACE = "[role=switch], [role=checkbox], [role=radio], [role=option], [role=slider], .q-toggle, .q-checkbox, .q-radio, .q-slider";
  document.addEventListener("keydown", (e) => {
    if (e.key !== " " || e.ctrlKey || e.metaKey || e.altKey) return;
    const t = e.target.closest ? e.target : null;
    if (t && t.closest("input, textarea, select, [contenteditable='true']")) return;
    if (t && t.closest(KEEPS_SPACE)) return;
    e.preventDefault(); e.stopPropagation();
    if (document.activeElement && document.activeElement !== document.body) document.activeElement.blur();
    emit("ngc_key", { k: "play" });
  }, true);

  // The palette opens on the server's reply, so keys typed straight after Ctrl+K would be lost.  Hold them
  // until its input is on screen, then focus it and hand them over.
  let paletteKeys = null, paletteEnter = false;
  function awaitPalette() {
    paletteKeys = ""; paletteEnter = false;
    const t0 = performance.now();
    const tick = () => {
      const inp = document.querySelector(".ngc-palette input");
      if (inp && inp.offsetParent !== null) {
        inp.focus();
        if (paletteKeys) { inp.value = paletteKeys; inp.dispatchEvent(new Event("input", { bubbles: true })); }
        // Enter came before the input existed: send the text and the Enter together, so the server picks
        // the top hit for exactly this text.
        if (paletteEnter) emit("ngc_palette", { q: paletteKeys });
        paletteKeys = null;
      } else if (performance.now() - t0 < 2000) requestAnimationFrame(tick);
      else paletteKeys = null;
    };
    requestAnimationFrame(tick);
  }
  window.addEventListener("keydown", (e) => {
    if (paletteKeys === null || e.ctrlKey || e.metaKey || e.altKey) return;
    if (e.key.length === 1) paletteKeys += e.key;
    else if (e.key === "Backspace") paletteKeys = paletteKeys.slice(0, -1);
    else if (e.key === "Enter") paletteEnter = true;
    else return;
    e.preventDefault(); e.stopImmediatePropagation();
  }, true);

  document.addEventListener("keydown", (e) => {
    const typing = e.target.closest && e.target.closest("input, textarea, select, [contenteditable='true']");
    const mod = e.ctrlKey || e.metaKey;
    if (mod && e.key.toLowerCase() === "k") { e.preventDefault(); awaitPalette(); emit("ngc_key", { k: "palette" }); return; }
    if (e.key === "Escape") { hideBubble(); if (spotSpec) emit("ngc_tour", { action: "exit" }); return; }
    if (typing) return;
    if (mod && e.key.toLowerCase() === "z") { e.preventDefault(); emit("ngc_key", { k: e.shiftKey ? "redo" : "undo" }); return; }
    if (mod && e.key.toLowerCase() === "y") { e.preventDefault(); emit("ngc_key", { k: "redo" }); return; }
    if (mod && e.key === "Enter") { e.preventDefault(); emit("ngc_key", { k: "run" }); return; }
    if (mod) return;
    if (e.key === "ArrowRight") emit("ngc_key", { k: "next" });
    else if (e.key === "ArrowLeft") emit("ngc_key", { k: "prev" });
    else if (e.key === "?") emit("ngc_key", { k: "help" });
    else if (e.key === "l" || e.key === "L") emit("ngc_key", { k: "learn" });
  });
})();
