"use strict";

// Screen for drawing a track with the mouse. It works on control points and shows the finished track.
const Editor = (() => {
  const field = { width: 160, height: 100 };  // Visible drawing area in metres, centered on the origin
  const storageKey = "drawnTrack";
  const get = id => document.getElementById(id);
  const canvas = get("sheet"), ctx = canvas.getContext("2d");
  const hints = {
    draw: "Farenin sol tuşunu basılı tutup pisti tek seferde çiz. Bıraktığında yol yumuşatılır ve kendiliğinden kapanır.",
    edit: "Beyaz noktaları sürükleyerek yolu düzelt. Çift tıklamak noktayı siler, yola tıklamak yeni nokta ekler.",
    start: "Başlangıç çizgisi nerede olsun istiyorsan yola tıkla. Düzlükte olması en iyisidir."
  };
  let state = { controls: null, width: 4.5, reverse: false, start: null };
  let track = null, tool = "draw", stroke = null, grabbed = -1, moved = false, hover = -1, undo = [], done = null;

  const distance = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
  const scale = () => Math.min(canvas.clientWidth / field.width, canvas.clientHeight / field.height);
  const locate = event => {
    const box = canvas.getBoundingClientRect(), k = scale();
    return { x: (event.clientX - box.left - box.width / 2) / k, y: (event.clientY - box.top - box.height / 2) / k };
  };
  const closest = p => state.controls ? state.controls.reduce((best, q, i) =>
    distance(p, q) < 12 / scale() && (best < 0 || distance(p, q) < distance(p, state.controls[best])) ? i : best, -1) : -1;

  function remember() {
    undo.push(structuredClone(state));
    if (undo.length > 60) undo.shift();
  }

  function save() {
    try {
      localStorage.setItem(storageKey, JSON.stringify(state));
    } catch { /* Private windows may refuse storage. Drawing still works. */ }
  }

  function restore() {
    try {
      const saved = JSON.parse(localStorage.getItem(storageKey));
      const number = p => Number.isFinite(p?.x) && Number.isFinite(p?.y);
      if (saved?.controls?.length >= 5 && saved.controls.every(number) && [4, 4.5, 5].includes(saved.width)) {
        state = { controls: saved.controls, width: saved.width, reverse: !!saved.reverse, start: number(saved.start) ? saved.start : null };
      }
    } catch { /* Start with an empty sheet. */ }
  }

  function update() {
    track = state.controls ? DrawnTrack.build(state.controls, state) : null;
    get("drawLength").textContent = track ? Math.round(track.length) + " m" : "—";
    get("drawCones").textContent = track ? track.cones.length : "—";
    get("drawState").textContent = track ? track.message || "Pist sürüşe hazır." : "Henüz bir pist çizmedin.";
    get("drawState").className = !track ? "" : track.message ? "bad" : "good";
    get("drive").disabled = !track || !!track.message;
    get("undo").disabled = !undo.length;
    get("clear").disabled = get("reverse").disabled = !track;
    for (const button of document.querySelectorAll("[data-tool]")) {
      button.setAttribute("aria-pressed", button.dataset.tool === tool);
      button.disabled = button.dataset.tool !== "draw" && !track;
    }
    for (const button of document.querySelectorAll("[data-width]")) {
      button.setAttribute("aria-pressed", Number(button.dataset.width) === state.width);
    }
    get("hint").textContent = hints[tool];
    canvas.style.cursor = tool === "edit" ? (grabbed >= 0 ? "grabbing" : hover >= 0 ? "grab" : "copy") : tool === "start" ? "pointer" : "crosshair";
    paint();
  }

  function paint() {
    const width = canvas.clientWidth, height = canvas.clientHeight, ratio = window.devicePixelRatio;
    if (!width || !height) return;
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
    const k = scale();
    ctx.setTransform(k * ratio, 0, 0, k * ratio, width * ratio / 2, height * ratio / 2);
    ctx.fillStyle = "#2f4030";
    ctx.fillRect(-width / k, -height / k, 2 * width / k, 2 * height / k);
    const grass = Scenery.pattern(ctx, "grassCoarse");
    grass.setTransform(new DOMMatrix().scale(1 / 6));
    ctx.globalAlpha = 0.35;
    ctx.fillStyle = grass;
    ctx.fillRect(-width / k, -height / k, 2 * width / k, 2 * height / k);
    ctx.globalAlpha = 1;
    ctx.lineWidth = 1 / k;
    for (const [gap, color] of [[5, "#ffffff0c"], [20, "#ffffff1f"]]) {
      ctx.strokeStyle = color;
      ctx.beginPath();
      for (let x = -Math.floor(width / 2 / k / gap) * gap; x < width / 2 / k; x += gap) {
        ctx.moveTo(x, -height / k);
        ctx.lineTo(x, height / k);
      }
      for (let y = -Math.floor(height / 2 / k / gap) * gap; y < height / 2 / k; y += gap) {
        ctx.moveTo(-width / k, y);
        ctx.lineTo(width / k, y);
      }
      ctx.stroke();
    }
    if (track && !stroke) {
      Renderer.road(ctx, track, k, false);
      ctx.fillStyle = "#ff3b30a0";
      for (const p of track.issues) {
        ctx.beginPath();
        ctx.arc(p.x, p.y, track.width / 2, 0, 2 * Math.PI);
        ctx.fill();
      }
      arrow(track.center, k);
      if (tool === "edit") {
        state.controls.forEach((p, i) => {
          ctx.beginPath();
          ctx.arc(p.x, p.y, (i === hover || i === grabbed ? 8 : 6) / k, 0, 2 * Math.PI);
          ctx.fillStyle = i === grabbed ? "#b5fa64" : "#fff";
          ctx.fill();
          ctx.lineWidth = 2 / k;
          ctx.strokeStyle = "#111920";
          ctx.stroke();
        });
      }
    }
    if (stroke) {
      ctx.lineCap = ctx.lineJoin = "round";
      for (const [color, size] of [["#5a6066b0", state.width], ["#b5fa64", 3 / k]]) {
        ctx.beginPath();
        for (const p of stroke) ctx.lineTo(p.x, p.y);
        ctx.strokeStyle = color;
        ctx.lineWidth = size;
        ctx.stroke();
      }
      // Where the road will be closed
      ctx.setLineDash([1.5, 1.5]);
      ctx.beginPath();
      ctx.moveTo(stroke.at(-1).x, stroke.at(-1).y);
      ctx.lineTo(stroke[0].x, stroke[0].y);
      ctx.strokeStyle = "#ffffff90";
      ctx.lineWidth = 2 / k;
      ctx.stroke();
      ctx.setLineDash([]);
    }
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    ctx.fillStyle = "#e6ece8";
    ctx.fillRect(24, height - 28, 20 * k, 3);
    ctx.font = "12px Consolas, monospace";
    ctx.fillText("20 m", 24, height - 36);
    if (!track && !stroke) {
      ctx.textAlign = "center";
      ctx.font = "600 22px 'Segoe UI', sans-serif";
      ctx.fillText("Pistini buraya çiz", width / 2, height / 2 - 6);
      ctx.font = "14px 'Segoe UI', sans-serif";
      ctx.fillStyle = "#c3d0c6";
      ctx.fillText("Basılı tut, turu çiz, bırak", width / 2, height / 2 + 20);
    }
  }

  // Driving direction, just after the start line
  function arrow(center, k) {
    const p = center[8], size = Math.max(1.3, 9 / k);
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(p.heading);
    ctx.scale(size, size);
    ctx.beginPath();
    for (const [x, y] of [[1.2, 0], [-0.7, -0.9], [-0.25, 0], [-0.7, 0.9]]) ctx.lineTo(x, y);
    ctx.closePath();
    ctx.fillStyle = "#b5fa64";
    ctx.fill();
    ctx.restore();
  }

  canvas.onpointerdown = event => {
    if (!event.isPrimary || event.button !== 0) return;
    const p = locate(event);
    canvas.setPointerCapture(event.pointerId);
    if (tool === "draw") {
      stroke = [p];
    } else if (tool === "start") {
      remember();
      state.start = p;
      save();
    } else {
      grabbed = closest(p);
      if (grabbed < 0) {
        // Insert a point into the nearest leg.
        let best = -1, least = 6;
        state.controls.forEach((a, i) => {
          const b = state.controls[(i + 1) % state.controls.length];
          const extra = distance(a, p) + distance(p, b) - distance(a, b);
          if (extra < least) { least = extra; best = i; }
        });
        if (best < 0) return;
        remember();
        state.controls.splice(best + 1, 0, p);
        grabbed = best + 1;
        moved = true;
      } else {
        moved = false;
      }
    }
    update();
  };
  canvas.onpointermove = event => {
    if (!event.isPrimary) return;
    const p = locate(event);
    if (stroke) {
      if (distance(p, stroke.at(-1)) > 0.4) {
        stroke.push(p);
        paint();
      }
    } else if (grabbed >= 0) {
      if (!moved) remember();
      moved = true;
      state.controls[grabbed] = p;
      update();
    } else if (tool === "edit" && closest(p) !== hover) {
      hover = closest(p);
      update();
    }
  };
  canvas.onpointerup = event => {
    if (!event.isPrimary) return;
    if (stroke) {
      const controls = DrawnTrack.fromStroke(stroke);
      stroke = null;
      if (controls) {
        remember();
        state = { ...state, controls, start: null, reverse: false };
      }
      update();
      if (!controls) get("hint").textContent = "Çizgi çok kısa kaldı. Daha büyük bir tur çiz.";
    }
    if (grabbed >= 0) {
      grabbed = -1;
      update();
    }
    save();
  };
  canvas.onpointercancel = () => {
    stroke = null;
    grabbed = -1;
    update();
  };
  canvas.ondblclick = event => {
    const i = closest(locate(event));
    if (tool !== "edit" || i < 0 || state.controls.length <= 5) return;
    remember();
    state.controls.splice(i, 1);
    hover = -1;
    save();
    update();
  };

  for (const button of document.querySelectorAll("[data-tool]")) {
    button.onclick = () => {
      tool = button.dataset.tool;
      hover = -1;
      update();
    };
  }
  function change(edit) {
    remember();
    edit();
    save();
    update();
  }
  for (const button of document.querySelectorAll("[data-width]")) {
    button.onclick = () => change(() => { state.width = Number(button.dataset.width); });
  }
  // Keep the start line where it is when the direction changes.
  get("reverse").onclick = () => change(() => {
    state.start = { x: track.center[0].x, y: track.center[0].y };
    state.reverse = !state.reverse;
  });
  get("clear").onclick = () => {
    tool = "draw";
    change(() => { state = { ...state, controls: null, start: null, reverse: false }; });
  };
  get("undo").onclick = () => {
    if (!undo.length) return;
    state = undo.pop();
    if (!state.controls) tool = "draw";
    hover = -1;
    save();
    update();
  };

  function close(result) {
    get("editor").hidden = true;
    stroke = null;
    grabbed = -1;
    const finish = done;
    done = null;
    finish?.(result);
  }
  get("cancelDraw").onclick = () => close(null);
  get("drive").onclick = () => close(track);
  addEventListener("keydown", event => {
    if (!done) return;
    if (event.key === "Escape") close(null);
    if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === "z") {
      event.preventDefault();
      get("undo").click();
    }
  });
  addEventListener("resize", () => { if (done) paint(); });

  // Calls back with the finished track, or with null when the user leaves without driving it.
  function open(callback) {
    done = callback;
    get("editor").hidden = false;
    update();
  }

  restore();
  return { open, isOpen: () => !!done };
})();
