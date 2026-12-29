"use strict";

const Renderer = (() => {
  function bounds(points) {
    const xs = points.map(p => p.x), ys = points.map(p => p.y);
    const x = Math.min(...xs), y = Math.min(...ys);
    const width = Math.max(...xs) - x, height = Math.max(...ys) - y;
    return { x: x + width / 2, y: y + height / 2, width, height };
  }

  // The board sends a few points of its line. A smooth curve from the car through all of them (centripetal Catmull-Rom).
  function curve(line) {
    const last = line.at(-1), before = line.at(-2) ?? { x: 0, y: 0 };
    const p = [{ x: -2, y: 0 }, { x: 0, y: 0 }, ...line, { x: 2 * last.x - before.x, y: 2 * last.y - before.y }];
    const mix = (a, b, from, to, t) => {
      const share = (t - from) / (to - from);
      return { x: a.x + share * (b.x - a.x), y: a.y + share * (b.y - a.y) };
    };
    const points = [p[1]];
    for (let i = 1; i < p.length - 2; i++) {
      const t = [0];
      for (let k = 0; k < 3; k++) t.push(t[k] + Math.sqrt(Math.max(0.01, Math.hypot(p[i + k].x - p[i + k - 1].x, p[i + k].y - p[i + k - 1].y))));
      for (let step = 1; step <= 8; step++) {
        const at = t[1] + step / 8 * (t[2] - t[1]);
        const a = mix(p[i - 1], p[i], t[0], t[1], at), b = mix(p[i], p[i + 1], t[1], t[2], at), c = mix(p[i + 1], p[i + 2], t[2], t[3], at);
        points.push(mix(mix(a, b, t[0], t[2], at), mix(b, c, t[1], t[3], at), t[1], t[2], at));
      }
    }
    return points;
  }

  function stroke(ctx, points, color, width) {
    ctx.beginPath();
    for (const p of points) ctx.lineTo(p.x, p.y);
    ctx.closePath();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();
  }

  function grid(ctx, scale) {
    const spacing = 5 * scale;
    const extent = Math.max(ctx.canvas.width, ctx.canvas.height) / scale;
    const left = -ctx.getTransform().e / scale;
    const top = -ctx.getTransform().f / scale;
    ctx.beginPath();
    for (let x = Math.ceil(left / 5) * 5; x < left + extent; x += 5) {
      ctx.moveTo(x, top);
      ctx.lineTo(x, top + extent);
    }
    for (let y = Math.ceil(top / 5) * 5; y < top + extent; y += 5) {
      ctx.moveTo(left, y);
      ctx.lineTo(left + extent, y);
    }
    ctx.strokeStyle = "#16202b";
    ctx.lineWidth = Math.min(1, spacing / 25) / scale;
    ctx.stroke();
  }

  // Grass, trees and shadows seen from above.
  function terrain(ctx, track, left, top, width, height) {
    const { theme, trees } = Scenery.of(track);
    ctx.fillStyle = Scenery.css(Scenery.mix(theme.grass[0], theme.grass[1], 0.75));
    ctx.fillRect(left, top, width, height);
    for (const [name, density] of [["grassCoarse", 6], ["grassFine", 34]]) {
      const pattern = Scenery.pattern(ctx, name);
      pattern.setTransform(new DOMMatrix().scale(1 / density));
      ctx.globalAlpha = name === "grassCoarse" ? 0.55 : 1;
      ctx.fillStyle = pattern;
      ctx.fillRect(left, top, width, height);
    }
    ctx.globalAlpha = 1;
    const visible = trees.filter(p => p.x > left - 4 && p.y > top - 4 && p.x < left + width + 4 && p.y < top + height + 4);
    for (const tree of visible) {
      const radius = 1.8 * tree.size;
      ctx.fillStyle = "rgba(8, 16, 10, 0.35)";
      ctx.beginPath();
      ctx.arc(tree.x + 0.8, tree.y + 0.9, radius, 0, 2 * Math.PI);
      ctx.fill();
      const fill = ctx.createRadialGradient(tree.x - 0.5, tree.y - 0.6, 0.1, tree.x, tree.y, radius);
      fill.addColorStop(0, tree.kind < 4 ? "#5f8a4c" : "#8aa552");
      fill.addColorStop(1, tree.kind < 4 ? "#1f3a28" : "#3f5c2a");
      ctx.fillStyle = fill;
      ctx.beginPath();
      for (let k = 0; k <= 18; k++) {
        const angle = k * Math.PI / 9, r = radius * (k % 2 ? 0.86 : 1);
        ctx.lineTo(tree.x + r * Math.cos(angle), tree.y + r * Math.sin(angle));
      }
      ctx.fill();
    }
  }

  function road(ctx, track, scale, compact) {
    ctx.lineJoin = "round";
    if (compact) {
      stroke(ctx, track.center, "#080d13", track.width + 1.2);
      stroke(ctx, track.center, "#303b47", track.width);
      stroke(ctx, track.center, "#a4b5bf", 1.6 / scale);
      return;
    }
    stroke(ctx, track.center, "#6b624a88", track.width + 1.5);
    stroke(ctx, track.center, "#5e5844", track.width + 0.8);
    stroke(ctx, track.center, "#4d5257", track.width);
    const asphalt = Scenery.pattern(ctx, "asphalt");
    asphalt.setTransform(new DOMMatrix().scale(1 / 40));
    stroke(ctx, track.center, asphalt, track.width);
    stroke(ctx, track.center, "#0c0e1222", 1.7);
    for (const edge of [track.left, track.right]) {
      stroke(ctx, edge, "#e4e8e6", Math.max(0.1, 1.15 / scale));
    }
    for (const start of track.lines || [track.center[0]]) {
      ctx.save();
      ctx.translate(start.x, start.y);
      ctx.rotate(start.heading);
      const square = track.width / 12;
      for (let row = 0; row < 12; row++) {
        for (let col = 0; col < 3; col++) {
          ctx.fillStyle = (row + col) % 2 ? "#111720" : "#f5f7fa";
          ctx.fillRect((col - 1.5) * square, (row - 6) * square, square, square);
        }
      }
      ctx.restore();
    }
    for (const cone of track.cones) {
      const radius = Math.max(0.16, 3 / scale);
      if (cone.down) {
        // Lying on its side
        ctx.save();
        ctx.translate(cone.x, cone.y);
        ctx.rotate(cone.x * 7);
        ctx.fillStyle = cone.side === "left" ? "#2f7ff0" : "#ffc627";
        ctx.beginPath();
        for (const [px, py] of [[-1, -1], [2.4, -0.25], [2.4, 0.25], [-1, 1]]) ctx.lineTo(px * radius, py * radius);
        ctx.fill();
        ctx.restore();
        continue;
      }
      ctx.fillStyle = "#0009";
      ctx.beginPath();
      ctx.arc(cone.x + radius * 0.35, cone.y + radius * 0.4, radius * 1.1, 0, 2 * Math.PI);
      ctx.fill();
      ctx.beginPath();
      ctx.arc(cone.x, cone.y, radius, 0, 2 * Math.PI);
      ctx.fillStyle = cone.side === "left" ? "#2f7ff0" : "#ffc627";
      ctx.fill();
      ctx.beginPath();
      ctx.arc(cone.x, cone.y, radius * 0.45, 0, 2 * Math.PI);
      ctx.fillStyle = cone.side === "left" ? "#f4f6f8" : "#22262c";
      ctx.fill();
    }
  }

  function water(ctx, track) {
    ctx.strokeStyle = "rgba(90, 165, 215, 0.5)";
    ctx.lineWidth = track.width;
    ctx.lineCap = "butt";
    for (const { points } of track.wet || []) {
      ctx.beginPath();
      points.forEach((p, i) => i ? ctx.lineTo(p.x, p.y) : ctx.moveTo(p.x, p.y));
      ctx.stroke();
    }
  }

  // Objects beside the track, seen from above
  function things(ctx, objects, scale) {
    const colors = { person: "#e98a5b", tyres: "#15181b", barrier: "#d8453a", grass: "#7fa04a", post: "#b9c2c8", box: "#a27a4e" };
    for (const { kind, pieces } of objects) {
      ctx.fillStyle = ctx.strokeStyle = colors[kind];
      ctx.lineCap = "round";
      ctx.lineWidth = Math.max(0.12, 1.5 / scale);
      ctx.beginPath();
      for (const piece of pieces) {
        if (piece.x2 !== undefined) {
          ctx.moveTo(piece.x, piece.y);
          ctx.lineTo(piece.x2, piece.y2);
        } else {
          const r = Math.max(piece.r, 1.6 / scale);
          ctx.moveTo(piece.x + r, piece.y);
          ctx.arc(piece.x, piece.y, r, 0, 2 * Math.PI);
        }
      }
      pieces[0].x2 === undefined ? ctx.fill() : ctx.stroke();
    }
  }

  function vehicle(ctx, car, scale, compact = false) {
    const team = car.livery === "team", { accent, edge } = Cockpit.liveries[car.livery] || Cockpit.liveries.standard;
    ctx.save();
    ctx.translate(car.x, car.y);
    ctx.rotate(car.heading);
    if (compact) {
      ctx.scale(1 / scale, 1 / scale);
      ctx.fillStyle = accent;
      ctx.strokeStyle = "#121820";
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.moveTo(8, 0);
      ctx.lineTo(-6, -5);
      ctx.lineTo(-3, 0);
      ctx.lineTo(-6, 5);
      ctx.closePath();
      ctx.stroke();
      ctx.fill();
      ctx.restore();
      return;
    }
    // Maintain a legible marker in the overview. Close views use metre dimensions.
    const size = Math.max(1, 23 / scale);
    ctx.scale(size, size);
    if (car.wheels) ctx.translate(0.75, 0);  // The position is the rear axle
    const shape = (points, color) => {
      for (const side of [1, -1]) {
        ctx.beginPath();
        for (const [x, y] of points) ctx.lineTo(x, side * y);
        ctx.closePath();
        ctx.fillStyle = color;
        ctx.fill();
      }
    };
    ctx.save();
    ctx.translate(0.1, 0.12);
    shape([[-1, 0], [-1, 0.5], [0.9, 0.62], [1.5, 0.6], [1.5, 0]], "#0006");
    ctx.restore();
    ctx.strokeStyle = "#1a2027";
    ctx.lineWidth = 0.04;
    for (const x of [-0.825, 0.825]) {
      for (const y of [-0.58, 0.58]) {
        ctx.beginPath();
        ctx.moveTo(x - 0.22, y * 0.3);
        ctx.lineTo(x, y);
        ctx.lineTo(x + 0.2, y * 0.25);
        ctx.stroke();
        ctx.save();
        ctx.translate(x, y);
        if (x > 0) ctx.rotate(car.steering);
        ctx.fillStyle = "#0b0e12";
        ctx.beginPath();
        ctx.roundRect(-0.25, -0.1, 0.5, 0.2, 0.05);
        ctx.fill();
        ctx.fillStyle = "#3c434a";
        ctx.fillRect(-0.2, -0.03, 0.4, 0.06);
        ctx.restore();
      }
    }
    shape([[1.24, 0], [1.24, 0.6], [1.46, 0.6], [1.5, 0]], "#1b222a");
    shape([[1.42, 0], [1.42, 0.6], [1.46, 0.6], [1.5, 0]], team ? edge : accent);
    shape([[-1.1, 0], [-1.1, 0.5], [-0.88, 0.5], [-0.88, 0]], "#1b222a");
    shape([[-0.95, 0], [-0.9, 0.2], [-0.5, 0.42], [0.1, 0.4], [0.5, 0.2], [1.4, 0.07], [1.42, 0]], team ? "#1d2125" : "#dfe7e9");
    shape([[-0.5, 0.3], [-0.45, 0.42], [0.1, 0.4], [0.2, 0.33]], team ? accent : "#2aa695");
    if (team) {
      // Flames on the flanks, wide square nose, rear wing with a red edge
      shape([[0.2, 0], [0.3, 0.27], [1.25, 0.14], [1.5, 0.08], [1.52, 0]], "#262b30");
      shape([[1.2, 0.13], [0.5, 0.25], [0.1, 0.34], [0.55, 0.19]], accent);
      shape([[0.3, 0.3], [-0.2, 0.42], [-0.5, 0.42], [-0.1, 0.34]], edge);
      shape([[-1.12, 0], [-1.12, 0.52], [-1.07, 0.52], [-1.07, 0]], edge);
      ctx.save();
      ctx.translate(0.78, 0);
      ctx.rotate(Math.PI / 2);
      ctx.scale(0.01, 0.01);
      ctx.fillStyle = "#f4f6f7";
      ctx.font = "800 24px 'Segoe UI', sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("E3", 0, 8);
      ctx.restore();
    } else shape([[0.45, 0], [0.5, 0.12], [1.4, 0.06], [1.42, 0]], accent);
    ctx.fillStyle = "#0c1218";
    ctx.beginPath();
    ctx.ellipse(0, 0, 0.36, 0.2, 0, 0, 2 * Math.PI);
    ctx.fill();
    ctx.fillStyle = "#ff6541";
    ctx.beginPath();
    ctx.arc(-0.06, 0, 0.13, 0, 2 * Math.PI);
    ctx.fill();
    ctx.restore();
  }

  function sensorView(ctx, distances, scale, ratio, command) {
    ctx.resetTransform();
    ctx.clearRect(0, 0, ctx.canvas.width, ctx.canvas.height);
    ctx.translate(ctx.canvas.width / 2, ctx.canvas.height / 2);
    ctx.scale(ratio, ratio);
    ctx.strokeStyle = "#2b3947";
    ctx.fillStyle = "#9eafbf";
    ctx.font = "12px Consolas, monospace";
    for (const metres of [5, 10, 15]) {
      ctx.beginPath();
      ctx.arc(0, 0, metres * scale, 0, 2 * Math.PI);
      ctx.stroke();
      ctx.fillText(metres + " m", 6, -metres * scale + 15);
    }
    const limit = Lidar.range * scale;
    ctx.beginPath();
    ctx.moveTo(-limit, 0);
    ctx.lineTo(limit, 0);
    ctx.moveTo(0, -limit);
    ctx.lineTo(0, limit);
    ctx.stroke();
    ctx.fillText("0° · Ön", limit - 56, -8);
    ctx.fillText("90° · Sağ", 7, limit - 9);
    // With the answer of the board: what it takes for a cone, and what not
    const shown = command?.groups ? command.scan : distances;
    for (let i = 0; i < shown.length; i++) {
      if (!shown[i]) continue;
      const cone = !command?.groups || (command.groups[i] >= 0 && command.coneMask >> BigInt(command.groups[i]) & 1n);
      ctx.fillStyle = cone ? "#55e5b4" : "#ff6c64";
      const ray = Lidar.rays[i];
      const distance = shown[i] * scale / 1000;
      ctx.beginPath();
      ctx.arc(ray.x * distance, ray.y * distance, 2.4, 0, 2 * Math.PI);
      ctx.fill();
    }
    if (command?.line.length) {
      ctx.strokeStyle = "#b5fa64";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      for (const point of curve(command.line)) ctx.lineTo(point.x * scale, point.y * scale);
      ctx.stroke();
    }
    if (command?.target.x) {
      const x = command.target.x * scale, y = command.target.y * scale;
      ctx.strokeStyle = "#ff9c47";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(x, y, 7, 0, Math.PI * 2);
      ctx.stroke();
    }
    ctx.scale(scale, scale);
    vehicle(ctx, { x: 0, y: 0, heading: 0, steering: 0 }, scale);
  }

  function create(canvas) {
    const ctx = canvas.getContext("2d");
    const background = document.createElement("canvas");
    const layer = background.getContext("2d");
    let cachedTrack, boxTrack, box, cachedView, lastVehicle, lastScan, lastCommand;
    return (track, car, camera, zoom, distances, command) => {
      // Detailed views redraw every frame. More pixels than this only slow down the control loop.
      const ratio = camera === "cockpit" || camera === "follow" ? Math.min(1.5, window.devicePixelRatio) : window.devicePixelRatio;
      const width = canvas.clientWidth, height = canvas.clientHeight;
      if (!width || !height) return;
      placed.delete(canvas);
      if (camera === "cockpit") {
        const view = [width, height, ratio, zoom, car.x, car.y, car.heading, car.steering, camera, track.damage, track.objects?.length, track.wet?.length].join(",");
        if (cachedView === view && cachedTrack === track && lastCommand === command) return;
        if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
          canvas.width = Math.round(width * ratio);
          canvas.height = Math.round(height * ratio);
        }
        Cockpit.draw(ctx, track, car, command, zoom, ratio);
        cachedView = view;
        cachedTrack = track;
        lastCommand = command;
        return;
      }
      if (camera === "sensor") {
        const scale = zoom * Math.min(width - 42, height - 154) / (2 * Lidar.range);
        const view = [width, height, ratio, scale, camera].join(",");
        if (lastScan === distances && cachedView === view && lastCommand === command) return;
        if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
          canvas.width = Math.round(width * ratio);
          canvas.height = Math.round(height * ratio);
        }
        sensorView(ctx, distances, scale, ratio, command);
        lastCommand = command;
        lastScan = distances;
        cachedView = view;
        cachedTrack = null;
        return;
      }
      const follow = camera === "follow";
      if (track !== boxTrack || !box) {
        box = bounds(track.center);
        boxTrack = track;
      }
      const compact = canvas.id === "minimap";
      const scale = zoom * (follow ? Math.min(width, height) / 23 :
        Math.min((width - (compact ? 16 : 46)) / (box.width + track.width + 4),
          (height - (compact ? 16 : 132)) / (box.height + track.width + 4)));
      const x = follow ? car.x : box.x, y = follow ? car.y : box.y;
      placed.set(canvas, { x, y, scale });
      const view = [width, height, ratio, x, y, scale, track.damage].join(",");
      const vehiclePose = [car.x, car.y, car.heading, car.steering, track.objects?.length, track.wet?.length].join(",");
      if (cachedTrack === track && cachedView === view && lastVehicle === vehiclePose && lastCommand === command) return;
      lastVehicle = vehiclePose;
      lastCommand = command;
      if (cachedTrack !== track || cachedView !== view) {
        const pixelWidth = Math.round(width * ratio), pixelHeight = Math.round(height * ratio);
        if (background.width !== pixelWidth || background.height !== pixelHeight || !cachedTrack || canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
          canvas.width = background.width = pixelWidth;
          canvas.height = background.height = pixelHeight;
        }
        layer.resetTransform();
        layer.clearRect(0, 0, pixelWidth, pixelHeight);
        const factor = scale * ratio;
        layer.setTransform(factor, 0, 0, factor, width * ratio / 2 - x * factor, height * ratio / 2 - y * factor);
        if (compact) grid(layer, factor);
        else terrain(layer, track, x - width / 2 / scale, y - height / 2 / scale, width / scale, height / scale);
        road(layer, track, scale, compact);
        cachedView = view;
        cachedTrack = track;
      }
      ctx.resetTransform();
      ctx.clearRect(0, 0, canvas.width, canvas.height);
      ctx.drawImage(background, 0, 0);
      ctx.setTransform(layer.getTransform());
      if (!compact && command?.line.length) {
        const c = Math.cos(car.heading), s = Math.sin(car.heading);
        ctx.save();
        ctx.strokeStyle = command.mapped ? Cockpit.liveries[car.livery || "standard"].accent : "#55e5b4cc";
        ctx.lineWidth = Math.max(0.14, 2.2 / scale);
        ctx.lineCap = "round";
        ctx.lineJoin = "round";
        ctx.beginPath();
        ctx.moveTo(car.x, car.y);
        for (const p of curve(command.line)) {
          ctx.lineTo(car.x + c * p.x - s * p.y, car.y + s * p.x + c * p.y);
        }
        ctx.stroke();
        ctx.restore();
      }
      water(ctx, track);
      if (!compact) things(ctx, track.objects || [], scale);
      vehicle(ctx, car, scale, compact);
    };
  }
  // Track coordinates under the pointer in the views from above, with the reach of a click in metres.
  const placed = new WeakMap();
  function locate(canvas, event) {
    const view = placed.get(canvas), box = canvas.getBoundingClientRect();
    if (!view) return null;
    return { x: view.x + (event.clientX - box.left - box.width / 2) / view.scale,
      y: view.y + (event.clientY - box.top - box.height / 2) / view.scale, reach: Math.max(0.5, 12 / view.scale) };
  }

  return { create, curve, grid, road, terrain, locate };
})();
