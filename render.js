"use strict";

const Renderer = (() => {
  function bounds(points) {
    const xs = points.map(p => p.x), ys = points.map(p => p.y);
    const x = Math.min(...xs), y = Math.min(...ys);
    const width = Math.max(...xs) - x, height = Math.max(...ys) - y;
    return { x: x + width / 2, y: y + height / 2, width, height };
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

  function road(ctx, track, scale, compact) {
    ctx.lineJoin = "round";
    stroke(ctx, track.center, "#080d13", track.width + 1.2);
    stroke(ctx, track.center, "#202c38", track.width + 0.75);
    stroke(ctx, track.center, "#303b47", track.width);
    if (compact) {
      stroke(ctx, track.center, "#a4b5bf", 1.6 / scale);
      return;
    }
    for (const edge of [track.left, track.right]) {
      stroke(ctx, edge, "#bac6cf", Math.max(0.09, 1.15 / scale));
    }
    ctx.save();
    const start = track.center[0];
    ctx.translate(start.x, start.y);
    const square = track.width / 12;
    for (let row = 0; row < 12; row++) {
      for (let col = 0; col < 3; col++) {
        ctx.fillStyle = (row + col) % 2 ? "#111720" : "#f5f7fa";
        ctx.fillRect((col - 1.5) * square, (row - 6) * square, square, square);
      }
    }
    ctx.restore();
    for (const cone of track.cones) {
      const radius = Math.max(0.16, 3.5 / scale);
      ctx.beginPath();
      ctx.arc(cone.x, cone.y, radius, 0, 2 * Math.PI);
      ctx.fillStyle = cone.side === "left" ? "#398aff" : "#ffcb36";
      ctx.fill();
      ctx.lineWidth = 1.4 / scale;
      ctx.strokeStyle = "#101820";
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(cone.x, cone.y, radius * 0.42, 0, 2 * Math.PI);
      ctx.fillStyle = "#ffffff70";
      ctx.fill();
    }
  }

  function vehicle(ctx, car, scale, compact = false) {
    ctx.save();
    ctx.translate(car.x, car.y);
    ctx.rotate(car.heading);
    if (compact) {
      ctx.scale(1 / scale, 1 / scale);
      ctx.fillStyle = "#b5fa64";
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
    ctx.fillStyle = "#ff705c";
    ctx.beginPath();
    ctx.moveTo(1.48, 0);
    ctx.lineTo(1.08, -0.21);
    ctx.lineTo(1.08, 0.21);
    ctx.fill();
    for (const x of [-0.825, 0.825]) {
      for (const y of [-0.36, 0.36]) {
        ctx.save();
        ctx.translate(x, y);
        if (x > 0) ctx.rotate(car.steering);
        ctx.fillStyle = "#080c11";
        ctx.fillRect(-0.17, -0.1, 0.34, 0.2);
        ctx.restore();
      }
    }
    ctx.fillStyle = "#ff5548";
    ctx.beginPath();
    ctx.roundRect(-0.83, -0.32, 1.66, 0.64, 0.16);
    ctx.fill();
    ctx.fillStyle = "#172432";
    ctx.fillRect(-0.37, -0.25, 0.58, 0.5);
    ctx.fillStyle = "#7891a3";
    ctx.fillRect(0.08, -0.23, 0.13, 0.46);
    ctx.fillStyle = "#fff2d8";
    for (const y of [-0.23, 0.12]) ctx.fillRect(0.69, y, 0.09, 0.11);
    ctx.fillStyle = "#a72322";
    ctx.fillRect(-0.79, -0.37, 0.09, 0.74);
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
    ctx.fillStyle = "#55e5b4";
    for (let i = 0; i < distances.length; i++) {
      if (!distances[i]) continue;
      const ray = Lidar.rays[i];
      const distance = distances[i] * scale / 1000;
      ctx.beginPath();
      ctx.arc(ray.x * distance, ray.y * distance, 2.4, 0, 2 * Math.PI);
      ctx.fill();
    }
    if (command?.line.length) {
      ctx.strokeStyle = "#b5fa64";
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      for (const point of command.line) ctx.lineTo(point.x * scale, point.y * scale);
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
      const ratio = window.devicePixelRatio;
      const width = canvas.clientWidth, height = canvas.clientHeight;
      if (!width || !height) return;
      if (camera === "cockpit") {
        const view = [width, height, ratio, zoom, car.x, car.y, car.heading, car.steering, camera].join(",");
        if (cachedView === view && cachedTrack === track && lastCommand === command) return;
        if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
          canvas.width = Math.round(width * ratio);
          canvas.height = Math.round(height * ratio);
        }
        Cockpit.draw(ctx, track, car, command, zoom);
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
      const view = [width, height, ratio, x, y, scale].join(",");
      const vehiclePose = [car.x, car.y, car.heading, car.steering].join(",");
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
        grid(layer, factor);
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
        ctx.strokeStyle = command.mapped ? "#b5fa64" : "#55e5b4cc";
        ctx.lineWidth = Math.max(0.14, 2.2 / scale);
        ctx.lineCap = "round";
        ctx.lineJoin = "round";
        ctx.beginPath();
        ctx.moveTo(car.x, car.y);
        for (const p of command.line) {
          ctx.lineTo(car.x + c * p.x - s * p.y, car.y + s * p.x + c * p.y);
        }
        ctx.stroke();
        ctx.restore();
      }
      vehicle(ctx, car, scale, compact);
    };
  }
  return { create };
})();
