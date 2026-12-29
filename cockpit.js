"use strict";

// Perspective camera behind the rear axle. Its projection is only used for display.
const Cockpit = (() => {
  const back = 5, eye = 2.65;  // Camera distance behind the car and height, in metres
  const { css, mix, clamp } = Scenery;

  function polygon(ctx, points, color) {
    ctx.beginPath();
    for (const [x, y] of points) ctx.lineTo(x, y);
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.fill();
  }

  function gradient(ctx, x0, y0, x1, y1, ...colors) {
    const fill = ctx.createLinearGradient(x0, y0, x1, y1);
    colors.forEach((color, i) => fill.addColorStop(i / (colors.length - 1), color));
    return fill;
  }

  // Copy the visible part of the panorama in strips, because a flat picture plane stretches angles.
  function landscape(ctx, view, scene) {
    const { width, horizon, focal, heading } = view;
    const image = scene.canvas, scale = focal / Scenery.pixelsPerRadian;
    const top = horizon - image.height * scale;
    if (top > 0) {
      ctx.fillStyle = css(scene.theme.top);
      ctx.fillRect(0, 0, width, top + 1);
    }
    const strip = 48;
    for (let x = 0; x < width; x += strip) {
      const angle = heading + Math.atan((x - width / 2) / focal);
      const next = heading + Math.atan((x + strip - width / 2) / focal);
      let from = angle * Scenery.pixelsPerRadian % image.width;
      if (from < 0) from += image.width;
      const span = (next - angle) * Scenery.pixelsPerRadian;
      const first = Math.min(span, image.width - from);
      const part = strip * first / span;
      ctx.drawImage(image, from, 0, first, image.height, x, top, part + 0.6, horizon - top + 0.5);
      if (first < span) ctx.drawImage(image, 0, 0, span - first, image.height, x + part, top, strip - part + 0.6, horizon - top + 0.5);
    }
  }

  // World-fixed ground texture. On one screen row the depth is constant, so each thin band is a flat copy.
  function texture(ctx, view, car, name, density, near, far, strength) {
    const { width, height, horizon, focal, c, s } = view;
    const pattern = Scenery.pattern(ctx, name);
    const bottom = Math.min(height, horizon + focal * eye / near);
    for (let y = horizon + focal * eye / far; y < bottom;) {
      const band = Math.max(1, (y - horizon) * 0.04);
      const depth = focal * eye / (y + band / 2 - horizon);
      const across = depth / focal, along = -depth / (y + band / 2 - horizon);
      const x0 = depth - back - along * (y + band / 2), y0 = -width / 2 * across;
      pattern.setTransform(new DOMMatrix([
        -s * across * density, c * across * density, c * along * density, s * along * density,
        (car.x + c * x0 - s * y0) * density, (car.y + s * x0 + c * y0) * density
      ]).inverse());
      ctx.globalAlpha = strength * clamp((far - depth) / (far * 0.6));
      ctx.fillStyle = pattern;
      ctx.fillRect(0, y, width, band + 0.4);
      y += band;
    }
    ctx.globalAlpha = 1;
  }

  // Consecutive visible stretches of the road, as lists of center point indices.
  function visibleRuns(track, local) {
    const n = track.center.length, runs = [];
    const seen = i => local(track.left[i % n]).x > -3.4 && local(track.right[i % n]).x > -3.4;
    let first = 0;
    while (first < n && seen(first)) first++;
    let run = null;
    for (let k = 0; k <= n; k++) {
      const i = first + k;
      if (k < n && seen(i)) (run ||= []).push(i % n);
      else if (run) {
        if (run.length > 1) runs.push(run);
        run = null;
      }
    }
    return runs;
  }

  function road(ctx, view, track, car) {
    const { project, local, horizon, height } = view;
    const runs = visibleRuns(track, local);
    // Points across the road: -1 is the left edge, 1 the right edge, offset is in metres.
    const across = (i, side, offset = 0) => {
      const l = track.left[i], r = track.right[i], t = (side * (track.width / 2) + offset) / track.width + 0.5;
      return project(local({ x: l.x + (r.x - l.x) * t, y: l.y + (r.y - l.y) * t }));
    };
    const band = (a, offsetA, b, offsetB, color) => {
      for (const run of runs) {
        polygon(ctx, [...run.map(i => across(i, a, offsetA)), ...run.map(i => across(i, b, offsetB)).reverse()], color);
      }
    };
    band(-1, -0.75, 1, 0.75, "rgba(96, 86, 62, 0.42)");
    band(-1, -0.4, 1, 0.4, "rgba(92, 84, 66, 0.75)");
    band(-1, 0, 1, 0, gradient(ctx, 0, horizon, 0, height, "#8b9092", "#5a5f64", "#3a3e44"));
    ctx.save();
    ctx.beginPath();
    for (const run of runs) {
      const points = [...run.map(i => across(i, -1)), ...run.map(i => across(i, 1)).reverse()];
      points.forEach((p, k) => k ? ctx.lineTo(...p) : ctx.moveTo(...p));
    }
    ctx.clip();
    texture(ctx, view, car, "asphalt", 40, 1.4, 16, 0.75);
    ctx.restore();
    // Rubber laid down by the tyres.
    band(0, -0.95, 0, 0.95, "rgba(14, 16, 20, 0.12)");
    band(0, -0.72, 0, -0.42, "rgba(10, 12, 16, 0.17)");
    band(0, 0.42, 0, 0.72, "rgba(10, 12, 16, 0.17)");
    band(-1, 0.03, -1, 0.13, "#eceee8");
    band(1, -0.13, 1, -0.03, "#eceee8");
    for (const line of track.lines || [track.center[0]]) startLine(ctx, view, track, line);
  }

  function startLine(ctx, view, track, p) {
    const c = Math.cos(p.heading), s = Math.sin(p.heading);
    if (view.local(p).x < -3 || view.local(p).x > 60) return;
    const size = track.width / 12;
    for (let row = 0; row < 12; row++) {
      for (let col = 0; col < 3; col++) {
        const corners = [[0, 0], [1, 0], [1, 1], [0, 1]].map(([i, j]) => {
          const x = (col - 1.5 + i) * size, y = (row - 6 + j) * size;
          return view.local({ x: p.x + c * x - s * y, y: p.y + s * x + c * y });
        });
        if (corners.every(q => q.x > -3.4)) polygon(ctx, corners.map(view.project), (row + col) % 2 ? "#15191f" : "#f4f5f1");
      }
    }
  }

  // Cone pictures, 0.5 m high at 300 pixels per metre.
  const cones = Object.fromEntries([
    ["left", [22, 104, 222], [250, 250, 246]],
    ["right", [250, 194, 24], [26, 28, 32]]
  ].map(([side, body, stripe]) => {
    const canvas = document.createElement("canvas");
    canvas.width = 150;
    canvas.height = 190;
    const ctx = canvas.getContext("2d");
    const shaded = color => gradient(ctx, 25, 0, 125, 0, css(mix(color, [0, 0, 0], 0.3)), css(mix(color, [255, 255, 255], 0.3)),
      css(color), css(mix(color, [0, 0, 0], 0.32)), css(mix(color, [0, 0, 0], 0.55)));
    // Rubber base plate
    ctx.fillStyle = shaded(mix(body, [30, 30, 34], 0.55));
    ctx.beginPath();
    ctx.roundRect(8, 160, 134, 20, 7);
    ctx.fill();
    ctx.fillStyle = "rgba(255, 255, 255, 0.16)";
    ctx.fillRect(14, 161, 122, 3);
    const half = y => 11 + (y - 14) * 0.245;  // Half width of the cone at a picture row
    const ring = (top, bottom, color) => {
      ctx.beginPath();
      ctx.ellipse(75, top, half(top), half(top) * 0.2, 0, Math.PI, 0);
      ctx.lineTo(75 + half(bottom), bottom);
      ctx.ellipse(75, bottom, half(bottom), half(bottom) * 0.2, 0, 0, Math.PI);
      ctx.closePath();
      ctx.fillStyle = shaded(color);
      ctx.fill();
    };
    ring(14, 164, body);
    ring(66, 104, stripe);
    ctx.fillStyle = css(mix(body, [0, 0, 0], 0.6));
    ctx.beginPath();
    ctx.ellipse(75, 14, 10, 3, 0, 0, 2 * Math.PI);
    ctx.fill();
    return [side, canvas];
  }));

  function cone(ctx, x, y, scale, side, sun, down) {
    ctx.save();
    ctx.translate(x, y);
    ctx.scale(scale, scale);
    ctx.fillStyle = "rgba(8, 12, 16, 0.32)";
    // The shadow falls away from the sun.
    polygon(ctx, [[-0.17, -0.02], [0.17, 0.02], [0.05 - 0.62 * sun.y, 0.17 * sun.x], [-0.03 - 0.62 * sun.y, 0.17 * sun.x]], ctx.fillStyle);
    ctx.beginPath();
    ctx.ellipse(0, 0.01, 0.26, 0.06, 0, 0, 2 * Math.PI);
    ctx.fill();
    if (down) {
      ctx.translate(0, -0.12);
      ctx.rotate(1.62);
      ctx.translate(0, 0.25);
    }
    ctx.drawImage(cones[side], -0.25, -0.585, 0.5, 0.633);
    ctx.restore();
  }

  // Wet road: a dark film that mirrors the sky, stronger further away
  function water(ctx, view, track) {
    const { local, project } = view;
    for (const { points } of track.wet || []) {
      const edge = (p, side) => local({ x: p.x - Math.sin(p.heading) * side * track.width / 2, y: p.y + Math.cos(p.heading) * side * track.width / 2 });
      for (let i = 1; i < points.length; i++) {
        const a = points[i - 1], b = points[i], corners = [edge(a, -1), edge(a, 1), edge(b, 1), edge(b, -1)];
        if (corners.some(q => q.x < 1 - back) || corners[0].x > 90) continue;
        polygon(ctx, corners.map(q => project(q)), `rgba(150, 195, 225, ${Math.min(0.5, 0.2 + corners[0].x / 90)})`);
      }
    }
  }

  // People, tyres, barriers and the like. All sizes in metres, y points up from the ground.
  function thing(ctx, view, object) {
    const { local, project, focal } = view;
    const place = (piece, up) => {
      const [x, y] = project(piece), scale = focal / (piece.x + back);
      return [x, y - up * scale];
    };
    const wall = (a, b, low, high, color) => polygon(ctx, [place(a, low), place(b, low), place(b, high), place(a, high)], color);
    const between = (a, b, t) => ({ x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t });
    const parts = object.pieces.map(piece => ({ a: local(piece), b: piece.x2 === undefined ? null : local({ x: piece.x2, y: piece.y2 }), r: piece.r }))
      .sort((p, q) => q.a.x + (q.b || q.a).x - p.a.x - (p.b || p.a).x);
    if (parts.some(({ a, b }) => a.x < -3 || (b && b.x < -3))) return;
    const center = local(object), [x, y] = project(center), scale = focal / (center.x + back);
    if (object.kind === "person") {
      const shirt = ["#d9542b", "#e0c23a", "#3d6fb4", "#e6e6e2"][Math.floor(Math.abs(object.heading * 7 + object.pieces.length + object.pieces[0].r * 900)) % 4];
      const stride = object.pace ? 0.12 * Math.sin(object.walked * 7) : 0.03;
      ctx.save();
      ctx.translate(x, y);
      ctx.scale(scale, -scale);
      ctx.lineCap = "round";
      ctx.strokeStyle = "#262b33";
      ctx.lineWidth = 0.14;
      ctx.beginPath();
      ctx.moveTo(-0.08 - stride, 0.06);
      ctx.lineTo(-0.05, 0.85);
      ctx.moveTo(0.08 + stride, 0.06);
      ctx.lineTo(0.05, 0.85);
      ctx.stroke();
      ctx.fillStyle = shirt;
      ctx.beginPath();
      ctx.roundRect(-0.2, 0.8, 0.4, 0.62, 0.1);
      ctx.fill();
      ctx.strokeStyle = shirt;
      ctx.lineWidth = 0.09;
      ctx.beginPath();
      ctx.moveTo(-0.2, 1.33);
      ctx.lineTo(-0.26 + stride, 0.86);
      ctx.moveTo(0.2, 1.33);
      ctx.lineTo(0.26 - stride, 0.86);
      ctx.stroke();
      ctx.fillStyle = "#c99672";
      ctx.beginPath();
      ctx.arc(0, 1.58, 0.115, 0, 2 * Math.PI);
      ctx.fill();
      ctx.restore();
    } else if (object.kind === "tyres") {
      for (const { a, r } of parts) {
        const [px, py] = project(a), size = focal / (a.x + back);
        for (let i = 0; i < 3; i++) {
          ctx.fillStyle = gradient(ctx, px - r * size, 0, px + r * size, 0, "#0b0d0f", "#3b4147", "#0b0d0f");
          ctx.beginPath();
          ctx.roundRect(px - r * size, py - (0.22 * i + 0.2) * size, 2 * r * size, 0.2 * size, 0.07 * size);
          ctx.fill();
        }
      }
    } else if (object.kind === "barrier") {
      for (const { a, b } of parts) {
        for (let i = 0; i < 6; i++) wall(between(a, b, i / 6), between(a, b, (i + 1) / 6), 0.1, 0.8, i % 2 ? "#e8e8e4" : "#cf3d32");
      }
    } else if (object.kind === "box") {
      parts.forEach(({ a, b }, i) => wall(a, b, 0, 0.55, ["#6f522f", "#80603a", "#967146", "#a98052"][i]));
    } else if (object.kind === "post") {
      ctx.fillStyle = "#c3cbd0";
      ctx.fillRect(x - 0.05 * scale, y - 1.2 * scale, 0.1 * scale, 1.2 * scale);
      ctx.fillStyle = "#d8453a";
      ctx.fillRect(x - 0.05 * scale, y - 1.2 * scale, 0.1 * scale, 0.25 * scale);
    } else {
      ctx.lineWidth = Math.max(1, 0.03 * scale);
      parts.forEach(({ a }, i) => {
        const [px, py] = project(a), size = focal / (a.x + back);
        ctx.strokeStyle = i % 2 ? "#8aa64c" : "#6c8a3a";
        ctx.beginPath();
        for (const lean of [-0.14, -0.05, 0.05, 0.14]) {
          ctx.moveTo(px, py);
          ctx.quadraticCurveTo(px + lean * 0.4 * size, py - 0.3 * size, px + lean * 1.6 * size, py - (0.5 - Math.abs(lean)) * size);
        }
        ctx.stroke();
      });
    }
  }

  function objects(ctx, view, scene, track, sun) {
    const { width, focal, local, project } = view;
    const items = [];
    for (const p of track.cones) {
      const q = local(p);
      if (q.x > -3.5 && Math.abs(q.y) < (q.x + back) * width / focal) items.push({ depth: q.x, q, side: p.side, down: p.down });
    }
    for (const tree of scene.trees) {
      const q = local(tree);
      if (q.x > 0 && Math.abs(q.y) < (q.x + back) * width / focal + 4) items.push({ depth: q.x, q, tree });
    }
    for (const object of track.objects || []) {
      const q = local(object);
      if (q.x > -3 && Math.abs(q.y) < (q.x + back) * width / focal + 3) items.push({ depth: q.x, q, object });
    }
    items.sort((a, b) => b.depth - a.depth);
    for (const { q, side, down, tree, object } of items) {
      if (object) {
        thing(ctx, view, object);
        continue;
      }
      const [x, y] = project(q), scale = focal / (q.x + back);
      if (side) {
        cone(ctx, x, y, scale, side, sun, down);
        continue;
      }
      const high = 7 * tree.size * scale, wide = high * 200 / 280;
      ctx.fillStyle = "rgba(10, 20, 12, 0.28)";
      ctx.beginPath();
      ctx.ellipse(x - 1.6 * tree.size * scale * sun.y, y, wide * 0.52, wide * 0.52 * eye / (q.x + back), 0, 0, 2 * Math.PI);
      ctx.fill();
      const [clear, hazy] = scene.sprites[tree.kind];
      ctx.drawImage(q.x > 45 ? hazy : clear, x - wide / 2, y - high * 0.985, wide, high);
    }
  }

  // The path computed by the ESP32, painted on the road as a ribbon.
  function plan(ctx, view, line, mapped, accent) {
    const points = [{ x: 0, y: 0 }, ...line];
    // A wide faint ribbon under the narrow one makes it glow.
    for (const [half, strength] of [[0.24, 0.22], [0.09, 1]]) ribbon(ctx, view, points, mapped, accent, half, strength);
  }

  function ribbon(ctx, view, points, mapped, accent, half, strength) {
    const edges = [[], []];
    points.forEach((p, i) => {
      const a = points[Math.max(0, i - 1)], b = points[Math.min(points.length - 1, i + 1)];
      const length = Math.hypot(b.x - a.x, b.y - a.y) || 1;
      const nx = -(b.y - a.y) / length, ny = (b.x - a.x) / length;
      edges.forEach((edge, k) => {
        const offset = k ? half : -half;
        edge.push(view.project({ x: p.x + nx * offset, y: p.y + ny * offset }));
      });
    });
    const color = mapped ? accent : [85, 229, 180];
    const far = view.project(points.at(-1))[1], near = view.project(points[0])[1];
    polygon(ctx, [...edges[0], ...edges[1].reverse()], gradient(ctx, 0, far, 0, near, css(color, 0.45 * strength), css(color, 0.95 * strength)));
  }

  const liveries = {
    standard: { accent: "#b5fa64", bright: "#d9ff9f", dark: "#7fbd3c", panel: ["#ffffff", "#d3dde0", "#93a3aa"], flank: ["#35c0ab", "#14665f"], body: ["#22303c", "#131c25", "#080d12"] },
    // Matte black carbon with blue flames and thin red lines, like the cars of the team
    team: { accent: "#38b6e6", bright: "#7fd6f5", dark: "#1c7fb0", edge: "#e8452c", body: ["#2b3035", "#15181b", "#08090a"], number: "E3", name: "ITU RACING" }
  };

  function wheel(ctx, side, car) {
    ctx.save();
    ctx.translate(135, -110);
    ctx.rotate(side * car.steering);
    ctx.fillStyle = "rgba(0, 0, 0, 0.35)";
    ctx.beginPath();
    ctx.ellipse(0, 44, 34, 9, 0, 0, 2 * Math.PI);
    ctx.fill();
    ctx.beginPath();
    ctx.roundRect(-27, -47, 54, 94, 13);
    ctx.fillStyle = gradient(ctx, -27, 0, 27, 0, "#07090c", "#23272c", "#3a3f45", "#23272c", "#07090c");
    ctx.fill();
    ctx.clip();
    // Tread blocks roll with the distance driven.
    const phase = car.distance / 0.25 * 0.9 % 1;
    for (let i = -1; i < 9; i++) {
      const t = (i + phase) / 8 * 2 - 1;
      if (Math.abs(t) > 1) continue;
      const y = 47 * Math.sin(t * Math.PI / 2);
      ctx.fillStyle = `rgba(0, 0, 0, ${0.5 * Math.cos(t * Math.PI / 2)})`;
      ctx.fillRect(-27, y, 54, 3);
    }
    for (const x of [-13, 0, 13]) {
      ctx.fillStyle = "rgba(0, 0, 0, 0.5)";
      ctx.fillRect(x - 1.5, -47, 3, 94);
    }
    ctx.fillStyle = gradient(ctx, 0, -47, 0, 47, "rgba(0, 0, 0, 0.55)", "rgba(255, 255, 255, 0.1)", "rgba(0, 0, 0, 0.05)", "rgba(0, 0, 0, 0.65)");
    ctx.fillRect(-27, -47, 54, 94);
    ctx.restore();
  }

  function curve(ctx, points, color) {
    // Start point, then pairs of control and end points
    ctx.beginPath();
    ctx.moveTo(points[0], points[1]);
    for (let i = 2; i < points.length; i += 4) ctx.quadraticCurveTo(points[i], points[i + 1], points[i + 2], points[i + 3]);
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.fill();
  }

  // Right half of the team car's front: wing, bodywork and paint. The left half is its mirror image.
  function teamWing(ctx, paint) {
    for (const [near, far, thick, red] of [[-148, -156, 13, false], [-160, -170, 11, true], [-170, -181, 8, true]]) {
      polygon(ctx, [[26, near], [170, far], [171, far + thick], [26, near + thick]], gradient(ctx, 0, far, 0, near + thick, "#3a4046", "#15181b", "#090a0c"));
      if (red) polygon(ctx, [[26, near], [170, far], [170, far + 1.8], [26, near + 1.8]], paint.edge);
    }
    polygon(ctx, [[164, -198], [174, -193], [177, -138], [165, -135]], gradient(ctx, 164, 0, 177, 0, "#1c2024", "#454c53"));
    polygon(ctx, [[164, -198], [174, -193], [174.4, -190], [164, -195]], paint.edge);
    curve(ctx, [70, -158, 100, -172, 140, -170, 112, -164, 96, -154], paint.accent);
    curve(ctx, [92, -152, 120, -160, 150, -158, 126, -153, 108, -149], paint.edge);
  }

  function teamBody(ctx, paint) {
    curve(ctx, [0, -216, 15, -216, 21, -203, 30, -160, 43, -124, 62, -88, 96, -70, 112, -36, 118, 4, 60, 4, 0, 4], gradient(ctx, 0, 0, 118, 0, ...paint.body));
    // Flames along the flank, blue with a red one below
    curve(ctx, [30, -146, 44, -112, 92, -72, 70, -80, 58, -84, 66, -70, 100, -52, 66, -58, 44, -92, 34, -112, 30, -146], gradient(ctx, 30, -146, 100, -50, paint.bright, paint.accent, paint.dark));
    curve(ctx, [56, -66, 78, -46, 108, -34, 84, -34, 70, -44, 76, -30, 106, -16, 74, -22, 56, -66], paint.accent);
    curve(ctx, [70, -50, 88, -28, 112, -20, 90, -22, 70, -50], paint.edge);
    // Light on the edge of the nose
    ctx.strokeStyle = "rgba(255, 255, 255, 0.16)";
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(19, -203);
    ctx.quadraticCurveTo(27, -160, 39, -126);
    ctx.stroke();
    // Damper with its red spring, lying across the nose
    ctx.save();
    ctx.translate(23, -84);
    ctx.rotate(0.12);
    ctx.fillStyle = "#c9ced2";
    ctx.fillRect(-19, -2, 40, 4);
    ctx.fillStyle = "#8f979d";
    ctx.fillRect(12, -4, 9, 8);
    ctx.strokeStyle = paint.edge;
    ctx.lineWidth = 2.6;
    for (let x = -15; x < 11; x += 4.4) {
      ctx.beginPath();
      ctx.moveTo(x, 5.5);
      ctx.lineTo(x + 3, -5.5);
      ctx.stroke();
    }
    ctx.restore();
  }

  function chassis(ctx, view, car) {
    const { width, height } = view, paint = liveries[car.livery] || liveries.standard;
    ctx.save();
    ctx.translate(width / 2, height);
    const size = Math.min(width / 1000, height / 640);
    ctx.scale(size, size);
    // The four-wheel model knows its accelerations: lean out of corners and dive under braking.
    if (car.wheels) {
      ctx.rotate(-car.ay * 0.0011);
      ctx.translate(0, car.ax * 0.5 + 5);
    }
    ctx.lineCap = "round";
    ctx.fillStyle = gradient(ctx, 0, -190, 0, 0, "rgba(0, 0, 0, 0.12)", "rgba(0, 0, 0, 0.5)");
    ctx.beginPath();
    ctx.ellipse(0, -40, 190, 118, 0, 0, 2 * Math.PI);
    ctx.fill();
    for (const side of [-1, 1]) {
      ctx.save();
      ctx.scale(side, 1);
      if (paint.name) teamWing(ctx, paint);
      else {
        // Front wing with two elements and an end plate
        polygon(ctx, [[14, -164], [168, -172], [170, -160], [14, -150]], gradient(ctx, 0, -172, 0, -150, "#39424c", "#12171d"));
        polygon(ctx, [[22, -150], [166, -158], [168, -145], [22, -138]], gradient(ctx, 0, -158, 0, -138, "#2a323b", "#0c1015"));
        polygon(ctx, [[14, -164], [168, -172], [168, -168.5], [14, -160]], paint.accent);
        polygon(ctx, [[163, -192], [172, -188], [174, -140], [163, -138]], gradient(ctx, 163, 0, 174, 0, "#1a2027", "#4b5661"));
      }
      // Suspension arms
      for (const [x, y, endX, endY, thick] of [[34, -150, 118, -124, 5], [40, -118, 118, -112, 5], [46, -78, 118, -100, 6], [40, -128, 122, -98, 3.5]]) {
        ctx.beginPath();
        ctx.moveTo(x, y);
        ctx.lineTo(endX, endY);
        ctx.strokeStyle = "#0d1217";
        ctx.lineWidth = thick + 2;
        ctx.stroke();
        ctx.strokeStyle = "#4d5863";
        ctx.lineWidth = thick * 0.4;
        ctx.stroke();
      }
      wheel(ctx, side, car);
      if (paint.name) teamBody(ctx, paint);
      else {
        // Body side, painted flank and nose
        polygon(ctx, [[0, -212], [15, -208], [37, -120], [93, -68], [114, 4], [0, 4]], gradient(ctx, 0, 0, 114, 0, ...paint.body));
        ctx.beginPath();
        ctx.moveTo(14, -196);
        ctx.quadraticCurveTo(26, -118, 82, -69);
        ctx.quadraticCurveTo(94, -40, 96, -8);
        ctx.quadraticCurveTo(74, -34, 52, -46);
        ctx.quadraticCurveTo(26, -110, 14, -196);
        ctx.fillStyle = gradient(ctx, 10, -150, 96, -20, ...paint.panel);
        ctx.fill();
        polygon(ctx, [[48, -100], [83, -69], [93, -30], [64, -47]], gradient(ctx, 48, -100, 93, -30, ...paint.flank));
        polygon(ctx, [[0, -211], [12, -207], [28, -116], [20, -92], [0, -84]], gradient(ctx, 0, 0, 28, 0, side < 0 ? paint.bright : paint.accent, side < 0 ? paint.accent : paint.dark));
      }
      // Mirror
      ctx.strokeStyle = "#12181f";
      ctx.lineWidth = 4;
      ctx.beginPath();
      ctx.moveTo(74, -58);
      ctx.lineTo(104, -78);
      ctx.stroke();
      ctx.beginPath();
      ctx.roundRect(94, -92, 30, 15, 4);
      ctx.fillStyle = "#10161c";
      ctx.fill();
      ctx.beginPath();
      ctx.roundRect(97, -89, 24, 9, 2);
      ctx.fillStyle = gradient(ctx, 0, -89, 0, -80, "#a9c3d6", "#5d6f62");
      ctx.fill();
      ctx.restore();
    }
    if (paint.number) {
      ctx.fillStyle = "#f4f6f7";
      ctx.textAlign = "center";
      ctx.font = "800 27px 'Segoe UI', sans-serif";
      ctx.fillText(paint.number, 0, -122);
      ctx.font = "800 8.5px 'Segoe UI', sans-serif";
      ctx.fillText(paint.name, 0, -109);
      // Round tip of the nose
      ctx.fillStyle = "rgba(255, 255, 255, 0.1)";
      ctx.beginPath();
      ctx.ellipse(0, -205, 12, 6, 0, 0, 2 * Math.PI);
      ctx.fill();
    }
    // Cockpit opening
    ctx.beginPath();
    ctx.ellipse(0, -10, 72, 68, 0, 0, 2 * Math.PI);
    ctx.fillStyle = gradient(ctx, 0, -78, 0, 0, "#05080b", "#141c24");
    ctx.fill();
    ctx.strokeStyle = "#33404c";
    ctx.lineWidth = 3;
    ctx.stroke();
    // Steering wheel turns with the front wheels, its display stays level.
    ctx.save();
    ctx.translate(0, -24);
    ctx.rotate(car.steering * 1.6);
    ctx.beginPath();
    ctx.roundRect(-62, -31, 124, 58, 20);
    ctx.fillStyle = gradient(ctx, 0, -31, 0, 27, "#39434d", "#11161b");
    ctx.fill();
    ctx.strokeStyle = "#0a0d11";
    ctx.lineWidth = 9;
    ctx.stroke();
    for (const x of [-50, 50]) {
      ctx.fillStyle = x < 0 ? "#ff6c64" : "#60aaff";
      ctx.beginPath();
      ctx.arc(x, 8, 4, 0, 2 * Math.PI);
      ctx.fill();
    }
    ctx.restore();
    const kmh = Math.round(car.speed * 3.6), lit = Math.round(clamp(kmh / 125) * 10);
    ctx.fillStyle = "#070b0f";
    ctx.beginPath();
    ctx.roundRect(-38, -50, 76, 46, 5);
    ctx.fill();
    for (let i = 0; i < 10; i++) {
      ctx.fillStyle = i >= lit ? "#26303a" : i < 5 ? "#7be05a" : i < 8 ? "#ffd054" : "#ff5f56";
      ctx.beginPath();
      ctx.arc(-31.5 + 7 * i, -43, 2.3, 0, 2 * Math.PI);
      ctx.fill();
    }
    ctx.fillStyle = paint.accent;
    ctx.font = "bold 25px Consolas, monospace";
    ctx.textAlign = "center";
    ctx.fillText(kmh, 0, -18);
    ctx.fillStyle = "#8fa0ae";
    ctx.font = "8px Consolas, monospace";
    ctx.fillText("km/sa", 0, -8);
    ctx.restore();
  }

  function draw(ctx, track, car, command, zoom, ratio) {
    const width = ctx.canvas.width / ratio, height = ctx.canvas.height / ratio;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    const scene = Scenery.of(track);
    const horizon = height * 0.33, focal = Math.min(width * 0.72, height * 1.12) * zoom;
    const c = Math.cos(car.heading), s = Math.sin(car.heading);
    const view = {
      width, height, horizon, focal, c, s, heading: car.heading,
      local: p => {
        const dx = p.x - car.x, dy = p.y - car.y;
        return { x: dx * c + dy * s, y: dy * c - dx * s };
      },
      project: p => [width / 2 + focal * p.y / (p.x + back), horizon + focal * eye / (p.x + back)]
    };
    const toSun = scene.sunAngle - car.heading;
    const sun = { x: Math.cos(toSun), y: Math.sin(toSun) };

    landscape(ctx, view, scene);
    const [dry, deep] = scene.theme.grass;
    ctx.fillStyle = gradient(ctx, 0, horizon, 0, height, css(mix(dry, scene.theme.haze, 0.25)), css(mix(dry, deep, 0.6)), css(deep));
    ctx.fillRect(0, horizon, width, height - horizon);
    texture(ctx, view, car, "grassCoarse", 9, 5, 70, 0.9);
    texture(ctx, view, car, "grassFine", 34, 1.2, 13, 0.85);
    road(ctx, view, track, car);
    water(ctx, view, track);
    if (command?.line.length) plan(ctx, view, command.line, command.mapped, car.livery === "team" ? [56, 182, 230] : [181, 250, 100]);
    objects(ctx, view, scene, track, sun);
    if (scene.theme.light < 1) {
      ctx.fillStyle = `rgba(20, 24, 40, ${(1 - scene.theme.light) * 0.6})`;
      ctx.fillRect(0, horizon, width, height - horizon);
    }
    chassis(ctx, view, car);
  }
  return { draw, liveries };
})();
