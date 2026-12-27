"use strict";

// Perspective camera behind the rear axle. Its projection is only used for display.
const Cockpit = (() => {
  function polygon(ctx, points, color) {
    ctx.beginPath();
    for (const [x, y] of points) ctx.lineTo(x, y);
    ctx.closePath();
    ctx.fillStyle = color;
    ctx.fill();
  }

  function gradient(ctx, top, bottom, a, b) {
    const fill = ctx.createLinearGradient(0, top, 0, bottom);
    fill.addColorStop(0, a);
    fill.addColorStop(1, b);
    return fill;
  }

  function landscape(ctx, width, height, horizon, heading) {
    ctx.fillStyle = gradient(ctx, 0, horizon, "#658eb7", "#f9e5c6");
    ctx.fillRect(0, 0, width, horizon);
    for (let i = 0; i < 3; i++) {
      const ridge = [[0, horizon]];
      for (let x = 0; x < width + 6; x += 6) {
        const t = heading + Math.atan((x - width / 2) / (width * 0.62));
        const altitude = 0.075 - i * 0.022 + 0.027 * Math.cos(t * 7 + i)
          + 0.012 * Math.sin(t * 17 + i) + 0.004 * Math.sin(t * 65);
        ridge.push([x, horizon - height * altitude]);
      }
      ridge.push([width, horizon]);
      polygon(ctx, ridge, ["#98a7ad", "#657f89", "#3b5659"][i]);
    }
    ctx.fillStyle = gradient(ctx, horizon, height, "#677865", "#293c35");
    ctx.fillRect(0, horizon, width, height - horizon);
  }

  function cone(ctx, x, y, scale, side) {
    ctx.save();
    ctx.translate(x, y);
    ctx.scale(scale, scale);
    const shade = side === "left" ? "#168df9" : "#ffca27";
    ctx.fillStyle = "#10192166";
    ctx.beginPath();
    ctx.ellipse(0.08, 0, 0.32, 0.075, 0, 0, 2 * Math.PI);
    ctx.fill();
    ctx.fillStyle = "#191f26";
    ctx.fillRect(-0.21, -0.04, 0.42, 0.08);
    polygon(ctx, [[-0.16, 0], [-0.035, -0.55], [0.035, -0.55], [0.16, 0]], shade);
    polygon(ctx, [[-0.105, -0.24], [-0.078, -0.36], [0.078, -0.36], [0.105, -0.24]], "#f8f8ef");
    polygon(ctx, [[0.015, -0.55], [0.035, -0.55], [0.16, 0], [0.052, 0]], "#0819264d");
    ctx.restore();
  }

  function chassis(ctx, width, height, car) {
    ctx.save();
    ctx.translate(width / 2, height);
    const size = Math.min(width / 1000, height / 640);
    ctx.scale(size, size);
    for (const side of [-1, 1]) {
      ctx.save();
      ctx.scale(side, 1);
      ctx.fillStyle = "#10151c";
      ctx.fillRect(20, -155, 152, 13);
      ctx.fillRect(156, -186, 9, 46);
      ctx.fillStyle = "#b5fa64";
      ctx.fillRect(20, -155, 144, 3);
      ctx.strokeStyle = "#151b23";
      ctx.lineWidth = 8;
      ctx.beginPath();
      ctx.moveTo(40, -152);
      ctx.lineTo(125, -101);
      ctx.lineTo(44, -67);
      ctx.stroke();
      ctx.save();
      ctx.translate(135, -110);
      ctx.rotate(side * car.steering);
      ctx.fillStyle = "#101419";
      ctx.beginPath();
      ctx.roundRect(-26, -46, 52, 92, 12);
      ctx.fill();
      ctx.fillStyle = gradient(ctx, -46, 46, "#464d54", "#101418");
      ctx.fillRect(-20, -40, 40, 74);
      for (let x = -15; x < 20; x += 10) {
        ctx.fillStyle = "#101519";
        ctx.fillRect(x, -38, 2, 70);
      }
      ctx.restore();
      polygon(ctx, [[0, -205], [18, -202], [37, -117], [91, -67], [111, 0], [0, 0]], "#162530");
      polygon(ctx, [[15, -191], [31, -118], [80, -69], [93, -12], [50, -42]], "#d6e4e5");
      polygon(ctx, [[0, -203], [12, -202], [28, -115], [0, -83]], "#b5fa64");
      polygon(ctx, [[49, -104], [83, -70], [92, -33], [62, -46]], "#208f86");
      ctx.restore();
    }
    ctx.fillStyle = "#0d151e";
    ctx.beginPath();
    ctx.ellipse(0, -12, 68, 65, 0, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillStyle = "#242f38";
    ctx.fillRect(-46, -50, 92, 40);
    ctx.fillStyle = "#b5fa64";
    ctx.font = "bold 24px Consolas, monospace";
    ctx.textAlign = "center";
    ctx.fillText(Math.round(car.speed * 3.6), 0, -22);
    ctx.restore();
  }

  function draw(ctx, track, car, command, zoom) {
    const ratio = window.devicePixelRatio;
    const width = ctx.canvas.width / ratio, height = ctx.canvas.height / ratio;
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    const horizon = height * 0.33;
    const focal = Math.min(width * 0.72, height * 1.12) * zoom;
    const c = Math.cos(car.heading), s = Math.sin(car.heading);
    const local = p => {
      const dx = p.x - car.x, dy = p.y - car.y;
      return { x: dx * c + dy * s, y: dy * c - dx * s };
    };
    const project = p => [width / 2 + focal * p.y / (p.x + 5), horizon + focal * 2.65 / (p.x + 5)];
    landscape(ctx, width, height, horizon, car.heading);
    const asphalt = gradient(ctx, horizon, height, "#81878a", "#353b42");
    const segments = [];
    for (let i = 0; i < track.center.length; i++) {
      const j = (i + 1) % track.center.length;
      const corners = [local(track.left[i]), local(track.right[i]), local(track.right[j]), local(track.left[j])];
      if (corners.some(p => p.x < -3.5)) continue;
      segments.push({ corners, index: i, depth: (corners[0].x + corners[2].x) / 2 });
    }
    segments.sort((a, b) => b.depth - a.depth);
    for (const { corners, index } of segments) {
      const points = corners.map(project);
      polygon(ctx, points, asphalt);
      ctx.strokeStyle = asphalt;
      ctx.lineWidth = 1;
      ctx.stroke();
      for (const [a, b] of [[0, 3], [1, 2]]) {
        const inset = p => project({ x: p.x, y: p.y + (a === 0 ? 0.055 : -0.055) });
        polygon(ctx, [points[a], points[b], inset(corners[b]), inset(corners[a])], "#e0e4dd");
      }
      if (index === 0) {
        const [a, b] = points;
        ctx.beginPath();
        ctx.moveTo(...a);
        ctx.lineTo(...b);
        ctx.strokeStyle = "#fff";
        ctx.lineWidth = 4;
        ctx.stroke();
      }
    }
    const cones = track.cones.map(p => ({ ...local(p), side: p.side }))
      .filter(p => p.x > -3.5).sort((a, b) => b.x - a.x);
    for (const p of cones) {
      const [x, y] = project(p);
      if (x > -100 && x < width + 100) cone(ctx, x, y, focal / (p.x + 5), p.side);
    }
    if (command?.line.length) {
      const points = [{ x: 0, y: 0 }, ...command.line].map(project);
      ctx.beginPath();
      for (const p of points) ctx.lineTo(...p);
      ctx.strokeStyle = "#1e362c";
      ctx.lineWidth = 6;
      ctx.stroke();
      ctx.strokeStyle = "#b5fa64";
      ctx.lineWidth = 3;
      ctx.stroke();
      ctx.fillStyle = "#b5fa64";
      for (const p of points.slice(1)) {
        ctx.beginPath();
        ctx.arc(...p, 3.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    chassis(ctx, width, height, car);
  }
  return { draw };
})();
