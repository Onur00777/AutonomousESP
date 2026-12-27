"use strict";

// Turns a hand-drawn stroke into the same track structure that Track.generate returns.
const DrawnTrack = (() => {
  // The firmware closes its map after 120 m and has room for 256 path nodes and 320 cones.
  const minLength = 140, maxLength = 430;
  // Smallest bend radius for each road width, as in track.js. The driver is tuned for these.
  const radius = { 4: 4, 4.5: 6, 5: 9 };
  const spacing = 8;  // Metres between editable control points
  const at = (points, i) => points[(i + points.length) % points.length];
  const distance = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);

  // Evenly spaced points along a closed polyline.
  function resample(points, count) {
    const stations = [0];
    for (let i = 0; i < points.length; i++) stations.push(stations[i] + distance(points[i], at(points, i + 1)));
    const length = stations.at(-1);
    const n = count(length);
    const result = [];
    for (let i = 0, k = 0; i < n; i++) {
      const s = length * i / n;
      while (stations[k + 1] <= s) k++;
      const a = points[k], b = at(points, k + 1), t = (s - stations[k]) / (stations[k + 1] - stations[k]);
      result.push({ x: a.x + t * (b.x - a.x), y: a.y + t * (b.y - a.y) });
    }
    return result;
  }

  function smooth(points, passes) {
    for (let pass = 0; pass < passes; pass++) {
      points = points.map((p, i) => {
        const a = at(points, i - 1), b = at(points, i + 1);
        return { x: (a.x + 2 * p.x + b.x) / 4, y: (a.y + 2 * p.y + b.y) / 4 };
      });
    }
    return points;
  }

  // Control points from a freehand stroke. Its ends are joined. Returns null for a stroke that is too short.
  function fromStroke(stroke) {
    const points = stroke.filter((p, i) => !i || distance(p, stroke[i - 1]) > 0.01);
    if (points.length < 3) return null;
    const dense = resample(points, length => Math.ceil(length));
    if (dense.length < 40) return null;
    return resample(smooth(dense, 12), length => Math.round(length / spacing));
  }

  function spline(points) {
    const samples = [];
    points.forEach((b, i) => {
      const a = at(points, i - 1), c = at(points, i + 1), d = at(points, i + 2);
      for (let k = 0; k < 16; k++) {
        const t = k / 16, u = 1 - t;
        const wa = u ** 3, wb = 4 - 6 * t * t + 3 * t ** 3, wc = 4 - 6 * u * u + 3 * u ** 3, wd = t ** 3;
        samples.push({
          x: (a.x * wa + b.x * wb + c.x * wc + d.x * wd) / 6,
          y: (a.y * wa + b.y * wb + c.y * wc + d.y * wd) / 6
        });
      }
    });
    return samples;
  }

  // Curvature in 1/m, measured over 2 m.
  function bend(center, i) {
    const a = at(center, i - 2), p = center[i], b = at(center, i + 2);
    const turn = Math.atan2(b.y - p.y, b.x - p.x) - Math.atan2(p.y - a.y, p.x - a.x);
    return Math.atan2(Math.sin(turn), Math.cos(turn)) / Math.max(0.1, (distance(a, p) + distance(p, b)) / 2);
  }

  // Open up bends that are tighter than the limit. Bends that cannot be fixed stay marked.
  function relax(center, limit) {
    const half = length => Math.ceil(length * 2);
    for (let pass = 0; pass < 300; pass++) {
      const soften = new Set();
      center.forEach((_, i) => {
        if (Math.abs(bend(center, i)) > limit) for (let k = -8; k <= 8; k++) soften.add((i + k + center.length) % center.length);
      });
      if (!soften.size) break;
      center = resample(center.map((p, i) => {
        if (!soften.has(i)) return p;
        const a = at(center, i - 3), b = at(center, i + 3);
        return { x: 0.5 * p.x + 0.25 * (a.x + b.x), y: 0.5 * p.y + 0.25 * (a.y + b.y) };
      }), half);
      if (center.length < 40) break;
    }
    return center;
  }

  // Middle of the straightest stretch, so that the car starts and closes its map on a straight.
  function straightest(center) {
    let best = 0, least = Infinity;
    center.forEach((_, i) => {
      let sum = 0;
      for (let k = -24; k <= 36; k += 2) sum += Math.abs(bend(center, (i + k + center.length) % center.length));
      if (sum < least) { least = sum; best = i; }
    });
    return best;
  }

  function nearest(center, point) {
    let best = 0;
    center.forEach((p, i) => { if (distance(p, point) < distance(center[best], point)) best = i; });
    return best;
  }

  // options: width (4, 4.5 or 5 m), reverse, start (any point near the wanted start line, or null).
  // The result also has issues: center points that are too tight or too close to another part, and a message.
  function build(controls, { width, reverse = false, start = null }) {
    let center = resample(spline(controls), length => Math.ceil(length * 2));
    if (reverse) center.reverse();
    const limit = 1 / radius[width];
    center = relax(center, limit * 0.96);
    const first = start ? nearest(center, start) : straightest(center);
    center = [...center.slice(first), ...center.slice(0, first)];

    const n = center.length, issues = [];
    const clearance = width + 2;
    center.forEach((p, i) => {
      let bad = Math.abs(bend(center, i)) > limit;
      for (let j = 0; j < n && !bad; j++) {
        const along = Math.min(Math.abs(i - j), n - Math.abs(i - j));
        bad = along > 17 && distance(p, center[j]) < clearance;
      }
      if (bad) issues.push(p);
    });

    let length = 0;
    const left = [], right = [], cones = [];
    center.forEach((p, i) => {
      const a = at(center, i - 1), b = at(center, i + 1);
      length += distance(p, b);
      p.heading = Math.atan2(b.y - a.y, b.x - a.x);
      const dx = Math.sin(p.heading) * width / 2, dy = -Math.cos(p.heading) * width / 2;
      left.push({ x: p.x + dx, y: p.y + dy });
      right.push({ x: p.x - dx, y: p.y - dy });
    });
    const pairs = Math.round(length / 3.2);
    for (let i = 0; i < pairs; i++) {
      const index = Math.round(i * n / pairs) % n;
      cones.push({ ...left[index], side: "left" }, { ...right[index], side: "right" });
    }
    const message = length < minLength ? `Pist çok kısa: en az ${minLength} m olmalı.` :
      length > maxLength ? `Pist çok uzun: en fazla ${maxLength} m olabilir.` :
      issues.length ? "Kırmızı yerlerde yol çok keskin ya da kendine çok yakın." + (width > 4 ? " Daha dar yol daha keskin viraja izin verir." : "") : null;
    return { center, length, width, left, right, cones, issues, message };
  }

  return { fromStroke, build };
})();
