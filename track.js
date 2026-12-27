"use strict";

// World coordinates are in metres, with +x right and +y down.
const Track = (() => {
  const presets = {
    easy: { count: 10, variation: 0.13, width: 5, radius: 9 },
    medium: { count: 14, variation: 0.31, width: 4.5, radius: 6 },
    hard: { count: 18, variation: 0.47, width: 4, radius: 4 }
  };

  function randomSource(seed) {
    let state = seed >>> 0;
    return () => {
      state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
      return state / 4294967296;
    };
  }

  function controls(random, preset) {
    const major = 46 + random() * 12;
    const minor = 26 + random() * 8;
    const points = [];
    for (let i = 0; i < preset.count; i++) {
      const angle = i * 2 * Math.PI / preset.count;
      const scale = 1 + preset.variation * (random() * 2 - 1);
      points.push({ x: major * scale * Math.sin(angle), y: minor * scale * Math.cos(angle) });
    }
    // Three collinear controls make the start gate perpendicular to a straight.
    points[0] = { x: 0, y: minor };
    points[1] = { x: 17, y: minor };
    points[points.length - 1] = { x: -17, y: minor };
    return points;
  }

  function spline(points) {
    const samples = [];
    const n = points.length;
    for (let i = 0; i < n; i++) {
      const a = points[(i + n - 1) % n], b = points[i];
      const c = points[(i + 1) % n], d = points[(i + 2) % n];
      for (let k = 0; k < 40; k++) {
        const t = k / 40, u = 1 - t;
        const wa = u ** 3, wb = 4 - 6 * t * t + 3 * t ** 3;
        const wc = 4 - 6 * u * u + 3 * u ** 3, wd = t ** 3;
        samples.push({
          x: (a.x * wa + b.x * wb + c.x * wc + d.x * wd) / 6,
          y: (a.y * wa + b.y * wb + c.y * wc + d.y * wd) / 6
        });
      }
    }
    return samples;
  }

  function resample(samples) {
    const distances = [0];
    for (let i = 0; i < samples.length; i++) {
      const a = samples[i], b = samples[(i + 1) % samples.length];
      distances.push(distances[i] + Math.hypot(b.x - a.x, b.y - a.y));
    }
    const length = distances.at(-1);
    const count = Math.ceil(length / 0.5);
    const center = [];
    let segment = 0;
    for (let i = 0; i < count; i++) {
      const s = length * i / count;
      while (distances[segment + 1] < s) segment++;
      const a = samples[segment], b = samples[(segment + 1) % samples.length];
      const t = (s - distances[segment]) / (distances[segment + 1] - distances[segment]);
      center.push({ x: a.x + t * (b.x - a.x), y: a.y + t * (b.y - a.y) });
    }
    return { center, length };
  }

  function valid(center, preset) {
    const n = center.length;
    const clearance = (preset.width + 2) ** 2;
    for (let i = 0; i < n; i++) {
      const p = center[i], a = center[(i + n - 2) % n], b = center[(i + 2) % n];
      const bend = Math.atan2(b.y - p.y, b.x - p.x) - Math.atan2(p.y - a.y, p.x - a.x);
      if (Math.abs(Math.sin(bend / 2)) * 2 > 0.98 / preset.radius) return false;
      // Ignore nearby points along the same arc when checking for overlaps.
      for (let j = i + 18; j < Math.min(n, n + i - 17); j++) {
        const q = center[j];
        if ((p.x - q.x) ** 2 + (p.y - q.y) ** 2 < clearance) return false;
      }
    }
    return true;
  }

  function generate(seed, difficulty) {
    const random = randomSource(seed);
    const preset = presets[difficulty];
    let route;
    for (let attempt = 0; ; attempt++) {
      const points = controls(random, preset);
      // Keep a bounded generation time even for unusually tight combinations.
      const smooth = Math.min(1, attempt / 80);
      for (let i = 2; i < points.length - 1; i++) {
        const angle = i * 2 * Math.PI / points.length;
        points[i].x += smooth * (52 * Math.sin(angle) - points[i].x);
        points[i].y += smooth * (points[0].y * Math.cos(angle) - points[i].y);
      }
      route = resample(spline(points));
      if (valid(route.center, preset)) break;
    }
    const { center, length } = route;
    const width = preset.width;
    const left = [], right = [], cones = [];
    const count = center.length;
    for (let i = 0; i < count; i++) {
      const p = center[i], a = center[(i + count - 1) % count], b = center[(i + 1) % count];
      p.heading = i === 0 ? 0 : Math.atan2(b.y - a.y, b.x - a.x);
      const dx = Math.sin(p.heading) * width / 2, dy = -Math.cos(p.heading) * width / 2;
      left.push({ x: p.x + dx, y: p.y + dy });
      right.push({ x: p.x - dx, y: p.y - dy });
    }
    const pairs = Math.round(length / 3.2);
    for (let i = 0; i < pairs; i++) {
      const index = Math.round(i * count / pairs);
      cones.push({ ...left[index], side: "left" }, { ...right[index], side: "right" });
    }
    return { center, length, width, left, right, cones };
  }

  return { generate };
})();
