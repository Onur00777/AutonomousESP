"use strict";

// Things beside the track that are no cones. The LiDAR sees them like everything else.
const Objects = (() => {
  const kinds = ["person", "tyres", "barrier", "grass", "post", "box"];

  // Every object is a set of round and straight pieces: { x, y, r } or { x, y, x2, y2 }.
  // chance: how often a ray that meets the piece comes back.
  function pieces(kind, x, y, heading, random) {
    const c = Math.cos(heading), s = Math.sin(heading);
    const at = (along, across) => ({ x: x + c * along - s * across, y: y + s * along + c * across });
    const wall = (a, b) => ({ x: a.x, y: a.y, x2: b.x, y2: b.y });
    if (kind === "person") {
      const apart = 0.08 + random() * 0.09, thick = 0.06 + random() * 0.03;
      return [{ ...at(0, -apart), r: thick }, { ...at(0.05, apart), r: thick }];
    }
    if (kind === "tyres") {
      const count = 1 + Math.floor(random() * 3);
      return Array.from({ length: count }, (_, i) => ({ ...at(i * 0.62, 0), r: 0.29 + random() * 0.03 }));
    }
    if (kind === "barrier") return [wall(at(-1 - random() * 0.8, 0), at(1 + random() * 0.8, 0))];
    if (kind === "grass") {
      return Array.from({ length: 4 + Math.floor(random() * 6) }, () => ({ ...at(random() * 0.7, random() * 0.7), r: 0.03 + random() * 0.03, chance: 0.4 }));
    }
    if (kind === "post") return [{ x, y, r: 0.03 + random() * 0.04 }];
    const size = 0.2 + random() * 0.25, corners = [at(-size, -size), at(size, -size), at(size, size), at(-size, size)];
    return corners.map((corner, i) => wall(corner, corners[(i + 1) % 4]));
  }

  // Random objects, close to the lane but never on it. People walk up and down.
  function place(track, count, random = Math.random) {
    const objects = [];
    for (let attempt = 0; attempt < count * 20 && objects.length < count; attempt++) {
      const p = track.center[Math.floor(random() * track.center.length)], side = random() < 0.5 ? -1 : 1;
      const kind = kinds[Math.floor(random() * kinds.length)];
      const out = track.width / 2 + (kind === "tyres" || kind === "box" ? 1.3 : 0.9) + random() ** 2 * 5;
      const x = p.x - Math.sin(p.heading) * side * out, y = p.y + Math.cos(p.heading) * side * out;
      const free = track.width / 2 + 0.7;
      const tilt = kind === "barrier" ? (random() - 0.5) * 0.3 : random() * 7;
      const shapes = pieces(kind, x, y, p.heading + tilt, random);
      const near = shapes.flatMap(piece => piece.x2 === undefined ? [piece] : [piece, { x: piece.x2, y: piece.y2 }]);
      if (track.center.some(q => near.some(piece => Math.hypot(q.x - piece.x, q.y - piece.y) < free))) continue;
      const pace = kind === "person" && random() < 0.6 ? 0.4 + random() * 0.8 : 0;
      objects.push({ kind, x, y, heading: p.heading, pieces: shapes, pace, walked: 0 });
    }
    return objects;
  }

  function move(objects, dt) {
    for (const object of objects) {
      if (!object.pace) continue;
      if (Math.abs(object.walked) > 1.5) object.pace = -Math.sign(object.walked) * Math.abs(object.pace);
      const step = object.pace * dt, dx = Math.cos(object.heading) * step, dy = Math.sin(object.heading) * step;
      object.walked += step;
      object.x += dx;
      object.y += dy;
      for (const piece of object.pieces) {
        piece.x += dx;
        piece.y += dy;
      }
    }
  }

  return { kinds, pieces, place, move, shapes: objects => objects.flatMap(object => object.pieces) };
})();
