"use strict";

// Damage to the cones of a track. The original track stays as it is: damage() works on a copy.
const Cones = (() => {
  function damage(track) {
    return { ...track, cones: track.cones.map(cone => ({ ...cone })) };
  }

  // Take cones away from random places. The first metres stay complete, the car needs them to start.
  function remove(track, count, random = Math.random) {
    for (let i = 0; i < count; i++) {
      const free = track.cones.map((cone, k) => k).filter(k => k > 8 && k < track.cones.length - 8);
      if (free.length) track.cones.splice(free[Math.floor(random() * free.length)], 1);
    }
  }

  // A cone that is hit lands further along and off the road.
  function knock(track, cone, random = Math.random) {
    const nearest = track.center.reduce((best, p) => Math.hypot(p.x - cone.x, p.y - cone.y) < Math.hypot(best.x - cone.x, best.y - cone.y) ? p : best);
    const side = cone.side === "left" ? -1 : 1, out = 1.2 + random() * 1.3, along = random() * 1.5;
    cone.x += Math.cos(nearest.heading) * along - Math.sin(nearest.heading) * side * out;
    cone.y += Math.sin(nearest.heading) * along + Math.cos(nearest.heading) * side * out;
    cone.down = true;
  }

  function knockRandom(track, count, random = Math.random) {
    for (let i = 0; i < count; i++) {
      const standing = track.cones.filter(cone => !cone.down);
      if (standing.length) knock(track, standing[Math.floor(random() * standing.length)], random);
    }
  }

  // Outline of the car around its rear axle, and the cones it touches.
  const standardBody = { halfWidth: 0.6, front: 1.5, rear: 1.1 };
  function gap(car, body, cone) {
    const dx = cone.x - car.x, dy = cone.y - car.y;
    const c = Math.cos(car.heading), s = Math.sin(car.heading);
    const x = c * dx + s * dy, y = Math.abs(c * dy - s * dx);
    return Math.hypot(Math.max(0, x - body.front, -body.rear - x), Math.max(0, y - body.halfWidth)) - 0.16;
  }

  function hit(track, car, body, random = Math.random) {
    let count = 0;
    for (const cone of track.cones) {
      if (cone.down || Math.abs(cone.x - car.x) > 4 || Math.abs(cone.y - car.y) > 4 || gap(car, body, cone) >= 0) continue;
      knock(track, cone, random);
      count++;
    }
    return count;
  }

  // What the car does by itself when no reply arrives: brake, and let the steering fade instead of dropping it.
  // Full braking would leave the tyres nothing to turn with.
  function halt(last, dt) {
    const steering = last.steering * Math.exp(-dt / 0.7);
    return { steering, throttle: 0, brake: 1 - 0.45 * Math.min(1, Math.abs(steering) / 0.25) };
  }

  return { damage, remove, knock, knockRandom, hit, gap, standardBody, halt };
})();
