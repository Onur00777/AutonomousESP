"use strict";

const Physics = (() => {
  const wheelbase = 1.06;
  const maxSteering = 0.48;
  const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

  function spawn(track) {
    const start = track.center[0];
    return {
      x: start.x, y: start.y, heading: start.heading, speed: 0, steering: 0,
      throttle: 0, brake: 0, offTrack: false, elapsed: 0, lapTime: 0,
      laps: 0, best: null, nextGate: 1
    };
  }

  function distanceToRoad(track, car) {
    let nearest = Infinity;
    const points = track.center;
    for (let i = 0; i < points.length; i++) {
      const a = points[i], b = points[(i + 1) % points.length];
      const dx = b.x - a.x, dy = b.y - a.y;
      const t = clamp(((car.x - a.x) * dx + (car.y - a.y) * dy) / (dx * dx + dy * dy), 0, 1);
      nearest = Math.min(nearest, (car.x - a.x - t * dx) ** 2 + (car.y - a.y - t * dy) ** 2);
    }
    return Math.sqrt(nearest);
  }

  function checkGate(track, car, previousX, previousY) {
    const gate = track.center[Math.round(car.nextGate * track.center.length / 4) % track.center.length];
    const dx = Math.cos(gate.heading), dy = Math.sin(gate.heading);
    const before = (previousX - gate.x) * dx + (previousY - gate.y) * dy;
    const after = (car.x - gate.x) * dx + (car.y - gate.y) * dy;
    if (before >= 0 || after < 0) return;
    const lateral = (car.y - gate.y) * dx - (car.x - gate.x) * dy;
    if (Math.abs(lateral) > track.width / 2) return;
    car.nextGate = (car.nextGate + 1) % 4;
    if (car.nextGate === 1) {
      car.laps++;
      car.best = Math.min(car.best ?? Infinity, car.lapTime);
      car.lapTime = 0;
    }
  }

  // Inputs are normalized. The caller supplies all driving decisions.
  function step(track, car, input, dt) {
    car.throttle = clamp(input.throttle, 0, 1);
    car.brake = clamp(input.brake, 0, 1);
    const target = clamp(input.steering, -1, 1) * maxSteering / (1 + car.speed * 0.19);
    car.steering += clamp(target - car.steering, -dt * 1.65, dt * 1.65);
    const drag = 0.45 + 0.023 * car.speed ** 2 + (car.offTrack ? 4 : 0);
    const acceleration = car.throttle * 5.2 - car.brake * 9 - drag;
    car.speed = clamp(car.speed + acceleration * dt, 0, 15);
    if (!car.speed && !car.elapsed) return;
    car.elapsed += dt;
    car.lapTime += dt;
    const previousX = car.x, previousY = car.y;
    const delta = car.speed * Math.tan(car.steering) / wheelbase * dt;
    car.x += car.speed * dt * Math.cos(car.heading + delta / 2);
    car.y += car.speed * dt * Math.sin(car.heading + delta / 2);
    car.heading += delta;
    car.offTrack = distanceToRoad(track, car) > track.width / 2;
    checkGate(track, car, previousX, previousY);
  }

  return { spawn, step, maxSteering };
})();
