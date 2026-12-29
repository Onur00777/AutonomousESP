"use strict";

const Physics = (() => {
  const vehicle = {
    mass: 300, power: 80000, efficiency: 0.92, launchForce: 3300,
    dragArea: 1.1, liftArea: 2.4, rolling: 0.015, grip: 1.45,
    wheelbase: 1.65, maxSteering: 0.57
  };
  const { wheelbase, maxSteering } = vehicle;
  const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

  function spawn(track) {
    const start = track.center[0];
    return {
      x: start.x, y: start.y, heading: start.heading, speed: 0, steering: 0,
      throttle: 0, brake: 0, offTrack: false, elapsed: 0, lapTime: 0,
      laps: 0, best: null, nextGate: 1, peak: 0, power: 0, distance: 0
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

  // Wet stretches of the road. Each one is a list of points along the center with the share of the grip left there.
  function wet(track, count, random = Math.random) {
    const points = track.center, size = points.length, step = track.length ? track.length / size : Math.hypot(points[1].x - points[0].x, points[1].y - points[0].y);
    return Array.from({ length: count }, () => {
      const from = Math.floor(random() * size), long = Math.round((15 + random() * 20) / step), share = 0.7 + random() * 0.1;
      return { share, points: Array.from({ length: long }, (_, i) => points[(from + i) % size]) };
    });
  }

  // Share of the dry grip under the car.
  function surface(track, car) {
    const reach = (track.width / 2 + 0.5) ** 2;
    for (const patch of track.wet || []) {
      if (patch.points.some(p => (p.x - car.x) ** 2 + (p.y - car.y) ** 2 < reach)) return patch.share;
    }
    return 1;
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
    const target = clamp(input.steering, -1, 1) * maxSteering;
    car.steering += clamp(target - car.steering, -dt * 3.5, dt * 3.5);
    const v = car.speed;
    const pressure = 0.5 * 1.225 * v * v;
    const load = vehicle.mass * 9.81 + pressure * vehicle.liftArea;
    const drag = pressure * vehicle.dragArea + vehicle.rolling * load;
    const grip = vehicle.grip * surface(track, car) * load;
    const limit = grip / (vehicle.mass * Math.max(v * v, 0.01));
    const curvature = clamp(Math.tan(car.steering) / wheelbase, -limit, limit);
    const lateral = vehicle.mass * v * v * curvature;
    const available = Math.sqrt(Math.max(0, grip * grip - lateral * lateral));
    const motor = Math.min(vehicle.launchForce, vehicle.power * vehicle.efficiency / Math.max(v, 0.1));
    const force = clamp(car.throttle * motor - car.brake * grip, -available, available);
    car.power = Math.max(0, force * v / vehicle.efficiency);
    car.speed = Math.max(0, v + dt * ((force - drag) / vehicle.mass - (car.offTrack ? 4 : 0)));
    car.peak = Math.max(car.peak, car.speed);
    if (!car.speed && !car.elapsed) return;
    car.elapsed += dt;
    car.lapTime += dt;
    const previousX = car.x, previousY = car.y;
    const delta = car.speed * curvature * dt;
    car.distance += car.speed * dt;
    car.x += car.speed * dt * Math.cos(car.heading + delta / 2);
    car.y += car.speed * dt * Math.sin(car.heading + delta / 2);
    car.heading += delta;
    car.offTrack = distanceToRoad(track, car) > track.width / 2;
    checkGate(track, car, previousX, previousY);
  }

  return { spawn, step, distanceToRoad, checkGate, wet, surface, maxSteering, vehicle };
})();
