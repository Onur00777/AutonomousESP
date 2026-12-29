// The fastest lap that the physics of the simulator allow, and where a driven lap loses its time against it.
// Used by team.cjs --ideal on. The search knows the track, the cones and the grip. The board never sees any of this.
//
// The lap is quasi-steady: at every point the car may use all the tyres can give, with a driver who never errs.
// That is a little faster than any real driver, so the gap is an upper bound of what is left to win.
const clamp = (value, min, max) => Math.max(min, Math.min(max, value));
const gravity = 9.81, step = 0.5;

// Limits of the car of physics.js. Cornering comes first, the pedals get the rest.
function standard(vehicle, friction = 1) {
  const { mass, grip } = vehicle, mu = grip * friction, lift = 0.6125 * vehicle.liftArea / mass, drag = 0.6125 * vehicle.dragArea / mass;
  const left = (v, share) => mu * (gravity + lift * v * v) * Math.sqrt(Math.max(0, 1 - share * share));
  const resist = v => drag * v * v + vehicle.rolling * (gravity + lift * v * v);
  return {
    body: { halfWidth: 0.6, front: 1.5, rear: 1.1 }, side: [mu * gravity, mu * lift], turnIn: 0, slip: 0,
    steering: [vehicle.wheelbase, 3.5],
    drive: (v, share) => Math.min(left(v, share), vehicle.launchForce / mass, vehicle.power * vehicle.efficiency / mass / Math.max(v, 1)) - resist(v),
    brake: (v, share) => left(v, share) + resist(v)
  };
}

// Limits of a four-wheel car, measured on its model: every mix of steering and pedal at several speeds.
function measured(FourWheel, spec) {
  const model = FourWheel.create(spec), dt = 1 / 480, speeds = [6, 10, 14, 18, 22], shares = 20;
  const open = { center: [{ x: 0, y: 0, heading: 0 }], width: 1e9 };
  const rear = spec.wheelbase - spec.cgToFront, points = [];
  speeds.forEach((speed, k) => {
    for (let angle = 0; angle <= Math.min(0.45, spec.steering.max); angle += 0.015) {
      for (const pedal of [0, 0.1, 0.2, 0.3, 0.45, 0.6, 0.8, 1, -0.1, -0.2, -0.3, -0.4, -0.5, -0.65, -0.8, -1]) {
        const car = model.spawn(open);
        car.vx = car.speed = speed;
        for (const wheel of car.wheels) wheel.speed = speed / spec.wheelRadius;
        for (let t = 0; t < 0.6; t += dt) model.advance(car, clamp(0.03 + (speed - car.vx) * 0.4, 0, 1), 0, angle, dt);
        let x = 0, y = 0, v = 0, n = 0;
        for (let t = 0; t < 0.3; t += dt) {
          model.advance(car, Math.max(0, pedal), Math.max(0, -pedal), angle, dt);
          if (t > 0.18) { x += car.rawX; y += Math.abs(car.rawY); v += car.vx; n++; }
        }
        const slide = (car.vy - car.yawRate * rear) / Math.max(1, car.vx);
        if (Math.abs(slide) < 0.2) points.push({ k, x: x / n, y: y / n, v: v / n, slip: Math.abs(slide) });
      }
    }
  });
  // Most lateral acceleration as a + b v^2
  const tops = speeds.map((_, k) => points.filter(p => p.k === k).reduce((best, p) => p.y > best.y ? p : best)).slice(1);
  const mean = f => tops.reduce((sum, p) => sum + f(p), 0) / tops.length, mv = mean(p => p.v ** 2), my = mean(p => p.y);
  const b = Math.max(0, mean(p => (p.v ** 2 - mv) * (p.y - my)) / mean(p => (p.v ** 2 - mv) ** 2)), side = [my - b * mv, b];
  const table = sign => speeds.map((_, k) => Array.from({ length: shares + 1 }, (_, i) => Math.max(sign > 0 ? -3 : 0,
    ...points.filter(p => p.k === k && p.y >= i / shares * (side[0] + b * p.v ** 2) * 0.995).map(p => sign * p.x))));
  const look = values => (v, share) => {
    const a = clamp((v - speeds[0]) / 4, 0, speeds.length - 1.001), s = clamp(share, 0, 1) * (shares - 0.001);
    const i = Math.floor(a), j = Math.floor(s), p = a - i, q = s - j;
    return (1 - p) * ((1 - q) * values[i][j] + q * values[i][j + 1]) + p * ((1 - q) * values[i + 1][j] + q * values[i + 1][j + 1]);
  };
  const steady = points.filter(p => Math.abs(p.x) < 1 && p.y > 0.5 * my && p.y < 0.92 * my);
  const accelerate = look(table(1)), top = spec.motor.torque.at(-1)[0] / spec.motor.ratio * spec.wheelRadius * 0.985;
  return {
    body: spec.body, side, slip: steady.reduce((sum, p) => sum + p.slip / p.y, 0) / steady.length,
    turnIn: spec.yawInertia / (spec.mass * spec.wheelbase / 2),  // Turning the body in and out takes tyre force too
    steering: [spec.wheelbase, spec.steering.rate],
    drive: (v, share) => v > top ? -1 : accelerate(v, share), brake: look(table(-1))
  };
}

// Curvature of a closed line of points and the length to the next point.
function shape(x, y) {
  const n = x.length, ds = new Float64Array(n), bend = new Float64Array(n);
  for (let i = 0; i < n; i++) ds[i] = Math.hypot(x[(i + 1) % n] - x[i], y[(i + 1) % n] - y[i]);
  for (let i = 0; i < n; i++) {
    const a = (i + n - 1) % n, b = (i + 1) % n;
    const ux = x[i] - x[a], uy = y[i] - y[a], wx = x[b] - x[i], wy = y[b] - y[i];
    bend[i] = 2 * (ux * wy - uy * wx) / (ds[a] * ds[i] * Math.hypot(x[b] - x[a], y[b] - y[a]));
  }
  return { ds, bend };
}

// Fastest speed at every point of a line: corner limit, then what accelerating and braking can reach.
function profile(limits, { ds, bend }) {
  const n = ds.length, use = new Float64Array(n), v = new Float64Array(n), most = new Float64Array(n);
  const [flat, aero] = limits.side, [wheelbase, rate] = limits.steering;
  let slowest = 0;
  for (let i = 0; i < n; i++) {
    const change = Math.abs(bend[(i + 1) % n] - bend[(i + n - 1) % n]) / (ds[i] + ds[(i + n - 1) % n]);
    use[i] = Math.abs(bend[i]) + limits.turnIn * change;
    const swing = rate * (1 + (wheelbase * bend[i]) ** 2) / (wheelbase * Math.max(1e-6, change));
    most[i] = v[i] = Math.min(45, swing, Math.sqrt(flat / Math.max(1e-4, use[i] - aero)));
    if (v[i] < v[slowest]) slowest = i;
  }
  const share = (i, speed) => speed * speed * use[i] / (flat + aero * speed * speed);
  for (let k = 0; k < n; k++) {
    const i = (slowest + k) % n, next = (i + 1) % n;
    v[next] = Math.min(v[next], Math.sqrt(Math.max(1, v[i] ** 2 + 2 * ds[i] * limits.drive(v[i], share(i, v[i])))));
  }
  for (let k = n; k > 0; k--) {
    const next = (slowest + k) % n, i = (next + n - 1) % n;
    v[i] = Math.min(v[i], Math.sqrt(v[next] ** 2 + 2 * ds[i] * limits.brake(v[next], share(next, v[next]))));
  }
  let time = 0;
  for (let i = 0; i < n; i++) time += 2 * ds[i] / (v[i] + v[(i + 1) % n]);
  return { v, most, time };
}

function smooth(values, rounds) {
  let now = Float64Array.from(values);
  const n = now.length;
  for (let r = 0; r < rounds; r++) now = now.map((value, i) => 0.25 * now[(i + n - 1) % n] + 0.5 * value + 0.25 * now[(i + 1) % n]);
  return now;
}

// Search the line: push pieces of it sideways and keep what makes the lap faster. The body stays `room` away from the cones.
function best(track, limits, room = 0, tries = 40000, random = Math.random) {
  const center = track.center, n = center.length;
  const bx = smooth(center.map(p => p.x), 6), by = smooth(center.map(p => p.y), 6), road = shape(bx, by);
  const nx = new Float64Array(n), ny = new Float64Array(n), shift = new Float64Array(n);
  for (let i = 0; i < n; i++) {
    const a = (i + n - 1) % n, b = (i + 1) % n, long = Math.hypot(bx[b] - bx[a], by[b] - by[a]);
    nx[i] = -(by[b] - by[a]) / long;
    ny[i] = (bx[b] - bx[a]) / long;
    shift[i] = (bx[i] - center[i].x) * nx[i] + (by[i] - center[i].y) * ny[i];
  }
  const { halfWidth, front, rear } = limits.body, half = track.width / 2 - 0.16 - room;
  const x = new Float64Array(n), y = new Float64Array(n);
  let offset = new Float64Array(n);
  const place = (values, i) => { x[i] = bx[i] + nx[i] * values[i]; y[i] = by[i] + ny[i] * values[i]; };
  const outside = (values, v, bend) => {
    let sum = 0;
    for (let i = 0; i < n; i++) {
      const slope = (values[(i + 1) % n] - values[(i + n - 1) % n]) / (2 * step * (1 - road.bend[i] * values[i]));
      const angle = slope + limits.slip * v[i] * v[i] * bend[i], at = values[i] + shift[i];
      for (const along of [front, 0, -rear]) sum += Math.max(0, Math.abs(at + along * angle - road.bend[i] * along * along / 2) + halfWidth - half);
    }
    return sum;
  };
  const cost = values => {
    for (let i = 0; i < n; i++) place(values, i);
    const line = shape(x, y), run = profile(limits, line);
    return { ...run, line, total: run.time + 2 * outside(values, run.v, line.bend) };
  };
  let now = cost(offset);
  for (let k = 0; k < tries; k++) {
    const middle = Math.floor(random() * n), reach = Math.round(3 + 45 * random() ** 2);
    const size = (random() * 2 - 1) * (0.6 * (1 - k / tries) ** 2 + 0.01) * Math.min(1, reach / 12);
    const trial = Float64Array.from(offset);
    for (let j = -reach; j <= reach; j++) trial[(middle + j + n) % n] += size * (0.5 + 0.5 * Math.cos(Math.PI * j / reach));
    const next = cost(trial);
    if (next.total < now.total) { now = next; offset = trial; }
  }
  for (let i = 0; i < n; i++) place(offset, i);
  return { time: now.time, v: now.v, x, y, bend: now.line.bend, outside: now.total - now.time };
}

// Where one driven lap loses time. trace: [x, y, speed] 120 times a second.
function compare(track, limits, trace, room, tries) {
  let state = 1;
  const random = () => (state = (Math.imul(state, 1664525) + 1013904223) >>> 0) / 4294967296;
  const fastest = best(track, limits, 0, tries, random), careful = best(track, limits, room, tries, random);
  // The driven line at even steps
  const along = [0];
  for (let i = 1; i < trace.length; i++) along.push(along[i - 1] + Math.hypot(trace[i][0] - trace[i - 1][0], trace[i][1] - trace[i - 1][1]));
  const n = Math.round(along.at(-1) / step), column = [[], [], []];
  for (let k = 0, i = 0; k < n; k++) {
    const at = k * along.at(-1) / n;
    while (along[i + 1] < at) i++;
    const t = (at - along[i]) / Math.max(1e-9, along[i + 1] - along[i]);
    column.forEach((values, c) => values.push(trace[i][c] + t * (trace[i + 1][c] - trace[i][c])));
  }
  const line = shape(smooth(column[0], 4), smooth(column[1], 4)), speed = column[2];
  line.bend = smooth(line.bend, 12);  // Small corrections of the steering are no corners
  const could = profile(limits, line);
  const lost = { corner: 0, braking: 0, exit: 0 };
  for (let i = 0; i < n; i++) {
    const kind = could.v[i] > 0.985 * could.most[i] ? "corner" : could.v[(i + 1) % n] < could.v[i] ? "braking" : "exit";
    lost[kind] += line.ds[i] / Math.max(1, speed[i]) - line.ds[i] / could.v[i];
  }
  const driven = (trace.length - 1) / 120;
  return { driven, ideal: fastest.time, safety: careful.time - fastest.time, line: could.time - careful.time, ...lost, outside: fastest.outside + careful.outside };
}

module.exports = { standard, measured, best, profile, compare };
