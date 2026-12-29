"use strict";

// Four-wheel vehicle model with tyre slip, load transfer and one motor per wheel.
// It holds no data of a real car: every number comes from the parameter object.
// The reported position is the middle of the rear axle, as in physics.js.
const FourWheel = (() => {
  const gravity = 9.81;
  const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

  // Pacejka Magic Formula 6.1 for pure slip, without camber and without the offsets of the test rig.
  function tyreForces(tyre, load, slip, tanAngle, wet = 1) {
    if (load < 1) return { x: 0, y: 0, stiffness: 0 };
    const d = (load - tyre.FNOMIN) / tyre.FNOMIN;
    const cx = tyre.PCX1 * tyre.LCX;
    const dx = (tyre.PDX1 + tyre.PDX2 * d) * tyre.LMUX * wet * load;
    const ex = Math.min(1, tyre.PEX1 + tyre.PEX2 * d + tyre.PEX3 * d * d);
    const kx = load * (tyre.PKX1 + tyre.PKX2 * d) * Math.exp(tyre.PKX3 * d) * tyre.LKX;
    const cy = tyre.PCY1 * tyre.LCY;
    const dy = (tyre.PDY1 + tyre.PDY2 * d) * tyre.LMUY * wet * load;
    const ey = Math.min(1, tyre.PEY1 + tyre.PEY2 * d);
    const ky = Math.abs(tyre.PKY1) * tyre.FNOMIN * Math.sin(tyre.PKY4 * Math.atan(load / (tyre.PKY2 * tyre.FNOMIN))) * tyre.LKY;
    const bx = kx / (cx * dx), by = ky / (cy * dy);
    const curve = (b, c, peak, e, s) => peak * Math.sin(c * Math.atan(b * s - e * (b * s - Math.atan(b * s))));
    // Similarity method: both directions share one normalised slip, so the total stays on the friction ellipse.
    const nx = slip * kx / dx, ny = tanAngle * ky / dy;
    const n = Math.hypot(nx, ny);
    if (n < 1e-6) return { x: 0, y: 0, stiffness: kx };
    return {
      x: nx / n * curve(bx, cx, dx, ex, n * dx / kx),
      y: ny / n * curve(by, cy, dy, ey, n * dy / ky),
      stiffness: kx
    };
  }

  function interpolate(table, x) {
    let i = 1;
    while (i < table.length - 1 && table[i][0] < x) i++;
    const [x0, y0] = table[i - 1], [x1, y1] = table[i];
    return y0 + clamp((x - x0) / (x1 - x0), 0, 1) * (y1 - y0);
  }

  function create(spec) {
    const { mass, wheelbase, tyre } = spec;
    const front = spec.cgToFront, rear = wheelbase - front;  // Distances from the centre of gravity
    const substeps = 8;
    // Wheels: front left, front right, rear left, rear right. +y points right, as in the track.
    const wheels = [[front, -spec.trackFront / 2], [front, spec.trackFront / 2], [-rear, -spec.trackRear / 2], [-rear, spec.trackRear / 2]];
    const driven = spec.motor.wheels;

    function spawn(track) {
      return {
        ...Physics.spawn(track), vx: 0, vy: 0, yawRate: 0, ax: 0, ay: 0, delayed: [],
        imuX: 0, imuY: 0, wheels: wheels.map(() => ({ radius: spec.wheelRadius, speed: 0, torque: 0, slip: 0, angle: 0, load: mass * gravity / 4, fx: 0, fy: 0 }))
      };
    }

    function loads(car) {
      const down = 0.6125 * car.vx * car.vx * spec.liftArea;
      const pitch = mass * car.ax * spec.cgHeight / wheelbase;
      const total = [mass * gravity * rear / wheelbase + down * spec.aeroFront - pitch,
        mass * gravity * front / wheelbase + down * (1 - spec.aeroFront) + pitch];
      const roll = mass * car.ay * spec.cgHeight;
      const shift = [roll * spec.rollFront / spec.trackFront, roll * (1 - spec.rollFront) / spec.trackRear];
      return wheels.map(([, y], i) => {
        const axle = i >> 1, half = total[axle] / 2, moved = shift[axle] * -Math.sign(y);
        // An axle cannot carry less than nothing on its inner wheel.
        return clamp(half + moved, 0, Math.max(0, 2 * half));
      });
    }

    // Torque per wheel: share the request by load, then keep each wheel near its best slip.
    function requestTorque(car, throttle, brake, load, sumLoad) {
      const v = Math.max(1, car.vx), radius = spec.wheelRadius;
      const share = load.map(value => value / sumLoad);
      const rolling = car.wheels.reduce((sum, w) => sum + Math.max(0, w.speed), 0) / 4;
      const limit = Math.min(spec.motor.wheels * interpolate(spec.motor.torque, rolling * spec.motor.ratio) * spec.motor.ratio,
        spec.motor.power * spec.motor.efficiency / Math.max(rolling, 1));
      // Full throttle is what the motors can give at this speed. With torqueThrottle it is their peak torque.
      const drive = spec.torqueThrottle ? Math.min(limit, throttle * spec.motor.wheels * spec.motor.torque[0][1] * spec.motor.ratio) : throttle * limit;
      const total = drive - brake * spec.brakeForce * radius * (sumLoad / (mass * gravity));
      // Torque vectoring: more drive (or less brake) on one side turns the car towards the yaw rate that
      // the steering asks for, as far as the tyres can hold it. No pedal, no torque.
      const pedal = Math.min(1, Math.max(throttle, brake) / 0.05);
      const wantedYaw = v * Math.tan(car.steering) / (wheelbase + spec.understeer * v * v);
      const mostYaw = Math.max(Math.abs(car.ay) * 1.12, spec.yawLimit || 0) / v;
      const moment = pedal * (spec.yawGain || 0) * (clamp(wantedYaw, -mostYaw, mostYaw) - car.yawRate);
      return car.wheels.map((w, i) => {
        const most = interpolate(spec.motor.torque, w.speed * spec.motor.ratio) * spec.motor.ratio;
        const vector = -Math.sign(wheels[i][1]) * moment * radius * share[i] / (i < 2 ? spec.trackFront : spec.trackRear) * 2;
        const wanted = total > 0 ? clamp(total * (spec.equalDrive ? 1 / driven : share[i]) + vector, -most, most) :
          vector + total * (spec.brakeFront === undefined ? share[i] : (i < 2 ? spec.brakeFront : 1 - spec.brakeFront) / 2);
        if (spec.slipControl === false) return wanted;
        const over = w.speed - v * (1 + spec.slipTarget) / radius, under = v * (1 - spec.slipTarget) / radius - w.speed;
        if (wanted > 0 && over > 0) return Math.max(0, wanted - spec.slipGain * over);
        if (wanted < 0 && under > 0) return Math.min(0, wanted + spec.slipGain * under);
        return wanted;
      });
    }

    function advance(car, throttle, brake, target, dt) {
      const rate = clamp((target - car.steering) / spec.steering.time, -spec.steering.rate, spec.steering.rate);
      car.steering += rate * dt;
      const load = loads(car), sumLoad = load.reduce((a, b) => a + b, 0) || 1;
      const orders = requestTorque(car, throttle, brake, load, sumLoad);
      const c = Math.cos(car.steering), s = Math.sin(car.steering), radius = spec.wheelRadius;
      let fx = -0.6125 * car.vx * Math.abs(car.vx) * spec.dragArea, fy = 0, moment = 0, power = 0;
      wheels.forEach(([x, y], i) => {
        const w = car.wheels[i], steered = i < 2;
        const vx = car.vx - car.yawRate * y, vy = car.vy + car.yawRate * x;
        const along = steered ? c * vx + s * vy : vx, across = steered ? c * vy - s * vx : vy;
        const pace = Math.max(1.5, Math.abs(along));
        w.torque += (orders[i] - w.torque) * Math.min(1, dt / (orders[i] < 0 ? spec.brakeTime : spec.motor.time));
        // Slip builds up over the relaxation length of the tyre.
        const settle = Math.min(1, pace * dt / spec.relaxation);
        w.angle += (-across / pace - w.angle) * settle;
        const slip = (w.speed * radius - along) / pace;
        const force = tyreForces(tyre, load[i], slip, w.angle, (spec.friction ?? 1) * (car.surface ?? 1));
        const drag = spec.rolling * load[i] * radius * Math.sign(w.speed);
        // Semi-implicit in the wheel speed, which reacts much faster than the car.
        const inertia = spec.wheelInertia + dt * radius * radius * force.stiffness / pace * (Math.abs(slip) < 0.08 ? 1 : 0.1);
        w.speed = Math.max(0, w.speed + dt * (w.torque - force.x * radius - drag) / inertia);
        Object.assign(w, { slip, load: load[i], fx: force.x, fy: force.y });
        const bx = steered ? c * force.x - s * force.y : force.x, by = steered ? s * force.x + c * force.y : force.y;
        fx += bx;
        fy += by;
        moment += x * by - y * bx;
        power += w.torque * w.speed;
      });
      const ax = fx / mass, ay = fy / mass;
      car.rawX = ax;
      car.rawY = ay;
      car.vx += dt * (ax + car.vy * car.yawRate);
      car.vy += dt * (ay - car.vx * car.yawRate);
      car.yawRate += dt * moment / spec.yawInertia;
      // The body follows its springs, so load moves a moment after the force.
      const follow = Math.min(1, dt / spec.loadTime);
      car.ax += (ax - car.ax) * follow;
      car.ay += (ay - car.ay) * follow;
      if (car.vx < 0.3 && throttle < 0.01) {
        car.vx = car.vy = car.yawRate = 0;
        for (const w of car.wheels) w.speed = w.angle = 0;
      }
      const heading = car.heading + car.yawRate * dt / 2;
      const side = car.vy - car.yawRate * rear;  // At the rear axle
      car.x += dt * (car.vx * Math.cos(heading) - side * Math.sin(heading));
      car.y += dt * (car.vx * Math.sin(heading) + side * Math.cos(heading));
      car.heading += car.yawRate * dt;
      return power;
    }

    function step(track, car, input, dt) {
      // Steering commands reach the actuator after a delay.
      car.delayed.push(clamp(input.steering, -1, 1) * spec.steering.max);
      const target = car.delayed.length > Math.round(spec.steering.delay / dt) ? car.delayed.shift() : car.steering;
      car.throttle = clamp(input.throttle, 0, 1);
      car.brake = clamp(input.brake, 0, 1);
      const moving = car.speed > 0 || car.elapsed > 0 || car.throttle > 0;
      const previousX = car.x, previousY = car.y;
      car.surface = Physics.surface(track, car);
      let power = 0, imuX = 0, imuY = 0;
      for (let i = 0; i < substeps; i++) {
        power += advance(car, car.throttle, car.offTrack ? Math.max(car.brake, 0.2) : car.brake, target, dt / substeps) / substeps;
        imuX += car.rawX / substeps;
        imuY += car.rawY / substeps;
      }
      Object.assign(car, { imuX, imuY });  // At the centre of gravity
      car.speed = Math.max(0, car.vx);
      car.power = power > 0 ? power / spec.motor.efficiency : power * spec.motor.efficiency;
      car.peak = Math.max(car.peak, car.speed);
      if (!moving) return;
      car.elapsed += dt;
      car.lapTime += dt;
      car.distance += car.speed * dt;
      car.offTrack = Physics.distanceToRoad(track, car) > track.width / 2;
      Physics.checkGate(track, car, previousX, previousY);
    }

    return { spawn, step, advance, maxSteering: spec.steering.max, spec };
  }

  return { create, tyreForces };
})();
