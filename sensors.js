"use strict";

// Virtual IMU and wheel speed sensors, sampled with the physics at 120 Hz. Each run gets its own small
// errors: offsets, noise and a wrong rolling radius. The board only ever sees these readings.
const Sensors = (() => {
  const history = 12;  // Samples per packet, 100 ms, so that one lost packet leaves no gap

  function create(random = Math.random) {
    const spread = size => (random() + random() + random() + random() - 2) * 1.73 * size;  // Roughly Gaussian
    const offset = { ax: spread(0.15), ay: spread(0.15), yawRate: spread(0.008) };
    const scale = [0, 1, 2, 3].map(() => 1 + spread(0.006));
    const samples = [];
    let previous = null, frozen = null;

    // fault: null, "wheel" (front left reads zero), "stuck" (rear right keeps its value) or "imu" (IMU keeps its values)
    function read(car, dt, fault) {
      let ax = 0, ay = 0, yawRate = 0, wheels = [0, 0, 0, 0];
      if (car.wheels) {
        ({ imuX: ax, imuY: ay, yawRate } = car);
        wheels = car.wheels.map(wheel => wheel.speed * wheel.radius);
      } else if (previous) {
        // physics.js has no wheels. They roll without slip around the rear axle.
        ax = (car.speed - previous.speed) / dt;
        yawRate = (car.heading - previous.heading) / dt;
        ay = car.speed * yawRate;
        const { wheelbase } = Physics.vehicle, half = 0.6;
        const c = Math.cos(car.steering), s = Math.sin(car.steering);
        wheels = [-half, half, -half, half].map((y, i) => i < 2 ?
          c * (car.speed - yawRate * y) + s * yawRate * wheelbase : car.speed - yawRate * y);
      }
      previous = { speed: car.speed, heading: car.heading };
      const sample = {
        ax: ax + offset.ax + spread(0.12), ay: ay + offset.ay + spread(0.12), yawRate: yawRate + offset.yawRate + spread(0.004),
        wheels: wheels.map((speed, i) => speed > 0.05 ? Math.max(0, speed * scale[i] + spread(0.04)) : 0)
      };
      frozen ||= sample;
      if (fault === "wheel") sample.wheels[0] = 0;
      if (fault === "stuck") sample.wheels[3] = frozen.wheels[3];
      if (fault === "imu") Object.assign(sample, { ax: frozen.ax, ay: frozen.ay, yawRate: frozen.yawRate });
      if (!fault) frozen = sample;
      samples.push(sample);
      if (samples.length > history) samples.shift();
    }

    // Oldest first. A new run starts with a full history of the car at rest.
    function latest(car) {
      while (samples.length < history) read({ ...car, speed: 0, wheels: null }, 1 / 120, null);
      return samples;
    }
    return { read, latest };
  }
  return { create, history };
})();
