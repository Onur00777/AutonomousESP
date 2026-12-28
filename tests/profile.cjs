// Measures the team car's model and writes the profile that the firmware drives with.
// Input private/ist27.js and output firmware/LidarReceiver/Ist27.h hold team data. Both are ignored by git.
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const root = path.join(__dirname, "..");
const source = ["physics.js", "fourwheel.js", "private/ist27.js"].map(name => fs.readFileSync(path.join(root, name), "utf8")).join("\n");
const { FourWheel, TeamCar } = vm.runInNewContext(source + "\n({ FourWheel, TeamCar })");
const gravity = 9.81, dt = 1 / 960;
const open = { center: [{ x: 0, y: 0, heading: 0 }], width: 1e9 };

function at(speed) {
  const car = model.spawn(open);
  car.vx = car.speed = speed;
  for (const wheel of car.wheels) wheel.speed = speed / TeamCar.wheelRadius;
  return car;
}
const model = FourWheel.create(TeamCar);
const rearSide = car => (car.vy - car.yawRate * (TeamCar.wheelbase - TeamCar.cgToFront)) / car.vx;

// Hold a wheel angle at constant speed. Returns the steady state and how long the turning took to build up.
function hold(speed, angle) {
  const car = at(speed), trace = [];
  let steer = 0;
  for (let t = 0; t < 3; t += dt) {
    model.advance(car, Math.min(1, Math.max(0, 0.05 + (speed - car.vx) * 0.4)), 0, angle, dt);
    steer += car.steering;
    trace.push(car.yawRate);
    if (Math.abs(rearSide(car)) > 0.3) return null;
  }
  const last = trace.at(-1);
  if (Math.abs(last - trace.at(-200)) > 0.02 * Math.abs(last)) return null;
  // Area between the final value and the trace is the delay of a first-order answer.
  const delay = trace.reduce((sum, value) => sum + (1 - value / last) * dt, 0) - (1 - steer * dt / 3 / angle) * 3;
  return { speed, lateral: car.yawRate * car.vx, curvature: car.yawRate / car.vx, slip: -rearSide(car), delay, angle };
}

const points = [];
let most = 0;
for (const speed of [8, 12, 16, 20]) {
  for (let angle = 0.02; angle < 0.45; angle += 0.01) {
    const result = hold(speed, angle);
    if (!result) break;
    most = Math.max(most, result.lateral);
    points.push(result);
  }
}
// The controller works between half and nearly all of the grip, so fit there.
const used = points.filter(p => p.lateral > 0.45 * most && p.lateral < 0.92 * most);
const mean = values => values.reduce((a, b) => a + b, 0) / values.length;
const understeer = mean(used.map(p => (Math.tan(p.angle) - TeamCar.wheelbase * p.curvature) / p.lateral));
const rearSlip = mean(used.map(p => p.slip / p.lateral));
const delay = mean(used.map(p => p.delay));

function straight(speed, throttle, brake) {
  const car = at(speed);
  let best = 0;
  for (let t = 0; t < 0.6; t += dt) {
    const before = car.vx;
    model.advance(car, throttle, brake, 0, dt);
    if (t > 0.25) best += Math.abs(car.vx - before) / dt / (0.35 / dt);
  }
  return best;
}
const grip = most / gravity;
const inertia = TeamCar.mass + 4 * TeamCar.wheelInertia / TeamCar.wheelRadius ** 2;
const lengthwise = Math.min(straight(6, 1, 0), straight(20, 0, 2)) * inertia / TeamCar.mass / gravity;
const [torque] = TeamCar.motor.torque[0].slice(1);
const topSpeed = TeamCar.motor.torque.at(-1)[0] / TeamCar.motor.ratio * TeamCar.wheelRadius * 0.985;
const share = Math.min(1, lengthwise / grip);

const profile = {
  wheelbase: TeamCar.wheelbase, maxSteering: TeamCar.steering.max, mass: TeamCar.mass, inertia,
  efficiency: TeamCar.motor.efficiency, power: TeamCar.motor.power,
  launchForce: Math.min(4 * torque * TeamCar.motor.ratio / TeamCar.wheelRadius, 1e6), topSpeed,
  dragArea: TeamCar.dragArea, liftArea: TeamCar.liftArea, rolling: TeamCar.rolling,
  grip, lowestGrip: 0.76 * grip, steerRate: TeamCar.steering.rate, steerTime: TeamCar.steering.time,
  halfTrack: (TeamCar.trackFront + TeamCar.trackRear) / 4, imuAhead: TeamCar.wheelbase - TeamCar.cgToFront, lengthGrip: share,
  understeer, yawTime: delay, rearSlip, discoveryShare: 0.55, reaction: 0.25, steerChoices: 3, highestFactor: 1.04, reachTime: 0.14,
  lineReserve: TeamCar.body.halfWidth + 0.75, noseSwing: TeamCar.body.front ** 2 / 2,
  corridorReserve: TeamCar.body.halfWidth + 0.75, clearWidth: TeamCar.body.halfWidth + 0.45,
  lateralShare: 0.9, driveShare: 0.9 * share, brakeShare: 0.85 * share,
  ...TeamCar.driver
};
const lines = Object.entries(profile).map(([name, value]) => `  p.${name} = ${Number(value.toPrecision(6))}f;`.replace(/= (-?\d+)f/, name === "steerChoices" ? "= $1" : "= $1.0f"));
fs.writeFileSync(path.join(root, "firmware/LidarReceiver/Ist27.h"),
  `#pragma once\n\n// Written by tests/profile.cjs from private/ist27.js. Team data: never publish this file or a build with it.\n#define TEAM_CAR teamCarProfile\n\ninline VehicleProfile teamCarProfile() {\n  VehicleProfile p;\n${lines.join("\n")}\n  p.sharedGrip = true;\n  p.steerScansLate = ${Math.round(TeamCar.steering.delay / 0.05)};\n  return p;\n}\n`);
console.log("Profile written to firmware/LidarReceiver/Ist27.h");
if (process.argv[2] === "show") console.log(lines.join("\n"), "\nlengthwise grip", lengthwise.toFixed(2), "points", used.length, "accel", straight(6, 1, 0).toFixed(1), "brake", straight(20, 0, 2).toFixed(1),
  "\n" + points.filter((_, i) => i % 4 === 0).map(p => `v ${p.speed} ay ${p.lateral.toFixed(1)} K ${((Math.tan(p.angle) - TeamCar.wheelbase * p.curvature) / p.lateral).toFixed(5)} slip/ay ${(p.slip / p.lateral).toFixed(5)} delay ${p.delay.toFixed(3)}`).join("\n"));
