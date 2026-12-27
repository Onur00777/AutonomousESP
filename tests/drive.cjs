const assert = require("node:assert/strict");
const { spawn } = require("node:child_process");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const source = ["track", "physics", "lidar"].map(name =>
  fs.readFileSync(path.join(__dirname, "..", name + ".js"), "utf8")
).join("\n");
const { Track, Physics, Lidar } = vm.runInNewContext(source + "\n({ Track, Physics, Lidar })");
const vcu = spawn(process.argv[2]);

let buffer = Buffer.alloc(0);
let waiting = null;
vcu.stdout.on("data", chunk => {
  buffer = Buffer.concat([buffer, chunk]);
  if (waiting && buffer.length >= 56) {
    const packet = buffer.subarray(0, 56);
    buffer = buffer.subarray(56);
    const resolve = waiting;
    waiting = null;
    resolve(packet);
  }
});

let sequence = 0;
function exchange(distances, time = 0) {
  return new Promise(resolve => {
    vcu.stdin.write(Lidar.packet(distances, sequence, time));
    const finish = packet => {
      const command = Lidar.decodeCommand(packet);
      assert.equal(command.sequence, sequence++);
      resolve(command);
    };
    if (buffer.length >= 56) {
      const packet = buffer.subarray(0, 56);
      buffer = buffer.subarray(56);
      finish(packet);
    } else {
      waiting = finish;
    }
  });
}

// Physics steps (1/120 s) between a scan and its command taking effect: planning, USB and browser frames.
const delay = Number(process.argv[5] || 0);
// Optional CSV with every lap time, compared with the batch simulator by match.cjs.
const csv = process.argv[6];
const rows = [];

async function runTrack(difficulty, seed, targetLaps) {
  const track = Track.generate(seed * 7777, difficulty);
  const car = Physics.spawn(track);
  let state = seed;
  const random = () => {
    state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
    return state / 4294967296;
  };
  const lapTimes = [];
  let completed = 0;
  let lastLapEnd = 0;
  let mapped = false;
  let active = { steering: 0, throttle: 0, brake: 1 };
  const pending = [];
  for (let i = 0; i < 2300 * targetLaps && car.laps < targetLaps; i++) {
    const input = await exchange(Lidar.scan(track.cones, car, true, random), i * 50);
    if (input.mapped) mapped = true;
    pending.push({ at: i * 6 + delay, input });
    for (let step = 0; step < 6; step++) {
      while (pending.length && pending[0].at <= i * 6 + step) active = pending.shift().input;
      Physics.step(track, car, active, 1 / 120);
      assert.equal(car.offTrack, false, difficulty + " " + seed);
      if (car.laps > completed) {
        lapTimes.push(car.elapsed - lastLapEnd);
        lastLapEnd = car.elapsed;
        completed = car.laps;
      }
    }
  }
  assert.equal(car.laps, targetLaps, difficulty + " " + seed);
  if (targetLaps >= 2) assert.equal(mapped, true, "SLAM loop closure missed: " + difficulty + " " + seed);
  return { length: track.length, lapTimes, peak: car.peak };
}

async function run() {
  const empty = await exchange(new Uint16Array(360));
  assert.equal(empty.throttle, 0);
  assert.equal(empty.brake, 1);
  const count = Number(process.argv[3] || 3);
  const targetLaps = Number(process.argv[4] || 2);
  for (const difficulty of ["easy", "medium", "hard"]) {
    let totalLength = 0, peak = 0;
    const totals = new Array(targetLaps).fill(0);
    for (let seed = 1; seed <= count; seed++) {
      const stats = await runTrack(difficulty, seed, targetLaps);
      totalLength += stats.length;
      stats.lapTimes.forEach((time, l) => rows.push([difficulty, seed, l + 1, time.toFixed(4)].join()));
      peak = Math.max(peak, stats.peak);
      for (let l = 0; l < targetLaps; l++) totals[l] += stats.lapTimes[l];
    }
    const summary = totals.map((t, l) => {
      const avgTime = (t / count).toFixed(2);
      const avgSpeed = ((totalLength / t) * 3.6).toFixed(1);
      return `lap${l + 1}: ${avgTime}s (${avgSpeed} km/h)`;
    }).join(" | ");
    console.log(`${difficulty.padEnd(6)} (${count} tracks) | ${summary} | peak: ${(peak * 3.6).toFixed(1)} km/h`);
  }
}

run().then(() => { if (csv) fs.writeFileSync(csv, rows.join("\n")); }).catch(error => {
  console.error(error);
  process.exitCode = 1;
}).finally(() => vcu.stdin.end());
