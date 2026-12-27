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
const replies = vcu.stdout[Symbol.asyncIterator]();
let sequence = 0;

async function exchange(distances, time = 0) {
  vcu.stdin.write(Lidar.packet(distances, sequence, time));
  const { value } = await replies.next();
  const command = Lidar.decodeCommand(value);
  assert.equal(command.sequence, sequence++);
  return command;
}

async function lap(difficulty, seed) {
  const track = Track.generate(seed * 7777, difficulty);
  const car = Physics.spawn(track);
  let state = seed;
  const random = () => {
    state = (Math.imul(state, 1664525) + 1013904223) >>> 0;
    return state / 4294967296;
  };
  for (let i = 0; i < 2300 && !car.laps; i++) {
    const input = await exchange(Lidar.scan(track.cones, car, true, random), i * 50);
    for (let step = 0; step < 6; step++) Physics.step(track, car, input, 1 / 120);
    assert.equal(car.offTrack, false, difficulty + " " + seed);
  }
  assert.equal(car.laps, 1, difficulty + " " + seed);
}

async function run() {
  const empty = await exchange(new Uint16Array(360));
  assert.equal(empty.throttle, 0);
  assert.equal(empty.brake, 1);
  const count = Number(process.argv[3] || 3);
  for (const difficulty of ["easy", "medium", "hard"]) {
    for (let seed = 1; seed <= count; seed++) await lap(difficulty, seed);
    console.log(difficulty, count, "laps");
  }
}

run().catch(error => {
  console.error(error);
  process.exitCode = 1;
}).finally(() => vcu.stdin.end());
