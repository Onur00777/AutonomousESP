// Drives the firmware on tracks made from simulated freehand strokes.
// node tests/drawn.cjs ./vcu [strokes] [laps] [first]
const assert = require("node:assert/strict");
const { spawn } = require("node:child_process");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const source = ["track", "physics", "lidar", "drawn"].map(name =>
  fs.readFileSync(path.join(__dirname, "..", name + ".js"), "utf8")).join("\n");
const { Physics, Lidar, DrawnTrack } = vm.runInNewContext(source + "\n({ Physics, Lidar, DrawnTrack })");
const strokes = Number(process.argv[3] || 30), laps = Number(process.argv[4] || 3), first = Number(process.argv[5] || 1);

function randomSource(seed) {
  let state = Math.imul(seed, 7919) >>> 0;
  return () => (state = (Math.imul(state, 1664525) + 1013904223) >>> 0) / 4294967296;
}

// A wobbly loop with uneven point spacing, pointer jitter and ends that do not meet.
// Every second one has sharp folds that the editor must open up or refuse.
function stroke(random, sharp) {
  const waves = [2, 3, 4, 5, 6, 7].map(k => ({ k, size: random() * (sharp ? 1.1 : k > 5 ? 0 : 0.55) / k, phase: random() * 7 }));
  const size = 24 + random() * 26, flat = 0.5 + random() * 0.4, points = [];
  for (let t = 0; t < 6.1; t += 0.01 + random() * 0.05) {
    const r = size * waves.reduce((sum, w) => sum + w.size * Math.cos(w.k * t + w.phase), 1);
    points.push({ x: 1.3 * r * Math.cos(t) + random() * 0.6, y: flat * 1.3 * r * Math.sin(t) + random() * 0.6 });
  }
  return points;
}

async function main() {
  const eight = Array.from({ length: 200 }, (_, i) => ({ x: 50 * Math.sin(i / 32), y: 30 * Math.sin(i / 16) }));
  assert(DrawnTrack.build(DrawnTrack.fromStroke(eight), { width: 4.5 }).issues.length > 0, "a crossing must be refused");
  assert.equal(DrawnTrack.fromStroke([{ x: 0, y: 0 }, { x: 3, y: 0 }, { x: 3, y: 3 }]), null);
  const vcu = spawn(process.argv[2]);
  let buffer = Buffer.alloc(0), wake = null;
  vcu.stdout.on("data", chunk => { buffer = Buffer.concat([buffer, chunk]); wake?.(); });
  let sequence = 0;
  async function exchange(distances, time) {
    vcu.stdin.write(Lidar.packet(distances, sequence++, time));
    while (buffer.length < 56) await new Promise(resolve => { wake = resolve; });
    const command = Lidar.decodeCommand(buffer.subarray(0, 56));
    buffer = buffer.subarray(56);
    return command;
  }
  let driven = 0, refused = 0;
  const failed = [];
  for (let seed = first; seed < first + strokes; seed++) {
    const random = randomSource(seed);
    const controls = DrawnTrack.fromStroke(stroke(random, seed % 2));
    const width = [4, 4.5, 5][Math.floor(random() * 3)];
    // Some users put the start line in a corner.
    const start = random() < 0.5 ? controls[Math.floor(random() * controls.length)] : null;
    const track = DrawnTrack.build(controls, { width, reverse: random() < 0.5, start });
    if (track.message) { refused++; continue; }
    assert(Math.abs(track.cones.length / 2 - track.length / 3.2) <= 0.5);
    driven++;
    const car = Physics.spawn(track);
    const pending = [];
    let active = { steering: 0, throttle: 0, brake: 1 }, mapped = false, result = "ok";
    for (let i = 0; i < 1400 * laps && car.laps < laps && result === "ok"; i++) {
      const input = await exchange(Lidar.scan(track.cones, car, true, random), i * 50);
      mapped ||= input.mapped;
      pending.push({ at: i * 6 + 4, input });
      for (let step = 0; step < 6; step++) {
        while (pending.length && pending[0].at <= i * 6 + step) active = pending.shift().input;
        Physics.step(track, car, active, 1 / 120);
        if (car.offTrack) result = `off track in lap ${car.laps + 1}`;
      }
    }
    if (result === "ok" && car.laps < laps) result = "stuck";
    if (result === "ok" && !mapped) result = "map never closed";
    if (result !== "ok") failed.push(`stroke ${seed}${start ? " (own start)" : ""}, ${width} m wide, ${track.length.toFixed(0)} m: ${result}`);
  }
  vcu.stdin.end();
  console.log(`${driven} drawn tracks driven for ${laps} laps, ${refused} refused by the editor, ${failed.length} failed`);
  failed.forEach(line => console.log("  " + line));
  assert(driven > strokes / 4);
  assert.equal(failed.length, 0);
}
main().catch(error => { console.error(error.message); process.exitCode = 1; });
