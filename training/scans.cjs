// Writes random scans with the true places of the cones, for features.cpp.
// node training/scans.cjs first-seed tracks scans-per-track > scans.bin
const fs = require("node:fs"), path = require("node:path"), vm = require("node:vm");
const source = ["track", "lidar", "cones", "objects"].map(name => fs.readFileSync(path.join(__dirname, "..", name + ".js"), "utf8")).join("\n");
const { Track, Lidar, Cones, Objects } = vm.runInNewContext(source + "\n({ Track, Lidar, Cones, Objects })");
const [first, tracks, scans] = process.argv.slice(2).map(Number);

const parts = [];
for (let seed = first; seed < first + tracks; seed++) {
  let state = Math.imul(seed, 7919) >>> 0;
  const random = () => (state = (Math.imul(state, 1664525) + 1013904223) >>> 0) / 4294967296;
  const track = Cones.damage(Track.generate(seed * 7777, ["easy", "medium", "hard"][seed % 3]));
  if (random() < 0.3) Cones.remove(track, 8, random);
  if (random() < 0.3) Cones.knockRandom(track, 6, random);
  const objects = Objects.place(track, Math.floor(random() * 90), random);
  for (let i = 0; i < scans; i++) {
    const p = track.center[Math.floor(random() * track.center.length)];
    const side = (random() - 0.5) * (track.width - 1.4), heading = p.heading + (random() - 0.5) * 0.6;
    const car = { x: p.x - Math.sin(p.heading) * side, y: p.y + Math.cos(p.heading) * side, heading };
    Objects.move(objects, random() * 2);
    const distances = Lidar.scan(track.cones, car, true, random, Objects.shapes(objects));
    const c = Math.cos(heading), s = Math.sin(heading);
    const near = track.cones.map(q => [c * (q.x - car.x) + s * (q.y - car.y), c * (q.y - car.y) - s * (q.x - car.x)]).filter(q => Math.hypot(...q) < 15.5);
    parts.push(Buffer.from(distances.buffer), Buffer.from(new Int32Array([near.length]).buffer), Buffer.from(new Float32Array(near.flat()).buffer));
  }
}
fs.writeSync(1, Buffer.concat(parts));
