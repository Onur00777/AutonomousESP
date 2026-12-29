// Closed-loop runs of either car on many tracks at once. The team car needs private/ist27.js and a vcu built with Ist27.h.
// --wet N (stretches of the road with 70 to 80 % of the grip)
// --ideal on (compare the fastest lap with the best one that physics allow, see ideal.cjs), --room M (distance to the cones that the line keeps)
// --net off (do not tell cones from other objects)
// --objects N (people, tyres, barriers, grass, posts and boxes beside the track)
// --missing N (cones gone from the start), --knock N (knocked over after the first lap), --hits on (touched cones fall over)
// --cut S (no reply reaches the car for S seconds, about every 6 s), --halt straight (steer straight ahead then)
// --mission autocross|trackdrive|acceleration|skidpad (the referee of missions.js judges it)
// --car standard|team, --sensors off, --fault wheel|stuck|imu (after 8 s), --slip off (the car's own slip control)
// node tests/team.cjs ./vcu [--tracks 1-100] [--laps 5] [--delay 25-42] [--loss 1] [--grip 1] [--level hard] [--trace seed]
const { fork, spawn } = require("node:child_process");
const fs = require("node:fs");
const os = require("node:os");
const path = require("node:path");
const vm = require("node:vm");

const option = (name, fallback) => {
  const i = process.argv.indexOf("--" + name);
  return i < 0 ? fallback : process.argv[i + 1];
};
const range = text => { const [a, b = a] = String(text).split("-").map(Number); return [a, b]; };
const [first, last] = range(option("tracks", "1-100"));
const laps = Number(option("laps", 5)), loss = Number(option("loss", 1)) / 100, friction = Number(option("grip", 1));
const [least, most] = range(option("delay", "25-42"));
const levels = ["acceleration", "skidpad"].includes(option("mission")) ? [option("mission")] : option("level") ? [option("level")] : ["easy", "medium", "hard"];
const trace = option("trace"), team = option("car", "team") === "team", sensing = option("sensors", "on") === "on";
const recognize = option("net", "on") === "on";
const wetCount = Number(option("wet", 0));
const objectCount = Number(option("objects", 0));
const missing = Number(option("missing", 0)), knocked = Number(option("knock", 0)), hits = option("hits") === "on";
const cut = Number(option("cut", 0)), straight = option("halt") === "straight";
const mission = option("mission", "free");
const ideal = option("ideal") === "on" && require("./ideal.cjs");
const fault = option("fault"), faultAt = Number(option("after", 8));

function load() {
  const read = name => fs.readFileSync(path.join(__dirname, "..", name), "utf8");
  const source = ["track.js", "physics.js", "lidar.js", "sensors.js", "cones.js", "missions.js", "objects.js", ...(team ? ["fourwheel.js", "private/ist27.js"] : [])].map(read).join("\n");
  return vm.runInNewContext(source + (team ? "\n({ Track, Physics, Lidar, Sensors, Cones, Missions, Objects, FourWheel, TeamCar })" : "\n({ Track, Physics, Lidar, Sensors, Cones, Missions, Objects })"));
}

async function work(jobs, report) {
  const { Track, Physics, Lidar, Sensors, Cones, Missions, Objects, FourWheel, TeamCar } = load();
  const model = team ? FourWheel.create({ ...TeamCar, friction, ...(option("slip") === "off" ? { slipControl: false } : {}) }) : Physics;
  const body = team ? TeamCar.body : { halfWidth: 0.6, front: 1.5, rear: 1.1 };
  if (!team) Physics.vehicle.grip *= friction;
  const limits = ideal && (team ? ideal.measured(FourWheel, { ...TeamCar, friction }) : ideal.standard(Physics.vehicle));
  const vcu = spawn(process.argv[2]);
  let buffer = Buffer.alloc(0), wake = null, sequence = 0;
  vcu.stdout.on("data", chunk => { buffer = buffer.length ? Buffer.concat([buffer, chunk]) : chunk; wake?.(); });
  const reply = !sensing ? 56 : recognize ? 72 : 64;
  async function exchange(distances, time, motion) {
    const packet = Lidar.packet(distances, sequence++ >>> 0, time, team, motion, Missions.encode(mission, recognize));
    vcu.stdin.write(packet);
    while (buffer.length < reply) await new Promise(resolve => { wake = resolve; });
    const command = Lidar.decodeCommand(buffer.subarray(0, reply));
    buffer = buffer.subarray(reply);
    return command;
  }
  for (const { level, seed } of jobs) {
    const track = Cones.damage(Missions.tracks[level] ? Missions.tracks[level]() : Track.generate(seed * 7777, level));
    const referee = Missions.referee(mission, track);
    const car = model.spawn(track);
    let state = seed;
    const random = () => (state = (Math.imul(state, 1664525) + 1013904223) >>> 0) / 4294967296;
    const objects = objectCount ? Objects.place(track, objectCount, random) : [];
    if (wetCount) track.wet = Physics.wet(track, wetCount, random);
    if (missing) Cones.remove(track, missing, random);
    const run = { level, seed, times: [], contacts: [], gap: [], result: "ok", mapped: false, slide: 0, where: [] };
    const sensors = Sensors.create(random);
    let speedError = 0, scans = 0, lowest = 9;
    let trail = [], quickest = null;
    const pending = [], touched = new Set();
    let active = { steering: 0, throttle: 0, brake: 1 }, answered = 0, arrival = 0, lap = 0, silent = 0, halt = null;
    run.gap[0] = 9;
    run.contacts[0] = 0;
    for (let tick = 0; mission !== "free" || car.laps < laps; tick++) {
      if (tick > 120 * 60 * laps) { run.result = "stuck in lap " + (car.laps + 1); break; }
      if (tick % 6 === 0) {
        const lost = random() < loss, scan = Lidar.scan(track.cones, car, true, random, Objects.shapes(objects));
        if (!lost || random() < 0.5) {
          const command = await exchange(scan, tick / 6 * 50, sensing ? sensors.latest(car) : null);
          if (car.elapsed > 1) { speedError += (command.speed - car.speed) ** 2; scans++; }
          if (command.motion) lowest = Math.min(lowest, command.motion.grip);
          if (!lost) {
            arrival = Math.max(arrival, tick + Math.round((least + random() * (most - least)) * 0.12));
            pending.push({ at: arrival, tick, command });
          }
          run.mapped ||= command.mapped;
          if (trace) console.log(tick / 6, "lap" + (car.laps + 1), "v", car.speed.toFixed(1), "est", command.speed.toFixed(1), "tgt", command.targetSpeed.toFixed(1),
            "st", command.steering.toFixed(2), "thr", command.throttle.toFixed(2), "br", command.brake.toFixed(2), "ay", (car.ay || 0).toFixed(1), "off", nearest(track, car).toFixed(2),
            ...(team ? ["slip", Math.max(...car.wheels.map(w => Math.abs(w.slip))).toFixed(2), "beta", (Math.atan2(car.vy, Math.max(1, car.vx)) * 57.3).toFixed(1)] : []), command.mapped ? "map" : "", command.motion ? `mu ${command.motion.grip.toFixed(2)} s ${command.motion.slip.toFixed(2)} lim ${command.motion.limit.toFixed(2)} ${command.motion.wheels.map(Number).join("")}${Number(command.motion.imu)}` : "");
        }
      }
      while (pending.length && pending[0].at <= tick) ({ command: active, tick: answered } = pending.shift());
      if (cut && car.elapsed > 3 && random() < 1 / 720) silent = Math.max(silent, tick + cut * 120);
      const old = tick < silent || tick - answered > 24;
      halt = old ? straight ? { steering: 0, throttle: 0, brake: 1 } : Cones.halt(halt || active, 1 / 120) : null;
      model.step(track, car, halt || active, 1 / 120);
      if (objects.length) Objects.move(objects, 1 / 120);
      if (sensing) sensors.read(car, 1 / 120, fault && car.elapsed > faultAt ? fault : null);
      if (mission !== "free") {
        const state = referee.update(car, 1 / 120);
        if (state.finished) {
          run.past = state.past;
          run.trials = state.times;
          if (!state.valid) run.result = "stopped " + state.past.toFixed(1) + " m behind the line";
          break;
        }
        if (tick > 120 * 40 * Math.max(2, Missions.list[mission].laps)) { run.result = "did not finish: " + state.text; break; }
      }
      if (ideal) trail.push([car.x, car.y, car.speed]);
      if (car.offTrack) { run.result = "off in lap " + (car.laps + 1); break; }
      if (car.laps > lap && !Missions.tracks[level]) {
        run.times.push(car.elapsed - run.times.reduce((a, b) => a + b, 0));
        lap = car.laps;
        // The first lap explores, so it does not count.
        if (lap > 1 && (!quickest || trail.length < quickest.length)) quickest = trail;
        trail = trail.slice(-1);
        run.gap[lap] = 9;
        run.contacts[lap] = 0;
        touched.clear();
        if (knocked && lap === 1) Cones.knockRandom(track, knocked, random);
      }
      if (tick % 2) continue;
      if (team) run.slide = Math.max(run.slide, Math.abs(Math.atan2(car.vy, Math.max(3, car.vx))));
      const c = Math.cos(car.heading), s = Math.sin(car.heading);
      track.cones.forEach((cone, k) => {
        const dx = cone.x - car.x, dy = cone.y - car.y;
        if (Math.abs(dx) > 4 || Math.abs(dy) > 4) return;
        const x = c * dx + s * dy, y = Math.abs(c * dy - s * dx);
        const gap = Math.hypot(Math.max(0, x - body.front, -body.rear - x), Math.max(0, y - body.halfWidth)) - 0.16;
        run.gap[lap] = Math.min(run.gap[lap], gap);
        if (gap < 0 && !touched.has(k) && !cone.down) { touched.add(k); if (hits) Cones.knock(track, cone, random); run.contacts[lap]++; run.where.push([lap + 1, x, c * dy - s * dx, car.steering, car.speed, car.ay || 0].map(value => Number(value.toFixed(2)))); }
      });
    }
    if (ideal && quickest) run.loss = ideal.compare(track, limits, quickest, Number(option("room", team ? 0.59 : 0.55)), Number(option("tries", 40000)));
    report({ ...run, speedError: speedError / Math.max(1, scans), lowest });
  }
  vcu.stdin.end();
}

const nearest = (track, car) => Math.sqrt(track.center.reduce((best, p) => Math.min(best, (p.x - car.x) ** 2 + (p.y - car.y) ** 2), 1e9));

function print(runs) {
  let failed = 0;
  for (const level of levels) {
    const mine = runs.filter(run => run.level === level).sort((a, b) => a.seed - b.seed);
    const bad = mine.filter(run => run.result !== "ok"), sum = values => values.reduce((a, b) => a + b, 0);
    failed += bad.length;
    const later = mine.map(run => sum(run.contacts.slice(1)));
    const times = Array.from({ length: laps }, (_, i) => {
      const done = mine.filter(run => run.times.length > i);
      return done.length ? (sum(done.map(run => run.times[i])) / done.length).toFixed(3) : "-";
    });
    console.log(`${level.padEnd(6)} ${mine.length} runs | not finished ${bad.length} (lap 2+: ${bad.filter(run => run.times.length).length}) | contacts lap 1: ${sum(mine.map(run => run.contacts[0]))}, ` +
      `lap 2+: ${sum(later)} (${later.filter(Boolean).length} runs) | close runs ${mine.filter(run => Math.min(...run.gap.slice(1)) < 0.1).length} | min gap lap 2+: ${Math.min(...mine.flatMap(run => run.gap.slice(1))).toFixed(2)} m | not mapped ${mine.filter(run => !run.mapped).length} | ` +
      `speed error ${Math.sqrt(sum(mine.map(run => run.speedError)) / mine.length).toFixed(2)} m/s | lowest grip felt ${(sum(mine.map(run => run.lowest)) / mine.length).toFixed(2)} | largest slide ${(Math.max(...mine.map(run => run.slide)) * 57.3).toFixed(0)} deg\n       lap time ${times.join(" ")}`);
    if (mission !== "free") {
      const past = mine.filter(run => run.past !== undefined).map(run => run.past);
      const trials = mine.filter(run => run.trials?.length), column = i => trials.map(run => run.trials[i]).filter(Boolean);
      console.log(`       stops ${Math.min(...past).toFixed(1)} to ${Math.max(...past).toFixed(1)} m behind the line` +
        (trials.length ? " | times " + trials[0].trials.map((_, i) => (sum(column(i)) / column(i).length).toFixed(3)).join(" ") : ""));
    }
    const compared = mine.filter(run => run.loss);
    if (compared.length) {
      const part = name => sum(compared.map(run => run.loss[name])) / compared.length;
      console.log(`       fastest lap ${part("driven").toFixed(2)} s, ideal ${part("ideal").toFixed(2)} s (${(100 * (part("driven") / part("ideal") - 1)).toFixed(1)} % slower) | ` +
        `lost: room to the cones ${part("safety").toFixed(2)}, line ${part("line").toFixed(2)}, corner speed ${part("corner").toFixed(2)}, braking ${part("braking").toFixed(2)}, exit ${part("exit").toFixed(2)} s | body outside ${part("outside").toFixed(3)}`);
    }
    if (option("where")) console.log("       contacts [lap, cone x, cone y, steering, speed, ay]: " + mine.flatMap(run => run.where.map(w => run.seed + ":" + w.join())).slice(0, 40).join("  "));
    if (bad.length) console.log("       " + bad.slice(0, 14).map(run => run.seed + " " + run.result).join(", "));
  }
  process.exitCode = failed ? 1 : 0;
}

if (process.send) {
  process.on("message", jobs => work(jobs, run => process.send(run)).then(() => process.disconnect()));
} else if (trace) {
  work([{ level: levels[0], seed: Number(trace) }], run => console.log(run));
} else {
  const jobs = [], runs = [];
  for (let seed = first; seed <= last; seed++) for (const level of levels) jobs.push({ level, seed });
  const count = Math.min(jobs.length, Math.max(1, Math.floor(os.cpus().length * 0.75)));
  let open = count;
  for (let i = 0; i < count; i++) {
    const child = fork(__filename, process.argv.slice(2));
    child.on("message", run => runs.push(run));
    child.on("exit", () => { if (--open === 0) print(runs); });
    child.send(jobs.filter((_, k) => k % count === i));
  }
}
