"use strict";

const byId = id => document.getElementById(id);
const draw = Renderer.create(byId("world"));
const drawMap = Renderer.create(byId("minimap"));
const levels = document.querySelectorAll("[data-level]");
let track, car, currentSeed, wholeCones;
let difficulty = "medium";
let paused = false, camera = "cockpit", zoom = 1;
let accumulator = 0;
let ticks = 0, sequence = 0, distances;
let lapTimes = [];
// The team car appears only where its data file is present.
const teamModel = typeof TeamCar === "undefined" ? null : FourWheel.create(TeamCar);
let model = Physics;
let mission = "free", referee = null;
let objects = [], objectCount = 0, wetCount = 0;
const recentScans = new Map();  // By sequence, to show what the board says about which scan
let sensors = Sensors.create(), ground = 1;
const dryGrip = Physics.vehicle.grip;

function sample() {
  distances = Lidar.scan(track.cones, car, byId("noise").checked, Math.random, Objects.shapes(objects));
  const hits = distances.filter(mm => mm > 0).length;
  byId("scanInfo").textContent = "LiDAR · 20 Hz · " + hits + "/360 ölçüm";
  if (paused) return;
  recentScans.set(sequence >>> 0, distances);
  if (recentScans.size > 12) recentScans.delete(recentScans.keys().next().value);
  SerialLink.send(distances, sequence++ >>> 0, Math.round(ticks * 1000 / 120), model === teamModel, sensors.latest(car), Missions.encode(mission, byId("recognize").checked));
}

function reset() {
  SerialLink.invalidate();
  car = model.spawn(track);
  car.livery = model === teamModel ? "team" : "standard";
  sensors = Sensors.create();
  setGround(ground);
  halted = null;
  lastCommand = { throttle: 0, brake: 1, steering: 0 };
  ticks = 0;
  accumulator = 0;
  lapTimes = [];
  referee = Missions.referee(mission, track);
  showMission();
  showLaps();
  sample();
  updateDisplay();
}

function generate(seed) {
  leaveFixedTrack();
  currentSeed = seed;
  byId("seed").value = seed;
  useTrack(Track.generate(seed, difficulty), "Rastgele");
}

function useTrack(next, source) {
  // Work on a copy: cones may fall over or be taken away.
  wholeCones = next.cones;
  track = Cones.damage(next);
  byId("source").textContent = source;
  byId("length").textContent = Math.round(track.length) + " m";
  byId("width").textContent = track.width.toLocaleString("tr-TR") + " m";
  byId("cones").textContent = track.cones.length;
  conesChanged();
  placeObjects(objectCount);
  placeWater(wetCount);
  setCamera(camera);
  reset();
}

function chooseCar(name) {
  model = name === "team" ? teamModel : Physics;
  for (const button of document.querySelectorAll("[data-car]")) button.setAttribute("aria-pressed", button.dataset.car === name);
  byId("wheels").hidden = model !== teamModel;
  document.documentElement.dataset.car = name;
  reset();
}

// Friction of the road. The board is not told, it has to feel it.
function setGround(share) {
  ground = share;
  Physics.vehicle.grip = dryGrip * share;
  if (teamModel) teamModel.spec.friction = share;
  for (const button of document.querySelectorAll("[data-ground]")) {
    button.setAttribute("aria-pressed", Number(button.dataset.ground) === share);
  }
}

const lamps = ["Ön sol", "Ön sağ", "Arka sol", "Arka sağ", "IMU"].map(name => {
  const lamp = document.createElement("span");
  lamp.textContent = name;
  byId("lamps").append(lamp);
  return lamp;
});

function showFeeling(motion) {
  lamps.forEach((lamp, i) => {
    const good = motion && (i < 4 ? motion.wheels[i] : motion.imu);
    lamp.className = !motion ? "" : good ? "good" : "bad";
    lamp.title = !motion ? "Veri yok" : good ? "Kullanılıyor" : "Arızalı, kullanılmıyor";
  });
  const grip = motion?.grip, limit = motion?.limit;
  byId("gripValue").textContent = motion ? "μ " + grip.toFixed(2) : "—";
  byId("gripBar").style.width = motion ? Math.min(100, grip / 1.8 * 100) + "%" : "0";
  byId("limitValue").textContent = motion ? "%" + Math.round(limit * 100) + " · kayma %" + Math.round(motion.slip * 100) : "—";
  byId("limitBar").style.width = motion ? limit * 100 + "%" : "0";
}

// Front left, front right, rear left, rear right
const wheelCards = ["Ön sol", "Ön sağ", "Arka sol", "Arka sağ"].map(name => {
  const card = document.createElement("div"), bar = document.createElement("i");
  const [title, torque, slip] = ["b", "span", "span"].map(tag => document.createElement(tag));
  title.textContent = name;
  card.append(title, torque, slip, bar);
  byId("wheelGrid").append(card);
  return { card, bar, torque, slip };
});

function showWheels() {
  const g = 9.81;
  byId("force").textContent = (Math.abs(car.ay) / g).toFixed(2) + " g yanal · " + (car.ax / g).toFixed(2) + " g boyuna";
  car.wheels.forEach((wheel, i) => {
    const { card, bar, torque, slip } = wheelCards[i];
    torque.textContent = Math.round(wheel.torque) + " Nm";
    slip.textContent = "kayma %" + Math.round(Math.min(1, Math.abs(wheel.slip)) * 100);
    // The bar shows the wheel load, full at twice its share at rest.
    bar.style.width = Math.min(100, wheel.load / (model.spec.mass * g / 2) * 100) + "%";
    card.classList.toggle("braking", wheel.torque < -5);
    card.classList.toggle("sliding", Math.abs(wheel.slip) > 0.12 || Math.abs(wheel.angle) > 0.14);
  });
}

// Wet stretches of the road. The board is not told about them either.
function placeWater(count) {
  wetCount = count;
  track.wet = Physics.wet(track, count);
  for (const button of document.querySelectorAll("[data-wet]")) {
    button.setAttribute("aria-pressed", Number(button.dataset.wet) === count);
  }
}

function placeObjects(count) {
  objectCount = count;
  objects = Objects.place(track, count);
  track.objects = objects;
  for (const button of document.querySelectorAll("[data-objects]")) {
    button.setAttribute("aria-pressed", Number(button.dataset.objects) === count);
  }
}

// Acceleration and Skidpad bring their own track. Any other track ends them.
function leaveFixedTrack() {
  if (!Missions.tracks[mission]) return;
  mission = "free";
  byId("mission").value = mission;
}

function chooseMission(name) {
  const fixed = !!Missions.tracks[mission];
  mission = name;
  if (Missions.tracks[name]) useTrack(Missions.tracks[name](), "Kural");
  else if (fixed) generate(currentSeed);
  else reset();
}

function showMission() {
  const { state } = referee, box = byId("missionState");
  box.hidden = mission === "free";
  box.className = !state.finished ? "" : state.valid ? "done" : "failed";
  if (!state.finished) {
    box.textContent = Missions.list[mission].name + (state.text ? " · " + state.text : "");
    return;
  }
  const seconds = state.times.map(time => time.toFixed(2) + " s");
  const result = mission === "acceleration" ? "75 m: " + seconds[0] :
    mission === "skidpad" ? "sağ " + seconds[1] + ", sol " + seconds[3] + ", ortalama " + ((state.times[1] + state.times[3]) / 2).toFixed(2) + " s" :
    lapTimes.length + " tur bitti";
  box.textContent = (state.valid ? "Görev tamam · " : "Geçersiz · ") + result + " · çizginin " + state.past.toFixed(0) + " m gerisinde durdu" +
    (state.valid ? "" : state.past > Missions.list[mission].allowed ? " (en çok " + Missions.list[mission].allowed + " m)" : ", araç pistten çıktı");
}

// After cones have moved or gone. The views redraw their cached ground when `damage` changes.
function conesChanged() {
  track.damage = (track.damage || 0) + 1;
  const down = track.cones.filter(cone => cone.down).length, gone = wholeCones.length - track.cones.length;
  byId("damageInfo").textContent = [gone && gone + " eksik", down && down + " devrik"].filter(Boolean).join(" · ");
  byId("cones").textContent = track.cones.length;
}

function repair() {
  track.cones = Cones.damage({ cones: wholeCones }).cones;
  conesChanged();
}

function drawTrack() {
  const resume = !paused;
  if (resume) pause();
  byId("pause").disabled = byId("reset").disabled = true;
  Editor.open(result => {
    byId("pause").disabled = byId("reset").disabled = false;
    if (result) {
      leaveFixedTrack();
      useTrack(result, "Çizim");
    }
    if (resume) pause();
  });
}

function randomTrack() {
  generate(Math.floor(Math.random() * 4294967296));
}

function setCamera(mode) {
  camera = mode;
  zoom = 1;
  for (const id of ["cockpit", "overview", "follow", "sensor"]) {
    byId(id).setAttribute("aria-pressed", id === camera);
  }
  document.querySelector(".viewport").dataset.camera = camera;
  byId("legend").hidden = camera === "sensor" || camera === "cockpit";
  byId("targetLegend").hidden = camera !== "sensor";
}

function pause() {
  paused = !paused;
  SerialLink.invalidate();
  byId("pause").classList.toggle("paused", paused);
  byId("pause").lastChild.textContent = paused ? "Devam et" : "Duraklat";
  if (!paused) sample();
}

function formatTime(seconds) {
  const ticks = Math.floor(seconds * 100);
  const minutes = Math.floor(ticks / 6000);
  const rest = String(Math.floor(ticks / 100) % 60).padStart(2, "0");
  return String(minutes).padStart(2, "0") + ":" + rest + "." + String(ticks % 100).padStart(2, "0");
}

function showLaps() {
  const best = Math.min(...lapTimes);
  byId("lapList").replaceChildren(...lapTimes.map((time, i) => {
    const row = document.createElement("li");
    const gap = time - best;
    row.classList.toggle("best", !gap);
    const name = mission === "skidpad" ? ["Sağ 1", "Sağ 2 ⏱", "Sol 1", "Sol 2 ⏱"][i] : mission === "acceleration" ? "75 m" : "Tur " + (i + 1);
    for (const text of [name, formatTime(time), gap ? "+" + gap.toFixed(2) : "En iyi"]) {
      row.append(Object.assign(document.createElement("span"), { textContent: text }));
    }
    return row;
  }).slice(-6).reverse());
}

function updateDisplay() {
  byId("speed").textContent = (car.speed * 3.6).toFixed(1);
  byId("dialValue").style.strokeDashoffset = 100 - Math.min(100, car.speed * 3.6 / 1.4);
  byId("peak").textContent = (car.peak * 3.6).toFixed(1) + " km/sa";
  byId("power").textContent = (car.power / 1000).toFixed(1) + " kW";
  for (const [id, value] of [["gas", car.throttle], ["brake", car.brake]]) {
    const percent = Math.round(value * 100) + "%";
    byId(id).style.width = percent;
    byId(id + "Value").textContent = percent;
  }
  const angle = car.steering / model.maxSteering * 50;
  byId("steer").style.left = 50 + Math.min(0, angle) + "%";
  byId("steer").style.width = Math.abs(angle) + "%";
  byId("angle").textContent = Math.round(car.steering * 180 / Math.PI) + "°";
  byId("laps").textContent = car.laps;
  byId("time").textContent = formatTime(car.lapTime);
  byId("best").textContent = car.best === null ? "—" : formatTime(car.best);
  byId("warning").hidden = !car.offTrack;
  if (car.wheels) showWheels();
  showMission();
}

for (const button of levels) {
  button.onclick = () => {
    difficulty = button.dataset.level;
    for (const level of levels) level.setAttribute("aria-pressed", level === button);
    generate(byId("seed").validity.valid ? byId("seed").valueAsNumber : currentSeed);
  };
}
byId("generator").onsubmit = event => {
  event.preventDefault();
  generate(byId("seed").valueAsNumber);
  byId("seed").blur();
};
byId("takeCones").onclick = () => { Cones.remove(track, 5); conesChanged(); };
byId("dropCones").onclick = () => { Cones.knockRandom(track, 5); conesChanged(); };
byId("repair").onclick = repair;
byId("cut").onclick = () => { silentUntil = performance.now() + 700; };
// In the views from above a click knocks over the cone under the pointer.
byId("world").onclick = event => {
  const place = Renderer.locate(byId("world"), event);
  if (!place) return;
  const near = track.cones.filter(cone => !cone.down && Math.hypot(cone.x - place.x, cone.y - place.y) < place.reach);
  if (!near.length) return;
  Cones.knock(track, near[0]);
  conesChanged();
};
byId("cars").hidden = !teamModel;
for (const [name, { name: title }] of Object.entries(Missions.list)) byId("mission").add(new Option(title, name));
byId("mission").onchange = () => chooseMission(byId("mission").value);
for (const button of document.querySelectorAll("[data-car]")) button.onclick = () => chooseCar(button.dataset.car);
for (const button of document.querySelectorAll("[data-wet]")) button.onclick = () => placeWater(Number(button.dataset.wet));
for (const button of document.querySelectorAll("[data-objects]")) button.onclick = () => placeObjects(Number(button.dataset.objects));
for (const button of document.querySelectorAll("[data-ground]")) button.onclick = () => setGround(Number(button.dataset.ground));
byId("shuffle").onclick = randomTrack;
byId("openEditor").onclick = drawTrack;
byId("pause").onclick = pause;
byId("reset").onclick = reset;
byId("overview").onclick = byId("fit").onclick = () => setCamera("overview");
byId("cockpit").onclick = () => setCamera("cockpit");
byId("follow").onclick = () => setCamera("follow");
byId("sensor").onclick = () => setCamera("sensor");
byId("noise").onchange = sample;
byId("plus").onclick = () => { zoom = Math.min(4, zoom * 1.25); };
byId("minus").onclick = () => { zoom = Math.max(0.5, zoom / 1.25); };

document.addEventListener("visibilitychange", () => {
  if (document.hidden && !paused && !Editor.isOpen()) pause();
});

let silentUntil = 0, halted = null, lastCommand = { throttle: 0, brake: 1, steering: 0 };
const dt = 1 / 120;
let lastFrame = performance.now();
function frame(now) {
  const elapsed = Math.min(0.1, (now - lastFrame) / 1000);
  lastFrame = now;
  const command = now < silentUntil ? null : SerialLink.current();
  if (command) {
    lastCommand = command;
    if (command.coneMask !== null && !command.groups) {
      command.scan = recentScans.get(command.sequence);
      command.groups = command.scan && Lidar.groups(command.scan);
    }
  }
  byId("status").textContent = paused ? "Duraklatıldı" : !command ? "VCU bekleniyor" :
    command.motion?.finished ? "Görev tamam · Duruyor" :
    command.mapped ? "Harita kilitli · Tam gaz" :
    command.target.x ? "Keşif turu · SLAM" : "Koridor bekleniyor";
  byId("status").classList.toggle("paused", !command);
  byId("perception").textContent = command ? "ESP32 · " +
    (command.mapped ? "Global çizgi · " : "SLAM keşif · ") + command.cones + " koni · " + (command.groups ? Math.max(0, Math.max(...command.groups) + 1 - command.cones) + " nesne elendi · " : "") +
    (command.speed * 3.6).toFixed(1) + " km/sa" : "ESP32 · Komut yok: güncel firmware yüklü mü?";
  byId("targetSpeed").textContent = command ? (command.targetSpeed * 3.6).toFixed(1) + " km/sa" : "—";
  showFeeling(command?.motion);
  if (!paused) {
    accumulator += elapsed;
    while (accumulator >= dt) {
      const laps = car.laps, lapTime = car.lapTime + dt;
      halted = command ? null : Cones.halt(halted || lastCommand, dt);
      model.step(track, car, command || halted, dt);
      if (Cones.hit(track, car, model === teamModel ? TeamCar.body : Cones.standardBody)) conesChanged();
      const { times } = referee.update(car, dt);
      if (Missions.tracks[mission]) {
        if (times.length > lapTimes.length) {
          lapTimes = [...times];
          showLaps();
        }
      } else if (car.laps > laps) {
        lapTimes.push(lapTime);
        showLaps();
      }
      ticks++;
      Objects.move(objects, dt);
      sensors.read(car, dt, byId("fault").value || null);
      if (ticks % 6 === 0) sample();
      accumulator -= dt;
    }
    updateDisplay();
  }
  if (!Editor.isOpen()) draw(track, car, camera, zoom, distances, command);
  if (camera === "cockpit" && !Editor.isOpen()) drawMap(track, car, "overview", 1, distances, command);
  requestAnimationFrame(frame);
}

randomTrack();
requestAnimationFrame(frame);
