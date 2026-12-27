"use strict";

const byId = id => document.getElementById(id);
const draw = Renderer.create(byId("world"));
const drawMap = Renderer.create(byId("minimap"));
const levels = document.querySelectorAll("[data-level]");
let track, car, currentSeed;
let difficulty = "medium";
let paused = false, camera = "cockpit", zoom = 1;
let accumulator = 0;
let ticks = 0, sequence = 0, distances;
let lapTimes = [];

function sample() {
  distances = Lidar.scan(track.cones, car, byId("noise").checked);
  const hits = distances.filter(mm => mm > 0).length;
  byId("scanInfo").textContent = "LiDAR · 20 Hz · " + hits + "/360 ölçüm";
  if (!paused) SerialLink.send(distances, sequence++ >>> 0, Math.round(ticks * 1000 / 120));
}

function reset() {
  SerialLink.invalidate();
  car = Physics.spawn(track);
  ticks = 0;
  accumulator = 0;
  lapTimes = [];
  showLaps();
  sample();
  updateDisplay();
}

function generate(seed) {
  currentSeed = seed;
  byId("seed").value = seed;
  useTrack(Track.generate(seed, difficulty), "Rastgele");
}

function useTrack(next, source) {
  track = next;
  byId("source").textContent = source;
  byId("length").textContent = Math.round(track.length) + " m";
  byId("width").textContent = track.width.toLocaleString("tr-TR") + " m";
  byId("cones").textContent = track.cones.length;
  setCamera(camera);
  reset();
}

function drawTrack() {
  const resume = !paused;
  if (resume) pause();
  byId("pause").disabled = byId("reset").disabled = true;
  Editor.open(result => {
    byId("pause").disabled = byId("reset").disabled = false;
    if (result) useTrack(result, "Çizim");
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
    for (const text of ["Tur " + (i + 1), formatTime(time), gap ? "+" + gap.toFixed(2) : "En iyi"]) {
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
  const angle = car.steering / Physics.maxSteering * 50;
  byId("steer").style.left = 50 + Math.min(0, angle) + "%";
  byId("steer").style.width = Math.abs(angle) + "%";
  byId("angle").textContent = Math.round(car.steering * 180 / Math.PI) + "°";
  byId("laps").textContent = car.laps;
  byId("time").textContent = formatTime(car.lapTime);
  byId("best").textContent = car.best === null ? "—" : formatTime(car.best);
  byId("warning").hidden = !car.offTrack;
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

const stop = { throttle: 0, brake: 1, steering: 0 };
const dt = 1 / 120;
let lastFrame = performance.now();
function frame(now) {
  const elapsed = Math.min(0.1, (now - lastFrame) / 1000);
  lastFrame = now;
  const command = SerialLink.current();
  byId("status").textContent = paused ? "Duraklatıldı" : !command ? "VCU bekleniyor" :
    command.mapped ? "Harita kilitli · Tam gaz" :
    command.target.x ? "Keşif turu · SLAM" : "Koridor bekleniyor";
  byId("status").classList.toggle("paused", !command);
  byId("perception").textContent = command ? "ESP32 · " +
    (command.mapped ? "Global çizgi · " : "SLAM keşif · ") + command.cones + " koni · " +
    (command.speed * 3.6).toFixed(1) + " km/sa" : "ESP32 · Komut bekleniyor";
  byId("targetSpeed").textContent = command ? (command.targetSpeed * 3.6).toFixed(1) + " km/sa" : "—";
  if (!paused) {
    accumulator += elapsed;
    while (accumulator >= dt) {
      const laps = car.laps, lapTime = car.lapTime + dt;
      Physics.step(track, car, command || stop, dt);
      if (car.laps > laps) {
        lapTimes.push(lapTime);
        showLaps();
      }
      ticks++;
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
