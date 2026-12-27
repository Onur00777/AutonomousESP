"use strict";

const byId = id => document.getElementById(id);
const draw = Renderer.create(byId("world"));
const keys = new Set();
const levels = document.querySelectorAll("[data-level]");
let track, car, currentSeed;
let difficulty = "medium";
let paused = false, camera = "overview", zoom = 1;
let accumulator = 0;
let ticks = 0, sequence = 0, distances;

function sample() {
  distances = Lidar.scan(track.cones, car, byId("noise").checked);
  const hits = distances.filter(mm => mm > 0).length;
  byId("scanInfo").textContent = "LiDAR · 20 Hz · " + hits + "/360 ölçüm";
  SerialLink.send(distances, sequence++, Math.round(ticks * 1000 / 120));
}

function reset() {
  keys.clear();
  car = Physics.spawn(track);
  accumulator = 0;
  sample();
  updateDisplay();
}

function generate(seed) {
  currentSeed = seed;
  byId("seed").value = seed;
  track = Track.generate(seed, difficulty);
  byId("length").textContent = Math.round(track.length) + " m";
  byId("width").textContent = track.width.toLocaleString("tr-TR") + " m";
  byId("cones").textContent = track.cones.length;
  setCamera("overview");
  reset();
}

function randomTrack() {
  generate(Math.floor(Math.random() * 4294967296));
}

function setCamera(mode) {
  camera = mode;
  zoom = 1;
  for (const id of ["overview", "follow", "sensor"]) {
    byId(id).setAttribute("aria-pressed", id === camera);
  }
  byId("legend").hidden = camera === "sensor";
}

function pause() {
  paused = !paused;
  keys.clear();
  byId("pause").classList.toggle("paused", paused);
  byId("pause").lastChild.textContent = paused ? "Devam et" : "Duraklat";
  byId("status").classList.toggle("paused", paused);
  byId("status").textContent = paused ? "Duraklatıldı" : "Simülasyon aktif";
}

function formatTime(seconds) {
  const ticks = Math.floor(seconds * 100);
  const minutes = Math.floor(ticks / 6000);
  const rest = String(Math.floor(ticks / 100) % 60).padStart(2, "0");
  return String(minutes).padStart(2, "0") + ":" + rest + "." + String(ticks % 100).padStart(2, "0");
}

function updateDisplay() {
  byId("speed").textContent = Math.round(car.speed * 3.6);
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
byId("pause").onclick = pause;
byId("reset").onclick = reset;
byId("overview").onclick = byId("fit").onclick = () => setCamera("overview");
byId("follow").onclick = () => setCamera("follow");
byId("sensor").onclick = () => setCamera("sensor");
byId("noise").onchange = sample;
byId("plus").onclick = () => { zoom = Math.min(4, zoom * 1.25); };
byId("minus").onclick = () => { zoom = Math.max(0.5, zoom / 1.25); };

const drivingKeys = ["KeyW", "KeyA", "KeyS", "KeyD", "ArrowUp", "ArrowDown", "ArrowLeft", "ArrowRight"];
window.addEventListener("keydown", event => {
  if (event.target === byId("seed") || event.ctrlKey || event.altKey || event.metaKey) return;
  if (drivingKeys.includes(event.code)) {
    event.preventDefault();
    keys.add(event.code);
  } else if (event.code === "Space" || event.code === "KeyR") {
    event.preventDefault();
    if (!event.repeat) {
      if (event.code === "Space") pause();
      else reset();
    }
  }
});
window.addEventListener("keyup", event => keys.delete(event.code));
window.addEventListener("blur", () => {
  keys.clear();
  if (!paused && car.speed > 0) pause();
});

function pressed(key, arrow) {
  return Number(keys.has(key) || keys.has(arrow));
}

const dt = 1 / 120;
let lastFrame = performance.now();
function frame(now) {
  const elapsed = Math.min(0.1, (now - lastFrame) / 1000);
  lastFrame = now;
  if (!paused) {
    accumulator += elapsed;
    const input = {
      throttle: pressed("KeyW", "ArrowUp"),
      brake: pressed("KeyS", "ArrowDown"),
      steering: pressed("KeyD", "ArrowRight") - pressed("KeyA", "ArrowLeft")
    };
    while (accumulator >= dt) {
      Physics.step(track, car, input, dt);
      ticks++;
      if (ticks % 6 === 0) sample();
      accumulator -= dt;
    }
    updateDisplay();
  }
  draw(track, car, camera, zoom, distances);
  requestAnimationFrame(frame);
}

randomTrack();
requestAnimationFrame(frame);
