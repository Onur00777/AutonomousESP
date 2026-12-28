"use strict";

// The disciplines of Formula Student with their tracks and a referee that measures and judges them.
// Rules: Acceleration 75 m, Skidpad circles of 15.25 and 21.25 m with their centres 18.25 m apart. The cones
// stand 0.15 m outside the lane.
const Missions = (() => {
  const list = {
    free: { code: 0, laps: 0, name: "Serbest sürüş" },
    autocross: { code: 1, laps: 1, name: "Autocross · 1 tur", allowed: 30 },
    trackdrive: { code: 1, laps: 10, name: "Trackdrive · 10 tur", allowed: 30 },
    acceleration: { code: 2, laps: 0, name: "Acceleration · 75 m", allowed: 75 },
    skidpad: { code: 3, laps: 0, name: "Skidpad", allowed: 25 }
  };
  const radius = 9.125, lap = 2 * Math.PI * radius, entry = 15;

  // Mission, cone recognition and number of laps in one byte, for the scan packet.
  const encode = (name, recognize = false) => list[name].code << 6 | (recognize ? 32 : 0) | list[name].laps;

  function finishTrack(center, width, cones, length) {
    const left = [], right = [];
    for (const p of center) {
      const dx = Math.sin(p.heading) * width / 2, dy = -Math.cos(p.heading) * width / 2;
      left.push({ x: p.x + dx, y: p.y + dy });
      right.push({ x: p.x - dx, y: p.y - dy });
    }
    return { center, left, right, width, cones, length };
  }

  function acceleration() {
    const center = [], cones = [], width = 4;
    for (let x = 0; x <= 150; x += 0.5) center.push({ x, y: 0, heading: 0 });
    for (let x = -2; x <= 150; x += 5) {
      cones.push({ x, y: -width / 2, side: "left" }, { x, y: width / 2, side: "right" });
    }
    return { ...finishTrack(center, width, cones, 75), lines: [center[0], { x: 75, y: 0, heading: 0 }] };
  }

  // Point of the skidpad line: straight in, two laps to the right, two to the left, straight out.
  function skidpadAt(s) {
    if (s < entry) return { x: s - entry, y: 0, heading: 0 };
    s -= entry;
    if (s >= 4 * lap) return { x: s - 4 * lap, y: 0, heading: 0 };
    const side = s < 2 * lap ? 1 : -1, angle = s / radius;
    return { x: radius * Math.sin(angle), y: side * radius * (1 - Math.cos(angle)), heading: side * (angle % (2 * Math.PI)) };
  }

  function skidpad() {
    const center = [], cones = [], width = 3, out = 26;
    const step = 0.5, once = [];
    for (let s = 0; s < entry; s += step) once.push(s);
    for (let s = 0; s < lap; s += step) once.push(entry + s);
    for (let s = 0; s < lap; s += step) once.push(entry + 2 * lap + s);
    for (let s = 0; s <= out; s += step) once.push(entry + 4 * lap + s);
    for (const s of once) center.push(skidpadAt(s));
    for (const side of [1, -1]) {
      for (let i = 0; i < 16; i++) {
        const angle = (i + 0.5) * Math.PI / 8;
        cones.push({ x: 7.475 * Math.sin(angle), y: side * (radius - 7.475 * Math.cos(angle)), side: side > 0 ? "right" : "left" });
      }
      for (let i = 0; i < 24; i++) {
        const angle = (i + 0.5) * Math.PI / 12;
        const x = 10.775 * Math.sin(angle), y = side * (radius - 10.775 * Math.cos(angle));
        // Not inside the lane of the other circle, nor across the way in and out.
        if (Math.hypot(x, y + side * radius) < 10.9 || Math.abs(y) < 1.8) continue;
        cones.push({ x, y, side: side > 0 ? "left" : "right" });
      }
    }
    for (const x of [-17, -14, -11, -8, 8, 11, 14, 17, 20, 23, 26]) {
      cones.push({ x, y: -1.65, side: "left" }, { x, y: 1.65, side: "right" });
    }
    return { ...finishTrack(center, width, cones, 4 * lap), lines: [{ x: 0, y: 0, heading: 0 }] };
  }

  // Watches the car and tells the state of the mission: { text, times, finished, valid, past }.
  // past: distance behind the finish line where the car stopped.
  function referee(name, track) {
    const mission = list[name];
    const state = { name, times: [], finished: false, valid: true, past: 0, text: "" };
    let along = 0, lineAt = null, since = 0;

    function update(car, dt) {
      if (name === "free" || state.finished) return state;
      if (car.offTrack) state.valid = false;
      let past = 0, over = false;
      if (name === "acceleration") {
        if (car.x >= 75 && !state.times.length) state.times.push(car.elapsed);
        over = car.x >= 75;
        past = car.x - 75;
        state.text = over ? "Duruyor" : Math.round(Math.max(0, car.x)) + " / 75 m";
      } else if (name === "skidpad") {
        // Follow the car along the line. Only a little ahead, because the line crosses itself.
        let best = 1e9, at = along;
        for (let s = along; s < along + 2; s += 0.05) {
          const p = skidpadAt(s), d = Math.hypot(p.x - car.x, p.y - car.y);
          if (d < best) { best = d; at = s; }
        }
        const before = Math.floor((along - entry) / lap), now = Math.floor((at - entry) / lap);
        since += dt;
        if (now > before) {
          if (now > 0) state.times.push(since);
          since = 0;
        }
        along = at;
        over = now >= 4;
        past = along - entry - 4 * lap;
        state.text = over ? "Duruyor" : now < 0 ? "Giriş" : (now < 2 ? "Sağ" : "Sol") + " daire, " + (now % 2 + 1) + ". tur";
      } else {
        over = car.laps >= mission.laps;
        if (over && lineAt === null) lineAt = car.distance;
        past = over ? car.distance - lineAt : 0;
        state.text = over ? "Duruyor" : "Tur " + (car.laps + 1) + " / " + mission.laps;
      }
      if (over && car.speed < 0.05) {
        state.finished = true;
        state.past = past;
        if (past > mission.allowed) state.valid = false;
      }
      return state;
    }
    return { state, update };
  }

  const tracks = { acceleration, skidpad };
  return { list, encode, tracks, referee };
})();
