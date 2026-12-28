"use strict";

const Lidar = (() => {
  const count = 360;
  const range = 15;
  const radius = 0.16;
  const rays = Array.from({ length: count }, (_, i) => {
    const angle = i * Math.PI / 180;
    return { x: Math.cos(angle), y: Math.sin(angle) };
  });

  // Distances to the pieces of other objects, see objects.js.
  function scanOthers(shapes, car, distances, random) {
    const cos = Math.cos(car.heading), sin = Math.sin(car.heading);
    const local = (px, py) => {
      const dx = px - car.x, dy = py - car.y;
      return [cos * dx + sin * dy, cos * dy - sin * dx];
    };
    for (const shape of shapes) {
      const [x, y] = local(shape.x, shape.y);
      if (Math.hypot(x, y) > range + 4) continue;
      const [x2, y2] = shape.x2 === undefined ? [] : local(shape.x2, shape.y2);
      for (let i = 0; i < count; i++) {
        const ray = rays[i];
        let hit;
        if (x2 === undefined) {
          const along = x * ray.x + y * ray.y, lateral = x * ray.y - y * ray.x;
          if (along < 0 || Math.abs(lateral) > shape.r) continue;
          hit = along - Math.sqrt(shape.r ** 2 - lateral ** 2);
        } else {
          const wx = x2 - x, wy = y2 - y, across = ray.x * wy - ray.y * wx;
          if (Math.abs(across) < 1e-9) continue;
          hit = (x * wy - y * wx) / across;
          const part = (x * ray.y - y * ray.x) / across;
          if (part < 0 || part > 1) continue;
        }
        if (hit < 0.1 || hit > range || (shape.chance && random() > shape.chance)) continue;
        const mm = Math.round(hit * 1000);
        if (!distances[i] || mm < distances[i]) distances[i] = mm;
      }
    }
  }

  function scan(cones, car, noisy = true, random = Math.random, shapes = []) {
    const distances = new Uint16Array(count);
    const cos = Math.cos(car.heading), sin = Math.sin(car.heading);
    // Transform each cone into the sensor frame. Only test rays in its angular span.
    for (const cone of cones) {
      const dx = cone.x - car.x, dy = cone.y - car.y;
      const length = Math.hypot(dx, dy);
      if (length > range + radius) continue;
      const x = cos * dx + sin * dy, y = cos * dy - sin * dx;
      const angle = Math.atan2(y, x) * 180 / Math.PI;
      const span = length <= radius ? 180 : Math.asin(radius / length) * 180 / Math.PI;
      for (let degree = Math.ceil(angle - span); degree <= Math.floor(angle + span); degree++) {
        const index = (degree + count) % count;
        const ray = rays[index];
        const along = x * ray.x + y * ray.y;
        const lateral = x * ray.y - y * ray.x;
        const discriminant = radius ** 2 - lateral ** 2;
        if (discriminant < 0) continue;
        const offset = Math.sqrt(discriminant);
        const hit = along - offset >= 0 ? along - offset : along + offset;
        if (hit < 0.1 || hit > range) continue;
        const mm = Math.round(hit * 1000);
        if (!distances[index] || mm < distances[index]) distances[index] = mm;
      }
    }
    if (shapes.length) scanOthers(shapes, car, distances, random);
    if (noisy) {
      for (let i = 0; i < count; i++) {
        if (!distances[i]) continue;
        if (random() < 0.03) {
          distances[i] = 0;
          continue;
        }
        // Sum of uniform samples approximates Gaussian range noise (20 mm RMS).
        const error = (random() + random() + random() + random() - 2) * 34.64;
        const mm = Math.round(distances[i] + error);
        distances[i] = mm >= 100 && mm <= range * 1000 ? mm : 0;
      }
    }
    return distances;
  }

  function crc32(bytes) {
    let crc = 0xffffffff;
    for (const byte of bytes) {
      crc ^= byte;
      for (let bit = 0; bit < 8; bit++) {
        crc = (crc >>> 1) ^ (crc & 1 ? 0xedb88320 : 0);
      }
    }
    return (crc ^ 0xffffffff) >>> 0;
  }

  function packet(distances, sequence, milliseconds, teamCar = false, motion = null, mission = 0) {
    const end = 12 + count * 2;
    const bytes = new Uint8Array(end + 4 + (motion ? motion.length * 14 : 0));
    const view = new DataView(bytes.buffer);
    // LDR2 or, for the team car, LDRT. With motion samples LDS2 and LDST.
    bytes.set([0x4c, 0x44, motion ? 0x53 : 0x52, teamCar ? 0x54 : 0x32]);
    view.setUint32(4, sequence, true);
    // 24 bits of time, then the mission byte of missions.js
    view.setUint32(8, (milliseconds & 0xffffff | mission << 24) >>> 0, true);
    for (let i = 0; i < count; i++) view.setUint16(12 + 2 * i, distances[i], true);
    motion?.forEach((sample, i) => {
      const values = [sample.ax * 100, sample.ay * 100, sample.yawRate * 1000, ...sample.wheels.map(speed => speed * 100)];
      values.forEach((value, k) => view.setInt16(end + i * 14 + k * 2, Math.max(-32767, Math.min(32767, Math.round(value))), true));
    });
    view.setUint32(bytes.length - 4, crc32(bytes.subarray(0, bytes.length - 4)), true);
    return bytes;
  }

  // Group of every ray, numbered as on the board (ConeFeatures.h), or -1. Bit k of the cone mask is group k.
  function groups(distances) {
    const result = new Int8Array(count).fill(-1);
    let group = -1, last = -10, previous = null;
    for (let i = 0; i < count; i++) {
      const degree = (i + 180) % count;
      if (!distances[degree]) continue;
      const p = { x: rays[degree].x * distances[degree] / 1000, y: rays[degree].y * distances[degree] / 1000 };
      if (!previous || i - last > 2 || Math.hypot(p.x - previous.x, p.y - previous.y) > 0.35) group++;
      if (group < 64) result[degree] = group;
      previous = p;
      last = i;
    }
    return result;
  }

  // Length of a reply from its fourth letter
  const replySize = letter => letter === 52 ? 72 : letter === 51 ? 64 : 56;

  function decodeCommand(bytes) {
    // VCU3 answers a scan with motion samples and adds what the board makes of them. VCU4 adds a mask of cones.
    const extended = bytes[3] === 51 || bytes[3] === 52;
    if (bytes.length !== replySize(bytes[3]) || bytes[0] !== 86 || bytes[1] !== 67 || bytes[2] !== 85 || (bytes[3] !== 50 && !extended)) return null;
    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.length);
    if (crc32(bytes.subarray(0, bytes.length - 4)) !== view.getUint32(bytes.length - 4, true)) return null;
    const steering = view.getInt16(8, true) / 1000;
    const throttle = view.getUint16(10, true) / 1000;
    const brake = view.getUint16(12, true) / 1000;
    if (Math.abs(steering) > 1 || throttle > 1 || brake > 1) return null;
    const line = [];
    for (let i = 24; i < 52; i += 4) {
      const x = view.getInt16(i, true) / 1000, y = view.getInt16(i + 2, true) / 1000;
      if (!x && !y) break;
      line.push({ x, y });
    }
    const rawCones = view.getUint16(18, true);
    return {
      sequence: view.getUint32(4, true), steering, throttle, brake,
      target: { x: view.getInt16(14, true) / 1000, y: view.getInt16(16, true) / 1000 },
      cones: rawCones & 0x7fff, mapped: (rawCones & 0x8000) !== 0, line,
      speed: view.getUint16(20, true) / 1000, targetSpeed: view.getUint16(22, true) / 1000,
      coneMask: bytes[3] === 52 ? view.getBigUint64(60, true) : null,
      motion: extended ? {
        grip: view.getUint16(52, true) / 1000, slip: view.getInt16(54, true) / 1000, limit: view.getUint16(56, true) / 1000,
        wheels: [0, 1, 2, 3].map(i => (bytes[58] >> i & 1) === 1), imu: (bytes[58] >> 4 & 1) === 1,
        finished: (bytes[58] >> 5 & 1) === 1, laps: bytes[59] & 63
      } : null
    };
  }

  return { scan, packet, decodeCommand, replySize, groups, rays, range };
})();
