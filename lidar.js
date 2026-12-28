"use strict";

const Lidar = (() => {
  const count = 360;
  const range = 15;
  const radius = 0.16;
  const rays = Array.from({ length: count }, (_, i) => {
    const angle = i * Math.PI / 180;
    return { x: Math.cos(angle), y: Math.sin(angle) };
  });

  function scan(cones, car, noisy = true, random = Math.random) {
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

  function packet(distances, sequence, milliseconds, teamCar = false) {
    const bytes = new Uint8Array(16 + count * 2);
    const view = new DataView(bytes.buffer);
    bytes.set([0x4c, 0x44, 0x52, teamCar ? 0x54 : 0x32]); // LDR2, or LDRT for the team car
    view.setUint32(4, sequence, true);
    view.setUint32(8, milliseconds, true);
    for (let i = 0; i < count; i++) view.setUint16(12 + 2 * i, distances[i], true);
    view.setUint32(732, crc32(bytes.subarray(0, 732)), true);
    return bytes;
  }

  function decodeCommand(bytes) {
    if (bytes.length !== 56 || bytes[0] !== 86 || bytes[1] !== 67 || bytes[2] !== 85 || bytes[3] !== 50) return null;
    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.length);
    if (crc32(bytes.subarray(0, 52)) !== view.getUint32(52, true)) return null;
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
      speed: view.getUint16(20, true) / 1000, targetSpeed: view.getUint16(22, true) / 1000
    };
  }

  return { scan, packet, decodeCommand, rays, range };
})();
