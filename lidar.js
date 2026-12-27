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

  function packet(distances, sequence, milliseconds) {
    const bytes = new Uint8Array(16 + count * 2);
    const view = new DataView(bytes.buffer);
    bytes.set([0x4c, 0x44, 0x52, 0x32]); // LDR2
    view.setUint32(4, sequence, true);
    view.setUint32(8, milliseconds, true);
    for (let i = 0; i < count; i++) view.setUint16(12 + 2 * i, distances[i], true);
    view.setUint32(732, crc32(bytes.subarray(0, 732)), true);
    return bytes;
  }

  return { scan, packet, rays, range };
})();
