"use strict";

// Scenery for the camera views. It is drawn only and never reaches the LiDAR or the ESP32.
const Scenery = (() => {
  const mix = (a, b, t) => a.map((v, i) => v + (b[i] - v) * t);
  const clamp = (v, lo = 0, hi = 1) => v < lo ? lo : v > hi ? hi : v;
  const css = (color, alpha = 1) => `rgba(${color.map(Math.round).join()},${alpha})`;
  const step = (lo, hi, v) => { const t = clamp((v - lo) / (hi - lo)); return t * t * (3 - 2 * t); };

  const themes = [
    { top: [52, 112, 178], low: [196, 221, 235], haze: [172, 196, 214], sun: [255, 250, 232],
      cloud: [255, 255, 255], shade: [168, 186, 204], grass: [[112, 138, 84], [66, 98, 48]], light: 1 },
    { top: [70, 104, 156], low: [250, 214, 168], haze: [214, 186, 170], sun: [255, 226, 170],
      cloud: [255, 236, 214], shade: [172, 152, 164], grass: [[138, 134, 82], [78, 92, 46]], light: 0.94 },
    { top: [96, 134, 164], low: [224, 230, 226], haze: [186, 200, 204], sun: [255, 255, 246],
      cloud: [246, 248, 248], shade: [158, 172, 182], grass: [[104, 130, 92], [58, 88, 54]], light: 0.88 }
  ];

  function randomSource(seed) {
    let state = seed >>> 0;
    return () => {
      state = (state + 0x6d2b79f5) >>> 0;
      let t = Math.imul(state ^ (state >>> 15), 1 | state);
      t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }

  // Value noise that repeats every `period` lattice cells along x, so a panorama has no seam.
  function noiseSource(random) {
    const table = Float32Array.from({ length: 65536 }, random);
    return (x, y, period) => {
      const xi = Math.floor(x), yi = Math.floor(y);
      let u = x - xi, v = y - yi;
      u *= u * (3 - 2 * u);
      v *= v * (3 - 2 * v);
      const a = xi % period, b = (a + 1) % period, r = (yi & 255) << 8, q = ((yi + 1) & 255) << 8;
      const top = table[r + (a & 255)], low = table[q + (a & 255)];
      return (top + (table[r + (b & 255)] - top) * u) * (1 - v) + (low + (table[q + (b & 255)] - low) * u) * v;
    };
  }

  const panoramaWidth = 6144, panoramaHeight = 384;
  const pixelsPerRadian = panoramaWidth / (2 * Math.PI);

  // Sky, clouds and three mountain ranges over the full circle. The bottom row is the horizon.
  function panorama(random, theme) {
    const canvas = document.createElement("canvas");
    canvas.width = panoramaWidth;
    canvas.height = panoramaHeight;
    const ctx = canvas.getContext("2d");
    const noise = noiseSource(random);
    const fbm = (x, y, period, octaves) => {
      let sum = 0, gain = 0.5;
      for (let i = 0; i < octaves; i++, gain /= 2, x *= 2, y *= 2, period *= 2) sum += gain * noise(x, y, period);
      return sum;
    };
    // Sharp crests where the noise crosses its middle value.
    const ridged = (x, y, period, octaves) => {
      let sum = 0, gain = 0.5;
      for (let i = 0; i < octaves; i++, gain /= 2, x *= 2, y *= 2, period *= 2) {
        sum += gain * (1 - Math.abs(2 * noise(x, y, period) - 1));
      }
      return sum;
    };
    // Current pixel colour. Plain numbers, because an array per pixel takes seconds.
    let r = 0, g = 0, b = 0;
    const between = (from, to, t) => {
      r = from[0] + (to[0] - from[0]) * t;
      g = from[1] + (to[1] - from[1]) * t;
      b = from[2] + (to[2] - from[2]) * t;
    };
    const towards = (to, t) => {
      r += (to[0] - r) * t;
      g += (to[1] - g) * t;
      b += (to[2] - b) * t;
    };

    // The sky is smooth, so a quarter of the resolution is enough.
    const small = document.createElement("canvas");
    const skyWidth = small.width = panoramaWidth / 4, skyHeight = small.height = panoramaHeight / 4;
    const skyCtx = small.getContext("2d");
    const sky = skyCtx.createImageData(skyWidth, skyHeight);
    const sunAt = random() * panoramaWidth, sunHeight = 170 + random() * 50;
    const coverage = 0.46 + random() * 0.1;
    for (let y = 0, k = 0; y < skyHeight; y++) {
      const height = panoramaHeight - 4 * y;
      // Clouds look flatter towards the horizon.
      const row = 200 + 26 / (1 + height / 130);
      const visible = step(26, 90, height), blue = Math.pow(height / panoramaHeight, 0.7);
      for (let x = 0; x < skyWidth; x++, k += 4) {
        const u = x / skyWidth;
        between(theme.low, theme.top, blue);
        const density = fbm(u * 16, row, 16, 5);
        const cloud = step(coverage, coverage + 0.2, density) * visible * 0.88;
        if (cloud > 0) {
          const lit = clamp(0.55 + (density - fbm(u * 16, row + 0.16, 16, 3)) * 3.4);
          for (let c = 0; c < 3; c++) {
            const tone = theme.shade[c] + (theme.cloud[c] - theme.shade[c]) * lit;
            if (c === 0) r += (tone - r) * cloud;
            else if (c === 1) g += (tone - g) * cloud;
            else b += (tone - b) * cloud;
          }
        }
        let dx = Math.abs(4 * x - sunAt);
        dx = Math.min(dx, panoramaWidth - dx);
        const d2 = dx * dx + (height - sunHeight) ** 2;
        towards(theme.sun, clamp(0.8 * Math.exp(-d2 / 6000) + 0.3 * Math.exp(-d2 / 90000)));
        sky.data[k] = r;
        sky.data[k + 1] = g;
        sky.data[k + 2] = b;
        sky.data[k + 3] = 255;
      }
    }
    skyCtx.putImageData(sky, 0, 0);

    const land = document.createElement("canvas");
    land.width = panoramaWidth;
    land.height = panoramaHeight;
    const landCtx = land.getContext("2d");
    const image = landCtx.createImageData(panoramaWidth, panoramaHeight);
    const data = image.data;
    for (let x = 0; x < panoramaWidth; x++) {
      const u = x / panoramaWidth;
      const far = 40 + 190 * Math.pow(ridged(u * 9, 3.3, 9, 6), 2.4) * (0.45 + 0.9 * noise(u * 5, 9.5, 5));
      const middle = 22 + 84 * fbm(u * 17, 21.7, 17, 5) * (0.4 + noise(u * 6, 40.5, 6));
      // Tree tops give the closest hills a rough edge.
      const near = 6 + 34 * fbm(u * 12, 57.1, 12, 3) + 7 * noise(u * 900, 70.5, 900) * noise(u * 330, 72.5, 330);
      const top = Math.max(far, middle, near);
      for (let height = 1; height < top + 1; height++) {
        const y = panoramaHeight - height;
        let edge;
        if (height < near + 1) {
          edge = near + 1 - height;
          const leaf = noise(u * 1100, y / 3.2, 1100) * 0.6 + noise(u * 420, y / 8, 420) * 0.4;
          between([74, 100, 60], [28, 50, 36], clamp(0.25 + clamp((near - height) / 10) * 0.5 + (0.5 - leaf) * 1.1));
          towards(theme.haze, 0.18);
        } else if (height < middle + 1) {
          edge = middle + 1 - height;
          const slope = fbm(u * 90 + 0.35, y / 26 + 100, 90, 3) - fbm(u * 90, y / 26 + 100, 90, 3);
          between([48, 74, 70], [132, 146, 104], clamp(0.5 + slope * 3.2));
          towards(theme.haze, 0.36 + 0.24 * clamp((middle - height) / middle));
        } else {
          edge = far + 1 - height;
          // Gullies run down from the crest: stretch the noise along the slope.
          const crest = (far - height) / 34, across = u * 60 + crest * 0.12;
          const lit = clamp(0.5 + 3 * (ridged(across + 0.22, crest + 150, 60, 4) - ridged(across, crest + 150, 60, 4)));
          const snow = step(-8, 16, height - 88 + (lit - 0.5) * 34 + (noise(u * 300, y / 9, 300) - 0.5) * 26);
          between([82, 92, 112], [176, 166, 154], lit);
          r += (154 + 96 * lit - r) * snow;
          g += (174 + 76 * lit - g) * snow;
          b += (204 + 48 * lit - b) * snow;
          towards(theme.haze, 0.26 + 0.44 * clamp(1 - height / 110));
        }
        const k = 4 * (y * panoramaWidth + x);
        data[k] = r;
        data[k + 1] = g;
        data[k + 2] = b;
        data[k + 3] = height >= top ? 255 * clamp(edge) : 255;
      }
    }
    landCtx.putImageData(image, 0, 0);
    ctx.drawImage(small, 0, 0, panoramaWidth, panoramaHeight);
    ctx.drawImage(land, 0, 0);
    return { canvas, sunAngle: sunAt / pixelsPerRadian };
  }

  // Tileable texture of light and dark specks. Transparent, so it works on any ground colour.
  function speckle(size, cells, strength, seed) {
    const canvas = document.createElement("canvas");
    canvas.width = canvas.height = size;
    const ctx = canvas.getContext("2d");
    const image = ctx.createImageData(size, size);
    const random = randomSource(seed);
    const layers = cells.map(count => {
      const values = Float32Array.from({ length: count * count }, random);
      return (x, y) => {
        const px = x * count / size, py = y * count / size;
        const i = Math.floor(px), j = Math.floor(py), u = px - i, v = py - j;
        const value = (a, b) => values[(b % count) * count + a % count];
        return (value(i, j) * (1 - u) + value(i + 1, j) * u) * (1 - v) + (value(i, j + 1) * (1 - u) + value(i + 1, j + 1) * u) * v;
      };
    });
    for (let y = 0; y < size; y++) {
      for (let x = 0; x < size; x++) {
        const value = layers.reduce((sum, layer) => sum + layer(x, y), 0) / layers.length - 0.5;
        const k = 4 * (y * size + x), light = value > 0;
        image.data.set(light ? [236, 232, 176] : [10, 18, 8], k);
        image.data[k + 3] = clamp(Math.abs(value) * strength * (light ? 0.6 : 1)) * 255;
      }
    }
    ctx.putImageData(image, 0, 0);
    return canvas;
  }

  // Side views of trees, 7 m high. Each has a clear and a hazy version for distance.
  function treeSprites(theme) {
    const random = randomSource(11);
    const sprites = [];
    for (let kind = 0; kind < 6; kind++) {
      const canvas = document.createElement("canvas");
      canvas.width = 200;
      canvas.height = 280;
      const ctx = canvas.getContext("2d");
      ctx.lineCap = "round";
      ctx.fillStyle = "#4a3a2c";
      ctx.fillRect(95, 200, 10, 80);
      const pine = kind < 4;
      for (let i = 0; i < 1500; i++) {
        let x, y, lit;
        if (pine) {
          const t = Math.pow(random(), 0.7);
          const tier = 0.72 + 0.28 * ((t * (6 + kind)) % 1);
          const half = (10 + 62 * t) * tier * (0.85 + 0.05 * kind);
          const side = random() * 2 - 1;
          x = 100 + side * half;
          y = 12 + 236 * t + Math.abs(side) * 14;
          lit = 0.5 - side * 0.4 + (random() - 0.5) * 0.5 - i / 9000;
        } else {
          const angle = random() * 2 * Math.PI, r = Math.sqrt(random());
          const lobe = 1 + 0.12 * Math.sin(angle * 5 + kind);
          x = 100 + Math.cos(angle) * r * 78 * lobe;
          y = 118 + Math.sin(angle) * r * 98 * lobe;
          lit = 0.5 - Math.cos(angle) * r * 0.28 - Math.sin(angle) * r * 0.36 + (random() - 0.5) * 0.45;
        }
        const base = pine ? mix([18, 40, 28], [92, 124, 66], clamp(lit)) : mix([32, 58, 26], [142, 160, 74], clamp(lit));
        ctx.strokeStyle = css(base, 0.9);
        ctx.lineWidth = pine ? 3 : 5;
        ctx.beginPath();
        ctx.moveTo(x, y);
        ctx.lineTo(x + (x - 100) * 0.1 + (random() - 0.5) * 6, y + (pine ? 7 : 3));
        ctx.stroke();
      }
      const hazy = document.createElement("canvas");
      hazy.width = canvas.width;
      hazy.height = canvas.height;
      const pale = hazy.getContext("2d");
      pale.drawImage(canvas, 0, 0);
      pale.globalCompositeOperation = "source-atop";
      pale.fillStyle = css(theme.haze, 0.42);
      pale.fillRect(0, 0, 200, 280);
      sprites.push([canvas, hazy]);
    }
    return sprites;
  }

  // Trees stay out of LiDAR range, so the car never sees something that the sensor does not report.
  function plant(random, track) {
    const margin = Lidar.range + 2;
    const xs = track.center.map(p => p.x), ys = track.center.map(p => p.y);
    const left = Math.min(...xs) - 60, top = Math.min(...ys) - 60;
    const width = Math.max(...xs) + 60 - left, height = Math.max(...ys) + 60 - top;
    const trees = [];
    for (let i = 0; i < 900 && trees.length < 240; i++) {
      const x = left + random() * width, y = top + random() * height;
      if (track.center.some((p, k) => k % 4 === 0 && Math.abs(p.x - x) < margin && Math.hypot(p.x - x, p.y - y) < margin)) continue;
      trees.push({ x, y, kind: Math.floor(random() * 6), size: 0.7 + random() * 0.75 });
    }
    return trees;
  }

  const textures = {
    grassFine: speckle(512, [256, 170, 64], 1.5, 3),
    grassCoarse: speckle(256, [128, 40, 14], 1.0, 5),
    asphalt: speckle(256, [256, 200, 24], 0.85, 7)
  };
  const cache = new WeakMap();
  const treesByTheme = new Map();

  // Everything that belongs to one track. The same track always gets the same scenery.
  function of(track) {
    let scene = cache.get(track);
    if (!scene) {
      const random = randomSource(Math.round(track.length * 9973 + track.center[40].x * 131));
      const theme = themes[Math.floor(random() * themes.length)];
      if (!treesByTheme.has(theme)) treesByTheme.set(theme, treeSprites(theme));
      scene = { theme, trees: plant(random, track), sprites: treesByTheme.get(theme), ...panorama(random, theme) };
      cache.set(track, scene);
    }
    return scene;
  }

  const patterns = new WeakMap();
  function pattern(ctx, name) {
    if (!patterns.has(ctx)) patterns.set(ctx, {});
    return patterns.get(ctx)[name] ||= ctx.createPattern(textures[name], "repeat");
  }

  return { of, css, mix, clamp, pixelsPerRadian, pattern };
})();
