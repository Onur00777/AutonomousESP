const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const path = require("node:path");

const source = fs.readFileSync(path.join(__dirname, "../lidar.js"), "utf8");
const lidar = vm.runInNewContext(source + "\nLidar");
const car = { x: 0, y: 0, heading: 0 };
const cones = [{ x: 5, y: 0 }, { x: 2, y: 0 }, { x: 0, y: 3 }, { x: -20, y: 0 }];
const scan = lidar.scan(cones, car, false);
assert.equal(scan.length, 360);
assert.equal(scan[0], 1840);
assert.equal(scan[359], 1844);
assert.equal(scan[90], 2840);
assert.equal(scan[180], 0);
assert.equal(lidar.scan(cones, { ...car, heading: Math.PI / 2 }, false)[0], 2840);
assert.equal(lidar.scan(cones, car, true, () => 0)[0], 0);
assert.equal(lidar.scan(cones, car, true, () => 0.75)[0], 1875);

// Send a mixed binary stream to the same decoder used by the firmware.
const packet = seq => Buffer.from(lidar.packet(scan, seq, 50 * seq));
const corrupt = packet(2);
corrupt[13] ^= 1;
process.stdout.write(Buffer.concat([
  Buffer.from("noiseLDR"), packet(1), corrupt, packet(3).subarray(0, 735), packet(4)
]));
