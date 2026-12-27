const assert = require("node:assert/strict");
const { spawnSync } = require("node:child_process");
const path = require("node:path");

// Map faults injected through the batch simulator: node tests/faults.cjs ./batch
const batch = path.resolve(process.argv[2]);
function run(...args) {
  const { stdout } = spawnSync(batch, args.join(" ").split(" "), { encoding: "utf8" });
  const total = pattern => [...stdout.matchAll(pattern)].reduce((sum, match) => sum + Number(match[1]), 0);
  assert.equal([...stdout.matchAll(/runs \|/g)].length, 3, "batch did not report three levels");
  return {
    failed: total(/off (\d+) \(/g) + total(/stuck (\d+)/g),
    contacts: total(/lap 2\+: (\d+) \(\d+ runs/g),
    dropped: total(/map dropped (\d+)/g),
    recovered: total(/pose recovered (\d+)/g),
    phantoms: total(/phantoms .* (\d+)\r?\n/g),
    steering: Math.max(...[...stdout.matchAll(/steering step ([\d.]+)/g)].map(match => Number(match[1])))
  };
}

// No false alarm, no contact and no steering jump when nothing is wrong.
const normal = run("--tracks 1-60 --laps 6 --delay 25-42 --loss 1");
console.log("normal      ", normal);
assert.deepEqual([normal.failed, normal.contacts, normal.dropped, normal.recovered, normal.phantoms], [0, 0, 0, 0, 0]);
assert(normal.steering < 0.2);

// The pose slips by one cone pitch, right at closure, at speed and in corners.
const shifted = { failed: 0 };
for (const after of [0, 3, 5]) {
  for (const shift of [3.2, -3.2]) {
    const result = run(`--tracks 1-60 --laps 4 --delay 42 --shift ${shift} --shift-after ${after}`);
    console.log(`shift ${shift} after ${after} s`, result);
    shifted.failed += result.failed;
  }
}
assert(shifted.failed <= 5, `${shifted.failed} of 1080 shifted runs failed`);

// The loop is closed one pitch off, so the map itself is wrong and must be given up.
for (const shift of [3.2, -3.2]) {
  const result = run(`--tracks 1-60 --laps 5 --delay 42 --misclose ${shift}`);
  console.log(`misclosed ${shift}`, result);
  assert.equal(result.failed, 0);
  assert(result.dropped >= 170, "wrong map kept");
}

// One-off false cones must not become landmarks.
const ghosts = run("--tracks 1-60 --laps 5 --delay 42 --ghosts 5");
console.log("ghost cones ", ghosts);
assert.equal(ghosts.failed + ghosts.dropped, 0);
assert(ghosts.phantoms <= 10);
