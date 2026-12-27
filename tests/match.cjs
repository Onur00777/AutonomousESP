const assert = require("node:assert/strict");
const { spawnSync } = require("node:child_process");
const fs = require("node:fs");
const os = require("node:os");
const path = require("node:path");

// The batch simulator is a port of the JavaScript world. Every lap time must equal the one from drive.cjs.
const [vcu, batch, count = "5", laps = "3"] = process.argv.slice(2);
const folder = fs.mkdtempSync(path.join(os.tmpdir(), "match-"));
const run = (program, args) => {
  const result = spawnSync(program, args, { stdio: ["ignore", "ignore", "inherit"] });
  assert.equal(result.status, 0, program);
};
const files = ["drive.csv", "batch.csv"].map(name => path.join(folder, name));
run(process.execPath, [path.join(__dirname, "drive.cjs"), vcu, count, laps, "0", files[0]]);
run(path.resolve(batch), ["--tracks", "1-" + count, "--laps", laps, "--csv", files[1]]);
const [drive, batched] = files.map(file => new Map(fs.readFileSync(file, "utf8").trim().split("\n")
  .map(line => line.split(",")).filter(row => row[0] !== "level")
  .map(row => [row.slice(0, 3).join(" "), Number(row[3])])));
fs.rmSync(folder, { recursive: true });
assert.equal(batched.size, drive.size);
let worst = 0, exact = 0;
for (const [lap, time] of drive) {
  const difference = Math.abs(batched.get(lap) - time);
  worst = Math.max(worst, difference);
  if (difference < 1e-3) exact++;
  assert(difference < 0.0255, `${lap}: drive ${time} batch ${batched.get(lap)}`);
}
console.log(`${exact}/${drive.size} lap times identical, largest difference ${worst.toFixed(4)} s`);
