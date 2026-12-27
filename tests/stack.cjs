const assert = require("node:assert/strict");
const { execFileSync } = require("node:child_process");
const fs = require("node:fs");
const os = require("node:os");
const path = require("node:path");

// The driver runs on the Arduino loop task, not on a PC-sized stack. A large local array passes the
// closed-loop test on the host and still reboots the ESP32, so check every firmware stack frame.
const limit = 2048;
const output = fs.mkdtempSync(path.join(os.tmpdir(), "stack-"));
const compiler = process.argv[2] || "g++";
execFileSync(compiler, ["-std=c++11", "-O2", "-fstack-usage", "-c", path.join(__dirname, "vcu.cpp"),
  "-o", path.join(output, "vcu.o")], { stdio: "inherit" });
const report = fs.readdirSync(output).find(name => name.endsWith(".su"));
const frames = fs.readFileSync(path.join(output, report), "utf8").trim().split("\n")
  .map(line => line.split("\t"))
  .filter(([name]) => name.includes("LidarReceiver"))
  .map(([name, bytes]) => ({ name: name.split(/[\\/]/).pop(), bytes: Number(bytes) }))
  .sort((a, b) => b.bytes - a.bytes);
fs.rmSync(output, { recursive: true });
assert(frames.length > 0);
assert(frames[0].bytes <= limit, `${frames[0].name} uses ${frames[0].bytes} bytes of stack (limit ${limit})`);
console.log(`Largest firmware stack frame: ${frames[0].bytes} bytes (${frames[0].name})`);
