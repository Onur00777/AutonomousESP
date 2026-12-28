// Batch closed-loop simulator: a double precision port of track.js, physics.js and lidar.js around the
// firmware driver. Runs hundreds of tracks in parallel. Build with -DFIRMWARE='"path/ControlPacket.h"'
// to measure another firmware version under identical noise, delay and loss.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#ifndef FIRMWARE
#define FIRMWARE "../firmware/LidarReceiver/ControlPacket.h"
#endif
// The fault injection below edits the map, which the firmware does not offer to the outside.
#define private public
#include FIRMWARE
#undef private

namespace sim {

const double pi = 3.141592653589793;
double clamp(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }

struct Random {
  uint32_t state;
  double operator()() {
    state = state * 1664525u + 1013904223u;
    return state / 4294967296.0;
  }
};

struct Vec { double x, y; };
struct Station { double x, y, heading; };
struct Preset { const char* name; int count; double variation, width, radius; };
const Preset presets[3] = {{"easy", 10, 0.13, 5, 9}, {"medium", 14, 0.31, 4.5, 6}, {"hard", 18, 0.47, 4, 4}};

struct Track {
  std::vector<Station> center;
  std::vector<Vec> cones;
  double length, width;

  static bool valid(const std::vector<Station>& c, const Preset& preset) {
    const int n = int(c.size());
    const double clearance = (preset.width + 2) * (preset.width + 2);
    for (int i = 0; i < n; i++) {
      const Station &p = c[i], &a = c[(i + n - 2) % n], &b = c[(i + 2) % n];
      const double bend = std::atan2(b.y - p.y, b.x - p.x) - std::atan2(p.y - a.y, p.x - a.x);
      if (std::fabs(std::sin(bend / 2)) * 2 > 0.98 / preset.radius) return false;
      for (int j = i + 18; j < std::min(n, n + i - 17); j++) {
        const double dx = p.x - c[j].x, dy = p.y - c[j].y;
        if (dx * dx + dy * dy < clearance) return false;
      }
    }
    return true;
  }

  static Track generate(uint32_t seed, const Preset& preset) {
    Random random = {seed};
    Track track;
    std::vector<Station>& center = track.center;
    for (int attempt = 0;; attempt++) {
      const double major = 46 + random() * 12;
      const double minor = 26 + random() * 8;
      const int n = preset.count;
      std::vector<Vec> points;
      for (int i = 0; i < n; i++) {
        const double angle = i * 2 * pi / n;
        const double scale = 1 + preset.variation * (random() * 2 - 1);
        points.push_back({major * scale * std::sin(angle), minor * scale * std::cos(angle)});
      }
      points[0] = {0, minor};
      points[1] = {17, minor};
      points[n - 1] = {-17, minor};
      const double smooth = std::min(1.0, attempt / 80.0);
      for (int i = 2; i < n - 1; i++) {
        const double angle = i * 2 * pi / n;
        points[i].x += smooth * (52 * std::sin(angle) - points[i].x);
        points[i].y += smooth * (points[0].y * std::cos(angle) - points[i].y);
      }
      std::vector<Vec> samples;
      for (int i = 0; i < n; i++) {
        const Vec &a = points[(i + n - 1) % n], &b = points[i], &c = points[(i + 1) % n], &d = points[(i + 2) % n];
        for (int k = 0; k < 40; k++) {
          const double t = k / 40.0, u = 1 - t;
          const double wa = std::pow(u, 3), wb = 4 - 6 * t * t + 3 * std::pow(t, 3);
          const double wc = 4 - 6 * u * u + 3 * std::pow(u, 3), wd = std::pow(t, 3);
          samples.push_back({(a.x * wa + b.x * wb + c.x * wc + d.x * wd) / 6,
                             (a.y * wa + b.y * wb + c.y * wc + d.y * wd) / 6});
        }
      }
      std::vector<double> distances(1, 0.0);
      for (size_t i = 0; i < samples.size(); i++) {
        const Vec &a = samples[i], &b = samples[(i + 1) % samples.size()];
        distances.push_back(distances[i] + std::hypot(b.x - a.x, b.y - a.y));
      }
      track.length = distances.back();
      const int count = int(std::ceil(track.length / 0.5));
      center.clear();
      size_t segment = 0;
      for (int i = 0; i < count; i++) {
        const double s = track.length * i / count;
        while (distances[segment + 1] < s) segment++;
        const Vec &a = samples[segment], &b = samples[(segment + 1) % samples.size()];
        const double t = (s - distances[segment]) / (distances[segment + 1] - distances[segment]);
        center.push_back({a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), 0});
      }
      if (valid(center, preset)) break;
    }
    track.width = preset.width;
    const int count = int(center.size());
    std::vector<Vec> left, right;
    for (int i = 0; i < count; i++) {
      Station& p = center[i];
      const Station &a = center[(i + count - 1) % count], &b = center[(i + 1) % count];
      p.heading = i == 0 ? 0 : std::atan2(b.y - a.y, b.x - a.x);
      const double dx = std::sin(p.heading) * track.width / 2, dy = -std::cos(p.heading) * track.width / 2;
      left.push_back({p.x + dx, p.y + dy});
      right.push_back({p.x - dx, p.y - dy});
    }
    const int pairs = int(std::floor(track.length / 3.2 + 0.5));
    for (int i = 0; i < pairs; i++) {
      const int index = int(std::floor(double(i) * count / pairs + 0.5));
      track.cones.push_back(left[index]);
      track.cones.push_back(right[index]);
    }
    return track;
  }
};

struct Control { double steering, throttle, brake; };

struct Car {
  double x, y, heading, speed = 0, steering = 0, elapsed = 0;
  bool offTrack = false;
  int laps = 0, nextGate = 1;
};

double distanceToRoad(const Track& track, const Car& car) {
  double nearest = 1e300;
  const size_t n = track.center.size();
  for (size_t i = 0; i < n; i++) {
    const Station &a = track.center[i], &b = track.center[i + 1 < n ? i + 1 : 0];
    const double dx = b.x - a.x, dy = b.y - a.y, px = car.x - a.x, py = car.y - a.y;
    // Segments are about 0.5 m long, so far ones cannot be the nearest.
    if (nearest < 1e9 && px * px + py * py > 2 * nearest + 2) continue;
    const double t = clamp((px * dx + py * dy) / (dx * dx + dy * dy), 0, 1);
    const double ex = px - t * dx, ey = py - t * dy;
    nearest = std::min(nearest, ex * ex + ey * ey);
  }
  return std::sqrt(nearest);
}

void step(const Track& track, Car& car, const Control& input, double dt, double tyreGrip) {
  const double mass = 300, wheelbase = 1.65;
  const double throttle = clamp(input.throttle, 0, 1), brake = clamp(input.brake, 0, 1);
  const double target = clamp(input.steering, -1, 1) * 0.57;
  car.steering += clamp(target - car.steering, -dt * 3.5, dt * 3.5);
  const double v = car.speed;
  const double pressure = 0.5 * 1.225 * v * v;
  const double load = mass * 9.81 + pressure * 2.4;
  const double drag = pressure * 1.1 + 0.015 * load;
  const double grip = tyreGrip * load;
  const double limit = grip / (mass * std::max(v * v, 0.01));
  const double curvature = clamp(std::tan(car.steering) / wheelbase, -limit, limit);
  const double lateral = mass * v * v * curvature;
  const double available = std::sqrt(std::max(0.0, grip * grip - lateral * lateral));
  const double motor = std::min(3300.0, 80000 * 0.92 / std::max(v, 0.1));
  const double force = clamp(throttle * motor - brake * grip, -available, available);
  car.speed = std::max(0.0, v + dt * ((force - drag) / mass - (car.offTrack ? 4 : 0)));
  if (car.speed == 0 && car.elapsed == 0) return;
  car.elapsed += dt;
  const double previousX = car.x, previousY = car.y;
  const double delta = car.speed * curvature * dt;
  car.x += car.speed * dt * std::cos(car.heading + delta / 2);
  car.y += car.speed * dt * std::sin(car.heading + delta / 2);
  car.heading += delta;
  car.offTrack = distanceToRoad(track, car) > track.width / 2;

  const size_t n = track.center.size();
  const Station& gate = track.center[size_t(std::floor(double(car.nextGate) * n / 4 + 0.5)) % n];
  const double dx = std::cos(gate.heading), dy = std::sin(gate.heading);
  const double before = (previousX - gate.x) * dx + (previousY - gate.y) * dy;
  const double after = (car.x - gate.x) * dx + (car.y - gate.y) * dy;
  if (before >= 0 || after < 0) return;
  if (std::fabs((car.y - gate.y) * dx - (car.x - gate.x) * dy) > track.width / 2) return;
  car.nextGate = (car.nextGate + 1) % 4;
  if (car.nextGate == 1) car.laps++;
}

void scan(const Track& track, const Car& car, Random& random, uint16_t (&distances)[360]) {
  const double radius = 0.16, range = 15;
  std::memset(distances, 0, sizeof(distances));
  const double c = std::cos(car.heading), s = std::sin(car.heading);
  for (const Vec& cone : track.cones) {
    const double dx = cone.x - car.x, dy = cone.y - car.y;
    if (dx * dx + dy * dy > 16 * 16) continue;
    const double length = std::hypot(dx, dy);
    if (length > range + radius) continue;
    const double x = c * dx + s * dy, y = c * dy - s * dx;
    const double angle = std::atan2(y, x) * 180 / pi;
    const double span = length <= radius ? 180 : std::asin(radius / length) * 180 / pi;
    for (int degree = int(std::ceil(angle - span)); degree <= std::floor(angle + span); degree++) {
      const int index = (degree + 360) % 360;
      const double rayAngle = index * pi / 180;
      const double rx = std::cos(rayAngle), ry = std::sin(rayAngle);
      const double along = x * rx + y * ry, lateral = x * ry - y * rx;
      const double discriminant = radius * radius - lateral * lateral;
      if (discriminant < 0) continue;
      const double offset = std::sqrt(discriminant);
      const double hit = along - offset >= 0 ? along - offset : along + offset;
      if (hit < 0.1 || hit > range) continue;
      const int mm = int(std::floor(hit * 1000 + 0.5));
      if (!distances[index] || mm < distances[index]) distances[index] = uint16_t(mm);
    }
  }
  for (uint16_t& d : distances) {
    if (!d) continue;
    if (random() < 0.03) {
      d = 0;
      continue;
    }
    double sum = random();
    sum += random();
    sum += random();
    sum += random();
    const double mm = std::floor(d + (sum - 2) * 34.64 + 0.5);
    d = mm >= 100 && mm <= range * 1000 ? uint16_t(mm) : 0;
  }
}

}  // namespace sim

struct Options {
  int first = 1, last = 60, laps = 3;
  double delayMin = 0, delayMax = 0, loss = 0, grip = 1.45, shift = 0, misclose = 0, shiftAfter = 0, ghosts = 0;
  int threads = 0, trace = 0;
  bool levels[3] = {true, true, true};
  bool verbose = false;
  const char* csv = nullptr;
};

struct Lap {
  double time = 0;
  int contacts = 0;
  double clearance = 1e9;
  // Test-only comparison of the map with the true cones, after removing a rigid motion.
  double mapRms = -1, mapLocal = 0, mapWorst = 0, mapMoved = 0, mapTurned = 0;
  int phantoms = 0, landmarks = 0;
};

struct Run {
  int level, track;
  std::vector<Lap> laps;  // Completed laps, then the unfinished one
  int completed = 0;
  bool offTrack = false, stuck = false;
  float grip = 0, factor = 0, lowestFactor = 0;  // Learned by the driver at the end of the run
  int dropped = 0, recoveries = 0;   // Map resets after a closure, pose jumps above 1.5 m
  double droppedAt = 0, maxSteerJump = 0, maxPoseError = 0;
};

// Compare the landmarks with the true cones. The start transform comes from the true and believed poses.
void measureMap(const sim::Track& track, const sim::Car& car, const Driver& driver, Lap& lap) {
  const TrackMap& map = driver.map();
  if (!map.loopClosed) return;
  const Pose2D& pose = driver.motion().pose;
  double yaw = car.heading - pose.yaw;
  double tx = car.x - (std::cos(yaw) * pose.x - std::sin(yaw) * pose.y);
  double ty = car.y - (std::sin(yaw) * pose.x + std::cos(yaw) * pose.y);
  std::vector<double> errors;
  for (int pass = 0; pass < 4; ++pass) {
    errors.clear();
    std::vector<sim::Vec> from, to;
    double fx = 0, fy = 0, gx = 0, gy = 0;
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (int i = 0; i < map.landmarkCount; ++i) {
      const Point p = map.landmarks[i].pos;
      const double x = c * p.x - s * p.y + tx, y = s * p.x + c * p.y + ty;
      double best = 1e9;
      sim::Vec cone = {};
      for (const sim::Vec& v : track.cones) {
        const double d = std::hypot(v.x - x, v.y - y);
        if (d < best) best = d, cone = v;
      }
      errors.push_back(best);
      if (best > 1.2) continue;
      from.push_back({p.x, p.y});
      to.push_back(cone);
      fx += p.x, fy += p.y, gx += cone.x, gy += cone.y;
    }
    if (pass == 3 || from.size() < 10) break;
    const double n = double(from.size());
    fx /= n, fy /= n, gx /= n, gy /= n;
    double dot = 0, cross = 0;
    for (size_t i = 0; i < from.size(); ++i) {
      const double ax = from[i].x - fx, ay = from[i].y - fy, bx = to[i].x - gx, by = to[i].y - gy;
      dot += ax * bx + ay * by;
      cross += ax * by - ay * bx;
    }
    yaw = std::atan2(cross, dot);
    tx = gx - (std::cos(yaw) * fx - std::sin(yaw) * fy);
    ty = gy - (std::sin(yaw) * fx + std::cos(yaw) * fy);
  }
  // Shape error a scan can see: cone positions relative to the cones within 12 m.
  std::vector<sim::Vec> placed, truth;
  for (int i = 0; i < map.landmarkCount; ++i) {
    const Point p = map.landmarks[i].pos;
    const double x = std::cos(yaw) * p.x - std::sin(yaw) * p.y + tx, y = std::sin(yaw) * p.x + std::cos(yaw) * p.y + ty;
    for (const sim::Vec& v : track.cones)
      if (std::hypot(v.x - x, v.y - y) < 1.2) {
        placed.push_back({x, y});
        truth.push_back(v);
        break;
      }
  }
  double local = 0;
  for (size_t i = 0; i < placed.size(); ++i) {
    double ax = 0, ay = 0, bx = 0, by = 0, n = 0, dot = 0, cross = 0;
    for (int pass = 0; pass < 2; ++pass) {
      for (size_t j = 0; j < placed.size(); ++j) {
        if (std::hypot(truth[j].x - truth[i].x, truth[j].y - truth[i].y) > 12) continue;
        if (!pass) {
          ax += placed[j].x, ay += placed[j].y, bx += truth[j].x, by += truth[j].y, ++n;
        } else {
          const double px = placed[j].x - ax, py = placed[j].y - ay, qx = truth[j].x - bx, qy = truth[j].y - by;
          dot += px * qx + py * qy;
          cross += px * qy - py * qx;
        }
      }
      if (!pass) ax /= n, ay /= n, bx /= n, by /= n;
    }
    const double a = std::atan2(cross, dot), px = placed[i].x - ax, py = placed[i].y - ay;
    const double ex = std::cos(a) * px - std::sin(a) * py + bx - truth[i].x;
    const double ey = std::sin(a) * px + std::cos(a) * py + by - truth[i].y;
    local += ex * ex + ey * ey;
  }
  lap.mapLocal = placed.empty() ? 0 : std::sqrt(local / placed.size());
  double sum = 0;
  int n = 0;
  lap.landmarks = map.landmarkCount;
  for (double e : errors) {
    if (e > 1.2) { ++lap.phantoms; continue; }
    sum += e * e, ++n;
    lap.mapWorst = std::max(lap.mapWorst, e);
  }
  lap.mapRms = n ? std::sqrt(sum / n) : -1;
  // Where the map puts the true start: moves only if the whole map drifts.
  const double sx = track.center[0].x - tx, sy = track.center[0].y - ty;
  lap.mapMoved = std::hypot(sx, sy);
  lap.mapTurned = yaw;
}

// A closure that is wrong by one cone pitch spreads that error over the map, like tryCloseLoop would.
void misclose(Driver& driver, double metres) {
  TrackMap& map = driver.trackMap;
  const float dx = float(metres) * cosf(map.nodes[0].yaw), dy = float(metres) * sinf(map.nodes[0].yaw);
  float lapDistance = 0;
  for (int i = 0; i < map.landmarkCount; ++i) lapDistance = fmaxf(lapDistance, map.landmarks[i].firstDist);
  for (int i = 0; i < map.landmarkCount; ++i) {
    const float a = bound((map.landmarks[i].firstDist - 15) / (lapDistance - 15), 0, 1);
    map.landmarks[i].pos.x += a * dx;
    map.landmarks[i].pos.y += a * dy;
  }
  for (int i = 0; i < map.nodeCount; ++i) {
    const float a = bound((map.nodes[i].station - 15) / (map.trackLength - 15), 0, 1);
    map.nodes[i].center.x += a * dx;
    map.nodes[i].center.y += a * dy;
  }
#ifdef OLD_MAP  // Firmware before the map was refined continuously
  map.finalizeCenterline();
  map.computeRacingLine();
  map.computeSpeedProfile();
#else
#ifndef OLD_PLAN
  map.stopPlanning();
#endif
  map.startDraft();
#ifdef OLD_PLAN  // Firmware before the line was planned on the second core
  while (map.stage != TrackMap::ready) map.advanceDraft();
#else
  while (map.plan()) {}
#endif
  map.commitDraft();
  for (int i = 0; i < map.landmarkCount; ++i) map.anchor[i] = map.landmarks[i].pos;
#endif
  driver.odometry.pose.x += dx;
  driver.odometry.pose.y += dy;
}

Run simulate(int level, int seed, const Options& options) {
  Run run;
  run.level = level;
  run.track = seed;
  const sim::Track track = sim::Track::generate(uint32_t(seed) * 7777u, sim::presets[level]);
  std::unique_ptr<Driver> driver(new Driver());
  sim::Car car = {};
  car.x = track.center[0].x;
  car.y = track.center[0].y;
  sim::Random noise = {uint32_t(seed)};
  sim::Random link = {uint32_t(seed) * 40503u + 17u + uint32_t(level)};  // Separate, so the noise matches drive.cjs
  struct Pending { long at, scanned; sim::Control input; };
  std::vector<Pending> pending;
  const sim::Control stop = {0, 0, 1};
  sim::Control active = stop;
  long activeScan = 0, lastArrival = 0;
  std::vector<char> touching(track.cones.size(), 0);
  run.laps.push_back(Lap());
  double lapStart = 0;
  bool wasClosed = false, injected = false;
  Pose2D lastPose = {};
  sim::Car scanned = car;  // True pose at the last scan the driver has seen
  long lastScan = 0, closedAt = 0;
  double lastSteer = 0;
  const long minSteps = std::lround(options.delayMin * 0.12), maxSteps = std::lround(options.delayMax * 0.12);
  LidarScan reading;
  LidarDecoder unused;
  (void)unused;
  for (long i = 0; car.laps < options.laps; i++) {
    sim::scan(track, car, noise, reading.distances);
    if (options.ghosts > 0 && link() * 100 < options.ghosts) {
      const int degree = int(link() * 360) % 360;
      const uint16_t mm = uint16_t(2000 + link() * 10000);
      for (int k = 0; k < 3; ++k) reading.distances[(degree + k) % 360] = mm;
    }
    reading.sequence = uint32_t(i);
    reading.milliseconds = uint32_t(i * 50);
    const long delay = minSteps + long(link() * double(maxSteps - minSteps + 1));
    const bool lost = link() * 100 < options.loss;
    const bool lostScan = link() < 0.5;
    if (!(lost && lostScan)) {
      const Command command = driver->drive(reading);
#if !defined(OLD_PLAN) && !defined(OLD_MAP)
      for (int k = 0; k < 8 && driver->think(); ++k) {}  // As in vcu.cpp
#endif
      if (options.trace == seed) {
        const TrackMap& m = driver->map();
        printf("%ld lap%d s=%.2f v=%.2f est=%.2f tgt=%.2f st=%d thr=%d br=%d closed=%d cones=%d", i, car.laps + 1,
               distanceToRoad(track, car), car.speed, command.speed, command.targetSpeed, command.steering,
               command.throttle, command.brake, m.loopClosed, command.cones & 0x7fff);
#ifdef TRACE_EXTRA
        TRACE_EXTRA(driver);
#endif
        printf("\n");
      }
      const TrackMap& map = driver->map();
      const Pose2D& pose = driver->motion().pose;
      if (wasClosed && !map.loopClosed) {
        ++run.dropped;
        run.droppedAt = car.elapsed;
      } else if (wasClosed && std::hypot(pose.x - lastPose.x, pose.y - lastPose.y) > car.speed * 0.05 * (i - lastScan) + 1.5) {
        ++run.recoveries;
      }
      if (map.loopClosed && wasClosed)
        run.maxSteerJump = std::max(run.maxSteerJump, std::fabs(command.steering * 0.001 - lastSteer));
      lastSteer = command.steering * 0.001;
      if (map.loopClosed && !wasClosed) closedAt = i;
      // A wrong closure needs the finished line. How the run ends depends on where the fault strikes, so it always
      // comes 6 scans after the closure, however fast the line is planned.
      const bool lineDriven = (command.cones & 0x8000) && i - closedAt >= 6;
      if (map.loopClosed && !injected && (lineDriven || options.misclose == 0) && (i - closedAt) * 0.05 >= options.shiftAfter && (options.shift != 0 || options.misclose != 0)) {
        injected = true;
        Pose2D& p = driver->odometry.pose;
        p.x += float(options.shift) * cosf(p.yaw);
        p.y += float(options.shift) * sinf(p.yaw);
        if (options.misclose != 0) misclose(*driver, options.misclose);
      }
      lastPose = pose;
      scanned = car;
      lastScan = i;
      wasClosed = map.loopClosed;
      if (!lost) {
        // Replies share one serial stream, so a fast one cannot overtake a slow one.
        lastArrival = std::max(lastArrival, i * 6 + delay);
        pending.push_back({lastArrival, i * 6,
                           {command.steering / 1000.0, command.throttle / 1000.0, command.brake / 1000.0}});
      }
    }
    for (int k = 0; k < 6; k++) {
      const long now = i * 6 + k;
      while (!pending.empty() && pending.front().at <= now) {
        active = pending.front().input;
        activeScan = pending.front().scanned;
        pending.erase(pending.begin());
      }
      // app.js brakes when the active command answers a scan older than 200 ms.
      sim::step(track, car, now - activeScan > 24 ? stop : active, 1.0 / 120, options.grip);
      Lap& lap = run.laps.back();
      const double c = std::cos(car.heading), s = std::sin(car.heading);
      for (size_t j = 0; j < track.cones.size(); ++j) {
        const double dx = track.cones[j].x - car.x, dy = track.cones[j].y - car.y;
        if (dx * dx + dy * dy > 16) continue;
        const double x = c * dx + s * dy, y = std::fabs(c * dy - s * dx);
        const double ox = std::max(0.0, std::max(-1.1 - x, x - 1.5)), oy = std::max(0.0, y - 0.6);
        const double gap = std::hypot(ox, oy) - 0.16;
        lap.clearance = std::min(lap.clearance, gap);
        if (gap < 0 && !touching[j]) ++lap.contacts;
        touching[j] = gap < 0;
      }
      if (car.offTrack) {
        run.offTrack = true;
        return run;
      }
      if (car.laps > run.completed) {
        run.completed = car.laps;
        lap.time = car.elapsed - lapStart;
        lapStart = car.elapsed;
        measureMap(track, scanned, *driver, lap);
#ifndef OLD_MAP
        const GripLearner& learned = driver->map().learned;
        run.grip = learned.grip();
        run.factor = 0;
        run.lowestFactor = 9;
        for (int q = 0; q < GripLearner::sections; ++q) {
          const float f = learned.section[q].factor;
          run.factor += f / GripLearner::sections;
          run.lowestFactor = std::min(run.lowestFactor, f);
        }
#endif
        if (car.laps < options.laps) run.laps.push_back(Lap());
        else break;
      }
    }
    if (i * 0.05 - lapStart > 90) {
      run.stuck = true;
      return run;
    }
  }
  return run;
}

int main(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const char* value = i + 1 < argc ? argv[i + 1] : "";
    const auto range = [&](double& lo, double& hi) {
      const char* dash = std::strchr(value, '-');
      lo = std::atof(value);
      hi = dash ? std::atof(dash + 1) : lo;
    };
    if (arg == "--verbose") { options.verbose = true; continue; }
    if (arg == "--tracks") {
      double lo, hi;
      range(lo, hi);
      options.first = int(lo), options.last = int(hi);
    } else if (arg == "--laps") options.laps = std::atoi(value);
    else if (arg == "--delay") range(options.delayMin, options.delayMax);
    else if (arg == "--loss") options.loss = std::atof(value);
    else if (arg == "--grip") options.grip = std::atof(value);
    else if (arg == "--shift") options.shift = std::atof(value);
    else if (arg == "--shift-after") options.shiftAfter = std::atof(value);
    else if (arg == "--ghosts") options.ghosts = std::atof(value);
    else if (arg == "--misclose") options.misclose = std::atof(value);
    else if (arg == "--threads") options.threads = std::atoi(value);
    else if (arg == "--csv") options.csv = value;
    else if (arg == "--trace") options.trace = std::atoi(value), options.first = options.last = options.trace;
    else if (arg == "--level") {
      for (int l = 0; l < 3; ++l) options.levels[l] = std::strcmp(value, sim::presets[l].name) == 0;
    } else {
      std::fprintf(stderr, "Unknown option %s\n"
        "--tracks 1-300 --laps 8 --delay 25-42 (ms) --loss 1 (%%) --grip 1.45 --level easy|medium|hard\n"
        "--shift 3.2 (pose error against the map, m) --shift-after 0 (seconds from closure)\n"
        "--misclose 3.2 (map closed wrong, m) --ghosts 5 (%% of scans with one false cone)\n"
        "--csv file --threads n --trace track --verbose\n", arg.c_str());
      return 2;
    }
    ++i;
  }
  std::vector<Run> runs;
  for (int l = 0; l < 3; ++l)
    for (int t = options.first; options.levels[l] && t <= options.last; ++t) {
      Run r;
      r.level = l, r.track = t;
      runs.push_back(r);
    }
  std::atomic<size_t> next(0);
  int threads = options.threads ? options.threads : std::max(1, int(std::thread::hardware_concurrency()) - 2);
  if (options.trace) threads = 1;
  std::vector<std::thread> pool;
  for (int t = 0; t < threads; ++t)
    pool.emplace_back([&]() {
      for (size_t i; (i = next++) < runs.size();) runs[i] = simulate(runs[i].level, runs[i].track, options);
    });
  for (std::thread& t : pool) t.join();

  FILE* csv = options.csv ? std::fopen(options.csv, "w") : nullptr;
  if (csv) std::fprintf(csv, "level,track,lap,time,contacts,clearance,mapRms,mapWorst,mapMoved,phantoms,result\n");
  int failures = 0;
  for (int l = 0; l < 3; ++l) {
    if (!options.levels[l]) continue;
    int off = 0, stuck = 0, offLate = 0, total = 0, dropped = 0, recovered = 0, contacts1 = 0, contacts = 0, touched = 0;
    double clearance1 = 1e9, clearance = 1e9, jump = 0;
    std::vector<double> time(options.laps), rms(options.laps), local(options.laps), moved(options.laps), worst(options.laps);
    std::vector<int> finished(options.laps), mapped(options.laps), phantoms(options.laps);
    std::string failed;
    for (const Run& r : runs) {
      if (r.level != l) continue;
      ++total;
      const bool ok = !r.offTrack && !r.stuck;
      if (!ok) {
        ++failures;
        failed += (failed.empty() ? "" : ", ") + std::to_string(r.track) + (r.offTrack ? " off lap " : " stuck lap ") +
                  std::to_string(r.completed + 1);
      }
      off += r.offTrack, stuck += r.stuck;
      offLate += r.offTrack && r.completed >= 1;
      dropped += r.dropped, recovered += r.recoveries;
      jump = std::max(jump, r.maxSteerJump);
      bool any = false;
      for (size_t k = 0; k < r.laps.size(); ++k) {
        const Lap& lap = r.laps[k];
        (k ? contacts : contacts1) += lap.contacts;
        double& gap = k ? clearance : clearance1;
        gap = std::min(gap, lap.clearance);
        any = any || lap.contacts;
        if (csv) std::fprintf(csv, "%s,%d,%d,%.4f,%d,%.3f,%.4f,%.4f,%.4f,%d,%s\n", sim::presets[l].name, r.track, int(k) + 1,
                              lap.time, lap.contacts, lap.clearance, lap.mapRms, lap.mapWorst, lap.mapMoved, lap.phantoms,
                              int(k) < r.completed ? "ok" : (r.offTrack ? "off" : "stuck"));
        // Average over runs that finished, so every lap column covers the same tracks.
        if (ok && int(k) < r.completed) {
          time[k] += lap.time, ++finished[k];
          if (lap.mapRms >= 0) {
            rms[k] += lap.mapRms, local[k] += lap.mapLocal, moved[k] += lap.mapMoved, ++mapped[k];
            worst[k] = std::max(worst[k], lap.mapWorst);
            phantoms[k] += lap.phantoms;
          }
        }
        if (options.verbose && int(k) < r.completed)
          std::printf("  %s %d lap%d %.4f gap %.2f map %.3f\n", sim::presets[l].name, r.track, int(k) + 1, lap.time,
                      lap.clearance, lap.mapRms);
      }
      touched += any;
      if (options.verbose && (r.dropped || r.recoveries))
        std::printf("  %s %d map dropped %d (t=%.1f) recovered %d\n", sim::presets[l].name, r.track, r.dropped, r.droppedAt,
                    r.recoveries);
    }
    std::printf("%-6s %d runs | off %d (lap 2+: %d) stuck %d | contacts lap 1: %d, lap 2+: %d (%d runs) | min gap lap 1: %.2f, lap 2+: %.2f m\n",
                sim::presets[l].name, total, off, offLate, stuck, contacts1, contacts, touched, clearance1, clearance);
    std::printf("       lap time ");
    for (int k = 0; k < options.laps; ++k) std::printf(" %.3f", finished[k] ? time[k] / finished[k] : 0.0);
    std::printf("\n       map rms m ");
    for (int k = 0; k < options.laps; ++k) std::printf(" %.3f", mapped[k] ? rms[k] / mapped[k] : 0.0);
    std::printf("\n       map local ");
    for (int k = 0; k < options.laps; ++k) std::printf(" %.3f", mapped[k] ? local[k] / mapped[k] : 0.0);
    std::printf("\n       map worst ");
    for (int k = 0; k < options.laps; ++k) std::printf(" %.2f", worst[k]);
    std::printf("\n       map moved ");
    for (int k = 0; k < options.laps; ++k) std::printf(" %.3f", mapped[k] ? moved[k] / mapped[k] : 0.0);
    std::printf("\n       phantoms  ");
    for (int k = 0; k < options.laps; ++k) std::printf(" %d", phantoms[k]);
    std::printf("\n       map dropped %d, pose recovered %d, largest steering step %.2f\n", dropped, recovered, jump);
    double grip = 0, factor = 0, least = 9, leastGrip = 9;
    int n = 0;
    for (const Run& r : runs) {
      if (r.level != l || r.offTrack || r.stuck) continue;
      ++n, grip += r.grip, factor += r.factor, least = std::min<double>(least, r.lowestFactor);
      leastGrip = std::min<double>(leastGrip, r.grip);
    }
    std::printf("       learned grip %.3f (least %.2f), section factor %.3f (least %.2f)\n", grip / std::max(1, n), leastGrip,
                factor / std::max(1, n), least);
    if (!failed.empty()) std::printf("       failed: %s\n", failed.c_str());
  }
  if (csv) std::fclose(csv);
  return failures ? 1 : 0;
}
