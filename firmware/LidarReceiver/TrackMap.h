#pragma once

#include <atomic>
#include <stdint.h>
#include <string.h>
#include "Corridor.h"
#include "Grip.h"
#include "Odometry.h"

class TrackMap {
 public:
  static constexpr int maxLandmarks = 320;
  static constexpr int maxNodes = 256;

  struct Landmark {
    Point pos;
    float weight;
    float firstDist;
    int16_t sideScore;  // Negative = left, positive = right
    uint16_t obs;
    int8_t missed;  // Scans in a row that should have shown it and did not
    int8_t side() const { return sideScore < 0 ? -1 : (sideScore > 0 ? 1 : 0); }
  };

  struct TrackNode {
    Point center;
    Point racing;
    float yaw;
    float halfWidth;
    float station;
    float curvature;
    float speed;
    float distAtRecord;
  };

  Landmark landmarks[maxLandmarks] = {};
  int landmarkCount = 0;

  TrackNode nodes[maxNodes] = {};
  int nodeCount = 0;
  float trackLength = 0;
  bool loopClosed = false;
  GripLearner learned;

  // One slice of a new racing line. Returns false when there is nothing to do. On the board another task calls
  // this on the other core while the car drives: it touches only the draft, its own copies and scratch buffers.
  bool plan() {
    planning = true;  // Before the look at the state, see stopPlanning()
    const bool work = state == requested;
    if (work && advanceDraft()) {
      int expected = requested;
      state.compare_exchange_strong(expected, ready);
    }
    planning = false;
    return work;
  }

  // Drop an unfinished line and wait until no slice is running, a few milliseconds at most.
  void stopPlanning() {
    state = idle;
    while (planning) {}
  }

  void reset() {
    stopPlanning();
    landmarkCount = 0;
    nodeCount = 0;
    trackLength = 0;
    lastNodeDist = -10.0f;
    poorScans = 0;
    loopClosed = lineReady = false;
    candidateCount = 0;
    scanCount = 0;
    lastStation = 0;
    planIn = raiseIn = shapeCount = 0;
    lapGrip = GripLearner::nominal();
    dice = 1;
    blend = 0;
    misfit = shiftEvidence[0] = shiftEvidence[1] = 0;
    lapMisfit = 0;
    jumps = 0;
    justJumped = false;
    learned.reset();
    mapLost = false;
  }

  Point localToWorld(const Pose2D& pose, Point local) const {
    const float c = cosf(pose.yaw), s = sinf(pose.yaw);
    return {pose.x + c * local.x - s * local.y, pose.y + s * local.x + c * local.y};
  }

  Point worldToLocal(const Pose2D& pose, Point world) const {
    const Point d = difference(world, {pose.x, pose.y});
    const float c = cosf(pose.yaw), s = sinf(pose.yaw);
    return {c * d.x + s * d.y, c * d.y - s * d.x};
  }

  // Project vehicle onto the global racing line and populate a 23 m local lookahead corridor.
  bool extractCorridor(const Pose2D& pose, float currentSpeed, Corridor& out) const {
    if (!lineReady || nodeCount < 16 || trackLength < 40.0f) return false;
    int bestSeg = -1;
    float bestDist2 = 1e9f, bestT = 0;
    for (int i = 0; i < nodeCount; ++i) {
      if (cosf(angleDelta(nodes[i].yaw, pose.yaw)) < -0.15f) continue;
      const int next = (i + 1) % nodeCount;
      const Point a = nodes[i].racing, b = nodes[next].racing;
      const Point d = difference(b, a), v = difference({pose.x, pose.y}, a);
      const float len2 = fmaxf(0.01f, d.x * d.x + d.y * d.y);
      const float t = bound((d.x * v.x + d.y * v.y) / len2, 0.0f, 1.0f);
      const float dx = v.x - d.x * t, dy = v.y - d.y * t;
      const float d2 = dx * dx + dy * dy;
      if (d2 < bestDist2) {
        bestDist2 = d2;
        bestSeg = i;
        bestT = t;
      }
    }
    if (bestSeg < 0 || bestDist2 > 4.2f * 4.2f) return false;

    const int nextSeg = (bestSeg + 1) % nodeCount;
    const float segLen = length(difference(nodes[nextSeg].racing, nodes[bestSeg].racing));
    const float s0 = nodes[bestSeg].station + bestT * segLen;

    static constexpr float steps[Corridor::capacity] = {2.4f, 5.2f, 8.3f, 11.6f, 15.2f, 19.0f, 23.0f};
    out.count = Corridor::capacity;
    for (int g = 0; g < Corridor::capacity; ++g) {
      const TrackNode sample = sampleStation(s0 + steps[g]);
      const Point localCenter = worldToLocal(pose, sample.center);
      const Point localLine = worldToLocal(pose, sample.racing);
      const float localYaw = angleDelta(sample.yaw, pose.yaw);
      out.gates[g] = {localCenter, localLine, {}, {}, localYaw,
                      sample.halfWidth * 2.0f, steps[g], sample.curvature, sample.speed, 0};
    }

    const float vHere = sampleStation(s0).speed;
    const float preview = bound(0.14f * currentSpeed, 0.9f, 4.6f);
    const float vMid = sampleStation(s0 + 0.5f * preview).speed;
    const float vBrake = fminf(vMid, sampleStation(s0 + preview).speed);
    const float vAccel = sampleStation(s0 + 2.2f).speed;
    out.speed = (vBrake < vHere - 0.12f) ? vBrake : fmaxf(vHere, vAccel);
    return true;
  }

  // Tracking reference at a pose: signed errors to the racing line plus curvature and speed ahead.
  struct Reference {
    float lateral, heading, curvature, speed, accel;
  };

  // Also swaps in a refreshed line, on a straight, and fades out the difference to the old one.
  bool reference(const Pose2D& pose, float speed, Reference& out) {
    if (!lineReady || nodeCount < 16) return false;
    float station = 0;
    bool valid = project(pose, speed, out, station);
    if (state == ready && valid && blend <= 0 && ((fabsf(out.curvature) < 0.02f && fabsf(out.lateral) < 0.5f) || ++waited > 60)) {
      const Reference old = out;
      commitDraft();
      planIn = replanAfter;
      valid = project(pose, speed, out, station);
      offset = {old.lateral - out.lateral, angleDelta(old.heading, out.heading), old.curvature - out.curvature,
                old.speed - out.speed, old.accel - out.accel};
      blend = valid ? 1.0f : 0.0f;
    }
    exact = out;
    if (blend > 0) {
      out.lateral += blend * offset.lateral;
      out.heading += blend * offset.heading;
      out.curvature += blend * offset.curvature;
      out.speed += blend * offset.speed;
      out.accel += blend * offset.accel;
      blend -= 1.0f / 20;
    }
    if (valid) {
      // A new lap starts when the car passes station 0.
      if (lastStation > 0.75f * trackLength && station < 0.25f * trackLength) {
        lapMisfit = 0;
        learned.finishLap();
        raiseIn = learnFirst;
      }
      lastStation = station;
    }
    // The profile was computed for an older grip estimate. Slow down at once if the grip has dropped.
    const float drop = fminf(1, learned.grip() / profileGrip);
    out.speed *= sqrtf(drop);
    out.accel *= drop;
    return valid;
  }

  // The last reference without the fading after a new line. A controller that looks ahead plans that move itself, and
  // would be misled by errors that are not there.
  const Reference& exactReference() const { return exact; }

  // The line this far ahead of the last reference.
  TrackNode lineAhead(float metres) const { return sampleStation(lastStation + metres); }

  // Way along the lap from the last reference to its start.
  float toStart() const { return trackLength - lastStation; }

  // Position of the last reference along the lap, 0 to 1.
  float progress() const { return lastStation / trackLength; }

  // True when the scans have stopped agreeing with the map and no shifted pose explains them.
  bool lost() const { return loopClosed && mapLost; }

  // The last scan moved the pose by a whole cone pitch.
  bool jumped() const { return justJumped; }

  // How strongly the scans suggest that the pose is one cone pitch off, 0 to 1.
  float doubt() const { return loopClosed ? bound(fmaxf(misfit, fmaxf(shiftEvidence[0], shiftEvidence[1])), 0, 1) : 0; }

 private:
  bool project(const Pose2D& pose, float speed, Reference& out, float& station) const {
    int seg = -1;
    float best = 1e9f, along = 0;
    for (int i = 0; i < nodeCount; ++i) {
      const Point a = nodes[i].racing, b = nodes[(i + 1) % nodeCount].racing;
      const float vx = pose.x - a.x, vy = pose.y - a.y;
      if (vx * vx + vy * vy > 25.0f) continue;
      const Point d = difference(b, a);
      const float t = bound((d.x * vx + d.y * vy) / fmaxf(0.01f, d.x * d.x + d.y * d.y), 0.0f, 1.0f);
      const float dx = vx - t * d.x, dy = vy - t * d.y;
      if (dx * dx + dy * dy < best && fabsf(angleDelta(nodes[i].yaw, pose.yaw)) < 1.2f) {
        best = dx * dx + dy * dy;
        seg = i;
        along = t;
      }
    }
    if (seg < 0) return false;
    const Point a = nodes[seg].racing, d = difference(nodes[(seg + 1) % nodeCount].racing, a);
    const float chord = fmaxf(0.1f, length(d));
    const float s = nodes[seg].station + along * chord;
    station = s;
    const TrackNode here = sampleStation(s);
    // The line bulges away from its chord by the arc sagitta, about 0.1 m in the tightest corners.
    out.lateral = ((pose.y - a.y) * d.x - (pose.x - a.x) * d.y) / chord +
                  0.5f * here.curvature * along * (1 - along) * chord * chord;
    out.heading = angleDelta(pose.yaw, here.yaw);
    out.curvature = sampleStation(s + (0.03f + Vehicle::profile().yawTime) * speed).curvature;
    const float ds = fmaxf(0.6f, 0.08f * speed);
    const float v1 = sampleStation(s + ds).speed;
    out.speed = here.speed;
    out.accel = (v1 * v1 - here.speed * here.speed) / (2 * ds);
    return fabsf(out.lateral) < 1.5f && fabsf(out.heading) < 0.6f;
  }

 public:
  // Until the loop closes, landmarks stand in the order of their firstDist. These bound a search without
  // changing its result: the first landmark seen at most this far back, and the end of the start zone.
  int firstWithin(float travelled, float back) const {
    int first = landmarkCount;
    while (first > 0 && travelled - landmarks[first - 1].firstDist <= back) --first;
    return first;
  }

  int startZoneEnd() const {
    int end = 0;
    while (end < landmarkCount && landmarks[end].firstDist <= 32.0f) ++end;
    return end;
  }

  // Refine vehicle global pose against mapped cone landmarks and propagate known Left/Right sides.
  void localize(Pose2D& pose, float travelled, const Point* cones, int8_t* sides, int detectedCount) {
    if (landmarkCount < 4 || detectedCount < 4) return;
    if (loopClosed) {
      localizeClosed(pose, cones, sides, detectedCount);
      return;
    }
    {
      // Before loop closure, only anchor to recently mapped landmarks so start/end drift cannot conflict.
      const float gate = 0.58f;
      const int first = firstWithin(travelled, 42.0f);
      int matchLm[Odometry::maxCones];
      bool lmUsed[maxLandmarks] = {};
      Point sumLocal = {}, sumWorld = {};
      float weightSum = 0;
      int matches = 0;

      for (int i = 0; i < detectedCount; ++i) {
        matchLm[i] = -1;
        const Point p = cones[i];
        const float r2 = p.x * p.x + p.y * p.y;
        if (r2 > 14.2f * 14.2f) continue;
        const Point worldPred = localToWorld(pose, p);
        float bestDist = gate;
        int best = -1;
        for (int j = first; j < landmarkCount; ++j) {
          const Landmark& lm = landmarks[j];
          if (lmUsed[j] || lm.obs < 2) continue;
          const int8_t lmSide = lm.side();
          if (sides[i] && lmSide && sides[i] != lmSide) continue;
          const float d = length(difference(worldPred, lm.pos));
          if (d < bestDist) {
            bestDist = d;
            best = j;
          }
        }
        if (best < 0) continue;
        lmUsed[best] = true;
        matchLm[i] = best;
        const int8_t lmSide = landmarks[best].side();
        if (lmSide && abs(landmarks[best].sideScore) >= 2) sides[i] = lmSide;
        const float w = 1.0f / (1.0f + 0.07f * r2);
        sumLocal.x += w * p.x;
        sumLocal.y += w * p.y;
        sumWorld.x += w * landmarks[best].pos.x;
        sumWorld.y += w * landmarks[best].pos.y;
        weightSum += w;
        ++matches;
      }

      if (matches < 4 || weightSum < 1e-4f) return;
      const Point meanLocal = {sumLocal.x / weightSum, sumLocal.y / weightSum};
      const Point meanWorld = {sumWorld.x / weightSum, sumWorld.y / weightSum};
      float dot = 0, cross = 0;
      for (int i = 0; i < detectedCount; ++i) {
        const int j = matchLm[i];
        if (j < 0) continue;
        const Point p = cones[i], q = landmarks[j].pos;
        const float w = 1.0f / (1.0f + 0.07f * (p.x * p.x + p.y * p.y));
        const float lx = p.x - meanLocal.x, ly = p.y - meanLocal.y;
        const float wx = q.x - meanWorld.x, wy = q.y - meanWorld.y;
        dot += w * (lx * wx + ly * wy);
        cross += w * (lx * wy - ly * wx);
      }
      const float targetYaw = atan2f(cross, dot);
      const float cy = cosf(targetYaw), sy = sinf(targetYaw);
      const Point targetPos = {meanWorld.x - (cy * meanLocal.x - sy * meanLocal.y),
                               meanWorld.y - (sy * meanLocal.x + cy * meanLocal.y)};
      const float gain = 0.45f, maxShift = 0.25f;
      pose.yaw = angleDelta(pose.yaw + gain * bound(angleDelta(targetYaw, pose.yaw), -0.18f, 0.18f), 0.0f);
      pose.x += gain * bound(targetPos.x - pose.x, -maxShift, maxShift);
      pose.y += gain * bound(targetPos.y - pose.y, -maxShift, maxShift);
    }
  }

  // Update landmark map, record Lap-1 breadcrumbs, and detect Loop Closure on return to start.
  void update(Pose2D& pose, float travelled, const Point* cones, const int8_t* sides,
              int detectedCount, const Corridor& corridor) {
    if (loopClosed) {
      // First line after closure. Until plan() has finished it, the car keeps driving the visible corridor.
      if (!lineReady && state == ready) {
        commitDraft();
        lineReady = true;
        // The recorded path was rough. A second pass centers better. From then on plans follow each other.
        planIn = raiseIn = learnFirst;
        shapeCount = 0;
      } else if (raiseIn > 0 && --raiseIn == 0) {
        lapGrip = learned.grip();
      } else if (planIn > 0 && --planIn == 0) {
        if (state == idle) startDraft();
        else planIn = 1;
      }
      return;
    }

    // Check for loop closure before inserting duplicate start-zone landmarks.
    if (travelled > 120.0f && nodeCount >= 35 && hypotf(pose.x, pose.y) < 18.0f && fabsf(pose.yaw) < 1.15f) {
      if (tryCloseLoop(pose, travelled, cones, sides, detectedCount)) return;
    }

    // Stop growing raw Lap-1 buffers if closure was delayed past one full lap.
    if (nodeCount >= maxNodes - 2 || landmarkCount >= maxLandmarks - 4) return;

    // Fuse current detected cones into global landmark table.
    const int first = firstWithin(travelled, 55.0f);
    for (int i = 0; i < detectedCount; ++i) {
      const Point p = cones[i];
      const float r2 = p.x * p.x + p.y * p.y;
      if (p.x < -1.0f || r2 > 14.0f * 14.0f) continue;
      const Point world = localToWorld(pose, p);
      const float obsWeight = 1.0f / (1.0f + 0.08f * r2);

      float nearest = 0.95f;
      int best = -1;
      for (int j = first; j < landmarkCount; ++j) {
        const float d = length(difference(world, landmarks[j].pos));
        if (d < nearest) {
          nearest = d;
          best = j;
        }
      }
      if (best >= 0) {
        Landmark& lm = landmarks[best];
        const float newWeight = fminf(40.0f, lm.weight + obsWeight);
        const float alpha = obsWeight / newWeight;
        lm.pos.x += alpha * (world.x - lm.pos.x);
        lm.pos.y += alpha * (world.y - lm.pos.y);
        lm.weight = newWeight;
        if (lm.obs < 60000) ++lm.obs;
        if (sides[i]) lm.sideScore = bound(lm.sideScore + sides[i], -30, 30);
      } else if (landmarkCount < maxLandmarks) {
        landmarks[landmarkCount++] = {world, obsWeight, travelled, int16_t(sides[i] * 2), 1, 0};
      }
    }

    // Also reinforce side labels directly from verified corridor gate posts.
    for (int g = 0; g < corridor.count; ++g) {
      reinforceSide(localToWorld(pose, corridor.gates[g].leftCone), travelled, -2);
      reinforceSide(localToWorld(pose, corridor.gates[g].rightCone), travelled, 2);
    }

    // Record ordered track nodes roughly every 1.9 m during Lap 1.
    if (corridor.count >= 2 && nodeCount < maxNodes &&
        (nodeCount == 0 || (travelled - lastNodeDist >= 1.9f &&
         length(difference({pose.x, pose.y}, nodes[nodeCount - 1].center)) >= 1.4f))) {
      TrackNode node = {};
      node.center = {pose.x, pose.y};
      node.racing = node.center;
      node.yaw = pose.yaw;
      node.halfWidth = corridor.observedWidth * 0.5f;
      node.distAtRecord = travelled;
      nodes[nodeCount++] = node;
      lastNodeDist = travelled;
    }
  }

 private:
  static constexpr int maxCandidates = 16;
  // Who owns the draft: the driver when idle or ready, plan() when requested.
  enum { idle, requested, ready };
  std::atomic<int> state{idle};
  std::atomic<bool> planning{false};

  // What plan() works with. The refreshed line is built in draft[] while nodes[] is driven.
  struct Post {
    Point pos;
    int8_t side;
  };
  Post posts[maxLandmarks];
  int postCount = 0;
  GripLearner known;
  TrackNode draft[maxNodes];
  int draftCount = 0;
  float draftLength = 0;
  int stage = 0, cursor = 0, waited = 0;
  // A line is planned within a few scans, with the grip known at its start. So wait for the first corners of the
  // lap: a profile made before them drove too fast on a slippery track.
  static constexpr int learnFirst = 25;  // Scans
  static constexpr int replanAfter = 25;  // From one line to the start of the next
  int planIn = 0;
  // Plans follow a falling grip at once, but a rising one only once per lap. The estimate creeps up while the tyres
  // hold, and a line that keeps chasing it makes them slide.
  int raiseIn = 0;
  float lapGrip = GripLearner::nominal();
  float lastStation = 0;
  Reference offset = {}, exact = {};
  float blend = 0;
  float profileGrip = GripLearner::nominal(), draftGrip = GripLearner::nominal(), planGrip = GripLearner::nominal();

  Point anchor[maxLandmarks];  // Landmark positions at closure: refinement may not move far from them
  int16_t nearby[maxLandmarks];
  int nearbyCount = 0;
  int16_t matched[Odometry::maxCones];

  // A cone the map does not know. It is added only after being seen on two separate passes.
  struct Candidate {
    Point pos;
    uint16_t obs, passes;
    uint32_t lastSeen;
  };
  Candidate candidates[maxCandidates];
  int candidateCount = 0;
  uint32_t scanCount = 0;

  float misfit = 0, shiftEvidence[2] = {};
  // Mismatch collected over one lap, and pose jumps since closure. A map that was closed wrong fits
  // almost everywhere, but fails at its seam on every lap.
  float lapMisfit = 0;
  int jumps = 0;
  bool justJumped = false;
  bool mapLost = false;

  // The tasks have small stacks, see Tasks.h. Keep every
  // node-sized work buffer here: a 10 KB local array overflowed the stack and rebooted the board.
  TrackNode scratchNodes[maxNodes];
  Point scratchPoints[maxNodes];
  float scratchOffset[maxNodes], scratchBound[maxNodes], scratchGrip[maxNodes], stretch[maxNodes];

  // Search for the fastest line: offsets from the center, kept from one plan to the next.
  static constexpr int widest = 16;
  float shape[maxNodes], undo[2 * widest + 1];
  int shapeCount = 0;
  float bestCost = 0, push = 0;
  int pushAt = 0, pushWidth = 0;
  uint32_t dice = 1;

  float lastNodeDist = -10.0f;
  int poorScans = 0;
  bool lineReady = false;  // The first line has been built after closure

  struct Fit {
    int matches, eligible;
    float rms;
    Pose2D pose;
  };

  // Landmarks that a scan taken near this pose can contain. Every later search only visits these.
  void collectNearby(const Pose2D& pose) {
    nearbyCount = 0;
    for (int j = 0; j < landmarkCount; ++j) {
      const float dx = landmarks[j].pos.x - pose.x, dy = landmarks[j].pos.y - pose.y;
      if (landmarks[j].obs >= 2 && dx * dx + dy * dy < 20.0f * 20.0f) nearby[nearbyCount++] = int16_t(j);
    }
  }

  // Match the scan to the nearby landmarks and compute the pose that fits those matches best.
  bool fitScan(const Pose2D& at, const Point* cones, const int8_t* sides, int count, float gate, Fit& fit) {
    bool used[maxLandmarks] = {};
    Point sumLocal = {}, sumWorld = {};
    float weightSum = 0;
    fit = {0, 0, 10.0f, at};
    const float c = cosf(at.yaw), s = sinf(at.yaw);
    for (int i = 0; i < count; ++i) {
      matched[i] = -1;
      const Point p = cones[i];
      const float r2 = p.x * p.x + p.y * p.y;
      if (r2 > 14.2f * 14.2f) continue;
      ++fit.eligible;
      const Point world = {at.x + c * p.x - s * p.y, at.y + s * p.x + c * p.y};
      float nearest = gate * gate;
      int best = -1;
      for (int n = 0; n < nearbyCount; ++n) {
        const int j = nearby[n];
        if (used[j]) continue;
        const int8_t side = landmarks[j].side();
        if (sides[i] && side && sides[i] != side) continue;
        const Point d = difference(world, landmarks[j].pos);
        const float d2 = d.x * d.x + d.y * d.y;
        if (d2 < nearest) {
          nearest = d2;
          best = j;
        }
      }
      if (best < 0) continue;
      used[best] = true;
      matched[i] = int16_t(best);
      const float w = 1.0f / (1.0f + 0.07f * r2);
      sumLocal = {sumLocal.x + w * p.x, sumLocal.y + w * p.y};
      sumWorld = {sumWorld.x + w * landmarks[best].pos.x, sumWorld.y + w * landmarks[best].pos.y};
      weightSum += w;
      ++fit.matches;
    }
    if (fit.matches < 4) return false;
    const Point meanLocal = {sumLocal.x / weightSum, sumLocal.y / weightSum};
    const Point meanWorld = {sumWorld.x / weightSum, sumWorld.y / weightSum};
    float dot = 0, cross = 0, spread = 0;
    for (int i = 0; i < count; ++i) {
      if (matched[i] < 0) continue;
      const Point p = cones[i], l = difference(p, meanLocal), q = difference(landmarks[matched[i]].pos, meanWorld);
      const float w = 1.0f / (1.0f + 0.07f * (p.x * p.x + p.y * p.y));
      dot += w * (l.x * q.x + l.y * q.y);
      cross += w * (l.x * q.y - l.y * q.x);
      spread += w * (l.x * l.x + l.y * l.y + q.x * q.x + q.y * q.y);
    }
    fit.pose.yaw = atan2f(cross, dot);
    const float cy = cosf(fit.pose.yaw), sy = sinf(fit.pose.yaw);
    fit.pose.x = meanWorld.x - (cy * meanLocal.x - sy * meanLocal.y);
    fit.pose.y = meanWorld.y - (sy * meanLocal.x + cy * meanLocal.y);
    fit.rms = sqrtf(fmaxf(0, spread - 2 * hypotf(dot, cross)) / weightSum);
    return true;
  }

  void localizeClosed(Pose2D& pose, const Point* cones, int8_t* sides, int count) {
    ++scanCount;
    collectNearby(pose);
    const Pose2D before = pose;
    Fit fit;
    bool fitted = true;
    for (int iter = 0; iter < 2 && fitted; ++iter) {
      fitted = fitScan(pose, cones, sides, count, iter ? 0.52f : 0.85f, fit);
      for (int i = 0; i < count; ++i) {
        if (matched[i] >= 0 && abs(landmarks[matched[i]].sideScore) >= 2) sides[i] = landmarks[matched[i]].side();
      }
      if (iter) poorScans = fit.matches * 4 < fit.eligible * 3 ? poorScans + 1 : 0;
      if (!fitted) break;
      const float gain = fit.matches >= 6 ? 0.75f : 0.55f;
      pose.yaw = angleDelta(pose.yaw + gain * bound(angleDelta(fit.pose.yaw, pose.yaw), -0.18f, 0.18f), 0.0f);
      pose.x += gain * bound(fit.pose.x - pose.x, -0.65f, 0.65f);
      pose.y += gain * bound(fit.pose.y - pose.y, -0.65f, 0.65f);
    }
    justJumped = lineReady && checkShift(pose, cones, sides, count);
    if (justJumped) return;
    const float moved = hypotf(pose.x - before.x, pose.y - before.y);
    if (fitted && doubt() < 0.1f && moved < 0.25f && fabsf(angleDelta(pose.yaw, before.yaw)) < 0.04f)
      refine(pose, cones, sides, count);
  }

  // Share of the scan that has no landmark where this pose puts it, with small errors counted partly.
  // With ignoreFallen, cones that lie clearly beside the lane do not count: they have been knocked over.
  float mismatch(const Pose2D& at, const Point* cones, int count, bool ignoreFallen = false) const {
    const float c = cosf(at.yaw), s = sinf(at.yaw);
    float sum = 0;
    int counted = 0;
    for (int i = 0; i < count; ++i) {
      const Point p = cones[i];
      if (p.x * p.x + p.y * p.y > 14.2f * 14.2f) continue;
      const Point world = {at.x + c * p.x - s * p.y, at.y + s * p.x + c * p.y};
      float nearest = 0.36f;
      for (int n = 0; n < nearbyCount; ++n) {
        const Point d = difference(world, landmarks[nearby[n]].pos);
        nearest = fminf(nearest, d.x * d.x + d.y * d.y);
      }
      if (ignoreFallen && nearest >= 0.36f && besideLane(world)) continue;
      sum += nearest;
      ++counted;
    }
    return counted >= 5 ? sum / (0.36f * counted) : -1.0f;
  }

  bool besideLane(Point world) const {
    float best = 1e9f, lateral = 0, half = 0;
    for (int i = 0; i < nodeCount; ++i) {
      const Point d = difference(world, nodes[i].center);
      const float d2 = d.x * d.x + d.y * d.y;
      if (d2 >= best) continue;
      best = d2;
      lateral = fabsf(d.y * cosf(nodes[i].yaw) - d.x * sinf(nodes[i].yaw));
      half = nodes[i].halfWidth;
    }
    return lateral > half + 0.8f;
  }

  // Cones repeat every ~3.2 m, so a pose that is one pitch off fits on straights and hides there.
  // Compare each scan with both neighbours and collect the evidence. Returns true after a pose jump.
  bool checkShift(Pose2D& pose, const Point* cones, const int8_t* sides, int count) {
    const float cost = mismatch(pose, cones, count);
    if (cost < 0) return false;
    const float standing = cost > 0.1f ? fmaxf(0, mismatch(pose, cones, count, true)) : cost;
    misfit = fmaxf(0, misfit + bound(standing - 0.35f, -0.2f, 0.2f));
    lapMisfit += fmaxf(0, standing - 0.12f);
    // Evidence for a neighbour needs a scan that fits badly here, so skip the search otherwise.
    const bool search = cost > 0.06f || shiftEvidence[0] > 0 || shiftEvidence[1] > 0;
    float bestCost = 1;
    Pose2D best = pose;
    for (int k = 0; search && k < 2; ++k) {
      Pose2D shifted = alongTrack(pose, k ? 3.2f : -3.2f);
      Fit fit;
      float shiftedCost = 1;
      for (int iter = 0; iter < 2 && fitScan(shifted, cones, sides, count, 0.85f, fit); ++iter) shifted = fit.pose;
      if (fit.matches >= 4) shiftedCost = fmaxf(0, mismatch(shifted, cones, count));
      if (hypotf(shifted.x - pose.x, shifted.y - pose.y) < 1.6f) shiftedCost = 1;  // Slid back
      shiftEvidence[k] = fmaxf(0, shiftEvidence[k] + bound(cost - shiftedCost - 0.05f, -0.4f, 0.4f));
      if (shiftEvidence[k] > 1 && shiftedCost < bestCost) {
        bestCost = shiftedCost;
        best = shifted;
      }
    }
    if (bestCost < 0.15f) {
      pose = best;
      misfit = lapMisfit = shiftEvidence[0] = shiftEvidence[1] = 0;
      poorScans = 0;
      mapLost = ++jumps > 1;
      return true;
    }
    mapLost = misfit > 1 || poorScans > 8 || lapMisfit > 0.8f;
    return false;
  }

  // The same position relative to the line, further along the track.
  Pose2D alongTrack(const Pose2D& pose, float metres) const {
    int nearest = 0;
    float best = 1e9f;
    for (int i = 0; i < nodeCount; ++i) {
      const float dx = pose.x - nodes[i].racing.x, dy = pose.y - nodes[i].racing.y;
      if (dx * dx + dy * dy < best && fabsf(angleDelta(nodes[i].yaw, pose.yaw)) < 1.5f) {
        best = dx * dx + dy * dy;
        nearest = i;
      }
    }
    const TrackNode& from = nodes[nearest];
    const TrackNode to = sampleStation(from.station + metres);
    const Pose2D a = {from.racing.x, from.racing.y, from.yaw}, b = {to.racing.x, to.racing.y, to.yaw};
    const Point moved = localToWorld(b, worldToLocal(a, {pose.x, pose.y}));
    return {moved.x, moved.y, angleDelta(pose.yaw + to.yaw, from.yaw)};
  }

  // Pull landmarks toward a scan that fits well. Residuals are taken against the scan's own best fit,
  // so a pose error common to all cones cannot push the map.
  void refine(const Pose2D& pose, const Point* cones, const int8_t* sides, int count) {
    Fit fit;
    if (!fitScan(pose, cones, sides, count, 0.52f, fit)) return;
    if (fit.matches < 8 || fit.matches * 10 < fit.eligible * 8 || fit.rms > 0.12f) return;
    forgetFallen(fit.pose, cones, count);
    for (int i = 0; i < count; ++i) {
      const float r2 = cones[i].x * cones[i].x + cones[i].y * cones[i].y;
      if (r2 > 11.0f * 11.0f) continue;
      const Point world = localToWorld(fit.pose, cones[i]);
      if (matched[i] < 0) {
        noteCandidate(world);
        continue;
      }
      Landmark& lm = landmarks[matched[i]];
      const Point error = difference(world, lm.pos);
      if (error.x * error.x + error.y * error.y > 0.3f * 0.3f) continue;
      const float w = 1.0f / (1.0f + 0.08f * r2);
      lm.weight = fminf(refineWeight, lm.weight + w);
      const Point a = anchor[matched[i]];
      Point d = {lm.pos.x + w / lm.weight * error.x - a.x, lm.pos.y + w / lm.weight * error.y - a.y};
      const float scale = fminf(1, maxCorrection / fmaxf(1e-3f, length(d)));
      lm.pos = {a.x + scale * d.x, a.y + scale * d.y};
    }
  }

  // A cone that has been knocked over no longer stands where the map has it. Hide every landmark that
  // several scans in a row should have shown, near enough and not behind another cone.
  void forgetFallen(const Pose2D& pose, const Point* cones, int count) {
    bool seen[maxLandmarks] = {};
    for (int i = 0; i < count; ++i) {
      if (matched[i] >= 0) seen[matched[i]] = true;
    }
    for (int n = 0; n < nearbyCount; ++n) {
      Landmark& lm = landmarks[nearby[n]];
      if (seen[nearby[n]]) {
        lm.missed = 0;
        continue;
      }
      const Point p = worldToLocal(pose, lm.pos);
      const float range = length(p);
      if (range > 8.5f || range < 0.5f) continue;
      bool hidden = false;
      for (int i = 0; i < count && !hidden; ++i) {
        const float along = (cones[i].x * p.x + cones[i].y * p.y) / range;
        const float beside = fabsf(cones[i].x * p.y - cones[i].y * p.x) / range;
        hidden = along > 0 && along < range + 0.3f && beside < 0.35f;
      }
      if (!hidden && ++lm.missed >= 6) lm.obs = 1;  // Landmarks seen once are ignored everywhere
    }
  }

  static constexpr float refineWeight = 25.0f;   // Caps the memory: one scan moves a cone by a few percent
  static constexpr float maxCorrection = 0.6f;

  void noteCandidate(Point world) {
    int slot = -1;
    for (int n = 0; n < nearbyCount; ++n) {
      const Point d = difference(world, landmarks[nearby[n]].pos);
      if (d.x * d.x + d.y * d.y < 1.2f * 1.2f) return;
    }
    for (int k = 0; k < candidateCount && slot < 0; ++k) {
      if (length(difference(world, candidates[k].pos)) < 0.5f) slot = k;
    }
    if (slot < 0) {
      if (candidateCount < maxCandidates) {
        slot = candidateCount++;
      } else {
        slot = 0;
        for (int k = 1; k < maxCandidates; ++k) {
          if (candidates[k].lastSeen < candidates[slot].lastSeen) slot = k;
        }
      }
      candidates[slot] = {world, 0, 0, 0};
    }
    Candidate& k = candidates[slot];
    if (!k.passes || scanCount - k.lastSeen > 80) ++k.passes;
    k.lastSeen = scanCount;
    ++k.obs;
    k.pos = {k.pos.x + (world.x - k.pos.x) / k.obs, k.pos.y + (world.y - k.pos.y) / k.obs};
    if (k.passes < 2 || k.obs < 10 || landmarkCount >= maxLandmarks) return;
    int nearest = 0;
    for (int i = 1; i < nodeCount; ++i) {
      if (length(difference(k.pos, nodes[i].center)) < length(difference(k.pos, nodes[nearest].center))) nearest = i;
    }
    const Point d = difference(k.pos, nodes[nearest].center);
    const float lateral = d.y * cosf(nodes[nearest].yaw) - d.x * sinf(nodes[nearest].yaw);
    if (fabsf(lateral) > 1.2f && fabsf(lateral) < 4.0f) {
      anchor[landmarkCount] = k.pos;
      landmarks[landmarkCount++] = {k.pos, 2.0f, 0, int16_t(lateral < 0 ? -10 : 10), k.obs, 0};
    }
    k = candidates[--candidateCount];
  }

  void startDraft() {
    memcpy(draft, nodes, sizeof(TrackNode) * nodeCount);
    draftCount = nodeCount;
    postCount = 0;
    for (int j = 0; j < landmarkCount; ++j) {
      if (landmarks[j].obs >= 2 && landmarks[j].side()) posts[postCount++] = {landmarks[j].pos, landmarks[j].side()};
    }
    known = learned;
    planGrip = fminf(lapGrip, learned.grip());
    stage = cursor = waited = 0;
    push = 0;
    state = requested;  // Last: from here on the draft belongs to plan()
  }

  // One slice of the line rebuild. Returns true after the last one.
  bool advanceDraft() {
    if (stage < 2) {  // Two centering passes
      if (cursor == 0) headDraft();
      const int end = cursor + 32 < draftCount ? cursor + 32 : draftCount;
      for (; cursor < end; ++cursor) centerNode(draft[cursor]);
      if (cursor < draftCount) return false;
      cursor = 0;
      if (++stage == 2) resampleUniform();
    } else if (stage == 2) {
      startRacingLine();
      stage = shapeCount ? 3 + 12 : stage + 1;
    } else if (stage < 3 + 12) {
      // Coarse strides first, so long corners converge in few sweeps.
      const int pass = stage++ - 3;
      relaxRacingLine(pass < 4 ? 4 : (pass < 8 ? 2 : 1), 15);
    } else {
      const bool first = stage == 3 + 12, last = !lineReady || stage == 3 + 12 + tries;
      if (!first && !last) {
        ++stage;
        improveLine();
        return false;
      }
      finishRacingLine();
      computeSpeedProfile();
      bestCost = lineCost();
      ++stage;
      if (last) {
        shapeCount = lineReady ? draftCount : 0;
        memcpy(shape, scratchOffset, sizeof(float) * draftCount);
      }
      return last;
    }
    return false;
  }

  void commitDraft() {
    memcpy(nodes, draft, sizeof(TrackNode) * draftCount);
    nodeCount = draftCount;
    trackLength = draftLength;
    profileGrip = draftGrip;
    state = idle;
  }

  TrackNode sampleStation(float s) const {
    while (s >= trackLength) s -= trackLength;
    while (s < 0.0f) s += trackLength;
    int lo = 0, hi = nodeCount - 1;
    while (lo < hi) {
      const int mid = (lo + hi + 1) >> 1;
      if (nodes[mid].station <= s) lo = mid;
      else hi = mid - 1;
    }
    const int next = (lo + 1) % nodeCount;
    const float segStart = nodes[lo].station;
    const float segEnd = (next == 0) ? trackLength : nodes[next].station;
    const float t = bound((s - segStart) / fmaxf(0.05f, segEnd - segStart), 0.0f, 1.0f);
    const TrackNode& a = nodes[lo];
    const TrackNode& b = nodes[next];
    TrackNode out = {};
    out.center = {a.center.x + t * (b.center.x - a.center.x), a.center.y + t * (b.center.y - a.center.y)};
    out.racing = {a.racing.x + t * (b.racing.x - a.racing.x), a.racing.y + t * (b.racing.y - a.racing.y)};
    out.yaw = angleDelta(a.yaw + t * angleDelta(b.yaw, a.yaw), 0.0f);
    out.halfWidth = a.halfWidth + t * (b.halfWidth - a.halfWidth);
    out.curvature = a.curvature + t * (b.curvature - a.curvature);
    out.speed = a.speed + t * (b.speed - a.speed);
    out.station = s;
    return out;
  }

  void reinforceSide(Point world, float travelled, int16_t delta) {
    float nearest = 0.75f;
    int best = -1;
    for (int j = firstWithin(travelled, 55.0f); j < landmarkCount; ++j) {
      const float d = length(difference(world, landmarks[j].pos));
      if (d < nearest) {
        nearest = d;
        best = j;
      }
    }
    if (best >= 0) {
      landmarks[best].sideScore = int16_t(bound(landmarks[best].sideScore + delta, -30, 30));
    }
  }

  bool runStartZoneIcp(Pose2D& candidate, const Point* cones, const int8_t* sides,
                       int detectedCount, int& outMatches, float& outRms) const {
    const float gates[4] = {2.4f, 1.45f, 0.85f, 0.55f};
    const int end = startZoneEnd();
    outMatches = 0;
    outRms = 10.0f;
    for (int iter = 0; iter < 4; ++iter) {
      int matchLm[Odometry::maxCones];
      bool lmUsed[maxLandmarks] = {};
      Point sumLocal = {}, sumWorld = {};
      float weightSum = 0;
      int matches = 0;

      for (int i = 0; i < detectedCount; ++i) {
        matchLm[i] = -1;
        const Point p = cones[i];
        if (p.x < -1.0f || length(p) > 14.4f) continue;
        const Point worldPred = localToWorld(candidate, p);
        float bestDist = gates[iter];
        int best = -1;
        for (int j = 0; j < end; ++j) {
          const Landmark& lm = landmarks[j];
          if (lmUsed[j] || lm.obs < 2) continue;
          const int8_t lmSide = lm.side();
          if (sides[i] && lmSide && sides[i] != lmSide) continue;
          const float d = length(difference(worldPred, lm.pos));
          if (d < bestDist) {
            bestDist = d;
            best = j;
          }
        }
        if (best < 0) continue;
        lmUsed[best] = true;
        matchLm[i] = best;
        const float w = 1.0f / (1.0f + 0.05f * (p.x * p.x + p.y * p.y));
        sumLocal.x += w * p.x;
        sumLocal.y += w * p.y;
        sumWorld.x += w * landmarks[best].pos.x;
        sumWorld.y += w * landmarks[best].pos.y;
        weightSum += w;
        ++matches;
      }

      if (matches < 5 || weightSum < 1e-4f) return false;
      const Point meanLocal = {sumLocal.x / weightSum, sumLocal.y / weightSum};
      const Point meanWorld = {sumWorld.x / weightSum, sumWorld.y / weightSum};
      float dot = 0, cross = 0;
      for (int i = 0; i < detectedCount; ++i) {
        const int j = matchLm[i];
        if (j < 0) continue;
        const Point p = cones[i], q = landmarks[j].pos;
        const float w = 1.0f / (1.0f + 0.05f * (p.x * p.x + p.y * p.y));
        const float lx = p.x - meanLocal.x, ly = p.y - meanLocal.y;
        const float wx = q.x - meanWorld.x, wy = q.y - meanWorld.y;
        dot += w * (lx * wx + ly * wy);
        cross += w * (lx * wy - ly * wx);
      }
      candidate.yaw = atan2f(cross, dot);
      const float cy = cosf(candidate.yaw), sy = sinf(candidate.yaw);
      candidate.x = meanWorld.x - (cy * meanLocal.x - sy * meanLocal.y);
      candidate.y = meanWorld.y - (sy * meanLocal.x + cy * meanLocal.y);

      float err2 = 0;
      for (int i = 0; i < detectedCount; ++i) {
        const int j = matchLm[i];
        if (j < 0) continue;
        const Point d = difference(localToWorld(candidate, cones[i]), landmarks[j].pos);
        err2 += d.x * d.x + d.y * d.y;
      }
      outMatches = matches;
      outRms = sqrtf(err2 / matches);
    }
    return outMatches >= 5 && outRms <= 0.32f;
  }

  // Mean squared distance from detected cones to the start-zone map, saturated so that a cone
  // without a partner counts as a full miss. Cones the first scans could not map are skipped.
  float closureCost(const Pose2D& candidate, const Point* cones, int detectedCount) const {
    const int end = startZoneEnd();
    float sum = 0;
    int counted = 0;
    for (int i = 0; i < detectedCount; ++i) {
      if (cones[i].x < -1.0f || length(cones[i]) > 13.0f) continue;
      const Point world = localToWorld(candidate, cones[i]);
      if (world.x < 1.0f) continue;
      float nearest = 0.36f;
      for (int j = 0; j < end; ++j) {
        const Landmark& lm = landmarks[j];
        if (lm.obs < 2) continue;
        const Point d = difference(world, lm.pos);
        nearest = fminf(nearest, d.x * d.x + d.y * d.y);
      }
      sum += nearest / 0.36f;
      ++counted;
    }
    return counted >= 5 ? sum / counted : 1.0f;
  }

  bool tryCloseLoop(Pose2D& pose, float travelled, const Point* cones,
                    const int8_t* sides, int detectedCount) {
    if (detectedCount < 5 || nodeCount < 20) return false;

    // Cones repeat every ~3.2 m, so on the start straight the scan also fits one pitch ahead or behind.
    // Score every shift and close only when the best is clearly better than its neighbours;
    // otherwise wait a scan or two until corner cones come into range.
    Pose2D testPose = pose;
    float bestCost = 1e9f, secondCost = 1e9f;
    for (int shift = -2; shift <= 2; ++shift) {
      Pose2D candidate = pose;
      candidate.x += 1.6f * shift * cosf(nodes[0].yaw);
      candidate.y += 1.6f * shift * sinf(nodes[0].yaw);
      int matches = 0;
      float rms = 10.0f;
      if (!runStartZoneIcp(candidate, cones, sides, detectedCount, matches, rms)) continue;
      const float moved = hypotf(candidate.x - pose.x, candidate.y - pose.y);
      const float cost = closureCost(candidate, cones, detectedCount) + 0.02f * moved;
      const bool same = hypotf(candidate.x - testPose.x, candidate.y - testPose.y) < 0.8f && bestCost < 1e8f;
      if (cost < bestCost) {
        if (!same) secondCost = bestCost;
        bestCost = cost;
        testPose = candidate;
      } else if (!same && cost < secondCost) {
        secondCost = cost;
      }
    }
    if (bestCost > 0.12f || secondCost < bestCost + 0.10f) return false;
    // Require vehicle to actually be near the start gate along the start corridor.
    if (testPose.x < -11.0f || testPose.x > 16.0f || fabsf(testPose.y) > 9.0f || fabsf(testPose.yaw) > 1.1f) {
      return false;
    }

    // Distribute accumulated Lap-1 position drift linearly along the recorded map.
    const Point drift = {pose.x - testPose.x, pose.y - testPose.y};
    const float span = fmaxf(1.0f, travelled - 15.0f);
    for (int j = 0; j < landmarkCount; ++j) {
      const float alpha = bound((landmarks[j].firstDist - 15.0f) / span, 0.0f, 1.0f);
      landmarks[j].pos.x -= alpha * drift.x;
      landmarks[j].pos.y -= alpha * drift.y;
    }
    for (int i = 0; i < nodeCount; ++i) {
      const float alpha = bound((nodes[i].distAtRecord - 15.0f) / span, 0.0f, 1.0f);
      nodes[i].center.x -= alpha * drift.x;
      nodes[i].center.y -= alpha * drift.y;
    }

    // Merge duplicate end-of-lap landmarks that overlap start-of-lap landmarks.
    int kept = 0;
    for (int j = 0; j < landmarkCount; ++j) {
      if (landmarks[j].obs < 2) continue;  // Seen once: noise
      bool merged = false;
      if (landmarks[j].firstDist > travelled - 30.0f) {
        for (int k = 0; k < kept; ++k) {
          if (landmarks[k].firstDist < 30.0f &&
              length(difference(landmarks[j].pos, landmarks[k].pos)) < 0.95f) {
            const float totW = landmarks[k].weight + landmarks[j].weight;
            if (totW > 1e-4f) {
              landmarks[k].pos.x = (landmarks[k].pos.x * landmarks[k].weight + landmarks[j].pos.x * landmarks[j].weight) / totW;
              landmarks[k].pos.y = (landmarks[k].pos.y * landmarks[k].weight + landmarks[j].pos.y * landmarks[j].weight) / totW;
              landmarks[k].weight = totW;
            }
            landmarks[k].obs += landmarks[j].obs;
            landmarks[k].sideScore = int16_t(bound(landmarks[k].sideScore + landmarks[j].sideScore, -30, 30));
            merged = true;
            break;
          }
        }
      }
      if (!merged) landmarks[kept++] = landmarks[j];
    }
    landmarkCount = kept;

    // Trim any overlapping tail nodes past node[0] so nodes[0..nodeCount-1] form one clean closed loop.
    const float c0 = cosf(nodes[0].yaw), s0 = sinf(nodes[0].yaw);
    while (nodeCount > 20) {
      const Point d = difference(nodes[nodeCount - 1].center, nodes[0].center);
      const float along = d.x * c0 + d.y * s0;
      if (length(d) < 1.3f || (along > -0.3f && length(d) < 6.0f)) {
        --nodeCount;
      } else {
        break;
      }
    }

    startDraft();
    for (int j = 0; j < landmarkCount; ++j) anchor[j] = landmarks[j].pos;
    pose = testPose;
    loopClosed = true;
    return true;
  }

  void headDraft() {
    for (int i = 0; i < draftCount; ++i) {
      const Point prev = draft[(i + draftCount - 1) % draftCount].center;
      const Point next = draft[(i + 1) % draftCount].center;
      const Point tang = difference(next, prev);
      if (length(tang) > 0.1f) draft[i].yaw = atan2f(tang.y, tang.x);
    }
  }

  // Re-center a track node midway between the surveyed left and right cone walls.
  void centerNode(TrackNode& n) const {
    const float c = cosf(n.yaw), s = sinf(n.yaw);
    float leftSum = 0, leftW = 0, rightSum = 0, rightW = 0;
    for (int j = 0; j < postCount; ++j) {
      const Post& post = posts[j];
      const Point rel = difference(post.pos, n.center);
      const float along = rel.x * c + rel.y * s;
      const float lat = rel.y * c - rel.x * s;
      if (fabsf(along) > 3.6f || fabsf(lat) > n.halfWidth + 0.8f) continue;
      const float w = 1.0f / (0.35f + along * along);
      if (post.side < 0 && lat < 0.8f) {
        leftSum += w * lat;
        leftW += w;
      } else if (post.side > 0 && lat > -0.8f) {
        rightSum += w * lat;
        rightW += w;
      }
    }
    if (leftW > 0.1f && rightW > 0.1f) {
      const float yL = leftSum / leftW;
      const float yR = rightSum / rightW;
      const float width = yR - yL;
      if (width >= 3.3f && width <= 5.6f) {
        const float midShift = 0.5f * (yL + yR);
        n.center.x -= s * midShift;
        n.center.y += c * midShift;
        n.halfWidth = 0.5f * width;
      }
    }
  }

  void measureDraft() {
    draftLength = 0;
    for (int i = 0; i < draftCount; ++i) {
      draft[i].station = draftLength;
      draftLength += length(difference(draft[(i + 1) % draftCount].center, draft[i].center));
    }
  }

  // Resample closed centerline at uniform spacing (~1.8 m) and smooth minor Lap-1 jitter.
  void resampleUniform() {
    measureDraft();
    int targetCount = int(lroundf(draftLength / 1.85f));
    if (targetCount < 32) targetCount = 32;
    if (targetCount > maxNodes) targetCount = maxNodes;

    TrackNode* uniform = scratchNodes;
    int seg = 0;
    for (int k = 0; k < targetCount; ++k) {
      const float s = (draftLength * k) / targetCount;
      while (seg + 1 < draftCount && draft[seg + 1].station <= s) ++seg;
      const int next = (seg + 1) % draftCount;
      const float segStart = draft[seg].station;
      const float segEnd = (next == 0) ? draftLength : draft[next].station;
      const float t = bound((s - segStart) / fmaxf(0.05f, segEnd - segStart), 0.0f, 1.0f);
      uniform[k] = {};
      uniform[k].center = {
        draft[seg].center.x + t * (draft[next].center.x - draft[seg].center.x),
        draft[seg].center.y + t * (draft[next].center.y - draft[seg].center.y)
      };
      uniform[k].halfWidth = draft[seg].halfWidth + t * (draft[next].halfWidth - draft[seg].halfWidth);
    }

    // Two gentle Laplacian passes remove discrete cone quantization ripple on the centerline.
    for (int pass = 0; pass < 2; ++pass) {
      Point* smoothed = scratchPoints;
      for (int i = 0; i < targetCount; ++i) {
        const Point prev = uniform[(i + targetCount - 1) % targetCount].center;
        const Point curr = uniform[i].center;
        const Point next = uniform[(i + 1) % targetCount].center;
        smoothed[i] = {0.2f * prev.x + 0.6f * curr.x + 0.2f * next.x,
                       0.2f * prev.y + 0.6f * curr.y + 0.2f * next.y};
      }
      for (int i = 0; i < targetCount; ++i) uniform[i].center = smoothed[i];
    }

    draftCount = targetCount;
    draftLength = 0;
    for (int i = 0; i < draftCount; ++i) {
      draft[i] = uniform[i];
      const Point prev = uniform[(i + draftCount - 1) % draftCount].center;
      const Point next = uniform[(i + 1) % draftCount].center;
      draft[i].yaw = atan2f(next.y - prev.y, next.x - prev.x);
      const Point in = difference(draft[i].center, prev), out = difference(next, draft[i].center);
      draft[i].curvature = 2.0f * (in.x * out.y - in.y * out.x) /
                           fmaxf(0.1f, length(in) * length(out) * length(difference(next, prev)));
      draft[i].racing = draft[i].center;
      draft[i].station = draftLength;
      draftLength += length(difference(uniform[(i + 1) % draftCount].center, uniform[i].center));
    }
  }

  // Iterative minimum-curvature racing line optimization within safe cone clearance bounds.
  void startRacingLine() {
    float* shift = scratchOffset;
    float* maxOff = scratchBound;
    Point* normal = scratchPoints;
    for (int i = 0; i < draftCount; ++i) {
      normal[i] = {-sinf(draft[i].yaw), cosf(draft[i].yaw)};
      // Start from the shape of the last plan. The number of nodes may have changed a little.
      shift[i] = 0;
      if (shapeCount) {
        const float at = float(i) * shapeCount / draftCount;
        const int k = int(at) % shapeCount;
        shift[i] = shape[k] + (at - int(at)) * (shape[(k + 1) % shapeCount] - shape[k]);
      }
      // Body half width, cone radius and tracking reserve, plus nose overhang in tight corners.
      maxOff[i] = bound(draft[i].halfWidth - Vehicle::profile().lineReserve - Vehicle::profile().noseSwing * fabsf(draft[i].curvature), 0.15f, 1.6f);
      shift[i] = bound(shift[i], -maxOff[i], maxOff[i]);
      draft[i].racing = {draft[i].center.x + normal[i].x * shift[i], draft[i].center.y + normal[i].y * shift[i]};
    }
  }

  // Projected over-relaxation on squared second differences.
  void relaxRacingLine(int stride, int sweeps) {
    float* shift = scratchOffset;
    const float* maxOff = scratchBound;
    const Point* normal = scratchPoints;
    for (int sweep = 0; sweep < sweeps; ++sweep) {
      for (int i = 0; i < draftCount; ++i) {
        const Point p1 = draft[(i + draftCount - stride) % draftCount].racing;
        const Point n1 = draft[(i + stride) % draftCount].racing;
        const Point p2 = draft[(i + draftCount - 2 * stride) % draftCount].racing;
        const Point n2 = draft[(i + 2 * stride) % draftCount].racing;
        const float dx = (4 * (p1.x + n1.x) - (p2.x + n2.x)) / 6 - draft[i].center.x;
        const float dy = (4 * (p1.y + n1.y) - (p2.y + n2.y)) / 6 - draft[i].center.y;
        const float desired = dx * normal[i].x + dy * normal[i].y;
        shift[i] = bound(shift[i] + 1.3f * (desired - shift[i]), -maxOff[i], maxOff[i]);
        draft[i].racing = {draft[i].center.x + normal[i].x * shift[i],
                           draft[i].center.y + normal[i].y * shift[i]};
      }
    }
  }

  // What the search makes smaller: the lap time of the profile, plus a little for steering that the car has to
  // follow on top of that.
  float lineCost() const {
    float time = 0, unrest = 0, risk = 0;
    for (int i = 0; i < draftCount; ++i) {
      const TrackNode& a = draft[i];
      const TrackNode& b = draft[(i + 1) % draftCount];
      time += 2 * stretch[i] / (a.speed + b.speed);
      const float change = (b.curvature - a.curvature) * a.speed;
      unrest += change * change;
      // Nearness to the edge that the line may not cross, 0 to 1 over the last piece
      const float near = bound(1 + (fabsf(scratchOffset[i]) - scratchBound[i]) / 0.3f, 0, 1);
      risk += near * near * a.speed;
    }
    return time + unrestCost * unrest + riskCost * risk;
  }

  // Push a piece of the line sideways and keep that if the lap gets faster. A push that helped is tried again.
  void improveLine() {
    if (push == 0) {
      const auto roll = [this](int sides) {
        dice = dice * 1664525u + 1013904223u;
        return int((dice >> 16) % uint32_t(sides));
      };
      static const int widths[] = {3, 5, 9, widest};
      static const float steps[] = {0.04f, 0.1f, 0.25f};
      pushAt = roll(draftCount);
      pushWidth = widths[roll(4)];
      push = steps[roll(3)] * (roll(2) ? 1 : -1);
    }
    const auto place = [this](int i, float offset) {
      scratchOffset[i] = offset;
      draft[i].racing = {draft[i].center.x + scratchPoints[i].x * offset, draft[i].center.y + scratchPoints[i].y * offset};
    };
    bool moved = false;
    for (int k = -pushWidth; k <= pushWidth; ++k) {
      const int i = (pushAt + k + draftCount) % draftCount;
      const float bump = 1 - float(k * k) / float((pushWidth + 1) * (pushWidth + 1));
      const float offset = bound(scratchOffset[i] + push * bump * bump, -scratchBound[i], scratchBound[i]);
      undo[k + pushWidth] = scratchOffset[i];
      moved |= fabsf(offset - scratchOffset[i]) > 0.005f;
      place(i, offset);
    }
    float cost = bestCost;
    if (moved) {
      finishRacingLine();
      computeSpeedProfile();
      cost = lineCost();
    }
    if (cost < bestCost - 1e-5f) {
      bestCost = cost;
      return;
    }
    for (int k = -pushWidth; k <= pushWidth; ++k) place((pushAt + k + draftCount) % draftCount, undo[k + pushWidth]);
    push = 0;
  }

  static constexpr int tries = 400;  // Per plan. The next plan goes on from there.
  // Curvature that changes quickly at speed. The profile knows nothing of it, but real tyres and steering follow late.
  static constexpr float unrestCost = 1.0f;
  static constexpr float riskCost = 0.0005f;  // A cone costs more than a line right beside it can win

  void finishRacingLine() {
    // Recompute stations, tangents, and signed Menger curvatures along the optimized racing line.
    draftLength = 0;
    for (int i = 0; i < draftCount; ++i) {
      draft[i].station = draftLength;
      const Point a = draft[(i + draftCount - 1) % draftCount].racing;
      const Point b = draft[i].racing;
      const Point c = draft[(i + 1) % draftCount].racing;
      stretch[i] = length(difference(c, b));
      draftLength += stretch[i];
      draft[i].yaw = atan2f(c.y - a.y, c.x - a.x);

      const Point ab = difference(b, a), bc = difference(c, b), ac = difference(c, a);
      const float denom = fmaxf(0.1f, length(ab) * length(bc) * length(ac));
      draft[i].curvature = 2.0f * (ab.x * bc.y - ab.y * bc.x) / denom;
    }
  }

  // Closed-loop forward-backward velocity profile using EV power curve, aero drag/downforce, and friction circle.
  void computeSpeedProfile() {
    const VehicleProfile& car = Vehicle::profile();
    const float topSpeed = car.topSpeed;
    // Shares of the grip used before learning. The section factors scale them, see Grip.h.
    const float lateralShare = car.lateralShare, driveShare = car.driveShare, brakeShare = car.brakeShare;
    draftGrip = planGrip;
    float* grip = scratchGrip;
    const float late = car.yawTime + car.steerTime + 0.05f * car.steerScansLate;
    const float swing = late > 0 ? 0.4f * 9.81f / late : 0;  // Lateral acceleration per second and grip
    for (int i = 0; i < draftCount; ++i) grip[i] = draftGrip * known.factor(draft[i].station / draftLength);

    for (int i = 0; i < draftCount; ++i) {
      const float kPrev = fabsf(draft[(i + draftCount - 1) % draftCount].curvature);
      const float kCurr = fabsf(draft[i].curvature);
      const float kNext = fabsf(draft[(i + 1) % draftCount].curvature);
      // No curvature deadband here: at 28 m/s even 0.002 1/m is 8% of the grip.
      const float effK = fmaxf(0.0f, fmaxf(kCurr, 0.88f * fmaxf(kPrev, kNext)));
      const float baseLatGrip = lateralShare * grip[i] * 9.81f;
      const float aeroLatFactor = lateralShare * grip[i] * 0.6125f * car.liftArea / car.mass;
      if (effK <= aeroLatFactor + 1e-4f) {
        draft[i].speed = topSpeed;
      } else {
        draft[i].speed = fminf(topSpeed, sqrtf(baseLatGrip / (effK - aeroLatFactor)));
      }
      // Turning over from one side to the other takes real tyres and steering a while. Too fast through an S,
      // the car runs wide in the middle of it.
      if (swing > 0) {
        const float over = fabsf(draft[(i + 1) % draftCount].curvature - draft[(i + draftCount - 1) % draftCount].curvature);
        const float way = stretch[i] + stretch[(i + draftCount - 1) % draftCount];
        draft[i].speed = fminf(draft[i].speed, cbrtf(swing * grip[i] * way / fmaxf(1e-4f, over)));
      }
    }

    // Two cyclic forward passes (motor traction + aero drag + friction circle).
    for (int pass = 0; pass < 2; ++pass) {
      for (int i = 0; i < draftCount; ++i) {
        const int next = (i + 1) % draftCount;
        const float ds = stretch[i];
        const float v = draft[i].speed;
        const float pressure = 0.6125f * v * v;
        const float load = car.mass * 9.81f + pressure * car.liftArea;
        const float resist = car.dragArea * pressure + car.rolling * load;
        const float traction = fminf(0.985f * draftGrip, driveShare * grip[i]) * load;
        const float latForce = fminf(0.99f * traction, car.mass * v * v * fabsf(draft[i].curvature));
        const float availForce = sqrtf(fmaxf(0.0f, traction * traction - latForce * latForce));
        const float motorForce = Vehicle::driveForce(v, 1.0f);
        const float netAccel = fmaxf(0.0f, (fminf(motorForce, availForce) - resist) / car.inertia);
        const float vNext = sqrtf(v * v + 2.0f * netAccel * ds);
        draft[next].speed = fminf(draft[next].speed, vNext);
      }
    }

    // Two cyclic backward passes (braking + aero drag + friction circle with safety reserve).
    for (int pass = 0; pass < 2; ++pass) {
      for (int i = draftCount - 1; i >= 0; --i) {
        const int prev = (i + draftCount - 1) % draftCount;
        const float ds = stretch[prev];
        const float v = draft[i].speed;
        const float pressure = 0.6125f * v * v;
        const float load = car.mass * 9.81f + pressure * car.liftArea;
        const float resist = car.dragArea * pressure + car.rolling * load;
        const float traction = brakeShare * grip[prev] * load;
        const float maxK = fmaxf(fabsf(draft[prev].curvature), fabsf(draft[i].curvature));
        const float latForce = fminf(0.98f * traction, car.mass * v * v * maxK);
        const float brakeForce = sqrtf(fmaxf(0.0f, traction * traction - latForce * latForce)) + 0.7f * resist;
        const float decel = brakeForce / car.inertia;
        const float vPrev = sqrtf(v * v + 2.0f * decel * ds);
        draft[prev].speed = fminf(draft[prev].speed, vPrev);
      }
    }
  }
};
