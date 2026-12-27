#pragma once

#include <stdint.h>
#include <string.h>
#include "Corridor.h"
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

  void reset() {
    landmarkCount = 0;
    nodeCount = 0;
    trackLength = 0;
    lastNodeDist = -10.0f;
    poorScans = 0;
    loopClosed = false;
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
    if (!loopClosed || nodeCount < 16 || trackLength < 40.0f) return false;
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
                      sample.halfWidth * 2.0f, steps[g], sample.curvature, sample.speed};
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

  bool reference(const Pose2D& pose, float speed, Reference& out) const {
    if (!loopClosed || nodeCount < 16) return false;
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
    const TrackNode here = sampleStation(s);
    // The line bulges away from its chord by the arc sagitta, about 0.1 m in the tightest corners.
    out.lateral = ((pose.y - a.y) * d.x - (pose.x - a.x) * d.y) / chord +
                  0.5f * here.curvature * along * (1 - along) * chord * chord;
    out.heading = angleDelta(pose.yaw, here.yaw);
    out.curvature = sampleStation(s + 0.03f * speed).curvature;
    const float ds = fmaxf(0.6f, 0.08f * speed);
    const float v1 = sampleStation(s + ds).speed;
    out.speed = here.speed;
    out.accel = (v1 * v1 - here.speed * here.speed) / (2 * ds);
    return fabsf(out.lateral) < 1.5f && fabsf(out.heading) < 0.6f;
  }

  // True when the scans have stopped agreeing with the map, for example after a wrong closure.
  bool lost() const { return loopClosed && poorScans > 3; }

  // Refine vehicle global pose against mapped cone landmarks and propagate known Left/Right sides.
  void localize(Pose2D& pose, float travelled, const Point* cones, int8_t* sides, int detectedCount) {
    if (landmarkCount < 4 || detectedCount < 4) return;
    const int iters = loopClosed ? 2 : 1;
    for (int iter = 0; iter < iters; ++iter) {
      const float gate = loopClosed ? (iter == 0 ? 0.85f : 0.52f) : 0.58f;
      int matchLm[Odometry::maxCones];
      bool lmUsed[maxLandmarks] = {};
      Point sumLocal = {}, sumWorld = {};
      float weightSum = 0;
      int matches = 0, eligible = 0;

      for (int i = 0; i < detectedCount; ++i) {
        matchLm[i] = -1;
        const Point p = cones[i];
        const float r2 = p.x * p.x + p.y * p.y;
        if (r2 > 14.2f * 14.2f) continue;
        ++eligible;
        const Point worldPred = localToWorld(pose, p);
        float bestDist = gate;
        int best = -1;
        for (int j = 0; j < landmarkCount; ++j) {
          const Landmark& lm = landmarks[j];
          if (lmUsed[j] || lm.obs < 2) continue;
          // Before loop closure, only anchor to recently mapped landmarks so start/end drift cannot conflict.
          if (!loopClosed && travelled - lm.firstDist > 42.0f) continue;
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

      if (loopClosed && iter == iters - 1) poorScans = matches * 4 < eligible * 3 ? poorScans + 1 : 0;
      if (matches < 4 || weightSum < 1e-4f) break;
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
      const float gain = loopClosed ? (matches >= 6 ? 0.75f : 0.55f) : 0.45f;
      const float maxShift = loopClosed ? 0.65f : 0.25f;
      pose.yaw = angleDelta(pose.yaw + gain * bound(angleDelta(targetYaw, pose.yaw), -0.18f, 0.18f), 0.0f);
      pose.x += gain * bound(targetPos.x - pose.x, -maxShift, maxShift);
      pose.y += gain * bound(targetPos.y - pose.y, -maxShift, maxShift);
    }
  }

  // Update landmark map, record Lap-1 breadcrumbs, and detect Loop Closure on return to start.
  void update(Pose2D& pose, float travelled, const Point* cones, const int8_t* sides,
              int detectedCount, const Corridor& corridor) {
    if (loopClosed) return;

    // Check for loop closure before inserting duplicate start-zone landmarks.
    if (travelled > 120.0f && nodeCount >= 35 && hypotf(pose.x, pose.y) < 18.0f && fabsf(pose.yaw) < 1.15f) {
      if (tryCloseLoop(pose, travelled, cones, sides, detectedCount)) return;
    }

    // Stop growing raw Lap-1 buffers if closure was delayed past one full lap.
    if (nodeCount >= maxNodes - 2 || landmarkCount >= maxLandmarks - 4) return;

    // Fuse current detected cones into global landmark table.
    for (int i = 0; i < detectedCount; ++i) {
      const Point p = cones[i];
      const float r2 = p.x * p.x + p.y * p.y;
      if (p.x < -1.0f || r2 > 14.0f * 14.0f) continue;
      const Point world = localToWorld(pose, p);
      const float obsWeight = 1.0f / (1.0f + 0.08f * r2);

      float nearest = 0.95f;
      int best = -1;
      for (int j = 0; j < landmarkCount; ++j) {
        if (travelled - landmarks[j].firstDist > 55.0f) continue;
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
        landmarks[landmarkCount++] = {world, obsWeight, travelled, int16_t(sides[i] * 2), 1};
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
  // Loop closure runs on the Arduino loop task, whose default stack is only 8 KB. Keep every
  // node-sized work buffer here: a 10 KB local array overflowed the stack and rebooted the board.
  TrackNode scratchNodes[maxNodes];
  Point scratchPoints[maxNodes];
  float scratchOffset[maxNodes], scratchBound[maxNodes];

  float lastNodeDist = -10.0f;
  int poorScans = 0;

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
    for (int j = 0; j < landmarkCount; ++j) {
      if (travelled - landmarks[j].firstDist > 55.0f) continue;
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
        for (int j = 0; j < landmarkCount; ++j) {
          const Landmark& lm = landmarks[j];
          if (lmUsed[j] || lm.firstDist > 32.0f || lm.obs < 2) continue;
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
    float sum = 0;
    int counted = 0;
    for (int i = 0; i < detectedCount; ++i) {
      if (cones[i].x < -1.0f || length(cones[i]) > 13.0f) continue;
      const Point world = localToWorld(candidate, cones[i]);
      if (world.x < 1.0f) continue;
      float nearest = 0.36f;
      for (int j = 0; j < landmarkCount; ++j) {
        const Landmark& lm = landmarks[j];
        if (lm.firstDist > 32.0f || lm.obs < 2) continue;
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

    finalizeCenterline();
    computeRacingLine();
    computeSpeedProfile();
    pose = testPose;
    loopClosed = true;
    return true;
  }

  // Re-center every track node midway between surveyed Left and Right cone walls.
  void finalizeCenterline() {
    if (nodeCount < 16) return;
    for (int pass = 0; pass < 2; ++pass) {
      for (int i = 0; i < nodeCount; ++i) {
        const Point prev = nodes[(i + nodeCount - 1) % nodeCount].center;
        const Point next = nodes[(i + 1) % nodeCount].center;
        const Point tang = difference(next, prev);
        if (length(tang) > 0.1f) nodes[i].yaw = atan2f(tang.y, tang.x);
      }
      for (int i = 0; i < nodeCount; ++i) {
        TrackNode& n = nodes[i];
        const float c = cosf(n.yaw), s = sinf(n.yaw);
        float leftSum = 0, leftW = 0, rightSum = 0, rightW = 0;
        for (int j = 0; j < landmarkCount; ++j) {
          const Landmark& lm = landmarks[j];
          if (lm.obs < 2 || !lm.side()) continue;
          const Point rel = difference(lm.pos, n.center);
          const float along = rel.x * c + rel.y * s;
          const float lat = rel.y * c - rel.x * s;
          if (fabsf(along) > 3.6f || fabsf(lat) > 4.2f) continue;
          const float w = 1.0f / (0.35f + along * along);
          if (lm.side() < 0 && lat < 0.8f) {
            leftSum += w * lat;
            leftW += w;
          } else if (lm.side() > 0 && lat > -0.8f) {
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
        n.racing = n.center;
      }
    }

    trackLength = 0;
    for (int i = 0; i < nodeCount; ++i) {
      nodes[i].station = trackLength;
      const Point next = nodes[(i + 1) % nodeCount].center;
      trackLength += length(difference(next, nodes[i].center));
    }
    resampleUniform();
  }

  // Resample closed centerline at uniform spacing (~1.8 m) and smooth minor Lap-1 jitter.
  void resampleUniform() {
    if (nodeCount < 16 || trackLength < 40.0f) return;
    int targetCount = int(lroundf(trackLength / 1.85f));
    if (targetCount < 32) targetCount = 32;
    if (targetCount > maxNodes) targetCount = maxNodes;

    TrackNode* uniform = scratchNodes;
    int seg = 0;
    for (int k = 0; k < targetCount; ++k) {
      const float s = (trackLength * k) / targetCount;
      while (seg + 1 < nodeCount && nodes[seg + 1].station <= s) ++seg;
      const int next = (seg + 1) % nodeCount;
      const float segStart = nodes[seg].station;
      const float segEnd = (next == 0) ? trackLength : nodes[next].station;
      const float t = bound((s - segStart) / fmaxf(0.05f, segEnd - segStart), 0.0f, 1.0f);
      uniform[k] = {};
      uniform[k].center = {
        nodes[seg].center.x + t * (nodes[next].center.x - nodes[seg].center.x),
        nodes[seg].center.y + t * (nodes[next].center.y - nodes[seg].center.y)
      };
      uniform[k].halfWidth = nodes[seg].halfWidth + t * (nodes[next].halfWidth - nodes[seg].halfWidth);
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

    nodeCount = targetCount;
    trackLength = 0;
    for (int i = 0; i < nodeCount; ++i) {
      nodes[i] = uniform[i];
      const Point prev = uniform[(i + nodeCount - 1) % nodeCount].center;
      const Point next = uniform[(i + 1) % nodeCount].center;
      nodes[i].yaw = atan2f(next.y - prev.y, next.x - prev.x);
      const Point in = difference(nodes[i].center, prev), out = difference(next, nodes[i].center);
      nodes[i].curvature = 2.0f * (in.x * out.y - in.y * out.x) /
                           fmaxf(0.1f, length(in) * length(out) * length(difference(next, prev)));
      nodes[i].racing = nodes[i].center;
      nodes[i].station = trackLength;
      trackLength += length(difference(uniform[(i + 1) % nodeCount].center, uniform[i].center));
    }
  }

  // Iterative minimum-curvature racing line optimization within safe cone clearance bounds.
  void computeRacingLine() {
    if (nodeCount < 16) return;
    float* offset = scratchOffset;
    float* maxOff = scratchBound;
    Point* normal = scratchPoints;
    for (int i = 0; i < nodeCount; ++i) {
      normal[i] = {-sinf(nodes[i].yaw), cosf(nodes[i].yaw)};
      offset[i] = 0;
      // Body half width, cone radius and tracking reserve, plus nose overhang in tight corners.
      maxOff[i] = bound(nodes[i].halfWidth - 1.30f - 1.2f * fabsf(nodes[i].curvature), 0.15f, 1.6f);
      nodes[i].racing = nodes[i].center;
    }

    // Minimum curvature: projected over-relaxation on squared second differences. Coarse strides
    // first, so long corners converge in few sweeps.
    for (int stride = 4; stride >= 1; stride /= 2) {
      for (int sweep = 0; sweep < 60; ++sweep) {
        for (int i = 0; i < nodeCount; ++i) {
          const Point p1 = nodes[(i + nodeCount - stride) % nodeCount].racing;
          const Point n1 = nodes[(i + stride) % nodeCount].racing;
          const Point p2 = nodes[(i + nodeCount - 2 * stride) % nodeCount].racing;
          const Point n2 = nodes[(i + 2 * stride) % nodeCount].racing;
          const float dx = (4 * (p1.x + n1.x) - (p2.x + n2.x)) / 6 - nodes[i].center.x;
          const float dy = (4 * (p1.y + n1.y) - (p2.y + n2.y)) / 6 - nodes[i].center.y;
          const float desired = dx * normal[i].x + dy * normal[i].y;
          offset[i] = bound(offset[i] + 1.3f * (desired - offset[i]), -maxOff[i], maxOff[i]);
          nodes[i].racing = {nodes[i].center.x + normal[i].x * offset[i],
                             nodes[i].center.y + normal[i].y * offset[i]};
        }
      }
    }

    // Recompute stations, tangents, and signed Menger curvatures along the optimized racing line.
    trackLength = 0;
    for (int i = 0; i < nodeCount; ++i) {
      nodes[i].station = trackLength;
      const Point a = nodes[(i + nodeCount - 1) % nodeCount].racing;
      const Point b = nodes[i].racing;
      const Point c = nodes[(i + 1) % nodeCount].racing;
      trackLength += length(difference(c, b));
      nodes[i].yaw = atan2f(c.y - a.y, c.x - a.x);

      const Point ab = difference(b, a), bc = difference(c, b), ac = difference(c, a);
      const float denom = fmaxf(0.1f, length(ab) * length(bc) * length(ac));
      nodes[i].curvature = 2.0f * (ab.x * bc.y - ab.y * bc.x) / denom;
    }
  }

  // Closed-loop forward-backward velocity profile using EV power curve, aero drag/downforce, and friction circle.
  void computeSpeedProfile() {
    if (nodeCount < 16) return;
    constexpr float topSpeed = 45.0f;      // Above the drag-limited speed on these tracks
    constexpr float share = 0.94f;         // Lateral grip used in corners
    constexpr float baseLatGrip = share * 1.45f * 9.81f;
    constexpr float aeroLatFactor = share * 1.45f * 0.6125f * 2.4f / Vehicle::mass;

    for (int i = 0; i < nodeCount; ++i) {
      const float kPrev = fabsf(nodes[(i + nodeCount - 1) % nodeCount].curvature);
      const float kCurr = fabsf(nodes[i].curvature);
      const float kNext = fabsf(nodes[(i + 1) % nodeCount].curvature);
      const float effK = fmaxf(0.0f, fmaxf(kCurr, 0.88f * fmaxf(kPrev, kNext)) - 0.002f);
      if (effK <= aeroLatFactor + 1e-4f) {
        nodes[i].speed = topSpeed;
      } else {
        nodes[i].speed = fminf(topSpeed, sqrtf(baseLatGrip / (effK - aeroLatFactor)));
      }
    }

    // Two cyclic forward passes (motor traction + aero drag + friction circle).
    for (int pass = 0; pass < 2; ++pass) {
      for (int i = 0; i < nodeCount; ++i) {
        const int next = (i + 1) % nodeCount;
        const float ds = length(difference(nodes[next].racing, nodes[i].racing));
        const float v = nodes[i].speed;
        const float pressure = 0.6125f * v * v;
        const float load = Vehicle::mass * 9.81f + pressure * 2.4f;
        const float resist = 1.1f * pressure + 0.015f * load;
        const float grip = 0.97f * 1.45f * load;
        const float latForce = fminf(0.99f * grip, Vehicle::mass * v * v * fabsf(nodes[i].curvature));
        const float availForce = sqrtf(fmaxf(0.0f, grip * grip - latForce * latForce));
        const float motorForce = fminf(3300.0f, 80000.0f * Vehicle::efficiency / fmaxf(v, 1.0f));
        const float netAccel = fmaxf(0.0f, (fminf(motorForce, availForce) - resist) / Vehicle::mass);
        const float vNext = sqrtf(v * v + 2.0f * netAccel * ds);
        nodes[next].speed = fminf(nodes[next].speed, vNext);
      }
    }

    // Two cyclic backward passes (braking + aero drag + friction circle with safety reserve).
    for (int pass = 0; pass < 2; ++pass) {
      for (int i = nodeCount - 1; i >= 0; --i) {
        const int prev = (i + nodeCount - 1) % nodeCount;
        const float ds = length(difference(nodes[i].racing, nodes[prev].racing));
        const float v = nodes[i].speed;
        const float pressure = 0.6125f * v * v;
        const float load = Vehicle::mass * 9.81f + pressure * 2.4f;
        const float resist = 1.1f * pressure + 0.015f * load;
        const float grip = 0.91f * 1.45f * load;
        const float maxK = fmaxf(fabsf(nodes[prev].curvature), fabsf(nodes[i].curvature));
        const float latForce = fminf(0.98f * grip, Vehicle::mass * v * v * maxK);
        const float brakeForce = sqrtf(fmaxf(0.0f, grip * grip - latForce * latForce)) + 0.7f * resist;
        const float decel = brakeForce / Vehicle::mass;
        const float vPrev = sqrtf(v * v + 2.0f * decel * ds);
        nodes[prev].speed = fminf(nodes[prev].speed, vPrev);
      }
    }
  }
};
