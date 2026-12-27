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

  // Refine vehicle global pose against mapped cone landmarks and propagate known Left/Right sides.
  void localize(Pose2D& pose, float travelled, const Point* cones, int8_t* sides, int detectedCount) const {
    if (landmarkCount < 4 || detectedCount < 4) return;
    const int iters = loopClosed ? 2 : 1;
    for (int iter = 0; iter < iters; ++iter) {
      const float gate = loopClosed ? (iter == 0 ? 0.85f : 0.52f) : 0.58f;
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
    if (travelled > 120.0f && nodeCount >= 40 && hypotf(pose.x, pose.y) < 12.0f && fabsf(pose.yaw) < 0.9f) {
      if (tryCloseLoop(pose, travelled, cones, sides, detectedCount)) return;
    }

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
  float lastNodeDist = -10.0f;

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

  bool tryCloseLoop(Pose2D& pose, float travelled, const Point* cones,
                    const int8_t* sides, int detectedCount) {
    if (detectedCount < 6) return false;
    Pose2D testPose = pose;
    int finalMatches = 0;
    float rmsError = 10.0f;

    // 3-iteration coarse-to-fine ICP against start-zone landmarks (firstDist < 30 m).
    const float gates[3] = {1.9f, 1.05f, 0.58f};
    for (int iter = 0; iter < 3; ++iter) {
      int matchLm[Odometry::maxCones];
      bool lmUsed[maxLandmarks] = {};
      Point sumLocal = {}, sumWorld = {};
      float weightSum = 0;
      int matches = 0;

      for (int i = 0; i < detectedCount; ++i) {
        matchLm[i] = -1;
        const Point p = cones[i];
        if (p.x < -1.0f || length(p) > 14.2f) continue;
        const Point worldPred = localToWorld(testPose, p);
        float bestDist = gates[iter];
        int best = -1;
        for (int j = 0; j < landmarkCount; ++j) {
          const Landmark& lm = landmarks[j];
          if (lmUsed[j] || lm.firstDist > 30.0f || lm.obs < 2) continue;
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

      if (matches < 6 || weightSum < 1e-4f) return false;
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
      testPose.yaw = atan2f(cross, dot);
      const float cy = cosf(testPose.yaw), sy = sinf(testPose.yaw);
      testPose.x = meanWorld.x - (cy * meanLocal.x - sy * meanLocal.y);
      testPose.y = meanWorld.y - (sy * meanLocal.x + cy * meanLocal.y);

      float err2 = 0;
      for (int i = 0; i < detectedCount; ++i) {
        const int j = matchLm[i];
        if (j < 0) continue;
        const Point d = difference(localToWorld(testPose, cones[i]), landmarks[j].pos);
        err2 += d.x * d.x + d.y * d.y;
      }
      finalMatches = matches;
      rmsError = sqrtf(err2 / matches);
    }

    if (finalMatches < 6 || rmsError > 0.28f) return false;
    // Require vehicle to actually be near the start gate along the start corridor.
    if (testPose.x < -9.0f || testPose.x > 6.0f || fabsf(testPose.y) > 3.2f || fabsf(testPose.yaw) > 0.55f) {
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
  }
};
