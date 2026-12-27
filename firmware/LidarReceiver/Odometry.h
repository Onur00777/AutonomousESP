#pragma once

#include <stdint.h>
#include <string.h>
#include "Vehicle.h"

struct TrackedCone {
  Point pos;
  int8_t side;  // -1 left, +1 right, 0 unknown
  uint8_t age;
};

struct Pose2D {
  float x = 0, y = 0, yaw = 0;
};

class Odometry {
 public:
  static constexpr int maxCones = 64;

  Vehicle vehicle;
  Pose2D pose;
  float distance = 0;

  void reset() {
    vehicle = {};
    pose = {};
    distance = 0;
    previousCount = 0;
    previousTime = 0;
  }

  // Updates vehicle speed, global 2D pose, propagates Left/Right cone labels, and retains occluded cones.
  int update(uint32_t time, Point (&cones)[maxCones], int8_t (&sides)[maxCones], int detectedCount,
             int16_t lastSteer, uint16_t lastThrottle, uint16_t lastBrake) {
    const float dt = (time - previousTime) * 0.001f;
    memset(sides, 0, sizeof(sides));
    uint8_t nextAge[maxCones] = {};

    if (!time || dt > 0.25f) {
      reset();
      previousTime = time;
      savePrevious(cones, sides, nextAge, detectedCount);
      return detectedCount;
    }

    int count = detectedCount;
    if (dt > 0) {
      const float initialSpeed = vehicle.speed;
      vehicle.position = {};
      vehicle.yaw = 0;
      for (int i = 0; i < 6; ++i) {
        vehicle.advance(lastSteer * 0.001f * Vehicle::maxSteering,
                        lastThrottle * 0.001f, lastBrake * 0.001f, dt / 6.0f);
      }
      const float predictedSpeed = vehicle.speed;
      Point relPos = vehicle.position;
      float relYaw = vehicle.yaw;

      if (previousCount >= 4 && detectedCount >= 4) {
        int matchForCurr[maxCones];
        bool prevUsed[maxCones] = {};

        // Two-iteration weighted 2D Procrustes (SVD/ICP) scan registration.
        for (int iter = 0; iter < 2; ++iter) {
          const float gateRadius = iter == 0 ? 0.72f : 0.48f;
          const float c = cosf(relYaw), s = sinf(relYaw);
          memset(prevUsed, 0, sizeof(prevUsed));
          for (int i = 0; i < detectedCount; ++i) matchForCurr[i] = -1;

          Point weightedOld = {}, weightedNew = {};
          float weightSum = 0;
          int matches = 0;

          for (int i = 0; i < detectedCount; ++i) {
            const Point p = cones[i];
            const Point expected = {relPos.x + c * p.x - s * p.y, relPos.y + s * p.x + c * p.y};
            float nearest = gateRadius;
            int best = -1;
            for (int j = 0; j < previousCount; ++j) {
              if (prevUsed[j]) continue;
              if (sides[i] && previous[j].side && sides[i] != previous[j].side) continue;
              const float d = length(difference(expected, previous[j].pos));
              if (d < nearest) {
                nearest = d;
                best = j;
              }
            }
            if (best < 0) continue;
            prevUsed[best] = true;
            matchForCurr[i] = best;
            if (previous[best].side) sides[i] = previous[best].side;

            // Closer cones have much lower 1-degree ray quantization error.
            const float r2 = p.x * p.x + p.y * p.y;
            const float w = 1.0f / (1.0f + 0.06f * r2);
            weightedNew.x += w * p.x;
            weightedNew.y += w * p.y;
            weightedOld.x += w * previous[best].pos.x;
            weightedOld.y += w * previous[best].pos.y;
            weightSum += w;
            ++matches;
          }

          if (matches >= 4 && weightSum > 1e-4f) {
            const Point meanNew = {weightedNew.x / weightSum, weightedNew.y / weightSum};
            const Point meanOld = {weightedOld.x / weightSum, weightedOld.y / weightSum};
            float dot = 0, cross = 0;
            for (int i = 0; i < detectedCount; ++i) {
              const int j = matchForCurr[i];
              if (j < 0) continue;
              const Point p = cones[i], q = previous[j].pos;
              const float r2 = p.x * p.x + p.y * p.y;
              const float w = 1.0f / (1.0f + 0.06f * r2);
              const float nx = p.x - meanNew.x, ny = p.y - meanNew.y;
              const float ox = q.x - meanOld.x, oy = q.y - meanOld.y;
              dot += w * (nx * ox + ny * oy);
              cross += w * (nx * oy - ny * ox);
            }
            const float icpYaw = atan2f(cross, dot);
            const float cy = cosf(icpYaw), sy = sinf(icpYaw);
            const Point icpPos = {meanOld.x - (cy * meanNew.x - sy * meanNew.y),
                                  meanOld.y - (sy * meanNew.x + cy * meanNew.y)};

            // EKF-style innovation gating and fusion with kinematic prediction.
            const float alpha = matches >= 7 ? 0.65f : 0.45f;
            const float yawInnov = bound(angleDelta(icpYaw, vehicle.yaw), -0.14f, 0.14f);
            const float dxInnov = bound(icpPos.x - vehicle.position.x, -0.35f, 0.35f);
            const float dyInnov = bound(icpPos.y - vehicle.position.y, -0.25f, 0.25f);
            relYaw = vehicle.yaw + alpha * yawInnov;
            relPos = {vehicle.position.x + alpha * dxInnov, vehicle.position.y + alpha * dyInnov};
          }
        }

        // Low-noise fused velocity update using arc displacement + kinematic half-step delta.
        const float stepDist = hypotf(relPos.x, relPos.y);
        const float halfTurn = 0.5f * fabsf(relYaw);
        const float arcScale = halfTurn > 0.02f ? (halfTurn / sinf(halfTurn)) : 1.0f;
        const float arcDist = stepDist * arcScale;
        const float measuredSpeed = arcDist / dt + 0.5f * (predictedSpeed - initialSpeed);
        vehicle.speed = fmaxf(0.0f, predictedSpeed + 0.40f * bound(measuredSpeed - predictedSpeed, -2.5f, 2.5f));

        // Retain briefly occluded cones (with their Left/Right labels!) in the current sensor frame.
        const float c = cosf(relYaw), s = sinf(relYaw);
        int matchedCount = 0;
        for (int i = 0; i < detectedCount; ++i) {
          if (matchForCurr[i] >= 0) ++matchedCount;
        }
        if (matchedCount >= 4) {
          for (int j = 0; j < previousCount && count < maxCones; ++j) {
            if (prevUsed[j] || previous[j].age >= 15) continue;
            const Point q = difference(previous[j].pos, relPos);
            const Point local = {c * q.x + s * q.y, c * q.y - s * q.x};
            if (local.x < -2.0f || length(local) > 15.0f) continue;
            cones[count] = local;
            sides[count] = previous[j].side;
            nextAge[count] = previous[j].age + 1;
            ++count;
          }
        }
      }

      // Integrate relative motion into global 2D pose.
      const float cp = cosf(pose.yaw), sp = sinf(pose.yaw);
      pose.x += cp * relPos.x - sp * relPos.y;
      pose.y += sp * relPos.x + cp * relPos.y;
      pose.yaw = angleDelta(pose.yaw + relYaw, 0.0f);
      distance += hypotf(relPos.x, relPos.y);
    }

    previousTime = time;
    savePrevious(cones, sides, nextAge, count);
    return count;
  }

  // Feed back newly classified Left (-1) and Right (+1) gate cones into persistent short-term memory.
  void updateSides(const int8_t (&sides)[maxCones], int count) {
    const int n = count < previousCount ? count : previousCount;
    for (int i = 0; i < n; ++i) {
      if (sides[i]) previous[i].side = sides[i];
    }
  }

 private:
  TrackedCone previous[maxCones] = {};
  int previousCount = 0;
  uint32_t previousTime = 0;

  void savePrevious(const Point (&cones)[maxCones], const int8_t (&sides)[maxCones],
                    const uint8_t (&ages)[maxCones], int count) {
    previousCount = count;
    for (int i = 0; i < count; ++i) {
      previous[i] = {cones[i], sides[i], ages[i]};
    }
  }
};
