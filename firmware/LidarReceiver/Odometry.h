#pragma once

#include <stdint.h>
#include <string.h>
#include "LidarDecoder.h"
#include "Vehicle.h"

struct TrackedCone {
  Point pos;
  int8_t side;  // -1 left, +1 right, 0 unknown
  uint8_t age;
  float evidence;  // Collected over the scans, positive for a cone
};

struct Pose2D {
  float x, y, yaw;
};

class Odometry {
 public:
  static constexpr int maxCones = 64;

  Vehicle vehicle;
  MotionFilter sensors;
  bool sensing = false;  // The last scan came with motion samples
  uint64_t confirmed = 0;  // Cones of the last scan that the one before showed as well
  float evidence[maxCones] = {};  // For each cone of the last update
  bool fused = false;    // They were good enough to measure the motion. If not, model and LiDAR do it alone.
  Pose2D pose = {};
  float distance = 0;
  float requestedBend = 0;  // Mean curvature the steering asked for in the last update, without tyre slip
  float elapsed = 0;        // Duration of the last update, s

  void reset() {
    vehicle = {};
    sensors.reset();
    pose = {};
    distance = requestedBend = elapsed = 0;
    previousCount = 0;
    previousTime = 0;
    initialized = false;
  }

  // The next scan starts a new session.
  void restart() { initialized = false; }

  // Restart mapping from the current position without losing speed or tracked cones.
  void rebase() {
    pose = {};
    distance = 0;
  }

  // Updates vehicle speed, global 2D pose, propagates Left/Right cone labels, and retains occluded cones.
  int update(const LidarScan& scan, Point (&cones)[maxCones], int8_t (&sides)[maxCones], int detectedCount,
             const float* looks,
             const Input (&replies)[3], float latency, bool& sessionReset) {
    const uint32_t time = scan.milliseconds;
    sessionReset = false;
    // The first look decides alone, with some goodwill: a missed cone is worse than a wrong one.
    for (int i = 0; i < detectedCount; ++i) evidence[i] = looks[i] + 1.5f;
    sensing = scan.hasMotion;
    memset(sides, 0, sizeof(sides));
    uint8_t nextAge[maxCones] = {};

    // Rewound simulation clock (or time == 0) signals a new run or track reset, even if packet 0 dropped.
    if (!initialized || !time || time < previousTime) {
      reset();
      initialized = true;
      sessionReset = true;
      previousTime = time;
      for (int i = 0; sensing && i < motionSamples; ++i) sensors.update(scan.motion[i], 0, 0);
      savePrevious(cones, sides, nextAge, detectedCount);
      return detectedCount;
    }

    const float rawDt = (time - previousTime) * 0.001f;
    // Integrate true elapsed simulation time in fine substeps without wiping global SLAM pose or map.
    if (rawDt > 0.45f) previousCount = 0;
    const float dt = fminf(rawDt, 1.2f);
    elapsed = dt;
    requestedBend = 0;

    int count = detectedCount;
    confirmed = 0;
    if (dt > 0) {
      const float initialSpeed = vehicle.speed;
      vehicle.position = {};
      vehicle.yaw = 0;
      sensors.begin();
      const int measured = int(lroundf(dt / motionStep));
      int consumed = 0;
      const int substeps = dt > 0.06f ? int(fminf(96.0f, ceilf(dt / 0.01f))) : 6;
      const float subDt = dt / substeps;
      for (int i = 0; i < substeps; ++i) {
        // The reply to the previous scan only reached the car after the link latency.
        const float since = (i + 0.5f) * subDt;
        const int newest = since < latency ? 1 : 0;
        Input active = replies[newest];
        active.steering = replies[newest + Vehicle::profile().steerScansLate].steering;
        vehicle.advance(since >= 0.20f ? fullBrake : active, subDt);
        requestedBend += vehicle.asked / substeps;
        // Feed the samples of this substep. Older ones than the packet holds are replaced by its first.
        while (sensing && consumed < measured && (consumed + 1) * motionStep <= (i + 1) * subDt + 1e-4f) {
          const int index = motionSamples - measured + consumed++;
          sensors.update(scan.motion[index < 0 ? 0 : index], vehicle.steering, active.throttle - active.brake);
        }
      }
      fused = sensing && sensors.imuGood;
      if (fused) {
        // Measured motion replaces the one that the model expected from the commands.
        vehicle.speed = sensors.speed;
        vehicle.position = sensors.position;
        vehicle.yaw = sensors.yaw;
        vehicle.asked = sensors.speed > 3 ? sensors.yawRate / sensors.speed : vehicle.asked;
      }
      const float predictedSpeed = vehicle.speed;
      Point relPos = vehicle.position;
      float relYaw = vehicle.yaw;

      float lidarYaw = relYaw;
      if (previousCount >= 4 && detectedCount >= 4) {
        int matchForCurr[maxCones];
        bool prevUsed[maxCones] = {};

        // Two-iteration weighted 2D Procrustes (SVD/ICP) scan registration.
        for (int iter = 0; iter < 2; ++iter) {
          const float gateRadius = iter == 0 ? 0.90f : 0.52f;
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
            const float alpha = fused ? 0.2f : (matches >= 7 ? 0.65f : 0.45f);
            lidarYaw = icpYaw;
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
        if (fused) {
          sensors.compare(measuredSpeed, lidarYaw, dt);
          vehicle.speed = sensors.speed;
        } else {
          vehicle.speed = fmaxf(0.0f, predictedSpeed + 0.40f * bound(measuredSpeed - predictedSpeed, -2.5f, 2.5f));
          sensors.speed = vehicle.speed;
        }

        // Retain briefly occluded cones (with their Left/Right labels!) in the current sensor frame.
        const float c = cosf(relYaw), s = sinf(relYaw);
        int matchedCount = 0;
        for (int i = 0; i < detectedCount; ++i) {
          if (matchForCurr[i] < 0) continue;
          ++matchedCount;
          evidence[i] = bound(0.92f * previous[matchForCurr[i]].evidence + looks[i], -12, 12);
          confirmed |= uint64_t(1) << i;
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
            evidence[count] = previous[j].evidence;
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
  bool initialized = false;

  void savePrevious(const Point (&cones)[maxCones], const int8_t (&sides)[maxCones],
                    const uint8_t (&ages)[maxCones], int count) {
    previousCount = count;
    for (int i = 0; i < count; ++i) {
      previous[i] = {cones[i], sides[i], ages[i], evidence[i]};
    }
  }
};
