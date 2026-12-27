#pragma once

#include "Corridor.h"
#include "LidarDecoder.h"

struct Command {
  int16_t steering;
  uint16_t throttle, brake;
  Point target;
  uint16_t cones;
  float speed, targetSpeed;
  Point line[Corridor::capacity];
};

class Driver {
 public:
  Command drive(const LidarScan& scan) {
    // +x forward, +y right. No vehicle pose or speed is supplied by the simulator.
    const int hits = cluster(scan);
    const int count = estimateMotion(scan.milliseconds, hits);
    if (!scan.milliseconds) corridor.observedWidth = 4.5f;
    corridor.build(cones, count);
    Command result = {};
    result.cones = hits;
    result.speed = vehicle.speed;
    result.brake = 1000;
    for (int i = 0; i < corridor.count; ++i) result.line[i] = corridor.gates[i].line;
    if (corridor.count) {
      const float bend = fabsf(corridor.gates[0].bend);
      const float lookahead = bound((3.4f + 0.25f * vehicle.speed) / (1 + 4 * bend), 2.8f, 7);
      result.target = corridor.aim(lookahead);
      const Point goal = result.target;
      const float curvature = 2 * goal.y / fmaxf(1, goal.x * goal.x + goal.y * goal.y);
      const float steer = atanf(Vehicle::wheelbase * curvature);
      const float limit = fminf(corridor.speed, sqrtf(10.5f / fmaxf(0.001f, fabsf(curvature))));
      chooseControl(result, steer, limit, count);
    }
    last = result;
    return result;
  }

 private:
  Point cones[64], previous[64];
  uint8_t age[64] = {};
  int previousCount = 0;
  uint32_t previousTime = 0;
  Vehicle vehicle;
  Command last = {};
  Corridor corridor;

  int estimateMotion(uint32_t time, int count) {
    const float dt = (time - previousTime) * 0.001f;
    uint8_t nextAge[64] = {};
    if (!time || dt > 0.25f) vehicle = {};
    else if (dt > 0 && previousCount) {
      const float initialSpeed = vehicle.speed;
      vehicle.position = {};
      vehicle.yaw = 0;
      for (int i = 0; i < 6; ++i) {
        vehicle.advance(last.steering * 0.001f * Vehicle::maxSteering,
                        last.throttle * 0.001f, last.brake * 0.001f, dt / 6);
      }
      // Match the current cone clusters against the predicted previous sensor frame.
      const float c = cosf(vehicle.yaw), s = sinf(vehicle.yaw);
      Point oldMean = {}, newMean = {};
      float dot = 0, cross = 0;
      int matches = 0;
      bool seen[64] = {};
      for (int i = 0; i < count; ++i) {
        const Point p = cones[i];
        const Point expected = {vehicle.position.x + c * p.x - s * p.y,
                                vehicle.position.y + s * p.x + c * p.y};
        float nearest = 0.55f;
        int best = -1;
        for (int j = 0; j < previousCount; ++j) {
          const float d = length(difference(expected, previous[j]));
          if (d < nearest) {
            nearest = d;
            best = j;
          }
        }
        if (best < 0) continue;
        seen[best] = true;
        const Point q = previous[best];
        dot += p.x * q.x + p.y * q.y;
        cross += p.x * q.y - p.y * q.x;
        oldMean.x += q.x;
        oldMean.y += q.y;
        newMean.x += p.x;
        newMean.y += p.y;
        ++matches;
      }
      if (matches >= 4) {
        dot -= (newMean.x * oldMean.x + newMean.y * oldMean.y) / matches;
        cross -= (newMean.x * oldMean.y - newMean.y * oldMean.x) / matches;
        const float yaw = atan2f(cross, dot);
        const float travel = (oldMean.x - cosf(yaw) * newMean.x + sinf(yaw) * newMean.y) / matches;
        const float measured = 2 * travel / dt - initialSpeed;
        vehicle.speed = fmaxf(0, vehicle.speed + 0.15f * bound(measured - vehicle.speed, -2, 2));
        // Keep briefly occluded cones in the current sensor frame, bounded by age and range.
        for (int i = 0; i < previousCount && count < 64; ++i) {
          if (seen[i] || age[i] >= 15) continue;
          const Point q = difference(previous[i], vehicle.position);
          const Point local = {c * q.x + s * q.y, c * q.y - s * q.x};
          if (local.x < -2 || length(local) > 15) continue;
          cones[count] = local;
          nextAge[count++] = age[i] + 1;
        }
      }
    }
    previousTime = time;
    previousCount = count;
    memcpy(previous, cones, count * sizeof(Point));
    memcpy(age, nextAge, count);
    return count;
  }

  float trackingError(Point p) const {
    Point start = {};
    float best = 1000;
    for (int i = 0; i < corridor.count; ++i) {
      const Point end = corridor.gates[i].line;
      const Point d = difference(end, start), v = difference(p, start);
      const float t = bound((d.x * v.x + d.y * v.y) / fmaxf(0.01f, d.x * d.x + d.y * d.y), 0, 1);
      const float dx = v.x - d.x * t, dy = v.y - d.y * t;
      best = fminf(best, dx * dx + dy * dy);
      start = end;
    }
    return best;
  }

  void chooseControl(Command& result, float steer, float limit, int count) const {
    const float biases[] = {0, -0.035f, 0.035f, -0.075f, 0.075f};
    float best = 1e9f;
    // Receding horizon: evaluate steering and speed candidates, apply just the first command.
    for (float bias : biases) {
      const float angle = bound(steer + bias, -Vehicle::maxSteering, Vehicle::maxSteering);
      for (int option = 0; option < 3; ++option) {
        const float target = fmaxf(2, limit - option * 1.4f);
        Vehicle predicted = vehicle;
        predicted.position = {};
        predicted.yaw = 0;
        float cost = 12 * bias * bias + 0.7f * option;
        float firstThrottle = 0, firstBrake = 0;
        for (int step = 0; step < 7; ++step) {
          const float demand = (target - predicted.speed) * 0.48f + 0.025f;
          const float throttle = bound(demand, 0, 1);
          const float brake = bound(-demand, 0, 1);
          if (!step) {
            firstThrottle = throttle;
            firstBrake = brake;
          }
          predicted.advance(angle, throttle, brake, 0.1f);
          cost += 3 * trackingError(predicted.position);
          const float c = cosf(predicted.yaw), s = sinf(predicted.yaw);
          for (int i = 0; i < count; ++i) {
            const Point d = difference(cones[i], predicted.position);
            const float along = c * d.x + s * d.y;
            if (along < -1.1f || along > 2.6f) continue;
            const float clearance = fabsf(c * d.y - s * d.x) - 1.12f;
            if (clearance < 0.4f) cost += 30 * (0.4f - clearance) * (0.4f - clearance);
          }
        }
        if (cost < best) {
          best = cost;
          result.steering = lroundf(1000 * angle / Vehicle::maxSteering);
          result.throttle = lroundf(1000 * firstThrottle);
          result.brake = lroundf(1000 * firstBrake);
          result.targetSpeed = target;
        }
      }
    }
  }

  int cluster(const LidarScan& scan) {
    int count = 0, last = -10, hits = 0;
    Point sum = {}, previous = {};
    // Start behind the vehicle so a cone straddling 359/0 stays in one cluster.
    for (int i = 0; i <= 360; ++i) {
      const int degree = (i + 180) % 360;
      const uint16_t mm = i < 360 ? scan.distances[degree] : 0;
      if (!mm && i < 360) continue;
      const float angle = degree * 0.01745329252f;
      const float range = mm * 0.001f;
      const Point p = {range * cosf(angle), range * sinf(angle)};
      if (hits && (!mm || i - last > 2 || hypotf(p.x - previous.x, p.y - previous.y) > 0.35f)) {
        const float length = hypotf(sum.x, sum.y);
        if (length > 0 && count < 64) {
          // Approximate the cone centre from its visible face.
          const float scale = 1.0f / hits + 0.13f / length;
          cones[count++] = {sum.x * scale, sum.y * scale};
        }
        hits = 0;
        sum = {};
      }
      if (!mm) break;
      sum.x += p.x;
      sum.y += p.y;
      previous = p;
      last = i;
      ++hits;
    }
    return count;
  }
};
