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
    if (!scan.milliseconds) {
      corridor.observedWidth = 4.5f;
      filteredLimit = 0;
    }
    corridor.build(cones, count);
    Command result = {};
    result.cones = hits;
    result.speed = vehicle.speed;
    result.brake = 1000;
    for (int i = 0; i < corridor.count; ++i) result.line[i] = corridor.gates[i].line;
    if (corridor.count) {
      const float bend = fabsf(corridor.gates[0].bend);
      const float lookahead = bound((3.2f + 0.28f * vehicle.speed) / (1 + 4.2f * bend), 2.6f, 9.5f);
      result.target = corridor.aim(lookahead);
      const Point goal = result.target;
      const float curvature = 2 * goal.y / fmaxf(1, goal.x * goal.x + goal.y * goal.y);
      const float steer = atanf(Vehicle::wheelbase * curvature);
      const float effCurv = fmaxf(0.0f, fabsf(curvature) - 0.012f);
      const float latGrip = 12.6f + 0.0055f * vehicle.speed * vehicle.speed;
      const float curveCap = effCurv > 1e-4f ? sqrtf(latGrip / effCurv) : 60.0f;
      const float rawLimit = fminf(corridor.speed, curveCap);
      if (filteredLimit <= 0.1f || rawLimit <= filteredLimit) {
        filteredLimit = rawLimit;
      } else {
        // Bound upward recovery rate so 1-frame far-gate dropouts never cause gas-brake pumping.
        filteredLimit = fminf(rawLimit, fmaxf(vehicle.speed + 1.8f, filteredLimit + 0.55f));
      }
      float accelFF = 0.0f;
      if (corridor.count >= 2) {
        const float v0 = corridor.gates[0].speed;
        const float v1 = corridor.gates[1].speed;
        const float ds = fmaxf(1.5f, corridor.gates[1].station - corridor.gates[0].station);
        if (v1 > v0) accelFF = bound((v1 * v1 - v0 * v0) / (2.0f * ds), 0.0f, 6.0f);
      }
      chooseControl(result, steer, filteredLimit, bend, accelFF, count);
    }
    last = result;
    return result;
  }

 private:
  Point cones[64], previous[64];
  uint8_t age[64] = {};
  int previousCount = 0;
  uint32_t previousTime = 0;
  float filteredLimit = 0;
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
    if (corridor.count) {
      const Corridor::Gate& last = corridor.gates[corridor.count - 1];
      const Point v = difference(p, last.line);
      const float c = cosf(last.yaw), s = sinf(last.yaw);
      const float along = fmaxf(0.0f, v.x * c + v.y * s);
      const float dx = v.x - along * c, dy = v.y - along * s;
      best = fminf(best, dx * dx + dy * dy);
    }
    return best;
  }

  Point aimFromPose(Point pos, float yaw, float lookahead) const {
    Point start = {};
    int bestSeg = 0;
    float bestDist2 = 1e9f, bestProj = 0;
    for (int i = 0; i < corridor.count; ++i) {
      const Point end = corridor.gates[i].line;
      const Point d = difference(end, start), v = difference(pos, start);
      const float len2 = fmaxf(0.01f, d.x * d.x + d.y * d.y);
      const float t = bound((d.x * v.x + d.y * v.y) / len2, 0, 1);
      const float dx = v.x - d.x * t, dy = v.y - d.y * t;
      const float d2 = dx * dx + dy * dy;
      if (d2 < bestDist2) {
        bestDist2 = d2;
        bestSeg = i;
        bestProj = t;
      }
      start = end;
    }
    Point prev = bestSeg ? corridor.gates[bestSeg - 1].line : Point{0, 0};
    Point cur = {prev.x + (corridor.gates[bestSeg].line.x - prev.x) * bestProj,
                 prev.y + (corridor.gates[bestSeg].line.y - prev.y) * bestProj};
    float rem = lookahead;
    for (int i = bestSeg; i < corridor.count; ++i) {
      const Point end = corridor.gates[i].line;
      const Point delta = difference(end, cur);
      const float dist = length(delta);
      if (dist >= rem && dist > 1e-3f) {
        cur = {cur.x + delta.x * rem / dist, cur.y + delta.y * rem / dist};
        rem = 0;
        break;
      }
      cur = end;
      rem -= dist;
    }
    if (rem > 0 && corridor.count) {
      const Corridor::Gate& last = corridor.gates[corridor.count - 1];
      cur = {cur.x + rem * cosf(last.yaw), cur.y + rem * sinf(last.yaw)};
    }
    const Point rel = difference(cur, pos);
    const float c = cosf(yaw), s = sinf(yaw);
    return {c * rel.x + s * rel.y, c * rel.y - s * rel.x};
  }

  static void longitudinalControl(float target, float speed, float accelFF, float& throttle, float& brake) {
    const float pressure = 0.6125f * speed * speed;
    const float load = Vehicle::mass * 9.81f + pressure * 2.4f;
    const float resist = 1.1f * pressure + 0.015f * load;
    const float motor = fminf(3300.0f, 80000.0f * Vehicle::efficiency / fmaxf(speed, 0.1f));
    const float error = target - speed;
    if (error >= -0.15f) {
      // Torque-curve inverse feedforward (drag + rolling resistance + target acceleration).
      const float desiredAccel = fmaxf(0.0f, error * 4.8f + (error > 0.05f ? 0.5f * accelFF : 0.0f));
      const float desiredForce = resist + Vehicle::mass * desiredAccel;
      throttle = bound(desiredForce / motor, 0.0f, 1.0f);
      brake = 0.0f;
    } else if (error >= -0.85f) {
      // Coasting deadband avoids brake pumping on minor horizon or noise fluctuations.
      throttle = 0.0f;
      brake = 0.0f;
    } else {
      throttle = 0.0f;
      brake = bound((-error - 0.85f) * 0.65f, 0.0f, 1.0f);
    }
  }

  static float trailBrakeSteerLimit(float speed, float brake) {
    if (speed < 2.5f) return Vehicle::maxSteering;
    const float pressure = 0.6125f * speed * speed;
    const float load = Vehicle::mass * 9.81f + pressure * 2.4f;
    const float maxLatAccel = 1.45f * load / Vehicle::mass;
    // 91% lateral grip keeps nearly full turn rate while unlocking ~41% of tire grip for trail-braking.
    const float latShare = brake > 0.05f ? (1.0f - 0.09f * fminf(1.0f, brake * 1.2f)) : 0.99f;
    const float maxCurv = (latShare * maxLatAccel) / (speed * speed);
    return fminf(Vehicle::maxSteering, atanf(Vehicle::wheelbase * maxCurv));
  }

  void chooseControl(Command& result, float steer, float limit, float bend, float accelFF, int count) const {
    const float biases[] = {0, -0.035f, 0.035f, -0.075f, 0.075f};
    float best = 1e9f;
    // Receding horizon: evaluate steering and speed candidates along the corridor.
    for (float bias : biases) {
      for (int option = 0; option < 3; ++option) {
        const float target = fmaxf(2.5f, limit - option * 1.5f);
        Vehicle predicted = vehicle;
        predicted.position = {};
        predicted.yaw = 0;
        float cost = 12 * bias * bias + 1.1f * option;
        float firstThrottle = 0, firstBrake = 0, firstAngle = 0;
        for (int step = 0; step < 7; ++step) {
          float throttle = 0, brake = 0;
          longitudinalControl(target, predicted.speed, option ? 0.0f : accelFF, throttle, brake);
          float rawAngle = steer + bias;
          if (step > 0) {
            const float la = bound((3.2f + 0.28f * predicted.speed) / (1 + 4.2f * bend), 2.6f, 9.5f);
            const Point goal = aimFromPose(predicted.position, predicted.yaw, la);
            const float curv = 2 * goal.y / fmaxf(1.0f, goal.x * goal.x + goal.y * goal.y);
            const float decay = step < 3 ? 0.7f : 0.3f;
            rawAngle = atanf(Vehicle::wheelbase * curv) + bias * decay;
          }
          const float maxSteer = trailBrakeSteerLimit(predicted.speed, brake);
          const float stepAngle = bound(rawAngle, -maxSteer, maxSteer);
          if (!step) {
            firstAngle = stepAngle;
            firstThrottle = throttle;
            firstBrake = brake;
          }
          predicted.advance(stepAngle, throttle, brake, 0.1f);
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
          result.steering = lroundf(1000 * firstAngle / Vehicle::maxSteering);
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
