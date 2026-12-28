#pragma once

#include "Odometry.h"
#include "TrackMap.h"

enum class Mission : uint8_t { free, laps, acceleration, skidpad };

// The rules fix the tracks of Acceleration and Skidpad. The line to drive is therefore known from the start and
// the cones only tell where the car is on it. Every cone has a known distance to a line or a circle.
// Frame: origin in the middle of the start line (Acceleration) or of the crossing (Skidpad), x forward.
class KnownLayout {
 public:
  bool active() const { return mission == Mission::acceleration || mission == Mission::skidpad; }

  // Returns the pose of the car at the start.
  Pose2D begin(Mission wanted) {
    mission = wanted;
    along = 0;
    halfWidth = 2;
    return {mission == Mission::skidpad ? -entry : 0, 0, 0};
  }

  // Least squares correction of the pose. The odometry of one scan has a small, known uncertainty.
  void correct(Pose2D& pose, const Point* cones, int count) {
    Pose2D fit = pose;
    for (int round = 0; round < 2; ++round) {
      // Normal equations for dx, dy, dyaw, starting with the trust in the odometry
      float a[3][3] = {{900, 0, 0}, {0, 900, 0}, {0, 0, 30000}};
      float b[3] = {900 * (pose.x - fit.x), 900 * (pose.y - fit.y), 30000 * angleDelta(pose.yaw, fit.yaw)};
      const float c = cosf(fit.yaw), s = sinf(fit.yaw);
      float width = 0;
      int walls = 0;
      for (int i = 0; i < count; ++i) {
        const Point p = cones[i];
        if (p.x * p.x + p.y * p.y > 14.0f * 14.0f) continue;
        const Point arm = {c * p.x - s * p.y, s * p.x + c * p.y};
        Point normal = {};
        const float off = distanceTo({fit.x + arm.x, fit.y + arm.y}, normal);
        if (fabsf(off) > 0.8f) continue;
        const float j[3] = {normal.x, normal.y, -normal.x * arm.y + normal.y * arm.x};
        const float trust = 100.0f / (1 + off * off / 0.04f);  // 0.1 m per cone, less for outliers
        for (int m = 0; m < 3; ++m) {
          for (int n = 0; n < 3; ++n) a[m][n] += trust * j[m] * j[n];
          b[m] -= trust * j[m] * off;
        }
        width += fabsf(fit.y + arm.y);
        ++walls;
      }
      // The rules only give the least width of the Acceleration lane.
      if (mission == Mission::acceleration && walls >= 4) halfWidth += 0.1f * (width / walls - halfWidth);
      for (int m = 0; m < 3; ++m) {
        for (int n = m + 1; n < 3; ++n) {
          const float f = a[n][m] / a[m][m];
          for (int k = m; k < 3; ++k) a[n][k] -= f * a[m][k];
          b[n] -= f * b[m];
        }
      }
      const float yaw = b[2] / a[2][2];
      const float y = (b[1] - a[1][2] * yaw) / a[1][1];
      const float x = (b[0] - a[0][1] * y - a[0][2] * yaw) / a[0][0];
      fit = {fit.x + bound(x, -0.5f, 0.5f), fit.y + bound(y, -0.5f, 0.5f), fit.yaw + bound(yaw, -0.1f, 0.1f)};
    }
    pose = {fit.x, fit.y, angleDelta(fit.yaw, 0)};
  }

  // Reference for the line controller at a pose. grip: friction that may be planned with.
  TrackMap::Reference reference(const Pose2D& pose, float speed, float grip) {
    // Only look a little ahead for the nearest point, because the line of the Skidpad crosses itself.
    float best = 1e9f, at = along;
    for (float s = along > 1 ? along - 1 : 0; s < along + 4; s += 0.1f) {
      const Pose2D p = line(s);
      const float d = (p.x - pose.x) * (p.x - pose.x) + (p.y - pose.y) * (p.y - pose.y);
      if (d < best) {
        best = d;
        at = s;
      }
    }
    along = at;
    const Pose2D p = line(along);
    const float ds = fmaxf(0.6f, 0.08f * speed), v = plannedSpeed(along, grip), next = plannedSpeed(along + ds, grip);
    TrackMap::Reference out;
    out.lateral = (pose.y - p.y) * cosf(p.yaw) - (pose.x - p.x) * sinf(p.yaw);
    out.heading = angleDelta(pose.yaw, p.yaw);
    out.curvature = curvature(along + (0.03f + Vehicle::profile().yawTime) * speed);
    out.speed = v;
    out.accel = (next * next - v * v) / (2 * ds);
    return out;
  }

  Pose2D line(float s) const {
    if (mission == Mission::acceleration) return {s, 0, 0};
    if (s < entry) return {s - entry, 0, 0};
    s -= entry;
    if (s >= 4 * lap) return {s - 4 * lap, 0, 0};
    const float side = s < 2 * lap ? 1 : -1, angle = s / radius;
    return {radius * sinf(angle), side * radius * (1 - cosf(angle)), angleDelta(side * angle, 0)};
  }

  float progress() const { return along; }
  bool launching() const { return mission == Mission::acceleration && along < finish(); }
  bool arrived() const { return along > finish() + 1; }

 private:
  static constexpr float radius = 9.125f, inner = 7.475f, outer = 10.775f, lane = 1.65f;
  static constexpr float lap = 2 * 3.14159265f * radius, entry = 15;

  Mission mission = Mission::free;
  float along = 0, halfWidth = 2;

  float finish() const { return mission == Mission::acceleration ? 75 : entry + 4 * lap; }
  float stop() const { return finish() + (mission == Mission::acceleration ? 45.0f : 14.5f); }

  // Signed distance of a cone to the nearest place where the layout has cones, with its gradient.
  float distanceTo(Point p, Point& normal) const {
    float best = 1e9f;
    const auto offer = [&](float distance, Point direction) {
      if (fabsf(distance) >= fabsf(best)) return;
      best = distance;
      normal = direction;
    };
    const float side = p.y < 0 ? -1 : 1;
    if (mission == Mission::acceleration) {
      offer(p.y - side * halfWidth, {0, 1});
      return best;
    }
    if (fabsf(p.x) > 6.5f) offer(p.y - side * lane, {0, 1});
    for (int k = -1; k <= 1; k += 2) {
      const Point d = {p.x, p.y - k * radius};
      const float r = fmaxf(0.1f, length(d));
      offer(r - inner, {d.x / r, d.y / r});
      offer(r - outer, {d.x / r, d.y / r});
    }
    return best;
  }

  // Curvature of the line, with ramps where it steps.
  float curvature(float s) const {
    if (mission == Mission::acceleration) return 0;
    float sum = 0;
    for (int i = -4; i <= 4; ++i) {
      const float t = s + 0.4f * i - entry;
      sum += t < 0 || t > 4 * lap ? 0 : (t < 2 * lap ? 1 : -1);
    }
    return sum / (9 * radius);
  }

  static float brakeTo(float target, float distance, float decel) {
    return sqrtf(target * target + 2 * decel * fmaxf(0, distance));
  }

  float plannedSpeed(float s, float grip) const {
    const VehicleProfile& car = Vehicle::profile();
    const float decel = 0.6f * grip * car.lengthGrip * 9.81f;
    float v = fminf(car.topSpeed, brakeTo(0, stop() - s, decel));
    if (mission == Mission::acceleration) return v;
    // The second lap on each side is timed. Go easy where the steering has to change.
    const float side = grip * 9.81f / fmaxf(0.02f, 1 / radius - grip * 0.6125f * car.liftArea / car.mass);
    const float timed = sqrtf(car.lateralShare * side), easy = sqrtf(0.62f * car.lateralShare * side);
    const float t = s - entry;
    if (t < 0) return fminf(v, brakeTo(easy, -t, decel));
    for (int half = 0; half < 2; ++half) {
      const float start = half * 2 * lap;
      if (t >= start && t < start + 6) return fminf(v, easy);
      if (t >= start && t < start + 2 * lap) {
        // Gain speed over the first lap, and give it up just before the change of side.
        const float gained = sqrtf(easy * easy + 2 * 1.5f * (t - start - 6));
        const float end = half ? timed : brakeTo(easy, start + 2 * lap - t, 0.35f * decel);
        return fminf(v, fminf(timed, fminf(gained, end)));
      }
    }
    return v;
  }
};
