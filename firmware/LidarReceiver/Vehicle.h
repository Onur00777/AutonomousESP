#pragma once

#include <math.h>

struct Point {
  float x, y;
};

inline float length(Point p) { return hypotf(p.x, p.y); }
inline Point difference(Point a, Point b) { return {a.x - b.x, a.y - b.y}; }
inline float bound(float value, float lo, float hi) { return fminf(hi, fmaxf(lo, value)); }
inline float angleDelta(float a, float b) { return atan2f(sinf(a - b), cosf(a - b)); }

// Normalized actuator request, shared by the odometry, the planner and the packet encoder.
struct Input {
  float steering, throttle, brake;  // Steering in radians
};

constexpr Input fullBrake = {0, 0, 1};

// The same EV profile as physics.js. All quantities are in SI units.
struct Vehicle {
  static constexpr float wheelbase = 1.65f;
  static constexpr float maxSteering = 0.57f;
  static constexpr float mass = 300;
  static constexpr float efficiency = 0.92f;

  float speed = 0, steering = 0, yaw = 0;
  float grip = 1.45f;  // Tyre friction: the nominal value until the grip estimate lowers it
  Point position = {};

  void advance(const Input& input, float dt) { advance(input.steering, input.throttle, input.brake, dt); }

  void advance(float steer, float throttle, float brake, float dt) {
    steering += bound(steer - steering, -3.5f * dt, 3.5f * dt);
    const float pressure = 0.6125f * speed * speed;
    const float load = mass * 9.81f + pressure * 2.4f;
    const float traction = load * grip;
    const float limit = traction / (mass * fmaxf(0.01f, speed * speed));
    const float curvature = bound(tanf(steering) / wheelbase, -limit, limit);
    const float lateral = mass * speed * speed * curvature;
    const float available = sqrtf(fmaxf(0, traction * traction - lateral * lateral));
    const float motor = fminf(3300, 80000 * efficiency / fmaxf(speed, 0.1f));
    const float force = bound(throttle * motor - brake * traction, -available, available);
    speed = fmaxf(0, speed + dt * (force - 1.1f * pressure - 0.015f * load) / mass);
    const float turn = speed * curvature * dt;
    position.x += speed * dt * cosf(yaw + turn * 0.5f);
    position.y += speed * dt * sinf(yaw + turn * 0.5f);
    yaw += turn;
  }
};
