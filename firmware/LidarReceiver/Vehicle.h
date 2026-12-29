#pragma once

#include <math.h>
#include <string.h>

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

// What the driver knows about a car, in SI units. The defaults are the EV of physics.js.
struct VehicleProfile {
  float wheelbase = 1.65f, maxSteering = 0.57f;
  float mass = 300;
  float inertia = 300;  // Mass that resists acceleration: includes wheels and rotors, which also have to spin up
  float efficiency = 0.92f, power = 80000, launchForce = 3300, topSpeed = 45;
  float dragArea = 1.1f, liftArea = 2.4f, rolling = 0.015f;
  float grip = 1.45f, lowestGrip = 1.1f;  // Tyre friction in a corner: nominal, and the lowest that may be learned
  float steerRate = 3.5f, steerTime = 0;  // Steering actuator, rad/s and s
  int steerScansLate = 0;                 // Scans until a steering command starts to act, besides the link latency
  // Tyres with slip: the car turns less than its wheels point, later, and with its rear axle sliding outwards.
  float understeer = 0;  // Extra steering angle per lateral acceleration, rad s^2/m
  float yawTime = 0;     // Delay of the turning behind the steering, s
  bool sharedGrip = false;  // Braking takes grip away from cornering. In physics.js cornering always comes first.
  float rearSlip = 0;    // Slip angle of the rear axle per lateral acceleration, rad s^2/m
  float halfTrack = 0.6f;  // Half the distance between the wheels of an axle
  float imuAhead = 0;      // Distance of the IMU ahead of the rear axle
  float lengthGrip = 1;    // Tyre friction along the car relative to the one in a corner
  // Room the body needs beside the line: racing line, its nose swing per curvature, and discovery lap.
  float lineReserve = 1.27f, noseSwing = 1.2f, corridorReserve = 1.35f, clearWidth = 1.12f;
  float lateralShare = 0.955f, driveShare = 0.98f, brakeShare = 0.94f;  // Of the grip, before learning
  float reachTime = 0.11f;      // How far ahead errors to the line are steered out, s. A slow car needs longer.
  float highestFactor = 1.04f;  // How far a track section may be learned above those shares
  float discoveryShare = 0.85f;  // Of the grip that the discovery lap uses
  float reaction = 0;        // Time from seeing a corner to braking for it, kept free in the discovery lap, s
  int steerChoices = 5;      // Steering offsets that the discovery lap weighs against each other
};

// The team car's values are not public. Without that file only the default car is known.
#if defined(__has_include)
#if __has_include("Ist27.h")
#include "Ist27.h"
#endif
#endif

struct Vehicle {
  static VehicleProfile& profile() {
    static VehicleProfile active;
    return active;
  }

  float speed = 0, steering = 0, yaw = 0;
  float grip = profile().grip;  // The nominal value until the grip estimate lowers it
  float asked = 0;              // Curvature the steering asks for, without the grip limit
  Point position = {};

  void advance(const Input& input, float dt) { advance(input.steering, input.throttle, input.brake, dt); }

  void advance(float steer, float throttle, float brake, float dt) {
    const VehicleProfile& p = profile();
    const float change = p.steerTime > 0 ? (steer - steering) * fminf(1, dt / p.steerTime) : steer - steering;
    steering += bound(change, -p.steerRate * dt, p.steerRate * dt);
    const float pressure = 0.6125f * speed * speed;
    const float load = p.mass * 9.81f + pressure * p.liftArea;
    const float traction = load * grip;
    float limit = traction / (p.mass * fmaxf(0.01f, speed * speed));
    if (p.sharedGrip) limit *= sideShare(fmaxf(brake, throttle * driveForce(speed) / traction));
    const float steady = tanf(steering) / (p.wheelbase + p.understeer * speed * speed);
    asked = p.yawTime > 0 ? asked + (steady - asked) * fminf(1, dt / p.yawTime) : steady;
    const float curvature = bound(asked, -limit, limit);
    const float lateral = p.mass * speed * speed * curvature;
    const float available = sqrtf(fmaxf(0, traction * traction - lateral * lateral));
    const float motor = driveForce(speed);
    const float force = bound(throttle * motor - brake * traction, -available, available);
    const float slide = p.rearSlip * speed * speed * curvature;
    speed = fmaxf(0, speed + dt * (force - p.dragArea * pressure - p.rolling * load) / p.inertia);
    const float turn = speed * curvature * dt;
    position.x += speed * dt * cosf(yaw + turn * 0.5f - slide);
    position.y += speed * dt * sinf(yaw + turn * 0.5f - slide);
    yaw += turn;
  }

  // Share of the grip left for cornering when the pedals ask for this share of the load as force.
  static float sideShare(float pedal) {
    const float use = fminf(0.95f, pedal / profile().brakeShare);
    return sqrtf(1 - use * use);
  }

  // Largest pedal force, as a share of the grip, that still lets the car hold this curvature.
  static float pedalLimit(float curvature, float speed, float grip, float excess = 0) {
    const VehicleProfile& p = profile();
    if (!p.sharedGrip) return 1;
    const float side = speed * speed * fabsf(curvature) / (grip * (9.81f + 0.6125f * p.liftArea * speed * speed / p.mass));
    // A car that is too fast must brake even at the cost of its line, or it never gets back to the profile.
    return p.brakeShare * fmaxf(bound(0.25f * excess, 0.25f, 0.75f), sqrtf(fmaxf(0, 1 - side * side)));
  }

  // Front wheel angle that holds a curvature at this speed.
  static float steerFor(float curvature, float speed) {
    const VehicleProfile& p = profile();
    return atanf((p.wheelbase + p.understeer * speed * speed) * curvature);
  }

  static float driveForce(float speed, float lowest = 0.1f) {
    const VehicleProfile& p = profile();
    return speed > p.topSpeed ? 0 : fminf(p.launchForce, p.power * p.efficiency / fmaxf(speed, lowest));
  }
};
