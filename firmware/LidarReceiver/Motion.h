#pragma once

#include <stdint.h>
#include "Vehicle.h"

// One reading of the IMU and the four wheel speed sensors, in SI units.
struct MotionSample {
  float ax, ay, yawRate;
  float wheel[4];  // Rolling speed of front left, front right, rear left, rear right
};

constexpr int motionSamples = 12;
constexpr float motionStep = 1.0f / 120;

// Speed and movement of the car from IMU and wheel speeds. Wheels slip and sensors fail, so every wheel
// has to agree with the others: tyres can only roll slower than the car while braking and faster while
// driving, which tells slip from a broken sensor.
class MotionFilter {
 public:
  Point position = {};    // Of the rear axle since begin(), in the frame of that moment
  float yaw = 0;
  float speed = 0, side = 0, yawRate = 0;  // At the rear axle, side positive to the right
  float ax = 0, ay = 0;   // Smoothed over about two scans
  float slip = 0;         // Slip in the direction of the pedals that two wheels reached since begin()
  float carSlip = 0;      // The same for three wheels: the whole car is sliding, not just one light wheel
  bool imuGood = true;
  bool wheelGood[4] = {true, true, true, true};

  void reset() { *this = MotionFilter(); }

  void begin() {
    position = {};
    yaw = 0;
    slip = carSlip = 0;
  }

  // steering: front wheel angle that the vehicle model expects now, pedal: above 0 driving, below 0 braking.
  void update(const MotionSample& raw, float steering, float pedal) {
    checkImu(raw);
    const VehicleProfile& p = Vehicle::profile();
    const bool resting = raw.wheel[0] + raw.wheel[1] + raw.wheel[2] + raw.wheel[3] < 0.2f && speed < 0.3f;
    if (resting && !moved) {
      // Whatever the IMU reads before the start is its offset.
      ++rested;
      const float k = 1.0f / (rested < 100 ? rested : 100);
      offset[0] += k * (raw.ax - offset[0]);
      offset[1] += k * (raw.ay - offset[1]);
      offset[2] += k * (raw.yawRate - offset[2]);
      return;
    }
    moved = true;

    const float c = cosf(steering), s = sinf(steering);
    if (imuGood) {
      yawRate = raw.yawRate - offset[2];
      // The IMU sits ahead of the rear axle and feels the turning as well.
      const float forward = raw.ax - offset[0] + yawRate * yawRate * p.imuAhead;
      const float right = raw.ay - offset[1];
      ax += 0.15f * (forward - ax);
      ay += 0.15f * (right - ay);
      speed += (forward + side * yawRate) * motionStep;
      // The slip angle of the rear axle follows from the side force. Integrating the sensor alone would drift.
      const float expected = -p.rearSlip * ay * speed;
      side += (expected - side) * 0.1f;
    } else {
      // Good enough to go on carefully: turning from the rear wheels, or from the steering without them.
      const float before = speed;
      const float turning = wheelGood[2] && wheelGood[3] ? (raw.wheel[2] - raw.wheel[3]) / (2 * p.halfTrack)
                                                         : speed * tanf(steering) / p.wheelbase;
      yawRate += 0.2f * (turning - yawRate);
      ay += 0.15f * (speed * yawRate - ay);
      side += (-p.rearSlip * ay * speed - side) * 0.1f;
      ax += 0.1f * ((before - lastSpeed) / motionStep - ax);
      lastSpeed = before;
    }

    // Speed of the car according to each wheel, relative to the prediction.
    float off[4];
    for (int i = 0; i < 4; ++i) {
      const float y = i & 1 ? p.halfTrack : -p.halfTrack;
      const float along = i < 2 ? (raw.wheel[i] - s * (side + yawRate * p.wheelbase)) / c : raw.wheel[i];
      off[i] = along + yawRate * y - speed;
    }
    vote(off, pedal);
    correct(off, pedal, steering);
    if (speed < 0) speed = 0;

    const float turn = yawRate * motionStep, heading = yaw + 0.5f * turn;
    position.x += motionStep * (speed * cosf(heading) - side * sinf(heading));
    position.y += motionStep * (speed * sinf(heading) + side * cosf(heading));
    yaw += turn;
  }

  // Scan matching gives a second opinion without drift. It removes what is left of the sensor offsets.
  void compare(float lidarSpeed, float lidarYaw, float dt) {
    if (dt <= 0) return;
    const int trusted = wheelGood[0] + wheelGood[1] + wheelGood[2] + wheelGood[3];
    speed += (trusted ? 0.04f : 0.3f) * bound(lidarSpeed - speed, -2, 2);
    if (imuGood) offset[2] += 0.02f * bound((yaw - lidarYaw) / dt, -0.1f, 0.1f);
  }

 private:
  float offset[3] = {};
  int rested = 0;
  bool moved = false;
  float lastSpeed = 0;
  float doubt[4] = {};   // Seconds for which a wheel has not fitted the others
  float last[3] = {};
  int same = 0, fresh = 0;

  // A dead IMU repeats itself. Real readings always carry a little noise.
  void checkImu(const MotionSample& raw) {
    const bool sane = fabsf(raw.ax) < 45 && fabsf(raw.ay) < 45 && fabsf(raw.yawRate) < 9;
    const bool repeated = raw.ax == last[0] && raw.ay == last[1] && raw.yawRate == last[2];
    last[0] = raw.ax;
    last[1] = raw.ay;
    last[2] = raw.yawRate;
    if (repeated || !sane) {
      fresh = 0;
      if (++same >= 4) imuGood = false;
    } else {
      same = 0;
      if (++fresh > 60) imuGood = true;
    }
  }

  void vote(const float (&off)[4], float pedal) {
    // Middle of the four, robust against one wrong wheel.
    float low = 1e9f, high = -1e9f, sum = 0;
    for (float value : off) {
      low = fminf(low, value);
      high = fmaxf(high, value);
      sum += value;
    }
    const float middle = 0.5f * (sum - low - high);
    // The prediction has a vote too, unless it is the one that has gone wrong.
    const float right = fabsf(middle) < 1.5f + 0.05f * speed || !imuGood ? middle : 0;
    for (int i = 0; i < 4; ++i) {
      const float away = off[i] - right;
      // Slip explains only one direction, and only as much as the slip control lets through.
      const float room = 0.6f + 0.04f * speed, slipping = room + 0.3f * speed;
      const bool fits = away < (pedal > 0.02f ? slipping : room) && away > -(pedal < -0.02f ? slipping : room);
      doubt[i] = bound(doubt[i] + (fits ? -0.25f : 1.0f) * motionStep, 0, 0.5f);
      if (doubt[i] > 0.05f) wheelGood[i] = false;
      if (doubt[i] == 0) wheelGood[i] = true;
    }
  }

  void correct(const float (&off)[4], float pedal, float steering) {
    float best = 0, sum = 0;
    int count = 0;
    for (int i = 0; i < 4; ++i) {
      if (!wheelGood[i]) continue;
      // The wheel that slips least is the fastest one on the brakes and the slowest one under power.
      if (!count || (pedal < 0 ? off[i] > best : off[i] < best)) best = off[i];
      sum += off[i];
      ++count;
    }
    if (!count) return;
    const float mean = sum / count;
    const float innovation = fabsf(pedal) > 0.05f && count > 1 ? 0.7f * best + 0.3f * mean : mean;
    // Under hard pedals even the best wheel slips a little: trust the IMU more.
    const float gain = !imuGood ? 0.25f : 0.08f / (1 + 6 * fabsf(pedal));
    speed += gain * bound(innovation, -1.5f, 1.5f);
    if (speed < 3) return;
    float most[3] = {};  // Largest first
    for (int i = 0; i < 4; ++i) {
      // The direction of a sharply turned front wheel is not known well enough to call it slip.
      if (!wheelGood[i] || (i < 2 && fabsf(steering) > 0.2f)) continue;
      float value = (pedal < 0 ? -off[i] : pedal > 0 ? off[i] : 0) / speed;
      for (float& place : most) {
        if (value <= place) continue;
        const float smaller = place;
        place = value;
        value = smaller;
      }
    }
    slip = fmaxf(slip, most[1]);
    carSlip = fmaxf(carSlip, most[2]);
  }
};
