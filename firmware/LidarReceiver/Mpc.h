#pragma once

#include "Vehicle.h"

// Model predictive steering. Rolls the car one second ahead along the racing line and finds the sequence of steering
// requests that keeps it closest to the line, with the delays of steering and tyres and the grip limit in the model.
// Only the first request is used, the next scan solves again.
class PathMpc {
 public:
  static constexpr int horizon = 20;
  static constexpr float dt = 0.05f;

  // The line at the place where the car will be at each step.
  struct Step {
    float curvature, speed, limit;  // limit: largest curvature that the tyres hold there
  };
  Step path[horizon];

  // Where the car is now. lateral: to the right of the line. heading: of the body against the line.
  struct Start {
    float lateral, heading, curvature, steering, request;  // Curvatures: driven, asked by the wheels, requested last
  };

  // What the real car does differently from the model, measured from scan to scan and in proportion to the corner:
  // how far its rear axle slides, and how much it turns. A small error here makes it settle beside the line.
  void learn(const Start& now, float curvature, float speed, float elapsed) {
    const float way = 0.5f * (speed + lastSpeed) * elapsed;
    const float moved = now.lateral - last.lateral, turned = now.heading - last.heading;
    const float bend = 0.5f * (now.curvature + last.curvature), force = bend * speed * speed;
    // A new line, a corrected pose or a missed scan is not a movement of the car.
    if (lastSpeed > 0 && way > 0.2f && elapsed < 0.12f && fabsf(moved) < 0.3f && fabsf(turned) < 0.25f && fabsf(bend) < 0.25f) {
      const float course = 0.5f * (now.heading + last.heading) - Vehicle::profile().rearSlip * force;
      slideFit.add(force, course - moved / way);
      turnFit.add(bend, turned / way + 0.5f * (curvature + lastBend) - bend);
    }
    last = now;
    lastSpeed = speed;
    lastBend = curvature;
  }

  // The next scan does not follow from the last one.
  void pause() { lastSpeed = 0; }

  void forget() {
    slideFit = {0, 0, 4000};
    turnFit = {0, 0, 0.4f};
    lastSpeed = 0;
  }

  float slideError() const { return bound(slideFit.slope(), -0.003f, 0.003f); }
  float turnError() const { return bound(turnFit.slope(), -0.1f, 0.1f); }

  // Returns the curvature to request now. worst: largest distance to the line that the solution still has.
  float solve(const Start& start, float& worst) {
    const VehicleProfile& car = Vehicle::profile();
    const float steer = car.steerTime > 0 ? 1 - expf(-dt / car.steerTime) : 1;
    const float turn = car.yawTime > 0 ? 1 - expf(-dt / car.yawTime) : 1;
    for (int k = 0; k < horizon; ++k) request[k] = bound(path[k].curvature, -path[k].limit, path[k].limit), fixed[k] = false;
    for (int round = 0; round < rounds; ++round) {
      improve(steer, turn);
      if (!roll(start, steer, turn, worst)) break;
    }
    return request[0];
  }

 private:
  // State: lateral error, heading error, curvature, steering, last request, and a constant 1 for the line.
  static constexpr int n = 6, rounds = 3;
  // Slope of y over x, from the last ten seconds or so. calm: evidence for zero, so that little data changes little.
  struct Fit {
    float xy, xx, calm;
    void add(float x, float y) {
      xy = 0.995f * xy + x * y;
      xx = 0.995f * xx + x * x;
    }
    float slope() const { return xy / (xx + calm); }
  };
  Fit slideFit = {0, 0, 4000}, turnFit = {0, 0, 0.4f};
  Start last = {};
  float lastSpeed = 0, lastBend = 0;
  float gain[horizon][n], request[horizon];
  bool fixed[horizon];  // At the grip limit, so not free to choose

  // One step of the model as a matrix and the effect of the request.
  void model(const Step& s, float steer, float turn, float (&a)[n][n], float (&b)[n]) const {
    const float v = s.speed, way = v * dt, slide = (Vehicle::profile().rearSlip + slideError()) * v * v;
    const float turned = 0.5f * way * (1 + turnError());
    memset(a, 0, sizeof(a));
    // Wheels, then tyres follow the request.
    a[3][3] = 1 - steer;
    b[3] = steer;
    a[2][2] = 1 - turn;
    a[2][3] = turn * (1 - steer);
    b[2] = turn * steer;
    // Heading: the mean of old and new curvature against the line's
    a[1][1] = 1;
    a[1][2] = turned * (1 + a[2][2]);
    a[1][3] = turned * a[2][3];
    b[1] = turned * b[2];
    a[1][5] = -way * s.curvature;
    // The car moves where its nose points, less the slide of the rear axle.
    a[0][0] = 1;
    for (int j = 1; j < n; ++j) a[0][j] = way * 0.5f * a[1][j];
    a[0][1] += way * 0.5f;
    a[0][2] -= way * slide * 0.5f * (1 + a[2][2]);
    a[0][3] -= way * slide * 0.5f * a[2][3];
    b[0] = way * (0.5f * b[1] - slide * 0.5f * b[2]);
    b[4] = 1;
    a[5][5] = 1;
  }

  // Backward pass: the best request at each step as a function of the state.
  void improve(float steer, float turn) {
    float p[n][n] = {};
    for (int k = horizon - 1; k >= 0; --k) {
      const Step& s = path[k];
      const float slide = (Vehicle::profile().rearSlip + slideError()) * s.speed * s.speed;
      // Costs after this step
      p[0][0] += lateralCost;
      const float course[n] = {0, 1, -slide, 0, 0, 0};
      for (int i = 1; i < 3; ++i) {
        for (int j = 1; j < 3; ++j) p[i][j] += headingCost * course[i] * course[j];
      }
      float a[n][n], b[n] = {}, pa[n][n], pb[n];
      model(s, steer, turn, a, b);
      for (int i = 0; i < n; ++i) {
        pb[i] = 0;
        for (int l = 0; l < n; ++l) pb[i] += p[i][l] * b[l];
        for (int j = 0; j < n; ++j) {
          pa[i][j] = 0;
          for (int l = 0; l < n; ++l) pa[i][j] += p[i][l] * a[l][j];
        }
      }
      // Changing the request costs lateral acceleration, so more at speed.
      const float effort = changeCost * s.speed * s.speed * s.speed * s.speed;
      float h = effort;
      for (int i = 0; i < n; ++i) h += b[i] * pb[i];
      float g[n];
      for (int j = 0; j < n; ++j) {
        g[j] = j == 4 ? -effort : 0;
        for (int i = 0; i < n; ++i) g[j] += pb[i] * a[i][j];
      }
      float f[n];
      for (int j = 0; j < n; ++j) f[j] = fixed[k] ? (j == 5 ? request[k] : 0) : -g[j] / h;
      for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
          p[i][j] = f[i] * h * f[j] + f[i] * g[j] + g[i] * f[j] + (i == 4 && j == 4 ? effort : 0);
          for (int l = 0; l < n; ++l) p[i][j] += a[l][i] * pa[l][j];
        }
      }
      memcpy(gain[k], f, sizeof(f));
    }
  }

  // Forward pass. Requests beyond the limit are cut, and the rest plans around them in the next round.
  bool roll(const Start& start, float steer, float turn, float& worst) {
    float x[n] = {start.lateral, start.heading, start.curvature, start.steering, start.request, 1};
    bool changed = false;
    worst = 0;
    for (int k = 0; k < horizon; ++k) {
      float u = 0;
      for (int j = 0; j < n; ++j) u += gain[k][j] * x[j];
      const float limited = bound(u, -path[k].limit, path[k].limit);
      if (limited != u && !fixed[k]) fixed[k] = changed = true;
      request[k] = limited;
      float a[n][n], b[n] = {}, next[n];
      model(path[k], steer, turn, a, b);
      for (int i = 0; i < n; ++i) {
        next[i] = b[i] * limited;
        for (int j = 0; j < n; ++j) next[i] += a[i][j] * x[j];
      }
      memcpy(x, next, sizeof(x));
      worst = fmaxf(worst, fabsf(x[0]));
    }
    return changed;
  }

  static constexpr float lateralCost = 1, headingCost = 20, changeCost = 1e-4f;
};
