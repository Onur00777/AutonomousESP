#pragma once

#include <stdint.h>
#include "Vehicle.h"

struct Corridor {
  static constexpr int capacity = 7;
  struct Gate {
    Point center, line;
    float yaw, width, station, bend, speed;
  };
  Gate gates[capacity];
  int count = 0;
  float speed = 0;
  float observedWidth = 4.5f;

  void build(const Point* cones, int size) {
    count = 0;
    Point origin = {};
    float heading = 0, width = observedWidth, station = 0;
    uint64_t used = 0;
    while (count < capacity) {
      const float c = cosf(heading), s = sinf(heading);
      const float sideThreshold = count ? 0.25f : -0.85f;
      float best = 1000;
      int left = -1, right = -1;
      Gate candidate = {};
      for (int a = 0; a < size; ++a) {
        if (used & (uint64_t(1) << a)) continue;
        const Point l = difference(cones[a], origin);
        if (l.y * c - l.x * s > -sideThreshold || l.x * c + l.y * s < -1.6f) continue;
        for (int b = 0; b < size; ++b) {
          if (used & (uint64_t(1) << b)) continue;
          const Point r = difference(cones[b], origin);
          if (r.y * c - r.x * s < sideThreshold || r.x * c + r.y * s < -1.6f) continue;
          const Point span = difference(r, l);
          const float spanLength = length(span);
          if (spanLength < 3.3f || spanLength > 5.6f || fabsf(spanLength - width) > 0.65f) continue;
          const Point mid = {(l.x + r.x) * 0.5f, (l.y + r.y) * 0.5f};
          const float forward = mid.x * c + mid.y * s;
          const float side = mid.y * c - mid.x * s;
          const float gap = length(mid);
          if (forward < (count ? 1.5f : 0.4f) || gap > 7.3f || fabsf(side) > 2.1f + 0.5f * forward) continue;
          const float yaw = atan2f(-span.x, span.y);
          const float turn = angleDelta(yaw, heading);
          if (fabsf(turn) > 1.42f) continue;
          const float alignment = fabsf(angleDelta(atan2f(mid.y, mid.x), heading + turn / 2));
          if (count && alignment > 0.62f) continue;
          const float score = gap + 4 * fabsf(turn) + 3 * fabsf(spanLength - width)
                            + fabsf(side) + (count ? 5 * alignment : 0);
          if (score < best) {
            best = score;
            candidate = {{origin.x + mid.x, origin.y + mid.y}, {}, yaw, spanLength, station + gap, 0, 0};
            left = a;
            right = b;
          }
        }
      }
      if (left < 0) break;
      used |= (uint64_t(1) << left) | (uint64_t(1) << right);
      gates[count++] = candidate;
      origin = candidate.center;
      heading = candidate.yaw;
      width = 0.65f * width + 0.35f * candidate.width;
      station = candidate.station;
    }
    if (count >= 2) observedWidth = width;
    plan();
  }

  Point aim(float lookahead) const {
    Point start = {};
    for (int i = 0; i < count; ++i) {
      const Point end = gates[i].line;
      const Point delta = difference(end, start);
      const float distance = length(delta);
      if (distance >= lookahead && distance > 0) {
        return {start.x + delta.x * lookahead / distance, start.y + delta.y * lookahead / distance};
      }
      start = end;
      lookahead -= distance;
    }
    return start;
  }

 private:
  void plan() {
    speed = 0;
    if (!count) return;
    for (int i = 0; i < count; ++i) {
      const Gate& a = gates[i ? i - 1 : 0];
      const Gate& b = gates[i + 1 < count ? i + 1 : i];
      gates[i].bend = angleDelta(b.yaw, a.yaw) / fmaxf(2, b.station - a.station);
    }
    for (int i = 0; i < count; ++i) {
      Gate& g = gates[i];
      const float before = gates[i ? i - 1 : 0].bend;
      const float after = gates[i + 1 < count ? i + 1 : i].bend;
      const float margin = fmaxf(0, fminf(0.55f, g.width * 0.5f - 1.55f - 2 * fabsf(g.bend)));
      const float offset = count >= 3 ? bound(7 * g.bend - 3.3f * (before + after), -margin, margin) : 0;
      g.line = {g.center.x - sinf(g.yaw) * offset, g.center.y + cosf(g.yaw) * offset};
    }
    // Work backwards from the end of the visible corridor, leaving a stopping buffer.
    float end = fmaxf(0, gates[count - 1].station - 1.2f), v = 0;
    for (int i = count - 1; i >= 0; --i) {
      Gate& g = gates[i];
      const float station = fminf(g.station, end);
      const float curveLimit = sqrtf(8.8f / fmaxf(0.001f, fabsf(g.bend)));
      v = fminf(curveLimit, sqrtf(v * v + 2 * 6.8f * (end - station)));
      g.speed = v;
      end = station;
    }
    speed = fminf(13.5f, sqrtf(v * v + 2 * 6.8f * end));
    if (count == 1) {
      speed = 3.5f;
      const Gate& gate = gates[0];
      const Point extension = {gate.center.x + 2.6f * cosf(gate.yaw), gate.center.y + 2.6f * sinf(gate.yaw)};
      gates[1] = {extension, extension, gate.yaw, gate.width, gate.station + 2.6f, 0, speed};
      count = 2;
    }
  }
};
