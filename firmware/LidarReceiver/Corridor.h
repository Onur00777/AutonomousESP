#pragma once

#include <stdint.h>
#include "Vehicle.h"

struct Corridor {
  static constexpr int capacity = 7;
  struct Gate {
    Point center, line, leftCone, rightCone;
    float yaw, width, station, bend, speed;
    int unseen;  // Scans since both cones were seen, or more than memory allows for a guessed one
  };
  static constexpr int memory = 5;
  Gate gates[capacity];
  int count = 0;
  float speed = 0;
  float observedWidth = 4.5f;
  Point lonely[4];  // Cones whose partner did not show up in this scan
  int lonelyCount = 0;
  uint64_t confirmed = ~uint64_t(0);  // Cones that the scan before showed as well
  float gripScale = 1;  // Estimated tyre friction relative to the nominal one

  // Express the gates in a frame moved by the given displacement and drop the ones already passed.
  void transport(Point moved, float turned) {
    const float c = cosf(turned), s = sinf(turned);
    const auto local = [&](Point p) -> Point {
      const Point d = difference(p, moved);
      return {c * d.x + s * d.y, c * d.y - s * d.x};
    };
    int kept = 0;
    float station = 0;
    Point previous = {};
    for (int i = 0; i < count; ++i) {
      Gate g = gates[i];
      g.center = local(g.center);
      g.line = local(g.line);
      g.leftCone = local(g.leftCone);
      g.rightCone = local(g.rightCone);
      g.yaw = angleDelta(g.yaw, turned);
      if (!kept && g.center.x * cosf(g.yaw) + g.center.y * sinf(g.yaw) < 0.4f) continue;
      station += length(difference(g.center, previous));
      previous = g.center;
      g.station = station;
      gates[kept++] = g;
    }
    count = kept;
    for (int i = 0; i < lonelyCount; ++i) lonely[i] = local(lonely[i]);
  }

  // Largest distance from this corridor's centre points to the other's centre line, over their overlap.
  float deviation(const Corridor& other) const {
    if (!other.count) return 0;
    float worst = 0;
    for (int i = 0; i < count && gates[i].station < other.gates[other.count - 1].station; ++i) {
      float nearest = 1e9f;
      Point a = {};
      for (int j = 0; j < other.count; ++j) {
        const Point b = other.gates[j].center, d = difference(b, a), v = difference(gates[i].center, a);
        const float t = bound((d.x * v.x + d.y * v.y) / fmaxf(0.01f, d.x * d.x + d.y * d.y), 0, 1);
        nearest = fminf(nearest, hypotf(v.x - t * d.x, v.y - t * d.y));
        a = b;
      }
      worst = fmaxf(worst, nearest);
    }
    return worst;
  }

  // How far along the corridor both rows have really been seen.
  float seenLength() const {
    float length = 0;
    for (int i = 0; i < count; ++i) {
      if (gates[i].unseen < memory) length = gates[i].station;
    }
    return length;
  }

  void replan(const Point* cones, int size) { plan(cones, size, 0); }

  void build(const Point* cones, int size, int8_t* sides = nullptr, const Corridor* prior = nullptr,
             float startHeading = 0) {
    count = lonelyCount = 0;
    Point origin = {};
    float heading = startHeading, width = observedWidth, station = 0;
    uint64_t used = 0;
    int guesses = 0;
    while (count < capacity) {
      const float c = cosf(heading), s = sinf(heading);
      const float sideThreshold = count ? 0.25f : -0.85f;
      float best = 1000;
      int left = -1, right = -1;
      Gate candidate = {};
      for (int a = 0; a < size; ++a) {
        if (used & (uint64_t(1) << a)) continue;
        if (sides && sides[a] > 0) continue;  // Known right boundary cone cannot be left post.
        const Point l = difference(cones[a], origin);
        if (l.y * c - l.x * s > -sideThreshold || l.x * c + l.y * s < -1.6f) continue;
        for (int b = 0; b < size; ++b) {
          if (a == b || (used & (uint64_t(1) << b))) continue;
          if (sides && sides[b] < 0) continue;  // Known left boundary cone cannot be right post.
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
          if (count && alignment > 0.40f) continue;
          const float sideBonus = sides ? (0.2f * (sides[a] < 0) + 0.2f * (sides[b] > 0)) : 0.0f;
          float priorBonus = 0;
          for (int g = 0; prior && g < prior->count; ++g) {
            const Point center = {origin.x + mid.x, origin.y + mid.y};
            if (length(difference(center, prior->gates[g].center)) < 0.7f) priorBonus = 4.0f;
          }
          const float score = gap + 4 * fabsf(turn) + 3 * fabsf(spanLength - width)
                            + fabsf(side) + (count ? 5 * alignment : 0) - sideBonus - priorBonus;
          if (score < best) {
            best = score;
            candidate = {{origin.x + mid.x, origin.y + mid.y}, {}, cones[a], cones[b],
                         yaw, spanLength, station + gap, 0, 0, 0};
            left = a;
            right = b;
          }
        }
      }
      // A cone may be missing. If no pair follows, or only one that skips a place, one row shows the way.
      if ((left < 0 || length(difference(candidate.center, origin)) > 5.0f) && station < 5.0f && guesses < 2) {
        Gate single;
        const int cone = oneSided(cones, size, used, sides, prior, origin, heading, width, station, single);
        if (cone >= 0) {
          used |= uint64_t(1) << cone;
          // A label sticks to the cone from scan to scan, so do not hand it out on a guess.
          if (sides && single.unseen < memory) sides[cone] = length(difference(cones[cone], single.leftCone)) < length(difference(cones[cone], single.rightCone)) ? -1 : 1;
          guesses = single.unseen >= memory ? guesses + 1 : 0;
          gates[count++] = single;
          origin = single.center;
          heading = single.yaw;
          station = single.station;
          continue;
        }
      }
      if (left < 0) break;
      used |= (uint64_t(1) << left) | (uint64_t(1) << right);
      if (sides) {
        sides[left] = -1;
        sides[right] = 1;
      }
      guesses = 0;
      gates[count++] = candidate;
      origin = candidate.center;
      heading = candidate.yaw;
      width = 0.65f * width + 0.35f * candidate.width;
      station = candidate.station;
    }
    if (count >= 2) observedWidth = width;
    plan(cones, size, used);
  }

 private:
  // The next gate from a single row: the cone that goes on from the last one of its side, with the lane as
  // wide as before. Returns the cone, or -1.
  int oneSided(const Point* cones, int size, uint64_t used, const int8_t* sides, const Corridor* prior, Point origin, float heading,
               float width, float station, Gate& gate) {
    // Before the first gate the car itself stands for it, in the middle of the lane.
    const Point leftmost = count ? gates[count - 1].leftCone : Point{0, -0.5f * width};
    const Point rightmost = count ? gates[count - 1].rightCone : Point{0, 0.5f * width};
    const float spread = count ? 2 : 1;
    float best = 1000;
    int found = -1;
    for (int i = 0; i < size; ++i) {
      if ((used | ~confirmed) & (uint64_t(1) << i)) continue;
      for (int side = -1; side <= 1; side += 2) {
        if (sides && sides[i] == -side) continue;
        const Point step = difference(cones[i], side < 0 ? leftmost : rightmost);
        const float spacing = length(step);
        if (spacing < 1.0f || spacing > 5.2f) continue;
        // Along an arc the chord points halfway between the directions at its ends.
        const float half = angleDelta(atan2f(step.y, step.x), heading);
        if (fabsf(half) > 0.55f) continue;
        const float yaw = heading + spread * half;
        const float c = cosf(yaw), s = sinf(yaw);
        const Point across = {-s * width, c * width};  // From the left cone to the right one
        const Point center = {cones[i].x - side * 0.5f * across.x, cones[i].y - side * 0.5f * across.y};
        const Point ahead = difference(center, origin);
        const float gap = length(ahead);
        if (ahead.x * cosf(heading) + ahead.y * sinf(heading) < 1.2f || gap > 5.5f) continue;
        // Nothing may stand in the lane that this row would make.
        bool free = true;
        for (int j = 0; j < size && free; ++j) {
          const Point d = difference(cones[j], center);
          free = j == i || fabsf(d.x * c + d.y * s) > 1.4f || fabsf(d.y * c - d.x * s) > 0.5f * width - 0.7f;
        }
        // The other cone is missing only if the LiDAR would have shown it. Else the view just ends here.
        const Point other = {cones[i].x - side * across.x, cones[i].y - side * across.y};
        const float range = fmaxf(0.1f, length(other));
        free = free && range < 11.0f;
        for (int j = 0; j < size && free; ++j) {
          const float along = (cones[j].x * other.x + cones[j].y * other.y) / range;
          free = along < 0 || along > range - 1.0f || fabsf(cones[j].x * other.y - cones[j].y * other.x) / range > 0.3f;
        }
        const float score = spacing + 3 * fabsf(half);
        if (!free || score >= best) continue;
        best = score;
        found = i;
        gate = {center, {}, side < 0 ? cones[i] : other, side < 0 ? other : cones[i], yaw, width, station + gap, 0, 0, memory};
        // One scan can miss a cone that is there. The corridor before then still knows its place.
        for (int g = 0; prior && g < prior->count; ++g) {
          const Gate& known = prior->gates[g];
          if (known.unseen >= memory || length(difference(side < 0 ? known.leftCone : known.rightCone, cones[i])) > 0.6f) continue;
          gate = known;
          gate.station = station + length(difference(known.center, origin));
          ++gate.unseen;
        }
      }
    }
    if (found < 0 || gate.unseen < memory) return found;
    // Guess only for a cone that was alone in the scan before as well: single rays get lost all the time.
    bool again = !prior;
    for (int k = 0; prior && k < prior->lonelyCount; ++k) again |= length(difference(prior->lonely[k], cones[found])) < 0.7f;
    if (lonelyCount < 4) lonely[lonelyCount++] = cones[found];
    return again ? found : -1;
  }

  void plan(const Point* cones, int size, uint64_t used) {
    speed = 0;
    if (!count) return;
    if (count == 1) {
      speed = 5.5f;
      gates[0].line = gates[0].center;
      const Gate& gate = gates[0];
      const Point extension = {gate.center.x + 2.6f * cosf(gate.yaw), gate.center.y + 2.6f * sinf(gate.yaw)};
      gates[1] = {extension, extension, gate.leftCone, gate.rightCone, gate.yaw, gate.width, gate.station + 2.6f, 0, speed, memory};
      count = 2;
      return;
    }
    float segYaw[capacity], segLen[capacity];
    for (int i = 0; i < count; ++i) {
      const Point prev = i ? gates[i - 1].center : Point{0, 0};
      const Point d = difference(gates[i].center, prev);
      segLen[i] = fmaxf(0.8f, length(d));
      segYaw[i] = atan2f(d.y, d.x);
    }
    for (int i = 0; i < count; ++i) {
      if (i + 1 < count) {
        const float ds = 0.5f * (segLen[i] + segLen[i + 1]);
        gates[i].bend = angleDelta(segYaw[i + 1], segYaw[i]) / fmaxf(1.5f, ds);
      } else {
        gates[i].bend = angleDelta(segYaw[i], segYaw[i - 1]) / fmaxf(1.5f, 0.5f * (segLen[i] + segLen[i - 1]));
      }
    }
    for (int i = 0; i < count; ++i) {
      Gate& g = gates[i];
      const float before = gates[i ? i - 1 : 0].bend;
      const float after = gates[i + 1 < count ? i + 1 : i].bend;
      const float margin = fmaxf(0, fminf(0.75f, g.width * 0.5f - Vehicle::profile().corridorReserve - 1.6f * fabsf(g.bend)));
      const float offset = count >= 3 ? bound(7.5f * g.bend - 3.4f * (before + after), -margin, margin) : 0;
      g.line = {g.center.x - sinf(g.yaw) * offset, g.center.y + cosf(g.yaw) * offset};
    }
    // Suppress the 3.2 m cone-spacing sawtooth when the corridor is clear to the LiDAR limit,
    // while never inventing extra straight distance if the corridor ended early (< 11 m) due to a sharp turn.
    const Gate& last = gates[count - 1];
    const float c = cosf(last.yaw), s = sinf(last.yaw);
    bool blocked = false;
    float blockDist = 5.0f;
    for (int i = 0; i < size; ++i) {
      if (used & (uint64_t(1) << i)) continue;
      const Point rel = difference(cones[i], last.center);
      const float along = rel.x * c + rel.y * s;
      const float side = rel.y * c - rel.x * s;
      if (along > 0.2f && along < 4.5f && fabsf(side) < last.width * 0.5f - 0.2f) {
        blockDist = fminf(blockDist, fmaxf(0.0f, along - 0.5f));
        blocked = true;
      }
    }
    float maxBend = 0;
    for (int i = 0; i < count; ++i) maxBend = fmaxf(maxBend, fabsf(gates[i].bend));
    float end = last.station;
    if (blocked) {
      end = last.station + fminf(blockDist, 0.8f);
    } else if (last.station >= 11.2f && maxBend < 0.04f) {
      // Constant virtual sightline eliminates 3.2 m gate pop-in/out target speed sawtooth on straights.
      end = 12.6f;
    }
    // Safe entry speed for the tightest plausible unseen corner beyond the visible horizon.
    const float minRadius = bound(4.0f + (observedWidth - 4.0f) * 4.2f, 3.8f, 8.6f);
    const float cornerGrip = 10.4f * gripScale;
    float v = sqrtf(cornerGrip * minRadius);
    for (int i = count - 1; i >= 0; --i) {
      Gate& g = gates[i];
      const float station = fminf(g.station, end);
      const float effectiveBend = fmaxf(0.0f, fabsf(g.bend) - 0.012f);
      const float latGrip = gripScale * (11.6f + 0.005f * v * v);
      const float curveLimit = effectiveBend > 1e-4f ? sqrtf(latGrip / effectiveBend) : 60.0f;
      v = fminf(v, curveLimit);
      // Respect the tire friction circle: reduce longitudinal braking budget when lateral grip is in use.
      const float totalGrip = gripScale * (14.2f + 0.006f * v * v);
      const float latUsed = fminf(totalGrip * 0.92f, v * v * effectiveBend);
      const float availBrake = 0.75f * sqrtf(fmaxf(9.0f, totalGrip * totalGrip - latUsed * latUsed));
      v = fminf(curveLimit, sqrtf(v * v + 2.0f * availBrake * fmaxf(0.0f, end - station)));
      g.speed = v;
      end = station;
    }
    const float b0 = fmaxf(0.0f, fabsf(gates[0].bend) - 0.012f);
    const float totalGrip0 = gripScale * (14.2f + 0.006f * v * v);
    const float latUsed0 = fminf(totalGrip0 * 0.92f, v * v * b0);
    const float availBrake0 = 0.75f * sqrtf(fmaxf(9.0f, totalGrip0 * totalGrip0 - latUsed0 * latUsed0));
    const float late = availBrake0 * Vehicle::profile().reaction;
    speed = sqrtf(late * late + v * v + 2.0f * availBrake0 * fmaxf(0.0f, end)) - late;
  }
};
