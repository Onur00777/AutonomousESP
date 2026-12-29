#pragma once

#include <stdint.h>
#include <string.h>
#include "Vehicle.h"

// What the car has learned about tyre grip, from the steering it asked for and the motion it measured.
// Two layers: one friction estimate that reacts within a few scans, and one factor per track section
// that changes once per lap.
class GripLearner {
 public:
  static constexpr int sections = 32;
  static constexpr float lowestFactor = 0.85f;
  static float highestFactor() { return Vehicle::profile().highestFactor; }

  void reset() { *this = GripLearner(); }

  static float nominal() { return Vehicle::profile().grip; }

  float grip() const { return friction; }

  // Grip at a position along the lap, 0 to 1. A section that never showed its limit counts like the others together.
  float gripAt(float along) const {
    const float s = along * sections - 0.5f + sections;
    const int i = int(s);
    const float t = s - i, a = felt(i % sections), b = felt((i + 1) % sections);
    return fminf(a, b) + (a < b ? t : 1 - t) * fabsf(b - a);
  }

  // Where the car is on the closed map, or below 0.
  void moveTo(float along) {
    // All that the first lap could tell. Real tyres look worse in it than they are, so believe half of that.
    if (place < 0) common = before += Vehicle::profile().sharedGrip ? 0.5f * (nominal() - before) : 0;
    place = along;
  }

  // Factor on the speed profile's grip at a position along the lap, 0 to 1.
  float factor(float along) const {
    const float s = along * sections - 0.5f + sections;
    const int i = int(s);
    const float t = s - i, a = section[i % sections].factor, b = section[(i + 1) % sections].factor;
    return a + t * (b - a);
  }

  // Compare the requested heading change with the measured one. The tyres follow the steering up to
  // their limit, so a lasting shortfall in a fast corner shows the limit itself.
  void observeTurn(float requested, float measured, float distance, float dt) {
    if (dt <= 0 || dt > 0.16f) {
      filled = slipping = 0;
      return;
    }
    turns[next] = {requested, measured, distance, dt};
    next = (next + 1) % window;
    if (filled < window && ++filled < window) return;
    Turn sum = {};
    for (const Turn& t : turns) sum = {sum.requested + t.requested, sum.measured + t.measured,
                                     sum.distance + t.distance, sum.dt + t.dt};
    const float speed = sum.distance / sum.dt;  // Measured, not the filtered estimate
    // Drop the newest or the oldest scan. The link latency is not known exactly, so the request may lead
    // or trail the motion by up to a scan: only a shortfall that survives both alignments is slip.
    const Turn& first = turns[next];
    const Turn& last = turns[(next + window - 1) % window];
    const float weight = 9.81f + 0.6125f * Vehicle::profile().liftArea * speed * speed / Vehicle::profile().mass;
    const float asked = speed / weight * fminf(fabsf(sum.requested - first.requested) / (sum.dt - first.dt),
                                               fabsf(sum.requested - last.requested) / (sum.dt - last.dt));
    const float got = speed / weight * fmaxf(fabsf(sum.measured - first.measured) / (sum.dt - first.dt),
                                             fabsf(sum.measured - last.measured) / (sum.dt - last.dt));
    // A lost reply also leaves a shortfall, but only in the scans next to it. Slip fills both halves.
    float half[2][2] = {};
    for (int i = 0; i < window; ++i) {
      const Turn& t = turns[(next + i) % window];
      half[i * 2 / window][0] += t.requested;
      half[i * 2 / window][1] += t.measured;
    }
    const bool lasting = fabsf(half[0][0]) > halfRatio * fabsf(half[0][1]) && fabsf(half[1][0]) > halfRatio * fabsf(half[1][1]);
    const bool slip = speed > 6 && asked > 1.05f && got > 0.9f && asked > slipRatio * got && lasting;
    if (!slip) {
      slipping = 0;
      return;
    }
    worstSlip = fmaxf(worstSlip, asked / got - 1);
    if (++slipping < slipScans) return;
    slipped = true;
    if (got < friction) friction = fmaxf(Vehicle::profile().lowestGrip, friction + 0.4f * (got - friction));
  }

  // With an IMU the limit shows itself: once the tyres slide, the force they still give is all there is.
  // used: friction that the measured acceleration needs. sliding: the tyres do not do what was asked.
  void observeForce(float used, bool sliding) {
    sliding ? ++slides : slides = 0;
    // Slip of real tyres is harder to tell from a delay, so correct a false alarm sooner there.
    const bool shared = Vehicle::profile().sharedGrip;
    // While the force is still building up it says nothing about the limit.
    const bool settled = used < lastUsed + 0.05f;
    lastUsed = used;
    if (slides >= 3 && settled && used < friction) {
      friction = fmaxf(0.5f * nominal(), friction + 0.4f * (used - friction));
      slipped = true;
    } else if (!sliding && used > (shared ? 0.7f : 0.85f) * friction) {
      friction = fminf(nominal(), friction + 0.003f);  // Holding well: try a little more, or a low value stays
    }
    if (used > friction) {
      friction = fminf(nominal(), friction + 0.5f * (used - friction));  // It held, so there is more
    }
    if (place < 0) {
      before += 0.007f * (friction - before);
      return;
    }
    // The same for this part of the track alone. It keeps what it learned until the car comes by again.
    Section& s = section[index(place)];
    const float now = felt(index(place));
    if (slides >= 3 && settled && used < now) {
      s.local = fmaxf(0.5f * nominal(), now + 0.4f * (used - now));
      s.proof = fminf(1, s.proof + 0.34f);
    } else if (!sliding && used > 0.85f * now) {
      s.local = fminf(nominal(), fmaxf(now + 0.003f, used));
      s.proof = fminf(1, s.proof + 0.1f);
    }
    // Between corners the estimate goes to what the map knows, not to the dry value.
    if (slides < 3) friction += 0.2f * (fminf(friction + 0.02f, gripAt(place)) - friction);
  }

  // Grip that all sections with evidence have together
  void summarize() {
    float sum = 0.5f * before, weight = 0.5f;
    for (const Section& s : section) {
      sum += s.proof * s.local;
      weight += s.proof;
    }
    common = sum / weight;
  }

  // Tracking of the racing line at a position along the lap.
  void observeTracking(float along, float lateral, float heading, float excessSpeed) {
    Section& s = section[index(along)];
    const float strain = fmaxf(fmaxf(fabsf(lateral) / 0.45f, fabsf(heading) / 0.12f),
                               fmaxf(excessSpeed / 1.5f, worstSlip / 0.06f));
    worstSlip = 0;
    s.strain = fmaxf(s.strain, strain);
    s.seen = true;
  }

  // Once per lap: small steps up where the car had margin, a large one down where it was at the limit.
  void finishLap() {
    summarize();
    for (int i = 0; i < sections; ++i) {
      Section& s = section[i];
      if (!s.seen || s.strain <= 1) continue;
      // The mistake is usually made before the corner, so the sections leading into it pay as well.
      penalize(s, 0.95f);
      penalize(section[(i + sections - 1) % sections], 0.97f);
      penalize(section[(i + sections - 2) % sections], 0.98f);
    }
    for (Section& s : section) {
      if (s.seen && !s.penalized && s.strain < 0.7f) s.factor = fminf(s.ceiling, s.factor + 0.01f);
      s.strain = 0;
      s.seen = s.penalized = false;
    }
    // One slip event may be a measurement error. Recover from it slowly, but not after a second one.
    if (slipped) ++slipLaps;
    else if (slipLaps < 2) friction = fminf(nominal(), friction + 0.015f);
    slipped = false;
  }

 private:
  struct Section {
    float factor = 1, ceiling = highestFactor(), strain = 0;
    bool seen = false, penalized = false;
    float local = nominal(), proof = 0;  // Grip felt here, and how sure that is, 0 to 1
  };
  Section section[sections];
  float place = -1, common = nominal(), before = nominal();
  float felt(int i) const { return common + section[i].proof * (section[i].local - common); }

  struct Turn {
    float requested, measured, distance, dt;
  };
  static constexpr int window = 7, slipScans = 3;
  static constexpr float slipRatio = 1.05f, halfRatio = 1.04f;
  Turn turns[window] = {};
  int next = 0, filled = 0, slipping = 0, slipLaps = 0;
  float friction = nominal(), worstSlip = 0;
  bool slipped = false;
  int slides = 0;
  float lastUsed = 0;

  static int index(float along) { return int(bound(along, 0, 0.9999f) * sections); }

  static void penalize(Section& s, float by) {
    // Remember the level that failed, so the factor settles below it instead of oscillating.
    s.ceiling = fminf(s.ceiling, fmaxf(lowestFactor, s.factor * (0.5f + 0.5f * by)));
    s.factor = fmaxf(lowestFactor, fminf(s.factor * by, s.ceiling));
    s.penalized = true;
  }
};
