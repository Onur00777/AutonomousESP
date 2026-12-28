#include "../firmware/LidarReceiver/TrackMap.h"
#include <cassert>
#include <cstdio>

// One clean lap, with a chosen lateral error in one section.
static void lap(GripLearner& learner, int badSection = -1, float error = 0) {
  for (int i = 0; i < GripLearner::sections; ++i)
    learner.observeTracking((i + 0.5f) / GripLearner::sections, i == badSection ? error : 0.05f, 0, 0);
  learner.finishLap();
}
static float at(const GripLearner& learner, int i) { return learner.factor((i + 0.5f) / GripLearner::sections); }

// Steady corner at 15 m/s in which the tyres hold the given share of the requested turn.
static void corner(GripLearner& learner, int scans, float share) {
  for (int i = 0; i < scans; ++i) learner.observeTurn(0.062f * 0.75f, 0.062f * 0.75f * share, 0.75f, 0.05f);
}

int main() {
  GripLearner learner;
  for (int i = 0; i < 50; ++i) lap(learner);
  assert(fabsf(at(learner, 5) - GripLearner::highestFactor()) < 1e-4f);  // Upper bound

  // A failed section drops at once, its approach follows, the rest of the track does not.
  lap(learner, 10, 0.8f);
  const float failed = at(learner, 10);
  assert(failed < 0.99f && at(learner, 9) < 1.02f && at(learner, 8) < 1.03f);
  assert(at(learner, 20) > 1.03f && at(learner, 12) > 1.03f);
  // It recovers, but settles below the level that failed.
  for (int i = 0; i < 50; ++i) lap(learner);
  assert(at(learner, 10) > failed && at(learner, 10) < GripLearner::highestFactor() - 0.02f);
  for (int i = 0; i < 100; ++i) lap(learner, 10, 0.8f);
  assert(at(learner, 10) >= GripLearner::lowestFactor);  // Lower bound

  // No slip, or one disturbed scan, leaves the friction alone. Lasting slip finds the real value.
  learner.reset();
  assert(at(learner, 10) == 1 && learner.grip() == GripLearner::nominal());
  corner(learner, 40, 1);
  corner(learner, 1, 0.4f);
  corner(learner, 40, 1);
  assert(learner.grip() == GripLearner::nominal());
  corner(learner, 30, 0.9f);
  const float expected = 0.9f * 0.062f * 225 / (9.81f + 0.6125f * 2.4f * 225 / 300);
  assert(fabsf(learner.grip() - expected) < 0.01f);

  // Dropping the map, which a session reset also does, forgets everything learned.
  static TrackMap map;
  map.learned = learner;
  map.reset();
  assert(map.learned.grip() == GripLearner::nominal() && at(map.learned, 10) == 1);
  std::puts("Grip learning: bounds, approach penalty, slip detection and reset OK");
}
