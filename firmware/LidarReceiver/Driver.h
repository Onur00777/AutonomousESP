#pragma once

#include "ConeNet.h"
#include "Corridor.h"
#include "KnownLayout.h"
#include "Mpc.h"
#include "LidarDecoder.h"
#include "Odometry.h"
#include "TrackMap.h"

struct Command {
  int16_t steering;
  uint16_t throttle, brake;
  Point target;
  uint16_t cones;
  float speed, targetSpeed;
  Point line[Corridor::capacity];
  // Only with motion samples
  bool sensing;
  float grip, slip, pedalLimit;
  uint16_t health;  // Bits 0-3: wheel sensors in use, 4: IMU in use, 5: mission finished, 8-13: laps driven
  bool recognizing;
  uint64_t coneMask;  // Bit k: group k of the scan is a cone
};

class Driver {
 public:
  // Work that no scan waits for: the next slice of a new racing line. May run at the same time as drive().
  // Returns false when there is nothing to do.
  bool think() { return trackMap.plan(); }

  Command drive(const LidarScan& scan) {
    // +x forward, +y right. No vehicle pose or speed is supplied by the simulator.
    int hits = cluster(scan);
    if (scan.teamCar != teamCar) {
      teamCar = scan.teamCar;
      trackMap.stopPlanning();  // It reads the profile
      Vehicle::profile() = VehicleProfile();
#ifdef TEAM_CAR
      if (teamCar) Vehicle::profile() = TEAM_CAR();
#endif
      odometry.restart();
    }
    recognizing = scan.recognize;
    bool sessionReset = false;
    int count = odometry.update(scan, cones, coneSides, hits, looks,
                                      replies, linkLatency, sessionReset);
    if (sessionReset) {
      mpc.forget();
      for (Input& reply : replies) reply = fullBrake;
      corridor.observedWidth = 4.5f;
      filteredLimit = 0;
      trackMap.reset();
      lapsDriven = 0;
      leftStart = finished = false;
      startLine = {};
      stopAt = 1e9f;
      odometry.pose = layout.begin(Mission(scan.mission));
    }
    const int followed = count;
    coneMask = 0;
    if (scan.recognize) keepCones(hits, count);
    if (layout.active()) layout.correct(odometry.pose, cones, hits);
    else trackMap.localize(odometry.pose, odometry.distance, cones, coneSides, hits);
    if (trackMap.lost()) {
      trackMap.reset();
      mpc.pause();
      startLine = seenFrom(odometry.pose, startLine);
      odometry.rebase();
      travelledTo = {};
    }
    if (odometry.fused) {
      if (!sessionReset) feelGrip();
    } else if (!sessionReset && !trackMap.jumped()) {
      const float travelled = hypotf(odometry.pose.x - travelledTo.x, odometry.pose.y - travelledTo.y);
      trackMap.learned.observeTurn(odometry.requestedBend * travelled, angleDelta(odometry.pose.yaw, travelledTo.yaw),
                                   travelled, odometry.elapsed);
    }
    odometry.vehicle.grip = trackMap.learned.grip();
    corridor.gripScale = trackMap.learned.grip() / 1.45f * Vehicle::profile().discoveryShare;
    const Vehicle& vehicle = odometry.vehicle;
    // The reply takes effect one link latency after the scan, so plan from where the car will be then.
    ahead = vehicle;
    ahead.position = {};
    ahead.yaw = 0;
    const int late = Vehicle::profile().steerScansLate;
    for (int i = 0; i < 4; ++i) ahead.advance({replies[late].steering, replies[0].throttle, replies[0].brake}, linkLatency / 4);
    // A slow steering actuator still works through the older replies.
    for (int k = late - 1; k >= 0; --k) {
      for (int i = 0; i < 4; ++i) ahead.advance({replies[k].steering, replies[0].throttle, replies[0].brake}, 0.05f / 4);
    }
    if (layout.active()) return remember(driveLayout(hits), sessionReset);
    findCorridor(count, sessionReset);
    if (scan.recognize) {
      // Back to the numbering of the odometry
      int8_t sides[Odometry::maxCones] = {};
      for (int i = 0; i < count; ++i) sides[origin[i]] = coneSides[i];
      odometry.updateSides(sides, followed);
    } else {
      odometry.updateSides(coneSides, count);
    }
    trackMap.update(odometry.pose, odometry.distance, cones, coneSides, hits, corridor);
    travelledTo = odometry.pose;
    TrackMap::Reference reference;
    const Pose2D& pose = odometry.pose;
    const float c = cosf(pose.yaw), s = sinf(pose.yaw);
    const Pose2D aheadPose = {pose.x + c * ahead.position.x - s * ahead.position.y,
                              pose.y + s * ahead.position.x + c * ahead.position.y, pose.yaw + ahead.yaw};
    const bool attackMode = trackMap.reference(aheadPose, ahead.speed, reference) &&
                            trackMap.extractCorridor(odometry.pose, vehicle.speed, corridor);
    if (scan.mission == uint8_t(Mission::laps)) countLaps(scan.laps, attackMode);
    Command result = {};
    result.cones = uint16_t(hits) | (attackMode ? 0x8000u : 0u);
    result.speed = vehicle.speed;
    result.brake = 1000;
    for (int i = 0; i < corridor.count; ++i) result.line[i] = corridor.gates[i].line;
    if (corridor.count) {
      const float bend = fabsf(corridor.gates[0].bend);
      const float reach = attackMode ? bound(3.0f + 0.34f * vehicle.speed, 2.5f, 14.5f) : lookahead(ahead.speed, bend);
      const Point goal = aimFromPose(ahead.position, ahead.yaw, reach);
      result.target = {ahead.position.x + goal.x * cosf(ahead.yaw) - goal.y * sinf(ahead.yaw),
                       ahead.position.y + goal.x * sinf(ahead.yaw) + goal.y * cosf(ahead.yaw)};
      if (attackMode) {
        filteredLimit = 0;
        // At speed the nose points into the corner, because the rear axle slides a little.
        reference.heading -= Vehicle::profile().rearSlip * ahead.speed * ahead.speed * reference.curvature;
        slowForFinish(reference);
        // A car that turns the moment it steers gains nothing from the model.
        const bool planned = Vehicle::profile().sharedGrip;
        if (planned) planAhead(trackMap.exactReference());
        followLine(result, reference, planned);
        trackMap.learned.observeTracking(trackMap.progress(), reference.lateral, reference.heading,
                                         ahead.speed - reference.speed);
      } else {
        explore(result, goal, bend, count);
      }
    }
    if (!corridor.count || finished) stopOnArc(result);
    return remember(result, sessionReset);
  }

  const TrackMap& map() const { return trackMap; }
  const Odometry& motion() const { return odometry; }

 private:
  // Last steps for every reply: sensor feedback, and keeping it for the next prediction.
  Command remember(Command result, bool sessionReset) {
    result.sensing = odometry.sensing;
    result.recognizing = recognizing;
    result.coneMask = coneMask;
    if (odometry.sensing) limitSlip(result, sessionReset);
    replies[2] = replies[1];
    replies[1] = replies[0];
    replies[0] = {result.steering * 0.001f * Vehicle::profile().maxSteering, result.throttle * 0.001f, result.brake * 0.001f};
    return result;
  }

  // Scan transmission, planning, USB and one browser frame. Tested against 0-67 ms.
  static constexpr float linkLatency = 0.035f;

  Point cones[Odometry::maxCones];
  int8_t coneSides[Odometry::maxCones] = {};
  ScanClusters clusters;
  float looks[ScanClusters::capacity] = {};
  uint8_t origin[Odometry::maxCones] = {};
  uint64_t coneMask = 0;  // Groups of the last scan that count as cones
  float filteredLimit = 0;
  Pose2D travelledTo = {};  // Map pose after the previous scan
  Odometry odometry;
  TrackMap trackMap;
  bool teamCar = false;
  Input replies[3] = {fullBrake, fullBrake, fullBrake};  // To the previous scans, newest first
  Vehicle ahead;  // Predicted state when the next reply takes effect, in the scan frame
  Corridor corridor, remembered;
  int rememberedAge = 0;
  static constexpr float slipTarget = 0.13f;
  float pedalScale = 1;
  PathMpc mpc;
  float bend = 0, runsWide = 0;  // Curvature from the model, and how far from the line it expects to get
  bool recognizing = false;
  int wideScans = 0;
  KnownLayout layout;
  Pose2D startLine = {};  // In the frame of the map, which begins anew when a map is given up
  int lapsDriven = 0;
  bool leftStart = false, finished = false;
  float stopAt = 1e9f;    // Distance left to the point where the car has to stand still
  float lastAsked = 0, finishedAt = 0;
  Pose2D lastPose = {};

  static float lookahead(float speed, float bend) {
    return bound((3.0f + 0.28f * speed) / (1 + 4.0f * bend), 2.5f, 9.5f);
  }

  // A pose of the same frame as seen from another one.
  static Pose2D seenFrom(const Pose2D& from, const Pose2D& pose) {
    const float c = cosf(from.yaw), s = sinf(from.yaw), dx = pose.x - from.x, dy = pose.y - from.y;
    return {c * dx + s * dy, c * dy - s * dx, angleDelta(pose.yaw, from.yaw)};
  }

  float stopDecel() const { return 0.55f * ahead.grip * Vehicle::profile().lengthGrip * 9.81f; }
  float stopSpeed() const { return stopAt < 1e8f ? sqrtf(2 * stopDecel() * fmaxf(0, stopAt)) : 1e3f; }

  void slowForFinish(TrackMap::Reference& reference) const {
    if (stopSpeed() >= reference.speed) return;
    reference.speed = stopSpeed();
    reference.accel = -stopDecel();
  }

  // Counts laps where the car started and brings it to a stop behind the line after the last one.
  void countLaps(int wanted, bool mapped) {
    constexpr float runOut = 23;  // Behind the line; the rules allow 30 m
    const Pose2D at = seenFrom(startLine, odometry.pose);
    const bool near = fabsf(at.y) < 5 && fabsf(at.yaw) < 1.2f && fabsf(at.x) < 30;
    if (hypotf(at.x, at.y) > 40) leftStart = true;
    if (leftStart && near && at.x >= 0) {
      leftStart = false;
      ++lapsDriven;
      if (wanted && lapsDriven == wanted) finishedAt = odometry.distance - at.x;
    }
    if (!wanted) return;
    if (lapsDriven >= wanted) {
      stopAt = finishedAt + runOut - odometry.distance;
    } else if (lapsDriven == wanted - 1 && leftStart) {
      // Before the line the way to it is known from the map, or by sight on the last metres.
      if (mapped) stopAt = trackMap.toStart() + runOut;
      else stopAt = near && at.x < 0 ? runOut - at.x : 1e9f;
    }
    if (lapsDriven >= wanted && (stopAt < 0.5f || ahead.speed < 0.4f)) finished = true;
  }

  // Acceleration and Skidpad: the line is known, so there is nothing to search for.
  Command driveLayout(int hits) {
    const Pose2D& pose = odometry.pose;
    const float c = cosf(pose.yaw), s = sinf(pose.yaw);
    const Pose2D at = {pose.x + c * ahead.position.x - s * ahead.position.y,
                       pose.y + s * ahead.position.x + c * ahead.position.y, pose.yaw + ahead.yaw};
    TrackMap::Reference reference = layout.reference(at, ahead.speed, ahead.grip);
    Command result = {};
    result.cones = uint16_t(hits) | 0x8000u;
    result.speed = odometry.vehicle.speed;
    reference.heading -= Vehicle::profile().rearSlip * ahead.speed * ahead.speed * reference.curvature;
    followLine(result, reference);
    // A drag race: ask for everything and leave the slip to the motor controllers.
    if (layout.launching() && reference.accel >= 0) result.throttle = 1000;
    if (layout.arrived() && ahead.speed < 0.6f) finished = true;
    if (finished) stopOnArc(result);
    for (int i = 0; i < Corridor::capacity; ++i) {
      const Pose2D p = seenFrom(pose, layout.line(layout.progress() + 2.5f * (i + 1)));
      result.line[i] = {p.x, p.y};
    }
    result.target = result.line[1];
    return result;
  }

  // The way is lost. Straightening the wheels would leave the road at the next bend, and braking with all the
  // grip leaves none for turning: stay on the arc and let the steering fade out.
  void stopOnArc(Command& result) {
    const VehicleProfile& car = Vehicle::profile();
    const float angle = 0.93f * replies[0].steering;
    result.steering = lroundf(1000 * angle / car.maxSteering);
    result.brake = lroundf(1000 * Vehicle::pedalLimit(tanf(angle) / car.wheelbase, ahead.speed, ahead.grip));
  }

  // Compare what the tyres were asked for with what the IMU and the wheels felt during the last scan.
  void feelGrip() {
    const MotionFilter& felt = odometry.sensors;
    const VehicleProfile& car = Vehicle::profile();
    const float v = felt.speed, weight = 9.81f + 0.6125f * car.liftArea * v * v / car.mass;
    if (!felt.imuGood || v < 4) return;
    const float along = felt.ax * car.inertia / (car.mass * car.lengthGrip * weight), across = felt.ay / weight;
    const float asked = odometry.requestedBend * v * v / weight, brake = replies[1].brake;
    // The delays are not known exactly: a shortfall counts only once it lasts.
    const float room = car.sharedGrip ? 0.07f : 0.04f;  // Tyres with slip never follow the steering exactly
    const bool wide = asked * across > 0 && fabsf(asked) > (1 + room) * fabsf(across) + 0.6f * room &&
                      fabsf(across) > 0.4f && fabsf(asked - lastAsked) < 0.2f;
    lastAsked = asked;
    wideScans = wide ? wideScans + 1 : 0;
    bool sliding = wideScans >= 3 || (felt.carSlip > 0.08f && fabsf(along) > 0.45f);
    float used = hypotf(along, across);
    // Only with a steady pedal: while it moves, the delay is not known well enough to say which request acted.
    if (!car.sharedGrip && brake > 0.3f && replies[2].brake > 0.3f && fabsf(brake - replies[2].brake) < 0.15f) {
      // This car brakes with a share of the grip that is there. Below the limit the deceleration tells all of
      // it, at the limit the whole acceleration does.
      const float drag = 0.6125f * car.dragArea * v * v / (car.mass * weight) + car.rolling;
      used = fmaxf(used, (-along - drag) / fmaxf(brake, replies[2].brake));
      sliding = true;
    }
    trackMap.learned.observeForce(used, sliding);
  }

  // Outer traction and brake control. The fast loop that catches a single wheel belongs into the motor
  // controllers. This one lowers the pedals when they ask for more than the tyres can use.
  void limitSlip(Command& result, bool sessionReset) {
    const MotionFilter& felt = odometry.sensors;
    if (sessionReset) pedalScale = 1;
    pedalScale = felt.slip > slipTarget ? fmaxf(0.25f, pedalScale - 0.05f - 2 * (felt.slip - slipTarget))
                                        : fminf(1, pedalScale + 0.06f);
    result.throttle = lroundf(result.throttle * pedalScale);
    result.brake = lroundf(result.brake * pedalScale);
    result.grip = trackMap.learned.grip();
    result.slip = felt.slip;
    result.pedalLimit = pedalScale;
    result.health = felt.imuGood << 4;
    for (int i = 0; i < 4; ++i) result.health |= felt.wheelGood[i] << i;
    result.health |= finished << 5 | (lapsDriven & 63) << 8;
  }

  // Discovery lap: drive the locally visible corridor.
  void explore(Command& result, Point goal, float bend, int count) {
    const float curvature = 2 * goal.y / fmaxf(1, goal.x * goal.x + goal.y * goal.y);
    const float effCurv = fmaxf(0.0f, fabsf(curvature) - 0.012f);
    // The corridor speed already carries the caution of the first lap. Taking it twice made the car leave the track
    // now and then after a wrong map had been dropped at speed.
    const float share = Vehicle::profile().sharedGrip ? corridor.gripScale : ahead.grip / 1.45f;
    const float latGrip = share * (12.6f + 0.0058f * ahead.speed * ahead.speed);
    const float curveCap = effCurv > 1e-4f ? sqrtf(latGrip / effCurv) : 60.0f;
    const float rawLimit = fminf(corridor.speed, curveCap);
    if (filteredLimit <= 0.1f || rawLimit <= filteredLimit) {
      filteredLimit = rawLimit;
    } else {
      // Bound the upward recovery rate so one-frame far-gate dropouts never cause gas-brake pumping.
      filteredLimit = fminf(rawLimit, fmaxf(ahead.speed + 1.8f, filteredLimit + 0.55f));
    }
    if (stopSpeed() < filteredLimit) filteredLimit = stopSpeed();
    float accelFF = 0.0f;
    if (corridor.count >= 2) {
      const float v0 = corridor.gates[0].speed;
      const float v1 = corridor.gates[1].speed;
      const float ds = fmaxf(1.5f, corridor.gates[1].station - corridor.gates[0].station);
      if (v1 > v0) accelFF = bound((v1 * v1 - v0 * v0) / (2.0f * ds), 0.0f, 9.0f);
    }
    chooseControl(result, Vehicle::steerFor(curvature, ahead.speed), filteredLimit, bend, accelFF, count);
  }

  // Pick the corridor from this scan, but do not let one bad scan replace a longer consistent one.
  void findCorridor(int count, bool sessionReset) {
    const Pose2D& pose = odometry.pose;
    if (sessionReset || !pose.x) {
      remembered.count = rememberedAge = 0;
    } else {
      const float c = cosf(lastPose.yaw), s = sinf(lastPose.yaw);
      const float dx = pose.x - lastPose.x, dy = pose.y - lastPose.y;
      remembered.transport({c * dx + s * dy, c * dy - s * dx}, angleDelta(pose.yaw, lastPose.yaw));
    }
    lastPose = pose;

    corridor.confirmed = odometry.confirmed;
    corridor.build(cones, count, coneSides, &remembered);
    if (remembered.count) {
      const float seen = corridor.count ? corridor.gates[corridor.count - 1].station : 0;
      const float known = remembered.seenLength();
      const bool shorter = seen < 7.0f && seen < known - 3.0f;
      if (rememberedAge < 10 && (shorter || corridor.deviation(remembered) > 1.2f)) {
        ++rememberedAge;
        const float width = corridor.observedWidth;
        corridor = remembered;
        corridor.observedWidth = width;
        corridor.replan(cones, count);
        return;
      }
    }
    if (!corridor.count) {
      // A wrong left/right label can hide the only corridor. Relabel from geometry alone.
      memset(coneSides, 0, sizeof(coneSides));
      corridor.build(cones, count, coneSides);
      // Still nothing: the car may be pointing across the track. Search along other headings too.
      const float headings[] = {0.4f, -0.4f, 0.8f, -0.8f};
      for (int i = 0; i < 4 && !corridor.count; ++i) {
        memset(coneSides, 0, sizeof(coneSides));
        corridor.build(cones, count, coneSides, nullptr, headings[i]);
      }
    }
    remembered = corridor;
    rememberedAge = 0;
  }

  // Curvature feedforward with critically damped error feedback, plus feedforward of the profile's
  // acceleration. The map profile already accounts for motor power, drag, downforce and grip.
  // Look one second along the racing line and let the model choose the steering.
  void planAhead(const TrackMap::Reference& ref) {
    const VehicleProfile& car = Vehicle::profile();
    float way = 0, v = ahead.speed;
    for (int k = 0; k < PathMpc::horizon; ++k) {
      const TrackMap::TrackNode node = trackMap.lineAhead(way + 0.5f * v * PathMpc::dt);
      // The speed follows the profile. A car that is too fast gets there by braking.
      const float next = fmaxf(3, v + bound(node.speed - v, -12 * PathMpc::dt, 8 * PathMpc::dt));
      const float weight = 9.81f + 0.6125f * car.liftArea * v * v / car.mass;
      const float pedal = car.sharedGrip ? fminf(0.8f, fabsf(next - v) / PathMpc::dt / (ahead.grip * weight)) : 0;
      mpc.path[k] = {node.curvature, fmaxf(3, v), 0.985f * ahead.grip * weight * sqrtf(1 - pedal * pedal) / fmaxf(9, v * v)};
      way += v * PathMpc::dt;
      v = next;
    }
    const float wheels = tanf(ahead.steering) / (car.wheelbase + car.understeer * ahead.speed * ahead.speed);
    const float driven = car.yawTime > 0 ? ahead.asked : wheels;
    const float last = tanf(replies[0].steering) / (car.wheelbase + car.understeer * ahead.speed * ahead.speed);
    const PathMpc::Start start = {ref.lateral, ref.heading, driven, wheels, last};
    mpc.learn(start, trackMap.lineAhead(0).curvature, ahead.speed, odometry.elapsed);
    bend = mpc.solve(start, runsWide);
  }

  void followLine(Command& result, const TrackMap::Reference& ref, bool planned = false) const {
    const float v = ahead.speed;
    const float reach = 2.2f + Vehicle::profile().reachTime * v;
    const float curvature = planned ? bend
                                    : ref.curvature - ref.lateral / (reach * reach) - 1.8f * sinf(ref.heading) / reach;

    // Slow down while far from the line: the profile is only valid on it.
    // The model also says when the car will run wide at this speed, before it does.
    // On a slippery track the model knows less, so take less.
    const float room = !planned ? 0.35f : trackMap.learned.grip() < 0.95f * GripLearner::nominal() ? 0.15f : 0.25f;
    const float off = planned ? fmaxf(fabsf(ref.lateral), runsWide) : fabsf(ref.lateral);
    const float target = ref.speed * (1 - (planned ? 0.5f : 0.25f) * bound(off - room, 0.0f, 1.0f));
    const float pressure = 0.6125f * v * v;
    const VehicleProfile& car = Vehicle::profile();
    const float load = car.mass * 9.81f + car.liftArea * pressure;
    const float resist = car.dragArea * pressure + car.rolling * load;
    const float motor = fmaxf(1, Vehicle::driveForce(v));
    const float force = car.inertia * (ref.accel + 4.0f * (target - v)) + resist;
    const float most = Vehicle::pedalLimit(curvature, v, ahead.grip, v - target);
    const float throttle = bound(force / motor, 0.0f, car.sharedGrip ? fminf(1, most * ahead.grip * load / motor) : 1.0f);
    const float brake = force < -60.0f ? bound(-force / (ahead.grip * load), 0.0f, most) : 0.0f;
    // Steering at the grip limit leaves nothing for the brakes: the car then holds its speed through the
    // corner and runs wide. Reserve the share of the friction circle that the requested braking needs.
    const float braking = car.sharedGrip ? fminf(brake / car.brakeShare, 0.8f) : fminf(brake, 0.6f);
    const float lateralGrip = 0.985f * ahead.grip * load * sqrtf(1 - braking * braking);
    const float maxSteer = v < 2.5f ? car.maxSteering
                                    : fminf(car.maxSteering, atanf((car.wheelbase + car.understeer * v * v) * lateralGrip / (car.mass * v * v)));
    const float angle = bound(Vehicle::steerFor(curvature, v), -maxSteer, maxSteer);
    result.steering = lroundf(1000 * angle / car.maxSteering);
    result.throttle = lroundf(1000 * throttle);
    result.brake = lroundf(1000 * brake);
    result.targetSpeed = target;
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
    const VehicleProfile& car = Vehicle::profile();
    const float load = car.mass * 9.81f + pressure * car.liftArea;
    const float resist = car.dragArea * pressure + car.rolling * load;
    const float motor = fmaxf(1, Vehicle::driveForce(speed));
    const float error = target - speed;
    if (error >= -0.15f) {
      // Torque-curve inverse feedforward (drag + rolling resistance + target acceleration).
      const float desiredAccel = fmaxf(0.0f, error * 4.8f + (error > 0.05f ? 0.5f * accelFF : 0.0f));
      const float desiredForce = resist + car.inertia * desiredAccel;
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

  static float trailBrakeSteerLimit(float speed, float brake, float grip) {
    const VehicleProfile& car = Vehicle::profile();
    if (speed < 2.5f) return car.maxSteering;
    const float pressure = 0.6125f * speed * speed;
    const float load = car.mass * 9.81f + pressure * car.liftArea;
    const float maxLatAccel = grip * load / car.mass;
    // Giving up 30% of the lateral grip frees about 70% of the tire for braking.
    const float latShare = brake > 0.05f ? (1.0f - 0.3f * fminf(1.0f, brake * 1.2f)) : 0.98f;
    const float maxCurv = (latShare * maxLatAccel) / (speed * speed);
    return fminf(car.maxSteering, Vehicle::steerFor(maxCurv, speed));
  }

  void chooseControl(Command& result, float steer, float limit, float bend,
                     float accelFF, int count) const {
    const float biases[] = {0, -0.035f, 0.035f, -0.075f, 0.075f};
    const float bodyHalfWidth = Vehicle::profile().clearWidth;
    float best = 1e9f;
    // Receding horizon: evaluate steering and speed candidates along the corridor.
    for (int choice = 0; choice < Vehicle::profile().steerChoices; ++choice) {
      const float bias = biases[choice];
      for (int option = 0; option < 3; ++option) {
        const float target = fmaxf(2.5f, limit - option * 1.5f);
        Vehicle predicted = ahead;
        float cost = 12 * bias * bias + 1.1f * option;
        float firstThrottle = 0, firstBrake = 0, firstAngle = 0;
        for (int step = 0; step < 7; ++step) {
          float throttle = 0, brake = 0;
          longitudinalControl(target, predicted.speed, option ? 0.0f : accelFF, throttle, brake);
          float rawAngle = steer + bias;
          if (step > 0) {
            const Point goal = aimFromPose(predicted.position, predicted.yaw, lookahead(predicted.speed, bend));
            const float curv = 2 * goal.y / fmaxf(1.0f, goal.x * goal.x + goal.y * goal.y);
            const float decay = step < 3 ? 0.7f : 0.3f;
            rawAngle = Vehicle::steerFor(curv, predicted.speed) + bias * decay;
          }
          if (Vehicle::profile().sharedGrip) {
            const float most = Vehicle::pedalLimit(tanf(rawAngle) / Vehicle::profile().wheelbase, predicted.speed, predicted.grip,
                                                   predicted.speed - target);
            brake = fminf(brake, most);
            throttle = fminf(throttle, most * predicted.grip * Vehicle::profile().mass * 9.81f / fmaxf(1, Vehicle::driveForce(predicted.speed)));
          }
          const float maxSteer = trailBrakeSteerLimit(predicted.speed, brake, predicted.grip);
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
            const float clearance = fabsf(c * d.y - s * d.x) - bodyHalfWidth;
            if (clearance < 0.4f) cost += 30 * (0.4f - clearance) * (0.4f - clearance);
          }
        }
        if (cost < best) {
          best = cost;
          result.steering = lroundf(1000 * firstAngle / Vehicle::profile().maxSteering);
          result.throttle = lroundf(1000 * firstThrottle);
          result.brake = lroundf(1000 * firstBrake);
          result.targetSpeed = target;
        }
      }
    }
  }

  // Every group of returns, and what the network makes of its shape.
  int cluster(const LidarScan& scan) {
    clusters.find(scan);
    for (int i = 0; i < clusters.count; ++i) {
      cones[i] = clusters.centers[i];
      looks[i] = 0;
      if (!scan.recognize) continue;
      float features[ScanClusters::featureCount];
      clusters.describe(i, features);
      looks[i] = bound(ConeNet::evidence(features), -3, 3);
    }
    return clusters.count;
  }

  // Leave out what is no cone. The odometry keeps following everything: a barrier stands as still as a cone.
  void keepCones(int& hits, int& count) {
    int kept = 0, keptHits = 0;
    uint64_t confirmed = 0;
    for (int i = 0; i < count; ++i) {
      if (odometry.evidence[i] < 0) continue;
      if (i < hits) {
        ++keptHits;
        coneMask |= uint64_t(1) << i;
      }
      if (odometry.confirmed & (uint64_t(1) << i)) confirmed |= uint64_t(1) << kept;
      cones[kept] = cones[i];
      coneSides[kept] = coneSides[i];
      origin[kept++] = uint8_t(i);
    }
    odometry.confirmed = confirmed;
    count = kept;
    hits = keptHits;
  }
};
