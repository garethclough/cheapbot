#include "trip_mode.hh"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "robot_context.hh"

void TripMode::start(const Trip &trip)
{
  trip_ = trip;
  replans_ = 0;
  doorwayScanStep = DoorwayScanStep::NONE;
  recovery = Recovery::NONE;
}

void TripMode::replace(const Trip &trip)
{
  trip_ = trip;
}

// The stop-and-scan before a doorway (see Trip::scanBefore): stop, wait a
// moment for the robot to settle, take one scan and add it to the map,
// matching it like a room scan.
void TripMode::doorwayScan()
{
  constexpr auto SETTLE_TIME = std::chrono::milliseconds(700);
  switch (doorwayScanStep) {
    case DoorwayScanStep::NONE:
      robot.setSpeed(0.0, 0.0);
      robot.cancelDrivingScan();
      doorwayStoppedAt = std::chrono::steady_clock::now();
      doorwayScanStep = DoorwayScanStep::SETTLE;
      robot.publishLog("At a doorway: stopping to scan before crossing");
      break;
    case DoorwayScanStep::SETTLE:
      if (std::chrono::steady_clock::now() - doorwayStoppedAt >= SETTLE_TIME) {
        robot.waitingForLidarData = true;   // ask onLidar for the next scan
        doorwayScanStep = DoorwayScanStep::WAIT_FOR_SCAN;
      }
      break;
    case DoorwayScanStep::WAIT_FOR_SCAN:
      if (!robot.waitingForLidarData) {
        robot.processLidarData(false);   // add to the map, keeping what's there
        robot.publishCoordinates();
        trip_.legScanned = true;
        doorwayScanStep = DoorwayScanStep::NONE;
        robot.publishLog("Doorway scan done");
      }
      break;
  }
}

// When the way is blocked: stop, remember what's in the way, back up a
// little, then plan the trip again from there, round it (the planner keeps
// clear of Robot::obstaclePoints). The robot can't see behind it, so it only
// backs up a short way, along the way it came.
void TripMode::startRecovery(const std::string &why, const std::vector<Coordinate> &blocking)
{
  constexpr auto BACK_UP_TIME = std::chrono::milliseconds(1500);   // 0.15 m at 0.1 m/s
  constexpr std::size_t MAX_OBSTACLE_POINTS = 5000;
  robot.setSpeed(0.0, 0.0);
  robot.cancelDrivingScan();
  robot.obstaclePoints.insert(robot.obstaclePoints.end(), blocking.begin(), blocking.end());
  if (robot.obstaclePoints.size() > MAX_OBSTACLE_POINTS)
    robot.obstaclePoints.erase(robot.obstaclePoints.begin(),
                               robot.obstaclePoints.end() - MAX_OBSTACLE_POINTS);
  robot.publishLog(why + ": backing up to find another way");
  recovery = Recovery::BACKING_UP;
  recoveryUntil = std::chrono::steady_clock::now() + BACK_UP_TIME;
}

void TripMode::step()
{
  constexpr double STOP_DISTANCE = 0.3;   // metres from the front: stop if closer...
  constexpr double MIN_GAP = 0.12;        // ...or always, if this close
  constexpr double WAYPOINT_TOLERANCE = 0.15;              // metres
  constexpr double TURN_FIRST_ANGLE = 10.0 * M_PI / 180.0; // radians
  constexpr double MAX_SPEED = 0.5;                        // m/s

  if (recovery == Recovery::BACKING_UP) {
    if (std::chrono::steady_clock::now() < recoveryUntil) {
      robot.setSpeed(-0.1, 0.0);
    } else {
      robot.setSpeed(0.0, 0.0);
      recovery = Recovery::NONE;
      doorwayScanStep = DoorwayScanStep::NONE;
      ++replans_;
      events.tripBlocked();
    }
    return;
  }

  if (trip_.current >= trip_.waypoints.size()) {
    robot.setSpeed(0.0, 0.0);
    events.modeEnded();
    return;
  }

  const Coordinate &target = trip_.waypoints[trip_.current];
  const Pose &pose = robot.currentPose();
  const double dx = target.x - pose.position.x;
  const double dy = target.y - pose.position.y;
  const double distance = std::hypot(dx, dy);

  if (distance < WAYPOINT_TOLERANCE) {
    trip_.current++;
    trip_.legScanned = false;
    if (trip_.current >= trip_.waypoints.size()) {
      robot.setSpeed(0.0, 0.0);
      robot.cancelDrivingScan();
      if (trip_.middle)
        robot.publishLog("In the middle of the room");
      else if (trip_.viewpoint)
        robot.publishLog("Reached another spot in " + roomLabel(trip_.targetRoomNumber) +
                   ", scanning from here");
      else
        robot.publishLog(trip_.targetRoomNumber >= 0
                       ? "Arrived in " + roomLabel(trip_.targetRoomNumber) + ", scanning it"
                       : std::string("Arrived in the next room, scanning it"));
      events.tripArrived();
    } else {
      robot.publishLog("Next room: reached waypoint " +
                 std::to_string(trip_.current) + " of " +
                 std::to_string(trip_.waypoints.size()));
    }
    return;
  }

  const double headingError =
      Pose::normalizeAngle(std::atan2(dy, dx) - pose.yaw);
  double turn = std::clamp(1.5 * headingError, -0.5, 0.5);

  // Facing a doorway that needs a scan first: take it before setting off.
  if (trip_.current < trip_.scanBefore.size() &&
      trip_.scanBefore[trip_.current] && !trip_.legScanned &&
      std::fabs(headingError) <= TURN_FIRST_ANGLE) {
    doorwayScan();
    return;
  }

  std::vector<Coordinate> blocking;
  if (std::fabs(headingError) > TURN_FIRST_ANGLE) {
    // Face the waypoint first, turning on the spot.
    if (robot.tooCloseToTurn(blocking)) {
      startRecovery("Too close to something to turn", blocking);
      return;
    }
    if (std::fabs(turn) < 0.1)
      turn = std::copysign(0.1, turn);
    robot.setSpeed(0.0, turn);
    robot.cancelDrivingScan();
  } else {
    // Something in the way before the waypoint?
    const double ahead = robot.clearDistanceAhead(distance, blocking);
    if (ahead < MIN_GAP || (ahead < STOP_DISTANCE && ahead < distance)) {
      char why[64];
      std::snprintf(why, sizeof why, "Something in the way %.2f m ahead", ahead);
      startRecovery(why, blocking);
      return;
    }
    // Drive towards it, slowing down for the last metre or so.
    double forward = std::clamp(0.8 * distance, 0.1, MAX_SPEED);
    robot.setSpeed(forward, turn);
    robot.correctPoseWhileDriving(turn);
  }
}

std::string TripMode::describe() const
{
  if (doorwayScanStep != DoorwayScanStep::NONE)
    return "Stopped at a doorway, scanning before crossing";
  if (trip_.middle)
    return "Driving to the middle of the room, to start the map there";
  if (trip_.viewpoint)
    return "Driving to another spot in " + roomLabel(trip_.targetRoomNumber);
  std::string destination = trip_.targetRoomNumber >= 0
      ? roomLabel(trip_.targetRoomNumber) : std::string("the next room");
  return "Driving to " + destination + " (waypoint " +
         std::to_string(trip_.current + 1) + " of " +
         std::to_string(trip_.waypoints.size()) + ")";
}
