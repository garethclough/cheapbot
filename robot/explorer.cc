#include "explorer.hh"

#include <cmath>
#include <cstdio>

#include "robot_context.hh"
#include "route_planner.hh"

Explorer::Explorer(Robot &robot, RoutePlanner &planner)
    : robot(robot), planner(planner),
      scanRoom(robot, *this), align(robot, *this), trip(robot, *this),
      moveAndScanMode(robot, *this), moveForward(robot, *this)
{
}

void Explorer::step()
{
  if (stopped_)
    return;   // waiting for Continue (stop() stopped the wheels)
  if (mode)
    mode->step();
}

std::string Explorer::describe() const
{
  if (stopped_)
    return "Stopped (press Continue to carry on)";
  if (mode)
    return mode->describe();
  return finishedStatus.empty() ? "Idle" : finishedStatus;
}

// Running a scan, a trip, a line-up or a move & scan.
bool Explorer::busy() const
{
  return mode != nullptr && mode != &moveForward;
}

// ---------------------------------------------------------------- commands

void Explorer::reset()
{
  mode = nullptr;
  exploringHouse = false;
  stopped_ = false;
  exploreStart = ExploreStart::DONE;
  finishedStatus.clear();
  robot.waitingForLidarData = false;
  robot.setSpeed(0.0, 0.0);   // in case a reset arrives mid-turn
  robot.resetCoordinates();
}

// Run the room scan from the beginning, starting a new map.
bool Explorer::startScan(std::string &message)
{
  if (mode == &scanRoom) {
    message = "Room scan already in progress";
    return false;
  }
  robot.setSpeed(0.0, 0.0);   // in case a move & scan was mid-turn
  exploringHouse = false;   // a scan by hand ends an exploration
  stopped_ = false;
  finishedStatus.clear();
  scanRoom.start("this room", true);
  mode = &scanRoom;
  message = "Room scan started";
  return true;
}

// Map the whole house by itself. Scan this room (starting a new map), then
// keep driving to the nearest unvisited room and scanning it until there
// are none left. Progress arrives on /robot/log.
bool Explorer::exploreHouse(std::string &message)
{
  if (exploringHouse) {
    message = "Already exploring the house";
    return false;
  }
  if (busy()) {
    message = "Busy: wait for the current scan or move to finish";
    return false;
  }
  robot.setSpeed(0.0, 0.0);
  exploringHouse = true;
  stopped_ = false;
  exploreStart = ExploreStart::LINE_UP;
  firstRoomMiddle.reset();
  finishedStatus.clear();
  roomsExplored = 0;
  viewpointQueue.clear();
  viewpointsPlanned = false;
  robot.waitingForLidarData = false;
  startAlign();
  message = "Exploring the house: lining up with the walls";
  return true;
}

// Drive through a doorway into a room that hasn't been visited yet, then
// scan it. Refused if there are no rooms left.
bool Explorer::nextRoom(std::string &message)
{
  if (busy()) {
    message = "Busy: wait for the current scan or move to finish";
    return false;
  }
  Trip next;
  if (!planner.planNextRoom(next, message))
    return false;
  exploringHouse = false;   // one room by hand, not the whole house
  stopped_ = false;
  finishedStatus.clear();
  // The robot is leaving this room: fix its walls and outline as they are.
  robot.map.freezeRoomAt(robot.currentPose().position);
  startTrip(next);
  return true;
}

// Turn to targetYaw (radians), take one scan. Replies straight away;
// progress arrives on /robot/log.
bool Explorer::moveAndScan(double targetYaw, std::string &message)
{
  if (mode == &scanRoom) {
    message = "Busy: room scan in progress";
    return false;
  }
  exploringHouse = false;
  stopped_ = false;
  finishedStatus.clear();
  moveAndScanMode.start(targetYaw);
  mode = &moveAndScanMode;
  message = "Moving to " + radiansToDegreesString(targetYaw) + " to scan";
  return true;
}

// Stop where it is. Part way through exploring, it waits (turns, scans and
// trips just pause) until carryOn(); anything else is simply ended.
bool Explorer::stop(std::string &message)
{
  robot.setSpeed(0.0, 0.0);
  if (exploringHouse) {
    if (stopped_) {
      message = "Already stopped";
      return false;
    }
    stopped_ = true;
    robot.cancelDrivingScan();   // a fix asked for on the move would be stale
    message = "Stopped: Continue carries on exploring";
    robot.publishLog("Stopped part way through exploring");
    return true;
  }
  mode = nullptr;
  robot.waitingForLidarData = false;
  message = "Stopped";
  return true;
}

// Carry on exploring after stop().
bool Explorer::carryOn(std::string &message)
{
  if (!stopped_) {
    message = "Not stopped";
    return false;
  }
  stopped_ = false;
  message = "Carrying on exploring";
  robot.publishLog("Carrying on exploring");
  return true;
}

// ---------------------------------------------------------------- explore house

void Explorer::startTrip(const Trip &next)
{
  trip.start(next);
  mode = &trip;
}

void Explorer::startAlign()
{
  align.start(exploreStart == ExploreStart::LINE_UP);
  mode = &align;
}

// Lined up: reset every set of coordinates to here, so the map's axes run
// along the walls. Then either the first look round the room (to find its
// middle), or, in the middle, start the map with a proper scan of room 1.
void Explorer::startFromHere()
{
  if (firstRoomMiddle) {
    // Where it is from here, in the coordinates about to start: the robot
    // becomes (0, 0), facing along x.
    const Pose &pose = robot.currentPose();
    const double dx = firstRoomMiddle->x - pose.position.x;
    const double dy = firstRoomMiddle->y - pose.position.y;
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    firstRoomMiddle = Coordinate{c * dx + s * dy, -s * dx + c * dy};
  }
  robot.resetCoordinates();
  if (exploreStart == ExploreStart::LINE_UP) {
    exploreStart = ExploreStart::LOOK;
    scanRoom.start("this room (a first look, to find its middle)", true);
    mode = &scanRoom;
    robot.publishLog("Explore house: lined up with the walls; coordinates reset. "
               "A first look round the room, to find its middle");
    return;
  }
  exploreStart = ExploreStart::DONE;
  scanRoom.start("room 1", true);
  mode = &scanRoom;
  robot.publishLog("Explore house: lined up with the walls in the middle of the room; "
             "coordinates reset to (0, 0), starting the map from here");
}

// Called when a room scan has finished while exploring: set off for the next
// room, or stop if there isn't one.
void Explorer::continueExploring()
{
  std::string plan;
  Trip next;
  if (exploreStart == ExploreStart::LOOK) {
    // The first look is done: go to the middle of the room (or as near as
    // is clear), then line up with the walls and start the map there.
    exploreStart = ExploreStart::GO_TO_MIDDLE;
    if (planner.planMiddleTrip(next, firstRoomMiddle, plan)) {
      startTrip(next);
      robot.publishLog("Explore house: " + plan);
    } else {
      robot.publishLog("Explore house: starting from here (" + plan + ")");
      startAlign();
    }
    return;
  }
  // First, scan this room again from other spots, if there are clear ones.
  if (!viewpointsPlanned) {
    viewpointsPlanned = true;
    robot.publishLog("Explore house: " +
                     planner.planViewpoints(viewpointQueue, viewpointRoomNumber,
                                            roomsExplored == 0 ? firstRoomMiddle : std::nullopt));
  }
  if (nextViewpointTrip(next, plan)) {
    startTrip(next);
    robot.publishLog("Explore house: " + plan);
    return;
  }
  roomsExplored++;
  if (roomsExplored >= MAX_EXPLORE_ROOMS) {
    exploringHouse = false;
    finishedStatus = "Stopped exploring after " + std::to_string(roomsExplored) + " rooms";
    robot.publishLog("Explore house: stopped after " + std::to_string(roomsExplored) + " rooms");
    return;
  }
  if (!planner.planNextRoom(next, plan)) {
    exploringHouse = false;
    finishedStatus = "Finished exploring: " + std::to_string(roomsExplored) +
                     (roomsExplored == 1 ? " room mapped" : " rooms mapped");
    robot.publishLog("Explore house finished after " + std::to_string(roomsExplored) +
               (roomsExplored == 1 ? " room: " : " rooms: ") + plan);
    return;
  }
  robot.map.freezeRoomAt(robot.currentPose().position);
  startTrip(next);
  viewpointsPlanned = false;   // for the room it's going to
  viewpointQueue.clear();
  robot.publishLog("Explore house: " + plan);
}

bool Explorer::nextViewpointTrip(Trip &next, std::string &message)
{
  while (!viewpointQueue.empty()) {
    const Coordinate spot = viewpointQueue.front();
    viewpointQueue.pop_front();
    const Coordinate here = robot.currentPose().position;
    if (!planner.tripToSpot(next, spot, viewpointRoomNumber)) {
      char text[96];
      std::snprintf(text, sizeof text, "Explore house: no clear way to (%.1f, %.1f), skipping it",
                    spot.x, spot.y);
      robot.publishLog(text);
      continue;
    }
    char text[128];
    std::snprintf(text, sizeof text, "scanning %s again from (%.1f, %.1f), %.1f m away",
                  roomLabel(viewpointRoomNumber).c_str(), spot.x, spot.y,
                  std::hypot(spot.x - here.x, spot.y - here.y));
    message = text;
    return true;
  }
  return false;
}

void Explorer::giveUpTrip(const std::string &why)
{
  robot.setSpeed(0.0, 0.0);
  mode = nullptr;
  robot.publishLog("Stopped: " + why);
  if (exploringHouse) {
    exploringHouse = false;
    finishedStatus = "Stuck: " + why;
  }
}

// ---------------------------------------------------------------- mode events

void Explorer::roomScanDone()
{
  mode = nullptr;
  if (exploringHouse)
    continueExploring();   // on to the next room, if any
}

void Explorer::alignDone()
{
  startFromHere();
}

void Explorer::tripArrived()
{
  const Trip &arrived = trip.trip();
  if (arrived.middle) {
    startAlign();
    return;
  }
  std::string name;
  if (arrived.viewpoint)
    name = roomLabel(arrived.targetRoomNumber) + " from another spot";
  else
    name = arrived.targetRoomNumber >= 0 ? roomLabel(arrived.targetRoomNumber)
                                         : std::string("the new room");
  scanRoom.start(name, false);   // keep the rooms already mapped
  mode = &scanRoom;
}

// The trip found its way blocked and has backed up: find another way, or
// give up.
void Explorer::tripBlocked()
{
  if (trip.replans() > MAX_REPLANS) {
    giveUpTrip("still blocked after " + std::to_string(MAX_REPLANS) + " new routes");
    return;
  }
  std::string plan;
  Trip next;
  if (trip.trip().middle) {
    // Find another way to the middle of the first room (round what's in the
    // way, now in Robot::obstaclePoints), or failing that start from here.
    if (planner.planMiddleTrip(next, firstRoomMiddle, plan)) {
      trip.replace(next);
      robot.publishLog("New way to the middle: " + plan);
    } else {
      robot.publishLog("Can't get to the middle of the room (" + plan + "); starting from here");
      startAlign();
    }
    return;
  }
  if (trip.trip().viewpoint) {
    // Only another look at this room: skip it and carry on.
    robot.publishLog("Can't get to that spot; skipping it");
    mode = nullptr;
    if (exploringHouse)
      continueExploring();
    return;
  }
  if (planner.planNextRoom(next, plan)) {
    trip.replace(next);
    robot.publishLog("New " + plan);   // "New Route: ..."
  } else {
    giveUpTrip(plan);
  }
}

void Explorer::modeEnded()
{
  mode = nullptr;
}
