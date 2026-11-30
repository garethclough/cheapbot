#include <gz/msgs/twist.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/transport/Node.hh>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <cmath>
#include <thread>
#include <chrono>
#include <mutex>
#include <atomic>
#include <csignal>
#include <algorithm>
#include <cstdio>
#include <limits>
#include <deque>
#include <functional>
#include <map>
#include <sstream>
#include <json/json.h>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <diagnostic_msgs/srv/add_diagnostics.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include "coordinate.hh"
#include "pose.hh"
#include "lidar_message.hh"
#include "ros2_comms.hh"
#include "gazebo_comms.hh"
#include "map.hh"
#include "geometry.hh"
#include "scan.hh"
#include "robot_context.hh"
#include "route_planner.hh"

void loop();
void handleInterrupt(int signal);
void setUpGuiCommunication();
void resetMode();

// The map, where the robot is, the lidar, and the links to Gazebo and the GUI.
Robot robot;
RoutePlanner planner(robot);


enum class Mode
{
    STOP = 0,
    SCAN_ROOM = 1,
    MOVE_AND_SCAN = 2,
    MOVE_FORWARD = 3,
    NEXT_ROOM = 4,    // driving through a doorway into an unvisited room
    ALIGN = 5         // turning on the spot to face square on to the walls
};

// Steps of a move-and-scan request from the GUI.
enum class MoveAndScanStep
{
    TURN = 0,
    WAIT_FOR_TURN = 1,
    WAIT_FOR_SCAN = 2
};

enum class RoomScanMode
{
    INIT = 0,
    SCAN_ROOM = 1,
    WAIT_FOR_ROOM_SCAN = 2,
    TURN = 3,
    WAIT_FOR_TURN = 4,
};

struct Topics
{
  std::string cmd_vel = "/cmd_vel";
  std::string lidar = "/lidar";
  std::string imu = "/imu";
  std::string odom = "/odom";
  // True poses of everything that moves, published by Gazebo (~60 Hz).
  // "car_world" is the world name in world1.sdf.
  std::string world_pose = "/world/car_world/dynamic_pose/info";
};

// Must come after RoomScanMode, which it uses.
struct RoomScan {
  RoomScanMode mode = RoomScanMode::INIT;
  // this must be at least 4 otherwise the ScanMap.match function doesnt find the walls from the previous scan
  const int numScans = 4;
  int currentScan = 0;
  // The first scan normally clears the map. A scan of a newly entered room
  // turns this off, so the rooms already mapped are kept.
  bool clearMapFirst = true;
  // Heading when the scan started. Turns are relative to it, so all four
  // directions are covered whichever way the robot is facing (e.g. after
  // driving into a room through a doorway).
  double startYaw = 0.0;

  void reset() {
    mode = RoomScanMode::INIT;
    currentScan = 0;
    clearMapFirst = true;
  }

  float getTurnAngle() const {
    double step = 2 * M_PI / numScans;
    double angle = Pose::normalizeAngle(startYaw + currentScan * step);
    return angle;
  }
};
Topics topics;
//gz::transport::Node node;
//auto pub = node.Advertise<gz::msgs::Twist>(topics.cmd_vel);
Mode mode = Mode::STOP;
// Explore house: after each room scan, go on to the next unvisited room by
// itself, until there are none left. Rooms visited so far on this run, as a
// safety limit in case the planner keeps offering the same room.
bool exploringHouse = false;
int roomsExplored = 0;
// Stopped by the GUI's Stop button part way through exploring: everything
// stays as it is (loop() does nothing) until Continue.
bool stopped = false;
// For the status bar: the room being scanned ("room 2"), and how the last
// exploration ended (shown until something else starts).
std::string scanRoomName = "this room";
std::string finishedStatus;
// How an exploration starts. The map's walls have to run along its axes,
// so first turn square on to the walls, from one scan, and reset all the
// coordinates there (LINE_UP). Then a first look round the room (LOOK), only
// to find its middle; drive as near the middle as is clear (GO_TO_MIDDLE),
// line up again, reset the coordinates again, and start the real map
// (DONE).
enum class ExploreStart { LINE_UP, LOOK, GO_TO_MIDDLE, DONE };
ExploreStart exploreStart = ExploreStart::DONE;
// Other places to scan the current room from, after the scan where the
// robot arrives: they see the other sides of the furniture and the walls it
// hid. One across the room, or, if something stands in the middle of the
// room, spots all the way round it. Worked out once per room
// (viewpointsPlanned), then visited in turn.
std::deque<Coordinate> viewpointQueue;
bool viewpointsPlanned = false;
// The middle of the first room, as the first look found it (moved into the
// new coordinates at the reset). From beside something in the middle, the
// first proper scan may not show the whole room (it hides part of the far
// wall), so the spots round it are worked out from this instead.
std::optional<Coordinate> firstRoomMiddle;
int viewpointRoomNumber = -1;
bool nextViewpointTrip(std::string &message);
void startAlign();
constexpr int MAX_EXPLORE_ROOMS = 20;
std::mutex dataMutex;
// Times the current trip has been re-planned after finding its way blocked.
int tripReplans = 0;
// Backing up after finding the way blocked (see startRecovery).
enum class Recovery { NONE, BACKING_UP };
Recovery recovery = Recovery::NONE;
std::chrono::steady_clock::time_point recoveryUntil;
constexpr int MAX_REPLANS = 3;   // per trip, then it gives up

RoomScan roomScan;

// The trip being driven (NEXT_ROOM mode).
Trip nextRoomTrip;
// Steps of the stop-and-scan before a doorway (see doorwayScan).
enum class DoorwayScanStep { NONE, SETTLE, WAIT_FOR_SCAN };
DoorwayScanStep doorwayScanStep = DoorwayScanStep::NONE;
// Heading to stop at during WAIT_FOR_TURN.
double turnTargetYaw = 0.0;

// Current step while mode == MOVE_AND_SCAN.
MoveAndScanStep moveAndScanStep = MoveAndScanStep::TURN;



// Gazebo's messages arrive on gz-transport's threads: lock, then hand them
// to the robot.
void odomCb(const gz::msgs::Odometry &msg)
{
  std::lock_guard<std::mutex> lock(dataMutex);
  robot.onOdom(msg);
}

void worldPoseCb(const gz::msgs::Pose_V &msg)
{
  std::lock_guard<std::mutex> lock(dataMutex);
  robot.onWorldPose(msg);
}

void imuCb(const gz::msgs::IMU &msg)
{
  std::lock_guard<std::mutex> lock(dataMutex);
  robot.onImu(msg);
}

void lidarCb(const gz::msgs::LaserScan &msg)
{
  std::lock_guard<std::mutex> lock(dataMutex);
  robot.onLidar(msg);
}

//////////////////////////////////////////////////
int main(int argc, char **argv)
{
  // ROBOT_RECORD_MAP=file: record what builds the map, for replay_map.
  if (const char *recordPath = std::getenv("ROBOT_RECORD_MAP"))
    robot.map.setRecordFile(recordPath);
  robot.ros2Comms.init("robot");
  if (!robot.gazeboComms.init(topics.cmd_vel))
  {
      std::cerr << "Failed to advertise " << topics.cmd_vel << "\n";
      return 1;
  }
  setUpGuiCommunication();
  // Handle ROS 2 requests (e.g. /robot/reset) on a background thread.
  // spin() returns when rclcpp::shutdown() is called during exit.


  std::signal(SIGINT, handleInterrupt);   // Ctrl+C
  std::signal(SIGTERM, handleInterrupt);  // kill / pkill
  // Subscribe to a topic by registering a callback.
  if (!robot.gazeboComms.subscribe(topics.lidar, lidarCb))
  {
    std::cerr << "Error subscribing to topic [" << topics.lidar << "]" << std::endl;
    return -1;
  }

    if (!robot.gazeboComms.subscribe(topics.imu, imuCb))
    {
        std::cerr << "Error subscribing to topic ["
                << topics.imu << "]" << std::endl;
        return -1;
    }

  if (!robot.gazeboComms.subscribe(topics.odom, odomCb))
  {
      std::cerr << "Failed to subscribe to " << topics.odom << "\n";
      return 1;
  }


  if (!robot.gazeboComms.subscribe(topics.world_pose, worldPoseCb))
  {
      std::cerr << "Failed to subscribe to " << topics.world_pose << "\n";
      return 1;
  }

  std::cout << "Listening for odometry...\n";
  {
    // odomCb may already be running, so lock like the reset service does.
    // The braces matter: the lock is released at the closing brace. Without
    // them it's held for the rest of main(), and loop() and every callback
    // that locks dataMutex wait forever.
    std::lock_guard<std::mutex> lock(dataMutex);
    resetMode();
  }

  while (robot.running) {
      loop();
      // 20 times a second, so a turn is checked often enough to stop on time.
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  // ---- Shutdown: leave Gazebo in a clean state ----
  std::cout << "Shutting down..." << std::endl;
  robot.ros2Comms.shutdown();

  robot.gazeboComms.unsubscribeAll();

  // 2. Stop the robot. The diff-drive plugin keeps using the last command
  //    it received, so without this the robot carries on after we exit.
  robot.gazeboComms.stop();

  // 3. Publishing is asynchronous: give gz-transport a moment to actually
  //    send the message before the process (and its sockets) go away.
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  std::cout << "Robot stopped." << std::endl;

  return 0;
}


void resetMode() {
  mode = Mode::STOP;
  exploringHouse = false;
  stopped = false;
  exploreStart = ExploreStart::DONE;
  tripReplans = 0;
  recovery = Recovery::NONE;
  finishedStatus.clear();
  doorwayScanStep = DoorwayScanStep::NONE;
  roomScan.reset();
  robot.waitingForLidarData = false;
  robot.setSpeed(0.0, 0.0);   // in case a reset arrives mid-turn
  robot.resetCoordinates();
}

// ---------------------------------------------------------------- commands
// One function per GUI command. Each gets the whole JSON request (for any
// extra fields, like "angle"), fills in `message` for the reply, and returns
// true if the command was accepted. They're called with dataMutex held.
using CommandHandler = std::function<bool(const Json::Value &, std::string &)>;

// {"cmd": "reset"}
bool cmdReset(const Json::Value &, std::string &message)
{
  std::cout << "Resetting robot..." << std::endl;
  resetMode();
  message = "Robot reset";
  return true;
}

// {"cmd": "start_scan"}: run the room scan from the beginning.
bool cmdStartScan(const Json::Value &, std::string &message)
{
  if (mode == Mode::SCAN_ROOM) {
    message = "Room scan already in progress";
    return false;
  }
  robot.setSpeed(0.0, 0.0);   // in case a move & scan was mid-turn
  exploringHouse = false;   // a scan by hand ends an exploration
  stopped = false;
  finishedStatus.clear();
  scanRoomName = "this room";
  roomScan.reset();
  robot.waitingForLidarData = false;
  mode = Mode::SCAN_ROOM;
  message = "Room scan started";
  return true;
}

// {"cmd": "explore_house"}: map the whole house by itself. Scan this room
// (starting a new map), then keep driving to the nearest unvisited room and
// scanning it until there are none left. Progress arrives on /robot/log.
bool cmdExploreHouse(const Json::Value &, std::string &message)
{
  if (exploringHouse) {
    message = "Already exploring the house";
    return false;
  }
  if (mode == Mode::SCAN_ROOM || mode == Mode::MOVE_AND_SCAN ||
      mode == Mode::NEXT_ROOM || mode == Mode::ALIGN) {
    message = "Busy: wait for the current scan or move to finish";
    return false;
  }
  robot.setSpeed(0.0, 0.0);
  exploringHouse = true;
  stopped = false;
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

// Called when a room scan has finished while exploring: set off for the next
// room, or stop if there isn't one.
void continueExploring()
{
  std::string plan;
  if (exploreStart == ExploreStart::LOOK) {
    // The first look is done: go to the middle of the room (or as near as
    // is clear), then line up with the walls and start the map there.
    exploreStart = ExploreStart::GO_TO_MIDDLE;
    if (planner.planMiddleTrip(nextRoomTrip, firstRoomMiddle, plan)) {
      mode = Mode::NEXT_ROOM;
      tripReplans = 0;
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
  if (nextViewpointTrip(plan)) {
    mode = Mode::NEXT_ROOM;
    tripReplans = 0;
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
  if (!planner.planNextRoom(nextRoomTrip, plan)) {
    exploringHouse = false;
    finishedStatus = "Finished exploring: " + std::to_string(roomsExplored) +
                     (roomsExplored == 1 ? " room mapped" : " rooms mapped");
    robot.publishLog("Explore house finished after " + std::to_string(roomsExplored) +
               (roomsExplored == 1 ? " room: " : " rooms: ") + plan);
    return;
  }
  robot.map.freezeRoomAt(robot.currentPose().position);
  mode = Mode::NEXT_ROOM;
  tripReplans = 0;
  viewpointsPlanned = false;   // for the room it's going to
  viewpointQueue.clear();
  robot.publishLog("Explore house: " + plan);
}

// {"cmd": "move_and_scan", "angle": 90}: turn to angle (degrees), take one
// scan. Replies straight away; progress arrives on /robot/log.
bool cmdMoveAndScan(const Json::Value &request, std::string &message)
{
  const Json::Value &angle = request["angle"];
  if (!angle.isNumeric() || !std::isfinite(angle.asDouble())) {
    message = "move_and_scan needs a number \"angle\" in degrees";
    return false;
  }
  if (mode == Mode::SCAN_ROOM) {
    message = "Busy: room scan in progress";
    return false;
  }
  exploringHouse = false;
  stopped = false;
  finishedStatus.clear();
  turnTargetYaw = Pose::normalizeAngle(angle.asDouble() * M_PI / 180.0);
  moveAndScanStep = MoveAndScanStep::TURN;
  mode = Mode::MOVE_AND_SCAN;
  message = "Moving to " + radiansToDegreesString(turnTargetYaw) + " to scan";
  return true;
}

// {"cmd": "next_room"}: drive through a doorway into a room that hasn't
// been visited yet, then scan it. Refused if there are no rooms left.
bool cmdNextRoom(const Json::Value &, std::string &message)
{
  if (mode == Mode::SCAN_ROOM || mode == Mode::MOVE_AND_SCAN ||
      mode == Mode::NEXT_ROOM || mode == Mode::ALIGN) {
    message = "Busy: wait for the current scan or move to finish";
    return false;
  }
  if (!planner.planNextRoom(nextRoomTrip, message))
    return false;
  exploringHouse = false;   // one room by hand, not the whole house
  stopped = false;
  finishedStatus.clear();
  // The robot is leaving this room: fix its walls and outline as they are.
  robot.map.freezeRoomAt(robot.currentPose().position);
  mode = Mode::NEXT_ROOM;
  tripReplans = 0;
  return true;
}

// {"cmd": "stop"}: stop where it is. Part way through exploring, it waits
// (turns, scans and trips just pause) until "continue"; anything else is
// simply ended.
bool cmdStop(const Json::Value &, std::string &message)
{
  robot.setSpeed(0.0, 0.0);
  if (exploringHouse) {
    if (stopped) {
      message = "Already stopped";
      return false;
    }
    stopped = true;
    robot.cancelDrivingScan();   // a fix asked for on the move would be stale
    message = "Stopped: Continue carries on exploring";
    robot.publishLog("Stopped part way through exploring");
    return true;
  }
  mode = Mode::STOP;
  roomScan.reset();
  doorwayScanStep = DoorwayScanStep::NONE;
  recovery = Recovery::NONE;
  robot.waitingForLidarData = false;
  message = "Stopped";
  return true;
}

// {"cmd": "continue"}: carry on exploring after "stop".
bool cmdContinue(const Json::Value &, std::string &message)
{
  if (!stopped) {
    message = "Not stopped";
    return false;
  }
  stopped = false;
  message = "Carrying on exploring";
  robot.publishLog("Carrying on exploring");
  return true;
}

// {"cmd": "pose_source", "value": "sensors" | "world"}
bool cmdPoseSource(const Json::Value &request, std::string &message)
{
  const Json::Value &value = request["value"];
  if (!value.isString() ||
      (value.asString() != "sensors" && value.asString() != "world")) {
    message = "pose_source needs \"value\": \"sensors\" or \"world\"";
    return false;
  }
  robot.poseSource = value.asString() == "sensors" ? PoseSource::SENSORS : PoseSource::WORLD;
  message = "Pose source set to " + value.asString();
  return true;
}

// Command name -> handler. To add a command, write a function above and add
// a line here.
const std::map<std::string, CommandHandler> commandHandlers = {
  {"reset",         cmdReset},
  {"start_scan",    cmdStartScan},
  {"move_and_scan", cmdMoveAndScan},
  {"pose_source",   cmdPoseSource},
  {"next_room",     cmdNextRoom},
  {"explore_house", cmdExploreHouse},
  {"stop",          cmdStop},
  {"continue",      cmdContinue},
};

// Parse the JSON, find the handler for "cmd", run it.
bool handleCommand(const std::string &text, std::string &message)
{
  Json::Value request;
  Json::CharReaderBuilder reader;
  std::string parseErrors;
  std::istringstream stream(text);
  if (!Json::parseFromStream(reader, stream, &request, &parseErrors) ||
      !request.isObject()) {
    message = "Not a JSON object: " + text;
    return false;
  }

  const Json::Value &cmd = request["cmd"];
  if (!cmd.isString()) {
    message = "Missing \"cmd\" in: " + text;
    return false;
  }
  auto handler = commandHandlers.find(cmd.asString());
  if (handler == commandHandlers.end()) {
    message = "Unknown command: " + cmd.asString();
    return false;
  }

  // Service callbacks run on the ROS thread, so lock like loop() does.
  std::lock_guard<std::mutex> lock(dataMutex);
  return handler->second(request, message);
}

void setUpGuiCommunication()
{
  robot.ros2Comms.addService("/robot/command", handleCommand);
  robot.setUpPublishers();
}


void scanRoomLoop() {
  switch (roomScan.mode)
  {
    case RoomScanMode::INIT:
      roomScan.startYaw = robot.currentYaw();   // turns are relative to this
      robot.waitingForLidarData = true;
      roomScan.mode = RoomScanMode::WAIT_FOR_ROOM_SCAN;
      std::cout << "Init room scan..." << std::endl;
      break;
    case RoomScanMode::WAIT_FOR_ROOM_SCAN:
        if (!robot.waitingForLidarData) {
          robot.processLidarData(roomScan.currentScan == 0 && roomScan.clearMapFirst);
          robot.publishCoordinates();

          roomScan.currentScan++;
          if (roomScan.currentScan >= roomScan.numScans) {
            robot.publishLog("Scan complete, rotate to start position");
          }

          roomScan.mode = RoomScanMode::TURN;
        }
        break;
      case RoomScanMode::TURN:
          if (!robot.haveOdom)
            break;    // no heading yet: wait for the first /odom message
          turnTargetYaw = roomScan.getTurnAngle();
          robot.setSpeed(0.0, 0.5);
          roomScan.mode = RoomScanMode::WAIT_FOR_TURN;
          robot.publishLog("Turning to: " + radiansToDegreesString(turnTargetYaw) + " deg");
          break;
      case RoomScanMode::WAIT_FOR_TURN: {
          double remaining = Pose::normalizeAngle(turnTargetYaw - robot.currentYaw());
          if (std::fabs(remaining) < 0.003) {        // within ~0.2 degrees: done
            robot.setSpeed(0.0, 0.0);
            robot.waitingForLidarData = true;
            if (roomScan.currentScan >= roomScan.numScans) {
              roomScan.reset();
              mode = Mode::STOP;
              if (exploringHouse)
                continueExploring();   // on to the next room, if any
            } else {
              roomScan.mode = RoomScanMode::WAIT_FOR_ROOM_SCAN;
            }
            std::cout << "Turn done, " << remaining * 180.0 / M_PI
                      << " deg from target" << std::endl;
            robot.publishLog(radiansToDegreesString(robot.currentYaw()) + " deg");
          } else {
            // Slow down near the end so it doesn't overshoot: speed is
            // proportional to the angle left, capped at 0.5 rad/s, with a
            // 0.1 rad/s minimum so it doesn't stall just short of the target.
            double speed = std::clamp(1.5 * remaining, -0.5, 0.5);
            if (std::fabs(speed) < 0.1)
              speed = std::copysign(0.1, speed);
            robot.setSpeed(0.0, speed);
          }
          break;
      }
    default:
      break;
  }
}

// Turn to turnTargetYaw (set by the /robot/move_and_scan service), take one
// scan, add it to the map, then go back to MOVE_FORWARD.
// Set off for the next spot in viewpointQueue that the robot can get to.
// False when there are none left.
bool nextViewpointTrip(std::string &message)
{
  while (!viewpointQueue.empty()) {
    const Coordinate spot = viewpointQueue.front();
    viewpointQueue.pop_front();
    const Coordinate here = robot.currentPose().position;
    if (!planner.tripToSpot(nextRoomTrip, spot, viewpointRoomNumber)) {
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

// Explore house, in the middle of the first room: turn on the spot to the
// nearest heading square on to the walls (ALIGN mode, see alignLoop).
// When the line-up turn finished (alignLoop waits a moment after it).
std::optional<std::chrono::steady_clock::time_point> alignStoppedAt;

// Waiting for the scan that shows which way the walls run (first line-up).
bool alignWaitingForWalls = false;

// Turn to the heading nearest the robot's that's square on to walls running
// in direction `walls`; stay as it is if that isn't known.
void aimAtWalls(const std::optional<double> &walls)
{
  const double yaw = robot.currentYaw();
  turnTargetYaw = walls ? Pose::normalizeAngle(yaw + std::remainder(*walls - yaw, M_PI / 2))
                        : yaw;
  robot.publishLog(walls ? "Lining up square to the walls: turning to " +
                         radiansToDegreesString(turnTargetYaw)
                   : std::string("Can't see which way the walls run; starting as it is"));
}

void startAlign()
{
  robot.setSpeed(0.0, 0.0);
  alignStoppedAt.reset();
  robot.cancelDrivingScan();
  mode = Mode::ALIGN;
  if (exploreStart == ExploreStart::LINE_UP) {
    // No map to go by (or one in old coordinates): take a scan to see
    // which way the walls run.
    alignWaitingForWalls = true;
    robot.waitingForLidarData = true;
    robot.publishLog("Taking a scan to see which way the walls run");
    return;
  }
  alignWaitingForWalls = false;
  aimAtWalls(robot.map.getWallDirection());
}

// Lined up: reset every set of coordinates to here, so the map's axes run
// along the walls. Then either the first look round the room (to find its
// middle), or, in the middle, start the map with a proper scan of room 1.
void startFromHere()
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
  roomScan.reset();   // clearMapFirst
  robot.waitingForLidarData = false;
  mode = Mode::SCAN_ROOM;
  if (exploreStart == ExploreStart::LINE_UP) {
    exploreStart = ExploreStart::LOOK;
    scanRoomName = "this room (a first look, to find its middle)";
    robot.publishLog("Explore house: lined up with the walls; coordinates reset. "
               "A first look round the room, to find its middle");
    return;
  }
  exploreStart = ExploreStart::DONE;
  scanRoomName = "room 1";
  robot.publishLog("Explore house: lined up with the walls in the middle of the room; "
             "coordinates reset to (0, 0), starting the map from here");
}

void alignLoop()
{
  constexpr auto SETTLE_TIME = std::chrono::milliseconds(500);
  if (alignWaitingForWalls) {
    if (robot.waitingForLidarData)
      return;   // lidarCb hasn't delivered it yet
    alignWaitingForWalls = false;
    aimAtWalls(Map::wallDirectionIn(Robot::buildScan(robot.latestLidarData.getMessage(), robot.currentPose())));
    return;
  }
  if (alignStoppedAt) {
    // Let it come to rest before taking this as the starting point.
    if (std::chrono::steady_clock::now() - *alignStoppedAt >= SETTLE_TIME) {
      alignStoppedAt.reset();
      startFromHere();
    }
    return;
  }
  const double remaining = Pose::normalizeAngle(turnTargetYaw - robot.currentYaw());
  if (std::fabs(remaining) < 0.003) {
    robot.setSpeed(0.0, 0.0);
    alignStoppedAt = std::chrono::steady_clock::now();
    return;
  }
  double speed = std::clamp(1.5 * remaining, -0.5, 0.5);
  if (std::fabs(speed) < 0.1)
    speed = std::copysign(0.1, speed);
  robot.setSpeed(0.0, speed);
}

// The stop-and-scan before a doorway (see NextRoomTrip::scanBefore): stop,
// wait a moment for the robot to settle, take one scan and add it to the
// map, matching it like a room scan.

void doorwayScan()
{
  constexpr auto SETTLE_TIME = std::chrono::milliseconds(700);
  static std::chrono::steady_clock::time_point stopped;
  switch (doorwayScanStep) {
    case DoorwayScanStep::NONE:
      robot.setSpeed(0.0, 0.0);
      robot.cancelDrivingScan();
      stopped = std::chrono::steady_clock::now();
      doorwayScanStep = DoorwayScanStep::SETTLE;
      robot.publishLog("At a doorway: stopping to scan before crossing");
      break;
    case DoorwayScanStep::SETTLE:
      if (std::chrono::steady_clock::now() - stopped >= SETTLE_TIME) {
        robot.waitingForLidarData = true;   // ask lidarCb for the next scan
        doorwayScanStep = DoorwayScanStep::WAIT_FOR_SCAN;
      }
      break;
    case DoorwayScanStep::WAIT_FOR_SCAN:
      if (!robot.waitingForLidarData) {
        robot.processLidarData(false);   // add to the map, keeping what's there
        robot.publishCoordinates();
        nextRoomTrip.legScanned = true;
        doorwayScanStep = DoorwayScanStep::NONE;
        robot.publishLog("Doorway scan done");
      }
      break;
  }
}


// When the way is blocked: stop, remember what's in the way, back up a
// little, then plan the trip again from there, round it (planNextRoom keeps
// clear of Robot::obstaclePoints). The robot can't see behind it, so it only backs
// up a short way, along the way it came.

void startRecovery(const std::string &why, const std::vector<Coordinate> &blocking)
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

void giveUpTrip(const std::string &why)
{
  robot.setSpeed(0.0, 0.0);
  mode = Mode::STOP;
  robot.publishLog("Stopped: " + why);
  if (exploringHouse) {
    exploringHouse = false;
    finishedStatus = "Stuck: " + why;
  }
}

void replanAfterBlock()
{
  robot.setSpeed(0.0, 0.0);
  recovery = Recovery::NONE;
  doorwayScanStep = DoorwayScanStep::NONE;
  if (++tripReplans > MAX_REPLANS) {
    giveUpTrip("still blocked after " + std::to_string(MAX_REPLANS) + " new routes");
    return;
  }
  if (nextRoomTrip.middle) {
    // Find another way to the middle of the first room (round what's in the
    // way, now in Robot::obstaclePoints), or failing that start from here.
    std::string plan;
    if (planner.planMiddleTrip(nextRoomTrip, firstRoomMiddle, plan)) {
      robot.publishLog("New way to the middle: " + plan);
    } else {
      robot.publishLog("Can't get to the middle of the room (" + plan + "); starting from here");
      startAlign();
    }
    return;
  }
  if (nextRoomTrip.viewpoint) {
    // Only another look at this room: skip it and carry on.
    robot.publishLog("Can't get to that spot; skipping it");
    mode = Mode::STOP;
    if (exploringHouse)
      continueExploring();
    return;
  }
  std::string plan;
  if (planner.planNextRoom(nextRoomTrip, plan))
    robot.publishLog("New " + plan);   // "New Route: ..."
  else
    giveUpTrip(plan);
}

// Drive to each waypoint in turn: turn on the spot to face it if it's more
// than 10 degrees off, otherwise drive towards it, steering as we go.
// At the last one, scan the new room (keeping the rooms already mapped).
// If something is in the way, back up and find another way (see above).
void nextRoomLoop()
{
  constexpr double STOP_DISTANCE = 0.3;   // metres from the front: stop if closer...
  constexpr double MIN_GAP = 0.12;        // ...or always, if this close
  constexpr double WAYPOINT_TOLERANCE = 0.15;              // metres
  constexpr double TURN_FIRST_ANGLE = 10.0 * M_PI / 180.0; // radians
  constexpr double MAX_SPEED = 0.5;                        // m/s

  if (recovery == Recovery::BACKING_UP) {
    if (std::chrono::steady_clock::now() < recoveryUntil)
      robot.setSpeed(-0.1, 0.0);
    else
      replanAfterBlock();
    return;
  }

  if (nextRoomTrip.current >= nextRoomTrip.waypoints.size()) {
    robot.setSpeed(0.0, 0.0);
    mode = Mode::STOP;
    return;
  }

  const Coordinate &target = nextRoomTrip.waypoints[nextRoomTrip.current];
  const Pose &pose = robot.currentPose();
  const double dx = target.x - pose.position.x;
  const double dy = target.y - pose.position.y;
  const double distance = std::hypot(dx, dy);

  if (distance < WAYPOINT_TOLERANCE) {
    nextRoomTrip.current++;
    nextRoomTrip.legScanned = false;
    if (nextRoomTrip.current >= nextRoomTrip.waypoints.size()) {
      robot.setSpeed(0.0, 0.0);
      robot.cancelDrivingScan();
      if (nextRoomTrip.middle) {
        robot.publishLog("In the middle of the room");
        startAlign();
        return;
      }
      if (nextRoomTrip.viewpoint)
        robot.publishLog("Reached another spot in " + roomLabel(nextRoomTrip.targetRoomNumber) +
                   ", scanning from here");
      else
        robot.publishLog(nextRoomTrip.targetRoomNumber >= 0
                       ? "Arrived in " + roomLabel(nextRoomTrip.targetRoomNumber) + ", scanning it"
                       : std::string("Arrived in the next room, scanning it"));
      if (nextRoomTrip.viewpoint)
        scanRoomName = roomLabel(nextRoomTrip.targetRoomNumber) + " from another spot";
      else
        scanRoomName = nextRoomTrip.targetRoomNumber >= 0 ? roomLabel(nextRoomTrip.targetRoomNumber)
                                                    : std::string("the new room");
      roomScan.reset();
      roomScan.clearMapFirst = false;   // keep the rooms already mapped
      robot.waitingForLidarData = false;
      mode = Mode::SCAN_ROOM;
    } else {
      robot.publishLog("Next room: reached waypoint " +
                 std::to_string(nextRoomTrip.current) + " of " +
                 std::to_string(nextRoomTrip.waypoints.size()));
    }
    return;
  }

  const double headingError =
      Pose::normalizeAngle(std::atan2(dy, dx) - pose.yaw);
  double turn = std::clamp(1.5 * headingError, -0.5, 0.5);

  // Facing a doorway that needs a scan first: take it before setting off.
  if (nextRoomTrip.current < nextRoomTrip.scanBefore.size() &&
      nextRoomTrip.scanBefore[nextRoomTrip.current] && !nextRoomTrip.legScanned &&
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

void moveAndScanLoop() {
  switch (moveAndScanStep)
  {
    case MoveAndScanStep::TURN:
      if (!robot.haveOdom)
        break;    // no heading yet: wait for the first /odom message
      robot.publishLog("Move & scan: turning to " + radiansToDegreesString(turnTargetYaw));
      moveAndScanStep = MoveAndScanStep::WAIT_FOR_TURN;
      break;

    case MoveAndScanStep::WAIT_FOR_TURN: {
      // Same turn control as the room scan.
      double remaining = Pose::normalizeAngle(turnTargetYaw - robot.currentYaw());
      if (std::fabs(remaining) < 0.01) {
        robot.setSpeed(0.0, 0.0);
        robot.waitingForLidarData = true;    // ask lidarCb for the next scan
        moveAndScanStep = MoveAndScanStep::WAIT_FOR_SCAN;
      } else {
        double speed = std::clamp(1.5 * remaining, -0.5, 0.5);
        if (std::fabs(speed) < 0.1)
          speed = std::copysign(0.1, speed);
        robot.setSpeed(0.0, speed);
      }
      break;
    }

    case MoveAndScanStep::WAIT_FOR_SCAN:
      if (!robot.waitingForLidarData) {
        robot.processLidarData(false);   // add to the existing map, don't clear it
        robot.publishCoordinates();
        robot.publishLog("Move & scan done at " + radiansToDegreesString(robot.currentYaw()));
        mode = Mode::STOP;
      }
      break;
  }
}

// One line on what the robot is doing, for the GUI's status bar.
std::string describeActivity()
{
  if (stopped)
    return "Stopped (press Continue to carry on)";
  switch (mode) {
    case Mode::SCAN_ROOM: {
      int view = std::min(roomScan.currentScan + 1, roomScan.numScans);
      return "Scanning " + scanRoomName + ": view " + std::to_string(view) +
             " of " + std::to_string(roomScan.numScans);
    }
    case Mode::NEXT_ROOM: {
      if (doorwayScanStep != DoorwayScanStep::NONE)
        return "Stopped at a doorway, scanning before crossing";
      if (nextRoomTrip.middle)
        return "Driving to the middle of the room, to start the map there";
      if (nextRoomTrip.viewpoint)
        return "Driving to another spot in " + roomLabel(nextRoomTrip.targetRoomNumber);
      std::string destination = nextRoomTrip.targetRoomNumber >= 0
          ? roomLabel(nextRoomTrip.targetRoomNumber) : std::string("the next room");
      return "Driving to " + destination + " (waypoint " +
             std::to_string(nextRoomTrip.current + 1) + " of " +
             std::to_string(nextRoomTrip.waypoints.size()) + ")";
    }
    case Mode::MOVE_AND_SCAN:
      return "Turning to scan";
    case Mode::ALIGN:
      return alignWaitingForWalls ? std::string("Looking for the walls")
                                  : std::string("Lining up square to the walls");
    case Mode::MOVE_FORWARD:
      return "Moving forward";
    case Mode::STOP:
    default:
      return finishedStatus.empty() ? "Idle" : finishedStatus;
  }
}

// Send the status (see setUpGuiCommunication) when it has changed.
void publishStatus()
{
  static std::string lastSent;
  Json::Value status;
  status["text"] = describeActivity();
  status["exploring"] = exploringHouse;
  status["stopped"] = stopped;
  Json::StreamWriterBuilder writer;
  writer["indentation"] = "";
  std::string text = Json::writeString(writer, status);
  if (text == lastSent || robot.statusPublisherIndex < 0)
    return;
  lastSent = text;
  std_msgs::msg::String message;
  message.data = text;
  robot.ros2Comms.publish(robot.statusPublisherIndex, message);
}

void loop() {
  std::lock_guard<std::mutex> lock(dataMutex);
  publishStatus();
  if (stopped)
    return;   // waiting for Continue (cmdStop stopped the wheels)

  // loop() runs 20 times a second, so modes that wait only print when
  // they're first entered, not every time round.
  static std::optional<Mode> lastMode;
  bool justEntered = (lastMode != mode);
  lastMode = mode;

  switch (mode) {
      case Mode::SCAN_ROOM:
        scanRoomLoop();
        break;

      case Mode::MOVE_AND_SCAN:
        moveAndScanLoop();
        break;

      case Mode::NEXT_ROOM:
        nextRoomLoop();
        break;

      case Mode::ALIGN:
        alignLoop();
        break;

      case Mode::MOVE_FORWARD:
          if (justEntered)
            std::cout << "Moving forward..." << std::endl;
          break;
  }
}

void handleInterrupt(int signal)
{
    robot.running = false;
}