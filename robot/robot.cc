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
#include "min_max_xy.hh"
#include "lidar_message.hh"
#include "ros2_comms.hh"
#include "gazebo_comms.hh"
#include "map.hh"
#include "geometry.hh"
#include "scan.hh"

void loop();
void handleInterrupt(int signal);
void setUpGuiCommunication();
void resetMode();
bool planNextRoom(std::string &message);
void cancelDrivingScan();
std::string radiansToDegreesString(double radians);

// Lidar position ahead of the robot's centre (robot.sdf: chassis at x=0.125
// in the model, lidar_frame at x=0.2 on the chassis).
const double LIDAR_OFFSET_X = 0.325;
Ros2Comms ros2Comms;
GazeboComms gazeboComms;
Map map;
int coordinatesPublisherIndex;
int wallsPublisherIndex;
int roomPublisherIndex;
int roomsPublisherIndex;
int logPublisherIndex;
int statusPublisherIndex = -1;
int posePublisherIndex = -1;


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

enum class PoseSource
{
    SENSORS = 0,
    WORLD = 1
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
std::optional<float> maxX;
MinMaxXY limits;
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
std::string planViewpoints();
bool nextViewpointTrip(std::string &message);
bool planMiddleTrip(std::string &message);
void startAlign();
constexpr int MAX_EXPLORE_ROOMS = 20;
std::mutex dataMutex;
bool waitingForLidarData = false;
LidarMessage latestLidarData;
// The newest lidar scan, always (latestLidarData only holds scans that were
// asked for): used to check the way ahead is clear while driving.
LidarMessage obstacleScan;
bool haveObstacleScan = false;
// Lidar points the robot has had to stop for, in map coordinates. Route
// planning keeps clear of them (as well as everything in the map). Cleared
// by a reset or a new exploration.
std::vector<Coordinate> obstaclePoints;
// Times the current trip has been re-planned after finding its way blocked.
int tripReplans = 0;
// Backing up after finding the way blocked (see startRecovery).
enum class Recovery { NONE, BACKING_UP };
Recovery recovery = Recovery::NONE;
std::chrono::steady_clock::time_point recoveryUntil;
constexpr int MAX_REPLANS = 3;   // per trip, then it gives up
std::atomic<bool> running{true};

RoomScan roomScan;

// The route for NEXT_ROOM mode: drive to each waypoint in turn, then scan.
struct NextRoomTrip {
  std::vector<Coordinate> waypoints;
  // Per waypoint: stop and take a scan before driving on to it. Set for the
  // waypoint just past each doorway, so the robot scans from just before the
  // doorway, facing it, to fix its position before it crosses.
  std::vector<bool> scanBefore;
  bool legScanned = false;   // that scan has been taken for the current waypoint
  std::size_t current = 0;
  int targetRoomNumber = -1;   // for messages: its number (from 1), -1 if not known yet
  // A trip to another spot in the same room (explore house), not a new room.
  bool viewpoint = false;
  // The trip to the middle of the first room, before the map starts: line
  // up with the walls on arrival instead of scanning.
  bool middle = false;
};
NextRoomTrip nextRoomTrip;
// Steps of the stop-and-scan before a doorway (see doorwayScan).
enum class DoorwayScanStep { NONE, SETTLE, WAIT_FOR_SCAN };
DoorwayScanStep doorwayScanStep = DoorwayScanStep::NONE;
// Corrected pose last sent on /robot/pose (odomCb checks for changes against it).
std::optional<Pose> lastPublishedPose;

float worldX = 0.0;
float worldY = 0.0;

// Dead-reckoned pose: distance from the wheels, heading from the gyro.
Pose sensorPose;
bool haveOdom = false;
// The last raw /odom pose, to work out how far the wheels moved since.
Pose lastWheelOdom;
bool haveWheelOdom = false;
// Gyro turn (radians) since odomCb last used it, and when it was last read.
double gyroTurnSinceOdom = 0.0;
// Recent dead-reckoned poses with their sim times (seconds), newest last, so
// a lidar scan taken on the move can be paired with where the robot was at
// that moment rather than a little later. About 3 s at 50 Hz.
std::deque<std::pair<double, Pose>> sensorPoseHistory;
constexpr size_t SENSOR_POSE_HISTORY_SIZE = 150;
double lastImuTime = -1.0;
bool haveImu = false;
// The robot's true pose from Gazebo ("world sim" values), set by worldPoseCb:
// rawWorldPose as Gazebo gives it, worldPose measured from worldOrigin (where
// the robot was at the last reset), so it uses the same coordinates as the
// map.
Pose rawWorldPose;
Pose worldOrigin;
Pose worldPose;
Pose correctedPose;
Pose mapToOdom; // offset
bool haveWorldPose = false;

double rawYaw = 0.0;
double yawOffset = 0.0;
// Heading to stop at during WAIT_FOR_TURN.
double turnTargetYaw = 0.0;
PoseSource poseSource = PoseSource::SENSORS;

// Current step while mode == MOVE_AND_SCAN.
MoveAndScanStep moveAndScanStep = MoveAndScanStep::TURN;

// Send a drive command: linear = forward m/s, angular = turn rad/s (+ = left).
void setSpeed(double linear, double angular)
{
  // Don't send a move command once shutdown has started, or it could
  // arrive after the stop command and leave the robot driving.
  if (!running && (linear != 0.0 || angular != 0.0))
    return;
  gazeboComms.setSpeed(linear, angular);
}

double getCurrentYaw() {
  return poseSource == PoseSource::SENSORS ? correctedPose.yaw : worldPose.yaw;
}

// The selected pose source's pose (see getCurrentYaw for locking).
Pose &getCurrentPose() {
  return poseSource == PoseSource::SENSORS ? correctedPose : worldPose;
}

// Only publish when the pose has changed at least this much (0.5 degrees
// of heading, or 1 cm of position), so a robot sitting still doesn't send
// the same value 50 times a second.
constexpr double kYawPublishThreshold = 0.5 * M_PI / 180.0;
constexpr double kPositionPublishThreshold = 0.01;   // metres
// World pose last sent on /robot/pose (the corrected one is lastPublishedPose).
std::optional<Pose> lastPublishedWorldPose;

// Send [sensor x, y, yaw, world x, y, yaw] on /robot/pose.
// The world values are NaN until Gazebo's pose has arrived.
// Call with dataMutex held.
void publishPose()
{
  if (posePublisherIndex < 0)
    return;   // publisher not set up yet
  const double unknown = std::nan("");
  std_msgs::msg::Float64MultiArray poseMsg;
  poseMsg.data = {
    sensorPose.position.x,
    sensorPose.position.y,
    sensorPose.yaw,
    correctedPose.position.x,
    correctedPose.position.y,
    correctedPose.yaw,
    haveWorldPose ? worldPose.position.x : unknown,
    haveWorldPose ? worldPose.position.y : unknown,
    haveWorldPose ? worldPose.yaw : unknown,
  };
  ros2Comms.publish(posePublisherIndex, poseMsg);
  // Store what odomCb compares against (the corrected pose), so a pose that
  // hasn't changed isn't sent again.
  lastPublishedPose = correctedPose;
  if (haveWorldPose)
    lastPublishedWorldPose = worldPose;
}

// True if `pose` has turned or moved at least the threshold since `last`
// was sent (or nothing has been sent yet).
bool poseChanged(const Pose &pose, const std::optional<Pose> &last)
{
  if (!last.has_value())
    return true;   // nothing sent yet
  double turned = std::fabs(Pose::normalizeAngle(pose.yaw - last->yaw));
  double moved = std::hypot(pose.position.x - last->position.x,
                            pose.position.y - last->position.y);
  return turned >= kYawPublishThreshold || moved >= kPositionPublishThreshold;
}

// Send a line of text on /robot/log. The publisher takes a std_msgs String
// message, not a plain std::string, so wrap the text in one first.
// A room's name for people, from its number (Room::number, from 1; not its
// id, which is just its place in the map's list and can change).
std::string roomLabel(int number)
{
  return "room " + std::to_string(number);
}

void publishLog(const std::string &text)
{
  std_msgs::msg::String msg;
  msg.data = text;
  ros2Comms.publish(logPublisherIndex, msg);
  std::cout << text << std::endl;
}

// Heading (rotation about z, radians) from an orientation quaternion.
double quatToYaw(const gz::msgs::Quaternion &q)
{
  return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                    1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

// Wheel odometry tells us well how far the robot has gone, but its heading
// drifts a few degrees on every turn (the wheels slip a little), and over a
// few metres a small heading error becomes a big sideways error. So take only
// the distance from it, and the heading from the gyro (imuCb), the way real
// robots do. Without an IMU the wheels' own heading is used.
// The corrected pose for a dead-reckoned one: rotate by mapToOdom.yaw, then
// shift by mapToOdom.position (see Pose::transformBetween).
Pose applyMapToOdom(const Pose &odom)
{
  Pose corrected;
  corrected.yaw = Pose::normalizeAngle(odom.yaw + mapToOdom.yaw);
  corrected.position.x = mapToOdom.position.x +
      std::cos(mapToOdom.yaw) * odom.position.x -
      std::sin(mapToOdom.yaw) * odom.position.y;
  corrected.position.y = mapToOdom.position.y +
      std::sin(mapToOdom.yaw) * odom.position.x +
      std::cos(mapToOdom.yaw) * odom.position.y;
  return corrected;
}

// The dead-reckoned pose at sim time `time` (the history entry nearest to
// it; entries are 20 ms apart). The current pose if there's no history.
Pose sensorPoseAt(double time)
{
  const Pose *best = &sensorPose;
  double bestGap = std::numeric_limits<double>::infinity();
  for (const auto &[t, pose] : sensorPoseHistory) {
    if (std::fabs(t - time) < bestGap) {
      bestGap = std::fabs(t - time);
      best = &pose;
    }
  }
  return *best;
}

void odomCb(const gz::msgs::Odometry &msg)
{
  std::lock_guard<std::mutex> lock(dataMutex);
  Pose wheel;
  wheel.yaw = quatToYaw(msg.pose().orientation());
  wheel.position.x = msg.pose().position().x();
  wheel.position.y = msg.pose().position().y();

  if (haveWheelOdom) {
    // Distance driven since the last message (negative when reversing),
    // measured along the wheels' heading halfway through the step.
    double wheelTurn = Pose::normalizeAngle(wheel.yaw - lastWheelOdom.yaw);
    double wheelMid = lastWheelOdom.yaw + wheelTurn / 2;
    double dx = wheel.position.x - lastWheelOdom.position.x;
    double dy = wheel.position.y - lastWheelOdom.position.y;
    double forward = dx * std::cos(wheelMid) + dy * std::sin(wheelMid);

    double turn = haveImu ? gyroTurnSinceOdom : wheelTurn;
    gyroTurnSinceOdom = 0.0;
    double mid = sensorPose.yaw + turn / 2;
    sensorPose.position.x += forward * std::cos(mid);
    sensorPose.position.y += forward * std::sin(mid);
    sensorPose.yaw = Pose::normalizeAngle(sensorPose.yaw + turn);
  }
  lastWheelOdom = wheel;
  haveWheelOdom = true;
  haveOdom = true;

  double time = msg.header().stamp().sec() + msg.header().stamp().nsec() * 1e-9;
  sensorPoseHistory.emplace_back(time, sensorPose);
  if (sensorPoseHistory.size() > SENSOR_POSE_HISTORY_SIZE)
    sensorPoseHistory.pop_front();

  correctedPose = applyMapToOdom(sensorPose);

  // Publish when it has changed enough (or for the very first reading).
  if (poseChanged(correctedPose, lastPublishedPose))
    publishPose();
}



// Gazebo publishes the pose of every model in the world as one Pose_V
// message; pick out our robot's.
void worldPoseCb(const gz::msgs::Pose_V &msg)
{
  std::lock_guard<std::mutex> lock(dataMutex);
  for (const gz::msgs::Pose &pose : msg.pose())
  {
    if (pose.name() == "robot")   // model name in robot.sdf
    {
      rawWorldPose.position.x = pose.position().x();
      rawWorldPose.position.y = pose.position().y();
      rawWorldPose.yaw = quatToYaw(pose.orientation());
      // Relative to worldOrigin: move, then turn by minus its heading.
      const double dx = rawWorldPose.position.x - worldOrigin.position.x;
      const double dy = rawWorldPose.position.y - worldOrigin.position.y;
      const double c = std::cos(worldOrigin.yaw), s = std::sin(worldOrigin.yaw);
      worldPose.position.x = c * dx + s * dy;
      worldPose.position.y = -s * dx + c * dy;
      worldPose.yaw = Pose::normalizeAngle(rawWorldPose.yaw - worldOrigin.yaw);
      haveWorldPose = true;
      // Publish when the true heading has changed enough.
      if (poseChanged(worldPose, lastPublishedWorldPose))
        publishPose();
      return;
    }
  }
}

// Add up how far the gyro says the robot has turned; odomCb uses it.
void imuCb(const gz::msgs::IMU &_msg)
{
  std::lock_guard<std::mutex> lock(dataMutex);
  double time = _msg.header().stamp().sec() + _msg.header().stamp().nsec() * 1e-9;
  if (lastImuTime >= 0.0) {
    double dt = time - lastImuTime;
    if (dt > 0.0 && dt < 0.5)    // skip gaps, e.g. after a pause or a reset
      gyroTurnSinceOdom += _msg.angular_velocity().z() * dt;
  }
  lastImuTime = time;
  haveImu = true;
}

void lidarCb(const gz::msgs::LaserScan &_msg)
{
  std::lock_guard<std::mutex> lock(dataMutex);
  obstacleScan.setMessage(_msg);
  haveObstacleScan = true;
  if (!waitingForLidarData)
    return;

  std::cout << "Got lidar data...\n";
  latestLidarData.setMessage(_msg);

  waitingForLidarData = false;
  return;
}

//////////////////////////////////////////////////
int main(int argc, char **argv)
{
  // ROBOT_RECORD_MAP=file: record what builds the map, for replay_map.
  if (const char *recordPath = std::getenv("ROBOT_RECORD_MAP"))
    map.setRecordFile(recordPath);
  ros2Comms.init("robot");
  if (!gazeboComms.init(topics.cmd_vel))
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
  if (!gazeboComms.subscribe(topics.lidar, lidarCb))
  {
    std::cerr << "Error subscribing to topic [" << topics.lidar << "]" << std::endl;
    return -1;
  }

    if (!gazeboComms.subscribe(topics.imu, imuCb))
    {
        std::cerr << "Error subscribing to topic ["
                << topics.imu << "]" << std::endl;
        return -1;
    }

  if (!gazeboComms.subscribe(topics.odom, odomCb))
  {
      std::cerr << "Failed to subscribe to " << topics.odom << "\n";
      return 1;
  }


  if (!gazeboComms.subscribe(topics.world_pose, worldPoseCb))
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

  while (running) {
      loop();
      // 20 times a second, so a turn is checked often enough to stop on time.
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }

  // ---- Shutdown: leave Gazebo in a clean state ----
  std::cout << "Shutting down..." << std::endl;
  ros2Comms.shutdown();

  gazeboComms.unsubscribeAll();

  // 2. Stop the robot. The diff-drive plugin keeps using the last command
  //    it received, so without this the robot carries on after we exit.
  gazeboComms.stop();

  // 3. Publishing is asynchronous: give gz-transport a moment to actually
  //    send the message before the process (and its sockets) go away.
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  std::cout << "Robot stopped." << std::endl;

  return 0;
}

// Make where the robot is now (0, 0), facing 0, in every set of coordinates:
// the sensor, corrected and world poses all start again from here. Anything
// held in the old coordinates (the map, the obstacles) is cleared.
void resetCoordinates() {
  yawOffset = rawYaw;
  sensorPose.clear();
  gyroTurnSinceOdom = 0.0;   // lastWheelOdom stays: only movement from now on counts
  sensorPoseHistory.clear();
  correctedPose.clear();
  worldOrigin = rawWorldPose;
  worldPose.clear();
  mapToOdom.clear();
  obstaclePoints.clear();
  map.clear();
  publishPose();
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
  waitingForLidarData = false;
  setSpeed(0.0, 0.0);   // in case a reset arrives mid-turn
  resetCoordinates();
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
  setSpeed(0.0, 0.0);   // in case a move & scan was mid-turn
  exploringHouse = false;   // a scan by hand ends an exploration
  stopped = false;
  finishedStatus.clear();
  scanRoomName = "this room";
  roomScan.reset();
  waitingForLidarData = false;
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
  setSpeed(0.0, 0.0);
  exploringHouse = true;
  stopped = false;
  exploreStart = ExploreStart::LINE_UP;
  firstRoomMiddle.reset();
  finishedStatus.clear();
  roomsExplored = 0;
  viewpointQueue.clear();
  viewpointsPlanned = false;
  waitingForLidarData = false;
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
    if (planMiddleTrip(plan)) {
      mode = Mode::NEXT_ROOM;
      tripReplans = 0;
      publishLog("Explore house: " + plan);
    } else {
      publishLog("Explore house: starting from here (" + plan + ")");
      startAlign();
    }
    return;
  }
  // First, scan this room again from other spots, if there are clear ones.
  if (!viewpointsPlanned) {
    viewpointsPlanned = true;
    publishLog("Explore house: " + planViewpoints());
  }
  if (nextViewpointTrip(plan)) {
    mode = Mode::NEXT_ROOM;
    tripReplans = 0;
    publishLog("Explore house: " + plan);
    return;
  }
  roomsExplored++;
  if (roomsExplored >= MAX_EXPLORE_ROOMS) {
    exploringHouse = false;
    finishedStatus = "Stopped exploring after " + std::to_string(roomsExplored) + " rooms";
    publishLog("Explore house: stopped after " + std::to_string(roomsExplored) + " rooms");
    return;
  }
  if (!planNextRoom(plan)) {
    exploringHouse = false;
    finishedStatus = "Finished exploring: " + std::to_string(roomsExplored) +
                     (roomsExplored == 1 ? " room mapped" : " rooms mapped");
    publishLog("Explore house finished after " + std::to_string(roomsExplored) +
               (roomsExplored == 1 ? " room: " : " rooms: ") + plan);
    return;
  }
  map.freezeRoomAt(getCurrentPose().position);
  mode = Mode::NEXT_ROOM;
  tripReplans = 0;
  viewpointsPlanned = false;   // for the room it's going to
  viewpointQueue.clear();
  publishLog("Explore house: " + plan);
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
  if (!planNextRoom(message))
    return false;
  exploringHouse = false;   // one room by hand, not the whole house
  stopped = false;
  finishedStatus.clear();
  // The robot is leaving this room: fix its walls and outline as they are.
  map.freezeRoomAt(getCurrentPose().position);
  mode = Mode::NEXT_ROOM;
  tripReplans = 0;
  return true;
}

// {"cmd": "stop"}: stop where it is. Part way through exploring, it waits
// (turns, scans and trips just pause) until "continue"; anything else is
// simply ended.
bool cmdStop(const Json::Value &, std::string &message)
{
  setSpeed(0.0, 0.0);
  if (exploringHouse) {
    if (stopped) {
      message = "Already stopped";
      return false;
    }
    stopped = true;
    cancelDrivingScan();   // a fix asked for on the move would be stale
    message = "Stopped: Continue carries on exploring";
    publishLog("Stopped part way through exploring");
    return true;
  }
  mode = Mode::STOP;
  roomScan.reset();
  doorwayScanStep = DoorwayScanStep::NONE;
  recovery = Recovery::NONE;
  waitingForLidarData = false;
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
  publishLog("Carrying on exploring");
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
  poseSource = value.asString() == "sensors" ? PoseSource::SENSORS : PoseSource::WORLD;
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
  int commandServiceIndex = ros2Comms.addService("/robot/command", handleCommand);
  logPublisherIndex = ros2Comms.addPublisher<std_msgs::msg::String>("/robot/log");
  coordinatesPublisherIndex = ros2Comms.addPublisher<sensor_msgs::msg::PointCloud2>("/robot/coordinates");
  // Walls found in the map: [start x, start y, end x, end y] per wall, metres.
  wallsPublisherIndex = ros2Comms.addPublisher<std_msgs::msg::Float64MultiArray>("/robot/walls");
  // Room size and corners: [area, perimeter, corner1 x, corner1 y, ...].
  roomPublisherIndex = ros2Comms.addPublisher<std_msgs::msg::Float64MultiArray>("/robot/room");
  // Rooms and doorways as a JSON string (see Ros2Comms::publishMap).
  roomsPublisherIndex = ros2Comms.addPublisher<std_msgs::msg::String>("/robot/rooms");
  posePublisherIndex = ros2Comms.addPublisher<std_msgs::msg::Float64MultiArray>(
      "/robot/pose", rclcpp::QoS(1).transient_local());
  // What the robot is doing, for the GUI's status bar, as JSON:
  // {"text": "Scanning room 2: view 3 of 4", "exploring": true}. Kept for a
  // GUI that starts later (transient_local), like the pose.
  statusPublisherIndex = ros2Comms.addPublisher<std_msgs::msg::String>(
      "/robot/status", rclcpp::QoS(1).transient_local());

}

std::string radiansToDegreesString(double radians) {
  return std::to_string(radians * 180.0 / M_PI) + "°";
}

void rotateCoordinates(
    std::vector<Coordinate>& coordinates,
    double angle,
    double originX = 0.0,
    double originY = 0.0)
{
    double cosA = std::cos(angle);
    double sinA = std::sin(angle);

    for (auto& point : coordinates)
    {
        // Translate to origin
        double x = point.x - originX;
        double y = point.y - originY;

        // Rotate
        double newX = x * cosA - y * sinA;
        double newY = x * sinA + y * cosA;

        // Translate back
        point.x = newX + originX;
        point.y = newY + originY;
    }
}

// Turn a lidar message into points: relative to the lidar (localPoints) and
// in the world (worldPoints), assuming the robot is at `pose`.
Scan buildScan(const gz::msgs::LaserScan &msg, const Pose &pose)
{
  Scan scan;
  double currentYaw = pose.yaw;
  double angle = msg.angle_min();
  double angleIncrement = msg.angle_step();
  double lx = pose.position.x + LIDAR_OFFSET_X * std::cos(currentYaw);   // lidar position in the world
  double ly = pose.position.y + LIDAR_OFFSET_X * std::sin(currentYaw);
  for (int i = 0; i < msg.ranges_size(); i++)
    {
        double distance = msg.ranges(i);

        // Ignore invalid readings
        if (!std::isfinite(distance) ||
            distance < msg.range_min() ||
            distance > msg.range_max())
        {
            angle += angleIncrement;
            continue;
        }

        Coordinate point;
        Coordinate worldPoint;

        point.x = distance * std::cos(angle);
        point.y = distance * std::sin(angle);

        worldPoint.x = lx + distance * std::cos(angle + currentYaw);
        worldPoint.y = ly + distance * std::sin(angle + currentYaw);

        scan.localPoints.push_back(point);
        scan.worldPoints.push_back(worldPoint);

        angle += angleIncrement;
    }
  return scan;
}

void processLidarData(bool clearCoordinates = true) {
  const gz::msgs::LaserScan &msg = latestLidarData.getMessage();
  if (clearCoordinates) {
    map.clear();
  }
  Scan scan;
  Pose &pose = getCurrentPose();
  std_msgs::msg::String logMsg;
  double currentYaw = pose.yaw;
  logMsg.data = "Current yaw in lidar calc: " + radiansToDegreesString(currentYaw) + " - World yaw: " + radiansToDegreesString(worldPose.yaw);
  ros2Comms.publish(logPublisherIndex, logMsg);
  logMsg.data = "Lidar angle min: " + radiansToDegreesString(msg.angle_min()) +
                ", max: " + radiansToDegreesString(msg.angle_max()) +
                ", increment: " + radiansToDegreesString(msg.angle_step());
  ros2Comms.publish(logPublisherIndex, logMsg);
  scan = buildScan(msg, pose);

  PoseCorrection poseCorrection = map.addScan(scan, pose, poseSource == PoseSource::WORLD);
  if (poseCorrection.success) {
    correctedPose = poseCorrection.correctedPose;
    // mapToOdom takes the odometry pose onto the corrected one (it's what
    // odomCb applies to sensorPose), so build it from sensorPose, not from
    // deltaPose, which is only this scan's adjustment. The robot is still
    // while scanning, so sensorPose is the odometry pose at scan time.
    mapToOdom = Pose::transformBetween(sensorPose, poseCorrection.correctedPose);
  }
  map.update();
}

// Publish every point in `coordinates` on /robot/coordinates as a point cloud
// (x, y, z with z = 0), in the "world" frame.
void publishCoordinates() {
  MapMessage mapMessage = map.getMessage();
  ros2Comms.publishMap(coordinatesPublisherIndex, wallsPublisherIndex,
                       roomPublisherIndex, roomsPublisherIndex, mapMessage);
  std::cout << "Published coordinates" << std::endl;
}



void scanRoomLoop() {
  switch (roomScan.mode)
  {
    case RoomScanMode::INIT:
      roomScan.startYaw = getCurrentYaw();   // turns are relative to this
      waitingForLidarData = true;
      roomScan.mode = RoomScanMode::WAIT_FOR_ROOM_SCAN;
      std::cout << "Init room scan..." << std::endl;
      break;
    case RoomScanMode::WAIT_FOR_ROOM_SCAN:
        if (!waitingForLidarData) {
          processLidarData(roomScan.currentScan == 0 && roomScan.clearMapFirst);
          publishCoordinates();

          roomScan.currentScan++;
          if (roomScan.currentScan >= roomScan.numScans) {
            publishLog("Scan complete, rotate to start position");
          }

          roomScan.mode = RoomScanMode::TURN;
        }
        break;
      case RoomScanMode::TURN:
          if (!haveOdom)
            break;    // no heading yet: wait for the first /odom message
          turnTargetYaw = roomScan.getTurnAngle();
          setSpeed(0.0, 0.5);
          roomScan.mode = RoomScanMode::WAIT_FOR_TURN;
          publishLog("Turning to: " + radiansToDegreesString(turnTargetYaw) + " deg");
          break;
      case RoomScanMode::WAIT_FOR_TURN: {
          double remaining = Pose::normalizeAngle(turnTargetYaw - getCurrentYaw());
          if (std::fabs(remaining) < 0.003) {        // within ~2 degrees: done
            setSpeed(0.0, 0.0);
            waitingForLidarData = true;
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
            publishLog(radiansToDegreesString(getCurrentYaw()) + " deg");
          } else {
            // Slow down near the end so it doesn't overshoot: speed is
            // proportional to the angle left, capped at 0.5 rad/s, with a
            // 0.1 rad/s minimum so it doesn't stall just short of the target.
            double speed = std::clamp(1.5 * remaining, -0.5, 0.5);
            if (std::fabs(speed) < 0.1)
              speed = std::copysign(0.1, speed);
            setSpeed(0.0, speed);
          }
          break;
      }
    default:
      break;
  }
}

// ---------------------------------------------------------- clear paths
// What's in the way when planning where to drive: every point mapped so
// far, and anything the robot has had to stop for (obstaclePoints).
struct Clearance {
  // A straight leg is clear if nothing is within ROUTE of it: the lane
  // nextRoomLoop checks while driving (half the robot's width, wheels
  // included, plus 7 cm: 0.245 m), plus some room for steering. Points within
  // NEAR_START of where a leg starts are ignored, as the robot may already be
  // close to something (it can still drive away).
  static constexpr double ROUTE = 0.3;
  static constexpr double NEAR_START = 0.35;
  // Room round a waypoint to turn on the spot (front corners reach 0.41 m)
  // and keep nextRoomLoop's MIN_GAP to anything ahead (front at 0.375 m).
  static constexpr double TURN_SPOT = 0.55;
  // Room round a place to stop and scan.
  static constexpr double SPOT = 0.6;

  std::vector<Coordinate> obstacles;

  explicit Clearance(const MapMessage &mapMessage) : obstacles(mapMessage.coordinates) {
    obstacles.insert(obstacles.end(), obstaclePoints.begin(), obstaclePoints.end());
  }

  static double distance(const Coordinate &a, const Coordinate &b) {
    return std::hypot(a.x - b.x, a.y - b.y);
  }

  bool legClear(const Coordinate &a, const Coordinate &b) const {
    for (const Coordinate &p : obstacles) {
      if (distance(p, a) < NEAR_START)
        continue;
      if (Geometry::distanceToSegment(p, a, b) < ROUTE)
        return false;
    }
    return true;
  }

  bool clearWithin(const Coordinate &c, double radius) const {
    for (const Coordinate &p : obstacles)
      if (distance(p, c) < radius)
        return false;
    return true;
  }

  // From a to b: straight if that's clear, or round whatever's in the way
  // via one stop off to the side. Any stop goes in `via`.
  bool pathBetween(const Coordinate &a, const Coordinate &b, std::vector<Coordinate> &via) const {
    via.clear();
    if (legClear(a, b))
      return true;
    const double length = distance(a, b);
    if (length < 1e-6)
      return false;
    const double nx = -(b.y - a.y) / length, ny = (b.x - a.x) / length;
    for (double side : {0.6, -0.6, 1.0, -1.0, 1.5, -1.5}) {
      for (double t : {0.5, 0.3, 0.7}) {
        const Coordinate p{a.x + (b.x - a.x) * t + nx * side, a.y + (b.y - a.y) * t + ny * side};
        if (clearWithin(p, TURN_SPOT) && legClear(a, p) && legClear(p, b)) {
          via = {p};
          return true;
        }
      }
    }
    return false;
  }
};

// The room containing p, or failing that the one whose outline is nearest,
// if it's within `near` metres (in a doorway, say). nullptr if none.
const Room *roomAt(const std::vector<Room> &rooms, const Coordinate &p, double near = 0.5)
{
  for (const Room &room : rooms)
    if (room.contains(p))
      return &room;
  const Room *best = nullptr;
  for (const Room &room : rooms) {
    const double d = room.distanceToOutline(p);
    if (d < near) {
      near = d;
      best = &room;
    }
  }
  return best;
}

// Turn to turnTargetYaw (set by the /robot/move_and_scan service), take one
// scan, add it to the map, then go back to MOVE_FORWARD.
// ------------------------------------------------------------------ next room
//
// Plan the shortest route to somewhere not visited yet, through as many
// rooms as needed. Destinations are:
//   - a room not visited yet (go to its middle), or
//   - a doorway into a room that hasn't been measured yet (only seen through
//     the doorway): go a little way past it.
// A measured room counts as visited if a scan was taken from inside it; an
// unmeasured one if a scan was taken near the point past its doorway.
//
// Routes go from doorway to doorway in straight lines (rooms are convex, so
// a straight line between two points in a room stays inside it). Each
// doorway on the way gets two waypoints, one in front of it and one past it,
// so the robot lines up with the doorway and its whole body gets through.
// Call with dataMutex held.
bool planNextRoom(std::string &message)
{
  // The robot's centre is 0.75 m behind its front and 0.25 m in front of
  // its back, so 1.2 m either side of the doorway keeps the whole body clear.
  constexpr double DOORWAY_CLEARANCE = 1.2;
  constexpr double UNEXPLORED_DEPTH = DOORWAY_CLEARANCE + 1.0;  // metres past the doorway
  constexpr double EXPLORED_RADIUS = 2.0;   // a scan this close = explored
  constexpr double SIDE_CHECK = 0.6;        // metres off a doorway to test sides

  MapMessage mapMessage = map.getMessage();
  const std::vector<Room> &rooms = mapMessage.rooms;
  const std::vector<Doorway> &doorways = mapMessage.doorways;
  if (rooms.empty()) {
    message = "No rooms mapped yet: run a room scan first";
    return false;
  }

  const Pose &pose = getCurrentPose();
  const Coordinate start = pose.position;
  int currentRoom = -1;
  for (const Room &room : rooms) {
    if (room.contains(start)) {
      currentRoom = room.id;
      break;
    }
  }
  if (currentRoom < 0) {
    // Not quite inside any room (in a doorway, say, after backing up): use
    // the one it's nearest, if it's close.
    constexpr double NEAR_ROOM = 0.5;
    double nearest = NEAR_ROOM;
    for (const Room &room : rooms) {
      const double d = room.distanceToOutline(start);
      if (d < nearest) {
        nearest = d;
        currentRoom = room.id;
      }
    }
  }
  if (currentRoom < 0) {
    message = "The robot isn't inside a mapped room";
    return false;
  }

  auto validRoom = [&](int id) { return id >= 0 && id < static_cast<int>(rooms.size()); };
  auto distance = [](const Coordinate &a, const Coordinate &b) {
    return std::hypot(a.x - b.x, a.y - b.y);
  };
  auto middleOf = [](const Doorway &d) {
    return Coordinate{(d.start.x + d.end.x) / 2, (d.start.y + d.end.y) / 2};
  };
  // Unit vector across doorway d pointing out of room `from`.
  auto outOf = [&](const Doorway &d, int from) {
    const double dx = d.end.x - d.start.x, dy = d.end.y - d.start.y;
    const double length = std::hypot(dx, dy);
    Coordinate n{-dy / length, dx / length};
    const Coordinate m = middleOf(d);
    if (rooms[from].contains({m.x + n.x * SIDE_CHECK, m.y + n.y * SIDE_CHECK})) {
      n.x = -n.x;
      n.y = -n.y;
    }
    return n;
  };
  auto visited = [&](int roomId) {
    for (const Coordinate &origin : map.getScanOrigins())
      if (rooms[roomId].contains(origin))
        return true;
    return false;
  };

  // ---- What's in the way (see Clearance).
  constexpr double SPOT_CLEARANCE = Clearance::SPOT;
  constexpr double TURN_SPOT = Clearance::TURN_SPOT;
  const Clearance clearance(mapMessage);
  auto legClear = [&](const Coordinate &a, const Coordinate &b) {
    return clearance.legClear(a, b);
  };
  auto clearWithin = [&](const Coordinate &c, double radius) {
    return clearance.clearWithin(c, radius);
  };
  auto pathBetween = [&](const Coordinate &a, const Coordinate &b, std::vector<Coordinate> &via) {
    return clearance.pathBetween(a, b, via);
  };
  // The waypoints in front of and past doorway d, leaving room `from`:
  // normally DOORWAY_CLEARANCE either side, nearer if something is there.
  // Both need room to turn on the spot, and a clear line through the doorway.
  auto chooseCrossing = [&](const Doorway &d, int from, Coordinate &approach, Coordinate &through) {
    const Coordinate m = middleOf(d), n = outOf(d, from);
    for (double before : {DOORWAY_CLEARANCE, 0.9, 0.7}) {
      for (double after : {DOORWAY_CLEARANCE, 0.9, 0.7}) {
        approach = {m.x - n.x * before, m.y - n.y * before};
        through = {m.x + n.x * after, m.y + n.y * after};
        if (clearWithin(approach, TURN_SPOT) && clearWithin(through, TURN_SPOT) &&
            legClear(approach, through))
          return true;
      }
    }
    return false;
  };
  // Can the robot get from `at` through doorway d out of room `from`? Where
  // it ends up is put in `through`.
  auto crossingClear = [&](const Doorway &d, int from, const Coordinate &at, Coordinate &through) {
    Coordinate approach;
    std::vector<Coordinate> via;
    return chooseCrossing(d, from, approach, through) && pathBetween(at, approach, via);
  };
  // A clear place to stop in a room, reachable from `at`: its middle, or
  // failing that somewhere near it.
  auto clearSpotIn = [&](const Room &room, const Coordinate &at, Coordinate &spot) {
    const Coordinate c = room.centre();
    std::vector<Coordinate> via;
    for (const auto &[dx, dy] : std::vector<std::pair<double, double>>{
             {0, 0}, {0.7, 0}, {-0.7, 0}, {0, 0.7}, {0, -0.7},
             {0.7, 0.7}, {-0.7, 0.7}, {0.7, -0.7}, {-0.7, -0.7}}) {
      const Coordinate candidate{c.x + dx, c.y + dy};
      if (room.contains(candidate) && clearWithin(candidate, SPOT_CLEARANCE) &&
          pathBetween(at, candidate, via)) {
        spot = candidate;
        return true;
      }
    }
    return false;
  };

  // ---- Shortest distances (Dijkstra). A node is "just through doorway i,
  // into room r", positioned at the doorway's middle. The robot starts in
  // currentRoom at `start`.
  struct Node { int doorway; int room; };
  std::vector<Node> nodes;
  for (std::size_t i = 0; i < doorways.size(); ++i) {
    const Doorway &d = doorways[i];
    if (validRoom(d.roomA) && validRoom(d.roomB)) {
      nodes.push_back({static_cast<int>(i), d.roomB});   // crossing A -> B
      nodes.push_back({static_cast<int>(i), d.roomA});   // crossing B -> A
    }
  }
  const double INF = std::numeric_limits<double>::max();
  std::vector<double> cost(nodes.size(), INF);
  std::vector<int> previous(nodes.size(), -1);   // -1 = came from the start
  std::vector<bool> done(nodes.size(), false);

  auto otherSide = [&](const Doorway &d, int room) {
    return d.roomA == room ? d.roomB : d.roomA;
  };
  // From the start: any doorway out of the current room it can get through.
  for (std::size_t k = 0; k < nodes.size(); ++k) {
    const Doorway &d = doorways[nodes[k].doorway];
    Coordinate through;
    if (otherSide(d, nodes[k].room) == currentRoom && crossingClear(d, currentRoom, start, through))
      cost[k] = distance(start, middleOf(d));
  }
  for (;;) {
    int best = -1;
    for (std::size_t k = 0; k < nodes.size(); ++k)
      if (!done[k] && cost[k] < INF && (best < 0 || cost[k] < cost[best]))
        best = static_cast<int>(k);
    if (best < 0)
      break;
    done[best] = true;
    const Doorway &bestDoorway = doorways[nodes[best].doorway];
    const Coordinate here = middleOf(bestDoorway);
    // Where the robot actually is after this crossing.
    Coordinate past, approach;
    chooseCrossing(bestDoorway, otherSide(bestDoorway, nodes[best].room), approach, past);
    for (std::size_t k = 0; k < nodes.size(); ++k) {
      if (done[k] || nodes[k].doorway == nodes[best].doorway)
        continue;
      const Doorway &d = doorways[nodes[k].doorway];
      // Doorway k leads out of the room we're now in, and the way is clear?
      Coordinate through;
      if (otherSide(d, nodes[k].room) != nodes[best].room ||
          !crossingClear(d, nodes[best].room, past, through))
        continue;
      const double c = cost[best] + distance(here, middleOf(d));
      if (c < cost[k]) {
        cost[k] = c;
        previous[k] = best;
      }
    }
  }

  // ---- Destinations, each reached from the start or from a node.
  // `via` is the node the robot is at before the final leg (-1 = start).
  double bestTotal = INF;
  int bestVia = -1;
  int bestExitDoorway = -1;     // >= 0: final leg crosses into an unmeasured room
  int bestRoom = -1;            // the room being headed for (-1 = unmeasured)
  Coordinate bestTarget{0.0, 0.0};

  // `from` is where distances are measured from (a doorway's middle), `at`
  // where the robot really is (past the doorway), for checking the way.
  bool somewhereBlocked = false;   // a destination left out because the way is blocked
  auto consider = [&](int via, int inRoom, const Coordinate &from, const Coordinate &at,
                      double soFar) {
    // A room not visited yet: its middle, or a clear spot near it. (The
    // room the robot is in counts too, if it hasn't been scanned: it may
    // have had to stop and re-plan just after getting in.)
    Coordinate target;
    const bool wanted = (via >= 0 || inRoom == currentRoom) && !visited(inRoom);
    const bool reachable = wanted && clearSpotIn(rooms[inRoom], at, target);
    somewhereBlocked = somewhereBlocked || (wanted && !reachable);
    if (reachable) {
      const double total = soFar + distance(from, target);
      if (total < bestTotal) {
        bestTotal = total;
        bestVia = via;
        bestExitDoorway = -1;
        bestRoom = inRoom;
        bestTarget = target;
      }
    }
    // Doorways out of this room into unmeasured rooms.
    for (std::size_t i = 0; i < doorways.size(); ++i) {
      const Doorway &d = doorways[i];
      if (!(d.roomA == inRoom && !validRoom(d.roomB)) &&
          !(d.roomB == inRoom && !validRoom(d.roomA)))
        continue;
      const Coordinate m = middleOf(d);
      const Coordinate n = outOf(d, inRoom);
      const Coordinate nominal{m.x + n.x * UNEXPLORED_DEPTH, m.y + n.y * UNEXPLORED_DEPTH};
      bool explored = false;
      for (const Coordinate &origin : map.getScanOrigins())
        if (distance(origin, nominal) < EXPLORED_RADIUS)
          explored = true;
      if (explored)
        continue;
      // Where to stop and scan: the usual distance past the doorway, or, if
      // something is there (seen through the doorway), nearer or off to one
      // side, as long as it's clear and the way there is too.
      Coordinate through;
      std::vector<Coordinate> stops;
      bool found = false;
      Coordinate target = nominal;
      if (crossingClear(d, inRoom, at, through)) {
        for (double depth : {UNEXPLORED_DEPTH, UNEXPLORED_DEPTH - 0.4, UNEXPLORED_DEPTH - 0.7}) {
          for (double side : {0.0, 0.7, -0.7}) {
            const Coordinate c{m.x + n.x * depth - n.y * side, m.y + n.y * depth + n.x * side};
            if (clearWithin(c, SPOT_CLEARANCE) && pathBetween(through, c, stops)) {
              target = c;
              found = true;
              break;
            }
          }
          if (found)
            break;
        }
      }
      if (!found) {
        somewhereBlocked = true;
        continue;
      }
      const double total = soFar + distance(from, m) + distance(m, target);
      if (total < bestTotal) {
        bestTotal = total;
        bestVia = via;
        bestExitDoorway = static_cast<int>(i);
        bestRoom = -1;
        bestTarget = target;
      }
    }
  };
  consider(-1, currentRoom, start, start, 0.0);
  // A room not visited yet that no clear way leads to at all.
  for (std::size_t k = 0; k < nodes.size(); ++k)
    if (cost[k] == INF && !visited(nodes[k].room))
      somewhereBlocked = true;
  for (std::size_t k = 0; k < nodes.size(); ++k) {
    if (cost[k] < INF) {
      const Doorway &d = doorways[nodes[k].doorway];
      Coordinate approach, through;
      chooseCrossing(d, otherSide(d, nodes[k].room), approach, through);
      consider(static_cast<int>(k), nodes[k].room, middleOf(d), through, cost[k]);
    }
  }

  if (bestTotal == INF) {
    message = somewhereBlocked ? "No rooms left that the robot can get to"
                               : "No rooms left to visit";
    return false;
  }

  // ---- Waypoints: for each doorway crossed (in order), a point in front
  // of it and a point past it; then the destination.
  std::vector<std::pair<int, int>> crossings;   // (doorway, room it leads from)
  for (int k = bestVia; k >= 0; k = previous[k]) {
    const Doorway &d = doorways[nodes[k].doorway];
    crossings.insert(crossings.begin(), {nodes[k].doorway, otherSide(d, nodes[k].room)});
  }
  if (bestExitDoorway >= 0) {
    const int from = bestVia >= 0 ? nodes[bestVia].room : currentRoom;
    crossings.push_back({bestExitDoorway, from});
  }

  nextRoomTrip.waypoints.clear();
  nextRoomTrip.scanBefore.clear();
  std::string route = "Room " + std::to_string(rooms[currentRoom].number);
  Coordinate at = start;
  std::vector<Coordinate> via;
  auto addStops = [&](const std::vector<Coordinate> &stops) {
    for (const Coordinate &stop : stops) {
      nextRoomTrip.waypoints.push_back(stop);
      nextRoomTrip.scanBefore.push_back(false);
    }
  };
  for (const auto &[doorwayIndex, fromRoom] : crossings) {
    const Doorway &d = doorways[doorwayIndex];
    Coordinate approach, through;
    chooseCrossing(d, fromRoom, approach, through);
    pathBetween(at, approach, via);
    addStops(via);                                  // round anything in the way
    nextRoomTrip.waypoints.push_back(approach);
    nextRoomTrip.scanBefore.push_back(false);
    nextRoomTrip.waypoints.push_back(through);
    nextRoomTrip.scanBefore.push_back(true);   // scan before crossing
    at = through;
    const int into = otherSide(d, fromRoom);
    route += validRoom(into) ? " -> " + roomLabel(rooms[into].number) : std::string(" -> unexplored room");
  }
  pathBetween(at, bestTarget, via);
  addStops(via);
  nextRoomTrip.waypoints.push_back(bestTarget);
  nextRoomTrip.scanBefore.push_back(false);
  nextRoomTrip.current = 0;
  nextRoomTrip.legScanned = false;
  nextRoomTrip.targetRoomNumber = validRoom(bestRoom) ? rooms[bestRoom].number : -1;
  nextRoomTrip.viewpoint = false;
  nextRoomTrip.middle = false;

  char length[32];
  std::snprintf(length, sizeof length, "%.1f", bestTotal);
  message = "Route: " + route + " (" + length + " m, " +
            std::to_string(crossings.size()) + " doorway" +
            (crossings.size() == 1 ? "" : "s") + ")";
  return true;
}

// While driving between rooms, correct the pose once a second from a lidar
// scan, without adding the scan to the map: square it to the house's walls
// (heading), then match its points and walls against the map so far
// (position too). The scan is paired with the dead-reckoned pose from the
// moment it was taken (sensorPoseAt), so the robot moving on in the
// meantime doesn't matter. Not while turning hard, though.
bool drivingScanPending = false;

void cancelDrivingScan()
{
  if (drivingScanPending)
    waitingForLidarData = false;
  drivingScanPending = false;
}

void correctPoseWhileDriving(double turnRate)
{
  constexpr auto INTERVAL = std::chrono::milliseconds(1000);
  constexpr double MAX_TURN_RATE = 0.2;   // rad/s
  constexpr double GAIN = 0.5;   // apply half of each fix, to smooth out noise
  static std::chrono::steady_clock::time_point lastRequest;

  if (poseSource != PoseSource::SENSORS || std::fabs(turnRate) > MAX_TURN_RATE) {
    cancelDrivingScan();
    return;
  }
  if (drivingScanPending) {
    if (waitingForLidarData)
      return;   // lidarCb hasn't delivered it yet
    drivingScanPending = false;
    const gz::msgs::LaserScan &msg = latestLidarData.getMessage();
    double time = msg.header().stamp().sec() + msg.header().stamp().nsec() * 1e-9;
    Pose odomAtScan = sensorPoseAt(time);
    Pose poseAtScan = applyMapToOdom(odomAtScan);
    PoseCorrection fix = map.locate(buildScan(msg, poseAtScan), poseAtScan);
    if (!fix.success)
      return;
    // The mapToOdom that would make the scan fit, then move halfway to it.
    Pose target = Pose::transformBetween(odomAtScan, fix.correctedPose);
    mapToOdom.position.x += GAIN * (target.position.x - mapToOdom.position.x);
    mapToOdom.position.y += GAIN * (target.position.y - mapToOdom.position.y);
    mapToOdom.yaw = Pose::normalizeAngle(
        mapToOdom.yaw + GAIN * Pose::normalizeAngle(target.yaw - mapToOdom.yaw));
    correctedPose = applyMapToOdom(sensorPose);
    std::cout << "Driving fix at (" << poseAtScan.position.x << ", " << poseAtScan.position.y
              << "): dx " << fix.correctedPose.position.x - poseAtScan.position.x
              << ", dy " << fix.correctedPose.position.y - poseAtScan.position.y << ", "
              << Pose::normalizeAngle(fix.correctedPose.yaw - poseAtScan.yaw) * 180.0 / M_PI
              << " deg" << std::endl;
    return;
  }
  auto now = std::chrono::steady_clock::now();
  if (now - lastRequest >= INTERVAL) {
    lastRequest = now;
    drivingScanPending = true;
    waitingForLidarData = true;   // ask lidarCb for the next scan
  }
}

// ------------------------------------------------------- spots in a room
// A place to stop and scan from in `room`: well away from its walls, with
// room to turn on the spot.
constexpr double SPOT_WALL_CLEARANCE = 0.7;   // metres from the room outline
bool goodSpot(const Room &room, const Clearance &clearance, const Coordinate &c)
{
  return room.contains(c) && room.distanceToOutline(c) >= SPOT_WALL_CLEARANCE &&
         clearance.clearWithin(c, Clearance::SPOT);
}

// Something stands in the middle of the room (a table, a plant...)?
constexpr double MIDDLE_CHECK = 0.6;   // metres round the room's centre
bool somethingInTheMiddle(const Room &room, const Clearance &clearance)
{
  return !clearance.clearWithin(room.centre(), MIDDLE_CHECK);
}

// Set up nextRoomTrip as a drive within the room to `spot`, round anything in
// the way. False if there's no clear way there.
bool tripWithinRoom(const Clearance &clearance, const Coordinate &here, const Coordinate &spot,
                    int roomNumber, bool middle)
{
  std::vector<Coordinate> via;
  if (!clearance.pathBetween(here, spot, via))
    return false;
  nextRoomTrip.waypoints = via;
  nextRoomTrip.waypoints.push_back(spot);
  nextRoomTrip.scanBefore.assign(nextRoomTrip.waypoints.size(), false);
  nextRoomTrip.current = 0;
  nextRoomTrip.legScanned = false;
  nextRoomTrip.targetRoomNumber = roomNumber;
  nextRoomTrip.viewpoint = true;
  nextRoomTrip.middle = middle;
  return true;
}

// Explore house, before the map starts: the trip to the middle of the room
// the robot is in, or as near it as is clear and reachable. Spots are tried
// on rings round the middle, 10 cm apart, nearest ring first; on each ring,
// the spot nearest the robot. False (and nothing to do) if the robot is
// there already or no spot will do.
bool planMiddleTrip(std::string &message)
{
  constexpr double STEP = 0.1;
  constexpr double MAX_RADIUS = 2.5;
  constexpr double ALREADY_THERE = 0.2;

  MapMessage mapMessage = map.getMessage();
  const Coordinate here = getCurrentPose().position;
  const Room *room = roomAt(mapMessage.rooms, here);
  if (!room) {
    message = "the robot isn't inside a mapped room";
    return false;
  }
  const Clearance clearance(mapMessage);
  const Coordinate centre = room->centre();
  firstRoomMiddle = centre;
  for (double radius = 0.0; radius <= MAX_RADIUS; radius += STEP) {
    const int count = radius < STEP / 2 ? 1 : static_cast<int>(std::ceil(2 * M_PI * radius / STEP));
    std::vector<Coordinate> ring;
    for (int i = 0; i < count; ++i) {
      const double a = 2 * M_PI * i / count;
      const Coordinate c{centre.x + radius * std::cos(a), centre.y + radius * std::sin(a)};
      if (goodSpot(*room, clearance, c))
        ring.push_back(c);
    }
    std::sort(ring.begin(), ring.end(), [&](const Coordinate &a, const Coordinate &b) {
      return Clearance::distance(a, here) < Clearance::distance(b, here);
    });
    for (const Coordinate &spot : ring) {
      if (Clearance::distance(spot, here) < ALREADY_THERE) {
        message = "it's already in the middle of the room";
        return false;
      }
      if (!tripWithinRoom(clearance, here, spot, room->number, true))
        continue;
      char text[160];
      std::snprintf(text, sizeof text,
                    "going to the middle of the room%s: (%.1f, %.1f), %.1f m away",
                    radius < STEP / 2 ? "" : " (as near as is clear)", spot.x, spot.y,
                    Clearance::distance(spot, here));
      message = text;
      return true;
    }
  }
  message = "no clear spot near the middle of the room";
  return false;
}

// Explore house: work out the other spots to scan the current room from
// (viewpointQueue), and say what they are.
//  - Something in the middle of the room: spots all the way round it, a
//    quarter turn apart round the room's centre, starting from where the
//    robot is, each as near the middle as is clear.
//  - Otherwise one spot, as far across the room from here as is clear
//    (tried from the far side towards the middle, then halfway to each
//    corner).
std::string planViewpoints()
{
  constexpr double MIN_MOVE = 1.2;   // nearer than this to a scan isn't worth it
  viewpointQueue.clear();
  MapMessage mapMessage = map.getMessage();
  const Coordinate here = getCurrentPose().position;
  const Clearance clearance(mapMessage);
  const Room *room = roomAt(mapMessage.rooms, here);
  // Spots a quarter turn apart round `centre`, from `from` metres out, each
  // as near the centre as is clear. Starts a quarter turn on from where the
  // robot is, or (aroundHere) right next to it.
  auto spotsRound = [&](const Coordinate &centre, double from, bool aroundHere,
                        const std::function<bool(const Coordinate &)> &good) {
    constexpr int SIDES = 4;
    constexpr double TO = 3.0, STEP = 0.1;   // metres from the centre
    constexpr double SAME_SPOT = 0.6;
    const double start = aroundHere ? 0.0 : std::atan2(here.y - centre.y, here.x - centre.x);
    for (int k = aroundHere ? 0 : 1; k < SIDES; ++k) {
      const double a = start + k * 2 * M_PI / SIDES;
      for (double d = from; d <= TO; d += STEP) {
        const Coordinate c{centre.x + d * std::cos(a), centre.y + d * std::sin(a)};
        if (good(c)) {
          if (Clearance::distance(c, here) >= SAME_SPOT)
            viewpointQueue.push_back(c);
          break;
        }
      }
    }
  };
  auto clearSpot = [&](const Coordinate &c) { return clearance.clearWithin(c, Clearance::SPOT); };
  auto count = [&] {
    return std::to_string(viewpointQueue.size()) + " more spot" +
           (viewpointQueue.size() == 1 ? "" : "s");
  };

  if (!room) {
    // No room made out yet. In the first room, the spots round its middle
    // as the first look found it; otherwise spots round the robot.
    viewpointRoomNumber = 1;
    if (firstRoomMiddle && roomsExplored == 0) {
      spotsRound(*firstRoomMiddle, 0.5, false, clearSpot);
      return "the room isn't clear from here yet: scanning it from " + count() +
             " round its middle";
    }
    spotsRound(here, 1.0, true, clearSpot);
    return "no room made out from here yet: scanning from " + count() + " round about";
  }

  viewpointRoomNumber = room->number;
  const Coordinate centre = room->centre();
  const std::string label = roomLabel(room->number);
  auto good = [&](const Coordinate &c) { return goodSpot(*room, clearance, c); };

  if (somethingInTheMiddle(*room, clearance)) {
    spotsRound(centre, 0.5, false, good);
    return "something in the middle of " + label + ": scanning it from " + count() +
           " round it";
  }

  std::vector<Coordinate> candidates;
  for (double t : {1.0, 0.75, 0.5, 0.25, 0.0})
    candidates.push_back({centre.x + t * (centre.x - here.x), centre.y + t * (centre.y - here.y)});
  for (const Corner &corner : room->corners)
    candidates.push_back({(centre.x + corner.x) / 2, (centre.y + corner.y) / 2});
  for (const Coordinate &spot : candidates) {
    if (Clearance::distance(spot, here) >= MIN_MOVE && good(spot)) {
      viewpointQueue.push_back(spot);
      return "scanning " + label + " from one more spot, across the room";
    }
  }
  return "no clear spot far enough away to scan " + label + " from again";
}

// Set off for the next spot in viewpointQueue that the robot can get to.
// False when there are none left.
bool nextViewpointTrip(std::string &message)
{
  while (!viewpointQueue.empty()) {
    const Coordinate spot = viewpointQueue.front();
    viewpointQueue.pop_front();
    const Coordinate here = getCurrentPose().position;
    const Clearance clearance(map.getMessage());
    if (!tripWithinRoom(clearance, here, spot, viewpointRoomNumber, false)) {
      char text[96];
      std::snprintf(text, sizeof text, "Explore house: no clear way to (%.1f, %.1f), skipping it",
                    spot.x, spot.y);
      publishLog(text);
      continue;
    }
    char text[128];
    std::snprintf(text, sizeof text, "scanning %s again from (%.1f, %.1f), %.1f m away",
                  roomLabel(viewpointRoomNumber).c_str(), spot.x, spot.y,
                  Clearance::distance(spot, here));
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
  const double yaw = getCurrentYaw();
  turnTargetYaw = walls ? Pose::normalizeAngle(yaw + std::remainder(*walls - yaw, M_PI / 2))
                        : yaw;
  publishLog(walls ? "Lining up square to the walls: turning to " +
                         radiansToDegreesString(turnTargetYaw)
                   : std::string("Can't see which way the walls run; starting as it is"));
}

void startAlign()
{
  setSpeed(0.0, 0.0);
  alignStoppedAt.reset();
  cancelDrivingScan();
  mode = Mode::ALIGN;
  if (exploreStart == ExploreStart::LINE_UP) {
    // No map to go by (or one in old coordinates): take a scan to see
    // which way the walls run.
    alignWaitingForWalls = true;
    waitingForLidarData = true;
    publishLog("Taking a scan to see which way the walls run");
    return;
  }
  alignWaitingForWalls = false;
  aimAtWalls(map.getWallDirection());
}

// Lined up: reset every set of coordinates to here, so the map's axes run
// along the walls. Then either the first look round the room (to find its
// middle), or, in the middle, start the map with a proper scan of room 1.
void startFromHere()
{
  if (firstRoomMiddle) {
    // Where it is from here, in the coordinates about to start: the robot
    // becomes (0, 0), facing along x.
    const Pose &pose = getCurrentPose();
    const double dx = firstRoomMiddle->x - pose.position.x;
    const double dy = firstRoomMiddle->y - pose.position.y;
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    firstRoomMiddle = Coordinate{c * dx + s * dy, -s * dx + c * dy};
  }
  resetCoordinates();
  roomScan.reset();   // clearMapFirst
  waitingForLidarData = false;
  mode = Mode::SCAN_ROOM;
  if (exploreStart == ExploreStart::LINE_UP) {
    exploreStart = ExploreStart::LOOK;
    scanRoomName = "this room (a first look, to find its middle)";
    publishLog("Explore house: lined up with the walls; coordinates reset. "
               "A first look round the room, to find its middle");
    return;
  }
  exploreStart = ExploreStart::DONE;
  scanRoomName = "room 1";
  publishLog("Explore house: lined up with the walls in the middle of the room; "
             "coordinates reset to (0, 0), starting the map from here");
}

void alignLoop()
{
  constexpr auto SETTLE_TIME = std::chrono::milliseconds(500);
  if (alignWaitingForWalls) {
    if (waitingForLidarData)
      return;   // lidarCb hasn't delivered it yet
    alignWaitingForWalls = false;
    aimAtWalls(Map::wallDirectionIn(buildScan(latestLidarData.getMessage(), getCurrentPose())));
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
  const double remaining = Pose::normalizeAngle(turnTargetYaw - getCurrentYaw());
  if (std::fabs(remaining) < 0.003) {
    setSpeed(0.0, 0.0);
    alignStoppedAt = std::chrono::steady_clock::now();
    return;
  }
  double speed = std::clamp(1.5 * remaining, -0.5, 0.5);
  if (std::fabs(speed) < 0.1)
    speed = std::copysign(0.1, speed);
  setSpeed(0.0, speed);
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
      setSpeed(0.0, 0.0);
      cancelDrivingScan();
      stopped = std::chrono::steady_clock::now();
      doorwayScanStep = DoorwayScanStep::SETTLE;
      publishLog("At a doorway: stopping to scan before crossing");
      break;
    case DoorwayScanStep::SETTLE:
      if (std::chrono::steady_clock::now() - stopped >= SETTLE_TIME) {
        waitingForLidarData = true;   // ask lidarCb for the next scan
        doorwayScanStep = DoorwayScanStep::WAIT_FOR_SCAN;
      }
      break;
    case DoorwayScanStep::WAIT_FOR_SCAN:
      if (!waitingForLidarData) {
        processLidarData(false);   // add to the map, keeping what's there
        publishCoordinates();
        nextRoomTrip.legScanned = true;
        doorwayScanStep = DoorwayScanStep::NONE;
        publishLog("Doorway scan done");
      }
      break;
  }
}

// ---------------------------------------------------------- the way ahead
// The robot's size, from the point its pose is given for (between the
// wheels): it reaches 0.375 m forward and 0.175 m to each side (the wheels).
// See robot.sdf.
constexpr double ROBOT_FRONT = 0.375;
constexpr double ROBOT_HALF_WIDTH = 0.175;

// Lidar point i of the newest scan in the robot's frame (x forward, y left),
// or false if it's not a real hit. `touching` is set for a reading too close
// for the lidar to measure: something right against the robot's front.
bool lidarPoint(const gz::msgs::LaserScan &msg, int i, double &x, double &y, bool &touching)
{
  const double angle = msg.angle_min() + i * msg.angle_step();
  const double r = msg.ranges(i);
  touching = (r < msg.range_min()) && !std::isnan(r);   // includes -inf
  if (!std::isfinite(r) || r < msg.range_min() || r > msg.range_max())
    return false;
  x = LIDAR_OFFSET_X + r * std::cos(angle);
  y = r * std::sin(angle);
  return true;
}

// How far the robot can drive straight on before hitting something the
// lidar sees (metres from its front; 0 if something is touching it). Points
// in the way within `lookAhead` are added to `blocking`, in map coordinates.
double clearDistanceAhead(double lookAhead, std::vector<Coordinate> &blocking)
{
  constexpr double SIDE_MARGIN = 0.07;                        // metres either side
  constexpr double TOUCHING_ANGLE = 25.0 * M_PI / 180.0;     // straight ahead
  if (!haveObstacleScan)
    return std::numeric_limits<double>::infinity();
  const gz::msgs::LaserScan &msg = obstacleScan.getMessage();
  const Pose &pose = getCurrentPose();
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  double nearest = std::numeric_limits<double>::infinity();
  for (int i = 0; i < msg.ranges_size(); ++i) {
    double x, y;
    bool touching;
    if (!lidarPoint(msg, i, x, y, touching)) {
      if (touching && std::fabs(msg.angle_min() + i * msg.angle_step()) < TOUCHING_ANGLE)
        nearest = 0.0;
      continue;
    }
    if (x < ROBOT_FRONT - 0.05 || std::fabs(y) > ROBOT_HALF_WIDTH + SIDE_MARGIN)
      continue;
    const double ahead = std::max(0.0, x - ROBOT_FRONT);
    nearest = std::min(nearest, ahead);
    if (ahead < lookAhead)
      blocking.push_back({pose.position.x + c * x - s * y, pose.position.y + s * x + c * y});
  }
  return nearest;
}

// True if something the lidar sees is close enough that the robot's front
// corners would hit it turning on the spot. Those points go in `blocking`.
bool tooCloseToTurn(std::vector<Coordinate> &blocking)
{
  constexpr double TURN_RADIUS = 0.45;   // front corners reach 0.41 m from the wheels' middle
  if (!haveObstacleScan)
    return false;
  const gz::msgs::LaserScan &msg = obstacleScan.getMessage();
  const Pose &pose = getCurrentPose();
  const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
  bool close = false;
  for (int i = 0; i < msg.ranges_size(); ++i) {
    double x, y;
    bool touching;
    if (!lidarPoint(msg, i, x, y, touching)) {
      close = close || touching;
      continue;
    }
    if (std::hypot(x, y) < TURN_RADIUS) {
      close = true;
      blocking.push_back({pose.position.x + c * x - s * y, pose.position.y + s * x + c * y});
    }
  }
  return close;
}

// When the way is blocked: stop, remember what's in the way, back up a
// little, then plan the trip again from there, round it (planNextRoom keeps
// clear of obstaclePoints). The robot can't see behind it, so it only backs
// up a short way, along the way it came.

void startRecovery(const std::string &why, const std::vector<Coordinate> &blocking)
{
  constexpr auto BACK_UP_TIME = std::chrono::milliseconds(1500);   // 0.15 m at 0.1 m/s
  constexpr std::size_t MAX_OBSTACLE_POINTS = 5000;
  setSpeed(0.0, 0.0);
  cancelDrivingScan();
  obstaclePoints.insert(obstaclePoints.end(), blocking.begin(), blocking.end());
  if (obstaclePoints.size() > MAX_OBSTACLE_POINTS)
    obstaclePoints.erase(obstaclePoints.begin(),
                         obstaclePoints.end() - MAX_OBSTACLE_POINTS);
  publishLog(why + ": backing up to find another way");
  recovery = Recovery::BACKING_UP;
  recoveryUntil = std::chrono::steady_clock::now() + BACK_UP_TIME;
}

void giveUpTrip(const std::string &why)
{
  setSpeed(0.0, 0.0);
  mode = Mode::STOP;
  publishLog("Stopped: " + why);
  if (exploringHouse) {
    exploringHouse = false;
    finishedStatus = "Stuck: " + why;
  }
}

void replanAfterBlock()
{
  setSpeed(0.0, 0.0);
  recovery = Recovery::NONE;
  doorwayScanStep = DoorwayScanStep::NONE;
  if (++tripReplans > MAX_REPLANS) {
    giveUpTrip("still blocked after " + std::to_string(MAX_REPLANS) + " new routes");
    return;
  }
  if (nextRoomTrip.middle) {
    // Find another way to the middle of the first room (round what's in the
    // way, now in obstaclePoints), or failing that start from here.
    std::string plan;
    if (planMiddleTrip(plan)) {
      publishLog("New way to the middle: " + plan);
    } else {
      publishLog("Can't get to the middle of the room (" + plan + "); starting from here");
      startAlign();
    }
    return;
  }
  if (nextRoomTrip.viewpoint) {
    // Only another look at this room: skip it and carry on.
    publishLog("Can't get to that spot; skipping it");
    mode = Mode::STOP;
    if (exploringHouse)
      continueExploring();
    return;
  }
  std::string plan;
  if (planNextRoom(plan))
    publishLog("New " + plan);   // "New Route: ..."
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
      setSpeed(-0.1, 0.0);
    else
      replanAfterBlock();
    return;
  }

  if (nextRoomTrip.current >= nextRoomTrip.waypoints.size()) {
    setSpeed(0.0, 0.0);
    mode = Mode::STOP;
    return;
  }

  const Coordinate &target = nextRoomTrip.waypoints[nextRoomTrip.current];
  const Pose &pose = getCurrentPose();
  const double dx = target.x - pose.position.x;
  const double dy = target.y - pose.position.y;
  const double distance = std::hypot(dx, dy);

  if (distance < WAYPOINT_TOLERANCE) {
    nextRoomTrip.current++;
    nextRoomTrip.legScanned = false;
    if (nextRoomTrip.current >= nextRoomTrip.waypoints.size()) {
      setSpeed(0.0, 0.0);
      cancelDrivingScan();
      if (nextRoomTrip.middle) {
        publishLog("In the middle of the room");
        startAlign();
        return;
      }
      if (nextRoomTrip.viewpoint)
        publishLog("Reached another spot in " + roomLabel(nextRoomTrip.targetRoomNumber) +
                   ", scanning from here");
      else
        publishLog(nextRoomTrip.targetRoomNumber >= 0
                       ? "Arrived in " + roomLabel(nextRoomTrip.targetRoomNumber) + ", scanning it"
                       : std::string("Arrived in the next room, scanning it"));
      if (nextRoomTrip.viewpoint)
        scanRoomName = roomLabel(nextRoomTrip.targetRoomNumber) + " from another spot";
      else
        scanRoomName = nextRoomTrip.targetRoomNumber >= 0 ? roomLabel(nextRoomTrip.targetRoomNumber)
                                                    : std::string("the new room");
      roomScan.reset();
      roomScan.clearMapFirst = false;   // keep the rooms already mapped
      waitingForLidarData = false;
      mode = Mode::SCAN_ROOM;
    } else {
      publishLog("Next room: reached waypoint " +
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
    if (tooCloseToTurn(blocking)) {
      startRecovery("Too close to something to turn", blocking);
      return;
    }
    if (std::fabs(turn) < 0.1)
      turn = std::copysign(0.1, turn);
    setSpeed(0.0, turn);
    cancelDrivingScan();
  } else {
    // Something in the way before the waypoint?
    const double ahead = clearDistanceAhead(distance, blocking);
    if (ahead < MIN_GAP || (ahead < STOP_DISTANCE && ahead < distance)) {
      char why[64];
      std::snprintf(why, sizeof why, "Something in the way %.2f m ahead", ahead);
      startRecovery(why, blocking);
      return;
    }
    // Drive towards it, slowing down for the last metre or so.
    double forward = std::clamp(0.8 * distance, 0.1, MAX_SPEED);
    setSpeed(forward, turn);
    correctPoseWhileDriving(turn);
  }
}

void moveAndScanLoop() {
  switch (moveAndScanStep)
  {
    case MoveAndScanStep::TURN:
      if (!haveOdom)
        break;    // no heading yet: wait for the first /odom message
      publishLog("Move & scan: turning to " + radiansToDegreesString(turnTargetYaw));
      moveAndScanStep = MoveAndScanStep::WAIT_FOR_TURN;
      break;

    case MoveAndScanStep::WAIT_FOR_TURN: {
      // Same turn control as the room scan.
      double remaining = Pose::normalizeAngle(turnTargetYaw - getCurrentYaw());
      if (std::fabs(remaining) < 0.01) {
        setSpeed(0.0, 0.0);
        waitingForLidarData = true;    // ask lidarCb for the next scan
        moveAndScanStep = MoveAndScanStep::WAIT_FOR_SCAN;
      } else {
        double speed = std::clamp(1.5 * remaining, -0.5, 0.5);
        if (std::fabs(speed) < 0.1)
          speed = std::copysign(0.1, speed);
        setSpeed(0.0, speed);
      }
      break;
    }

    case MoveAndScanStep::WAIT_FOR_SCAN:
      if (!waitingForLidarData) {
        processLidarData(false);   // add to the existing map, don't clear it
        publishCoordinates();
        publishLog("Move & scan done at " + radiansToDegreesString(getCurrentYaw()));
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
  if (text == lastSent || statusPublisherIndex < 0)
    return;
  lastSent = text;
  std_msgs::msg::String message;
  message.data = text;
  ros2Comms.publish(statusPublisherIndex, message);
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
    running = false;
}