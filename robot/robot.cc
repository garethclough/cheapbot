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
#include "scan.hh"

void loop();
void handleInterrupt(int signal);
void setUpGuiCommunication();
void resetMode();
bool planNextRoom(std::string &message);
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
int posePublisherIndex = -1;


enum class Mode
{
    STOP = 0,
    SCAN_ROOM = 1,
    MOVE_AND_SCAN = 2,
    MOVE_FORWARD = 3,
    NEXT_ROOM = 4     // driving through a doorway into an unvisited room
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
std::mutex dataMutex;
bool waitingForLidarData = false;
LidarMessage latestLidarData;
std::atomic<bool> running{true};

RoomScan roomScan;

// The route for NEXT_ROOM mode: drive to each waypoint in turn, then scan.
struct NextRoomTrip {
  std::vector<Coordinate> waypoints;
  std::size_t current = 0;
  int targetRoom = -1;
};
NextRoomTrip nextRoomTrip;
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
double lastImuTime = -1.0;
bool haveImu = false;
// The robot's true pose from Gazebo ("world sim" values), set by worldPoseCb.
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

  correctedPose.yaw = Pose::normalizeAngle(sensorPose.yaw + mapToOdom.yaw);
  correctedPose.position.x =
      mapToOdom.position.x +
      cos(mapToOdom.yaw) * sensorPose.position.x -
      sin(mapToOdom.yaw) * sensorPose.position.y;

  correctedPose.position.y =
      mapToOdom.position.y +
      sin(mapToOdom.yaw) * sensorPose.position.x +
      cos(mapToOdom.yaw) * sensorPose.position.y;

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
      worldPose.position.x = pose.position().x();
      worldPose.position.y = pose.position().y();
      worldPose.yaw = quatToYaw(pose.orientation());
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

void resetMode() {
  mode = Mode::STOP;
  roomScan.reset();
  waitingForLidarData = false;
  // The direction the robot faces now becomes the new 0.
  yawOffset = rawYaw;
  sensorPose.clear();
  gyroTurnSinceOdom = 0.0;   // lastWheelOdom stays: only movement from now on counts
  correctedPose.clear();
  worldPose.clear();
  mapToOdom.clear();
  map.clear();
  setSpeed(0.0, 0.0);   // in case a reset arrives mid-turn
  publishPose();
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
  roomScan.reset();
  waitingForLidarData = false;
  mode = Mode::SCAN_ROOM;
  message = "Room scan started";
  return true;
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
      mode == Mode::NEXT_ROOM) {
    message = "Busy: wait for the current scan or move to finish";
    return false;
  }
  if (!planNextRoom(message))
    return false;
  // The robot is leaving this room: fix its walls and outline as they are.
  map.freezeRoomAt(getCurrentPose().position);
  mode = Mode::NEXT_ROOM;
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
  double angle = msg.angle_min();
  double angleIncrement = msg.angle_step();
  logMsg.data = "Lidar angle min: " + radiansToDegreesString(msg.angle_min()) +
                ", max: " + radiansToDegreesString(msg.angle_max()) +
                ", increment: " + radiansToDegreesString(msg.angle_step());
  ros2Comms.publish(logPublisherIndex, logMsg);
  std::vector<Coordinate> newCoordinates;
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
  // From the start: any doorway out of the current room.
  for (std::size_t k = 0; k < nodes.size(); ++k) {
    const Doorway &d = doorways[nodes[k].doorway];
    if (otherSide(d, nodes[k].room) == currentRoom)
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
    const Coordinate here = middleOf(doorways[nodes[best].doorway]);
    for (std::size_t k = 0; k < nodes.size(); ++k) {
      if (done[k] || nodes[k].doorway == nodes[best].doorway)
        continue;
      const Doorway &d = doorways[nodes[k].doorway];
      // Doorway k leads out of the room we're now in?
      if (otherSide(d, nodes[k].room) != nodes[best].room)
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

  auto consider = [&](int via, int inRoom, const Coordinate &from, double soFar) {
    // A room not visited yet: its middle.
    if (via >= 0 && !visited(inRoom)) {
      const Coordinate target = rooms[inRoom].centre();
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
      const Coordinate target{m.x + n.x * UNEXPLORED_DEPTH, m.y + n.y * UNEXPLORED_DEPTH};
      bool explored = false;
      for (const Coordinate &origin : map.getScanOrigins())
        if (distance(origin, target) < EXPLORED_RADIUS)
          explored = true;
      if (explored)
        continue;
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
  consider(-1, currentRoom, start, 0.0);
  for (std::size_t k = 0; k < nodes.size(); ++k)
    if (cost[k] < INF)
      consider(static_cast<int>(k), nodes[k].room,
               middleOf(doorways[nodes[k].doorway]), cost[k]);

  if (bestTotal == INF) {
    message = "No rooms left to visit";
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
  std::string route = "Room " + std::to_string(currentRoom);
  for (const auto &[doorwayIndex, fromRoom] : crossings) {
    const Doorway &d = doorways[doorwayIndex];
    const Coordinate m = middleOf(d);
    const Coordinate n = outOf(d, fromRoom);
    nextRoomTrip.waypoints.push_back({m.x - n.x * DOORWAY_CLEARANCE, m.y - n.y * DOORWAY_CLEARANCE});
    nextRoomTrip.waypoints.push_back({m.x + n.x * DOORWAY_CLEARANCE, m.y + n.y * DOORWAY_CLEARANCE});
    const int into = otherSide(d, fromRoom);
    route += validRoom(into) ? " -> room " + std::to_string(into) : std::string(" -> unexplored room");
  }
  nextRoomTrip.waypoints.push_back(bestTarget);
  nextRoomTrip.current = 0;
  nextRoomTrip.targetRoom = bestRoom;

  char length[32];
  std::snprintf(length, sizeof length, "%.1f", bestTotal);
  message = "Route: " + route + " (" + length + " m, " +
            std::to_string(crossings.size()) + " doorway" +
            (crossings.size() == 1 ? "" : "s") + ")";
  return true;
}

// Drive to each waypoint in turn: turn on the spot to face it if it's more
// than 10 degrees off, otherwise drive towards it, steering as we go.
// At the last one, scan the new room (keeping the rooms already mapped).
void nextRoomLoop()
{
  constexpr double WAYPOINT_TOLERANCE = 0.15;              // metres
  constexpr double TURN_FIRST_ANGLE = 10.0 * M_PI / 180.0; // radians
  constexpr double MAX_SPEED = 0.5;                        // m/s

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
    if (nextRoomTrip.current >= nextRoomTrip.waypoints.size()) {
      setSpeed(0.0, 0.0);
      publishLog(nextRoomTrip.targetRoom >= 0
                     ? "Arrived in room " + std::to_string(nextRoomTrip.targetRoom) + ", scanning it"
                     : std::string("Arrived in the next room, scanning it"));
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

  if (std::fabs(headingError) > TURN_FIRST_ANGLE) {
    // Face the waypoint first, turning on the spot.
    if (std::fabs(turn) < 0.1)
      turn = std::copysign(0.1, turn);
    setSpeed(0.0, turn);
  } else {
    // Drive towards it, slowing down for the last metre or so.
    double forward = std::clamp(0.8 * distance, 0.1, MAX_SPEED);
    setSpeed(forward, turn);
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

void loop() {
  std::lock_guard<std::mutex> lock(dataMutex);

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