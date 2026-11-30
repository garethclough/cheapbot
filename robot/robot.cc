#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/imu.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <cmath>
#include <thread>
#include <chrono>
#include <mutex>
#include <csignal>
#include <functional>
#include <map>
#include <sstream>
#include <json/json.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include "pose.hh"
#include "robot_context.hh"
#include "route_planner.hh"
#include "explorer.hh"

void loop();
void handleInterrupt(int signal);
void setUpGuiCommunication();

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
Topics topics;

// Held by everything that touches the robot: Gazebo's callbacks (on
// gz-transport's threads), the GUI's commands (on the ROS thread) and
// loop() (on the main thread).
std::mutex dataMutex;
// The map, where the robot is, the lidar, and the links to Gazebo and the GUI.
Robot robot;
RoutePlanner planner(robot);
// Runs the modes (scanning, lining up, driving trips) and Explore House.
Explorer explorer(robot, planner);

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
    explorer.reset();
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

// ---------------------------------------------------------------- commands
// One function per GUI command. Each gets the whole JSON request (for any
// extra fields, like "angle"), fills in `message` for the reply, and returns
// true if the command was accepted. They're called with dataMutex held.
using CommandHandler = std::function<bool(const Json::Value &, std::string &)>;

// {"cmd": "reset"}
bool cmdReset(const Json::Value &, std::string &message)
{
  std::cout << "Resetting robot..." << std::endl;
  explorer.reset();
  message = "Robot reset";
  return true;
}

// {"cmd": "start_scan"}: run the room scan from the beginning.
bool cmdStartScan(const Json::Value &, std::string &message)
{
  return explorer.startScan(message);
}

// {"cmd": "explore_house"}: map the whole house by itself. Scan this room
// (starting a new map), then keep driving to the nearest unvisited room and
// scanning it until there are none left. Progress arrives on /robot/log.
bool cmdExploreHouse(const Json::Value &, std::string &message)
{
  return explorer.exploreHouse(message);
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
  return explorer.moveAndScan(Pose::normalizeAngle(angle.asDouble() * M_PI / 180.0), message);
}

// {"cmd": "next_room"}: drive through a doorway into a room that hasn't
// been visited yet, then scan it. Refused if there are no rooms left.
bool cmdNextRoom(const Json::Value &, std::string &message)
{
  return explorer.nextRoom(message);
}

// {"cmd": "stop"}: stop where it is. Part way through exploring, it waits
// (turns, scans and trips just pause) until "continue"; anything else is
// simply ended.
bool cmdStop(const Json::Value &, std::string &message)
{
  return explorer.stop(message);
}

// {"cmd": "continue"}: carry on exploring after "stop".
bool cmdContinue(const Json::Value &, std::string &message)
{
  return explorer.carryOn(message);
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

// Send the status on /robot/status when it has changed:
// {"text": "Scanning room 2: view 3 of 4", "exploring": true, "stopped": false}.
void publishStatus()
{
  static std::string lastSent;
  Json::Value status;
  status["text"] = explorer.describe();
  status["exploring"] = explorer.exploring();
  status["stopped"] = explorer.stopped();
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
  explorer.step();
}

void handleInterrupt(int signal)
{
    robot.running = false;
}