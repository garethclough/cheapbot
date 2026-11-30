#include "robot_context.hh"

#include <gz/msgs/imu.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <cmath>
#include <iostream>
#include <limits>

// Send a drive command: linear = forward m/s, angular = turn rad/s (+ = left).
void Robot::setSpeed(double linear, double angular)
{
  // Don't send a move command once shutdown has started, or it could
  // arrive after the stop command and leave the robot driving.
  if (!running && (linear != 0.0 || angular != 0.0))
    return;
  gazeboComms.setSpeed(linear, angular);
}

double Robot::currentYaw() const {
  return poseSource == PoseSource::SENSORS ? correctedPose.yaw : worldPose.yaw;
}

Pose &Robot::currentPose() {
  return poseSource == PoseSource::SENSORS ? correctedPose : worldPose;
}

// Only publish when the pose has changed at least this much (0.5 degrees
// of heading, or 1 cm of position), so a robot sitting still doesn't send
// the same value 50 times a second.
static constexpr double kYawPublishThreshold = 0.5 * M_PI / 180.0;
static constexpr double kPositionPublishThreshold = 0.01;   // metres

// Send [sensor x, y, yaw, world x, y, yaw] on /robot/pose.
// The world values are NaN until Gazebo's pose has arrived.
// Call with robot.cc's dataMutex held.
void Robot::publishPose()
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
  // Store what onOdom compares against (the corrected pose), so a pose that
  // hasn't changed isn't sent again.
  lastPublishedPose = correctedPose;
  if (haveWorldPose)
    lastPublishedWorldPose = worldPose;
}

// True if `pose` has turned or moved at least the threshold since `last`
// was sent (or nothing has been sent yet).
static bool poseChanged(const Pose &pose, const std::optional<Pose> &last)
{
  if (!last.has_value())
    return true;   // nothing sent yet
  double turned = std::fabs(Pose::normalizeAngle(pose.yaw - last->yaw));
  double moved = std::hypot(pose.position.x - last->position.x,
                            pose.position.y - last->position.y);
  return turned >= kYawPublishThreshold || moved >= kPositionPublishThreshold;
}

// A room's name for people, from its number (Room::number, from 1; not its
// id, which is just its place in the map's list and can change).
std::string roomLabel(int number)
{
  return "room " + std::to_string(number);
}

// Send a line of text on /robot/log. The publisher takes a std_msgs String
// message, not a plain std::string, so wrap the text in one first.
void Robot::publishLog(const std::string &text)
{
  std_msgs::msg::String msg;
  msg.data = text;
  ros2Comms.publish(logPublisherIndex, msg);
  std::cout << text << std::endl;
}

// Heading (rotation about z, radians) from an orientation quaternion.
static double quatToYaw(const gz::msgs::Quaternion &q)
{
  return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                    1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

// Wheel odometry tells us well how far the robot has gone, but its heading
// drifts a few degrees on every turn (the wheels slip a little), and over a
// few metres a small heading error becomes a big sideways error. So take only
// the distance from it, and the heading from the gyro (onImu), the way real
// robots do. Without an IMU the wheels' own heading is used.
// The corrected pose for a dead-reckoned one: rotate by mapToOdom.yaw, then
// shift by mapToOdom.position (see Pose::transformBetween).
Pose Robot::applyMapToOdom(const Pose &odom) const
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
Pose Robot::sensorPoseAt(double time) const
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

void Robot::onOdom(const gz::msgs::Odometry &msg)
{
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
void Robot::onWorldPose(const gz::msgs::Pose_V &msg)
{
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

// Add up how far the gyro says the robot has turned; onOdom uses it.
void Robot::onImu(const gz::msgs::IMU &_msg)
{
  double time = _msg.header().stamp().sec() + _msg.header().stamp().nsec() * 1e-9;
  if (lastImuTime >= 0.0) {
    double dt = time - lastImuTime;
    if (dt > 0.0 && dt < 0.5)    // skip gaps, e.g. after a pause or a reset
      gyroTurnSinceOdom += _msg.angular_velocity().z() * dt;
  }
  lastImuTime = time;
  haveImu = true;
}

void Robot::onLidar(const gz::msgs::LaserScan &_msg)
{
  obstacleScan.setMessage(_msg);
  haveObstacleScan = true;
  if (!waitingForLidarData)
    return;

  std::cout << "Got lidar data...\n";
  latestLidarData.setMessage(_msg);

  waitingForLidarData = false;
  return;
}

// Make where the robot is now (0, 0), facing 0, in every set of coordinates:
// the sensor, corrected and world poses all start again from here. Anything
// held in the old coordinates (the map, the obstacles) is cleared.
void Robot::resetCoordinates() {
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

// The topics the GUI listens to. The command service is set up in robot.cc,
// as it needs the command handlers.
void Robot::setUpPublishers()
{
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

// Turn a lidar message into points: relative to the lidar (localPoints) and
// in the world (worldPoints), assuming the robot is at `pose`.
Scan Robot::buildScan(const gz::msgs::LaserScan &msg, const Pose &pose)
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

void Robot::processLidarData(bool clearCoordinates) {
  const gz::msgs::LaserScan &msg = latestLidarData.getMessage();
  if (clearCoordinates) {
    map.clear();
  }
  Scan scan;
  Pose &pose = currentPose();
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
    // onOdom applies to sensorPose), so build it from sensorPose, not from
    // deltaPose, which is only this scan's adjustment. The robot is still
    // while scanning, so sensorPose is the odometry pose at scan time.
    mapToOdom = Pose::transformBetween(sensorPose, poseCorrection.correctedPose);
  }
  map.update();
}

// Publish every point in `coordinates` on /robot/coordinates as a point cloud
// (x, y, z with z = 0), in the "world" frame.
void Robot::publishCoordinates() {
  MapMessage mapMessage = map.getMessage();
  ros2Comms.publishMap(coordinatesPublisherIndex, wallsPublisherIndex,
                       roomPublisherIndex, roomsPublisherIndex, mapMessage);
  std::cout << "Published coordinates" << std::endl;
}

// While driving between rooms, correct the pose once a second from a lidar
// scan, without adding the scan to the map: square it to the house's walls
// (heading), then match its points and walls against the map so far
// (position too). The scan is paired with the dead-reckoned pose from the
// moment it was taken (sensorPoseAt), so the robot moving on in the
// meantime doesn't matter. Not while turning hard, though.
void Robot::cancelDrivingScan()
{
  if (drivingScanPending)
    waitingForLidarData = false;
  drivingScanPending = false;
}

void Robot::correctPoseWhileDriving(double turnRate)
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
      return;   // onLidar hasn't delivered it yet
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
    waitingForLidarData = true;   // ask onLidar for the next scan
  }
}

// ---------------------------------------------------------- the way ahead

// Lidar point i of the newest scan in the robot's frame (x forward, y left),
// or false if it's not a real hit. `touching` is set for a reading too close
// for the lidar to measure: something right against the robot's front.
static bool lidarPoint(const gz::msgs::LaserScan &msg, int i, double &x, double &y, bool &touching)
{
  const double angle = msg.angle_min() + i * msg.angle_step();
  const double r = msg.ranges(i);
  touching = (r < msg.range_min()) && !std::isnan(r);   // includes -inf
  if (!std::isfinite(r) || r < msg.range_min() || r > msg.range_max())
    return false;
  x = Robot::LIDAR_OFFSET_X + r * std::cos(angle);
  y = r * std::sin(angle);
  return true;
}

// How far the robot can drive straight on before hitting something the
// lidar sees (metres from its front; 0 if something is touching it). Points
// in the way within `lookAhead` are added to `blocking`, in map coordinates.
double Robot::clearDistanceAhead(double lookAhead, std::vector<Coordinate> &blocking)
{
  constexpr double SIDE_MARGIN = 0.07;                        // metres either side
  constexpr double TOUCHING_ANGLE = 25.0 * M_PI / 180.0;     // straight ahead
  if (!haveObstacleScan)
    return std::numeric_limits<double>::infinity();
  const gz::msgs::LaserScan &msg = obstacleScan.getMessage();
  const Pose &pose = currentPose();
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
bool Robot::tooCloseToTurn(std::vector<Coordinate> &blocking)
{
  constexpr double TURN_RADIUS = 0.45;   // front corners reach 0.41 m from the wheels' middle
  if (!haveObstacleScan)
    return false;
  const gz::msgs::LaserScan &msg = obstacleScan.getMessage();
  const Pose &pose = currentPose();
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
