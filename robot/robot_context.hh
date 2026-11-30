#ifndef ROBOT_CONTEXT_HH
#define ROBOT_CONTEXT_HH

#include <atomic>
#include <chrono>
#include <deque>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gz/msgs/imu.pb.h>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/pose_v.pb.h>

#include "coordinate.hh"
#include "gazebo_comms.hh"
#include "lidar_message.hh"
#include "map.hh"
#include "pose.hh"
#include "ros2_comms.hh"
#include "scan.hh"

// Which pose the robot drives and maps by: its own (sensors, corrected
// against the map) or Gazebo's true one (the GUI's "World sim").
enum class PoseSource
{
    SENSORS = 0,
    WORLD = 1
};

// A room's name for people, from its number (Room::number, from 1; not its
// id, which is just its place in the map's list and can change).
std::string roomLabel(int number);
std::string radiansToDegreesString(double radians);

// What every part of the robot program shares: the links to Gazebo and the
// GUI, the map, where the robot is (dead-reckoned from its sensors,
// corrected against the map, and Gazebo's true pose), and the lidar.
// Nothing here locks: every caller (the Gazebo callbacks, the GUI's command
// service and loop(), all in robot.cc) holds robot.cc's dataMutex.
class Robot
{
public:
    // Lidar position ahead of the robot's centre (robot.sdf: chassis at
    // x=0.125 in the model, lidar_frame at x=0.2 on the chassis).
    static constexpr double LIDAR_OFFSET_X = 0.325;
    // The robot's size, from the point its pose is given for (between the
    // wheels): it reaches 0.375 m forward and 0.175 m to each side (the
    // wheels). See robot.sdf.
    static constexpr double ROBOT_FRONT = 0.375;
    static constexpr double ROBOT_HALF_WIDTH = 0.175;

    Ros2Comms ros2Comms;
    GazeboComms gazeboComms;
    Map map;
    // Cleared when shutdown starts (Ctrl+C), so no more move commands go out.
    std::atomic<bool> running{true};

    // ---- The GUI's topics
    void setUpPublishers();
    void publishLog(const std::string &text);
    void publishPose();
    void publishCoordinates();
    int statusPublisherIndex = -1;

    // ---- Driving
    // linear = forward m/s, angular = turn rad/s (+ = left).
    void setSpeed(double linear, double angular);

    // ---- Where the robot is
    PoseSource poseSource = PoseSource::SENSORS;
    bool haveOdom = false;   // a heading has arrived from /odom
    // The selected pose source's pose and heading.
    Pose &currentPose();
    double currentYaw() const;
    // Make where the robot is now (0, 0), facing 0, in every set of
    // coordinates, and clear everything held in the old ones.
    void resetCoordinates();

    // ---- Gazebo's messages (robot.cc's callbacks pass them on)
    void onOdom(const gz::msgs::Odometry &msg);
    void onWorldPose(const gz::msgs::Pose_V &msg);
    void onImu(const gz::msgs::IMU &msg);
    void onLidar(const gz::msgs::LaserScan &msg);

    // ---- The lidar
    // Set to ask onLidar for the next scan; onLidar clears it once the scan
    // is in latestLidarData.
    bool waitingForLidarData = false;
    LidarMessage latestLidarData;
    // Points for latestLidarData, as seen from `pose`.
    static Scan buildScan(const gz::msgs::LaserScan &msg, const Pose &pose);
    // Add latestLidarData to the map (clearing it first if asked), correct
    // the pose from it, and work out the walls, rooms and so on again.
    void processLidarData(bool clearCoordinates = true);
    // Once a second while driving: correct the pose from a lidar scan
    // without adding it to the map.
    void correctPoseWhileDriving(double turnRate);
    void cancelDrivingScan();

    // ---- The way ahead
    // Lidar points the robot has had to stop for, in map coordinates. Route
    // planning keeps clear of them (as well as everything in the map).
    // Cleared by a reset or a new exploration.
    std::vector<Coordinate> obstaclePoints;
    double clearDistanceAhead(double lookAhead, std::vector<Coordinate> &blocking);
    bool tooCloseToTurn(std::vector<Coordinate> &blocking);

private:
    Pose applyMapToOdom(const Pose &odom) const;
    Pose sensorPoseAt(double time) const;

    int coordinatesPublisherIndex = -1;
    int wallsPublisherIndex = -1;
    int roomPublisherIndex = -1;
    int roomsPublisherIndex = -1;
    int logPublisherIndex = -1;
    int posePublisherIndex = -1;
    // Poses last sent on /robot/pose, to send only when they've changed.
    std::optional<Pose> lastPublishedPose;
    std::optional<Pose> lastPublishedWorldPose;

    // Dead-reckoned pose: distance from the wheels, heading from the gyro.
    Pose sensorPose;
    // The last raw /odom pose, to work out how far the wheels moved since.
    Pose lastWheelOdom;
    bool haveWheelOdom = false;
    // Gyro turn (radians) since onOdom last used it, and when it was last read.
    double gyroTurnSinceOdom = 0.0;
    double lastImuTime = -1.0;
    bool haveImu = false;
    // Recent dead-reckoned poses with their sim times (seconds), newest
    // last, so a lidar scan taken on the move can be paired with where the
    // robot was at that moment rather than a little later. About 3 s at 50 Hz.
    std::deque<std::pair<double, Pose>> sensorPoseHistory;
    static constexpr size_t SENSOR_POSE_HISTORY_SIZE = 150;
    // The robot's true pose from Gazebo ("world sim" values), set by
    // onWorldPose: rawWorldPose as Gazebo gives it, worldPose measured from
    // worldOrigin (where the robot was at the last reset), so it uses the
    // same coordinates as the map.
    Pose rawWorldPose;
    Pose worldOrigin;
    Pose worldPose;
    bool haveWorldPose = false;
    // The pose the robot navigates by: sensorPose moved by mapToOdom, the
    // offset that lidar scans matched against the map keep up to date.
    Pose correctedPose;
    Pose mapToOdom;

    // The newest lidar scan, always (latestLidarData only holds scans that
    // were asked for): used to check the way ahead is clear while driving.
    LidarMessage obstacleScan;
    bool haveObstacleScan = false;
    // A scan has been asked for to correct the pose while driving.
    bool drivingScanPending = false;
};

#endif
