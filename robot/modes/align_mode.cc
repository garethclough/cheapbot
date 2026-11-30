#include "align_mode.hh"

#include <algorithm>
#include <cmath>

#include "robot_context.hh"

void AlignMode::aimAtWalls(const std::optional<double> &walls)
{
  const double yaw = robot.currentYaw();
  turnTargetYaw = walls ? Pose::normalizeAngle(yaw + std::remainder(*walls - yaw, M_PI / 2))
                        : yaw;
  robot.publishLog(walls ? "Lining up square to the walls: turning to " +
                         radiansToDegreesString(turnTargetYaw)
                   : std::string("Can't see which way the walls run; starting as it is"));
}

void AlignMode::start(bool findWalls)
{
  robot.setSpeed(0.0, 0.0);
  stoppedAt.reset();
  robot.cancelDrivingScan();
  if (findWalls) {
    // No map to go by (or one in old coordinates): take a scan to see
    // which way the walls run.
    waitingForWalls = true;
    robot.waitingForLidarData = true;
    robot.publishLog("Taking a scan to see which way the walls run");
    return;
  }
  waitingForWalls = false;
  aimAtWalls(robot.map.getWallDirection());
}

void AlignMode::step()
{
  constexpr auto SETTLE_TIME = std::chrono::milliseconds(500);
  if (waitingForWalls) {
    if (robot.waitingForLidarData)
      return;   // onLidar hasn't delivered it yet
    waitingForWalls = false;
    aimAtWalls(Map::wallDirectionIn(Robot::buildScan(robot.latestLidarData.getMessage(),
                                                     robot.currentPose())));
    return;
  }
  if (stoppedAt) {
    // Let it come to rest before taking this as the starting point.
    if (std::chrono::steady_clock::now() - *stoppedAt >= SETTLE_TIME) {
      stoppedAt.reset();
      events.alignDone();
    }
    return;
  }
  const double remaining = Pose::normalizeAngle(turnTargetYaw - robot.currentYaw());
  if (std::fabs(remaining) < 0.003) {
    robot.setSpeed(0.0, 0.0);
    stoppedAt = std::chrono::steady_clock::now();
    return;
  }
  double speed = std::clamp(1.5 * remaining, -0.5, 0.5);
  if (std::fabs(speed) < 0.1)
    speed = std::copysign(0.1, speed);
  robot.setSpeed(0.0, speed);
}

std::string AlignMode::describe() const
{
  return waitingForWalls ? std::string("Looking for the walls")
                         : std::string("Lining up square to the walls");
}
