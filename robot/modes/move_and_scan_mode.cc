#include "move_and_scan_mode.hh"

#include <algorithm>
#include <cmath>
#include <iostream>

#include "robot_context.hh"

void MoveAndScanMode::start(double targetYaw)
{
  turnTargetYaw = targetYaw;
  step_ = Step::TURN;
}

void MoveAndScanMode::step()
{
  switch (step_)
  {
    case Step::TURN:
      if (!robot.haveOdom)
        break;    // no heading yet: wait for the first /odom message
      robot.publishLog("Move & scan: turning to " + radiansToDegreesString(turnTargetYaw));
      step_ = Step::WAIT_FOR_TURN;
      break;

    case Step::WAIT_FOR_TURN: {
      // Same turn control as the room scan.
      double remaining = Pose::normalizeAngle(turnTargetYaw - robot.currentYaw());
      if (std::fabs(remaining) < 0.01) {
        robot.setSpeed(0.0, 0.0);
        robot.waitingForLidarData = true;    // ask onLidar for the next scan
        step_ = Step::WAIT_FOR_SCAN;
      } else {
        double speed = std::clamp(1.5 * remaining, -0.5, 0.5);
        if (std::fabs(speed) < 0.1)
          speed = std::copysign(0.1, speed);
        robot.setSpeed(0.0, speed);
      }
      break;
    }

    case Step::WAIT_FOR_SCAN:
      if (!robot.waitingForLidarData) {
        robot.processLidarData(false);   // add to the existing map, don't clear it
        robot.publishCoordinates();
        robot.publishLog("Move & scan done at " + radiansToDegreesString(robot.currentYaw()));
        events.modeEnded();
      }
      break;
  }
}

std::string MoveAndScanMode::describe() const
{
  return "Turning to scan";
}

void MoveForwardMode::step()
{
  // Print once, not 20 times a second.
  if (!announced)
    std::cout << "Moving forward..." << std::endl;
  announced = true;
}
