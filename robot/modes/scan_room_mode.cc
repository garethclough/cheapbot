#include "scan_room_mode.hh"

#include <algorithm>
#include <cmath>
#include <iostream>

#include "robot_context.hh"

void ScanRoomMode::start(const std::string &name, bool clearMap)
{
  reset();
  clearMapFirst = clearMap;
  roomName = name;
  robot.waitingForLidarData = false;
}

void ScanRoomMode::reset()
{
  step_ = Step::INIT;
  currentScan = 0;
  clearMapFirst = true;
}

float ScanRoomMode::getTurnAngle() const
{
  double step = 2 * M_PI / numScans;
  double angle = Pose::normalizeAngle(startYaw + currentScan * step);
  return angle;
}

void ScanRoomMode::step()
{
  switch (step_)
  {
    case Step::INIT:
      startYaw = robot.currentYaw();   // turns are relative to this
      robot.waitingForLidarData = true;
      step_ = Step::WAIT_FOR_ROOM_SCAN;
      std::cout << "Init room scan..." << std::endl;
      break;
    case Step::WAIT_FOR_ROOM_SCAN:
        if (!robot.waitingForLidarData) {
          robot.processLidarData(currentScan == 0 && clearMapFirst);
          robot.publishCoordinates();

          currentScan++;
          if (currentScan >= numScans) {
            robot.publishLog("Scan complete, rotate to start position");
          }

          step_ = Step::TURN;
        }
        break;
      case Step::TURN:
          if (!robot.haveOdom)
            break;    // no heading yet: wait for the first /odom message
          turnTargetYaw = getTurnAngle();
          robot.setSpeed(0.0, 0.5);
          step_ = Step::WAIT_FOR_TURN;
          robot.publishLog("Turning to: " + radiansToDegreesString(turnTargetYaw) + " deg");
          break;
      case Step::WAIT_FOR_TURN: {
          double remaining = Pose::normalizeAngle(turnTargetYaw - robot.currentYaw());
          if (std::fabs(remaining) < 0.003) {        // within ~0.2 degrees: done
            robot.setSpeed(0.0, 0.0);
            robot.waitingForLidarData = true;
            if (currentScan >= numScans) {
              reset();
              events.roomScanDone();   // on to the next room, if any
            } else {
              step_ = Step::WAIT_FOR_ROOM_SCAN;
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
  }
}

std::string ScanRoomMode::describe() const
{
  int view = std::min(currentScan + 1, numScans);
  return "Scanning " + roomName + ": view " + std::to_string(view) +
         " of " + std::to_string(numScans);
}
