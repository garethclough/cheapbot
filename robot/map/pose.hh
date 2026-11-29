#ifndef POSE_HH
#define POSE_HH

#include <cmath>
#include "coordinate.hh"

// Where the robot is and which way it faces.
class Pose
{
public:
    Coordinate position{0.0, 0.0};   // metres, world frame
    double yaw = 0.0;                // radians, -pi..pi, 0 = facing +x

    // Wrap any angle (radians) into -pi..pi, so e.g. 190 deg becomes -170 deg.
    // Static: call it without a Pose, as Pose::normalizeAngle(angle).
    static double normalizeAngle(double angle) {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    // The transform (rotate by .yaw, then shift by .position) that takes
    // `from` onto `to`. E.g. transformBetween(sensorAtScan, matchedPose) gives
    // mapToOdom: applying it to the odometry pose, as odomCb does,
    //     corrected.yaw = odom.yaw + t.yaw
    //     corrected.x   = t.x + cos(t.yaw) * odom.x - sin(t.yaw) * odom.y
    //     corrected.y   = t.y + sin(t.yaw) * odom.x + cos(t.yaw) * odom.y
    // turns `from` exactly into `to`.
    static Pose transformBetween(const Pose &from, const Pose &to) {
        Pose t;
        t.yaw = normalizeAngle(to.yaw - from.yaw);
        double c = std::cos(t.yaw);
        double s = std::sin(t.yaw);
        t.position.x = to.position.x - (c * from.position.x - s * from.position.y);
        t.position.y = to.position.y - (s * from.position.x + c * from.position.y);
        return t;
    }

    void clear() {
        yaw = 0;
        position.clear();
    }
};

#endif
