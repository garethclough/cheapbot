#ifndef POSE_CORRECTION_HH
#define POSE_CORRECTION_HH

#include "pose.hh"

// The outcome of matching a scan against the map.
class PoseCorrection
{
public:
    bool success = false;   // true if the scan matched and the poses below are valid
    Pose correctedPose;     // where the robot really is, according to the match
    Pose deltaPose;         // the transform that takes the pose the scan was
                            // taken at onto correctedPose (rotate by .yaw, then
                            // shift by .position), from Pose::transformBetween.
                            // Not a plain subtraction: the position part allows
                            // for the rotation.
};

#endif
