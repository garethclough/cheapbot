#ifndef SCAN_MATCHER_HH
#define SCAN_MATCHER_HH

#include "pose.hh"
#include "scan.hh"
#include "wall.hh"

#include <vector>

struct ScanMatchResult
{
    bool success = false;
    Pose pose;
    int correspondences = 0;
    double rmsError = 0.0;
};

class ScanMatcher
{
public:
ScanMatchResult match(
    const Scan& scan,
    const Pose& predictedPose,
    const std::vector<Coordinate>& referencePoints,
    const std::vector<Wall>& referenceWalls
) const;

private:
    static constexpr int MAX_ITERATIONS = 10;
    static constexpr int MIN_CORRESPONDENCES = 10;

    static constexpr double MAX_MATCH_DISTANCE = 0.25;

    static constexpr double MAX_TRANSLATION_CORRECTION = 0.30;
    static constexpr double MAX_ROTATION_CORRECTION = 0.20;

    static constexpr double CONVERGENCE_EPSILON = 0.0001;
};

#endif