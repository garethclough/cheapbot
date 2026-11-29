
#include "scan_matcher.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
constexpr double WALL_WEIGHT = 3.0;
constexpr double POINT_WEIGHT = 1.0;

constexpr double HUBER_DELTA = 0.10;

constexpr double MAX_TRANSLATION_CORRECTION = 0.30;
constexpr double MAX_ROTATION_CORRECTION = 0.20;

constexpr double WALL_POINT_EXCLUSION_DISTANCE = 0.05;

// Odometry prior: a pull back towards the predicted (dead-reckoned) pose,
// added to the normal equations as if it were a few extra measurements.
// Where the scan pins the pose down (two walls at right angles, say) the
// hundreds of point matches outweigh it easily. Where it doesn't (only one
// wall in view, so the robot could slide along it), the prior stops the
// match drifting off in that direction. Units as the point weights: about
// as strong as 10 wall points for position, and a few for heading.
constexpr double PRIOR_POSITION_WEIGHT = 30.0;
constexpr double PRIOR_YAW_WEIGHT = 300.0;

// A match only counts as good if it fits tightly and enough of the scan
// lines up with the map (a scan of mostly new, unmapped space can't be
// trusted to fix the pose).
constexpr double MAX_GOOD_RMS = 0.06;            // metres
constexpr double MIN_MATCHED_FRACTION = 0.25;    // of the scan's points (a 90 degree
                                                 // turn leaves under half overlapping)

// Solve a 3x3 linear system using Gaussian elimination.
bool solve3x3(
    double A[3][3],
    double b[3],
    double result[3])
{
    double m[3][4];
    double maxCoefficient = 0.0;

    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            m[r][c] = A[r][c];
            maxCoefficient = std::max(
                maxCoefficient, std::abs(A[r][c]));
        }

        m[r][3] = b[r];
    }

    if (maxCoefficient < 1e-12)
        return false;

    double largestPivot = 0.0;
    double smallestPivot =
        std::numeric_limits<double>::max();

    for (int col = 0; col < 3; ++col) {

        int pivot = col;

        for (int r = col + 1; r < 3; ++r) {
            if (std::abs(m[r][col]) >
                std::abs(m[pivot][col])) {
                pivot = r;
            }
        }

        double pivotValue = std::abs(m[pivot][col]);

        if (pivotValue < maxCoefficient * 1e-9)
            return false;

        largestPivot = std::max(largestPivot, pivotValue);
        smallestPivot = std::min(smallestPivot, pivotValue);

        if (pivot != col) {
            for (int c = col; c < 4; ++c)
                std::swap(m[pivot][c], m[col][c]);
        }

        double divisor = m[col][col];

        for (int c = col; c < 4; ++c)
            m[col][c] /= divisor;

        for (int r = 0; r < 3; ++r) {

            if (r == col)
                continue;

            double factor = m[r][col];

            for (int c = col; c < 4; ++c)
                m[r][c] -= factor * m[col][c];
        }
    }

    // Reject severely ill-conditioned systems.
    if (smallestPivot / largestPivot < 1e-6)
        return false;

    for (int r = 0; r < 3; ++r)
        result[r] = m[r][3];

    return true;
}

// Squared distance from a point to a finite wall segment.
double distanceToSegmentSquared(
    double px,
    double py,
    const Wall& wall)
{
    double vx = wall.end.x - wall.start.x;
    double vy = wall.end.y - wall.start.y;

    double lengthSquared = vx * vx + vy * vy;

    if (lengthSquared < 1e-12)
        return std::numeric_limits<double>::max();

    double t =
        ((px - wall.start.x) * vx +
         (py - wall.start.y) * vy) / lengthSquared;

    t = std::clamp(t, 0.0, 1.0);

    double closestX = wall.start.x + t * vx;
    double closestY = wall.start.y + t * vy;

    double dx = px - closestX;
    double dy = py - closestY;

    return dx * dx + dy * dy;
}

// Transform an original world point from the predicted pose
// into the candidate pose.
Coordinate transformPoint(
    const Coordinate& original,
    const Pose& predictedPose,
    const Pose& estimate)
{
    double dx = original.x - predictedPose.position.x;
    double dy = original.y - predictedPose.position.y;

    double deltaYaw =
        Pose::normalizeAngle(estimate.yaw - predictedPose.yaw);

    double c = std::cos(deltaYaw);
    double s = std::sin(deltaYaw);

    Coordinate transformed;

    transformed.x =
        estimate.position.x + c * dx - s * dy;

    transformed.y =
        estimate.position.y + s * dx + c * dy;

    return transformed;
}

// Find the closest suitable reference wall.
const Wall* findNearestWall(
    double x,
    double y,
    const std::vector<Wall>& walls,
    double maxDistance)
{
    const Wall* bestWall = nullptr;

    double bestDistanceSquared =
        maxDistance * maxDistance;

    for (const auto& wall : walls) {

        double normalLength = std::hypot(wall.a, wall.b);

        if (normalLength < 1e-9 || wall.length < 0.05)
            continue;

        double distanceSquared =
            distanceToSegmentSquared(x, y, wall);

        if (distanceSquared < bestDistanceSquared) {
            bestDistanceSquared = distanceSquared;
            bestWall = &wall;
        }
    }

    return bestWall;
}

// Find the nearest reference point, excluding points that
// already belong to detected wall segments.
const Coordinate* findNearestReferencePoint(
    double x,
    double y,
    const std::vector<Coordinate>& referencePoints,
    const std::vector<Wall>& referenceWalls,
    double maxDistance)
{
    const Coordinate* bestPoint = nullptr;

    double bestDistanceSquared =
        maxDistance * maxDistance;

    double wallExclusionSquared =
        WALL_POINT_EXCLUSION_DISTANCE *
        WALL_POINT_EXCLUSION_DISTANCE;

    for (const auto& candidate : referencePoints) {

        double dx = x - candidate.x;
        double dy = y - candidate.y;

        double distanceSquared = dx * dx + dy * dy;

        if (distanceSquared >= bestDistanceSquared)
            continue;

        // Do not use a reference point if it belongs to
        // an already detected wall segment.
        bool belongsToWall = false;

        for (const auto& wall : referenceWalls) {

            if (distanceToSegmentSquared(
                    candidate.x, candidate.y, wall)
                < wallExclusionSquared) {

                belongsToWall = true;
                break;
            }
        }

        if (belongsToWall)
            continue;

        bestDistanceSquared = distanceSquared;
        bestPoint = &candidate;
    }

    return bestPoint;
}

// Apply Huber robust weighting.
double robustWeight(double residualMagnitude)
{
    if (residualMagnitude <= HUBER_DELTA)
        return 1.0;

    return HUBER_DELTA / residualMagnitude;
}

// Add a single scalar residual to the normal equations.
void accumulateResidual(
    double H[3][3],
    double g[3],
    const double J[3],
    double residual,
    double weight)
{
    for (int r = 0; r < 3; ++r) {

        g[r] += weight * J[r] * residual;

        for (int c = 0; c < 3; ++c)
            H[r][c] += weight * J[r] * J[c];
    }
}

// Check that the estimate has not moved too far from
// the original predicted pose.
bool correctionWithinLimits(
    const Pose& predictedPose,
    const Pose& estimate)
{
    double dx =
        estimate.position.x - predictedPose.position.x;

    double dy =
        estimate.position.y - predictedPose.position.y;

    double translation = std::hypot(dx, dy);

    double rotation = std::abs(
        Pose::normalizeAngle(
            estimate.yaw - predictedPose.yaw));

    return translation <= MAX_TRANSLATION_CORRECTION &&
           rotation <= MAX_ROTATION_CORRECTION;
}

} // namespace

// ------------------------------------------------------------
// Main scan matching function
// ------------------------------------------------------------

ScanMatchResult ScanMatcher::match(
    const Scan& scan,
    const Pose& predictedPose,
    const std::vector<Coordinate>& referencePoints,
    const std::vector<Wall>& referenceWalls,
    const std::vector<double>& referenceWeights) const
{
    // Trust in a matched reference point (1 if no weights were given).
    auto trust = [&](const Coordinate* referencePoint) {
        if (referenceWeights.size() != referencePoints.size())
            return 1.0;
        return referenceWeights[referencePoint - referencePoints.data()];
    };

    ScanMatchResult result;
    result.pose = predictedPose;

    if (scan.worldPoints.empty() ||
        (referencePoints.empty() && referenceWalls.empty())) {
        return result;
    }

    Pose estimate = predictedPose;

    for (int iteration = 0;
         iteration < MAX_ITERATIONS;
         ++iteration)
    {
        double H[3][3] = {};
        double g[3] = {};

        int correspondences = 0;

        for (const auto& originalPoint : scan.worldPoints) {

            Coordinate point = transformPoint(
                originalPoint,
                predictedPose,
                estimate);

            // First try to match the point to a wall.
            const Wall* wall = findNearestWall(
                point.x,
                point.y,
                referenceWalls,
                MAX_MATCH_DISTANCE);

            if (wall) {

                double normalLength =
                    std::hypot(wall->a, wall->b);

                double a = wall->a / normalLength;
                double b = wall->b / normalLength;
                double c = wall->c / normalLength;

                double residual =
                    a * point.x + b * point.y + c;

                double rx =
                    point.x - estimate.position.x;

                double ry =
                    point.y - estimate.position.y;

                double J[3] = {
                    a,
                    b,
                    -a * ry + b * rx
                };

                double weight =
                    WALL_WEIGHT * robustWeight(std::abs(residual));

                accumulateResidual(
                    H, g, J, residual, weight);

                ++correspondences;
                continue;
            }

            // If no wall matches, try a general reference point.
            const Coordinate* referencePoint =
                findNearestReferencePoint(
                    point.x,
                    point.y,
                    referencePoints,
                    referenceWalls,
                    MAX_MATCH_DISTANCE);

            if (!referencePoint)
                continue;

            double dx = point.x - referencePoint->x;
            double dy = point.y - referencePoint->y;

            double rx =
                point.x - estimate.position.x;

            double ry =
                point.y - estimate.position.y;

            double distance = std::hypot(dx, dy);

            double weight =
                POINT_WEIGHT * trust(referencePoint) * robustWeight(distance);

            // X residual.
            double Jx[3] = {
                1.0,
                0.0,
                -ry
            };

            accumulateResidual(
                H, g, Jx, dx, weight);

            // Y residual.
            double Jy[3] = {
                0.0,
                1.0,
                rx
            };

            accumulateResidual(
                H, g, Jy, dy, weight);

            ++correspondences;
        }

        result.correspondences = correspondences;

        if (correspondences < MIN_CORRESPONDENCES)
            return result;

        // The odometry prior: residual = estimate - predicted, Jacobian = identity.
        const double priorWeights[3] = {
            PRIOR_POSITION_WEIGHT, PRIOR_POSITION_WEIGHT, PRIOR_YAW_WEIGHT};
        const double priorResiduals[3] = {
            estimate.position.x - predictedPose.position.x,
            estimate.position.y - predictedPose.position.y,
            Pose::normalizeAngle(estimate.yaw - predictedPose.yaw)};
        for (int i = 0; i < 3; ++i) {
            H[i][i] += priorWeights[i];
            g[i] += priorWeights[i] * priorResiduals[i];
        }

        // Solve H * delta = -g.
        double minusG[3] = {
            -g[0], -g[1], -g[2]
        };

        double delta[3];

        if (!solve3x3(H, minusG, delta))
            return result;

        // Apply the calculated correction.
        estimate.position.x += delta[0];
        estimate.position.y += delta[1];

        estimate.yaw = Pose::normalizeAngle(
            estimate.yaw + delta[2]);

        // Reject corrections that are too large.
        if (!correctionWithinLimits(predictedPose, estimate))
            return result;

        if (std::abs(delta[0]) < CONVERGENCE_EPSILON &&
            std::abs(delta[1]) < CONVERGENCE_EPSILON &&
            std::abs(delta[2]) < CONVERGENCE_EPSILON) {
            break;
        }
    }

    // --------------------------------------------------------
    // Calculate final matching quality.
    // --------------------------------------------------------

    double squaredError = 0.0;
    int correspondences = 0;
    // Matches counted by trust, so a scan that only lines up with points
    // seen through a doorway doesn't look like a good overlap.
    double trustedCorrespondences = 0.0;

    for (const auto& originalPoint : scan.worldPoints) {

        Coordinate point = transformPoint(
            originalPoint,
            predictedPose,
            estimate);

        const Wall* wall = findNearestWall(
            point.x,
            point.y,
            referenceWalls,
            MAX_MATCH_DISTANCE);

        if (wall) {

            double normalLength =
                std::hypot(wall->a, wall->b);

            double residual =
                (wall->a * point.x +
                 wall->b * point.y +
                 wall->c) / normalLength;

            squaredError += residual * residual;
            ++correspondences;
            trustedCorrespondences += 1.0;

            continue;
        }

        const Coordinate* referencePoint =
            findNearestReferencePoint(
                point.x,
                point.y,
                referencePoints,
                referenceWalls,
                MAX_MATCH_DISTANCE);

        if (!referencePoint)
            continue;

        double dx = point.x - referencePoint->x;
        double dy = point.y - referencePoint->y;

        squaredError += dx * dx + dy * dy;
        ++correspondences;
        trustedCorrespondences += trust(referencePoint);
    }

    result.correspondences = correspondences;

    if (correspondences < MIN_CORRESPONDENCES)
        return result;

    result.rmsError =
        std::sqrt(squaredError / correspondences);

    result.pose = estimate;
    result.matchedFraction =
        trustedCorrespondences / scan.worldPoints.size();
    result.success = result.rmsError < MAX_GOOD_RMS &&
                     result.matchedFraction >= MIN_MATCHED_FRACTION;

    return result;
}
