#include "scan_matcher.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
// Solve a 3x3 linear system using Gaussian elimination.
bool solve3x3(
    double A[3][3],
    double b[3],
    double result[3])
{
    double m[3][4];

    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c)
            m[r][c] = A[r][c];

        m[r][3] = b[r];
    }

    for (int col = 0; col < 3; ++col) {
        int pivot = col;

        for (int r = col + 1; r < 3; ++r) {
            if (std::abs(m[r][col]) >
                std::abs(m[pivot][col])) {
                pivot = r;
            }
        }

        if (std::abs(m[pivot][col]) < 1e-9)
            return false;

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

// Find the closest suitable reference wall, no further than maxDistance.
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
}

// ------------------------------------------------------------
// Main scan matching function
// ------------------------------------------------------------

ScanMatchResult ScanMatcher::match(
    const Scan& scan,
    const Pose& predictedPose,
    const std::vector<Wall>& referenceWalls) const
{
    ScanMatchResult result;
    result.pose = predictedPose;

    if (scan.worldPoints.empty() || referenceWalls.empty())
        return result;

    Pose estimate = predictedPose;

    for (int iteration = 0;
         iteration < MAX_ITERATIONS;
         ++iteration)
    {
        double H[3][3] = {};
        double g[3] = {};

        int correspondences = 0;

        for (const auto& originalPoint : scan.worldPoints) {

            // Place the point using the current candidate pose.
            Coordinate point = transformPoint(
                originalPoint,
                predictedPose,
                estimate);

            // Find the nearest reference wall segment.
            const Wall* wall = findNearestWall(
                point.x,
                point.y,
                referenceWalls,
                MAX_MATCH_DISTANCE);

            if (!wall)
                continue;

            // Normalise the wall equation.
            double normalLength =
                std::hypot(wall->a, wall->b);

            double a = wall->a / normalLength;
            double b = wall->b / normalLength;
            double c = wall->c / normalLength;

            // Signed perpendicular distance from point to wall.
            double residual =
                a * point.x + b * point.y + c;

            // Point position relative to the candidate robot pose.
            double rx = point.x - estimate.position.x;
            double ry = point.y - estimate.position.y;

            // Jacobian: sensitivity to x, y and yaw.
            double J[3] = {
                a,
                b,
                -a * ry + b * rx
            };

            // Accumulate the normal equations.
            for (int r = 0; r < 3; ++r) {
                g[r] += J[r] * residual;

                for (int col = 0; col < 3; ++col)
                    H[r][col] += J[r] * J[col];
            }

            ++correspondences;
        }

        result.correspondences = correspondences;

        if (correspondences < MIN_CORRESPONDENCES)
            return result;

        // Solve H * delta = -g.
        double minusG[3] = {
            -g[0], -g[1], -g[2]
        };

        double delta[3];

        if (!solve3x3(H, minusG, delta))
            return result;

        // Apply the calculated pose correction.
        estimate.position.x += delta[0];
        estimate.position.y += delta[1];

        estimate.yaw = Pose::normalizeAngle(
            estimate.yaw + delta[2]);

        // Stop when the correction becomes negligible.
        if (std::abs(delta[0]) < CONVERGENCE_EPSILON &&
            std::abs(delta[1]) < CONVERGENCE_EPSILON &&
            std::abs(delta[2]) < CONVERGENCE_EPSILON) {
            break;
        }
    }

    // Calculate final matching quality.
    double squaredError = 0.0;
    int correspondences = 0;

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

        if (!wall)
            continue;

        double normalLength =
            std::hypot(wall->a, wall->b);

        double residual =
            (wall->a * point.x +
             wall->b * point.y +
             wall->c) / normalLength;

        squaredError += residual * residual;
        ++correspondences;
    }

    result.correspondences = correspondences;

    if (correspondences < MIN_CORRESPONDENCES)
        return result;

    result.rmsError =
        std::sqrt(squaredError / correspondences);

    result.pose = estimate;
    result.success = result.rmsError < 0.15;

    return result;
}