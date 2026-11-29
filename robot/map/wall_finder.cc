#include "wall_finder.hh"
#include "geometry.hh"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

namespace {

// Settings for finding walls in the points (RANSAC).
struct Config {
    int iterations = 500;
    double distanceThreshold = 0.05; // metres
    int minInliers = 8;
    double minWallLength = 0.30;     // metres
    int maxWalls = 40;   // a house has many more lines than one room
    double maxGapBetweenWallPoints = 0.30; // metres
};

Config config;

// The line through the most points, by trying lines through random pairs (RANSAC).
Wall detectLine(
    const std::vector<Coordinate>& points,
    std::mt19937& rng)
{
    Wall best{};
    best.inliers = 0;

    if (points.size() < 2)
        return best;

    std::uniform_int_distribution<size_t> dist(
        0, points.size() - 1
    );

    for (int iteration = 0;
         iteration < config.iterations;
         ++iteration)
    {
        size_t i1 = dist(rng);
        size_t i2 = dist(rng);

        if (i1 == i2)
            continue;

        Coordinate p1 = points[i1];
        Coordinate p2 = points[i2];

        double a = p2.y - p1.y;
        double b = p1.x - p2.x;

        double norm = std::hypot(a, b);

        if (norm < 1e-9)
            continue;

        a /= norm;
        b /= norm;

        double c = -(a * p1.x + b * p1.y);

        Wall candidate{};
        candidate.a = a;
        candidate.b = b;
        candidate.c = c;
        candidate.inliers = 0;

        for (const auto& p : points) {
            if (Geometry::distanceToLine(p, candidate) <
                config.distanceThreshold)
            {
                candidate.inliers++;
            }
        }

        if (candidate.inliers > best.inliers)
            best = candidate;
    }

    return best;
}

// The pieces of one fitted line, split wherever there's a gap between its points.
std::vector<Wall> splitWallIntoSegments(
    const Wall& wall,
    const std::vector<Coordinate>& points)
{
    std::vector<Wall> segments;

    if (points.empty())
        return segments;

    // Direction along the fitted wall.
    double dx = -wall.b;
    double dy = wall.a;

    // Sort points by their projection along the wall.
    std::vector<std::pair<double, Coordinate>> projected;

    for (const auto& p : points) {
        double projection = p.x * dx + p.y * dy;
        projected.push_back({projection, p});
    }

    std::sort(
        projected.begin(),
        projected.end(),
        [](const auto& a, const auto& b) {
            return a.first < b.first;
        });

    // Split the points whenever there is a large gap.
    size_t segmentStart = 0;

    auto finishSegment = [&](size_t segmentEnd) {

        size_t count = segmentEnd - segmentStart;

        if (count < static_cast<size_t>(config.minInliers))
            return;

        double minProjection = projected[segmentStart].first;
        double maxProjection = projected[segmentEnd - 1].first;

        double length = maxProjection - minProjection;

        if (length < config.minWallLength)
            return;

        Wall segment = wall;

        segment.start = {
            dx * minProjection - wall.a * wall.c,
            dy * minProjection - wall.b * wall.c
        };

        segment.end = {
            dx * maxProjection - wall.a * wall.c,
            dy * maxProjection - wall.b * wall.c
        };

        segment.length = length;
        segment.inliers = static_cast<int>(count);

        segments.push_back(segment);
    };

    for (size_t i = 1; i < projected.size(); ++i) {

        double gap =
            projected[i].first - projected[i - 1].first;

        if (gap > config.maxGapBetweenWallPoints) {

            finishSegment(i);

            segmentStart = i;
        }
    }

    // Finish the final segment.
    finishSegment(projected.size());

    return segments;
}

}  // namespace

bool WallFinder::sameWall(
    const Wall& a,
    const Wall& b)
{
    constexpr double MAX_ANGLE = 5.0 * M_PI / 180.0;
    constexpr double MAX_OFFSET = 0.10;
    constexpr double MIN_OVERLAP = 0.15;

    // Compare line orientations.
    double dot = a.a * b.a + a.b * b.b;

    if (std::abs(dot) < std::cos(MAX_ANGLE))
        return false;

    // Align the signs of the line equations.
    double sign = (dot < 0.0) ? -1.0 : 1.0;

    // Compare perpendicular distance between lines.
    if (std::abs(a.c - sign * b.c) > MAX_OFFSET)
        return false;

    // Direction along the first wall.
    double dx = -a.b;
    double dy = a.a;

    auto project = [&](const Coordinate& p) {
        return p.x * dx + p.y * dy;
    };

    double a1 = project(a.start);
    double a2 = project(a.end);
    double b1 = project(b.start);
    double b2 = project(b.end);

    double aMin = std::min(a1, a2);
    double aMax = std::max(a1, a2);
    double bMin = std::min(b1, b2);
    double bMax = std::max(b1, b2);

    double overlap =
        std::min(aMax, bMax) - std::max(aMin, bMin);

    return overlap >= MIN_OVERLAP;
}

// Find the walls: repeatedly take the line with the most points on it.
// Detect multiple walls
std::vector<Wall> WallFinder::findWalls(const std::vector<Coordinate>& coordinates)
{
    std::vector<Coordinate> remaining = coordinates;
    std::vector<Wall> walls;

    // Mersenne Twister: this produces the same random numbers each time
    std::mt19937 rng(42);

    while (remaining.size() >=
           static_cast<size_t>(config.minInliers))
    {
        Wall candidate = detectLine(
            remaining, rng
        );

        if (candidate.inliers < config.minInliers)
            break;

        // Collect points supporting the candidate
        std::vector<Coordinate> inliers;

        for (const auto& p : remaining) {
            if (Geometry::distanceToLine(p, candidate) <
                config.distanceThreshold)
            {
                inliers.push_back(p);
            }
        }

        // Refine the line using all its inliers
        Wall wall = Geometry::fitLine(inliers);

        // Recalculate inliers against refined line
        std::vector<Coordinate> refined;

        for (const auto& p : remaining) {
            if (Geometry::distanceToLine(p, wall) <
                config.distanceThreshold)
            {
                refined.push_back(p);
            }
        }

        if (refined.size() <
            static_cast<size_t>(config.minInliers))
            break;

        wall = Geometry::fitLine(refined);
        wall.inliers = static_cast<int>(refined.size());

        // One fitted line can contain several separate wall segments.
        std::vector<Wall> segments =
            splitWallIntoSegments(wall, refined);

        for (const auto& segment : segments) {
            walls.push_back(segment);
        }

        // Remove points belonging to this wall
        std::vector<Coordinate> next;

        for (const auto& p : remaining) {
            if (Geometry::distanceToLine(p, wall) >=
                config.distanceThreshold)
            {
                next.push_back(p);
            }
        }

        if (next.size() == remaining.size())
            break;

        remaining = std::move(next);

        if (static_cast<int>(walls.size()) >=
            config.maxWalls)
            break;
    }

    return walls;
}

// Where the walls meet (the legacy single-room corners).
// Remove duplicate corners
std::vector<Corner> WallFinder::findCorners(
    const std::vector<Wall>& walls,
    double tolerance)
{
    std::vector<Corner> corners;

    for (size_t i = 0; i < walls.size(); ++i) {
        for (size_t j = i + 1; j < walls.size(); ++j) {

            Corner corner;

            if (!Geometry::intersectLines(
                walls[i], walls[j], corner))
                continue;

            // Ensure the intersection belongs to both
            // finite wall segments, not just their extensions.
            if (!Geometry::nearSegment(
                corner, walls[i], tolerance))
                continue;

            if (!Geometry::nearSegment(
                corner, walls[j], tolerance))
                continue;

            // Avoid duplicate corners
            bool duplicate = false;

            for (const auto& existing : corners) {
                double distance = std::hypot(
                    corner.x - existing.x,
                    corner.y - existing.y
                );

                if (distance < tolerance) {
                    duplicate = true;
                    break;
                }
            }

            if (!duplicate)
                corners.push_back(corner);
        }
    }

    return corners;
}

std::vector<WallGroup> WallFinder::groupIntoWholeWalls(
    const std::vector<Wall>& walls)
{
    constexpr double ANGLE_TOLERANCE =
        5.0 * M_PI / 180.0;

    constexpr double OFFSET_TOLERANCE = 0.15;

    // Maximum gap along a wall for two segments
    // to be considered part of the same alignment.
    // 5 m, so a wall's pieces either side of a long sofa still join up.
    constexpr double MAX_GAP = 5.0;

    std::vector<WallGroup> groups;

    for (const Wall& wall : walls)
    {
        const double dx = wall.end.x - wall.start.x;
        const double dy = wall.end.y - wall.start.y;

        const double length = std::hypot(dx, dy);

        if (length < 0.01)
            continue;

        // Normalise the direction so that opposite
        // endpoint ordering produces the same angle.
        double angle = std::atan2(dy, dx);

        if (angle < 0.0)
            angle += M_PI;

        if (angle >= M_PI)
            angle -= M_PI;

        // Unit direction along the wall.
        const double ux = std::cos(angle);
        const double uy = std::sin(angle);

        // Unit normal perpendicular to the wall.
        const double nx = -std::sin(angle);
        const double ny =  std::cos(angle);

        // Offset of this wall from the origin.
        const double offset =
            nx * wall.start.x + ny * wall.start.y;

        // Project the segment onto its direction axis.
        const double p1 =
            ux * wall.start.x + uy * wall.start.y;

        const double p2 =
            ux * wall.end.x + uy * wall.end.y;

        const double minProjection = std::min(p1, p2);
        const double maxProjection = std::max(p1, p2);

        int bestGroup = -1;
        double bestScore = std::numeric_limits<double>::max();

        for (std::size_t i = 0; i < groups.size(); ++i)
        {
            const WallGroup& group = groups[i];

            double angleDifference =
                std::abs(angle - group.angle);

            // Angles are equivalent modulo 180 degrees.
            angleDifference =
                std::min(angleDifference,
                         M_PI - angleDifference);

            if (angleDifference > ANGLE_TOLERANCE)
                continue;

            // Use the group's normal to compare offsets.
            // This avoids incorrectly grouping opposite walls.
            const double gnx = -std::sin(group.angle);
            const double gny =  std::cos(group.angle);

            const double candidateOffset =
                gnx * ((wall.start.x + wall.end.x) * 0.5) +
                gny * ((wall.start.y + wall.end.y) * 0.5);

            const double groupOffset =
                gnx * group.segments.front().start.x +
                gny * group.segments.front().start.y;

            const double offsetDifference =
                std::abs(candidateOffset - groupOffset);

            if (offsetDifference > OFFSET_TOLERANCE)
                continue;

            // Project this segment onto the group's axis.
            const double gux = std::cos(group.angle);
            const double guy = std::sin(group.angle);

            double groupMin =
                std::numeric_limits<double>::max();

            double groupMax =
                -std::numeric_limits<double>::max();

            for (const Wall& existing : group.segments)
            {
                const double a =
                    gux * existing.start.x +
                    guy * existing.start.y;

                const double b =
                    gux * existing.end.x +
                    guy * existing.end.y;

                groupMin = std::min(groupMin, std::min(a, b));
                groupMax = std::max(groupMax, std::max(a, b));
            }

            const double newA =
                gux * wall.start.x + guy * wall.start.y;

            const double newB =
                gux * wall.end.x + guy * wall.end.y;

            const double newMin = std::min(newA, newB);
            const double newMax = std::max(newA, newB);

            double gap = 0.0;

            if (newMin > groupMax)
                gap = newMin - groupMax;
            else if (groupMin > newMax)
                gap = groupMin - newMax;

            if (gap > MAX_GAP)
                continue;

            const double score =
                angleDifference +
                offsetDifference +
                gap * 0.01;

            if (score < bestScore)
            {
                bestScore = score;
                bestGroup = static_cast<int>(i);
            }
        }

        if (bestGroup >= 0)
        {
            groups[bestGroup].segments.push_back(wall);
        }
        else
        {
            WallGroup group;
            group.angle = angle;
            group.offset = offset;
            group.segments.push_back(wall);

            groups.push_back(group);
        }
    }

    return groups;
}

std::vector<WallGroup> WallFinder::structuralWalls(
    const std::vector<WallGroup>& groups)
{
    constexpr double AXIS_TOLERANCE =
        10.0 * M_PI / 180.0;

    constexpr double MIN_LENGTH = 2.0;
    constexpr double SINGLE_OBSERVATION_LENGTH = 5.0;
    constexpr int MIN_OBSERVATIONS = 2;

    std::vector<WallGroup> candidates;

    for (const WallGroup& group : groups)
    {
        // Check whether the alignment is approximately
        // horizontal or vertical.
        double angle = group.angle;

        while (angle < 0.0)
            angle += M_PI;

        while (angle >= M_PI)
            angle -= M_PI;

        const double horizontalDifference =
            std::min(angle, M_PI - angle);

        const double verticalDifference =
            std::abs(angle - M_PI / 2.0);

        const bool axisAligned =
            horizontalDifference <= AXIS_TOLERANCE ||
            verticalDifference <= AXIS_TOLERANCE;

        if (!axisAligned)
            continue;

        // Calculate the total observed length and the
        // strongest observation count in this group.
        double totalLength = 0.0;
        int maxObservations = 0;

        for (const Wall& segment : group.segments)
        {
            const double dx =
                segment.end.x - segment.start.x;

            const double dy =
                segment.end.y - segment.start.y;

            totalLength += std::hypot(dx, dy);

            maxObservations =
                std::max(maxObservations,
                         segment.scanObservations);
        }

        if (totalLength < MIN_LENGTH)
            continue;

        // Normally require evidence from multiple scans.
        // Long alignments are allowed with one observation.
        const bool sufficientlyObserved =
            maxObservations >= MIN_OBSERVATIONS;

        const bool longSingleObservation =
            totalLength >= SINGLE_OBSERVATION_LENGTH;

        if (!sufficientlyObserved &&
            !longSingleObservation)
            continue;

        candidates.push_back(group);
    }

    return candidates;
}
