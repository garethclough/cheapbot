#include "map.hh"
#include "coordinate.hh"
#include "wall.hh"
#include "corner.hh"
#include "room_metrics.hh"
#include "scan.hh"
#include "pose.hh"
#include "scan_matcher.hh"
#include "room.hh"
#include "doorway.hh"
#include "wall_group.hh"


#include <iostream>
#include <vector>
#include <cmath>
#include <random>
#include <algorithm>
#include <limits>


ScanMatcher scanMatcher;

struct Config {
    int iterations = 500;
    double distanceThreshold = 0.05; // metres
    int minInliers = 8;
    double minWallLength = 0.30;     // metres
    int maxWalls = 40;   // a house has many more lines than one room
    double maxGapBetweenWallPoints = 0.30; // metres
};

Config config;

void Map::clear() {
    scans.clear();
    walls.clear();
    corners.clear();
    rooms.clear();
    doorways.clear();
    scanOrigins.clear();
    frozenRooms.clear();
    frozenWalls.clear();
    referencePoints.clear();
    referenceWalls.clear();
    room = RoomMetrics{};
    hasReference = false;
}

void updateScanCoordinates(
    Scan& scan,
    const Pose& scanPose,
    const Pose& updatedPose)
{
    double deltaYaw = updatedPose.yaw - scanPose.yaw;

    double c = std::cos(deltaYaw);
    double s = std::sin(deltaYaw);

    for (auto& point : scan.worldPoints)
    {
        // Position relative to the original robot position
        double dx = point.x - scanPose.position.x;
        double dy = point.y - scanPose.position.y;

        // Rotate and translate to the updated pose
        double newX = updatedPose.position.x + c * dx - s * dy;
        double newY = updatedPose.position.y + s * dx + c * dy;

        point.x = newX;
        point.y = newY;
    }
}

PoseCorrection Map::addScan(Scan scan, const Pose& scanPose, bool skipMatching) {
    scanOrigins.push_back(scanPose.position);
    ScanMatchResult result;
    PoseCorrection poseCorrection;

    poseCorrection.success = false;

    if (skipMatching) {
        addReferenceScan(scan);
        scans.push_back(scan);
        return poseCorrection;
    }

    if (!hasReference) {
        addReferenceScan(scan);
        scans.push_back(scan);
        hasReference = true;
        return poseCorrection;
    }



    result = scanMatcher.match(scan, scanPose, referencePoints, referenceWalls);
    std::cout
        << "Scan match: "
        << (result.success ? "SUCCESS" : "FAILED")
        << ", correspondences: " << result.correspondences
        << ", RMS: " << result.rmsError
        << " m, correction: "
        << std::hypot(
            result.pose.position.x - scanPose.position.x,
            result.pose.position.y - scanPose.position.y)
        << " m, yaw: "
        << Pose::normalizeAngle(
            result.pose.yaw - scanPose.yaw) * 180.0 / M_PI
        << " deg"
        << std::endl;

    if (!result.success) {
        scans.push_back(scan);
        return poseCorrection;
    }
    Pose updatedPose = result.pose;   // a new object, separate from scanPose
    updateScanCoordinates(scan, scanPose, updatedPose);
    addReferenceScan(scan);
    scans.push_back(scan);

    poseCorrection.correctedPose = updatedPose;
    poseCorrection.deltaPose = Pose::transformBetween(scanPose, updatedPose);
    poseCorrection.success = true;

    return poseCorrection;
}

void Map::addReferenceScan(const Scan& scan)
{
    referencePoints.insert(
        referencePoints.end(),
        scan.worldPoints.begin(),
        scan.worldPoints.end()
    );
    referenceWalls = detectWalls(referencePoints);
}

// Fit a line using Total Least Squares
// Returns normalised coefficients a, b, c
Wall fitLine(const std::vector<Coordinate>& points)
{
    double mx = 0, my = 0;

    for (const auto& p : points) {
        mx += p.x;
        my += p.y;
    }

    mx /= points.size();
    my /= points.size();

    double xx = 0, yy = 0, xy = 0;

    for (const auto& p : points) {
        double dx = p.x - mx;
        double dy = p.y - my;

        xx += dx * dx;
        yy += dy * dy;
        xy += dx * dy;
    }

    // Direction of the principal axis
    double angle = 0.5 * std::atan2(
        2.0 * xy, xx - yy
    );

    // Normal to the fitted line
    double a = -std::sin(angle);
    double b =  std::cos(angle);

    double c = -(a * mx + b * my);

    return {a, b, c, {}, {}, 0, 0};
}

// Perpendicular distance from a point to a line
double lineDistance(
    const Coordinate& p,
    const Wall& line)
{
    return std::abs(
        line.a * p.x +
        line.b * p.y +
        line.c
    );
}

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
            if (lineDistance(p, candidate) <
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

bool sameWall(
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

// Detect multiple walls
std::vector<Wall> Map::detectWalls(std::vector<Coordinate> &coordinates)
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
            if (lineDistance(p, candidate) <
                config.distanceThreshold)
            {
                inliers.push_back(p);
            }
        }

        // Refine the line using all its inliers
        Wall wall = fitLine(inliers);

        // Recalculate inliers against refined line
        std::vector<Coordinate> refined;

        for (const auto& p : remaining) {
            if (lineDistance(p, wall) <
                config.distanceThreshold)
            {
                refined.push_back(p);
            }
        }

        if (refined.size() <
            static_cast<size_t>(config.minInliers))
            break;

        wall = fitLine(refined);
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
            if (lineDistance(p, wall) >=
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

// Check whether an intersection lies within or close to
// the finite extent of a wall segment.
bool nearWallSegment(
    const Corner& p,
    const Wall& wall,
    double tolerance)
{
    double dx = wall.end.x - wall.start.x;
    double dy = wall.end.y - wall.start.y;

    double lengthSquared = dx * dx + dy * dy;

    if (lengthSquared < 1e-12)
        return false;

    double t = (
        (p.x - wall.start.x) * dx +
        (p.y - wall.start.y) * dy
    ) / lengthSquared;

    double extension = tolerance / std::sqrt(lengthSquared);

    return t >= -extension && t <= 1.0 + extension;
}

// Calculate intersection of two wall lines
bool intersectWalls(
    const Wall& w1,
    const Wall& w2,
    Corner& corner)
{
    double determinant =
        w1.a * w2.b - w2.a * w1.b;

    if (std::abs(determinant) < 1e-8)
        return false;

    corner.x = (
        w1.b * w2.c - w2.b * w1.c
    ) / determinant;

    corner.y = (
        w1.c * w2.a - w2.c * w1.a
    ) / determinant;

    return true;
}

// Remove duplicate corners
std::vector<Corner> detectCorners(
    const std::vector<Wall>& walls,
    double tolerance = 0.20)
{
    std::vector<Corner> corners;

    for (size_t i = 0; i < walls.size(); ++i) {
        for (size_t j = i + 1; j < walls.size(); ++j) {

            Corner corner;

            if (!intersectWalls(
                walls[i], walls[j], corner))
                continue;

            // Ensure the intersection belongs to both
            // finite wall segments, not just their extensions.
            if (!nearWallSegment(
                corner, walls[i], tolerance))
                continue;

            if (!nearWallSegment(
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


void sortCorners(std::vector<Corner>& corners)
{
    if (corners.size() < 3)
        return;

    double cx = 0;
    double cy = 0;

    for (const auto& p : corners) {
        cx += p.x;
        cy += p.y;
    }

    cx /= corners.size();
    cy /= corners.size();

    std::sort(
        corners.begin(),
        corners.end(),
        [cx, cy](const Corner& a, const Corner& b) {
            double angleA = std::atan2(
                a.y - cy, a.x - cx
            );

            double angleB = std::atan2(
                b.y - cy, b.x - cx
            );

            return angleA < angleB;
        }
    );
}


RoomMetrics calculateRoomSize(
    const std::vector<Corner>& corners)
{
    RoomMetrics result;

    if (corners.size() < 3)
        return result;

    double twiceArea = 0;

    for (size_t i = 0; i < corners.size(); ++i) {

        const auto& p1 = corners[i];
        const auto& p2 =
            corners[(i + 1) % corners.size()];

        twiceArea +=
            p1.x * p2.y - p2.x * p1.y;

        result.perimeter += std::hypot(
            p2.x - p1.x,
            p2.y - p1.y
        );
    }

    result.area = std::abs(twiceArea) / 2.0;

    return result;
}


bool isRoomBoundaryCandidate(const Wall& wall)
{
    constexpr double MIN_LENGTH = 0.9;
    constexpr double MAX_ANGLE = 10.0 * M_PI / 180.0;

    if (wall.length < MIN_LENGTH)
        return false;

    double dx = wall.end.x - wall.start.x;
    double dy = wall.end.y - wall.start.y;

    double angle = std::atan2(std::abs(dy), std::abs(dx));

    // Horizontal or vertical, within 10 degrees.
    return angle < MAX_ANGLE ||
           std::abs(angle - M_PI / 2.0) < MAX_ANGLE;
}

std::vector<WallGroup> groupWallSegments(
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


std::vector<WallGroup> findStructuralWallCandidates(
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


namespace {

// True if p is strictly inside triangle a-b-c.
bool insideTriangle(const Coordinate& p, const Coordinate& a,
                    const Coordinate& b, const Coordinate& c)
{
    auto side = [](const Coordinate& o, const Coordinate& e, const Coordinate& q) {
        return (e.x - o.x) * (q.y - o.y) - (e.y - o.y) * (q.x - o.x);
    };
    const double d1 = side(a, b, p);
    const double d2 = side(b, c, p);
    const double d3 = side(c, a, p);
    return (d1 > 0 && d2 > 0 && d3 > 0) || (d1 < 0 && d2 < 0 && d3 < 0);
}

// A gap in a wall is a doorway if the robot had a clear view of it from
// somewhere it scanned: nothing in the triangle between that spot and the
// gap's two edges. Furniture standing in front of a wall blocks the view
// of the wall's "gap" behind it; a real doorway doesn't, whether or not
// anything is seen beyond it (rays may go out of range).
bool gapInClearView(const Coordinate& gapStart, const Coordinate& gapEnd,
                    double nx, double ny, double wallOffset,
                    const std::vector<Coordinate>& observers,
                    const std::vector<Coordinate>& points)
{
    constexpr double MIN_OBSERVER_DISTANCE = 0.5;  // metres from the wall
    constexpr double WALL_MARGIN = 0.25;           // ignore the wall's own points
    constexpr double EDGE_MARGIN = 0.1;            // and the gap's edges
    constexpr int MAX_BLOCKING_POINTS = 3;

    const double gx = gapEnd.x - gapStart.x;
    const double gy = gapEnd.y - gapStart.y;
    const double gapLength = std::hypot(gx, gy);
    if (gapLength < 2 * EDGE_MARGIN)
        return false;
    const double ux = gx / gapLength, uy = gy / gapLength;

    for (const Coordinate& observer : observers)
    {
        const double observerDistance = nx * observer.x + ny * observer.y - wallOffset;
        if (std::fabs(observerDistance) < MIN_OBSERVER_DISTANCE)
            continue;
        // Pull the triangle's base off the wall towards the observer, and in
        // from the gap's edges, so the wall's own points don't count.
        const double towards = observerDistance > 0 ? 1.0 : -1.0;
        const Coordinate a{gapStart.x + ux * EDGE_MARGIN + nx * towards * WALL_MARGIN,
                           gapStart.y + uy * EDGE_MARGIN + ny * towards * WALL_MARGIN};
        const Coordinate b{gapEnd.x - ux * EDGE_MARGIN + nx * towards * WALL_MARGIN,
                           gapEnd.y - uy * EDGE_MARGIN + ny * towards * WALL_MARGIN};
        int blocking = 0;
        for (const Coordinate& p : points)
        {
            if (insideTriangle(p, observer, a, b) && ++blocking >= MAX_BLOCKING_POINTS)
                break;
        }
        if (blocking < MAX_BLOCKING_POINTS)
            return true;   // clear view from here
    }
    return false;
}

}  // namespace

std::vector<Doorway> Map::detectDoorways(const std::vector<WallGroup>& structuralCandidates,
                                        const std::vector<WallGroup>& allGroups)
{
    // 0.9 m: the robot needs ~0.7 m. Gaps behind furniture are still
    // rejected, because no wall can be seen through them.
    constexpr double MIN_DOORWAY_WIDTH = 0.9;
    constexpr double MAX_DOORWAY_WIDTH = 2.6;
    constexpr double MAX_VERTICAL_ANGLE = 10.0 * M_PI / 180.0;
    constexpr double MAX_PARALLEL_ANGLE = 10.0 * M_PI / 180.0;
    constexpr double MIN_BEYOND_DISTANCE = 1.0;
    constexpr double MIN_OPENING_OVERLAP = 0.5;

    std::vector<Doorway> detectedDoorways;

    const std::vector<WallGroup>& groups = structuralCandidates;

    // Examine each wall group as a possible doorway-bearing wall.
    for (size_t groupIndex = 0; groupIndex < groups.size(); ++groupIndex)
    {
        const WallGroup& candidateGroup = groups[groupIndex];

        // Only consider walls running north-south or east-west.
        const double fromVertical =
            std::fabs(candidateGroup.angle - M_PI / 2.0);
        const double fromHorizontal =
            std::min(candidateGroup.angle, M_PI - candidateGroup.angle);
        if (fromVertical > MAX_VERTICAL_ANGLE &&
            fromHorizontal > MAX_VERTICAL_ANGLE)
        {
            continue;
        }

        const double angle = candidateGroup.angle;

        // Direction along the wall.
        const double ux = std::cos(angle);
        const double uy = std::sin(angle);

        // Normal perpendicular to the wall.
        const double nx = -uy;
        const double ny = ux;

        // Calculate the candidate wall's average offset.
        double candidateOffset = 0.0;

        for (const Wall& wall : candidateGroup.segments)
        {
            const double midX =
                (wall.start.x + wall.end.x) / 2.0;

            const double midY =
                (wall.start.y + wall.end.y) / 2.0;

            candidateOffset += nx * midX + ny * midY;
        }

        candidateOffset /=
            static_cast<double>(candidateGroup.segments.size());

        // Project each segment onto the wall direction.
        struct ProjectionInterval
        {
            double minProjection;
            double maxProjection;
        };

        std::vector<ProjectionInterval> intervals;

        for (const Wall& wall : candidateGroup.segments)
        {
            const double p1 =
                ux * wall.start.x + uy * wall.start.y;

            const double p2 =
                ux * wall.end.x + uy * wall.end.y;

            intervals.push_back({
                std::min(p1, p2),
                std::max(p1, p2)
            });
        }

        if (intervals.size() < 2)
            continue;

        // Sort the wall segments along the wall.
        std::sort(
            intervals.begin(),
            intervals.end(),
            [](const ProjectionInterval& a,
               const ProjectionInterval& b)
            {
                return a.minProjection < b.minProjection;
            });

        // Examine the gaps between consecutive wall segments.
        for (size_t i = 0; i + 1 < intervals.size(); ++i)
        {
            const ProjectionInterval& previous = intervals[i];
            const ProjectionInterval& next = intervals[i + 1];

            const double doorwayWidth =
                next.minProjection - previous.maxProjection;

            // Ignore gaps that are too small or too large.
            if (doorwayWidth < MIN_DOORWAY_WIDTH ||
                doorwayWidth > MAX_DOORWAY_WIDTH)
            {
                continue;
            }

            // Look for another approximately parallel wall
            // beyond the candidate doorway.
            bool supportedByFarWall = false;

            // Search every wall line seen, not just structural ones: a
            // wall seen only through the gap comes from a single scan and
            // is often too short to count as structural. (The candidate's
            // own line can't pass the 'beyond' test below.)
            for (const WallGroup& otherGroup : allGroups)
            {

                // Check that the other wall is approximately parallel.
                double angleDifference =
                    std::fabs(candidateGroup.angle - otherGroup.angle);

                angleDifference =
                    std::min(angleDifference,
                             M_PI - angleDifference);

                if (angleDifference > MAX_PARALLEL_ANGLE)
                    continue;

                // Calculate the other wall's offset using the
                // candidate wall's normal.
                double otherOffset = 0.0;

                for (const Wall& wall : otherGroup.segments)
                {
                    const double midX =
                        (wall.start.x + wall.end.x) / 2.0;

                    const double midY =
                        (wall.start.y + wall.end.y) / 2.0;

                    otherOffset += nx * midX + ny * midY;
                }

                otherOffset /=
                    static_cast<double>(otherGroup.segments.size());

                // The supporting wall must be at least 1m beyond
                // the candidate wall, on the far side from where the
                // robot is scanning (its latest scan position).
                const Coordinate observer = scanOrigins.empty()
                    ? Coordinate{0.0, 0.0} : scanOrigins.back();
                const double observerOffset =
                    nx * observer.x + ny * observer.y;
                bool isBeyond = false;

                if (observerOffset > candidateOffset)
                {
                    isBeyond =
                        otherOffset <
                        candidateOffset - MIN_BEYOND_DISTANCE;
                }
                else
                {
                    isBeyond =
                        otherOffset >
                        candidateOffset + MIN_BEYOND_DISTANCE;
                }

                if (!isBeyond)
                    continue;

                // Check overlap against individual wall segments.
                // This avoids treating two separated segments as
                // though they form one continuous supporting wall.
                bool overlapsOpening = false;

                for (const Wall& wall : otherGroup.segments)
                {
                    const double p1 =
                        ux * wall.start.x + uy * wall.start.y;

                    const double p2 =
                        ux * wall.end.x + uy * wall.end.y;

                    const double segmentMin = std::min(p1, p2);
                    const double segmentMax = std::max(p1, p2);

                    const double overlap =
                        std::min(next.minProjection, segmentMax) -
                        std::max(previous.maxProjection, segmentMin);

                    if (overlap >= MIN_OPENING_OVERLAP)
                    {
                        overlapsOpening = true;
                        break;
                    }
                }

                if (!overlapsOpening)
                    continue;

                supportedByFarWall = true;
                break;
            }

            // Accept the gap if a wall was seen beyond it, or if the robot
            // had a clear view of it from somewhere it scanned (even if
            // nothing was seen beyond: the rays may have gone out of range).
            if (!supportedByFarWall)
            {
                std::vector<Coordinate> allPoints;
                for (const Scan& scan : scans)
                    allPoints.insert(allPoints.end(),
                                     scan.worldPoints.begin(),
                                     scan.worldPoints.end());
                const Coordinate gapStart{
                    ux * previous.maxProjection + nx * candidateOffset,
                    uy * previous.maxProjection + ny * candidateOffset};
                const Coordinate gapEnd{
                    ux * next.minProjection + nx * candidateOffset,
                    uy * next.minProjection + ny * candidateOffset};
                if (!gapInClearView(gapStart, gapEnd, nx, ny, candidateOffset,
                                    scanOrigins, allPoints))
                    continue;
            }

            // Convert the opening's projected endpoints back
            // into map coordinates.
            Doorway doorway;

            doorway.start.x =
                ux * previous.maxProjection + nx * candidateOffset;

            doorway.start.y =
                uy * previous.maxProjection + ny * candidateOffset;

            doorway.end.x =
                ux * next.minProjection + nx * candidateOffset;

            doorway.end.y =
                uy * next.minProjection + ny * candidateOffset;

            doorway.width = doorwayWidth;

            // Room IDs remain -1 until room detection is implemented.
            detectedDoorways.push_back(doorway);
        }
    }

    return detectedDoorways;
}

// ------------------------------------------------------------------ rooms
//
// A room is built as the area enclosed by the structural wall lines around a
// starting point: start with a big square and, for every wall line, cut away
// the side that doesn't contain the point. What's left is the room's outline,
// with corners where the wall lines cross, even where furniture hides the
// actual corner. This assumes rooms are convex (no L-shapes).

namespace {

// A structural wall as an infinite line: n.p = offset, n = unit normal.
struct WallLine
{
    double nx = 0.0;
    double ny = 0.0;
    double offset = 0.0;
    double minProjection = 0.0;   // extent of the seen segments along the line
    double maxProjection = 0.0;
    const WallGroup* group = nullptr;
};

WallLine toWallLine(const WallGroup& group)
{
    WallLine line;
    line.group = &group;
    line.nx = -std::sin(group.angle);
    line.ny = std::cos(group.angle);

    // Average the segment midpoints' offsets: more accurate than one end.
    double offsetSum = 0.0;
    line.minProjection = std::numeric_limits<double>::max();
    line.maxProjection = std::numeric_limits<double>::lowest();
    const double ux = std::cos(group.angle);
    const double uy = std::sin(group.angle);

    for (const Wall& segment : group.segments)
    {
        offsetSum += line.nx * (segment.start.x + segment.end.x) * 0.5
                   + line.ny * (segment.start.y + segment.end.y) * 0.5;
        for (const Coordinate& p : {segment.start, segment.end})
        {
            const double projection = ux * p.x + uy * p.y;
            line.minProjection = std::min(line.minProjection, projection);
            line.maxProjection = std::max(line.maxProjection, projection);
        }
    }
    line.offset = offsetSum / group.segments.size();
    return line;
}

// Signed distance from p to the line (positive on the normal's side).
double signedDistance(const WallLine& line, const Coordinate& p)
{
    return line.nx * p.x + line.ny * p.y - line.offset;
}

// Remove lines that are really furniture standing in front of a wall: a line
// parallel to another, less than 1 m from it, along the same stretch, and
// closer to where the robot scanned from. The wall behind it is kept.
std::vector<WallLine> removeFurnitureFaces(
    const std::vector<WallLine>& lines,
    const Coordinate& origin)
{
    constexpr double PARALLEL_TOLERANCE = 5.0 * M_PI / 180.0;
    constexpr double MAX_FURNITURE_DEPTH = 1.0;   // metres in front of the wall
    constexpr double MIN_OVERLAP = 0.3;           // metres along the wall
    // Furniture is much shorter than the wall behind it. Both faces of a
    // thick wall (e.g. one shared by two rooms) are about the same length,
    // so they're kept.
    constexpr double MAX_FURNITURE_LENGTH_RATIO = 0.6;

    std::vector<WallLine> kept;

    for (const WallLine& line : lines)
    {
        bool isFurniture = false;

        for (const WallLine& other : lines)
        {
            if (&other == &line)
                continue;

            double angleDifference =
                std::abs(line.group->angle - other.group->angle);
            angleDifference = std::min(angleDifference, M_PI - angleDifference);
            if (angleDifference > PARALLEL_TOLERANCE)
                continue;

            // Compare along this line's normal; the other line may point
            // the opposite way, so use distances from the origin instead.
            const double lineDistance = std::abs(signedDistance(line, origin));
            const double otherDistance = std::abs(signedDistance(other, origin));
            const double separation = otherDistance - lineDistance;
            if (separation <= 0.0 || separation > MAX_FURNITURE_DEPTH)
                continue;   // the other line isn't just behind this one

            // Both must be on the same side of the origin.
            if (signedDistance(line, origin) * signedDistance(other, origin) < 0.0)
                continue;

            const double overlap =
                std::min(line.maxProjection, other.maxProjection) -
                std::max(line.minProjection, other.minProjection);
            if (overlap < MIN_OVERLAP)
                continue;

            const double lineLength = line.maxProjection - line.minProjection;
            const double otherLength = other.maxProjection - other.minProjection;
            if (lineLength > MAX_FURNITURE_LENGTH_RATIO * otherLength)
                continue;   // as long as the wall behind: another wall face

            isFurniture = true;
            break;
        }

        if (!isFurniture)
            kept.push_back(line);
    }

    return kept;
}

// Keep the part of a convex polygon on the seed's side of the line
// (Sutherland-Hodgman clipping against one half-plane).
std::vector<Corner> clipPolygon(
    const std::vector<Corner>& polygon,
    const WallLine& line,
    double keepSign)
{
    std::vector<Corner> result;
    const std::size_t n = polygon.size();

    for (std::size_t i = 0; i < n; ++i)
    {
        const Corner& a = polygon[i];
        const Corner& b = polygon[(i + 1) % n];
        const double da = keepSign * (line.nx * a.x + line.ny * a.y - line.offset);
        const double db = keepSign * (line.nx * b.x + line.ny * b.y - line.offset);

        if (da >= 0.0)
            result.push_back(a);

        if ((da >= 0.0) != (db >= 0.0))
        {
            const double t = da / (da - db);
            Corner crossing;
            crossing.x = a.x + t * (b.x - a.x);
            crossing.y = a.y + t * (b.y - a.y);
            result.push_back(crossing);
        }
    }

    return result;
}

bool insideConvexPolygon(const std::vector<Corner>& polygon, const Coordinate& p)
{
    if (polygon.size() < 3)
        return false;

    double sign = 0.0;
    for (std::size_t i = 0; i < polygon.size(); ++i)
    {
        const Corner& a = polygon[i];
        const Corner& b = polygon[(i + 1) % polygon.size()];
        const double cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        if (std::abs(cross) < 1e-9)
            continue;
        if (sign == 0.0)
            sign = cross;
        else if (cross * sign < 0.0)
            return false;
    }
    return true;
}

// A wall object for one side of a room, from corner a to corner b.
Wall roomSide(const Corner& a, const Corner& b)
{
    Wall side;
    side.start = {a.x, a.y};
    side.end = {b.x, b.y};
    side.length = std::hypot(b.x - a.x, b.y - a.y);
    if (side.length > 1e-9)
    {
        side.a = -(b.y - a.y) / side.length;
        side.b = (b.x - a.x) / side.length;
        side.c = -(side.a * a.x + side.b * a.y);
    }
    return side;
}

// True if some wall segment actually seen lies along this side of the room
// (same line, overlapping it by at least 0.3 m).
bool sideWasSeen(const Wall& side, const std::vector<WallLine>& lines)
{
    constexpr double LINE_TOLERANCE = 0.15;   // metres off the side's line
    constexpr double MIN_OVERLAP = 0.3;       // metres along the side

    const double ux = (side.end.x - side.start.x) / side.length;
    const double uy = (side.end.y - side.start.y) / side.length;
    const double sideStart = ux * side.start.x + uy * side.start.y;
    const double sideEnd = ux * side.end.x + uy * side.end.y;

    for (const WallLine& line : lines)
    {
        for (const Wall& segment : line.group->segments)
        {
            const double d1 = std::abs(side.a * segment.start.x + side.b * segment.start.y + side.c);
            const double d2 = std::abs(side.a * segment.end.x + side.b * segment.end.y + side.c);
            if (d1 > LINE_TOLERANCE || d2 > LINE_TOLERANCE)
                continue;

            const double p1 = ux * segment.start.x + uy * segment.start.y;
            const double p2 = ux * segment.end.x + uy * segment.end.y;
            const double overlap =
                std::min(std::max(p1, p2), std::max(sideStart, sideEnd)) -
                std::max(std::min(p1, p2), std::min(sideStart, sideEnd));
            if (overlap >= MIN_OVERLAP)
                return true;
        }
    }
    return false;
}

// The room around `seed`: the area on the seed's side of every wall line.
// Returns false if it isn't enclosed (some side has no wall line).
bool buildRoomAround(
    const Coordinate& seed,
    const std::vector<WallLine>& lines,
    Room& room)
{
    constexpr double BIG = 100.0;   // metres: the starting square's half-size
    constexpr double MIN_SEED_DISTANCE = 0.05;

    std::vector<Corner> polygon(4);
    polygon[0].x = seed.x - BIG; polygon[0].y = seed.y - BIG;
    polygon[1].x = seed.x + BIG; polygon[1].y = seed.y - BIG;
    polygon[2].x = seed.x + BIG; polygon[2].y = seed.y + BIG;
    polygon[3].x = seed.x - BIG; polygon[3].y = seed.y + BIG;

    for (const WallLine& line : lines)
    {
        const double d = signedDistance(line, seed);
        if (std::abs(d) < MIN_SEED_DISTANCE)
            continue;   // seed is on this line: can't tell which side to keep
        polygon = clipPolygon(polygon, line, d > 0.0 ? 1.0 : -1.0);
        if (polygon.size() < 3)
            return false;
    }

    // Drop corners that are (almost) on top of the previous one.
    std::vector<Corner> corners;
    for (const Corner& c : polygon)
    {
        if (!corners.empty() &&
            std::hypot(c.x - corners.back().x, c.y - corners.back().y) < 0.01)
            continue;
        corners.push_back(c);
    }
    if (corners.size() > 1 &&
        std::hypot(corners.front().x - corners.back().x,
                   corners.front().y - corners.back().y) < 0.01)
        corners.pop_back();
    if (corners.size() < 3)
        return false;

    // Still touching the starting square means a side with no wall at all.
    for (const Corner& c : corners)
    {
        if (std::abs(c.x - seed.x) > BIG - 1.0 || std::abs(c.y - seed.y) > BIG - 1.0)
            return false;
    }

    room.corners = corners;
    room.walls.clear();
    room.closed = true;
    for (std::size_t i = 0; i < corners.size(); ++i)
    {
        Wall side = roomSide(corners[i], corners[(i + 1) % corners.size()]);
        if (!sideWasSeen(side, lines))
            room.closed = false;   // this side only comes from extending other walls
        room.walls.push_back(side);
    }
    room.metrics = calculateRoomSize(corners);
    return true;
}

int roomContaining(const std::vector<Room>& rooms, const Coordinate& p)
{
    for (std::size_t i = 0; i < rooms.size(); ++i)
    {
        if (insideConvexPolygon(rooms[i].corners, p))
            return static_cast<int>(i);
    }
    return -1;
}

}  // namespace

std::vector<Room> Map::detectRooms(const std::vector<WallGroup>& structuralCandidates)
{
    std::vector<Room> found;

    // The first room is the one the robot scanned from.
    Coordinate origin{0.0, 0.0};
    if (!scanOrigins.empty())
        origin = scanOrigins.front();

    std::vector<WallLine> lines;
    for (const WallGroup& group : structuralCandidates)
        lines.push_back(toWallLine(group));
    lines = removeFurnitureFaces(lines, origin);

    auto addRoomAround = [&](const Coordinate& seed) -> int {
        int existing = roomContaining(found, seed);
        if (existing >= 0)
            return existing;
        Room room;
        if (!buildRoomAround(seed, lines, room))
            return -1;
        room.id = static_cast<int>(found.size());
        found.push_back(room);
        return room.id;
    };

    addRoomAround(origin);

    // Each doorway leads from one room to another: look just past it on
    // both sides, and record which rooms it joins.
    constexpr double STEP_THROUGH = 0.6;   // metres either side of the doorway
    for (Doorway& doorway : doorways)
    {
        const double dx = doorway.end.x - doorway.start.x;
        const double dy = doorway.end.y - doorway.start.y;
        const double length = std::hypot(dx, dy);
        if (length < 1e-9)
            continue;
        const double nx = -dy / length;
        const double ny = dx / length;
        const Coordinate middle{(doorway.start.x + doorway.end.x) * 0.5,
                                (doorway.start.y + doorway.end.y) * 0.5};

        doorway.roomA = addRoomAround({middle.x + nx * STEP_THROUGH, middle.y + ny * STEP_THROUGH});
        doorway.roomB = addRoomAround({middle.x - nx * STEP_THROUGH, middle.y - ny * STEP_THROUGH});
    }

    return found;
}

// ------------------------------------------------------------ frozen rooms

namespace {

// How far outside a frozen room a wall piece can be and still belong to it
// (its own wall faces sit right on the edge). Less than an inner wall's
// thickness, so the far face of a shared wall belongs to the next room.
constexpr double FROZEN_MARGIN = 0.15;   // metres

double distanceToSegment(const Coordinate& p, const Corner& a, const Corner& b)
{
    const double vx = b.x - a.x, vy = b.y - a.y;
    const double lengthSquared = vx * vx + vy * vy;
    double t = 0.0;
    if (lengthSquared > 1e-12)
        t = std::clamp(((p.x - a.x) * vx + (p.y - a.y) * vy) / lengthSquared, 0.0, 1.0);
    return std::hypot(p.x - (a.x + t * vx), p.y - (a.y + t * vy));
}

// True if p is inside the room or within `margin` of its outline.
bool insideOrNear(const Room& room, const Coordinate& p, double margin)
{
    if (room.contains(p))
        return true;
    for (std::size_t i = 0; i < room.corners.size(); ++i)
    {
        const Corner& a = room.corners[i];
        const Corner& b = room.corners[(i + 1) % room.corners.size()];
        if (distanceToSegment(p, a, b) < margin)
            return true;
    }
    return false;
}

}  // namespace

// True if the wall piece's middle is in (or on the edge of) a frozen room.
bool inFrozenRoom(const Wall& wall, const std::vector<Room>& frozenRooms)
{
    const Coordinate middle{(wall.start.x + wall.end.x) / 2,
                            (wall.start.y + wall.end.y) / 2};
    for (const Room& room : frozenRooms)
    {
        if (insideOrNear(room, middle, FROZEN_MARGIN))
            return true;
    }
    return false;
}

void Map::freezeRoomAt(const Coordinate &p)
{
    for (const Room& frozen : frozenRooms)
    {
        if (frozen.contains(p))
            return;   // already frozen
    }
    for (const Room& room : rooms)
    {
        if (!room.contains(p))
            continue;
        frozenRooms.push_back(room);
        int saved = 0;
        for (const Wall& wall : walls)
        {
            const Coordinate middle{(wall.start.x + wall.end.x) / 2,
                                    (wall.start.y + wall.end.y) / 2};
            if (insideOrNear(room, middle, FROZEN_MARGIN))
            {
                frozenWalls.push_back(wall);
                ++saved;
            }
        }
        std::cout << "Froze room " << room.id << " with " << saved
                  << " wall pieces" << std::endl;
        return;
    }
}

void Map::update()
{
    std::vector<Coordinate> coordinates;

    for (const auto& scan : scans) {
        coordinates.insert(
            coordinates.end(),
            scan.worldPoints.begin(),
            scan.worldPoints.end()
        );
    }

    // Points inside rooms the robot has left aren't used to find walls: those
    // rooms' walls are frozen, and re-finding them would only use up the
    // wall finder's budget (maxWalls) before it reaches the rooms being
    // explored. The points are still kept and shown on the map.
    if (!frozenRooms.empty())
    {
        std::vector<Coordinate> outside;
        for (const Coordinate& p : coordinates)
        {
            bool inFrozen = false;
            for (const Room& room : frozenRooms)
            {
                if (insideOrNear(room, p, FROZEN_MARGIN))
                {
                    inFrozen = true;
                    break;
                }
            }
            if (!inFrozen)
                outside.push_back(p);
        }
        coordinates = outside;
    }

    // Detect all linear features in the accumulated map.
    walls = detectWalls(coordinates);

    // Rooms the robot has left keep the walls they had when it left: drop
    // anything newly detected inside them and use the saved walls instead.
    // Done before grouping, so rooms next door are built against them too.
    if (!frozenRooms.empty())
    {
        std::vector<Wall> kept;
        for (const Wall& wall : walls)
        {
            if (!inFrozenRoom(wall, frozenRooms))
                kept.push_back(wall);
        }
        kept.insert(kept.end(), frozenWalls.begin(), frozenWalls.end());
        walls = kept;
    }
    std::cout << "\nWall segment coordinates:\n";

    for (size_t i = 0; i < walls.size(); ++i) {
        const auto& w = walls[i];

        std::cout
            << "Wall " << i + 1
            << ": ("
            << w.start.x << ", " << w.start.y
            << ") -> ("
            << w.end.x << ", " << w.end.y
            << "), length = " << w.length
            << ", observations = " << w.scanObservations
            << '\n';
    }

    // Count how many individual scans observe each feature.
    for (auto& wall : walls) {

        wall.scanObservations = 0;

        for (const auto& scan : scans) {

            std::vector<Coordinate> scanPoints =
                scan.worldPoints;

            std::vector<Wall> scanWalls =
                detectWalls(scanPoints);

            bool observed = false;

            for (const auto& scanWall : scanWalls) {

                if (sameWall(wall, scanWall)) {
                    observed = true;
                    break;
                }
            }

            if (observed)
                wall.scanObservations++;
        }
    }

    // Identify candidate room boundary segments.
    std::vector<Wall> boundaryCandidates;

    for (const auto& wall : walls)
    {
        if (isRoomBoundaryCandidate(wall))
            boundaryCandidates.push_back(wall);
    }

    std::cout << "\nCandidate room boundaries:\n";

    for (size_t i = 0; i < boundaryCandidates.size(); ++i)
    {
        const auto& w = boundaryCandidates[i];

        std::cout
            << "Boundary " << i + 1
            << ": ("
            << w.start.x << ", " << w.start.y
            << ") -> ("
            << w.end.x << ", " << w.end.y
            << "), length = " << w.length
            << " m, observations = "
            << w.scanObservations
            << '\n';
    }

    const auto wallGroups = groupWallSegments(walls);
    std::cout << "\nGrouped wall alignments:\n";

    for (std::size_t i = 0; i < wallGroups.size(); ++i)
    {
        const auto& group = wallGroups[i];

        std::cout << "\nGroup " << i + 1
                << ": " << group.segments.size()
                << " segments\n";

        for (const auto& segment : group.segments)
        {
            std::cout
                << "  ("
                << segment.start.x << ", "
                << segment.start.y << ") -> ("
                << segment.end.x << ", "
                << segment.end.y << ")"
                << ", length = " << segment.length
                << ", observations = "
                << segment.scanObservations
                << '\n';
        }
    }

    const auto structuralCandidates =
        findStructuralWallCandidates(wallGroups);

    std::cout << "\nStructural wall candidates:\n";

    for (std::size_t i = 0;
        i < structuralCandidates.size(); ++i)
    {
        const auto& group = structuralCandidates[i];

        double totalLength = 0.0;
        int maxObservations = 0;

        for (const Wall& segment : group.segments)
        {
            totalLength += segment.length;

            maxObservations =
                std::max(maxObservations,
                        segment.scanObservations);
        }

        std::cout << "Candidate " << i + 1
                << ": "
                << group.segments.size()
                << " segments"
                << ", combined length = "
                << totalLength
                << " m"
                << ", observations = "
                << maxObservations
                << '\n';
    }


    std::cout << "\nStructural wall gaps:\n";

    for (std::size_t i = 0;
        i < structuralCandidates.size(); ++i)
    {
        const auto& group = structuralCandidates[i];

        const double ux = std::cos(group.angle);
        const double uy = std::sin(group.angle);

        std::vector<std::pair<double, double>> intervals;

        for (const Wall& segment : group.segments)
        {
            const double p1 =
                ux * segment.start.x +
                uy * segment.start.y;

            const double p2 =
                ux * segment.end.x +
                uy * segment.end.y;

            intervals.push_back({
                std::min(p1, p2),
                std::max(p1, p2)
            });
        }

        std::sort(intervals.begin(), intervals.end());

        std::cout << "\nCandidate " << i + 1 << ":\n";

        for (std::size_t j = 1;
            j < intervals.size(); ++j)
        {
            const double gap =
                intervals[j].first -
                intervals[j - 1].second;

            if (gap > 0.05)
            {
                std::cout << "  Gap: "
                        << gap
                        << " m"
                        << '\n';
            }
        }

        if (intervals.size() == 1)
        {
            std::cout << "  No gaps between segments\n";
        }
    }

    doorways = detectDoorways(structuralCandidates, wallGroups);

    std::cout << "\nDetected doorways:\n";

    for (const Doorway& doorway : doorways)
    {
        std::cout
            << "Doorway: ("
            << doorway.start.x << ", "
            << doorway.start.y << ") -> ("
            << doorway.end.x << ", "
            << doorway.end.y << ")"
            << ", width = " << doorway.width
            << " m\n";
    }


    rooms = detectRooms(structuralCandidates);

    // Put frozen rooms back exactly as they were (keeping the new id).
    for (const Room& frozen : frozenRooms)
    {
        const Coordinate centre = frozen.centre();
        for (Room& room : rooms)
        {
            if (room.contains(centre))
            {
                const int id = room.id;
                room = frozen;
                room.id = id;
                break;
            }
        }
    }

    std::cout << "\nDetected rooms:\n";

    for (const Room& r : rooms)
    {
        std::cout << "Room " << r.id
                  << ": " << r.corners.size() << " corners"
                  << ", area = " << r.metrics.area << " m2"
                  << ", perimeter = " << r.metrics.perimeter << " m"
                  << (r.closed ? ", closed" : ", not closed (some sides not seen)")
                  << '\n';

        for (const Corner& c : r.corners)
            std::cout << "  corner (" << c.x << ", " << c.y << ")\n";
    }

    for (const Doorway& d : doorways)
        std::cout << "Doorway joins room " << d.roomA
                  << " and room " << d.roomB << '\n';

    // Detect corners using all linear features for now.
    corners = detectCorners(walls);

    sortCorners(corners);

    room = calculateRoomSize(corners);

    std::cout << "\nDetected linear features:\n";

    for (size_t i = 0; i < walls.size(); ++i) {

        std::cout
            << "Feature " << i + 1
            << ": length = " << walls[i].length
            << " m, observations = "
            << walls[i].scanObservations
            << std::endl;
    }

    std::cout << "\nRoom measurements:\n";
    std::cout << "Area: " << room.area << " m2\n";
    std::cout << "Perimeter: " << room.perimeter << " m\n";
}

MapMessage Map::getMessage() const {
    MapMessage message;
    message.walls = walls;
    message.coordinates.clear();

    for (const auto& scan : scans) {
        message.coordinates.insert(
            message.coordinates.end(),
            scan.worldPoints.begin(),
            scan.worldPoints.end()
        );
    }
    message.corners = corners;
    message.room = room;
    message.rooms = rooms;
    message.doorways = doorways;
    return message;
}
