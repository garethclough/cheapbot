#include "map.hh"
#include "coordinate.hh"
#include "wall.hh"
#include "corner.hh"
#include "room_metrics.hh"
#include "scan.hh"
#include "pose.hh"
#include "scan_matcher.hh"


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
    int maxWalls = 20;
    double maxGapBetweenWallPoints = 0.30; // metres
};

Config config;

void Map::clear() {
    scans.clear();
    scans.clear();
    walls.clear();
    corners.clear();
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

PoseCorrection Map::addScan(Scan scan, const Pose& scanPose) {
    ScanMatchResult result;
    PoseCorrection poseCorrection;

    poseCorrection.success = false;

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


void Map::update() {
    std::vector<Coordinate> coordinates;
    for (const auto& scan : scans) {
        coordinates.insert(
            coordinates.end(),
            scan.worldPoints.begin(),
            scan.worldPoints.end()
        );
    }

    walls = detectWalls(coordinates);

    // Detect corners
    corners = detectCorners(walls);

    // Sort corners around the room
    sortCorners(corners);

    // Calculate room dimensions
    room = calculateRoomSize(corners);

    // Display results
    std::cout << "\nDetected corners:\n";

    for (size_t i = 0; i < corners.size(); ++i) {
        std::cout << "Corner " << i + 1
                << ": "
                << corners[i].x << ", "
                << corners[i].y << "\n";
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
    return message;
}
