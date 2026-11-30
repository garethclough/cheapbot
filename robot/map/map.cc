#include "map.hh"
#include "door_finder.hh"
#include "doorway_finder.hh"
#include "furniture_finder.hh"
#include "geometry.hh"
#include "room_builder.hh"
#include "scan_matcher.hh"
#include "wall_finder.hh"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <vector>

// The map: every scan the robot has taken, and what's been worked out from
// them (walls, doorways, rooms, furniture). The finding itself is done by
// WallFinder, DoorwayFinder, RoomBuilder, DoorFinder and FurnitureFinder; the maths by
// Geometry. This file adds scans (correcting the robot's pose against the
// map), keeps rooms the robot has left fixed, and runs the steps in update().

ScanMatcher scanMatcher;

void Map::record(const std::string& line) const
{
    if (recordFile.empty())
        return;
    std::ofstream out(recordFile, std::ios::app);
    out << line << '\n';
}

void Map::clear() {
    record("clear");
    scans.clear();
    walls.clear();
    corners.clear();
    rooms.clear();
    doorways.clear();
    scanOrigins.clear();
    lidarOrigins.clear();
    frozenRooms.clear();
    frozenWalls.clear();
    referencePoints.clear();
    referenceWalls.clear();
    referenceWeights.clear();
    furniture.clear();
    doors.clear();
    room = RoomMetrics{};
    hasReference = false;
    wallDirection.reset();
    roomNumbers.clear();
    startRoomNumbered = false;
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

// The direction of the long walls in one scan (see squareToWalls).
std::optional<double> Map::wallDirectionIn(const Scan& scan)
{
    constexpr double MIN_WALL_LENGTH = 1.0;     // metres; ignore short pieces
    constexpr double MIN_TOTAL_LENGTH = 3.0;    // metres of wall needed in all
    constexpr double MIN_AGREEMENT = 0.9;       // 1 = all walls exactly square

    double sumX = 0.0, sumY = 0.0, total = 0.0;
    for (const Wall& wall : WallFinder::findWalls(scan.worldPoints)) {
        if (wall.length < MIN_WALL_LENGTH)
            continue;
        // Multiplying the angle by 4 makes directions 90 degrees apart the
        // same, so walls at right angles add up instead of cancelling out.
        double direction = std::atan2(wall.end.y - wall.start.y,
                                      wall.end.x - wall.start.x);
        sumX += wall.length * std::cos(4.0 * direction);
        sumY += wall.length * std::sin(4.0 * direction);
        total += wall.length;
    }
    if (total < MIN_TOTAL_LENGTH || std::hypot(sumX, sumY) / total < MIN_AGREEMENT)
        return std::nullopt;
    return std::atan2(sumY, sumX) / 4.0;   // -45..45 degrees
}

// Heading check against the house itself. Nearly all walls in a house are
// straight and at right angles to each other, so the long walls in every scan
// should run in the same directions (modulo 90 degrees) as those in the first
// scan. If they're turned a few degrees, the gyro heading has drifted by that
// much: yawFix is the turn that squares the scan up again. Unlike scan
// matching against earlier scans (which drift with the robot), this can't
// build up error over time.
// Returns false (no fix) for the first scan, which sets the direction, and
// when the scan doesn't show enough long walls that agree with each other.
bool Map::squareToWalls(const Scan& scan, double& yawFix)
{
    constexpr double MAX_FIX = 15.0 * M_PI / 180.0;

    const std::optional<double> found = wallDirectionIn(scan);
    if (!found)
        return false;
    const double direction = *found;

    if (!wallDirection) {
        wallDirection = direction;
        return false;
    }
    yawFix = std::remainder(*wallDirection - direction, M_PI / 2.0);
    return std::fabs(yawFix) <= MAX_FIX;
}

PoseCorrection Map::locate(Scan scan, const Pose& scanPose)
{
    PoseCorrection poseCorrection;
    Pose predicted = scanPose;
    double yawFix = 0.0;
    if (squareToWalls(scan, yawFix)) {
        predicted.yaw = Pose::normalizeAngle(scanPose.yaw + yawFix);
        updateScanCoordinates(scan, scanPose, predicted);
        poseCorrection.correctedPose = predicted;
        poseCorrection.success = true;
    }
    constexpr double MIN_MATCHED_FRACTION = 0.6;
    constexpr double MAX_RMS = 0.03;   // metres
    if (hasReference) {
        ScanMatchResult result =
            scanMatcher.match(scan, predicted, referencePoints, referenceWalls,
                              referenceWeights);
        if (result.success && result.matchedFraction >= MIN_MATCHED_FRACTION &&
            result.rmsError < MAX_RMS) {
            poseCorrection.correctedPose = result.pose;
            poseCorrection.success = true;
        }
    }
    if (poseCorrection.success)
        poseCorrection.deltaPose =
            Pose::transformBetween(scanPose, poseCorrection.correctedPose);
    return poseCorrection;
}

// One "scan" line: where it was taken (x y yaw), then each world point.
void Map::recordScan(const Scan& scan, const Pose& pose) const
{
    if (recordFile.empty())
        return;
    std::ostringstream line;
    line.precision(5);
    line << std::fixed << "scan " << pose.position.x << ' ' << pose.position.y << ' ' << pose.yaw
         << ' ' << scan.worldPoints.size();
    for (const Coordinate& p : scan.worldPoints)
        line << ' ' << p.x << ' ' << p.y;
    record(line.str());
}

PoseCorrection Map::addScan(Scan scan, const Pose& scanPose, bool skipMatching) {
    scanOrigins.push_back(scanPose.position);
    lidarOrigins.push_back({scanPose.position.x + LIDAR_OFFSET * std::cos(scanPose.yaw),
                            scanPose.position.y + LIDAR_OFFSET * std::sin(scanPose.yaw)});
    ScanMatchResult result;
    PoseCorrection poseCorrection;

    poseCorrection.success = false;

    if (skipMatching) {
        addReferenceScan(scan);
        scans.push_back(scan);
        recordScan(scan, scanPose);
        return poseCorrection;
    }

    // Square the scan up to the house's walls first, so the scan matcher
    // starts from a good heading.
    Pose predicted = scanPose;
    double yawFix = 0.0;
    bool squared = squareToWalls(scan, yawFix);
    if (squared) {
        predicted.yaw = Pose::normalizeAngle(scanPose.yaw + yawFix);
        updateScanCoordinates(scan, scanPose, predicted);
        std::cout << "Squared to walls: heading fixed by "
                  << yawFix * 180.0 / M_PI << " deg" << std::endl;
        poseCorrection.correctedPose = predicted;
        poseCorrection.deltaPose = Pose::transformBetween(scanPose, predicted);
        poseCorrection.success = true;   // even if the scan match fails below
    }

    if (!hasReference) {
        addReferenceScan(scan);
        scans.push_back(scan);
        recordScan(scan, scanPose);
        hasReference = true;
        return poseCorrection;
    }

    result = scanMatcher.match(scan, predicted, referencePoints, referenceWalls,
                               referenceWeights);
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

    // The robot is standing still for a scan, and the corrections while it
    // drives keep its pose within a few cm: a much bigger correction is a
    // wrong match (among a table's and chairs' legs, say), not a real error.
    constexpr double MAX_CORRECTION = 0.15;   // metres
    if (result.success &&
        std::hypot(result.pose.position.x - scanPose.position.x,
                   result.pose.position.y - scanPose.position.y) > MAX_CORRECTION) {
        std::cout << "Scan match correction too big to trust: ignored" << std::endl;
        result.success = false;
    }

    if (!result.success) {
        // No trustworthy match (mostly new ground, say): keep the scan where
        // dead reckoning put it, so the next scan has something to match
        // against. The gyro keeps that pose good enough for this.
        addReferenceScan(scan);
        scans.push_back(scan);
        recordScan(scan, scanPose);
        return poseCorrection;
    }
    Pose updatedPose = result.pose;   // a new object, separate from scanPose
    updateScanCoordinates(scan, predicted, updatedPose);
    addReferenceScan(scan);
    scans.push_back(scan);
        recordScan(scan, scanPose);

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
    // Trusted fully until update() knows where the doorways are.
    referenceWeights.resize(referencePoints.size(), 1.0);
    refreshReferenceWalls();
}

// The walls scans are matched against, from the fully trusted points only:
// a wall pieced together from glimpses through a doorway is less certain.
void Map::refreshReferenceWalls()
{
    std::vector<Coordinate> trusted;
    for (std::size_t i = 0; i < referencePoints.size(); ++i) {
        if (referenceWeights[i] >= 1.0)
            trusted.push_back(referencePoints[i]);
    }
    referenceWalls = WallFinder::findWalls(trusted);
}

// Mark reference points seen through a doorway (the line from where the
// robot was to the point passes through a doorway) as less trustworthy.
// Called from update(), once the doorways are known; they can change as
// more is seen, so all points are weighed again each time.
void Map::weighReferencePoints()
{
    constexpr double THROUGH_DOORWAY_WEIGHT = 0.2;
    constexpr double DOORWAY_SLACK = 0.25;  // metres added to each end of a doorway
    // A doorway is found on one face of its wall, but the wall is thick: points
    // on the doorway's sides (jambs), or just past the other face, may not be
    // beyond the line found. Anything this close to a doorway counts as seen
    // through it too.
    constexpr double NEAR_DOORWAY = 0.3;    // metres

    referenceWeights.assign(referencePoints.size(), 1.0);
    if (referencePoints.size() != 0 && scans.size() == scanOrigins.size()) {
        std::size_t index = 0;
        for (std::size_t s = 0; s < scans.size(); ++s) {
            for (const Coordinate& point : scans[s].worldPoints) {
                if (index >= referenceWeights.size())
                    break;
                for (const Doorway& d : doorways) {
                    double dx = d.end.x - d.start.x, dy = d.end.y - d.start.y;
                    double length = std::hypot(dx, dy);
                    if (length <= 0.0)
                        continue;
                    dx *= DOORWAY_SLACK / length;
                    dy *= DOORWAY_SLACK / length;
                    Coordinate a{d.start.x - dx, d.start.y - dy};
                    Coordinate b{d.end.x + dx, d.end.y + dy};
                    if (Geometry::segmentsCross(scanOrigins[s], point, a, b) ||
                        Geometry::distanceToSegment(point, a, b) < NEAR_DOORWAY) {
                        referenceWeights[index] = THROUGH_DOORWAY_WEIGHT;
                        break;
                    }
                }
                ++index;
            }
        }
    }
    refreshReferenceWalls();
}

// ------------------------------------------------------------ frozen rooms

namespace {

// How far outside a frozen room a wall piece can be and still belong to it
// (its own wall faces sit right on the edge). Less than an inner wall's
// thickness, so the far face of a shared wall belongs to the next room.
constexpr double FROZEN_MARGIN = 0.15;   // metres


// True if p is inside the room or within `margin` of its outline.
bool insideOrNear(const Room& room, const Coordinate& p, double margin)
{
    if (room.contains(p))
        return true;
    for (std::size_t i = 0; i < room.corners.size(); ++i)
    {
        const Corner& a = room.corners[i];
        const Corner& b = room.corners[(i + 1) % room.corners.size()];
        if (Geometry::distanceToSegment(p, {a.x, a.y}, {b.x, b.y}) < margin)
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
    record("freeze " + std::to_string(p.x) + " " + std::to_string(p.y));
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

// Rebuild the map from all the scans so far: walls, doorways, rooms and
// furniture. Rooms the robot has left stay as they were (see freezeRoomAt).
void Map::update()
{
    walls = findWallsOutsideFrozenRooms();
    countScansThatSeeEachWall();

    const std::vector<WallGroup> wholeWalls = WallFinder::groupIntoWholeWalls(walls);
    std::vector<WallGroup> structuralWalls = WallFinder::structuralWalls(wholeWalls);

    doorways = DoorwayFinder::mergeDuplicates(
        DoorwayFinder::find(structuralWalls, scans, scanOrigins, walls, lidarOrigins));
    weighReferencePoints();   // now that the doorways are known

    rooms = RoomBuilder::buildRooms(structuralWalls, scans, scanOrigins,
                                    referenceWeights, walls, doorways);
    auto robotInARoom = [&] {
        for (const Room& room : rooms)
            for (const Coordinate& origin : scanOrigins)
                if (room.contains(origin))
                    return true;
        return false;
    };
    if (frozenRooms.empty() && !robotInARoom()) {
        // No room round where the robot has been (at most rooms seen through
        // doorways): a new map, started in a room where furniture hides most
        // of a wall (a wardrobe, or a sofa in front of it, say). Its other
        // rooms aren't there to show the wall carries on, so try again
        // letting shorter walls count. Only for the first room: once there
        // are rooms, shorter walls would mostly be furniture fronts.
        constexpr double FIRST_ROOM_MIN_LENGTH = 1.5;
        structuralWalls = WallFinder::structuralWalls(wholeWalls, FIRST_ROOM_MIN_LENGTH);
        doorways = DoorwayFinder::mergeDuplicates(
            DoorwayFinder::find(structuralWalls, scans, scanOrigins, walls, lidarOrigins));
        weighReferencePoints();
        rooms = RoomBuilder::buildRooms(structuralWalls, scans, scanOrigins,
                                        referenceWeights, walls, doorways);
    }
    restoreFrozenRooms();
    keepRoomNumbers();
    doors = DoorFinder::find(doorways, walls, rooms);
    furniture = FurnitureFinder::find(rooms, scans, doorways, doors, wallDirection.value_or(0.0));

    // The older single-room summary: where walls meet, and the area inside.
    corners = WallFinder::findCorners(walls);
    Geometry::sortAroundCentre(corners);
    room = Geometry::polygonSize(corners);

    printDetails(wholeWalls, structuralWalls);
}

// Find the walls in all the points, except in rooms the robot has left:
// those keep the walls they had when it left. Their points aren't searched
// at all, as re-finding their walls would only use up the wall finder's
// budget before it reaches the rooms being explored (the points are still
// kept and shown on the map).
std::vector<Wall> Map::findWallsOutsideFrozenRooms() const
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

    std::vector<Wall> found = WallFinder::findWalls(coordinates);
    if (frozenRooms.empty())
        return found;

    std::vector<Wall> kept;
    for (const Wall& wall : found)
    {
        if (!inFrozenRoom(wall, frozenRooms))
            kept.push_back(wall);
    }
    kept.insert(kept.end(), frozenWalls.begin(), frozenWalls.end());
    return kept;
}

void Map::countScansThatSeeEachWall()
{
    // Count how many individual scans observe each feature. Each scan's own
    // walls are found once here, not once per feature (that made update()
    // slower and slower as scans built up).
    std::vector<std::vector<Wall>> wallsPerScan;
    wallsPerScan.reserve(scans.size());
    for (const auto& scan : scans) {
        std::vector<Coordinate> scanPoints = scan.worldPoints;
        wallsPerScan.push_back(WallFinder::findWalls(scanPoints));
    }

    for (auto& wall : walls) {

        wall.scanObservations = 0;

        for (const auto& scanWalls : wallsPerScan) {

            bool observed = false;

            for (const auto& scanWall : scanWalls) {

                if (WallFinder::sameWall(wall, scanWall)) {
                    observed = true;
                    break;
                }
            }

            if (observed)
                wall.scanObservations++;
        }
    }
}

// Put rooms the robot has left back exactly as they were (keeping the new id).
void Map::restoreFrozenRooms()
{
    constexpr double STEP_THROUGH = 0.6;   // as RoomBuilder: metres either side of a doorway
    for (const Room& frozen : frozenRooms)
    {
        const Coordinate centre = frozen.centre();
        bool restored = false;
        for (Room& room : rooms)
        {
            if (room.contains(centre))
            {
                const int id = room.id;
                room = frozen;
                room.id = id;
                restored = true;
                break;
            }
        }
        if (restored)
            continue;
        // Not built this time at all (it needed walls shorter than normally
        // count, say, as the first room can): put it back as it was, and
        // join it to the doorways that lead into it.
        Room room = frozen;
        room.id = static_cast<int>(rooms.size());
        rooms.push_back(room);
        for (Doorway& doorway : doorways)
        {
            const double dx = doorway.end.x - doorway.start.x;
            const double dy = doorway.end.y - doorway.start.y;
            const double length = std::hypot(dx, dy);
            if (length < 1e-9)
                continue;
            const double nx = -dy / length, ny = dx / length;
            const Coordinate middle{(doorway.start.x + doorway.end.x) * 0.5,
                                    (doorway.start.y + doorway.end.y) * 0.5};
            if (doorway.roomA < 0 &&
                room.contains({middle.x + nx * STEP_THROUGH, middle.y + ny * STEP_THROUGH}))
                doorway.roomA = room.id;
            if (doorway.roomB < 0 &&
                room.contains({middle.x - nx * STEP_THROUGH, middle.y - ny * STEP_THROUGH}))
                doorway.roomB = room.id;
        }
    }
}

// Rooms are rebuilt from scratch on every update, in whatever order they're
// found, so give each one the number it had last time: the number of the
// room whose middle was inside it. New rooms get the next number. The first
// room (where the robot started) is room 1.
void Map::keepRoomNumbers()
{
    // Rooms the robot has scanned from inside are numbered first, so the
    // room it starts in is room 1, then the others in the order it gets to
    // them. (Rooms are only numbered in that order, not moved: their place
    // in `rooms` is what doorways refer to.)
    auto visited = [&](const Room& room) {
        for (const Coordinate& origin : scanOrigins)
            if (room.contains(origin))
                return true;
        return false;
    };
    std::vector<std::size_t> order;
    for (std::size_t i = 0; i < rooms.size(); ++i)
        if (visited(rooms[i]))
            order.push_back(i);
    const bool anyVisited = !order.empty();
    for (std::size_t i = 0; i < rooms.size(); ++i)
        if (!visited(rooms[i]))
            order.push_back(i);
    // When the start room first appears, number everything again from it.
    if (anyVisited && !startRoomNumbered)
    {
        roomNumbers.clear();
        startRoomNumbered = true;
    }

    // First the rooms that contain a numbered room's middle keep that number.
    std::vector<int> used;
    for (std::size_t i : order)
    {
        Room& room = rooms[i];
        room.number = 0;
        for (const auto& [number, middle] : roomNumbers)
        {
            if (room.contains(middle) &&
                std::find(used.begin(), used.end(), number) == used.end())
            {
                room.number = number;
                used.push_back(number);
                break;
            }
        }
    }
    // Then the others: a number whose room isn't there any more (seen at
    // first from one spot, say, and quite different once seen properly), the
    // lowest first; or else a new number.
    for (std::size_t i : order)
    {
        Room& room = rooms[i];
        if (room.number != 0)
            continue;
        for (auto& [number, middle] : roomNumbers)
        {
            if (std::find(used.begin(), used.end(), number) == used.end())
            {
                room.number = number;
                break;
            }
        }
        if (room.number == 0)
        {
            room.number = static_cast<int>(roomNumbers.size()) + 1;
            roomNumbers.push_back({room.number, room.centre()});
        }
        used.push_back(room.number);
    }
    // Follow each room's middle as it's seen better.
    for (const Room& room : rooms)
        for (auto& [number, middle] : roomNumbers)
            if (number == room.number)
                middle = room.centre();
}

// Everything update() found, for the console.
void Map::printDetails(const std::vector<WallGroup>& wholeWalls,
                       const std::vector<WallGroup>& structuralWalls) const
{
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

    std::cout << "\nGrouped wall alignments:\n";

    for (std::size_t i = 0; i < wholeWalls.size(); ++i)
    {
        const auto& group = wholeWalls[i];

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

    std::cout << "\nStructural wall candidates:\n";

    for (std::size_t i = 0;
        i < structuralWalls.size(); ++i)
    {
        const auto& group = structuralWalls[i];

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
        i < structuralWalls.size(); ++i)
    {
        const auto& group = structuralWalls[i];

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
    message.furniture = furniture;
    message.doors = doors;
    return message;
}
