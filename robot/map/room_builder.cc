#include "room_builder.hh"
#include "geometry.hh"

#include <algorithm>
#include <deque>
#include <cmath>
#include <iostream>
#include <limits>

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
    room.metrics = Geometry::polygonSize(corners);
    return true;
}

int roomContaining(const std::vector<Room>& rooms, const Coordinate& p)
{
    for (std::size_t i = 0; i < rooms.size(); ++i)
    {
        if (Geometry::insideConvexPolygon(rooms[i].corners, p))
            return static_cast<int>(i);
    }
    return -1;
}

// A lidar point and where the robot was when it saw it, for points not seen
// through a doorway.
struct Sighting
{
    Coordinate point;
    Coordinate from;
};

// A wall between two rooms has a face on each side, about 0.2 m apart, and
// the line a room was built from may be the far face, seen only from the
// room next door. Move such a side in to this room's own face of the wall,
// if enough of it was seen: wall pieces parallel to the side, just inside
// it. A side that was seen from inside this room is its own face already
// and stays (so a sofa back in front of a wall isn't taken for the wall).
void moveToOwnWallFaces(
    const Coordinate& seed,
    std::vector<WallLine> lines,
    const std::vector<Wall>& walls,
    const std::vector<Sighting>& sightings,
    Room& room)
{
    constexpr double MIN_THICKNESS = 0.08;   // metres between the two faces
    constexpr double MAX_THICKNESS = 0.4;    // as measured: two faces placed from two rooms
    constexpr double MIN_FACE_LENGTH = 0.6;  // metres of the near face seen
    constexpr double ON_SIDE = 0.05;         // metres: a point on the side's line
    constexpr int SEEN_FROM_INSIDE = 20;     // points
    const double maxSine = std::sin(5.0 * M_PI / 180.0);   // parallel to within 5 degrees

    const std::size_t n = room.corners.size();
    std::vector<WallGroup> faces;
    faces.reserve(n);   // lines point into it: it mustn't move
    for (std::size_t i = 0; i < n; ++i)
    {
        const Corner& a = room.corners[i];
        const Corner& b = room.corners[(i + 1) % n];
        const double sideLength = std::hypot(b.x - a.x, b.y - a.y);
        if (sideLength < 1e-6)
            continue;
        const double ux = (b.x - a.x) / sideLength, uy = (b.y - a.y) / sideLength;
        double nx = -uy, ny = ux;   // across the side, pointing into the room
        if ((seed.x - a.x) * nx + (seed.y - a.y) * ny < 0.0)
        {
            nx = -nx;
            ny = -ny;
        }

        // Was this side seen from inside the room? Then it's this room's face.
        int seenFromInside = 0;
        for (const Sighting& s : sightings)
        {
            const double px = s.point.x - a.x, py = s.point.y - a.y;
            const double along = px * ux + py * uy;
            if (std::abs(px * nx + py * ny) < ON_SIDE && along > 0.0 && along < sideLength &&
                Geometry::insideConvexPolygon(room.corners, s.from) &&
                ++seenFromInside >= SEEN_FROM_INSIDE)
                break;
        }
        if (seenFromInside >= SEEN_FROM_INSIDE)
            continue;

        WallGroup face;
        double faceLength = 0.0;
        for (const Wall& wall : walls)
        {
            const double wx = wall.end.x - wall.start.x, wy = wall.end.y - wall.start.y;
            const double length = std::hypot(wx, wy);
            if (length < 0.2 || std::abs(ux * wy - uy * wx) / length > maxSine)
                continue;
            const double mx = (wall.start.x + wall.end.x) / 2 - a.x;
            const double my = (wall.start.y + wall.end.y) / 2 - a.y;
            const double inside = mx * nx + my * ny;
            const double along = mx * ux + my * uy;
            if (inside < MIN_THICKNESS || inside > MAX_THICKNESS || along < 0.0 || along > sideLength)
                continue;
            face.segments.push_back(wall);
            faceLength += length;
        }
        if (faceLength >= MIN_FACE_LENGTH)
        {
            face.angle = std::atan2(uy, ux);
            faces.push_back(face);
        }
    }
    if (faces.empty())
        return;
    for (const WallGroup& face : faces)
        lines.push_back(toWallLine(face));
    Room moved;
    if (buildRoomAround(seed, lines, moved))
        room = moved;
}

// The front of furniture standing against a wall (a wardrobe, a worktop)
// looks just like a wall. But from inside the room the lidar can see past
// it: the real wall beside it, or round its ends. So build the room, then
// check each side: if points were seen just beyond that side's line, from
// inside the room and not through a doorway, the line is a furniture front.
// Drop it (if the room still closes without it), add it to furnitureFronts,
// and check again.
bool buildRoomChecked(
    const Coordinate& seed,
    const std::vector<WallLine>& allLines,
    const std::vector<Sighting>& sightings,
    const std::vector<Wall>& walls,
    Room& room,
    std::vector<const WallGroup*>& furnitureFronts,
    std::deque<WallGroup>& extraGroups)
{
    constexpr double ON_LINE = 0.02;          // metres: a corner on the line
    constexpr double MIN_DEPTH = 0.1;         // metres beyond the line (less: noise)
    // A point this close to one of the line's own wall pieces is part of that
    // wall, not seen past it: a long wall's line can be fitted a little in
    // front of part of it, where rooms were mapped a few cm apart.
    constexpr double ON_OWN_WALL = 0.05;
    constexpr double MAX_DEPTH = 2.5;         // a bed is 2 m deep
    constexpr double END_MARGIN = 0.1;        // ignore the ends of each side (corners)
    constexpr int MIN_POINTS_BEYOND = 25;
    constexpr int MAX_ROUNDS = 30;

    std::vector<WallLine> lines = allLines;
    if (!buildRoomAround(seed, lines, room))
        return false;
    std::vector<const WallGroup*> mustKeep;   // dropping these opened the room

    for (int round = 0; round < MAX_ROUNDS; ++round)
    {
        bool changed = false;
        for (std::size_t i = 0; i < lines.size() && !changed; ++i)
        {
            const WallLine& line = lines[i];
            if (std::find(mustKeep.begin(), mustKeep.end(), line.group) != mustKeep.end())
                continue;

            // This line's side of the room, as a range along the line.
            const double ux = line.ny, uy = -line.nx;
            double lo = std::numeric_limits<double>::max();
            double hi = std::numeric_limits<double>::lowest();
            int cornersOnLine = 0;
            for (const Corner& c : room.corners)
            {
                if (std::abs(signedDistance(line, {c.x, c.y})) < ON_LINE)
                {
                    const double along = ux * c.x + uy * c.y;
                    lo = std::min(lo, along);
                    hi = std::max(hi, along);
                    ++cornersOnLine;
                }
            }
            if (cornersOnLine < 2 || hi - lo < 0.05)
                continue;   // not one of the room's sides

            // Did the robot see past it, from inside the room? Keep how far
            // past (signed, as signedDistance) each point was.
            const double seedSide = signedDistance(line, seed);
            std::vector<double> beyond;
            for (const Sighting& s : sightings)
            {
                if (!Geometry::insideConvexPolygon(room.corners, s.from))
                    continue;
                const double d = signedDistance(line, s.point);
                if (d * seedSide >= 0.0 || std::abs(d) < MIN_DEPTH || std::abs(d) > MAX_DEPTH)
                    continue;
                const double along = ux * s.point.x + uy * s.point.y;
                if (along < lo + END_MARGIN || along > hi - END_MARGIN)
                    continue;
                bool onOwnWall = false;
                if (line.group)
                    for (const Wall& piece : line.group->segments)
                        if (Geometry::distanceToSegment(s.point, piece.start, piece.end) < ON_OWN_WALL)
                        {
                            onOwnWall = true;
                            break;
                        }
                if (onOwnWall)
                    continue;
                beyond.push_back(d);
            }
            if (static_cast<int>(beyond.size()) < MIN_POINTS_BEYOND)
                continue;
            std::vector<WallLine> without = lines;
            without.erase(without.begin() + i);
            Room trial;
            if (buildRoomAround(seed, without, trial))
            {
                furnitureFronts.push_back(line.group);
                lines = without;
                room = trial;
                changed = true;
                continue;
            }

            // Nothing else closes the room on that side: the wall behind the
            // furniture has only been seen in short pieces (beside it, round
            // its ends), not enough to be one of the house's wall lines yet.
            // Those pieces are what the robot saw past the front, so put the
            // room's side through them instead: parallel to the front, at
            // the far end of what was seen (most points beyond are on the
            // wall; a few, nearer, on the furniture's ends).
            std::sort(beyond.begin(), beyond.end(),
                      [](double a, double b) { return std::abs(a) < std::abs(b); });
            const double depth = beyond[beyond.size() * 8 / 10];   // signed, 80th percentile by size
            WallGroup& behind = extraGroups.emplace_back();
            behind.angle = line.group->angle;
            Wall piece;
            piece.start = {ux * lo + line.nx * (line.offset + depth), uy * lo + line.ny * (line.offset + depth)};
            piece.end = {ux * hi + line.nx * (line.offset + depth), uy * hi + line.ny * (line.offset + depth)};
            piece.length = hi - lo;
            behind.segments.push_back(piece);
            without.push_back(toWallLine(behind));
            if (buildRoomAround(seed, without, trial))
            {
                furnitureFronts.push_back(line.group);
                lines = without;
                room = trial;
                changed = true;
            }
            else
            {
                mustKeep.push_back(line.group);
            }
        }
        if (!changed)
            break;
    }
    moveToOwnWallFaces(seed, lines, walls, sightings, room);
    return true;
}

}  // namespace

std::vector<Room> RoomBuilder::buildRooms(
    const std::vector<WallGroup>& structuralCandidates,
    const std::vector<Scan>& scans,
    const std::vector<Coordinate>& scanOrigins,
    const std::vector<double>& referenceWeights,
    const std::vector<Wall>& walls,
    std::vector<Doorway>& doorways)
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

    // Every point not seen through a doorway, with where it was seen from
    // (referenceWeights is in the same order as the scans' points).
    std::vector<Sighting> sightings;
    {
        std::size_t index = 0;
        for (std::size_t s = 0; s < scans.size() && s < scanOrigins.size(); ++s)
        {
            for (const Coordinate& point : scans[s].worldPoints)
            {
                bool trusted = index >= referenceWeights.size() || referenceWeights[index] >= 1.0;
                if (trusted)
                    sightings.push_back({point, scanOrigins[s]});
                ++index;
            }
        }
    }

    // Build every room, removing furniture fronts found in any room from all
    // of them (a worktop's front, extended, would otherwise cut through the
    // room next door), until no more are found.
    std::vector<const WallGroup*> furnitureFronts;
    // Walls put in behind furniture (see buildRoomChecked). A deque, so the
    // lines pointing into it stay valid as it grows.
    std::deque<WallGroup> extraGroups;
    auto addRoomAround = [&](const Coordinate& seed) -> int {
        int existing = roomContaining(found, seed);
        if (existing >= 0)
            return existing;
        Room room;
        if (!buildRoomChecked(seed, lines, sightings, walls, room, furnitureFronts, extraGroups))
            return -1;
        room.id = static_cast<int>(found.size());
        found.push_back(room);
        return room.id;
    };

    // Each doorway leads from one room to another: look just past it on
    // both sides, and record which rooms it joins.
    constexpr double STEP_THROUGH = 0.6;   // metres either side of the doorway
    auto buildAllRooms = [&]() {
        found.clear();
        addRoomAround(origin);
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
    };

    constexpr int MAX_PASSES = 4;
    for (int pass = 0; pass < MAX_PASSES; ++pass)
    {
        const std::size_t before = furnitureFronts.size();
        buildAllRooms();
        if (furnitureFronts.size() == before)
            break;
        // Take them out of the house's wall lines, put in any walls found
        // behind them, and build again.
        std::vector<WallLine> walls;
        for (const WallLine& line : lines)
        {
            if (std::find(furnitureFronts.begin(), furnitureFronts.end(), line.group) ==
                furnitureFronts.end())
                walls.push_back(line);
        }
        for (const WallGroup& behind : extraGroups)
        {
            const bool already = std::any_of(walls.begin(), walls.end(),
                [&](const WallLine& line) { return line.group == &behind; });
            if (!already)
                walls.push_back(toWallLine(behind));
        }
        lines = walls;
    }

    for (const WallGroup* front : furnitureFronts)
    {
        const WallLine line = toWallLine(*front);
        std::cout << "Furniture front (not a wall): normal (" << line.nx << ", " << line.ny
                  << "), offset " << line.offset << ", along " << line.minProjection
                  << " .. " << line.maxProjection << '\n';
    }

    // A gap in the front of a piece of furniture isn't a doorway.
    constexpr double ON_FRONT = 0.1;   // metres
    std::vector<Doorway> realDoorways;
    for (const Doorway& doorway : doorways)
    {
        const Coordinate middle{(doorway.start.x + doorway.end.x) * 0.5,
                                (doorway.start.y + doorway.end.y) * 0.5};
        bool onFurniture = false;
        for (const WallGroup* front : furnitureFronts)
        {
            if (std::abs(signedDistance(toWallLine(*front), middle)) < ON_FRONT)
                onFurniture = true;
        }
        if (!onFurniture)
            realDoorways.push_back(doorway);
        else
            std::cout << "Not a doorway (gap in a furniture front): (" << doorway.start.x << ", "
                      << doorway.start.y << ") -> (" << doorway.end.x << ", " << doorway.end.y << ")\n";
    }
    if (realDoorways.size() != doorways.size())
    {
        doorways = realDoorways;
        buildAllRooms();
    }

    return found;
}
