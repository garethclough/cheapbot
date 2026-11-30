#include "door_finder.hh"
#include "geometry.hh"

#include <cmath>
#include <limits>

std::vector<Door> DoorFinder::find(const std::vector<Doorway>& doorways,
                                   const std::vector<Wall>& walls,
                                   const std::vector<Room>& rooms)
{
    // Metres: door leaves are about 0.6 to 1 m, but the piece of one found
    // in the points is often shorter (part of it hidden, or split).
    constexpr double MIN_LEAF = 0.45;
    constexpr double MAX_LEAF = 1.2;
    // The hinge is at a side of the doorway: within HINGE_ALONG of it along
    // the wall, and within HINGE_ACROSS across it. The doorway may have been
    // found on either face of its wall, and the hinge is on the face the
    // door opens to: across allows for the wall's thickness (0.2 m) and the
    // door's lining.
    constexpr double HINGE_ALONG = 0.25;
    constexpr double HINGE_ACROSS = 0.45;
    const double minSine = std::sin(15.0 * M_PI / 180.0);   // not lying along the wall
    constexpr double STANDS_OUT = 0.2;         // free edge this far out from the wall

    std::vector<Door> doors;
    for (std::size_t i = 0; i < doorways.size(); ++i)
    {
        const Doorway& doorway = doorways[i];
        const Coordinate sides[2] = {{doorway.start.x, doorway.start.y},
                                     {doorway.end.x, doorway.end.y}};
        const double dx = sides[1].x - sides[0].x, dy = sides[1].y - sides[0].y;
        const double doorwayLength = std::hypot(dx, dy);
        if (doorwayLength < 1e-6)
            continue;
        const double ux = dx / doorwayLength, uy = dy / doorwayLength;

        Door best;
        constexpr double NONE = std::numeric_limits<double>::max();
        double bestHingeGap = NONE;
        for (const Wall& wall : walls)
        {
            const double wx = wall.end.x - wall.start.x, wy = wall.end.y - wall.start.y;
            const double length = std::hypot(wx, wy);
            if (length < MIN_LEAF || length > MAX_LEAF)
                continue;
            if (std::abs(ux * wy - uy * wx) / length < minSine)
                continue;   // parallel to the wall: wall, not a door standing open
            // Which end is the hinge: the one next to a side of the doorway.
            for (int e = 0; e < 2; ++e)
            {
                const Coordinate hinge = e == 0 ? wall.start : wall.end;
                const Coordinate free = e == 0 ? wall.end : wall.start;
                // How far the free edge stands out from the doorway's line.
                const double out = std::abs(-uy * (free.x - sides[0].x) + ux * (free.y - sides[0].y));
                if (out < STANDS_OUT)
                    continue;
                for (const Coordinate& side : sides)
                {
                    const double along = std::abs(ux * (hinge.x - side.x) + uy * (hinge.y - side.y));
                    const double across = std::abs(-uy * (hinge.x - side.x) + ux * (hinge.y - side.y));
                    if (along > HINGE_ALONG || across > HINGE_ACROSS)
                        continue;
                    const double gap = std::hypot(along, across);
                    if (gap < bestHingeGap)
                    {
                        bestHingeGap = gap;
                        best.hinge = hinge;
                        best.end = free;
                        best.width = length;
                    }
                }
            }
        }
        if (bestHingeGap == NONE)
            continue;   // no door found in this doorway
        best.doorway = static_cast<int>(i);
        const Coordinate middle{(best.hinge.x + best.end.x) / 2, (best.hinge.y + best.end.y) / 2};
        for (const Room& room : rooms)
        {
            if (room.contains(middle))
            {
                best.room = room.id;
                break;
            }
        }
        doors.push_back(best);
    }
    return doors;
}

// True if p is within `margin` metres of an open door's leaf (the line from
// its hinge to its free edge). FurnitureFinder uses it to leave a door's
// points out, so an open door isn't taken for a piece of furniture.
bool DoorFinder::onDoor(const std::vector<Door>& doors, const Coordinate& p, double margin)
{
    for (const Door& door : doors)
    {
        if (Geometry::distanceToSegment(p, door.hinge, door.end) < margin)
            return true;
    }
    return false;
}
