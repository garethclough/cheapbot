#include "door_finder.hh"
#include "geometry.hh"

#include <cmath>
#include <limits>

std::vector<Door> DoorFinder::find(const std::vector<Doorway>& doorways,
                                   const std::vector<Wall>& walls,
                                   const std::vector<Room>& rooms)
{
    constexpr double MIN_LEAF = 0.55;          // metres: door leaves are about 0.6 to 1 m
    constexpr double MAX_LEAF = 1.2;
    constexpr double HINGE_RANGE = 0.35;       // hinge this near a side of the doorway
                                               // (allowing for the wall's thickness)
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
        double bestHingeGap = HINGE_RANGE;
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
                    const double gap = std::hypot(hinge.x - side.x, hinge.y - side.y);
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
        if (bestHingeGap >= HINGE_RANGE)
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

bool DoorFinder::onDoor(const std::vector<Door>& doors, const Coordinate& p, double margin)
{
    for (const Door& door : doors)
    {
        if (Geometry::distanceToSegment(p, door.hinge, door.end) < margin)
            return true;
    }
    return false;
}
