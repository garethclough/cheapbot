#include "furniture_finder.hh"
#include "door_finder.hh"
#include "geometry.hh"

#include <algorithm>
#include <cmath>
#include <map>

// Furniture: points inside a room, away from its outline, grouped into
// pieces. Points within GROUP_GAP of each other belong to the same piece;
// each piece becomes the box around its points, lined up with the house's
// walls. Scans from several places in a room see more sides of each piece,
// so the boxes get closer to the real size.
std::vector<Furniture> FurnitureFinder::find(
    const std::vector<Room>& rooms,
    const std::vector<Scan>& scans,
    const std::vector<Doorway>& doorways,
    const std::vector<Door>& doors,
    double wallDirection)
{
    constexpr double DOORWAY_MARGIN = 0.3;   // metres around a doorway
    constexpr double DOOR_MARGIN = 0.12;     // metres round an open door's leaf
    auto nearDoorway = [&](const Coordinate& p) {
        for (const Doorway& d : doorways) {
            if (Geometry::distanceToSegment(p, {d.start.x, d.start.y}, {d.end.x, d.end.y}) <
                DOORWAY_MARGIN)
                return true;
        }
        return false;
    };

    constexpr double WALL_MARGIN = 0.15;   // closer to the outline than this = wall
    constexpr double CELL = 0.15;          // grid cell size for grouping, metres
    constexpr int MIN_POINTS = 5;          // fewer = stray points, not furniture

    // Work in the house's own axes, so the boxes line up with the walls.
    const double turn = wallDirection;
    const double c = std::cos(turn), s = std::sin(turn);

    std::vector<Furniture> found;
    for (const Room& room : rooms) {
        if (room.corners.size() < 3)
            continue;

        // Points well inside this room, in house axes (rotated by -turn).
        // Not ones by a doorway: those are its sides (jambs), not furniture.
        std::vector<Coordinate> inside;
        for (const Scan& scan : scans) {
            for (const Coordinate& p : scan.worldPoints) {
                if (room.contains(p) && room.distanceToOutline(p) > WALL_MARGIN &&
                    !nearDoorway(p) && !DoorFinder::onDoor(doors, p, DOOR_MARGIN))
                    inside.push_back({c * p.x + s * p.y, -s * p.x + c * p.y});
            }
        }

        // Group them: points share a piece if their grid cells touch.
        std::map<std::pair<int, int>, int> cellGroup;   // cell -> group label
        for (const Coordinate& p : inside)
            cellGroup[{(int)std::floor(p.x / CELL), (int)std::floor(p.y / CELL)}] = -1;
        int groups = 0;
        for (auto& [cell, label] : cellGroup) {
            if (label >= 0)
                continue;
            label = groups;
            std::vector<std::pair<int, int>> todo{cell};   // flood fill
            while (!todo.empty()) {
                auto [cx, cy] = todo.back();
                todo.pop_back();
                for (int dx = -1; dx <= 1; ++dx) {
                    for (int dy = -1; dy <= 1; ++dy) {
                        auto next = cellGroup.find({cx + dx, cy + dy});
                        if (next != cellGroup.end() && next->second < 0) {
                            next->second = groups;
                            todo.push_back(next->first);
                        }
                    }
                }
            }
            ++groups;
        }

        // Box around each group.
        struct Box { double minX, minY, maxX, maxY; int count; };
        std::vector<Box> boxes(groups, {1e9, 1e9, -1e9, -1e9, 0});
        for (const Coordinate& p : inside) {
            Box& b = boxes[cellGroup[{(int)std::floor(p.x / CELL), (int)std::floor(p.y / CELL)}]];
            b.minX = std::min(b.minX, p.x); b.maxX = std::max(b.maxX, p.x);
            b.minY = std::min(b.minY, p.y); b.maxY = std::max(b.maxY, p.y);
            b.count++;
        }
        for (const Box& b : boxes) {
            if (b.count < MIN_POINTS)
                continue;
            Furniture piece;
            piece.room = room.id;
            piece.points = b.count;
            piece.width = b.maxX - b.minX;
            piece.depth = b.maxY - b.minY;
            // Corners back in world axes (rotated by +turn).
            for (auto [x, y] : {std::pair{b.minX, b.minY}, {b.maxX, b.minY},
                                {b.maxX, b.maxY}, {b.minX, b.maxY}})
                piece.corners.push_back({c * x - s * y, s * x + c * y});
            found.push_back(piece);
        }
    }
    return found;
}

