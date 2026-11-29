
#ifndef MAP_MESSAGE_HH
#define MAP_MESSAGE_HH

#include <vector>
#include "coordinate.hh"
#include "wall.hh"
#include "corner.hh"
#include "room_metrics.hh"
#include "room.hh"
#include "doorway.hh"
#include "furniture.hh"
#include "door.hh"

class MapMessage
{
public:
    std::vector<Coordinate> coordinates;
    std::vector<Wall> walls;

    // Legacy single-room representation
    std::vector<Corner> corners;
    RoomMetrics room;

    // Multi-room representation
    std::vector<Room> rooms;
    std::vector<Doorway> doorways;
    std::vector<Furniture> furniture;
    std::vector<Door> doors;
};

#endif
