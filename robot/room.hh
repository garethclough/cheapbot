
#ifndef ROOM_HH
#define ROOM_HH

#include <vector>
#include "wall.hh"
#include "corner.hh"
#include "room_metrics.hh"

class Room
{
public:
    int id = 0;

    std::vector<Wall> walls;
    std::vector<Corner> corners;

    RoomMetrics metrics;

    bool closed = false;
};

#endif