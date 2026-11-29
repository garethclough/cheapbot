#ifndef FURNITURE_HH
#define FURNITURE_HH

#include <vector>
#include "coordinate.hh"

// A piece of furniture (or any other object standing in a room): a group of
// lidar points inside a room that aren't part of its walls, as the box
// around them, lined up with the house's walls.
class Furniture
{
public:
    int room = -1;                     // id of the room it's in
    std::vector<Coordinate> corners;   // 4 corners of the box, metres
    int points = 0;                    // lidar points it was made from
    double width = 0.0;                // box sides, metres
    double depth = 0.0;
};

#endif
