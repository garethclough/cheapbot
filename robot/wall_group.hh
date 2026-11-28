#ifndef WALL_GROUP_HH
#define WALL_GROUP_HH

#include <vector>
#include "wall.hh"

// Wall segments that lie on the same line (same angle and offset), e.g. the
// pieces of one wall either side of a doorway or of furniture in front of it.
struct WallGroup
{
    std::vector<Wall> segments;

    double angle = 0.0;
    double offset = 0.0;
};

#endif
