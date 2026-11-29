#ifndef WALL_FINDER_HH
#define WALL_FINDER_HH

#include <vector>
#include "coordinate.hh"
#include "corner.hh"
#include "wall.hh"
#include "wall_group.hh"

// Finding walls in lidar points, and putting the pieces together into whole
// walls.
class WallFinder
{
public:
    // The straight walls in the points, as segments (one line can give
    // several segments, split where there's a gap such as a doorway).
    static std::vector<Wall> findWalls(const std::vector<Coordinate>& points);

    // True if two segments are the same piece of wall (same line, overlapping).
    static bool sameWall(const Wall& a, const Wall& b);

    // Collect segments that lie on the same line (the pieces of one wall
    // either side of a doorway or of furniture in front of it).
    static std::vector<WallGroup> groupIntoWholeWalls(const std::vector<Wall>& walls);

    // The whole walls that are the house's structure: running north-south or
    // east-west, long enough, and seen in more than one scan (or very long).
    // minLength: the shortest whole wall that counts (metres).
    static constexpr double STRUCTURAL_MIN_LENGTH = 2.0;
    static std::vector<WallGroup> structuralWalls(const std::vector<WallGroup>& groups,
                                                  double minLength = STRUCTURAL_MIN_LENGTH);

    // Where walls meet (corners within `tolerance` of both walls' ends).
    static std::vector<Corner> findCorners(const std::vector<Wall>& walls, double tolerance = 0.20);
};

#endif
