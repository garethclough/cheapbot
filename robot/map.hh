#ifndef MAP_HH
#define MAP_HH

#include "coordinate.hh"
#include <vector>
#include <optional>
#include "map_message.hh"
#include "wall.hh"
#include "corner.hh"
#include "room_metrics.hh"
#include "scan.hh"
#include "pose.hh"
#include "pose_correction.hh"

class Map
{
public:
    void clear();
    PoseCorrection addScan(Scan scan, const Pose& scanPose);
    void addReferenceScan(const Scan& scan);
    MapMessage getMessage() const;
    void update();
private:
    std::vector<Wall> walls;
    std::vector<Corner> corners;
    std::vector<Scan> scans;
    RoomMetrics room;

    // Geometry used for localisation. Not changed by update().
    std::vector<Coordinate> referencePoints;
    std::vector<Wall> referenceWalls;
    std::vector<Corner> referenceCorners;
    bool hasReference = false;

    std::vector<Wall> detectWalls(std::vector<Coordinate> &coordinates);
};

#endif
