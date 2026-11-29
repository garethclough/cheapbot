#ifndef MAP_HH
#define MAP_HH

#include "coordinate.hh"
#include <vector>
#include <optional>
#include <string>
#include "map_message.hh"
#include "wall.hh"
#include "wall_group.hh"
#include "corner.hh"
#include "room_metrics.hh"
#include "scan.hh"
#include "pose.hh"
#include "pose_correction.hh"
#include "furniture.hh"
#include "door.hh"

class Map
{
public:
    void clear();
    PoseCorrection addScan(Scan scan, const Pose& scanPose, bool skipMatching);
    // How far (radians) to turn the scan so its long walls line up with the
    // house's walls. False if it can't tell. See map.cc.
    bool squareToWalls(const Scan& scan, double& yawFix);
    // The direction (-45..45 degrees, in radians) of the long walls in one
    // scan, if it shows enough of them at right angles to each other.
    static std::optional<double> wallDirectionIn(const Scan& scan);
    // Where the robot really was when `scan` was taken, if the scan can tell:
    // squared to the walls, then matched (walls and points) against the map
    // so far. Unlike addScan, the map is left unchanged; for scans taken on
    // the move. Stricter than addScan about the position: the scan must
    // mostly overlap the map, since a scan of new ground (e.g. looking into
    // the next room from its doorway) can match the wrong surfaces.
    PoseCorrection locate(Scan scan, const Pose& scanPose);
    void addReferenceScan(const Scan& scan);
    MapMessage getMessage() const;
    void update();
    // Fix the room containing p as it is now (outline and walls), so later
    // scans from other rooms can't change it. Call when the robot leaves.
    void freezeRoomAt(const Coordinate &p);
    // Where the robot was when each scan was taken.
    const std::vector<Coordinate>& getScanOrigins() const { return scanOrigins; }
    const std::vector<Scan>& getScans() const { return scans; }
    // The direction of the house's walls (radians, any of the four right
    // angles), once a scan has shown it; see squareToWalls.
    std::optional<double> getWallDirection() const { return wallDirection; }
    // Record everything that builds the map (each scan as stored, room
    // freezes, clears) to a text file, so a run can be replayed offline
    // (tools/replay_map). Empty = don't record.
    void setRecordFile(const std::string& path) { recordFile = path; }
private:
    std::vector<Wall> walls;
    std::vector<Corner> corners;
    std::vector<Scan> scans;
    // Where the robot was when each scan was taken; the first one seeds
    // the first room.
    std::vector<Coordinate> scanOrigins;
    // Where the lidar itself was for each scan (it's ahead of the robot's
    // centre, see LIDAR_OFFSET): where its rays start.
    std::vector<Coordinate> lidarOrigins;
    // The lidar's distance ahead of the robot's centre (robot.sdf; robot.cc's
    // LIDAR_OFFSET_X).
    static constexpr double LIDAR_OFFSET = 0.325;
    std::vector<Room> rooms;
    std::vector<Doorway> doorways;
    std::vector<Furniture> furniture;
    std::vector<Door> doors;
    // Rooms the robot has left, and their wall pieces, kept exactly as
    // they were when it left (see freezeRoomAt).
    std::vector<Room> frozenRooms;
    std::vector<Wall> frozenWalls;
    RoomMetrics room;

    // Geometry used for localisation. Not changed by update().
    std::vector<Coordinate> referencePoints;
    std::vector<Wall> referenceWalls;
    // Trust in each reference point (same order as referencePoints): 1 for
    // points seen from inside their own room, less for points seen through
    // a doorway into the next room, which are further away and only seen
    // in a narrow strip. See weighReferencePoints.
    std::vector<double> referenceWeights;
    std::string recordFile;
    void record(const std::string& line) const;
    void recordScan(const Scan& scan, const Pose& pose) const;
    void weighReferencePoints();
    void refreshReferenceWalls();
    std::vector<Corner> referenceCorners;
    bool hasReference = false;
    // Direction of the house's walls (radians, -45..45 degrees, i.e. modulo
    // 90 degrees), measured in the first scan. Later scans are turned to
    // match it; see squareToWalls.
    std::optional<double> wallDirection;

    // The steps of update(); see map.cc.
    std::vector<Wall> findWallsOutsideFrozenRooms() const;
    void countScansThatSeeEachWall();
    void restoreFrozenRooms();
    void keepRoomNumbers();
    // Each room number given out so far, and where that room's middle was
    // last seen (see keepRoomNumbers).
    std::vector<std::pair<int, Coordinate>> roomNumbers;
    // The room the robot started in has been numbered (it's room 1). Until
    // then, rooms seen through doorways only have numbers for now.
    bool startRoomNumbered = false;
    void printDetails(const std::vector<WallGroup>& wholeWalls,
                      const std::vector<WallGroup>& structuralWalls) const;
};

#endif
