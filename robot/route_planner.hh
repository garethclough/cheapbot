#ifndef ROUTE_PLANNER_HH
#define ROUTE_PLANNER_HH

#include <cstddef>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "coordinate.hh"

class Robot;

// A route to drive: each waypoint in turn, then scan (or, for the trip to
// the middle of the first room, line up with the walls).
struct Trip {
  std::vector<Coordinate> waypoints;
  // Per waypoint: stop and take a scan before driving on to it. Set for the
  // waypoint just past each doorway, so the robot scans from just before the
  // doorway, facing it, to fix its position before it crosses.
  std::vector<bool> scanBefore;
  bool legScanned = false;   // that scan has been taken for the current waypoint
  std::size_t current = 0;
  int targetRoomNumber = -1;   // for messages: its number (from 1), -1 if not known yet
  // A trip to another spot in the same room (explore house), not a new room.
  bool viewpoint = false;
  // The trip to the middle of the first room, before the map starts: line
  // up with the walls on arrival instead of scanning.
  bool middle = false;
};

// Where to drive and scan from next, worked out from the map: routes from
// room to room through the doorways, the middle of the first room, and the
// spots to scan a room from. Each plan keeps clear of everything mapped and
// of anything the robot has had to stop for (Robot::obstaclePoints).
// Call with robot.cc's dataMutex held.
class RoutePlanner
{
public:
    explicit RoutePlanner(Robot &robot) : robot(robot) {}

    // The shortest route to somewhere not visited yet: a room not scanned
    // from inside, or a doorway into a room only seen through it. Fills in
    // `trip` and `message` ("Route: Room 1 -> room 2 (...)"); false, with
    // the reason in `message`, if there's nowhere left to go.
    bool planNextRoom(Trip &trip, std::string &message);

    // Explore house, before the map starts: a trip to the middle of the room
    // the robot is in, or as near it as is clear. `roomMiddle` is set to the
    // room's middle whenever the room is known, even if there's no trip.
    bool planMiddleTrip(Trip &trip, std::optional<Coordinate> &roomMiddle, std::string &message);

    // The other spots to scan the current room from, into `spots`, with the
    // room's number; returns what they are, for the log. Pass the first
    // room's middle (from planMiddleTrip) only while in the first room.
    std::string planViewpoints(std::deque<Coordinate> &spots, int &roomNumber,
                               const std::optional<Coordinate> &firstRoomMiddle);

    // A trip within the room to `spot`, round anything in the way. False if
    // there's no clear way there.
    bool tripToSpot(Trip &trip, const Coordinate &spot, int roomNumber);

private:
    Robot &robot;
};

#endif
