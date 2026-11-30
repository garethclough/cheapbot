#include "route_planner.hh"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>

#include "geometry.hh"
#include "map_message.hh"
#include "robot_context.hh"
#include "room.hh"

// ---------------------------------------------------------- clear paths
// What's in the way when planning where to drive: every point mapped so
// far, and anything the robot has had to stop for (Robot::obstaclePoints).
struct Clearance {
  // A straight leg is clear if nothing is within ROUTE of it: the lane
  // nextRoomLoop checks while driving (half the robot's width, wheels
  // included, plus 7 cm: 0.245 m), plus some room for steering. Points within
  // NEAR_START of where a leg starts are ignored, as the robot may already be
  // close to something (it can still drive away).
  static constexpr double ROUTE = 0.3;
  static constexpr double NEAR_START = 0.35;
  // Room round a waypoint to turn on the spot (front corners reach 0.41 m)
  // and keep nextRoomLoop's MIN_GAP to anything ahead (front at 0.375 m).
  static constexpr double TURN_SPOT = 0.55;
  // Room round a place to stop and scan.
  static constexpr double SPOT = 0.6;

  std::vector<Coordinate> obstacles;

  Clearance(const MapMessage &mapMessage, const std::vector<Coordinate> &stoppedFor)
      : obstacles(mapMessage.coordinates) {
    obstacles.insert(obstacles.end(), stoppedFor.begin(), stoppedFor.end());
  }

  static double distance(const Coordinate &a, const Coordinate &b) {
    return std::hypot(a.x - b.x, a.y - b.y);
  }

  bool legClear(const Coordinate &a, const Coordinate &b) const {
    for (const Coordinate &p : obstacles) {
      if (distance(p, a) < NEAR_START)
        continue;
      if (Geometry::distanceToSegment(p, a, b) < ROUTE)
        return false;
    }
    return true;
  }

  bool clearWithin(const Coordinate &c, double radius) const {
    for (const Coordinate &p : obstacles)
      if (distance(p, c) < radius)
        return false;
    return true;
  }

  // From a to b: straight if that's clear, or round whatever's in the way
  // via one stop off to the side. Any stop goes in `via`.
  bool pathBetween(const Coordinate &a, const Coordinate &b, std::vector<Coordinate> &via) const {
    via.clear();
    if (legClear(a, b))
      return true;
    const double length = distance(a, b);
    if (length < 1e-6)
      return false;
    const double nx = -(b.y - a.y) / length, ny = (b.x - a.x) / length;
    for (double side : {0.6, -0.6, 1.0, -1.0, 1.5, -1.5}) {
      for (double t : {0.5, 0.3, 0.7}) {
        const Coordinate p{a.x + (b.x - a.x) * t + nx * side, a.y + (b.y - a.y) * t + ny * side};
        if (clearWithin(p, TURN_SPOT) && legClear(a, p) && legClear(p, b)) {
          via = {p};
          return true;
        }
      }
    }
    return false;
  }
};

// The room containing p, or failing that the one whose outline is nearest,
// if it's within `near` metres (in a doorway, say). nullptr if none.
static const Room *roomAt(const std::vector<Room> &rooms, const Coordinate &p, double near = 0.5)
{
  for (const Room &room : rooms)
    if (room.contains(p))
      return &room;
  const Room *best = nullptr;
  for (const Room &room : rooms) {
    const double d = room.distanceToOutline(p);
    if (d < near) {
      near = d;
      best = &room;
    }
  }
  return best;
}

// ------------------------------------------------------------------ next room
//
// Plan the shortest route to somewhere not visited yet, through as many
// rooms as needed. Destinations are:
//   - a room not visited yet (go to its middle), or
//   - a doorway into a room that hasn't been measured yet (only seen through
//     the doorway): go a little way past it.
// A measured room counts as visited if a scan was taken from inside it; an
// unmeasured one if a scan was taken near the point past its doorway.
//
// Routes go from doorway to doorway in straight lines (rooms are convex, so
// a straight line between two points in a room stays inside it). Each
// doorway on the way gets two waypoints, one in front of it and one past it,
// so the robot lines up with the doorway and its whole body gets through.
// Call with dataMutex held.
bool RoutePlanner::planNextRoom(Trip &trip, std::string &message)
{
  // The robot's centre is 0.75 m behind its front and 0.25 m in front of
  // its back, so 1.2 m either side of the doorway keeps the whole body clear.
  constexpr double DOORWAY_CLEARANCE = 1.2;
  constexpr double UNEXPLORED_DEPTH = DOORWAY_CLEARANCE + 1.0;  // metres past the doorway
  constexpr double EXPLORED_RADIUS = 2.0;   // a scan this close = explored
  constexpr double SIDE_CHECK = 0.6;        // metres off a doorway to test sides

  MapMessage mapMessage = robot.map.getMessage();
  const std::vector<Room> &rooms = mapMessage.rooms;
  const std::vector<Doorway> &doorways = mapMessage.doorways;
  if (rooms.empty()) {
    message = "No rooms mapped yet: run a room scan first";
    return false;
  }

  const Pose &pose = robot.currentPose();
  const Coordinate start = pose.position;
  int currentRoom = -1;
  for (const Room &room : rooms) {
    if (room.contains(start)) {
      currentRoom = room.id;
      break;
    }
  }
  if (currentRoom < 0) {
    // Not quite inside any room (in a doorway, say, after backing up): use
    // the one it's nearest, if it's close.
    constexpr double NEAR_ROOM = 0.5;
    double nearest = NEAR_ROOM;
    for (const Room &room : rooms) {
      const double d = room.distanceToOutline(start);
      if (d < nearest) {
        nearest = d;
        currentRoom = room.id;
      }
    }
  }
  if (currentRoom < 0) {
    message = "The robot isn't inside a mapped room";
    return false;
  }

  auto validRoom = [&](int id) { return id >= 0 && id < static_cast<int>(rooms.size()); };
  auto distance = [](const Coordinate &a, const Coordinate &b) {
    return std::hypot(a.x - b.x, a.y - b.y);
  };
  auto middleOf = [](const Doorway &d) {
    return Coordinate{(d.start.x + d.end.x) / 2, (d.start.y + d.end.y) / 2};
  };
  // Unit vector across doorway d pointing out of room `from`.
  auto outOf = [&](const Doorway &d, int from) {
    const double dx = d.end.x - d.start.x, dy = d.end.y - d.start.y;
    const double length = std::hypot(dx, dy);
    Coordinate n{-dy / length, dx / length};
    const Coordinate m = middleOf(d);
    if (rooms[from].contains({m.x + n.x * SIDE_CHECK, m.y + n.y * SIDE_CHECK})) {
      n.x = -n.x;
      n.y = -n.y;
    }
    return n;
  };
  auto visited = [&](int roomId) {
    for (const Coordinate &origin : robot.map.getScanOrigins())
      if (rooms[roomId].contains(origin))
        return true;
    return false;
  };

  // ---- What's in the way (see Clearance).
  constexpr double SPOT_CLEARANCE = Clearance::SPOT;
  constexpr double TURN_SPOT = Clearance::TURN_SPOT;
  const Clearance clearance(mapMessage, robot.obstaclePoints);
  auto legClear = [&](const Coordinate &a, const Coordinate &b) {
    return clearance.legClear(a, b);
  };
  auto clearWithin = [&](const Coordinate &c, double radius) {
    return clearance.clearWithin(c, radius);
  };
  auto pathBetween = [&](const Coordinate &a, const Coordinate &b, std::vector<Coordinate> &via) {
    return clearance.pathBetween(a, b, via);
  };
  // The waypoints in front of and past doorway d, leaving room `from`:
  // normally DOORWAY_CLEARANCE either side, nearer if something is there.
  // Both need room to turn on the spot, and a clear line through the doorway.
  auto chooseCrossing = [&](const Doorway &d, int from, Coordinate &approach, Coordinate &through) {
    const Coordinate m = middleOf(d), n = outOf(d, from);
    for (double before : {DOORWAY_CLEARANCE, 0.9, 0.7}) {
      for (double after : {DOORWAY_CLEARANCE, 0.9, 0.7}) {
        approach = {m.x - n.x * before, m.y - n.y * before};
        through = {m.x + n.x * after, m.y + n.y * after};
        if (clearWithin(approach, TURN_SPOT) && clearWithin(through, TURN_SPOT) &&
            legClear(approach, through))
          return true;
      }
    }
    return false;
  };
  // Can the robot get from `at` through doorway d out of room `from`? Where
  // it ends up is put in `through`.
  auto crossingClear = [&](const Doorway &d, int from, const Coordinate &at, Coordinate &through) {
    Coordinate approach;
    std::vector<Coordinate> via;
    return chooseCrossing(d, from, approach, through) && pathBetween(at, approach, via);
  };
  // A clear place to stop in a room, reachable from `at`: its middle, or
  // failing that somewhere near it.
  auto clearSpotIn = [&](const Room &room, const Coordinate &at, Coordinate &spot) {
    const Coordinate c = room.centre();
    std::vector<Coordinate> via;
    for (const auto &[dx, dy] : std::vector<std::pair<double, double>>{
             {0, 0}, {0.7, 0}, {-0.7, 0}, {0, 0.7}, {0, -0.7},
             {0.7, 0.7}, {-0.7, 0.7}, {0.7, -0.7}, {-0.7, -0.7}}) {
      const Coordinate candidate{c.x + dx, c.y + dy};
      if (room.contains(candidate) && clearWithin(candidate, SPOT_CLEARANCE) &&
          pathBetween(at, candidate, via)) {
        spot = candidate;
        return true;
      }
    }
    return false;
  };

  // ---- Shortest distances (Dijkstra). A node is "just through doorway i,
  // into room r", positioned at the doorway's middle. The robot starts in
  // currentRoom at `start`.
  struct Node { int doorway; int room; };
  std::vector<Node> nodes;
  for (std::size_t i = 0; i < doorways.size(); ++i) {
    const Doorway &d = doorways[i];
    if (validRoom(d.roomA) && validRoom(d.roomB)) {
      nodes.push_back({static_cast<int>(i), d.roomB});   // crossing A -> B
      nodes.push_back({static_cast<int>(i), d.roomA});   // crossing B -> A
    }
  }
  const double INF = std::numeric_limits<double>::max();
  std::vector<double> cost(nodes.size(), INF);
  std::vector<int> previous(nodes.size(), -1);   // -1 = came from the start
  std::vector<bool> done(nodes.size(), false);

  auto otherSide = [&](const Doorway &d, int room) {
    return d.roomA == room ? d.roomB : d.roomA;
  };
  // From the start: any doorway out of the current room it can get through.
  for (std::size_t k = 0; k < nodes.size(); ++k) {
    const Doorway &d = doorways[nodes[k].doorway];
    Coordinate through;
    if (otherSide(d, nodes[k].room) == currentRoom && crossingClear(d, currentRoom, start, through))
      cost[k] = distance(start, middleOf(d));
  }
  for (;;) {
    int best = -1;
    for (std::size_t k = 0; k < nodes.size(); ++k)
      if (!done[k] && cost[k] < INF && (best < 0 || cost[k] < cost[best]))
        best = static_cast<int>(k);
    if (best < 0)
      break;
    done[best] = true;
    const Doorway &bestDoorway = doorways[nodes[best].doorway];
    const Coordinate here = middleOf(bestDoorway);
    // Where the robot actually is after this crossing.
    Coordinate past, approach;
    chooseCrossing(bestDoorway, otherSide(bestDoorway, nodes[best].room), approach, past);
    for (std::size_t k = 0; k < nodes.size(); ++k) {
      if (done[k] || nodes[k].doorway == nodes[best].doorway)
        continue;
      const Doorway &d = doorways[nodes[k].doorway];
      // Doorway k leads out of the room we're now in, and the way is clear?
      Coordinate through;
      if (otherSide(d, nodes[k].room) != nodes[best].room ||
          !crossingClear(d, nodes[best].room, past, through))
        continue;
      const double c = cost[best] + distance(here, middleOf(d));
      if (c < cost[k]) {
        cost[k] = c;
        previous[k] = best;
      }
    }
  }

  // ---- Destinations, each reached from the start or from a node.
  // `via` is the node the robot is at before the final leg (-1 = start).
  double bestTotal = INF;
  int bestVia = -1;
  int bestExitDoorway = -1;     // >= 0: final leg crosses into an unmeasured room
  int bestRoom = -1;            // the room being headed for (-1 = unmeasured)
  Coordinate bestTarget{0.0, 0.0};

  // `from` is where distances are measured from (a doorway's middle), `at`
  // where the robot really is (past the doorway), for checking the way.
  bool somewhereBlocked = false;   // a destination left out because the way is blocked
  auto consider = [&](int via, int inRoom, const Coordinate &from, const Coordinate &at,
                      double soFar) {
    // A room not visited yet: its middle, or a clear spot near it. (The
    // room the robot is in counts too, if it hasn't been scanned: it may
    // have had to stop and re-plan just after getting in.)
    Coordinate target;
    const bool wanted = (via >= 0 || inRoom == currentRoom) && !visited(inRoom);
    const bool reachable = wanted && clearSpotIn(rooms[inRoom], at, target);
    somewhereBlocked = somewhereBlocked || (wanted && !reachable);
    if (reachable) {
      const double total = soFar + distance(from, target);
      if (total < bestTotal) {
        bestTotal = total;
        bestVia = via;
        bestExitDoorway = -1;
        bestRoom = inRoom;
        bestTarget = target;
      }
    }
    // Doorways out of this room into unmeasured rooms.
    for (std::size_t i = 0; i < doorways.size(); ++i) {
      const Doorway &d = doorways[i];
      if (!(d.roomA == inRoom && !validRoom(d.roomB)) &&
          !(d.roomB == inRoom && !validRoom(d.roomA)))
        continue;
      const Coordinate m = middleOf(d);
      const Coordinate n = outOf(d, inRoom);
      const Coordinate nominal{m.x + n.x * UNEXPLORED_DEPTH, m.y + n.y * UNEXPLORED_DEPTH};
      bool explored = false;
      for (const Coordinate &origin : robot.map.getScanOrigins())
        if (distance(origin, nominal) < EXPLORED_RADIUS)
          explored = true;
      if (explored)
        continue;
      // Where to stop and scan: the usual distance past the doorway, or, if
      // something is there (seen through the doorway), nearer or off to one
      // side, as long as it's clear and the way there is too.
      Coordinate through;
      std::vector<Coordinate> stops;
      bool found = false;
      Coordinate target = nominal;
      if (crossingClear(d, inRoom, at, through)) {
        for (double depth : {UNEXPLORED_DEPTH, UNEXPLORED_DEPTH - 0.4, UNEXPLORED_DEPTH - 0.7}) {
          for (double side : {0.0, 0.7, -0.7}) {
            const Coordinate c{m.x + n.x * depth - n.y * side, m.y + n.y * depth + n.x * side};
            if (clearWithin(c, SPOT_CLEARANCE) && pathBetween(through, c, stops)) {
              target = c;
              found = true;
              break;
            }
          }
          if (found)
            break;
        }
      }
      if (!found) {
        somewhereBlocked = true;
        continue;
      }
      const double total = soFar + distance(from, m) + distance(m, target);
      if (total < bestTotal) {
        bestTotal = total;
        bestVia = via;
        bestExitDoorway = static_cast<int>(i);
        bestRoom = -1;
        bestTarget = target;
      }
    }
  };
  consider(-1, currentRoom, start, start, 0.0);
  // A room not visited yet that no clear way leads to at all.
  for (std::size_t k = 0; k < nodes.size(); ++k)
    if (cost[k] == INF && !visited(nodes[k].room))
      somewhereBlocked = true;
  for (std::size_t k = 0; k < nodes.size(); ++k) {
    if (cost[k] < INF) {
      const Doorway &d = doorways[nodes[k].doorway];
      Coordinate approach, through;
      chooseCrossing(d, otherSide(d, nodes[k].room), approach, through);
      consider(static_cast<int>(k), nodes[k].room, middleOf(d), through, cost[k]);
    }
  }

  if (bestTotal == INF) {
    message = somewhereBlocked ? "No rooms left that the robot can get to"
                               : "No rooms left to visit";
    return false;
  }

  // ---- Waypoints: for each doorway crossed (in order), a point in front
  // of it and a point past it; then the destination.
  std::vector<std::pair<int, int>> crossings;   // (doorway, room it leads from)
  for (int k = bestVia; k >= 0; k = previous[k]) {
    const Doorway &d = doorways[nodes[k].doorway];
    crossings.insert(crossings.begin(), {nodes[k].doorway, otherSide(d, nodes[k].room)});
  }
  if (bestExitDoorway >= 0) {
    const int from = bestVia >= 0 ? nodes[bestVia].room : currentRoom;
    crossings.push_back({bestExitDoorway, from});
  }

  trip.waypoints.clear();
  trip.scanBefore.clear();
  std::string route = "Room " + std::to_string(rooms[currentRoom].number);
  Coordinate at = start;
  std::vector<Coordinate> via;
  auto addStops = [&](const std::vector<Coordinate> &stops) {
    for (const Coordinate &stop : stops) {
      trip.waypoints.push_back(stop);
      trip.scanBefore.push_back(false);
    }
  };
  for (const auto &[doorwayIndex, fromRoom] : crossings) {
    const Doorway &d = doorways[doorwayIndex];
    Coordinate approach, through;
    chooseCrossing(d, fromRoom, approach, through);
    pathBetween(at, approach, via);
    addStops(via);                                  // round anything in the way
    trip.waypoints.push_back(approach);
    trip.scanBefore.push_back(false);
    trip.waypoints.push_back(through);
    trip.scanBefore.push_back(true);   // scan before crossing
    at = through;
    const int into = otherSide(d, fromRoom);
    route += validRoom(into) ? " -> " + roomLabel(rooms[into].number) : std::string(" -> unexplored room");
  }
  pathBetween(at, bestTarget, via);
  addStops(via);
  trip.waypoints.push_back(bestTarget);
  trip.scanBefore.push_back(false);
  trip.current = 0;
  trip.legScanned = false;
  trip.targetRoomNumber = validRoom(bestRoom) ? rooms[bestRoom].number : -1;
  trip.viewpoint = false;
  trip.middle = false;

  char length[32];
  std::snprintf(length, sizeof length, "%.1f", bestTotal);
  message = "Route: " + route + " (" + length + " m, " +
            std::to_string(crossings.size()) + " doorway" +
            (crossings.size() == 1 ? "" : "s") + ")";
  return true;
}

// ------------------------------------------------------- spots in a room
// A place to stop and scan from in `room`: well away from its walls, with
// room to turn on the spot.
static constexpr double SPOT_WALL_CLEARANCE = 0.7;   // metres from the room outline
static bool goodSpot(const Room &room, const Clearance &clearance, const Coordinate &c)
{
  return room.contains(c) && room.distanceToOutline(c) >= SPOT_WALL_CLEARANCE &&
         clearance.clearWithin(c, Clearance::SPOT);
}

// Something stands in the middle of the room (a table, a plant...)?
static constexpr double MIDDLE_CHECK = 0.6;   // metres round the room's centre
static bool somethingInTheMiddle(const Room &room, const Clearance &clearance)
{
  return !clearance.clearWithin(room.centre(), MIDDLE_CHECK);
}

// Set up `trip` as a drive within the room to `spot`, round anything in the
// way. False (and `trip` as it was) if there's no clear way there.
static bool tripWithinRoom(Trip &trip, const Clearance &clearance, const Coordinate &here, const Coordinate &spot,
                    int roomNumber, bool middle)
{
  std::vector<Coordinate> via;
  if (!clearance.pathBetween(here, spot, via))
    return false;
  trip.waypoints = via;
  trip.waypoints.push_back(spot);
  trip.scanBefore.assign(trip.waypoints.size(), false);
  trip.current = 0;
  trip.legScanned = false;
  trip.targetRoomNumber = roomNumber;
  trip.viewpoint = true;
  trip.middle = middle;
  return true;
}

// Explore house, before the map starts: the trip to the middle of the room
// the robot is in, or as near it as is clear and reachable. Spots are tried
// on rings round the middle, 10 cm apart, nearest ring first; on each ring,
// the spot nearest the robot. False (and nothing to do) if the robot is
// there already or no spot will do.
bool RoutePlanner::planMiddleTrip(Trip &trip, std::optional<Coordinate> &roomMiddle,
                                  std::string &message)
{
  constexpr double STEP = 0.1;
  constexpr double MAX_RADIUS = 2.5;
  constexpr double ALREADY_THERE = 0.2;

  MapMessage mapMessage = robot.map.getMessage();
  const Coordinate here = robot.currentPose().position;
  const Room *room = roomAt(mapMessage.rooms, here);
  if (!room) {
    message = "the robot isn't inside a mapped room";
    return false;
  }
  const Clearance clearance(mapMessage, robot.obstaclePoints);
  const Coordinate centre = room->centre();
  roomMiddle = centre;
  for (double radius = 0.0; radius <= MAX_RADIUS; radius += STEP) {
    const int count = radius < STEP / 2 ? 1 : static_cast<int>(std::ceil(2 * M_PI * radius / STEP));
    std::vector<Coordinate> ring;
    for (int i = 0; i < count; ++i) {
      const double a = 2 * M_PI * i / count;
      const Coordinate c{centre.x + radius * std::cos(a), centre.y + radius * std::sin(a)};
      if (goodSpot(*room, clearance, c))
        ring.push_back(c);
    }
    std::sort(ring.begin(), ring.end(), [&](const Coordinate &a, const Coordinate &b) {
      return Clearance::distance(a, here) < Clearance::distance(b, here);
    });
    for (const Coordinate &spot : ring) {
      if (Clearance::distance(spot, here) < ALREADY_THERE) {
        message = "it's already in the middle of the room";
        return false;
      }
      if (!tripWithinRoom(trip, clearance, here, spot, room->number, true))
        continue;
      char text[160];
      std::snprintf(text, sizeof text,
                    "going to the middle of the room%s: (%.1f, %.1f), %.1f m away",
                    radius < STEP / 2 ? "" : " (as near as is clear)", spot.x, spot.y,
                    Clearance::distance(spot, here));
      message = text;
      return true;
    }
  }
  message = "no clear spot near the middle of the room";
  return false;
}

// Explore house: work out the other spots to scan the current room from
// (spots), and say what they are.
//  - Something in the middle of the room: spots all the way round it, a
//    quarter turn apart round the room's centre, starting from where the
//    robot is, each as near the middle as is clear.
//  - Otherwise one spot, as far across the room from here as is clear
//    (tried from the far side towards the middle, then halfway to each
//    corner).
std::string RoutePlanner::planViewpoints(std::deque<Coordinate> &spots, int &roomNumber,
                                         const std::optional<Coordinate> &firstRoomMiddle)
{
  constexpr double MIN_MOVE = 1.2;   // nearer than this to a scan isn't worth it
  spots.clear();
  MapMessage mapMessage = robot.map.getMessage();
  const Coordinate here = robot.currentPose().position;
  const Clearance clearance(mapMessage, robot.obstaclePoints);
  const Room *room = roomAt(mapMessage.rooms, here);
  // Spots a quarter turn apart round `centre`, from `from` metres out, each
  // as near the centre as is clear. Starts a quarter turn on from where the
  // robot is, or (aroundHere) right next to it.
  auto spotsRound = [&](const Coordinate &centre, double from, bool aroundHere,
                        const std::function<bool(const Coordinate &)> &good) {
    constexpr int SIDES = 4;
    constexpr double TO = 3.0, STEP = 0.1;   // metres from the centre
    constexpr double SAME_SPOT = 0.6;
    const double start = aroundHere ? 0.0 : std::atan2(here.y - centre.y, here.x - centre.x);
    for (int k = aroundHere ? 0 : 1; k < SIDES; ++k) {
      const double a = start + k * 2 * M_PI / SIDES;
      for (double d = from; d <= TO; d += STEP) {
        const Coordinate c{centre.x + d * std::cos(a), centre.y + d * std::sin(a)};
        if (good(c)) {
          if (Clearance::distance(c, here) >= SAME_SPOT)
            spots.push_back(c);
          break;
        }
      }
    }
  };
  auto clearSpot = [&](const Coordinate &c) { return clearance.clearWithin(c, Clearance::SPOT); };
  auto count = [&] {
    return std::to_string(spots.size()) + " more spot" +
           (spots.size() == 1 ? "" : "s");
  };

  if (!room) {
    // No room made out yet. In the first room, the spots round its middle
    // as the first look found it; otherwise spots round the robot.
    roomNumber = 1;
    if (firstRoomMiddle) {
      spotsRound(*firstRoomMiddle, 0.5, false, clearSpot);
      return "the room isn't clear from here yet: scanning it from " + count() +
             " round its middle";
    }
    spotsRound(here, 1.0, true, clearSpot);
    return "no room made out from here yet: scanning from " + count() + " round about";
  }

  roomNumber = room->number;
  const Coordinate centre = room->centre();
  const std::string label = roomLabel(room->number);
  auto good = [&](const Coordinate &c) { return goodSpot(*room, clearance, c); };

  if (somethingInTheMiddle(*room, clearance)) {
    spotsRound(centre, 0.5, false, good);
    return "something in the middle of " + label + ": scanning it from " + count() +
           " round it";
  }

  std::vector<Coordinate> candidates;
  for (double t : {1.0, 0.75, 0.5, 0.25, 0.0})
    candidates.push_back({centre.x + t * (centre.x - here.x), centre.y + t * (centre.y - here.y)});
  for (const Corner &corner : room->corners)
    candidates.push_back({(centre.x + corner.x) / 2, (centre.y + corner.y) / 2});
  for (const Coordinate &spot : candidates) {
    if (Clearance::distance(spot, here) >= MIN_MOVE && good(spot)) {
      spots.push_back(spot);
      return "scanning " + label + " from one more spot, across the room";
    }
  }
  return "no clear spot far enough away to scan " + label + " from again";
}

bool RoutePlanner::tripToSpot(Trip &trip, const Coordinate &spot, int roomNumber)
{
  const Clearance clearance(robot.map.getMessage(), robot.obstaclePoints);
  return tripWithinRoom(trip, clearance, robot.currentPose().position, spot, roomNumber, false);
}
