#include "doorway_finder.hh"
#include "geometry.hh"

#include <algorithm>
#include <cmath>

namespace {

// A gap in a wall is a doorway if the robot had a clear view of it from
// somewhere it scanned: nothing in the triangle between that spot and the
// gap's two edges. Furniture standing in front of a wall blocks the view
// of the wall's "gap" behind it; a real doorway doesn't, whether or not
// anything is seen beyond it (rays may go out of range).
bool gapInClearView(const Coordinate& gapStart, const Coordinate& gapEnd,
                    double nx, double ny, double wallOffset,
                    const std::vector<Coordinate>& observers,
                    const std::vector<Coordinate>& points)
{
    constexpr double MIN_OBSERVER_DISTANCE = 0.5;  // metres from the wall
    // Ignore the wall's own points, but less than an inner wall's 0.2 m
    // thickness: seen from the room on the other side, the wall's other
    // face must still block the view.
    constexpr double WALL_MARGIN = 0.1;
    constexpr double EDGE_MARGIN = 0.1;            // and the gap's edges
    constexpr int MAX_BLOCKING_POINTS = 3;

    const double gx = gapEnd.x - gapStart.x;
    const double gy = gapEnd.y - gapStart.y;
    const double gapLength = std::hypot(gx, gy);
    if (gapLength < 2 * EDGE_MARGIN)
        return false;
    const double ux = gx / gapLength, uy = gy / gapLength;

    for (const Coordinate& observer : observers)
    {
        const double observerDistance = nx * observer.x + ny * observer.y - wallOffset;
        if (std::fabs(observerDistance) < MIN_OBSERVER_DISTANCE)
            continue;
        // Pull the triangle's base off the wall towards the observer, and in
        // from the gap's edges, so the wall's own points don't count.
        const double towards = observerDistance > 0 ? 1.0 : -1.0;
        const Coordinate a{gapStart.x + ux * EDGE_MARGIN + nx * towards * WALL_MARGIN,
                           gapStart.y + uy * EDGE_MARGIN + ny * towards * WALL_MARGIN};
        const Coordinate b{gapEnd.x - ux * EDGE_MARGIN + nx * towards * WALL_MARGIN,
                           gapEnd.y - uy * EDGE_MARGIN + ny * towards * WALL_MARGIN};
        int blocking = 0;
        for (const Coordinate& p : points)
        {
            if (Geometry::insideTriangle(p, observer, a, b) && ++blocking >= MAX_BLOCKING_POINTS)
                break;
        }
        if (blocking < MAX_BLOCKING_POINTS)
            return true;   // clear view from here
    }
    return false;
}

// An open door in the gap from `from` to `to` (projections along the wall,
// direction u, normal n, wall line at `offset`): a straight piece about a
// door's width, hinged on the wall line within the gap, standing out at an
// angle. If there is one, the doorway is only the part of the gap on the
// far side of the hinge from the door (the door hides the wall it lies
// across): `from` or `to` is moved to the hinge. True if it found one.
bool trimToOpenDoor(double& from, double& to, double ux, double uy, double nx, double ny,
                    double offset, const std::vector<Wall>& walls)
{
    constexpr double MIN_LEAF = 0.45, MAX_LEAF = 1.2;      // metres long (as DoorFinder)
    constexpr double MIN_ANGLE = 15.0 * M_PI / 180.0;      // off the wall's line
    constexpr double HINGE_OFF_LINE = 0.12;                // metres from the line
    constexpr double HINGE_SLACK = 0.15;                   // past the gap's ends
    constexpr double MIN_STAND_OUT = 0.2;                  // free end off the line

    for (const Wall& leaf : walls)
    {
        if (leaf.length < MIN_LEAF || leaf.length > MAX_LEAF)
            continue;
        const double dx = leaf.end.x - leaf.start.x, dy = leaf.end.y - leaf.start.y;
        const double along = std::fabs(dx * ux + dy * uy) / leaf.length;
        if (along > std::cos(MIN_ANGLE))
            continue;   // runs along the wall: a piece of wall, not a door
        for (int e = 0; e < 2; ++e)
        {
            const Coordinate& hinge = e == 0 ? leaf.start : leaf.end;
            const Coordinate& free = e == 0 ? leaf.end : leaf.start;
            const double hingeOff = std::fabs(nx * hinge.x + ny * hinge.y - offset);
            const double freeOff = std::fabs(nx * free.x + ny * free.y - offset);
            const double h = ux * hinge.x + uy * hinge.y;
            const double f = ux * free.x + uy * free.y;
            if (hingeOff > HINGE_OFF_LINE || freeOff < MIN_STAND_OUT ||
                h < from - HINGE_SLACK || h > to + HINGE_SLACK)
                continue;
            if (f < h)
                from = std::max(from, h);   // the door lies over the start end
            else
                to = std::min(to, h);       // over the far end
            return true;
        }
    }
    return false;
}

// A wide gap may be a doorway plus some wall beside it that furniture hid
// (seen between the legs of a table and chairs, say). The opening itself is
// where the robot saw through the wall line to things beyond it: trim the
// gap (from, to: projections along the wall) to where those rays crossed.
// Rays go from where the lidar was for each scan. True if it trimmed.
bool trimToSeeThrough(double& from, double& to, double ux, double uy, double nx, double ny,
                      double offset, const std::vector<Scan>& scans,
                      const std::vector<Coordinate>& scanOrigins, double minWidth)
{
    constexpr double WIDE_GAP = 1.3;        // metres: only gaps wider than this
    constexpr double BEYOND = 0.3;          // the point is this far past the wall line
    constexpr double MARGIN = 0.05;         // either side of the crossings
    constexpr std::size_t MIN_CROSSINGS = 10;

    if (to - from <= WIDE_GAP)
        return false;
    std::vector<double> crossings;
    const std::size_t count = std::min(scans.size(), scanOrigins.size());
    for (std::size_t i = 0; i < count; ++i)
    {
        const Coordinate& o = scanOrigins[i];
        const double so = nx * o.x + ny * o.y - offset;
        for (const Coordinate& p : scans[i].worldPoints)
        {
            const double sp = nx * p.x + ny * p.y - offset;
            if (so * sp >= 0.0 || std::fabs(sp) < BEYOND)
                continue;   // doesn't cross the wall line, or not far past it
            const double t = so / (so - sp);
            const double along = ux * (o.x + t * (p.x - o.x)) + uy * (o.y + t * (p.y - o.y));
            if (along >= from - MARGIN && along <= to + MARGIN)
                crossings.push_back(along);
        }
    }
    if (crossings.size() < MIN_CROSSINGS)
        return false;
    const auto [low, high] = std::minmax_element(crossings.begin(), crossings.end());
    const double newFrom = std::max(from, *low - MARGIN);
    const double newTo = std::min(to, *high + MARGIN);
    if (newTo - newFrom < minWidth || (newFrom <= from && newTo >= to))
        return false;
    from = newFrom;
    to = newTo;
    return true;
}

// A gap with a wall right behind it isn't a doorway: it's a second copy of
// the wall, a few cm off (from a scan placed slightly wrong), with the real
// wall seen just behind it. Through a real doorway there's the next room (or
// nothing in range), not a wall. True if points within BEHIND of the line,
// on either side, cover most of the gap's middle.
bool wallRightBehind(double from, double to, double ux, double uy, double nx, double ny,
                     double offset, const std::vector<Coordinate>& points)
{
    constexpr double NEAR = 0.03;      // metres: closer is the gap's own line
    constexpr double BEHIND = 0.35;    // less than a room, more than a wall's thickness
    constexpr double EDGE = 0.15;      // leave out the gap's ends (jambs)
    constexpr double BIN = 0.1;        // metres along the gap
    constexpr double COVERED = 0.6;    // fraction of the bins with points

    const double start = from + EDGE, end = to - EDGE;
    if (end - start < 2 * BIN)
        return false;
    const int bins = static_cast<int>((end - start) / BIN);
    std::vector<bool> hit(bins, false);
    for (const Coordinate& p : points)
    {
        const double across = std::fabs(nx * p.x + ny * p.y - offset);
        if (across < NEAR || across > BEHIND)
            continue;
        const double along = ux * p.x + uy * p.y;
        if (along < start || along >= end)
            continue;
        const int b = std::min(bins - 1, static_cast<int>((along - start) / BIN));
        hit[b] = true;
    }
    const auto covered = std::count(hit.begin(), hit.end(), true);
    return covered >= COVERED * bins;
}

}  // namespace

std::vector<Doorway> DoorwayFinder::find(
    const std::vector<WallGroup>& structuralCandidates,
    const std::vector<Scan>& scans,
    const std::vector<Coordinate>& scanOrigins,
    const std::vector<Wall>& walls,
    const std::vector<Coordinate>& lidarOrigins)
{
    // 0.8 m: the robot is 0.25 m wide, so it still has room either side
    // (world3's doorways are 0.95 m between their frames). Gaps behind
    // furniture are still rejected, because no wall can be seen through them.
    constexpr double MIN_DOORWAY_WIDTH = 0.8;
    constexpr double MAX_DOORWAY_WIDTH = 2.6;
    constexpr double MAX_VERTICAL_ANGLE = 10.0 * M_PI / 180.0;

    std::vector<Doorway> detectedDoorways;

    const std::vector<WallGroup>& groups = structuralCandidates;

    // Examine each wall group as a possible doorway-bearing wall.
    for (size_t groupIndex = 0; groupIndex < groups.size(); ++groupIndex)
    {
        const WallGroup& candidateGroup = groups[groupIndex];

        // Only consider walls running north-south or east-west.
        const double fromVertical =
            std::fabs(candidateGroup.angle - M_PI / 2.0);
        const double fromHorizontal =
            std::min(candidateGroup.angle, M_PI - candidateGroup.angle);
        if (fromVertical > MAX_VERTICAL_ANGLE &&
            fromHorizontal > MAX_VERTICAL_ANGLE)
        {
            continue;
        }

        const double angle = candidateGroup.angle;

        // Direction along the wall.
        const double ux = std::cos(angle);
        const double uy = std::sin(angle);

        // Normal perpendicular to the wall.
        const double nx = -uy;
        const double ny = ux;

        // Calculate the candidate wall's average offset.
        double candidateOffset = 0.0;

        for (const Wall& wall : candidateGroup.segments)
        {
            const double midX =
                (wall.start.x + wall.end.x) / 2.0;

            const double midY =
                (wall.start.y + wall.end.y) / 2.0;

            candidateOffset += nx * midX + ny * midY;
        }

        candidateOffset /=
            static_cast<double>(candidateGroup.segments.size());

        // Project each segment onto the wall direction.
        struct ProjectionInterval
        {
            double minProjection;
            double maxProjection;
        };

        std::vector<ProjectionInterval> intervals;

        for (const Wall& wall : candidateGroup.segments)
        {
            const double p1 =
                ux * wall.start.x + uy * wall.start.y;

            const double p2 =
                ux * wall.end.x + uy * wall.end.y;

            intervals.push_back({
                std::min(p1, p2),
                std::max(p1, p2)
            });
        }

        if (intervals.size() < 2)
            continue;

        // Sort the wall segments along the wall.
        std::sort(
            intervals.begin(),
            intervals.end(),
            [](const ProjectionInterval& a,
               const ProjectionInterval& b)
            {
                return a.minProjection < b.minProjection;
            });

        // Examine the gaps between consecutive wall segments.
        for (size_t i = 0; i + 1 < intervals.size(); ++i)
        {
            const ProjectionInterval& previous = intervals[i];
            const ProjectionInterval& next = intervals[i + 1];

            double from = previous.maxProjection, to = next.minProjection;
            if (trimToOpenDoor(from, to, ux, uy, nx, ny, candidateOffset, walls) &&
                to - from < MIN_DOORWAY_WIDTH)
            {
                // What's left beside the door is too narrow: look at the
                // whole gap after all.
                from = previous.maxProjection;
                to = next.minProjection;
            }
            double doorwayWidth = to - from;

            // Ignore gaps that are too small or too large.
            if (doorwayWidth < MIN_DOORWAY_WIDTH ||
                doorwayWidth > MAX_DOORWAY_WIDTH)
            {
                continue;
            }

            // The gap is a doorway if the robot had a clear view of it from
            // somewhere it scanned: nothing between that spot and the gap.
            // Anything (or nothing, if the rays went out of range) may be
            // seen beyond it. Furniture in front of a wall blocks the view of
            // the wall's "gap" behind it.
            std::vector<Coordinate> allPoints;
            for (const Scan& scan : scans)
                allPoints.insert(allPoints.end(),
                                 scan.worldPoints.begin(),
                                 scan.worldPoints.end());
            Coordinate gapStart{
                ux * from + nx * candidateOffset,
                uy * from + ny * candidateOffset};
            Coordinate gapEnd{
                ux * to + nx * candidateOffset,
                uy * to + ny * candidateOffset};
            if (!gapInClearView(gapStart, gapEnd, nx, ny, candidateOffset,
                                scanOrigins, allPoints))
                continue;
            if (wallRightBehind(from, to, ux, uy, nx, ny, candidateOffset, allPoints))
                continue;

            // A doorway: if it's wide, only the part the robot saw through.
            if (trimToSeeThrough(from, to, ux, uy, nx, ny, candidateOffset, scans,
                                 lidarOrigins.empty() ? scanOrigins : lidarOrigins,
                                 MIN_DOORWAY_WIDTH))
            {
                gapStart = {ux * from + nx * candidateOffset, uy * from + ny * candidateOffset};
                gapEnd = {ux * to + nx * candidateOffset, uy * to + ny * candidateOffset};
                doorwayWidth = to - from;
            }

            // Convert the opening's projected endpoints back
            // into map coordinates.
            Doorway doorway;
            doorway.start.x = gapStart.x;
            doorway.start.y = gapStart.y;
            doorway.end.x = gapEnd.x;
            doorway.end.y = gapEnd.y;

            doorway.width = doorwayWidth;

            // Room IDs remain -1 until room detection is implemented.
            detectedDoorways.push_back(doorway);
        }
    }

    return detectedDoorways;
}

// ------------------------------------------------------- duplicate doorways

// The same doorway is often found more than once: from both faces of its
// wall, and with different widths when part of the wall beside it was hidden
// from one side. Two doorways are the same if they run the same way and
// their middles are close (allowing for the wall's thickness). Of each set,
// keep the narrowest: a wider version includes wall that was hidden.
std::vector<Doorway> DoorwayFinder::mergeDuplicates(const std::vector<Doorway>& doorways)
{
    constexpr double MAX_ANGLE = 10.0 * M_PI / 180.0;
    constexpr double MAX_ALONG = 0.8;    // metres between middles along the wall
    constexpr double MAX_ACROSS = 0.6;   // metres across it (thickest wall 0.5 m)

    std::vector<Doorway> sorted = doorways;
    std::sort(sorted.begin(), sorted.end(),
              [](const Doorway& a, const Doorway& b) { return a.width < b.width; });

    std::vector<Doorway> merged;
    for (const Doorway& door : sorted)
    {
        const double dx = door.end.x - door.start.x;
        const double dy = door.end.y - door.start.y;
        const double length = std::hypot(dx, dy);
        if (length < 1e-9)
            continue;
        const double ux = dx / length, uy = dy / length;
        const double mx = (door.start.x + door.end.x) / 2;
        const double my = (door.start.y + door.end.y) / 2;

        bool duplicate = false;
        for (const Doorway& kept : merged)
        {
            const double kx = kept.end.x - kept.start.x;
            const double ky = kept.end.y - kept.start.y;
            const double keptLength = std::hypot(kx, ky);
            // Angle between the two, ignoring which way round each runs.
            const double cosine = std::fabs(ux * kx + uy * ky) / keptLength;
            if (cosine < std::cos(MAX_ANGLE))
                continue;
            const double ox = (kept.start.x + kept.end.x) / 2 - mx;
            const double oy = (kept.start.y + kept.end.y) / 2 - my;
            const double along = std::fabs(ox * ux + oy * uy);
            const double across = std::fabs(-ox * uy + oy * ux);
            if (along <= MAX_ALONG && across <= MAX_ACROSS)
            {
                duplicate = true;   // a narrower copy is already kept
                break;
            }
        }
        if (!duplicate)
            merged.push_back(door);
    }
    return merged;
}
