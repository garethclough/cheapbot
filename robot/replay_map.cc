// Replay a map recording (made by running robot with ROBOT_RECORD_MAP=file)
// through the map-building code, without Gazebo or ROS, and print the final
// rooms, doorways, furniture and points as JSON. For working on room and
// furniture detection quickly:
//     replay_map recording.txt > result.json
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <cstdlib>
#include "map.hh"

int main(int argc, char **argv)
{
    if (argc < 2) {
        std::cerr << "usage: replay_map recording.txt > result.json\n";
        return 1;
    }
    std::ifstream in(argv[1]);
    if (!in) {
        std::cerr << "can't open " << argv[1] << "\n";
        return 1;
    }
    std::streambuf *coutBuffer = std::cout.rdbuf();
    std::ostringstream discard;
    // The map code prints a lot: hide it, unless REPLAY_LOG is set, in which
    // case it goes to stderr.
    const bool showLog = std::getenv("REPLAY_LOG") != nullptr;
    std::cout.rdbuf(showLog ? std::cerr.rdbuf() : discard.rdbuf());

    Map map;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream fields(line);
        std::string kind;
        fields >> kind;
        if (kind == "clear") {
            map.clear();
        } else if (kind == "freeze") {
            Coordinate p{};
            fields >> p.x >> p.y;
            map.freezeRoomAt(p);
        } else if (kind == "scan") {
            Pose pose;
            std::size_t count = 0;
            fields >> pose.position.x >> pose.position.y >> pose.yaw >> count;
            Scan scan;
            for (std::size_t i = 0; i < count; ++i) {
                Coordinate p{};
                fields >> p.x >> p.y;
                scan.worldPoints.push_back(p);
            }
            map.addScan(scan, pose, true);   // points are already where the robot put them
            map.update();
        }
        discard.str("");
    }
    std::cout.rdbuf(coutBuffer);

    MapMessage m = map.getMessage();
    auto xy = [](double x, double y) { return "[" + std::to_string(x) + "," + std::to_string(y) + "]"; };
    std::cout << "{\"rooms\":[";
    for (std::size_t i = 0; i < m.rooms.size(); ++i) {
        const Room &r = m.rooms[i];
        std::cout << (i ? "," : "") << "{\"id\":" << r.id << ",\"closed\":" << (r.closed ? "true" : "false")
                  << ",\"corners\":[";
        for (std::size_t j = 0; j < r.corners.size(); ++j)
            std::cout << (j ? "," : "") << xy(r.corners[j].x, r.corners[j].y);
        std::cout << "]}";
    }
    std::cout << "],\"doorways\":[";
    for (std::size_t i = 0; i < m.doorways.size(); ++i) {
        const Doorway &d = m.doorways[i];
        std::cout << (i ? "," : "") << "{\"start\":" << xy(d.start.x, d.start.y) << ",\"end\":" << xy(d.end.x, d.end.y)
                  << ",\"width\":" << d.width << ",\"roomA\":" << d.roomA << ",\"roomB\":" << d.roomB << "}";
    }
    std::cout << "],\"furniture\":[";
    for (std::size_t i = 0; i < m.furniture.size(); ++i) {
        const Furniture &f = m.furniture[i];
        std::cout << (i ? "," : "") << "{\"room\":" << f.room << ",\"points\":" << f.points
                  << ",\"width\":" << f.width << ",\"depth\":" << f.depth << ",\"corners\":[";
        for (std::size_t j = 0; j < f.corners.size(); ++j)
            std::cout << (j ? "," : "") << xy(f.corners[j].x, f.corners[j].y);
        std::cout << "]}";
    }
    std::cout << "],\"doors\":[";
    for (std::size_t i = 0; i < m.doors.size(); ++i) {
        const Door &d = m.doors[i];
        std::cout << (i ? "," : "") << "{\"hinge\":" << xy(d.hinge.x, d.hinge.y) << ",\"end\":" << xy(d.end.x, d.end.y)
                  << ",\"doorway\":" << d.doorway << ",\"room\":" << d.room << "}";
    }
    std::cout << "],\"points\":[";
    for (std::size_t i = 0; i < m.coordinates.size(); ++i)
        std::cout << (i ? "," : "") << xy(m.coordinates[i].x, m.coordinates[i].y);
    std::cout << "]}\n";
    return 0;
}
