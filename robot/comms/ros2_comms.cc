#include "ros2_comms.hh"
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <json/json.h>


void Ros2Comms::init(std::string nodeName) {

    // Start ROS 2 without its own Ctrl+C handler, so ours below stays in charge.
    // No args as configured in GUI
    int argc = 0;
    char ** argv = nullptr;

    rclcpp::init(argc, argv, rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    rosNode = rclcpp::Node::make_shared(nodeName);
    rosThread = std::thread([node = rosNode] { rclcpp::spin(node); });
}

void Ros2Comms::shutdown() {
    rclcpp::shutdown();
    rosThread.join();
    rosNode.reset();

    for (auto &service : services) {
        service.reset();
    }

    for (auto &publisher : publishers) {
        publisher.reset();
    }
}

int Ros2Comms::addService(const std::string &serviceName, Handler handler) {
  auto service = rosNode->create_service<diagnostic_msgs::srv::AddDiagnostics>(
      serviceName,
      [handler](
          const std::shared_ptr<diagnostic_msgs::srv::AddDiagnostics::Request> request,
          std::shared_ptr<diagnostic_msgs::srv::AddDiagnostics::Response> response)
      {
          response->success = handler(request->load_namespace,
                                            response->message);
      }
  );
services.push_back(service);
  return static_cast<int>(services.size() - 1);   // index of the one just added
}

void Ros2Comms::publish2DCoordinates(int publisherIndex, const std::vector<Coordinate> &coordinates) {

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = rosNode->now();
  cloud.header.frame_id = "world";

  // Describe the layout (three float fields: x, y, z) and size the buffer.
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(coordinates.size());

  // Iterators step through the x, y and z fields of each point in turn.
  sensor_msgs::PointCloud2Iterator<float> iterX(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iterY(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iterZ(cloud, "z");
  for (const Coordinate &point : coordinates) {
    *iterX = point.x;
    *iterY = point.y;
    *iterZ = 0.0f;
    ++iterX; ++iterY; ++iterZ;
  }

  publish(publisherIndex, cloud);
}
void Ros2Comms::publishMap(int coordinatesIndex, int wallsIndex, int roomIndex,
                           int roomsIndex, const MapMessage &map) {
  publish2DCoordinates(coordinatesIndex, map.coordinates);

  std_msgs::msg::Float64MultiArray wallsMsg;
  for (const Wall &wall : map.walls) {
    wallsMsg.data.push_back(wall.start.x);
    wallsMsg.data.push_back(wall.start.y);
    wallsMsg.data.push_back(wall.end.x);
    wallsMsg.data.push_back(wall.end.y);
  }
  publish(wallsIndex, wallsMsg);

  std_msgs::msg::Float64MultiArray roomMsg;
  roomMsg.data.push_back(map.room.area);
  roomMsg.data.push_back(map.room.perimeter);
  for (const Corner &corner : map.corners) {
    roomMsg.data.push_back(corner.x);
    roomMsg.data.push_back(corner.y);
  }
  publish(roomIndex, roomMsg);

  // Rooms and doorways vary in number and have several fields each, so
  // they go as one JSON string.
  auto point = [](double x, double y) {
    Json::Value p(Json::arrayValue);
    p.append(x);
    p.append(y);
    return p;
  };
  Json::Value rooms(Json::arrayValue);
  for (const Room &room : map.rooms) {
    Json::Value r;
    r["id"] = room.id;
    r["number"] = room.number;   // for people (from 1, kept between updates)
    r["closed"] = room.closed;
    r["area"] = room.metrics.area;
    r["perimeter"] = room.metrics.perimeter;
    r["corners"] = Json::Value(Json::arrayValue);
    for (const Corner &corner : room.corners)
      r["corners"].append(point(corner.x, corner.y));
    rooms.append(r);
  }
  Json::Value doorways(Json::arrayValue);
  for (const Doorway &doorway : map.doorways) {
    Json::Value d;
    d["start"] = point(doorway.start.x, doorway.start.y);
    d["end"] = point(doorway.end.x, doorway.end.y);
    d["width"] = doorway.width;
    d["roomA"] = doorway.roomA;
    d["roomB"] = doorway.roomB;
    // The two rooms' numbers, for people (0 = not a known room).
    auto numberOf = [&](int id) {
      return id >= 0 && id < static_cast<int>(map.rooms.size()) ? map.rooms[id].number : 0;
    };
    d["numberA"] = numberOf(doorway.roomA);
    d["numberB"] = numberOf(doorway.roomB);
    doorways.append(d);
  }
  Json::Value furniture(Json::arrayValue);
  for (const Furniture &piece : map.furniture) {
    Json::Value f;
    f["room"] = piece.room;
    f["roomNumber"] = piece.room >= 0 && piece.room < static_cast<int>(map.rooms.size())
                          ? map.rooms[piece.room].number : 0;
    f["points"] = piece.points;
    f["width"] = piece.width;
    f["depth"] = piece.depth;
    f["corners"] = Json::Value(Json::arrayValue);
    for (const Coordinate &corner : piece.corners)
      f["corners"].append(point(corner.x, corner.y));
    furniture.append(f);
  }
  // Open doors: the leaf from hinge to free edge, and the room it opens into.
  Json::Value doors(Json::arrayValue);
  for (const Door &door : map.doors) {
    Json::Value d;
    d["hinge"] = point(door.hinge.x, door.hinge.y);
    d["end"] = point(door.end.x, door.end.y);
    d["doorway"] = door.doorway;
    d["room"] = door.room;
    d["roomNumber"] = door.room >= 0 && door.room < static_cast<int>(map.rooms.size())
                          ? map.rooms[door.room].number : 0;
    doors.append(d);
  }
  Json::Value all;
  all["doors"] = doors;
  all["rooms"] = rooms;
  all["doorways"] = doorways;
  all["furniture"] = furniture;
  Json::StreamWriterBuilder writer;
  writer["indentation"] = "";   // one line
  std_msgs::msg::String roomsMsg;
  roomsMsg.data = Json::writeString(writer, all);
  publish(roomsIndex, roomsMsg);
}
