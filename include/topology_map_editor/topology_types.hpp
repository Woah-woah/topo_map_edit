#ifndef TOPOLOGY_MAP_EDITOR__TOPOLOGY_TYPES_HPP_
#define TOPOLOGY_MAP_EDITOR__TOPOLOGY_TYPES_HPP_

#include <geometry_msgs/msg/point.hpp>
#include <string>
#include <vector>

namespace topology_map_editor
{

struct Region
{
  std::string id;
  std::string name;
  std::vector<geometry_msgs::msg::Point> polygon;
};

struct Connector
{
  std::string id;
  std::string from;
  std::string to;
  std::string mode{"two_way"};
  std::string action{"down"};
  double cost{1.0};
  geometry_msgs::msg::Point portal_start;
  geometry_msgs::msg::Point portal_end;
};

}  // namespace topology_map_editor

#endif  // TOPOLOGY_MAP_EDITOR__TOPOLOGY_TYPES_HPP_
