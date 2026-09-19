#ifndef TOPOLOGY_MAP_EDITOR__TERRAIN_MAP_HPP_
#define TOPOLOGY_MAP_EDITOR__TERRAIN_MAP_HPP_
#include <cstdint>
#include <string>
#include <vector>
#include <nav_msgs/msg/occupancy_grid.hpp>

namespace topology_map_editor
{
// ROS 行序索引：my * width + mx。数值是语义 ID，不是占据值。
class TerrainMap
{
public:
  enum Type : uint8_t {NONE = 0, SLOPE = 1, TUNNEL = 2};
  bool updateGeometry(const nav_msgs::msg::OccupancyGrid & map);
  bool worldToCell(double x, double y, int & mx, int & my) const;
  bool paint(int mx, int my, int size, uint8_t value);
  bool paintLine(int start_x, int start_y, int end_x, int end_y, int size, uint8_t value);
  void finishEdit();
  bool undo();
  void clear();
  void save(const std::string & yaml_path) const;
  void load(const std::string & yaml_path);
  double yaw() const;
  bool ready_{false};
  nav_msgs::msg::MapMetaData geometry_;
  std::string frame_id_;
  std::vector<uint8_t> terrain_grid_;
private:
  void resetHistory();
  std::vector<uint8_t> pending_edit_;
  std::vector<std::vector<uint8_t>> undo_history_;
};
}  // namespace topology_map_editor
#endif // TOPOLOGY_MAP_EDITOR__TERRAIN_MAP_HPP_
