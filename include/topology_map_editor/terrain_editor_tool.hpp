#ifndef TOPOLOGY_MAP_EDITOR__TERRAIN_EDITOR_TOOL_HPP_
#define TOPOLOGY_MAP_EDITOR__TERRAIN_EDITOR_TOOL_HPP_

#include <QPointer>
#include <QTimer>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/tool.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "topology_map_editor/terrain_map.hpp"

namespace topology_map_editor
{
class TerrainEditorTool : public rviz_common::Tool
{
  Q_OBJECT
public:
  TerrainEditorTool();
  ~TerrainEditorTool() override;
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override;
  const TerrainMap & terrain() const {return terrain_;}
  void setTerrainType(int value);
  void setBrushSize(int size);
  bool openTerrain(const QString & path);
  bool saveTerrain(const QString & path);
  void clearTerrain();
  void undo();
  int brushSize() const {return brush_size_;}
  bool isActive() const {return active_;}

Q_SIGNALS:
  void terrainChanged();
  void statusText(QString text);
  void brushSizeChanged(int size);

private:
  bool eventFilter(QObject * watched, QEvent * event) override;
  void refreshOverlay();
  void publishLinePreview(int start_x, int start_y, int end_x, int end_y);
  void clearLinePreview();
  void cancelLineDrawing();
  TerrainMap terrain_;
  uint8_t terrain_type_{1};
  int brush_size_{3};
  bool drawing_{false};
  bool active_{false};
  bool line_mode_{false};
  bool line_preview_visible_{false};
  int previous_x_{0};
  int previous_y_{0};
  int line_start_x_{0};
  int line_start_y_{0};
  QTimer * spin_timer_{nullptr};
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};
extern QPointer<TerrainEditorTool> g_terrain_editor_tool;

}  // namespace topology_map_editor

#endif // TOPOLOGY_MAP_EDITOR__TERRAIN_EDITOR_TOOL_HPP_
