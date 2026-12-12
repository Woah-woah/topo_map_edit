#ifndef TOPOLOGY_MAP_EDITOR__TOPOLOGY_EDITOR_TOOL_HPP_
#define TOPOLOGY_MAP_EDITOR__TOPOLOGY_EDITOR_TOOL_HPP_

#include <memory>
#include <utility>
#include <string>
#include <thread>
#include <vector>

#include <QObject>
#include <QColor>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_rendering/viewport_projection_finder.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>

#include "topology_map_editor/topology_types.hpp"

namespace topology_map_editor
{

class TopologyEditorTool : public rviz_common::Tool
{
  Q_OBJECT
public:
  enum class EditMode
  {
    Select,
    DrawRegion,
    DrawConnector
  };

  TopologyEditorTool();
  ~TopologyEditorTool() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override;

  void setMode(EditMode mode);
  EditMode mode() const { return mode_; }

  void undo();
  void cancelCurrent();
  void finishRegion();
  void clearAll();

  const std::vector<Region> & regions() const { return regions_; }
  const std::vector<Connector> & connectors() const { return connectors_; }
  void setTopology(const std::vector<Region> & regions, const std::vector<Connector> & connectors);

  void addRegion(const Region & region);
  void addConnector(const Connector & connector);
  void deleteLast();
  void deleteSelected();
  int processKeyEvent(QKeyEvent * event, rviz_common::RenderPanel * panel) override;
  std::string nextConnectorId() const;
  void refreshMarkers();
  std::string regionIdAtPoint(const geometry_msgs::msg::Point & p) const;

Q_SIGNALS:
  void topologyChanged();
  void toolReady();
  void connectorPortalDrawn(geometry_msgs::msg::Point start, geometry_msgs::msg::Point end);
  void statusText(QString text);

private:
  enum class ActionType { Region, Connector, Delete };
  struct Action
  {
    explicit Action(ActionType kind) : type(kind) {}
    ActionType type;
    int region_index{-1};
    Region region;
    std::vector<std::pair<size_t, Connector>> connectors;
  };
  enum class DragTarget { None, RegionVertex, ConnectorEndpoint };

  bool getMousePoint(rviz_common::ViewportMouseEvent & event, geometry_msgs::msg::Point & out) const;
  std::string nextRegionId() const;

  geometry_msgs::msg::Point centroid(const std::vector<geometry_msgs::msg::Point> & points) const;
  bool pointInPolygon(const std::vector<geometry_msgs::msg::Point> & polygon, const geometry_msgs::msg::Point & p) const;
  int nearestRegionIndex(const geometry_msgs::msg::Point & p) const;
  int nearestConnectorIndex(const geometry_msgs::msg::Point & p) const;
  int nearestRegionVertexIndex(int region_index, const geometry_msgs::msg::Point & p, double max_distance) const;
  int nearestConnectorEndpointIndex(int connector_index, const geometry_msgs::msg::Point & p, double max_distance) const;
  double distanceToSegment(
    const geometry_msgs::msg::Point & p,
    const geometry_msgs::msg::Point & a,
    const geometry_msgs::msg::Point & b) const;
  double distance2D(
    const geometry_msgs::msg::Point & a,
    const geometry_msgs::msg::Point & b) const;
  geometry_msgs::msg::Point projectPointToSegment(
    const geometry_msgs::msg::Point & p,
    const geometry_msgs::msg::Point & a,
    const geometry_msgs::msg::Point & b,
    double * t_out = nullptr) const;
  geometry_msgs::msg::Point applySnap(
    const geometry_msgs::msg::Point & raw,
    std::string * snap_type = nullptr) const;
  void clearVertexSelection();
  bool beginVertexDrag(const geometry_msgs::msg::Point & p);
  void updateDraggedVertex(const geometry_msgs::msg::Point & p);
  QString selectedTargetDescription() const;

  visualization_msgs::msg::Marker makeBaseMarker(const std::string & ns, int id, int type) const;
  void appendRegionMarkers(visualization_msgs::msg::MarkerArray & array, const Region & region, int & id) const;
  void appendConnectorMarkers(visualization_msgs::msg::MarkerArray & array, const Connector & connector, int & id) const;
  void appendCurrentMarkers(visualization_msgs::msg::MarkerArray & array, int & id) const;

  EditMode mode_{EditMode::Select};
  std::vector<Region> regions_;
  std::vector<Connector> connectors_;
  std::vector<Action> history_;

  std::vector<geometry_msgs::msg::Point> current_region_points_;
  std::vector<geometry_msgs::msg::Point> current_connector_points_;

  int selected_region_{-1};
  int selected_connector_{-1};
  int selected_region_vertex_{-1};
  int selected_connector_endpoint_{-1};
  DragTarget drag_target_{DragTarget::None};
  bool dragging_vertex_{false};
  bool drag_moved_{false};
  geometry_msgs::msg::Point drag_original_point_{};

  bool snap_enabled_{true};
  double snap_distance_{0.12};
  double vertex_pick_distance_{0.15};

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  std::shared_ptr<rviz_rendering::ViewportProjectionFinder> projection_finder_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::thread spin_thread_;
  bool stop_spin_{false};
};

extern TopologyEditorTool * g_topology_editor_tool;

}  // namespace topology_map_editor

#endif  // TOPOLOGY_MAP_EDITOR__TOPOLOGY_EDITOR_TOOL_HPP_
