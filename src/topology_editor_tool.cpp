#include "topology_map_editor/topology_editor_tool.hpp"
#include "topology_map_editor/terrain_editor_panel.hpp"
#include "topology_map_editor/topology_editor_panel.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>

#include <QEvent>
#include <QApplication>
#include <QMessageBox>
#include <QKeyEvent>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/view_controller.hpp>
#include <OgreVector3.h>
#include <pluginlib/class_list_macros.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace topology_map_editor
{

namespace
{

constexpr double kGeometryEpsilon = 1e-8;

struct RegionColor
{
  float r;
  float g;
  float b;
};

bool pointsEqual2D(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b)
{
  return std::abs(a.x - b.x) <= kGeometryEpsilon && std::abs(a.y - b.y) <= kGeometryEpsilon;
}

double signedArea2D(const std::vector<geometry_msgs::msg::Point> & polygon)
{
  if (polygon.size() < 3) {
    return 0.0;
  }

  double area = 0.0;
  for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    area += polygon[j].x * polygon[i].y - polygon[i].x * polygon[j].y;
  }
  return 0.5 * area;
}

double cross2D(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b,
  const geometry_msgs::msg::Point & c)
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

bool pointInTriangle2D(
  const geometry_msgs::msg::Point & p,
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b,
  const geometry_msgs::msg::Point & c)
{
  const double abp = cross2D(a, b, p);
  const double bcp = cross2D(b, c, p);
  const double cap = cross2D(c, a, p);

  const bool has_negative = (abp < -kGeometryEpsilon) || (bcp < -kGeometryEpsilon) || (cap < -kGeometryEpsilon);
  const bool has_positive = (abp > kGeometryEpsilon) || (bcp > kGeometryEpsilon) || (cap > kGeometryEpsilon);
  return !(has_negative && has_positive);
}

std::vector<geometry_msgs::msg::Point> normalizePolygon(
  const std::vector<geometry_msgs::msg::Point> & polygon)
{
  std::vector<geometry_msgs::msg::Point> normalized;
  normalized.reserve(polygon.size());

  for (const auto & point : polygon) {
    if (!normalized.empty() && pointsEqual2D(normalized.back(), point)) {
      continue;
    }
    normalized.push_back(point);
  }

  if (normalized.size() >= 2 && pointsEqual2D(normalized.front(), normalized.back())) {
    normalized.pop_back();
  }

  if (normalized.size() < 3) {
    return normalized;
  }

  std::vector<geometry_msgs::msg::Point> simplified;
  simplified.reserve(normalized.size());
  for (size_t i = 0; i < normalized.size(); ++i) {
    const auto & prev = normalized[(i + normalized.size() - 1) % normalized.size()];
    const auto & curr = normalized[i];
    const auto & next = normalized[(i + 1) % normalized.size()];
    if (std::abs(cross2D(prev, curr, next)) <= kGeometryEpsilon) {
      continue;
    }
    simplified.push_back(curr);
  }

  return simplified;
}

std::vector<geometry_msgs::msg::Point> triangulateSimplePolygon(
  const std::vector<geometry_msgs::msg::Point> & raw_polygon)
{
  std::vector<geometry_msgs::msg::Point> polygon = normalizePolygon(raw_polygon);
  std::vector<geometry_msgs::msg::Point> triangles;
  if (polygon.size() < 3) {
    return triangles;
  }

  if (std::abs(signedArea2D(polygon)) <= kGeometryEpsilon) {
    return triangles;
  }

  std::vector<size_t> indices(polygon.size());
  if (signedArea2D(polygon) > 0.0) {
    for (size_t i = 0; i < polygon.size(); ++i) {
      indices[i] = i;
    }
  } else {
    for (size_t i = 0; i < polygon.size(); ++i) {
      indices[i] = polygon.size() - 1 - i;
    }
  }

  size_t remaining_vertices = indices.size();
  size_t guard = 0;
  const size_t max_iterations = remaining_vertices * remaining_vertices;

  while (remaining_vertices > 3 && guard++ < max_iterations) {
    bool ear_found = false;
    for (size_t i = 0; i < remaining_vertices; ++i) {
      const size_t prev = indices[(i + remaining_vertices - 1) % remaining_vertices];
      const size_t curr = indices[i];
      const size_t next = indices[(i + 1) % remaining_vertices];

      const auto & a = polygon[prev];
      const auto & b = polygon[curr];
      const auto & c = polygon[next];

      if (cross2D(a, b, c) <= kGeometryEpsilon) {
        continue;
      }

      bool contains_other_vertex = false;
      for (size_t j = 0; j < remaining_vertices; ++j) {
        const size_t candidate = indices[j];
        if (candidate == prev || candidate == curr || candidate == next) {
          continue;
        }
        if (pointInTriangle2D(polygon[candidate], a, b, c)) {
          contains_other_vertex = true;
          break;
        }
      }

      if (contains_other_vertex) {
        continue;
      }

      triangles.push_back(a);
      triangles.push_back(b);
      triangles.push_back(c);
      indices.erase(indices.begin() + i);
      --remaining_vertices;
      ear_found = true;
      break;
    }

    if (!ear_found) {
      return {};
    }
  }

  if (remaining_vertices == 3) {
    triangles.push_back(polygon[indices[0]]);
    triangles.push_back(polygon[indices[1]]);
    triangles.push_back(polygon[indices[2]]);
  }

  return triangles;
}

RegionColor hsvToRgb(float h, float s, float v)
{
  const float c = v * s;
  const float x = c * (1.0f - std::abs(std::fmod(h / 60.0f, 2.0f) - 1.0f));
  const float m = v - c;

  float r = 0.0f;
  float g = 0.0f;
  float b = 0.0f;
  if (h < 60.0f) {
    r = c;
    g = x;
  } else if (h < 120.0f) {
    r = x;
    g = c;
  } else if (h < 180.0f) {
    g = c;
    b = x;
  } else if (h < 240.0f) {
    g = x;
    b = c;
  } else if (h < 300.0f) {
    r = x;
    b = c;
  } else {
    r = c;
    b = x;
  }

  return {r + m, g + m, b + m};
}

RegionColor colorForRegionId(const std::string & id)
{
  std::uint32_t hash = 2166136261u;
  for (unsigned char ch : id) {
    hash ^= ch;
    hash *= 16777619u;
  }
  hash ^= (hash >> 13);
  hash *= 1274126177u;
  hash ^= (hash >> 16);
  const float hue = static_cast<float>(hash % 360u);
  return hsvToRgb(hue, 0.65f, 0.92f);
}

}  // 匿名命名空间

TopologyEditorTool * g_topology_editor_tool = nullptr;

TopologyEditorTool::TopologyEditorTool()
{
  shortcut_key_ = 't';
  projection_finder_ = std::make_shared<rviz_rendering::ViewportProjectionFinder>();
  node_ = std::make_shared<rclcpp::Node>("topology_editor_tool");
}

TopologyEditorTool::~TopologyEditorTool()
{
  stop_spin_ = true;
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  if (executor_) {
    executor_->remove_node(node_);
  }
}

void TopologyEditorTool::onInitialize()
{
  g_topology_editor_tool = this;
  rclcpp::QoS qos(1);
  qos.reliable();
  qos.transient_local();
  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("topology_editor/markers", qos);
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  stop_spin_ = false;
  spin_thread_ = std::thread([this]() {
    rclcpp::WallRate rate(30.0);
    while (!stop_spin_ && rclcpp::ok()) {
      executor_->spin_some();
      rate.sleep();
    }
  });
  emit toolReady();
  emit statusText("拓扑编辑工具已就绪，请使用面板按钮选择模式。");
  refreshMarkers();
}

void TopologyEditorTool::activate()
{
  if (g_topology_editor_panel) {
    g_topology_editor_panel->raiseDock();
  }
  emit statusText("拓扑编辑工具已激活。");
  refreshMarkers();
}

void TopologyEditorTool::deactivate()
{
  cancelCurrent();
  emit statusText("拓扑编辑工具已停用。");
}

void TopologyEditorTool::setMode(EditMode mode)
{
  if (dragging_vertex_) {
    cancelCurrent();
  }
  mode_ = mode;
  current_region_points_.clear();
  current_connector_points_.clear();
  dragging_vertex_ = false;
  drag_moved_ = false;
  clearVertexSelection();
  if (mode_ == EditMode::Select) {
    emit statusText("选择模式：先选中区域或连接门，再拖动顶点进行编辑。");
  } else if (mode_ == EditMode::DrawRegion) {
    emit statusText("绘制区域：左键添加顶点，回车或右键完成，Ctrl+Z 撤销。当前已启用吸附。");
  } else {
    emit statusText("绘制连接门：左键选择起点和终点，Ctrl+Z 撤销。当前已启用吸附。");
  }
  refreshMarkers();
}

bool TopologyEditorTool::getMousePoint(rviz_common::ViewportMouseEvent & event, geometry_msgs::msg::Point & out) const
{
  auto projection_result = projection_finder_->getViewportPointProjectionOnXYPlane(
    event.panel->getRenderWindow(), event.x, event.y);
  if (!projection_result.first) {
    return false;
  }
  const Ogre::Vector3 & p = projection_result.second;
  out.x = p.x;
  out.y = p.y;
  out.z = 0.0;
  return true;
}

int TopologyEditorTool::processMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  // 滚轮缩放属于视图控制器，不属于区域或连接门编辑。
  if (event.type == QEvent::Wheel) {
    if (event.panel && event.panel->getViewController()) {
      event.panel->getViewController()->handleMouseEvent(event);
    }
    return Render;
  }
  geometry_msgs::msg::Point p;
  if (!getMousePoint(event, p)) {
    return Render;
  }

  if (mode_ == EditMode::Select && dragging_vertex_) {
    if (event.left()) {
      updateDraggedVertex(p);
      return Render;
    }
    dragging_vertex_ = false;
    if (drag_moved_) {
      emit topologyChanged();
    }
    drag_moved_ = false;
    emit statusText(QString("已完成拖动%1。" ).arg(selectedTargetDescription()));
    refreshMarkers();
    return Render;
  }

  if (event.leftDown()) {
    if (mode_ == EditMode::DrawRegion) {
      std::string snap_type;
      const auto snapped = applySnap(p, &snap_type);
      current_region_points_.push_back(snapped);
      refreshMarkers();
      if (!snap_type.empty()) {
        emit statusText(QString("已添加区域顶点（吸附到%1）：(%2, %3)")
          .arg(snap_type == "vertex" ? "顶点" : "边")
          .arg(snapped.x, 0, 'f', 3).arg(snapped.y, 0, 'f', 3));
      } else {
        emit statusText(QString("已添加区域顶点：(%1, %2)").arg(snapped.x, 0, 'f', 3).arg(snapped.y, 0, 'f', 3));
      }
    } else if (mode_ == EditMode::DrawConnector) {
      std::string snap_type;
      const auto snapped = applySnap(p, &snap_type);
      current_connector_points_.push_back(snapped);
      if (current_connector_points_.size() >= 2) {
        const auto start = current_connector_points_[0];
        const auto end = current_connector_points_[1];
        current_connector_points_.clear();
        refreshMarkers();
        emit connectorPortalDrawn(start, end);
      } else {
        refreshMarkers();
        if (!snap_type.empty()) {
          emit statusText(QString("已选择连接门起点（吸附到%1）：(%2, %3)")
            .arg(snap_type == "vertex" ? "顶点" : "边")
            .arg(snapped.x, 0, 'f', 3).arg(snapped.y, 0, 'f', 3));
        } else {
          emit statusText(QString("已选择连接门起点：(%1, %2)").arg(snapped.x, 0, 'f', 3).arg(snapped.y, 0, 'f', 3));
        }
      }
    } else {
      if (beginVertexDrag(p)) {
        emit statusText(QString("开始拖动%1。" ).arg(selectedTargetDescription()));
        refreshMarkers();
        return Render;
      }

      clearVertexSelection();
      selected_region_ = nearestRegionIndex(p);
      selected_connector_ = nearestConnectorIndex(p);
      if (selected_connector_ >= 0) {
        selected_region_ = -1;
        emit statusText(QString("已选中连接门 %1，可再次点击端点后拖动。").arg(QString::fromStdString(connectors_[selected_connector_].id)));
      } else if (selected_region_ >= 0) {
        emit statusText(QString("已选中区域 %1，可再次点击顶点后拖动。").arg(QString::fromStdString(regions_[selected_region_].id)));
      } else {
        emit statusText("当前未选中任何对象。");
      }
      refreshMarkers();
    }
  } else if (event.rightDown()) {
    if (mode_ == EditMode::DrawRegion) {
      finishRegion();
    } else {
      cancelCurrent();
    }
  }

  return Render;
}

void TopologyEditorTool::undo()
{
  if (mode_ == EditMode::DrawRegion && !current_region_points_.empty()) {
    current_region_points_.pop_back();
    emit statusText("已撤销：删除最后一个区域顶点。");
  } else if (mode_ == EditMode::DrawConnector && !current_connector_points_.empty()) {
    current_connector_points_.pop_back();
    emit statusText("已撤销：删除连接门起点。");
  } else if (!history_.empty()) {
    auto last = std::move(history_.back());
    history_.pop_back();
    if (last.type == ActionType::Connector && !connectors_.empty()) {
      connectors_.pop_back();
      emit statusText("已撤销：删除最后一个连接门。");
    } else if (last.type == ActionType::Region && !regions_.empty()) {
      regions_.pop_back();
      emit statusText("已撤销：删除最后一个区域。");
    } else if (last.type == ActionType::Delete) {
      if (last.region_index >= 0) {
        regions_.insert(regions_.begin() + last.region_index, std::move(last.region));
      }
      for (auto & item : last.connectors) {
        connectors_.insert(connectors_.begin() + item.first, std::move(item.second));
      }
      emit statusText("已撤销删除。");
    }
    selected_region_ = selected_connector_ = -1;
    clearVertexSelection();
    dragging_vertex_ = false;
    emit topologyChanged();
  } else {
    emit statusText("当前没有可撤销的操作。");
  }
  refreshMarkers();
}

void TopologyEditorTool::cancelCurrent()
{
  if (dragging_vertex_) {
    if (drag_target_ == DragTarget::RegionVertex &&
      selected_region_ >= 0 &&
      selected_region_ < static_cast<int>(regions_.size()) &&
      selected_region_vertex_ >= 0 &&
      selected_region_vertex_ < static_cast<int>(regions_[selected_region_].polygon.size()))
    {
      regions_[selected_region_].polygon[selected_region_vertex_] = drag_original_point_;
    } else if (drag_target_ == DragTarget::ConnectorEndpoint &&
      selected_connector_ >= 0 &&
      selected_connector_ < static_cast<int>(connectors_.size()))
    {
      if (selected_connector_endpoint_ == 0) {
        connectors_[selected_connector_].portal_start = drag_original_point_;
      } else if (selected_connector_endpoint_ == 1) {
        connectors_[selected_connector_].portal_end = drag_original_point_;
      }
    }
  }
  current_region_points_.clear();
  current_connector_points_.clear();
  dragging_vertex_ = false;
  drag_moved_ = false;
  clearVertexSelection();
  refreshMarkers();
  emit statusText("已取消当前绘制或拖动操作。");
}

void TopologyEditorTool::finishRegion()
{
  if (current_region_points_.size() < 3) {
    emit statusText("区域至少需要 3 个顶点。");
    return;
  }
  Region region;
  region.id = nextRegionId();
  region.name = region.id;
  region.polygon = current_region_points_;
  regions_.push_back(region);
  history_.emplace_back(ActionType::Region);
  current_region_points_.clear();
  selected_region_ = static_cast<int>(regions_.size()) - 1;
  selected_connector_ = -1;
  clearVertexSelection();
  emit topologyChanged();
  emit statusText(QString("已创建区域 %1。").arg(QString::fromStdString(region.id)));
  refreshMarkers();
}

void TopologyEditorTool::clearAll()
{
  regions_.clear();
  connectors_.clear();
  history_.clear();
  current_region_points_.clear();
  current_connector_points_.clear();
  selected_region_ = -1;
  selected_connector_ = -1;
  clearVertexSelection();
  dragging_vertex_ = false;
  emit topologyChanged();
  emit statusText("已清空拓扑数据。");
  refreshMarkers();
}

void TopologyEditorTool::setTopology(const std::vector<Region> & regions, const std::vector<Connector> & connectors)
{
  regions_ = regions;
  connectors_ = connectors;
  history_.clear();
  current_region_points_.clear();
  current_connector_points_.clear();
  selected_region_ = -1;
  selected_connector_ = -1;
  clearVertexSelection();
  dragging_vertex_ = false;
  emit topologyChanged();
  refreshMarkers();
}

void TopologyEditorTool::addRegion(const Region & region)
{
  regions_.push_back(region);
  history_.emplace_back(ActionType::Region);
  emit topologyChanged();
  refreshMarkers();
}

void TopologyEditorTool::addConnector(const Connector & connector)
{
  connectors_.push_back(connector);
  history_.emplace_back(ActionType::Connector);
  selected_connector_ = static_cast<int>(connectors_.size()) - 1;
  selected_region_ = -1;
  clearVertexSelection();
  emit topologyChanged();
  emit statusText(QString("已创建连接门 %1。").arg(QString::fromStdString(connector.id)));
  refreshMarkers();
}

std::string TopologyEditorTool::regionIdAtPoint(const geometry_msgs::msg::Point & p) const
{
  constexpr double kBoundaryTolerance = 0.03;

  for (const auto & region : regions_) {
    const auto & polygon = region.polygon;
    if (polygon.empty()) {
      continue;
    }

    for (const auto & vertex : polygon) {
      if (distance2D(vertex, p) <= kBoundaryTolerance) {
        return region.id;
      }
    }

    if (polygon.size() >= 2) {
      for (size_t i = 0; i < polygon.size(); ++i) {
        const auto & a = polygon[i];
        const auto & b = polygon[(i + 1) % polygon.size()];
        if (distanceToSegment(p, a, b) <= kBoundaryTolerance) {
          return region.id;
        }
      }
    }
  }

  const int index = nearestRegionIndex(p);
  if (index < 0 || index >= static_cast<int>(regions_.size())) {
    return "";
  }
  return regions_[index].id;
}

int TopologyEditorTool::processKeyEvent(QKeyEvent * event, rviz_common::RenderPanel * panel)
{
  if (event->key() == Qt::Key_Delete && event->modifiers() == Qt::NoModifier) {
    if (event->type() == QEvent::KeyPress && !event->isAutoRepeat()) {
      deleteSelected();
    }
    return Render;
  }
  return rviz_common::Tool::processKeyEvent(event, panel);
}

void TopologyEditorTool::deleteSelected()
{
  if (dragging_vertex_ || !current_region_points_.empty() || !current_connector_points_.empty()) {
    emit statusText("请先结束拖动或绘制，再删除选中对象。");
    return;
  }

  Action action(ActionType::Delete);
  QString target;
  if (selected_connector_ >= 0 && selected_connector_ < static_cast<int>(connectors_.size())) {
    const auto & c = connectors_[selected_connector_];
    action.connectors.emplace_back(selected_connector_, c);
    target = "连接门 " + QString::fromStdString(c.id);
  } else if (selected_region_ >= 0 && selected_region_ < static_cast<int>(regions_.size())) {
    action.region_index = selected_region_;
    action.region = regions_[selected_region_];
    target = "区域 " + QString::fromStdString(action.region.id);
    for (size_t i = 0; i < connectors_.size(); ++i) {
      const auto & c = connectors_[i];
      if (c.from == action.region.id || c.to == action.region.id) {
        action.connectors.emplace_back(i, c);
      }
    }
    if (!action.connectors.empty() && QMessageBox::question(
        QApplication::activeWindow(), "删除区域",
        QString("删除 %1 将同时删除 %2 个关联连接门，是否继续？")
        .arg(target).arg(action.connectors.size()),
        QMessageBox::Yes | QMessageBox::No, QMessageBox::No) != QMessageBox::Yes)
    {
      return;
    }
    regions_.erase(regions_.begin() + selected_region_);
  } else {
    emit statusText("请先在选择模式下点击区域或连接门。");
    return;
  }

  // Erase backwards so the original indices remain valid for undo.
  for (auto it = action.connectors.rbegin(); it != action.connectors.rend(); ++it) {
    connectors_.erase(connectors_.begin() + it->first);
  }
  history_.push_back(std::move(action));
  selected_region_ = selected_connector_ = -1;
  clearVertexSelection();
  emit topologyChanged();
  refreshMarkers();
  emit statusText("已删除" + target + "，可按 Ctrl+Z 撤销。");
}

void TopologyEditorTool::deleteLast()
{
  undo();
}

std::string TopologyEditorTool::nextRegionId() const
{
  int max_id = 0;
  for (const auto & r : regions_) {
    if (r.id.size() > 1 && r.id[0] == 'R') {
      try { max_id = std::max(max_id, std::stoi(r.id.substr(1))); } catch (...) {}
    }
  }
  return "R" + std::to_string(max_id + 1);
}

std::string TopologyEditorTool::nextConnectorId() const
{
  int max_id = 0;
  for (const auto & c : connectors_) {
    if (c.id.size() > 1 && c.id[0] == 'C') {
      try { max_id = std::max(max_id, std::stoi(c.id.substr(1))); } catch (...) {}
    }
  }
  return "C" + std::to_string(max_id + 1);
}

geometry_msgs::msg::Point TopologyEditorTool::centroid(const std::vector<geometry_msgs::msg::Point> & points) const
{
  geometry_msgs::msg::Point c;
  if (points.empty()) {return c;}
  for (const auto & p : points) {
    c.x += p.x;
    c.y += p.y;
  }
  c.x /= static_cast<double>(points.size());
  c.y /= static_cast<double>(points.size());
  c.z = 0.05;
  return c;
}

bool TopologyEditorTool::pointInPolygon(
  const std::vector<geometry_msgs::msg::Point> & polygon,
  const geometry_msgs::msg::Point & p) const
{
  if (polygon.size() < 3) {return false;}
  bool inside = false;
  for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
    const auto & pi = polygon[i];
    const auto & pj = polygon[j];
    const bool intersect = ((pi.y > p.y) != (pj.y > p.y)) &&
      (p.x < (pj.x - pi.x) * (p.y - pi.y) / (pj.y - pi.y) + pi.x);
    if (intersect) {inside = !inside;}
  }
  return inside;
}

int TopologyEditorTool::nearestRegionIndex(const geometry_msgs::msg::Point & p) const
{
  for (size_t i = 0; i < regions_.size(); ++i) {
    if (pointInPolygon(regions_[i].polygon, p)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int TopologyEditorTool::nearestConnectorIndex(const geometry_msgs::msg::Point & p) const
{
  double best = 0.25;
  int best_idx = -1;
  for (size_t i = 0; i < connectors_.size(); ++i) {
    const double d = distanceToSegment(p, connectors_[i].portal_start, connectors_[i].portal_end);
    if (d < best) {
      best = d;
      best_idx = static_cast<int>(i);
    }
  }
  return best_idx;
}

int TopologyEditorTool::nearestRegionVertexIndex(
  int region_index, const geometry_msgs::msg::Point & p, double max_distance) const
{
  if (region_index < 0 || region_index >= static_cast<int>(regions_.size())) {
    return -1;
  }

  double best = max_distance;
  int best_idx = -1;
  const auto & polygon = regions_[region_index].polygon;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const double d = distance2D(p, polygon[i]);
    if (d < best) {
      best = d;
      best_idx = static_cast<int>(i);
    }
  }
  return best_idx;
}

int TopologyEditorTool::nearestConnectorEndpointIndex(
  int connector_index, const geometry_msgs::msg::Point & p, double max_distance) const
{
  if (connector_index < 0 || connector_index >= static_cast<int>(connectors_.size())) {
    return -1;
  }

  const auto & connector = connectors_[connector_index];
  const double start_dist = distance2D(p, connector.portal_start);
  const double end_dist = distance2D(p, connector.portal_end);
  if (start_dist < max_distance && start_dist <= end_dist) {
    return 0;
  }
  if (end_dist < max_distance) {
    return 1;
  }
  return -1;
}

double TopologyEditorTool::distanceToSegment(
  const geometry_msgs::msg::Point & p,
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b) const
{
  const auto projected = projectPointToSegment(p, a, b);
  return std::hypot(p.x - projected.x, p.y - projected.y);
}

double TopologyEditorTool::distance2D(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b) const
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

geometry_msgs::msg::Point TopologyEditorTool::projectPointToSegment(
  const geometry_msgs::msg::Point & p,
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b,
  double * t_out) const
{
  const double vx = b.x - a.x;
  const double vy = b.y - a.y;
  const double wx = p.x - a.x;
  const double wy = p.y - a.y;
  const double len2 = vx * vx + vy * vy;

  double t = 0.0;
  if (len2 > 1e-12) {
    t = std::max(0.0, std::min(1.0, (wx * vx + wy * vy) / len2));
  }
  if (t_out) {
    *t_out = t;
  }

  geometry_msgs::msg::Point out;
  out.x = a.x + t * vx;
  out.y = a.y + t * vy;
  out.z = 0.0;
  return out;
}

geometry_msgs::msg::Point TopologyEditorTool::applySnap(
  const geometry_msgs::msg::Point & raw,
  std::string * snap_type) const
{
  if (snap_type) {
    snap_type->clear();
  }
  if (!snap_enabled_) {
    return raw;
  }

  geometry_msgs::msg::Point best_vertex;
  double best_vertex_dist = snap_distance_;
  bool has_vertex = false;

  auto check_vertex = [&](const geometry_msgs::msg::Point & v) {
    const double d = distance2D(raw, v);
    if (d < best_vertex_dist) {
      best_vertex_dist = d;
      best_vertex = v;
      best_vertex.z = 0.0;
      has_vertex = true;
    }
  };

  for (const auto & region : regions_) {
    for (const auto & v : region.polygon) {
      check_vertex(v);
    }
  }
  for (const auto & connector : connectors_) {
    check_vertex(connector.portal_start);
    check_vertex(connector.portal_end);
  }

  // 顶点吸附优先级最高，保证相邻区域真的共点。
  if (has_vertex) {
    if (snap_type) {
      *snap_type = "vertex";
    }
    return best_vertex;
  }

  geometry_msgs::msg::Point best_edge;
  double best_edge_dist = snap_distance_;
  bool has_edge = false;

  auto check_edge = [&](const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b) {
    if (distance2D(a, b) < 1e-6) {
      return;
    }
    const auto projected = projectPointToSegment(raw, a, b);
    const double d = distance2D(raw, projected);
    if (d < best_edge_dist) {
      best_edge_dist = d;
      best_edge = projected;
      best_edge.z = 0.0;
      has_edge = true;
    }
  };

  for (const auto & region : regions_) {
    const auto & poly = region.polygon;
    if (poly.size() < 2) {
      continue;
    }
    for (size_t i = 0; i < poly.size(); ++i) {
      const auto & a = poly[i];
      const auto & b = poly[(i + 1) % poly.size()];
      check_edge(a, b);
    }
  }
  for (const auto & connector : connectors_) {
    check_edge(connector.portal_start, connector.portal_end);
  }

  if (has_edge) {
    if (snap_type) {
      *snap_type = "edge";
    }
    return best_edge;
  }

  return raw;
}

void TopologyEditorTool::clearVertexSelection()
{
  selected_region_vertex_ = -1;
  selected_connector_endpoint_ = -1;
  drag_target_ = DragTarget::None;
}

bool TopologyEditorTool::beginVertexDrag(const geometry_msgs::msg::Point & p)
{
  if (selected_region_ >= 0) {
    const int vertex_index = nearestRegionVertexIndex(selected_region_, p, vertex_pick_distance_);
    if (vertex_index >= 0) {
      drag_original_point_ = regions_[selected_region_].polygon[vertex_index];
      selected_region_vertex_ = vertex_index;
      selected_connector_endpoint_ = -1;
      drag_target_ = DragTarget::RegionVertex;
      dragging_vertex_ = true;
      drag_moved_ = false;
      return true;
    }
  }

  if (selected_connector_ >= 0) {
    const int endpoint_index = nearestConnectorEndpointIndex(selected_connector_, p, vertex_pick_distance_);
    if (endpoint_index >= 0) {
      drag_original_point_ = endpoint_index == 0 ? connectors_[selected_connector_].portal_start : connectors_[selected_connector_].portal_end;
      selected_connector_endpoint_ = endpoint_index;
      selected_region_vertex_ = -1;
      drag_target_ = DragTarget::ConnectorEndpoint;
      dragging_vertex_ = true;
      drag_moved_ = false;
      return true;
    }
  }

  return false;
}

void TopologyEditorTool::updateDraggedVertex(const geometry_msgs::msg::Point & p)
{
  if (drag_target_ == DragTarget::RegionVertex &&
    selected_region_ >= 0 &&
    selected_region_ < static_cast<int>(regions_.size()) &&
    selected_region_vertex_ >= 0 &&
    selected_region_vertex_ < static_cast<int>(regions_[selected_region_].polygon.size()))
  {
    auto dragged = p;
    dragged.z = 0.0;
    regions_[selected_region_].polygon[selected_region_vertex_] = dragged;
    drag_moved_ = !pointsEqual2D(drag_original_point_, dragged);
    refreshMarkers();
    return;
  }

  if (drag_target_ == DragTarget::ConnectorEndpoint &&
    selected_connector_ >= 0 &&
    selected_connector_ < static_cast<int>(connectors_.size()))
  {
    auto dragged = p;
    dragged.z = 0.0;
    if (selected_connector_endpoint_ == 0) {
      connectors_[selected_connector_].portal_start = dragged;
    } else if (selected_connector_endpoint_ == 1) {
      connectors_[selected_connector_].portal_end = dragged;
    }
    drag_moved_ = !pointsEqual2D(drag_original_point_, dragged);
    refreshMarkers();
  }
}

QString TopologyEditorTool::selectedTargetDescription() const
{
  if (drag_target_ == DragTarget::RegionVertex && selected_region_vertex_ >= 0) {
    return QString("区域顶点 #%1").arg(selected_region_vertex_ + 1);
  }
  if (drag_target_ == DragTarget::ConnectorEndpoint && selected_connector_endpoint_ >= 0) {
    return selected_connector_endpoint_ == 0 ? "连接门起点" : "连接门终点";
  }
  return "顶点";
}

visualization_msgs::msg::Marker TopologyEditorTool::makeBaseMarker(const std::string & ns, int id, int type) const
{
  visualization_msgs::msg::Marker m;
  m.header.frame_id = "map";
  m.header.stamp = node_->now();
  m.ns = ns;
  m.id = id;
  m.type = type;
  m.action = visualization_msgs::msg::Marker::ADD;
  m.pose.orientation.w = 1.0;
  return m;
}

void TopologyEditorTool::appendRegionMarkers(visualization_msgs::msg::MarkerArray & array, const Region & region, int & id) const
{
  const bool selected = selected_region_ >= 0 && regions_[selected_region_].id == region.id;
  const auto base_color = colorForRegionId(region.id);
  const float r = selected ? std::min(1.0f, base_color.r + 0.22f) : base_color.r;
  const float g = selected ? std::min(1.0f, base_color.g + 0.22f) : base_color.g;
  const float b = selected ? std::min(1.0f, base_color.b + 0.22f) : base_color.b;

  if (region.polygon.size() >= 3) {
    auto fill = makeBaseMarker("topology_regions_fill", id++, visualization_msgs::msg::Marker::TRIANGLE_LIST);
    fill.scale.x = fill.scale.y = fill.scale.z = 1.0;
    fill.color.r = r;
    fill.color.g = g;
    fill.color.b = b;
    fill.color.a = selected ? 0.38 : 0.22;
    const auto triangles = triangulateSimplePolygon(region.polygon);
    for (const auto & point : triangles) {
      fill.points.push_back(point);
    }
    if (!fill.points.empty()) {
      array.markers.push_back(fill);
    } else {
      RCLCPP_WARN(
        node_->get_logger(),
        "区域 '%s' 三角剖分失败，已跳过填充，仅保留轮廓显示。",
        region.id.c_str());
    }
  }

  if (region.polygon.size() >= 2) {
    auto line = makeBaseMarker("topology_regions_outline", id++, visualization_msgs::msg::Marker::LINE_STRIP);
    line.scale.x = selected ? 0.12 : 0.05;
    line.color.r = selected ? 1.0f : r;
    line.color.g = selected ? 0.92f : g;
    line.color.b = selected ? 0.18f : b;
    line.color.a = 1.0;
    for (const auto & p : region.polygon) {line.points.push_back(p);}
    if (region.polygon.size() >= 3) {line.points.push_back(region.polygon.front());}
    array.markers.push_back(line);
  }

  auto vertices = makeBaseMarker("topology_region_vertices", id++, visualization_msgs::msg::Marker::SPHERE_LIST);
  vertices.scale.x = vertices.scale.y = vertices.scale.z = selected ? 0.24 : 0.19;
  vertices.color.r = selected ? 1.0f : std::max(0.0f, r * 0.85f);
  vertices.color.g = selected ? 0.90f : std::max(0.0f, g * 0.85f);
  vertices.color.b = selected ? 0.25f : std::max(0.0f, b * 0.85f);
  vertices.color.a = 1.0;
  for (const auto & p : region.polygon) {vertices.points.push_back(p);}
  if (!vertices.points.empty()) {
    array.markers.push_back(vertices);
  }

  if (selected && selected_region_vertex_ >= 0 && selected_region_vertex_ < static_cast<int>(region.polygon.size())) {
    auto selected_vertex = makeBaseMarker("topology_region_selected_vertex", id++, visualization_msgs::msg::Marker::SPHERE);
    selected_vertex.pose.position = region.polygon[selected_region_vertex_];
    selected_vertex.scale.x = selected_vertex.scale.y = selected_vertex.scale.z = 0.30;
    selected_vertex.color.r = 1.0;
    selected_vertex.color.g = 0.85;
    selected_vertex.color.b = 0.1;
    selected_vertex.color.a = 1.0;
    array.markers.push_back(selected_vertex);
  }

  if (!region.polygon.empty()) {
    const std::string label_text =
      (region.name.empty() || region.name == region.id) ? region.id : region.id + "\n" + region.name;
    auto text_bg = makeBaseMarker("topology_region_labels_bg", id++, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    text_bg.pose.position = centroid(region.polygon);
    text_bg.pose.position.z += 0.01;
    text_bg.scale.z = selected ? 0.52 : 0.46;
    text_bg.color.r = 0.0;
    text_bg.color.g = 0.0;
    text_bg.color.b = 0.0;
    text_bg.color.a = 0.95;
    text_bg.text = label_text;
    array.markers.push_back(text_bg);

    auto text = makeBaseMarker("topology_region_labels", id++, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    text.pose.position = text_bg.pose.position;
    text.pose.position.z += 0.02;
    text.scale.z = selected ? 0.48 : 0.42;
    text.color.r = 1.0;
    text.color.g = 1.0;
    text.color.b = 0.98;
    text.color.a = 1.0;
    text.text = label_text;
    array.markers.push_back(text);
  }
}

void TopologyEditorTool::appendConnectorMarkers(visualization_msgs::msg::MarkerArray & array, const Connector & c, int & id) const
{
  const bool selected = selected_connector_ >= 0 && connectors_[selected_connector_].id == c.id;
  auto line = makeBaseMarker("topology_portals", id++, visualization_msgs::msg::Marker::LINE_LIST);
  line.scale.x = selected ? 0.12 : 0.07;
  if (c.mode == "one_way") {
    line.color.r = 1.0;
    line.color.g = 0.45;
    line.color.b = 0.0;
  } else {
    line.color.r = 0.0;
    line.color.g = 0.8;
    line.color.b = 0.1;
  }
  line.color.a = 1.0;
  line.points.push_back(c.portal_start);
  line.points.push_back(c.portal_end);
  array.markers.push_back(line);

  auto endpoints = makeBaseMarker("topology_connector_endpoints", id++, visualization_msgs::msg::Marker::SPHERE_LIST);
  endpoints.scale.x = endpoints.scale.y = endpoints.scale.z = selected ? 0.22 : 0.18;
  endpoints.color.r = 0.20;
  endpoints.color.g = 0.20;
  endpoints.color.b = 0.20;
  endpoints.color.a = 1.0;
  endpoints.points.push_back(c.portal_start);
  endpoints.points.push_back(c.portal_end);
  array.markers.push_back(endpoints);

  if (selected && selected_connector_endpoint_ >= 0 && selected_connector_endpoint_ <= 1) {
    auto selected_endpoint = makeBaseMarker("topology_connector_selected_endpoint", id++, visualization_msgs::msg::Marker::SPHERE);
    selected_endpoint.pose.position = selected_connector_endpoint_ == 0 ? c.portal_start : c.portal_end;
    selected_endpoint.scale.x = selected_endpoint.scale.y = selected_endpoint.scale.z = 0.26;
    selected_endpoint.color.r = 1.0;
    selected_endpoint.color.g = 0.85;
    selected_endpoint.color.b = 0.1;
    selected_endpoint.color.a = 1.0;
    array.markers.push_back(selected_endpoint);
  }

  geometry_msgs::msg::Point mid;
  mid.x = 0.5 * (c.portal_start.x + c.portal_end.x);
  mid.y = 0.5 * (c.portal_start.y + c.portal_end.y);
  mid.z = selected ? 0.16 : 0.12;
  std::ostringstream ss;
  ss << c.id << "\n" << c.from << " -> " << c.to << "\n"
     << (c.mode == "one_way" ? "单向" : "双向") << " 代价=" << c.cost;
  auto text_bg = makeBaseMarker("topology_connector_labels_bg", id++, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
  text_bg.pose.position = mid;
  text_bg.scale.z = selected ? 0.42 : 0.36;
  text_bg.color.r = 0.0;
  text_bg.color.g = 0.0;
  text_bg.color.b = 0.0;
  text_bg.color.a = 0.95;
  text_bg.text = ss.str();
  array.markers.push_back(text_bg);

  auto text = makeBaseMarker("topology_connector_labels", id++, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
  text.pose.position = mid;
  text.pose.position.z += 0.02;
  text.scale.z = selected ? 0.38 : 0.32;
  text.color.r = 1.0;
  text.color.g = 1.0;
  text.color.b = 0.98;
  text.color.a = 1.0;
  text.text = ss.str();
  array.markers.push_back(text);

  auto arrow = makeBaseMarker("topology_connector_arrows", id++, visualization_msgs::msg::Marker::ARROW);
  arrow.scale.x = 0.08;
  arrow.scale.y = 0.16;
  arrow.scale.z = 0.18;
  arrow.color.r = line.color.r;
  arrow.color.g = line.color.g;
  arrow.color.b = line.color.b;
  arrow.color.a = 1.0;
  if (c.mode == "one_way") {
    arrow.points.push_back(c.portal_start);
    arrow.points.push_back(c.portal_end);
  } else {
    arrow.points.push_back(c.portal_start);
    arrow.points.push_back(c.portal_end);
  }
  array.markers.push_back(arrow);

  if (c.mode == "two_way") {
    auto arrow2 = arrow;
    arrow2.id = id++;
    arrow2.points.clear();
    arrow2.points.push_back(c.portal_end);
    arrow2.points.push_back(c.portal_start);
    array.markers.push_back(arrow2);
  }
}

void TopologyEditorTool::appendCurrentMarkers(visualization_msgs::msg::MarkerArray & array, int & id) const
{
  if (!current_region_points_.empty()) {
    auto line = makeBaseMarker("topology_current_region", id++, visualization_msgs::msg::Marker::LINE_STRIP);
    line.scale.x = 0.06;
    line.color.r = 1.0;
    line.color.g = 0.0;
    line.color.b = 1.0;
    line.color.a = 1.0;
    for (const auto & p : current_region_points_) {line.points.push_back(p);}
    array.markers.push_back(line);

    auto points = makeBaseMarker("topology_current_region_vertices", id++, visualization_msgs::msg::Marker::SPHERE_LIST);
    points.scale.x = points.scale.y = points.scale.z = 0.20;
    points.color.r = 0.45;
    points.color.g = 0.0;
    points.color.b = 0.45;
    points.color.a = 1.0;
    for (const auto & p : current_region_points_) {points.points.push_back(p);}
    array.markers.push_back(points);
  }
  if (!current_connector_points_.empty()) {
    auto points = makeBaseMarker("topology_current_connector", id++, visualization_msgs::msg::Marker::SPHERE_LIST);
    points.scale.x = points.scale.y = points.scale.z = 0.18;
    points.color.r = 1.0;
    points.color.g = 0.0;
    points.color.b = 1.0;
    points.color.a = 1.0;
    for (const auto & p : current_connector_points_) {points.points.push_back(p);}
    array.markers.push_back(points);
  }
}

void TopologyEditorTool::refreshMarkers()
{
  if (!marker_pub_) {return;}
  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker clear;
  clear.action = visualization_msgs::msg::Marker::DELETEALL;
  array.markers.push_back(clear);
  int id = 0;
  for (const auto & r : regions_) {appendRegionMarkers(array, r, id);}
  for (const auto & c : connectors_) {appendConnectorMarkers(array, c, id);}
  appendCurrentMarkers(array, id);
  marker_pub_->publish(array);
}

}  // namespace topology_map_editor

PLUGINLIB_EXPORT_CLASS(topology_map_editor::TopologyEditorTool, rviz_common::Tool)
