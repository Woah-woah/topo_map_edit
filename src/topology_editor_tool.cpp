#include "topology_map_editor/topology_editor_tool.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include <QEvent>
#include <QKeyEvent>
#include <rviz_common/render_panel.hpp>
#include <OgreVector3.h>
#include <pluginlib/class_list_macros.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace topology_map_editor
{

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
  emit statusText("Topology tool ready. Use panel buttons to choose mode.");
  refreshMarkers();
}

void TopologyEditorTool::activate()
{
  emit statusText("Topology editor activated.");
  refreshMarkers();
}

void TopologyEditorTool::deactivate()
{
  cancelCurrent();
  emit statusText("Topology editor deactivated.");
}

void TopologyEditorTool::setMode(EditMode mode)
{
  mode_ = mode;
  current_connector_points_.clear();
  if (mode_ == EditMode::Select) {
    emit statusText("Select mode: click region or portal to highlight.");
  } else if (mode_ == EditMode::DrawRegion) {
    emit statusText("Draw Region: left click vertices, Enter/right click to finish, Ctrl+Z to undo. Snap is enabled.");
  } else {
    emit statusText("Draw Connector: left click portal start and end, Ctrl+Z to undo. Snap is enabled.");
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
  geometry_msgs::msg::Point p;
  if (!getMousePoint(event, p)) {
    return Render;
  }

  if (event.leftDown()) {
    if (mode_ == EditMode::DrawRegion) {
      std::string snap_type;
      const auto snapped = applySnap(p, &snap_type);
      current_region_points_.push_back(snapped);
      refreshMarkers();
      if (!snap_type.empty()) {
        emit statusText(QString("Region point added with snap(%1): (%2, %3)")
          .arg(QString::fromStdString(snap_type))
          .arg(snapped.x, 0, 'f', 3).arg(snapped.y, 0, 'f', 3));
      } else {
        emit statusText(QString("Region point added: (%1, %2)").arg(snapped.x, 0, 'f', 3).arg(snapped.y, 0, 'f', 3));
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
          emit statusText(QString("Portal start selected with snap(%1): (%2, %3)")
            .arg(QString::fromStdString(snap_type))
            .arg(snapped.x, 0, 'f', 3).arg(snapped.y, 0, 'f', 3));
        } else {
          emit statusText(QString("Portal start selected: (%1, %2)").arg(snapped.x, 0, 'f', 3).arg(snapped.y, 0, 'f', 3));
        }
      }
    } else {
      selected_region_ = nearestRegionIndex(p);
      selected_connector_ = nearestConnectorIndex(p);
      if (selected_connector_ >= 0) {
        selected_region_ = -1;
        emit statusText(QString("Selected connector %1").arg(QString::fromStdString(connectors_[selected_connector_].id)));
      } else if (selected_region_ >= 0) {
        emit statusText(QString("Selected region %1").arg(QString::fromStdString(regions_[selected_region_].id)));
      } else {
        emit statusText("Nothing selected.");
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
    emit statusText("Undo: removed last region vertex.");
  } else if (mode_ == EditMode::DrawConnector && !current_connector_points_.empty()) {
    current_connector_points_.pop_back();
    emit statusText("Undo: removed portal start point.");
  } else if (!history_.empty()) {
    const auto last = history_.back();
    history_.pop_back();
    if (last == ActionType::Connector && !connectors_.empty()) {
      connectors_.pop_back();
      emit statusText("Undo: removed last connector.");
    } else if (last == ActionType::Region && !regions_.empty()) {
      regions_.pop_back();
      emit statusText("Undo: removed last region.");
    }
    emit topologyChanged();
  } else {
    emit statusText("Nothing to undo.");
  }
  refreshMarkers();
}

void TopologyEditorTool::cancelCurrent()
{
  current_region_points_.clear();
  current_connector_points_.clear();
  refreshMarkers();
  emit statusText("Current drawing cancelled.");
}

void TopologyEditorTool::finishRegion()
{
  if (current_region_points_.size() < 3) {
    emit statusText("Region needs at least 3 vertices.");
    return;
  }
  Region region;
  region.id = nextRegionId();
  region.name = region.id;
  region.polygon = current_region_points_;
  regions_.push_back(region);
  history_.push_back(ActionType::Region);
  current_region_points_.clear();
  selected_region_ = static_cast<int>(regions_.size()) - 1;
  selected_connector_ = -1;
  emit topologyChanged();
  emit statusText(QString("Created region %1").arg(QString::fromStdString(region.id)));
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
  emit topologyChanged();
  emit statusText("Cleared topology.");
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
  emit topologyChanged();
  refreshMarkers();
}

void TopologyEditorTool::addRegion(const Region & region)
{
  regions_.push_back(region);
  history_.push_back(ActionType::Region);
  emit topologyChanged();
  refreshMarkers();
}

void TopologyEditorTool::addConnector(const Connector & connector)
{
  connectors_.push_back(connector);
  history_.push_back(ActionType::Connector);
  selected_connector_ = static_cast<int>(connectors_.size()) - 1;
  selected_region_ = -1;
  emit topologyChanged();
  emit statusText(QString("Created connector %1").arg(QString::fromStdString(connector.id)));
  refreshMarkers();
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

  // 顶点吸附优先级最高，保证相邻 region 真的共点。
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
  const float r = selected ? 1.0f : 0.0f;
  const float g = selected ? 0.25f : 0.6f;
  const float b = selected ? 0.1f : 1.0f;

  if (region.polygon.size() >= 3) {
    auto fill = makeBaseMarker("topology_regions_fill", id++, visualization_msgs::msg::Marker::TRIANGLE_LIST);
    fill.scale.x = fill.scale.y = fill.scale.z = 1.0;
    fill.color.r = r;
    fill.color.g = g;
    fill.color.b = b;
    fill.color.a = 0.20;
    for (size_t i = 1; i + 1 < region.polygon.size(); ++i) {
      fill.points.push_back(region.polygon[0]);
      fill.points.push_back(region.polygon[i]);
      fill.points.push_back(region.polygon[i + 1]);
    }
    array.markers.push_back(fill);
  }

  if (region.polygon.size() >= 2) {
    auto line = makeBaseMarker("topology_regions_outline", id++, visualization_msgs::msg::Marker::LINE_STRIP);
    line.scale.x = selected ? 0.08 : 0.04;
    line.color.r = r;
    line.color.g = g;
    line.color.b = b;
    line.color.a = 1.0;
    for (const auto & p : region.polygon) {line.points.push_back(p);}
    if (region.polygon.size() >= 3) {line.points.push_back(region.polygon.front());}
    array.markers.push_back(line);
  }

  if (!region.polygon.empty()) {
    auto text = makeBaseMarker("topology_region_labels", id++, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
    text.pose.position = centroid(region.polygon);
    text.scale.z = 0.35;
    text.color.r = 0.0;
    text.color.g = 0.0;
    text.color.b = 0.0;
    text.color.a = 1.0;
    text.text = region.name.empty() ? region.id : region.id + "\n" + region.name;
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

  geometry_msgs::msg::Point mid;
  mid.x = 0.5 * (c.portal_start.x + c.portal_end.x);
  mid.y = 0.5 * (c.portal_start.y + c.portal_end.y);
  mid.z = 0.1;
  auto text = makeBaseMarker("topology_connector_labels", id++, visualization_msgs::msg::Marker::TEXT_VIEW_FACING);
  text.pose.position = mid;
  text.scale.z = 0.28;
  text.color.r = 0.0;
  text.color.g = 0.0;
  text.color.b = 0.0;
  text.color.a = 1.0;
  std::ostringstream ss;
  ss << c.id << "\n" << c.from << "->" << c.to << "\n" << c.mode << " cost=" << c.cost;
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
