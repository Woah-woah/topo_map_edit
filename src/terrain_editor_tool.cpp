#include "topology_map_editor/terrain_editor_tool.hpp"
#include "topology_map_editor/topology_editor_panel.hpp"
#include "topology_map_editor/terrain_editor_panel.hpp"

#include <algorithm>
#include <cmath>
#include <QApplication>
#include <QKeyEvent>
#include <QMainWindow>
#include <QWindow>
#include <OgreCamera.h>
#include <OgrePlane.h>
#include <OgreRay.h>
#include <OgreViewport.h>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_rendering/render_window.hpp>

namespace topology_map_editor
{
namespace
{
// 已写入地形和 Shift 直线预览采用同一透明度，避免提交直线时颜色突变。
constexpr float kTerrainOverlayAlpha = 0.7F;
}  // namespace

QPointer<TerrainEditorTool> g_terrain_editor_tool;

TerrainEditorTool::TerrainEditorTool() = default;

TerrainEditorTool::~TerrainEditorTool()
{
  if (qApp) {qApp->removeEventFilter(this);}
  if (spin_timer_) {spin_timer_->stop();}
  if (marker_pub_ && rclcpp::ok()) {
    visualization_msgs::msg::MarkerArray array;
    for (int id = 1; id <= 2; ++id) {
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = terrain_.frame_id_;
      marker.ns = "terrain_semantics";
      marker.id = id;
      marker.action = visualization_msgs::msg::Marker::DELETE;
      array.markers.push_back(marker);
    }
    visualization_msgs::msg::Marker preview_marker;
    preview_marker.header.frame_id = terrain_.frame_id_;
    preview_marker.ns = "terrain_line_preview";
    preview_marker.id = 0;
    preview_marker.action = visualization_msgs::msg::Marker::DELETE;
    array.markers.push_back(preview_marker);
    marker_pub_->publish(array);
  }
  if (node_) {executor_.remove_node(node_);}
}

void TerrainEditorTool::onInitialize()
{
  setName("TerrainEditorTool");
  node_ = std::make_shared<rclcpp::Node>("terrain_editor_tool");
  const auto qos = rclcpp::QoS(1).reliable().transient_local();
  marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/terrain_editor/markers", qos);
  map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", qos, [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr map) {
      try {
        if (terrain_.updateGeometry(*map)) {
          cancelLineDrawing();
          refreshOverlay();
          emit terrainChanged();
          emit statusText("已收到 /map；地图尺寸或坐标信息变化，地形栅格和撤销记录已重置。");
        }
      } catch (const std::exception & e) {
        emit statusText(QString::fromUtf8(e.what()));
      }
    });
  executor_.add_node(node_);
  // 在 Qt GUI 线程执行回调，避免地图更新、绘制和文件读写并发。
  spin_timer_ = new QTimer(this);
  connect(spin_timer_, &QTimer::timeout, this, [this]() {
    if (rclcpp::ok()) {executor_.spin_some(std::chrono::milliseconds(5));}
  });
  spin_timer_->start(30);
  g_terrain_editor_tool = this;
}

void TerrainEditorTool::activate()
{
  active_ = true;
  cancelLineDrawing();
  qApp->installEventFilter(this);
  if (g_terrain_editor_panel) {
    g_terrain_editor_panel->raiseDock();
  }
  emit statusText("地形工具已激活：左键自由绘制，Shift+左键绘制直线，↑/↓ 调节笔刷，Ctrl+Z 撤销。");
}

void TerrainEditorTool::deactivate()
{
  active_ = false;
  qApp->removeEventFilter(this);
  cancelLineDrawing();
  terrain_.finishEdit();
}

bool TerrainEditorTool::eventFilter(QObject * watched, QEvent * event)
{
  if (event->type() != QEvent::ShortcutOverride && event->type() != QEvent::KeyPress) {
    return false;
  }
  auto * widget = qobject_cast<QWidget *>(watched);
  if (!widget && qobject_cast<QWindow *>(watched)) {widget = QApplication::activeWindow();}
  // 不拦截文件对话框或其他顶层窗口。
  if (!widget || !qobject_cast<QMainWindow *>(widget->window()) ||
    QApplication::activeModalWidget()) {return false;}
  auto * key = static_cast<QKeyEvent *>(event);
  const bool undo_key = key->key() == Qt::Key_Z && key->modifiers() == Qt::ControlModifier;
  const bool arrow_key = (key->key() == Qt::Key_Up || key->key() == Qt::Key_Down) &&
    key->modifiers() == Qt::NoModifier;
  if (!undo_key && !arrow_key) {return false;}
  // 在拓扑工具的全局 Ctrl+Z 快捷键触发前先接管快捷键覆盖事件。
  key->accept();
  if (event->type() == QEvent::KeyPress) {
    if (undo_key) {
      if (!key->isAutoRepeat()) {undo();}
    } else {
      setBrushSize(brush_size_ + (key->key() == Qt::Key_Up ? 1 : -1));
    }
  }
  return true;
}

void TerrainEditorTool::setTerrainType(int value)
{
  cancelLineDrawing();
  terrain_.finishEdit();
  if (value >= 0 && value <= 2) {terrain_type_ = static_cast<uint8_t>(value);}
  drawing_ = false;
  line_mode_ = false;
}
void TerrainEditorTool::setBrushSize(int size)
{
  cancelLineDrawing();
  const int next = std::max(1, std::min(30, size));
  if (next == brush_size_) {return;}
  terrain_.finishEdit();
  brush_size_ = next;
  drawing_ = false;
  line_mode_ = false;
  emit brushSizeChanged(brush_size_);
}

int TerrainEditorTool::processMouseEvent(rviz_common::ViewportMouseEvent & event)
{
  // 编辑工具自己处理鼠标分发，返回值只请求重绘。
  // 绘制前先转发滚轮事件，包括滚轮加左键的组合。
  if (event.type == QEvent::Wheel) {
    cancelLineDrawing();
    terrain_.finishEdit();
    if (event.panel && event.panel->getViewController()) {
      event.panel->getViewController()->handleMouseEvent(event);
    }
    return Render;
  }
  if (!terrain_.ready_ || !(event.leftDown() || event.left() || event.leftUp())) {
    cancelLineDrawing();
    return Render;
  }
  Ogre::Vector3 translation;
  Ogre::Quaternion rotation;
  if (!context_->getFrameManager()->getTransform(terrain_.frame_id_, translation, rotation)) {
    cancelLineDrawing();
    emit statusText("无法将地图坐标系转换到 RViz 固定坐标系，请检查 TF。");
    return Render;
  }
  auto * window = event.panel->getRenderWindow();
  auto * camera = rviz_rendering::RenderWindowOgreAdapter::getOgreCamera(window);
  auto * viewport = rviz_rendering::RenderWindowOgreAdapter::getOgreViewport(window);
  if (!camera || !viewport || !viewport->getActualWidth() || !viewport->getActualHeight()) {
    cancelLineDrawing();
    return Render;
  }
  // Humble 的视口鼠标事件和 Ogre 视口一样使用设备像素。
  const auto ray = camera->getCameraToViewportRay(
    static_cast<float>(event.x - viewport->getActualLeft()) / viewport->getActualWidth(),
    static_cast<float>(event.y - viewport->getActualTop()) / viewport->getActualHeight());
  const Ogre::Vector3 normal = rotation * Ogre::Vector3::UNIT_Z;
  const Ogre::Vector3 plane_point = translation + rotation *
    Ogre::Vector3(0, 0, terrain_.geometry_.origin.position.z);
  const auto hit = ray.intersects(Ogre::Plane(normal, plane_point));
  if (!hit.first) {
    cancelLineDrawing();
    return Render;
  }
  const auto local = rotation.Inverse() * (ray.getPoint(hit.second) - translation);
  int mx, my;
  if (!terrain_.worldToCell(local.x, local.y, mx, my)) {
    terrain_.finishEdit();
    cancelLineDrawing();
    return Render;
  }

  if (event.leftDown()) {
    clearLinePreview();
    terrain_.finishEdit();
    drawing_ = true;
    line_mode_ = event.shift();
    previous_x_ = mx;
    previous_y_ = my;
    line_start_x_ = mx;
    line_start_y_ = my;
    if (line_mode_) {
      emit statusText("直线绘制：保持 Shift 并在终点松开左键。");
      return Render;
    }
  }

  bool changed = false;
  if (line_mode_) {
    // 鼠标还在拖动：只显示预览，不修改 terrain_grid_
    if (event.left() && !event.leftUp()) {
      publishLinePreview(line_start_x_, line_start_y_, mx, my);
    }
    // 左键松开：真正画进去
    if (event.leftUp()) {
      clearLinePreview();
      changed = terrain_.paintLine(line_start_x_, line_start_y_, mx, my, brush_size_, terrain_type_);
      terrain_.finishEdit();

      drawing_ = false;
      line_mode_ = false;
    }
  } else {
    // 在两次鼠标事件之间插值，避免快速拖动时留下空隙。
    const int steps = std::max(std::abs(mx - previous_x_), std::abs(my - previous_y_));
    for (int i = 0; i <= steps; ++i) {
      const double t = steps ? static_cast<double>(i) / steps : 1.0;
      const int x = std::lround(previous_x_ + t * (mx - previous_x_));
      const int y = std::lround(previous_y_ + t * (my - previous_y_));
      changed |= terrain_.paint(x, y, brush_size_, terrain_type_);
    }
    if (event.leftUp()) {
      terrain_.finishEdit();
      drawing_ = false;
    }
  }
  previous_x_ = mx;
  previous_y_ = my;
  if (changed) {refreshOverlay(); emit terrainChanged();}
  return Render;
}

void TerrainEditorTool::publishLinePreview(int start_x, int start_y, int end_x, int end_y)
{
  if (!terrain_.ready_ || !marker_pub_) {
    return;
  }

  visualization_msgs::msg::MarkerArray array;
  visualization_msgs::msg::Marker marker;

  marker.header.frame_id = terrain_.frame_id_;

  marker.ns = "terrain_line_preview";
  marker.id = 0;

  marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
  marker.action = visualization_msgs::msg::Marker::ADD;

  marker.pose = terrain_.geometry_.origin; // 和 terrain overlay 使用同一个 origin
  marker.pose.position.z += 0.03;

  marker.scale.x = brush_size_ * terrain_.geometry_.resolution; // 预览线宽，大致对应笔刷宽度

  // 根据当前类型显示颜色
  if (terrain_type_ == TerrainMap::SLOPE) {
    marker.color.r = 1.0;
    marker.color.g = 0.0;
    marker.color.b = 0.0;
  } else if (terrain_type_ == TerrainMap::TUNNEL) {
    marker.color.r = 0.0;
    marker.color.g = 0.0;
    marker.color.b = 1.0;
  } else {
    // ERASE 预览
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
  }

  marker.color.a = kTerrainOverlayAlpha;
  marker.frame_locked = true;

  geometry_msgs::msg::Point start;
  start.x = (start_x + 0.5) * terrain_.geometry_.resolution;
  start.y = (start_y + 0.5) * terrain_.geometry_.resolution;
  start.z = 0.0;

  geometry_msgs::msg::Point end;
  end.x = (end_x + 0.5) * terrain_.geometry_.resolution;
  end.y = (end_y + 0.5) * terrain_.geometry_.resolution;
  end.z = 0.0;

  marker.points.push_back(start);
  marker.points.push_back(end);

  array.markers.push_back(marker);
  marker_pub_->publish(array);
  line_preview_visible_ = true;
}

void TerrainEditorTool::clearLinePreview()
{
  // Do not rely on local state here: RViz can retain a preview marker after a
  // missed release event or an interrupted tool switch.
  line_preview_visible_ = false;
  refreshOverlay();
}

void TerrainEditorTool::cancelLineDrawing()
{
  clearLinePreview();
  drawing_ = false;
  line_mode_ = false;
}

void TerrainEditorTool::refreshOverlay()
{
  if (!terrain_.ready_ || !marker_pub_) {return;}
  visualization_msgs::msg::MarkerArray array;
  for (int value = 1; value <= 2; ++value) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = terrain_.frame_id_;
    // 时间戳为零时，RViz 会使用最新的坐标变换。
    marker.ns = "terrain_semantics";
    marker.id = value;
    marker.type = visualization_msgs::msg::Marker::CUBE_LIST;
    marker.pose = terrain_.geometry_.origin;
    marker.pose.position.z += 0.01;
    marker.scale.x = marker.scale.y = terrain_.geometry_.resolution;
    marker.scale.z = 0.002;
    marker.color.r = value == TerrainMap::SLOPE ? 1.0 : 0.0;
    marker.color.b = value == TerrainMap::TUNNEL ? 1.0 : 0.0;
    marker.color.a = kTerrainOverlayAlpha;
    marker.frame_locked = true;
    for (size_t i = 0; i < terrain_.terrain_grid_.size(); ++i) {
      if (terrain_.terrain_grid_[i] != value) {continue;}
      geometry_msgs::msg::Point point;
      point.x = (i % terrain_.geometry_.width + 0.5) * terrain_.geometry_.resolution;
      point.y = (i / terrain_.geometry_.width + 0.5) * terrain_.geometry_.resolution;
      marker.points.push_back(point);
    }
    marker.action = marker.points.empty() ?
      visualization_msgs::msg::Marker::DELETE : visualization_msgs::msg::Marker::ADD;
    array.markers.push_back(std::move(marker));
  }
  // A complete overlay update always removes any stale Shift-preview marker.
  // This also makes Clear / Erase / Ctrl+Z remove preview ghosts even when the
  // local line_preview_visible_ flag is no longer accurate.
  visualization_msgs::msg::Marker preview_delete;
  preview_delete.header.frame_id = terrain_.frame_id_;
  preview_delete.ns = "terrain_line_preview";
  preview_delete.id = 0;
  preview_delete.action = visualization_msgs::msg::Marker::DELETE;
  array.markers.push_back(std::move(preview_delete));
  marker_pub_->publish(array);
}

bool TerrainEditorTool::openTerrain(const QString & path)
{
  try {
    terrain_.load(path.toStdString());
    cancelLineDrawing();
    refreshOverlay();
    emit terrainChanged();
    emit statusText("已加载地形（撤销记录已重置）：" + path);
    return true;
  } catch (const std::exception & e) {
    emit statusText("加载地形失败：" + QString::fromUtf8(e.what()));
    return false;
  }
}

bool TerrainEditorTool::saveTerrain(const QString & path)
{
  try {
    terrain_.save(path.toStdString());
    emit statusText("已保存地形 PGM / YAML：" + path);
    return true;
  } catch (const std::exception & e) {
    emit statusText("保存地形失败：" + QString::fromUtf8(e.what()));
    return false;
  }
}

void TerrainEditorTool::clearTerrain()
{
  if (!terrain_.ready_) {emit statusText("请先等待收到 /map 地图。"); return;}
  cancelLineDrawing();
  terrain_.clear();
  refreshOverlay();
  emit terrainChanged();
  emit statusText("地形已清空，可用 Ctrl+Z 撤销。");
}

void TerrainEditorTool::undo()
{
  // Ctrl+Z during a Shift preview cancels the uncommitted line before undoing history.
  cancelLineDrawing();
  if (!terrain_.undo()) {emit statusText("没有可撤销的地形编辑。"); return;}
  refreshOverlay();
  emit terrainChanged();
  emit statusText("已撤销上一次地形编辑。");
}
}  // namespace topology_map_editor

PLUGINLIB_EXPORT_CLASS(topology_map_editor::TerrainEditorTool, rviz_common::Tool)
