#include "topology_map_editor/topology_editor_panel.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QSettings>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QImage>
#include <QInputDialog>
#include <QMessageBox>
#include <QPainter>
#include <QPen>
#include <QShortcut>
#include <QSpinBox>
#include <QString>
#include <QDockWidget>

#include <pluginlib/class_list_macros.hpp>
#include <yaml-cpp/yaml.h>

namespace topology_map_editor
{
  QPointer<TopologyEditorPanel> g_topology_editor_panel;

TopologyEditorPanel::TopologyEditorPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  g_topology_editor_panel = this;
  setupUi();
}

void TopologyEditorPanel::onInitialize()
{
  node_ = std::make_shared<rclcpp::Node>("topology_editor_panel");
  rclcpp::QoS qos(1);
  qos.reliable();
  qos.transient_local();
  map_pub_ = node_->create_publisher<nav_msgs::msg::OccupancyGrid>("map", qos);

  bind_timer_ = new QTimer(this);
  connect(bind_timer_, SIGNAL(timeout()), this, SLOT(bindToolIfAvailable()));
  bind_timer_->start(500);
  bindToolIfAvailable();
}

void TopologyEditorPanel::setupUi()
{
  auto * main = new QVBoxLayout(this);
  setStyleSheet(
    "QWidget { color: #111827; font-size: 13px; }"
    "QGroupBox { font-weight: 700; font-size: 14px; color: #0f172a; margin-top: 10px; }"
    "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px 0 4px; }"
    "QLabel { color: #111827; }"
    "QLineEdit { min-height: 30px; padding: 4px 8px; border: 1px solid #94a3b8; border-radius: 4px; background: #ffffff; }"
    "QPushButton { min-height: 32px; padding: 4px 10px; font-weight: 600; }"
  );

  auto * title = new QLabel("拓扑地图编辑器（C++ / RViz）");
  title->setStyleSheet("font-weight: 800; font-size: 18px; color: #0f172a; letter-spacing: 0.5px;");
  main->addWidget(title);

  auto * map_group = new QGroupBox("地图");
  auto * map_layout = new QHBoxLayout(map_group);
  map_path_edit_ = new QLineEdit();
  map_path_edit_->setPlaceholderText("map.yaml");
  auto * open_map_btn = new QPushButton("打开地图...");
  map_layout->addWidget(map_path_edit_);
  map_layout->addWidget(open_map_btn);
  main->addWidget(map_group);

  auto * topo_group = new QGroupBox("拓扑 YAML");
  auto * topo_layout = new QVBoxLayout(topo_group);
  auto * topo_row = new QHBoxLayout();
  topology_path_edit_ = new QLineEdit();
  topology_path_edit_->setPlaceholderText("topology.yaml");
  auto * open_topo_btn = new QPushButton("打开...");
  topo_row->addWidget(topology_path_edit_);
  topo_row->addWidget(open_topo_btn);
  topo_layout->addLayout(topo_row);
  auto * save_row = new QHBoxLayout();
  auto * save_btn = new QPushButton("保存");
  auto * save_as_btn = new QPushButton("另存为...");
  save_row->addWidget(save_btn);
  save_row->addWidget(save_as_btn);
  topo_layout->addLayout(save_row);
  main->addWidget(topo_group);

  auto * mode_group = new QGroupBox("编辑模式");
  auto * mode_layout = new QHBoxLayout(mode_group);
  select_btn_ = new QPushButton("选择");
  region_btn_ = new QPushButton("绘制区域");
  connector_btn_ = new QPushButton("绘制连接门");
  mode_layout->addWidget(select_btn_);
  mode_layout->addWidget(region_btn_);
  mode_layout->addWidget(connector_btn_);
  main->addWidget(mode_group);

  auto * action_group = new QGroupBox("操作");
  auto * action_layout = new QHBoxLayout(action_group);
  auto * finish_btn = new QPushButton("完成区域");
  auto * undo_btn = new QPushButton("撤销 Ctrl+Z");
  auto * cancel_btn = new QPushButton("取消 Esc");
  auto * clear_btn = new QPushButton("清空");
  action_layout->addWidget(finish_btn);
  action_layout->addWidget(undo_btn);
  action_layout->addWidget(cancel_btn);
  action_layout->addWidget(clear_btn);
  main->addWidget(action_group);
  auto * delete_btn = new QPushButton("删除选中 (Delete)");
  main->addWidget(delete_btn);
  connect(delete_btn, &QPushButton::clicked, this, [this]() {
    if (!tool_) {bindToolIfAvailable();}
    if (tool_) {tool_->deleteSelected();}
    else {status_label_->setText("工具尚未绑定，无法删除。");}
  });

  counts_label_ = new QLabel("区域：0 | 连接门：0");
  status_label_ = new QLabel("尚未绑定工具，请先在 RViz 中添加或选中 topology_map_editor/TopologyEditorTool。");
  counts_label_->setStyleSheet("font-size: 14px; font-weight: 700; color: #0f172a;");
  status_label_->setStyleSheet("font-size: 14px; font-weight: 600; color: #1d4ed8; background: #eff6ff; border: 1px solid #bfdbfe; border-radius: 6px; padding: 8px 10px;");
  status_label_->setWordWrap(true);
  main->addWidget(counts_label_);
  main->addWidget(status_label_);
  main->addStretch(1);

  connect(open_map_btn, SIGNAL(clicked()), this, SLOT(openMapYaml()));
  connect(open_topo_btn, SIGNAL(clicked()), this, SLOT(openTopologyYaml()));
  connect(save_btn, SIGNAL(clicked()), this, SLOT(saveTopologyYaml()));
  connect(save_as_btn, SIGNAL(clicked()), this, SLOT(saveTopologyYamlAs()));
  connect(select_btn_, SIGNAL(clicked()), this, SLOT(selectMode()));
  connect(region_btn_, SIGNAL(clicked()), this, SLOT(drawRegionMode()));
  connect(connector_btn_, SIGNAL(clicked()), this, SLOT(drawConnectorMode()));
  connect(finish_btn, SIGNAL(clicked()), this, SLOT(finishRegion()));
  connect(undo_btn, SIGNAL(clicked()), this, SLOT(undo()));
  connect(cancel_btn, SIGNAL(clicked()), this, SLOT(cancel()));
  connect(clear_btn, SIGNAL(clicked()), this, SLOT(clearAll()));

  undo_shortcut_ = new QShortcut(QKeySequence("Ctrl+Z"), this);
  undo_shortcut_->setContext(Qt::ApplicationShortcut);
  connect(undo_shortcut_, SIGNAL(activated()), this, SLOT(undo()));

  finish_shortcut_ = new QShortcut(QKeySequence(Qt::Key_Return), this);
  finish_shortcut_->setContext(Qt::ApplicationShortcut);
  connect(finish_shortcut_, SIGNAL(activated()), this, SLOT(finishRegion()));

  escape_shortcut_ = new QShortcut(QKeySequence(Qt::Key_Escape), this);
  escape_shortcut_->setContext(Qt::ApplicationShortcut);
  connect(escape_shortcut_, SIGNAL(activated()), this, SLOT(cancel()));

  draw_region_shortcut_ = new QShortcut(QKeySequence(Qt::Key_R), this);
  draw_region_shortcut_->setContext(Qt::ApplicationShortcut);
  connect(draw_region_shortcut_, SIGNAL(activated()), this, SLOT(drawRegionMode()));

  draw_connector_shortcut_ = new QShortcut(QKeySequence(Qt::Key_C), this);
  draw_connector_shortcut_->setContext(Qt::ApplicationShortcut);
  connect(draw_connector_shortcut_, SIGNAL(activated()), this, SLOT(drawConnectorMode()));

  select_shortcut_ = new QShortcut(QKeySequence(Qt::Key_V), this);
  select_shortcut_->setContext(Qt::ApplicationShortcut);
  connect(select_shortcut_, SIGNAL(activated()), this, SLOT(selectMode()));

  save_shortcut_ = new QShortcut(QKeySequence("Ctrl+S"), this);
  save_shortcut_->setContext(Qt::ApplicationShortcut);
  connect(save_shortcut_, SIGNAL(activated()), this, SLOT(saveTopologyYaml()));
}

void TopologyEditorPanel::bindToolIfAvailable()
{
  if (tool_ == g_topology_editor_tool && tool_ != nullptr) {
    return;
  }
  if (g_topology_editor_tool == nullptr) {
    return;
  }
  tool_ = g_topology_editor_tool;
  connect(tool_, SIGNAL(topologyChanged()), this, SLOT(onTopologyChanged()), Qt::UniqueConnection);
  connect(tool_, SIGNAL(connectorPortalDrawn(geometry_msgs::msg::Point,geometry_msgs::msg::Point)),
    this, SLOT(onConnectorPortalDrawn(geometry_msgs::msg::Point,geometry_msgs::msg::Point)), Qt::UniqueConnection);
  connect(tool_, SIGNAL(statusText(QString)), this, SLOT(setStatusText(QString)), Qt::UniqueConnection);
  status_label_->setText("已绑定到拓扑编辑工具。");
  updateCounts();
}

void TopologyEditorPanel::openMapYaml()
{
  QSettings settings("topology_map_editor", "file_dialogs");
  const QString file = QFileDialog::getOpenFileName(
    this, "打开 Nav2 map.yaml",
    settings.value("map_yaml", "/home/sb/nav2027_origin/src/bringup/map/").toString(),
    "YAML (*.yaml *.yml)");
  if (file.isEmpty()) {return;}
  if (loadMapYamlFile(file)) {
    settings.setValue("map_yaml", QFileInfo(file).absoluteFilePath());
    current_map_yaml_ = file;
    map_path_edit_->setText(file);
      status_label_->setText("已加载并发布地图：" + file);
  }
}

QString TopologyEditorPanel::relativeOrAbsoluteImagePath(const QString & yaml_file, const QString & image_value) const
{
  QFileInfo image_info(image_value);
  if (image_info.isAbsolute()) {
    return image_value;
  }
  QFileInfo yaml_info(yaml_file);
  return yaml_info.absoluteDir().absoluteFilePath(image_value);
}

bool TopologyEditorPanel::loadMapYamlFile(const QString & yaml_file)
{
  try {
    const YAML::Node map_yaml = YAML::LoadFile(yaml_file.toStdString());
    if (!map_yaml["image"] || !map_yaml["resolution"] || !map_yaml["origin"]) {
        QMessageBox::warning(this, "地图错误", "map.yaml 需要包含 image、resolution 和 origin 字段。");
      return false;
    }
    const QString image = relativeOrAbsoluteImagePath(yaml_file, QString::fromStdString(map_yaml["image"].as<std::string>()));
    return publishMapFromImage(image, map_yaml);
  } catch (const std::exception & e) {
    QMessageBox::warning(this, "地图错误", e.what());
    return false;
  }
}

bool TopologyEditorPanel::publishMapFromImage(const QString & image_file, const YAML::Node & map_yaml)
{
  QImage image(image_file);
  if (image.isNull()) {
    QMessageBox::warning(this, "地图错误", "加载图片失败：" + image_file);
    return false;
  }
  image = image.convertToFormat(QImage::Format_Grayscale8);

  const double resolution = map_yaml["resolution"].as<double>();
  const auto origin = map_yaml["origin"];
  const double origin_x = origin[0].as<double>();
  const double origin_y = origin[1].as<double>();
  const double origin_yaw = origin.size() >= 3 ? origin[2].as<double>() : 0.0;
  const double occupied_thresh = map_yaml["occupied_thresh"] ? map_yaml["occupied_thresh"].as<double>() : 0.65;
  const double free_thresh = map_yaml["free_thresh"] ? map_yaml["free_thresh"].as<double>() : 0.25;
  const int negate = map_yaml["negate"] ? map_yaml["negate"].as<int>() : 0;

  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = "map";
  grid.header.stamp = node_->now();
  grid.info.resolution = resolution;
  grid.info.width = image.width();
  grid.info.height = image.height();
  grid.info.origin.position.x = origin_x;
  grid.info.origin.position.y = origin_y;
  grid.info.origin.orientation.z = std::sin(origin_yaw * 0.5);
  grid.info.origin.orientation.w = std::cos(origin_yaw * 0.5);
  grid.data.resize(grid.info.width * grid.info.height);

  for (int y = 0; y < image.height(); ++y) {
    for (int x = 0; x < image.width(); ++x) {
      const int pixel = qGray(image.pixel(x, y));
      double occ = negate ? (static_cast<double>(pixel) / 255.0) : (1.0 - static_cast<double>(pixel) / 255.0);
      int8_t value = -1;
      if (occ > occupied_thresh) {
        value = 100;
      } else if (occ < free_thresh) {
        value = 0;
      } else {
        value = -1;
      }
      const int map_y = image.height() - 1 - y;
      grid.data[map_y * image.width() + x] = value;
    }
  }
  current_map_ = grid;
  current_map_image_ = image_file;
  map_pub_->publish(current_map_);
  return true;
}

void TopologyEditorPanel::openTopologyYaml()
{
  QSettings settings("topology_map_editor", "file_dialogs");
  const QString file = QFileDialog::getOpenFileName(
    this, "打开 topology.yaml",
    settings.value("topology_yaml", "/home/sb/nav2027_origin/src/navigation/topology_global_planner/config/").toString(),
    "YAML (*.yaml *.yml)");
  if (file.isEmpty()) {return;}
  if (loadTopologyFile(file)) {
    settings.setValue("topology_yaml", QFileInfo(file).absoluteFilePath());
    current_topology_yaml_ = file;
    topology_path_edit_->setText(file);
      status_label_->setText("已加载拓扑文件：" + file);
  }
}

bool TopologyEditorPanel::loadTopologyFile(const QString & yaml_file)
{
  if (!tool_) {bindToolIfAvailable();}
  if (!tool_) {
    QMessageBox::warning(this, "工具错误", "请先打开并激活 TopologyEditorTool。");
    return false;
  }
  try {
    YAML::Node root = YAML::LoadFile(yaml_file.toStdString());
    std::vector<Region> regions;
    std::vector<Connector> connectors;
    if (root["regions"]) {
      for (const auto & rnode : root["regions"]) {
        Region r;
        r.id = rnode["id"] ? rnode["id"].as<std::string>() : "R" + std::to_string(regions.size() + 1);
        r.name = rnode["name"] ? rnode["name"].as<std::string>() : r.id;
        if (rnode["polygon"]) {
          for (const auto & pnode : rnode["polygon"]) {
            geometry_msgs::msg::Point p;
            p.x = pnode["x"].as<double>();
            p.y = pnode["y"].as<double>();
            p.z = 0.0;
            r.polygon.push_back(p);
          }
        }
        regions.push_back(r);
      }
    }
    if (root["connectors"]) {
      for (const auto & cnode : root["connectors"]) {
        Connector c;
        c.id = cnode["id"] ? cnode["id"].as<std::string>() : "C" + std::to_string(connectors.size() + 1);
        c.from = cnode["from"] ? cnode["from"].as<std::string>() : "";
        c.to = cnode["to"] ? cnode["to"].as<std::string>() : "";
        c.mode = cnode["mode"] ? cnode["mode"].as<std::string>() : "two_way";
        c.action = cnode["action"] ? cnode["action"].as<std::string>() : "down";
        c.cost = cnode["cost"] ? cnode["cost"].as<double>() : 1.0;
        if (cnode["portal"]) {
          auto start = cnode["portal"]["start"];
          auto end = cnode["portal"]["end"];
          c.portal_start.x = start["x"].as<double>();
          c.portal_start.y = start["y"].as<double>();
          c.portal_end.x = end["x"].as<double>();
          c.portal_end.y = end["y"].as<double>();
        } else if (cnode["waypoint"]) {
          auto wp = cnode["waypoint"];
          c.portal_start.x = wp["x"].as<double>() - 0.1;
          c.portal_start.y = wp["y"].as<double>();
          c.portal_end.x = wp["x"].as<double>() + 0.1;
          c.portal_end.y = wp["y"].as<double>();
        }
        connectors.push_back(c);
      }
    }
    tool_->setTopology(regions, connectors);
    return true;
  } catch (const std::exception & e) {
    QMessageBox::warning(this, "拓扑错误", e.what());
    return false;
  }
}

void TopologyEditorPanel::saveTopologyYaml()
{
  QString file = topology_path_edit_->text().trimmed();
  if (file.isEmpty()) {
    saveTopologyYamlAs();
    return;
  }
  if (saveTopologyFile(file)) {
    current_topology_yaml_ = file;
      status_label_->setText("已保存拓扑文件：" + file);
  }
}

void TopologyEditorPanel::saveTopologyYamlAs()
{
  const QString file = QFileDialog::getSaveFileName(this, "保存 topology.yaml", topology_path_edit_->text(), "YAML (*.yaml *.yml)");
  if (file.isEmpty()) {return;}
  topology_path_edit_->setText(file);
  if (saveTopologyFile(file)) {
    current_topology_yaml_ = file;
      status_label_->setText("已保存拓扑文件：" + file);
  }
}

bool TopologyEditorPanel::saveTopologyFile(const QString & yaml_file)
{
  if (!tool_) {bindToolIfAvailable();}
  if (!tool_) {
    QMessageBox::warning(this, "工具错误", "请先打开并激活 TopologyEditorTool。");
    return false;
  }
  try {
    YAML::Emitter out;
    out << YAML::BeginMap;
    out << YAML::Key << "regions" << YAML::Value << YAML::BeginSeq;
    for (const auto & r : tool_->regions()) {
      out << YAML::BeginMap;
      out << YAML::Key << "id" << YAML::Value << r.id;
      out << YAML::Key << "name" << YAML::Value << (r.name.empty() ? r.id : r.name);
      out << YAML::Key << "polygon" << YAML::Value << YAML::BeginSeq;
      for (const auto & p : r.polygon) {
        out << YAML::Flow << YAML::BeginMap << YAML::Key << "x" << YAML::Value << p.x << YAML::Key << "y" << YAML::Value << p.y << YAML::EndMap;
      }
      out << YAML::EndSeq;
      out << YAML::EndMap;
    }
    out << YAML::EndSeq;
    out << YAML::Key << "connectors" << YAML::Value << YAML::BeginSeq;
    for (const auto & c : tool_->connectors()) {
      out << YAML::BeginMap;
      out << YAML::Key << "id" << YAML::Value << c.id;
      out << YAML::Key << "from" << YAML::Value << c.from;
      out << YAML::Key << "to" << YAML::Value << c.to;
      out << YAML::Key << "mode" << YAML::Value << c.mode;
      out << YAML::Key << "action" << YAML::Value << c.action;
      out << YAML::Key << "portal" << YAML::Value << YAML::BeginMap;
      out << YAML::Key << "start" << YAML::Value << YAML::Flow << YAML::BeginMap << YAML::Key << "x" << YAML::Value << c.portal_start.x << YAML::Key << "y" << YAML::Value << c.portal_start.y << YAML::EndMap;
      out << YAML::Key << "end" << YAML::Value << YAML::Flow << YAML::BeginMap << YAML::Key << "x" << YAML::Value << c.portal_end.x << YAML::Key << "y" << YAML::Value << c.portal_end.y << YAML::EndMap;
      out << YAML::EndMap;
      out << YAML::Key << "cost" << YAML::Value << c.cost;
      out << YAML::EndMap;
    }
    out << YAML::EndSeq;
    out << YAML::EndMap;

    std::ofstream fout(yaml_file.toStdString());
    fout << out.c_str() << std::endl;
    fout.close();
    savePreviewPng(yaml_file);
    return true;
  } catch (const std::exception & e) {
    QMessageBox::warning(this, "保存错误", e.what());
    return false;
  }
}

bool TopologyEditorPanel::savePreviewPng(const QString & yaml_file)
{
  if (!tool_ || current_map_image_.isEmpty()) {return false;}
  QImage image(current_map_image_);
  if (image.isNull()) {return false;}
  image = image.convertToFormat(QImage::Format_RGB32);
  QPainter painter(&image);
  painter.setRenderHint(QPainter::Antialiasing);

  auto worldToPixel = [&](double wx, double wy) {
    const double res = current_map_.info.resolution;
    const double ox = current_map_.info.origin.position.x;
    const double oy = current_map_.info.origin.position.y;
    const int px = static_cast<int>((wx - ox) / res);
    const int py_from_bottom = static_cast<int>((wy - oy) / res);
    const int py = image.height() - 1 - py_from_bottom;
    return QPoint(px, py);
  };

  painter.setPen(QPen(QColor(0, 140, 255), 2));
  painter.setBrush(QColor(0, 140, 255, 45));
  for (const auto & r : tool_->regions()) {
    QPolygon poly;
    for (const auto & p : r.polygon) {poly << worldToPixel(p.x, p.y);}
    painter.drawPolygon(poly);
    if (!poly.isEmpty()) {painter.drawText(poly.boundingRect().center(), QString::fromStdString(r.id));}
  }
  for (const auto & c : tool_->connectors()) {
    painter.setPen(QPen(c.mode == "one_way" ? QColor(255, 120, 0) : QColor(0, 200, 0), 4));
    painter.drawLine(worldToPixel(c.portal_start.x, c.portal_start.y), worldToPixel(c.portal_end.x, c.portal_end.y));
  }
  painter.end();

  QFileInfo info(yaml_file);
  const QString png = info.absolutePath() + "/" + info.completeBaseName() + ".png";
  return image.save(png);
}

void TopologyEditorPanel::drawRegionMode()
{
  if (!tool_) {bindToolIfAvailable();}
  if (!tool_) {
    status_label_->setText("工具尚未绑定，请先在 Tools 中添加或选中 topology_map_editor/TopologyEditorTool。");
    return;
  }
  tool_->setMode(TopologyEditorTool::EditMode::DrawRegion);
  status_label_->setText("当前为绘制区域模式，请确保 RViz 工具栏已选中 TopologyEditorTool，然后左键点击地图添加顶点。");
}

void TopologyEditorPanel::drawConnectorMode()
{
  if (!tool_) {bindToolIfAvailable();}
  if (!tool_) {
    status_label_->setText("工具尚未绑定，请先在 Tools 中添加或选中 topology_map_editor/TopologyEditorTool。");
    return;
  }
  tool_->setMode(TopologyEditorTool::EditMode::DrawConnector);
  status_label_->setText("当前为绘制连接门模式，请确保 RViz 工具栏已选中 TopologyEditorTool，然后依次点击起点和终点。");
}

void TopologyEditorPanel::selectMode()
{
  if (!tool_) {bindToolIfAvailable();}
  if (!tool_) {
    status_label_->setText("工具尚未绑定，请先在 Tools 中添加或选中 topology_map_editor/TopologyEditorTool。");
    return;
  }
  tool_->setMode(TopologyEditorTool::EditMode::Select);
  status_label_->setText("当前为选择模式，请确保 RViz 工具栏已选中 TopologyEditorTool。先选中对象，再点击顶点可拖动。");
}

void TopologyEditorPanel::finishRegion()
{
  if (!tool_) {bindToolIfAvailable();}
  if (tool_) {tool_->finishRegion();} else {status_label_->setText("工具尚未绑定，无法完成区域绘制。");}
}

void TopologyEditorPanel::undo()
{
  if (!tool_) {bindToolIfAvailable();}
  if (tool_) {tool_->undo();} else {status_label_->setText("工具尚未绑定，无法撤销。");}
}

void TopologyEditorPanel::cancel()
{
  if (!tool_) {bindToolIfAvailable();}
  if (tool_) {tool_->cancelCurrent();} else {status_label_->setText("工具尚未绑定，无法取消当前操作。");}
}

void TopologyEditorPanel::clearAll()
{
  if (!tool_) {return;}
  if (QMessageBox::question(this, "清空拓扑", "确定要清空所有区域和连接门吗？") == QMessageBox::Yes) {
    tool_->clearAll();
  }
}

void TopologyEditorPanel::onTopologyChanged()
{
  updateCounts();
}

void TopologyEditorPanel::updateCounts()
{
  if (!tool_) {
    counts_label_->setText("区域：0 | 连接门：0");
    return;
  }
  counts_label_->setText(QString("区域：%1 | 连接门：%2")
    .arg(tool_->regions().size())
    .arg(tool_->connectors().size()));
}

void TopologyEditorPanel::onConnectorPortalDrawn(geometry_msgs::msg::Point start, geometry_msgs::msg::Point end)
{
  if (!tool_) {return;}
  QDialog dialog(this);
  dialog.setWindowTitle("新建连接门");
  auto * layout = new QFormLayout(&dialog);

  const std::string auto_from = tool_->regionIdAtPoint(start);
  const std::string auto_to = tool_->regionIdAtPoint(end);

  auto * id_edit = new QLineEdit(QString::fromStdString(tool_->nextConnectorId()));
  auto * from_box = new QComboBox();
  auto * to_box = new QComboBox();
  from_box->addItem("未选择", "");
  to_box->addItem("未选择", "");
  int from_index = -1;
  int to_index = -1;
  for (const auto & r : tool_->regions()) {
    from_box->addItem(QString::fromStdString(r.id), QString::fromStdString(r.id));
    to_box->addItem(QString::fromStdString(r.id), QString::fromStdString(r.id));
    if (r.id == auto_from) {
      from_index = from_box->count() - 1;
    }
    if (r.id == auto_to) {
      to_index = to_box->count() - 1;
    }
  }
  if (from_index >= 0) {
    from_box->setCurrentIndex(from_index);
  } else {
    from_box->setCurrentIndex(0);
  }
  if (to_index >= 0) {
    to_box->setCurrentIndex(to_index);
  } else {
    to_box->setCurrentIndex(0);
  }
  auto * mode_box = new QComboBox();
  mode_box->addItem("双向", "two_way");
  mode_box->addItem("单向", "one_way");
  auto * action_box = new QComboBox();
  action_box->addItem("down", "down");
  action_box->addItem("step", "step");
  action_box->addItem("none", "none");
  auto * cost_spin = new QDoubleSpinBox();
  cost_spin->setRange(0.001, 100000.0);
  cost_spin->setDecimals(3);
  cost_spin->setValue(1.0);
  auto * inferred_label = new QLabel(
    QString("自动识别：起点区域 = %1，终点区域 = %2")
      .arg(auto_from.empty() ? "未识别" : QString::fromStdString(auto_from))
      .arg(auto_to.empty() ? "未识别" : QString::fromStdString(auto_to)));
  inferred_label->setWordWrap(true);
  inferred_label->setStyleSheet("color: #1d4ed8; font-weight: 600;");

  layout->addRow("编号", id_edit);
  layout->addRow("起始区域", from_box);
  layout->addRow("目标区域", to_box);
  layout->addRow("通行模式", mode_box);
  layout->addRow("动作", action_box);
  layout->addRow("代价", cost_spin);
  layout->addRow("自动判断", inferred_label);
  auto * buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  layout->addRow(buttons);
  connect(buttons, SIGNAL(rejected()), &dialog, SLOT(reject()));
  connect(buttons->button(QDialogButtonBox::Ok), &QPushButton::clicked, this, [
    &dialog, from_box, to_box, inferred_label, this]() {
      if (from_box->currentData().toString().isEmpty() || to_box->currentData().toString().isEmpty()) {
        const QString warning = "连接门的起始区域或目标区域未识别，请先手动选择后再确认。";
        inferred_label->setText(warning);
        inferred_label->setStyleSheet("color: #b91c1c; font-weight: 700;");
        status_label_->setText(warning);
        return;
      }
      dialog.accept();
    });

  if (dialog.exec() != QDialog::Accepted) {
    status_label_->setText("已取消创建连接门。");
    return;
  }
  Connector c;
  c.id = id_edit->text().trimmed().toStdString();
  c.from = from_box->currentData().toString().toStdString();
  c.to = to_box->currentData().toString().toStdString();
  c.mode = mode_box->currentData().toString().toStdString();
  c.action = action_box->currentData().toString().toStdString();
  c.cost = cost_spin->value();
  c.portal_start = start;
  c.portal_end = end;
  tool_->addConnector(c);
}

void TopologyEditorPanel::setStatusText(QString text)
{
  status_label_->setText(text);
}

void TopologyEditorPanel::raiseDock()
{
  QWidget * p = this;

  while (p) {
    auto * dock = qobject_cast<QDockWidget *>(p);

    if (dock) {
      dock->show();
      dock->raise();
      return;
    }

    p = p->parentWidget();
  }
}
}  // namespace topology_map_editor

PLUGINLIB_EXPORT_CLASS(topology_map_editor::TopologyEditorPanel, rviz_common::Panel)
