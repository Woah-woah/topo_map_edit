#ifndef TOPOLOGY_MAP_EDITOR__TOPOLOGY_EDITOR_PANEL_HPP_
#define TOPOLOGY_MAP_EDITOR__TOPOLOGY_EDITOR_PANEL_HPP_

#include <memory>
#include <string>
#include <vector>

#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QShortcut>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>
#include <QPointer>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <yaml-cpp/yaml.h>

#include "topology_map_editor/topology_types.hpp"
#include "topology_map_editor/topology_editor_tool.hpp"

namespace topology_map_editor
{

class TopologyEditorPanel : public rviz_common::Panel
{
  Q_OBJECT
public:
  explicit TopologyEditorPanel(QWidget * parent = nullptr);
  ~TopologyEditorPanel() override = default;
  void onInitialize() override;
  void raiseDock();

private Q_SLOTS:
  void bindToolIfAvailable();
  void openMapYaml();
  void openTopologyYaml();
  void saveTopologyYaml();
  void saveTopologyYamlAs();
  void drawRegionMode();
  void drawConnectorMode();
  void selectMode();
  void finishRegion();
  void undo();
  void cancel();
  void clearAll();
  void onTopologyChanged();
  void onConnectorPortalDrawn(geometry_msgs::msg::Point start, geometry_msgs::msg::Point end);
  void setStatusText(QString text);

private:
  void setupUi();
  bool loadMapYamlFile(const QString & yaml_file);
  bool publishMapFromImage(const QString & image_file, const YAML::Node & map_yaml);
  bool loadTopologyFile(const QString & yaml_file);
  bool saveTopologyFile(const QString & yaml_file);
  bool savePreviewPng(const QString & yaml_file);
  void updateCounts();
  QString relativeOrAbsoluteImagePath(const QString & yaml_file, const QString & image_value) const;

  TopologyEditorTool * tool_{nullptr};
  QTimer * bind_timer_{nullptr};

  QLabel * status_label_{nullptr};
  QLabel * counts_label_{nullptr};
  QLineEdit * map_path_edit_{nullptr};
  QLineEdit * topology_path_edit_{nullptr};
  QPushButton * select_btn_{nullptr};
  QPushButton * region_btn_{nullptr};
  QPushButton * connector_btn_{nullptr};

  QShortcut * undo_shortcut_{nullptr};
  QShortcut * finish_shortcut_{nullptr};
  QShortcut * escape_shortcut_{nullptr};
  QShortcut * draw_region_shortcut_{nullptr};
  QShortcut * draw_connector_shortcut_{nullptr};
  QShortcut * select_shortcut_{nullptr};
  QShortcut * save_shortcut_{nullptr};

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  nav_msgs::msg::OccupancyGrid current_map_;
  QString current_map_yaml_;
  QString current_map_image_;
  QString current_topology_yaml_;
};

extern QPointer<TopologyEditorPanel> g_topology_editor_panel;

}  // namespace topology_map_editor

#endif  // TOPOLOGY_MAP_EDITOR__TOPOLOGY_EDITOR_PANEL_HPP_
