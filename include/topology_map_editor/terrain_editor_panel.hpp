#ifndef TOPOLOGY_MAP_EDITOR__TERRAIN_EDITOR_PANEL_HPP_
#define TOPOLOGY_MAP_EDITOR__TERRAIN_EDITOR_PANEL_HPP_
#include <QComboBox>
#include <QLabel>
#include <QSpinBox>
#include <rviz_common/panel.hpp>
#include <QPointer>
#include "topology_map_editor/terrain_editor_tool.hpp"

namespace topology_map_editor
{
class TerrainEditorPanel : public rviz_common::Panel
{
  Q_OBJECT
public:
  explicit TerrainEditorPanel(QWidget * parent = nullptr);
  void onInitialize() override;
  void raiseDock();

private:
  void bindToolIfAvailable();
  void updateStatus();
  void applyBrush();
  QPointer<TerrainEditorTool> tool_;
  QComboBox * type_box_{nullptr};
  QSpinBox * brush_box_{nullptr};
  QLabel * map_label_{nullptr};
  QLabel * status_label_{nullptr};
  bool shareDockWithTopology();
};

extern QPointer<TerrainEditorPanel> g_terrain_editor_panel;

}  // namespace topology_map_editor
#endif // TOPOLOGY_MAP_EDITOR__TERRAIN_EDITOR_PANEL_HPP_
