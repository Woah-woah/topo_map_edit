#include "topology_map_editor/terrain_editor_panel.hpp"
#include "topology_map_editor/topology_editor_panel.hpp"

#include <QFileDialog>
#include <QFileInfo>
#include <QSettings>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <QDockWidget>
#include <QMainWindow>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/tool_manager.hpp>

namespace topology_map_editor
{
  QPointer<TerrainEditorPanel> g_terrain_editor_panel;

TerrainEditorPanel::TerrainEditorPanel(QWidget * parent) : rviz_common::Panel(parent)
{
  g_terrain_editor_panel = this;
  auto * main = new QVBoxLayout(this);
  main->setContentsMargins(10, 10, 10, 10);
  main->setSpacing(12);
  // 对齐现有拓扑面板的字体、按钮和状态卡片样式。
  setStyleSheet(
    "QWidget { color: #111827; font-size: 13px; }"
    "QGroupBox { font-weight: 700; font-size: 14px; color: #0f172a; margin-top: 10px; }"
    "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }"
    "QComboBox, QSpinBox { min-height: 30px; padding: 4px 8px; border: 1px solid #94a3b8; border-radius: 4px; background: #ffffff; }"
    "QPushButton { min-height: 32px; padding: 4px 10px; font-weight: 600; }");
  auto * title = new QLabel("地形语义地图编辑器");
  title->setStyleSheet("font-weight: 800; font-size: 18px; color: #0f172a; letter-spacing: 0.5px;");
  main->addWidget(title);

  auto * brush_group = new QGroupBox("编辑模式");
  auto * form = new QFormLayout(brush_group);
  form->setHorizontalSpacing(10);
  form->setVerticalSpacing(9);
  type_box_ = new QComboBox();
  type_box_->addItem("坡道（SLOPE）", TerrainMap::SLOPE);
  type_box_->addItem("隧道（TUNNEL）", TerrainMap::TUNNEL);
  type_box_->addItem("擦除（ERASE）", TerrainMap::NONE);
  brush_box_ = new QSpinBox();
  brush_box_->setRange(1, 30);
  brush_box_->setValue(3);
  brush_box_->setSuffix(" 格");
  form->addRow("地形类型", type_box_);
  form->addRow("笔刷大小（↑/↓）", brush_box_);
  auto * help = new QLabel("左键绘制 · Shift+左键直线 · ↑↓笔刷 · Ctrl+Z撤销");
  help->setWordWrap(true);
  help->setStyleSheet("color: #64748b; font-size: 11px;");
  form->addRow(help);
  main->addWidget(brush_group);

  auto * action_group = new QGroupBox("操作");
  auto * action_layout = new QVBoxLayout(action_group);
  action_layout->setSpacing(8);
  auto * activate = new QPushButton("启用地形绘制");
  auto * action_row = new QHBoxLayout();
  auto * undo = new QPushButton("撤销 Ctrl+Z");
  auto * clear = new QPushButton("清空地形");
  action_row->addWidget(undo);
  action_row->addWidget(clear);
  action_layout->addWidget(activate);
  action_layout->addLayout(action_row);
  main->addWidget(action_group);

  auto * file_group = new QGroupBox("地形文件（PGM / YAML）");
  auto * file_layout = new QVBoxLayout(file_group);
  file_layout->setSpacing(8);
  auto * row = new QHBoxLayout();
  auto * open = new QPushButton("打开地形");
  auto * save = new QPushButton("保存地形");
  row->addWidget(open);
  row->addWidget(save);
  file_layout->addLayout(row);
  main->addWidget(file_group);

  map_label_ = new QLabel();
  map_label_->setWordWrap(true);
  map_label_->setStyleSheet("font-size: 14px; font-weight: 700; color: #0f172a;");
  status_label_ = new QLabel("请在 RViz 工具栏添加地形编辑工具（TerrainEditorTool）。");
  status_label_->setWordWrap(true);
  status_label_->setStyleSheet(
    "font-size: 14px; font-weight: 600; color: #1d4ed8; background: #eff6ff;"
    "border: 1px solid #bfdbfe; border-radius: 6px; padding: 8px 10px;");
  main->addWidget(map_label_);
  main->addWidget(status_label_);
  main->addStretch(1);

  connect(type_box_, QOverload<int>::of(&QComboBox::currentIndexChanged),
    this, [this](int) {applyBrush();});
  connect(brush_box_, QOverload<int>::of(&QSpinBox::valueChanged),
    this, [this](int) {applyBrush();});
  connect(activate, &QPushButton::clicked, this, [this]() {
    bindToolIfAvailable();
    if (tool_) {getDisplayContext()->getToolManager()->setCurrentTool(tool_);}
    else {status_label_->setText("请先添加地形编辑工具（TerrainEditorTool）。");}
  });
  connect(undo, &QPushButton::clicked, this, [this]() {
    if (tool_) {tool_->undo();}
  });
  connect(open, &QPushButton::clicked, this, [this]() {
    if (!tool_ || !tool_->terrain().ready_) {status_label_->setText("请先添加地形编辑工具，并等待收到 /map 地图。"); return;}
    QSettings settings("topology_map_editor", "file_dialogs");
    const auto path = QFileDialog::getOpenFileName(
      this, "打开地形", settings.value("terrain_yaml").toString(), "YAML 文件 (*.yaml *.yml)");
    if (!path.isEmpty() && tool_ && tool_->openTerrain(path)) {
      settings.setValue("terrain_yaml", QFileInfo(path).absoluteFilePath());
    }
  });
  connect(save, &QPushButton::clicked, this, [this]() {
    if (!tool_ || !tool_->terrain().ready_) {status_label_->setText("请先添加地形编辑工具，并等待收到 /map 地图。"); return;}
    auto path = QFileDialog::getSaveFileName(this, "保存地形", "terrain.yaml", "YAML 文件 (*.yaml *.yml)");
    if (path.isEmpty() || !tool_) {return;}
    if (!path.endsWith(".yaml", Qt::CaseInsensitive) && !path.endsWith(".yml", Qt::CaseInsensitive)) {
      path += ".yaml";
    }
    tool_->saveTerrain(path);
  });
  connect(clear, &QPushButton::clicked, this, [this]() {
    if (!tool_) {return;}
    QMessageBox confirm(QMessageBox::Question, "清空地形",
      "清空所有地形语义？可用 Ctrl+Z 撤销。", QMessageBox::Yes | QMessageBox::No, this);
    confirm.setButtonText(QMessageBox::Yes, "清空");
    confirm.setButtonText(QMessageBox::No, "取消");
    confirm.setDefaultButton(QMessageBox::No);
    if (confirm.exec() == QMessageBox::Yes && tool_) {
      tool_->clearTerrain();
    }
  });
  updateStatus();
}

void TerrainEditorPanel::onInitialize()
{
  auto * timer = new QTimer(this);
  connect(timer, &QTimer::timeout, this, &TerrainEditorPanel::bindToolIfAvailable);
  timer->start(500);
  bindToolIfAvailable();

  // RViz creates the QDockWidget after the plugin panel. Retry briefly until both exist.
  auto * dock_timer = new QTimer(this);
  connect(dock_timer, &QTimer::timeout, this, [this, dock_timer]() {
    if (shareDockWithTopology()) {
      dock_timer->stop();
      dock_timer->deleteLater();
    }
  });
  dock_timer->start(100);
}

void TerrainEditorPanel::bindToolIfAvailable()
{
  if (tool_ == g_terrain_editor_tool) {return;}
  if (tool_) {disconnect(tool_, nullptr, this, nullptr);}
  tool_ = g_terrain_editor_tool;
  if (tool_) {
    connect(tool_, &TerrainEditorTool::terrainChanged, this, &TerrainEditorPanel::updateStatus);
    connect(tool_, &TerrainEditorTool::brushSizeChanged, this, [this](int size) {
      const QSignalBlocker blocker(brush_box_);
      brush_box_->setValue(size);
      updateStatus();
    });
    connect(tool_, &TerrainEditorTool::statusText, status_label_, &QLabel::setText);
    connect(tool_, &QObject::destroyed, this, [this]() {
      tool_ = nullptr;
      updateStatus();
      status_label_->setText("地形编辑工具已移除，请重新添加。");
    });
    applyBrush();
    status_label_->setText("已连接地形编辑工具；点击“启用地形绘制”开始编辑。");
  }
  updateStatus();
}

void TerrainEditorPanel::applyBrush()
{
  if (tool_) {
    tool_->setTerrainType(type_box_->currentData().toInt());
    tool_->setBrushSize(brush_box_->value());
  }
  updateStatus();
}

void TerrainEditorPanel::updateStatus()
{
  QString text = "等待 /map";
  if (tool_ && tool_->terrain().ready_) {
    const auto & map = tool_->terrain();
    text = QString("/map 已收到：%1 × %2\n分辨率：%3 米/格 | 坐标系：%4")
      .arg(map.geometry_.width).arg(map.geometry_.height)
      .arg(map.geometry_.resolution, 0, 'g', 8).arg(QString::fromStdString(map.frame_id_));
  }
  map_label_->setText(text + QString("\n地形：%1 | 笔刷：%2 格")
    .arg(type_box_->currentText()).arg(brush_box_->value()));
}

bool TerrainEditorPanel::shareDockWithTopology()
{
  if (!g_topology_editor_panel) {return false;}

  QDockWidget * terrain_dock = nullptr;
  QDockWidget * topology_dock = nullptr;

  QWidget * p = this;
  while (p) {
    terrain_dock = qobject_cast<QDockWidget *>(p);
    if (terrain_dock) {break;}
    p = p->parentWidget();
  }

  p = g_topology_editor_panel;

  while (p) {
    topology_dock = qobject_cast<QDockWidget *>(p);

    if (topology_dock) {break;}
    p = p->parentWidget();
  }

  if (!terrain_dock || !topology_dock) {
    return false;
  }

  auto * main_window = qobject_cast<QMainWindow *>(topology_dock->window());
  if (!main_window) {return false;}
  if (!main_window->tabifiedDockWidgets(topology_dock).contains(terrain_dock)) {
    main_window->tabifyDockWidget(topology_dock, terrain_dock);
  }
  // Topology's original dock position is the shared upper position and is the default tab.
  topology_dock->show();
  terrain_dock->show();
  if (g_terrain_editor_tool && g_terrain_editor_tool->isActive()) {
    terrain_dock->raise();
  } else {
    topology_dock->raise();
  }

  return true;
}

void TerrainEditorPanel::raiseDock()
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

PLUGINLIB_EXPORT_CLASS(topology_map_editor::TerrainEditorPanel, rviz_common::Panel)
