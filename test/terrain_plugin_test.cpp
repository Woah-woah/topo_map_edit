#include "topology_map_editor/terrain_editor_panel.hpp"
#include <QApplication>
#include <QElapsedTimer>
#include <QTemporaryDir>
#include <QThread>
#include <QKeyEvent>
#include <QMainWindow>
#include <QShortcut>
#include <QWheelEvent>
#include <cmath>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <pluginlib/class_loader.hpp>
#include <iostream>
#include <stdexcept>

void check(bool result, const char * message)
{
  if (!result) {throw std::runtime_error(message);}
}

int main(int argc, char ** argv)
{
  QApplication app(argc, argv);
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rclcpp::Node>("terrain_plugin_test");
    const auto qos = rclcpp::QoS(1).reliable().transient_local();
    auto publisher = node->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", qos);
    nav_msgs::msg::OccupancyGrid map;
    map.header.frame_id = "map";
    map.info.width = 3;
    map.info.height = 2;
    map.info.resolution = 0.5;
    map.info.origin.orientation.w = 1;
    map.data.assign(6, 0);
    publisher->publish(map);  // 在创建地形订阅前先发布。
    pluginlib::ClassLoader<rviz_common::Tool> tools("rviz_common", "rviz_common::Tool");
    pluginlib::ClassLoader<rviz_common::Panel> panels("rviz_common", "rviz_common::Panel");
    auto base = tools.createSharedInstance("topology_map_editor/TerrainEditorTool");
    auto tool = std::dynamic_pointer_cast<topology_map_editor::TerrainEditorTool>(base);
    check(tool != nullptr, "Terrain tool export");
    tool->onInitialize();
    auto panel = panels.createSharedInstance("topology_map_editor/TerrainEditorPanel");
    panel->onInitialize();
    auto topology_tool = tools.createSharedInstance("topology_map_editor/TopologyEditorTool");
    auto topology_panel = panels.createSharedInstance("topology_map_editor/TopologyEditorPanel");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    const auto wait = [&](const std::function<bool()> & condition) {
      QElapsedTimer timer;
      timer.start();
      while (!condition() && timer.elapsed() < 6000) {
        app.processEvents();
        executor.spin_some();
        QThread::msleep(10);
      }
      check(condition(), "Timed out waiting for ROS/Qt update");
    };
    wait([&]() {return tool->terrain().ready_;});
    QTemporaryDir dir;
    const auto path = dir.filePath("terrain.yaml");
    auto fixture = tool->terrain();
    fixture.paint(0, 0, 1, 1);
    fixture.paint(2, 1, 1, 2);
    fixture.save(path.toStdString());
    check(tool->openTerrain(path), "Load terrain through tool");
    // 没有视图控制器的视口必须安全忽略滚轮输入。
    // 尤其是滚轮加左键不能进入绘制或投影路径。
    rviz_common::RenderPanel render_panel;
    for (const int delta : {120, -120}) {
      for (const auto buttons : {Qt::NoButton, Qt::LeftButton}) {
        QWheelEvent wheel(QPointF(10, 10), QPointF(10, 10), QPoint(), QPoint(0, delta),
          buttons, Qt::NoModifier, Qt::NoScrollPhase, false);
        rviz_common::ViewportMouseEvent event(&render_panel, &wheel, 10, 10);
        tool->processMouseEvent(event);
        topology_tool->processMouseEvent(event);
        check(tool->terrain().terrain_grid_ == fixture.terrain_grid_,
          "Wheel event modified terrain");
      }
    }
    visualization_msgs::msg::MarkerArray::SharedPtr overlay;
    auto sub = node->create_subscription<visualization_msgs::msg::MarkerArray>(
      "/terrain_editor/markers", qos,
      [&](visualization_msgs::msg::MarkerArray::SharedPtr msg) {overlay = msg;});
    wait([&]() {return overlay && overlay->markers.size() == 3;});
    const auto & red = overlay->markers[0];
    const auto & blue = overlay->markers[1];
    const auto & preview = overlay->markers[2];
    check(red.points.size() == 1 && blue.points.size() == 1, "Late subscriber overlay");
    check(red.color.r == 1 && blue.color.b == 1 &&
      std::abs(red.color.a - 0.7F) < 1e-6F &&
      std::abs(blue.color.a - 0.7F) < 1e-6F, "Overlay colors");
    check(red.points[0].x == 0.25 && blue.points[0].y == 0.75 &&
      red.pose.position.z == 0.01, "Overlay cell centers");
    check(preview.ns == "terrain_line_preview" &&
      preview.action == visualization_msgs::msg::Marker::DELETE, "Stale preview cleanup");
    publisher->publish(map);
    // 留出一小段事件循环时间，让未变化地图的回调有机会执行。
    QElapsedTimer timer;
    timer.start();
    wait([&]() {return timer.elapsed() > 250;});
    check(tool->terrain().terrain_grid_ == fixture.terrain_grid_, "Repeated /map lost edits");
    overlay.reset();
    tool->clearTerrain();
    wait([&]() {return overlay != nullptr;});
    check(overlay->markers[0].action == visualization_msgs::msg::Marker::DELETE &&
      overlay->markers[1].action == visualization_msgs::msg::Marker::DELETE, "Clear overlay");
    QMainWindow window;
    auto * target = new QWidget(&window);
    window.setCentralWidget(target);
    auto * shortcut = new QShortcut(QKeySequence("Ctrl+Z"), &window);
    shortcut->setContext(Qt::ApplicationShortcut);
    int topology_undo = 0;
    QObject::connect(shortcut, &QShortcut::activated, [&]() {++topology_undo;});
    window.show();
    window.activateWindow();
    target->setFocus();
    app.processEvents();
    const auto press = [&](int key, Qt::KeyboardModifiers modifiers) {
      QKeyEvent override_event(QEvent::ShortcutOverride, key, modifiers);
      override_event.ignore();
      QApplication::sendEvent(target, &override_event);
      QKeyEvent key_event(QEvent::KeyPress, key, modifiers);
      QApplication::sendEvent(target, &key_event);
      return override_event.isAccepted();
    };
    tool->activate();
    check(press(Qt::Key_Up, Qt::NoModifier) && tool->brushSize() == 4, "Up brush");
    check(panel->findChild<QSpinBox *>()->value() == 4, "Brush UI sync");
    press(Qt::Key_Down, Qt::NoModifier);
    check(tool->brushSize() == 3, "Down brush");
    tool->setBrushSize(30);
    press(Qt::Key_Up, Qt::NoModifier);
    check(tool->brushSize() == 30, "Upper brush bound");
    tool->setBrushSize(1);
    press(Qt::Key_Down, Qt::NoModifier);
    check(tool->brushSize() == 1, "Lower brush bound");
    check(press(Qt::Key_Z, Qt::ControlModifier), "Terrain did not claim Ctrl+Z");
    check(tool->terrain().terrain_grid_ == fixture.terrain_grid_, "Keyboard undo clear");
    check(topology_undo == 0, "Terrain Ctrl+Z reached Topology shortcut");
    tool->deactivate();
    const int previous_size = tool->brushSize();
    press(Qt::Key_Up, Qt::NoModifier);
    check(tool->brushSize() == previous_size, "Inactive tool handled arrow");
    QKeyEvent inactive_override(QEvent::ShortcutOverride, Qt::Key_Z, Qt::ControlModifier);
    inactive_override.ignore();
    QApplication::sendEvent(target, &inactive_override);
    check(!inactive_override.isAccepted(), "Inactive Terrain claimed Ctrl+Z");
    window.close();
    map.info.width = 4;
    map.data.resize(8);
    publisher->publish(map);
    wait([&]() {return tool->terrain().geometry_.width == 4;});
    check(!tool->openTerrain(path), "Geometry mismatch accepted");
    // 工具移除后 QPointer 绑定必须变为空，面板本身仍然存活。
    tool.reset();
    base.reset();
    app.processEvents();
    check(topology_map_editor::g_terrain_editor_tool.isNull(), "Dangling tool binding");
    std::cout << "Four plugin exports, latched /map, Qt binding, overlay and tool lifetime passed.\n";
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
