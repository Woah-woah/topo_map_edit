# 拓扑与地形地图编辑器

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?style=flat-square&logo=ros)
![RViz2 插件](https://img.shields.io/badge/RViz2-Plugin-3B82F6?style=flat-square)
![C++](https://img.shields.io/badge/C%2B%2B-00599C?style=flat-square&logo=cplusplus&logoColor=white)
![Qt 5](https://img.shields.io/badge/Qt-5-41CD52?style=flat-square&logo=qt&logoColor=white)
[![Apache 2.0 许可证](https://img.shields.io/badge/License-Apache_2.0-green?style=flat-square)](LICENSE)
![RoboMaster](https://img.shields.io/badge/RoboMaster-机器人导航-E53935?style=flat-square)

基于 **ROS 2 Humble / RViz2** 的 C++ 地图编辑插件，支持拓扑区域、连接门和地形语义栅格编辑。
仓库名称为 `topo_map_edit`，实际 ROS 包名和 C++ 命名空间均为 `topology_map_editor`。

RoboMaster 徽章用于标识机器人导航相关主题，不表示官方项目或认证。

## 功能

- **拓扑编辑**：创建区域（Region）与连接门（Connector），选择、拖动顶点和吸附，独立保存 `topology.yaml`。
- **地形编辑**：直接在地图栅格上涂刷坡道、隧道或擦除，独立保存 `terrain.yaml` 与 `terrain.pgm`。
- **实时显示**：坡道为半透明红色，隧道为半透明蓝色，无特殊语义的栅格透明。
- **笔刷、直线与撤销**：支持连续绘制、Shift 直线绘制、方向键调节笔刷大小、Ctrl+Z 按笔画撤销。
- **地图缩放**：选中任一编辑工具时，鼠标滚轮交给 RViz 视角控制器处理。

两套编辑功能拥有独立的面板和工具：

| 功能 | 面板插件 | 工具插件 |
| --- | --- | --- |
| 拓扑 | `topology_map_editor/TopologyEditorPanel` | `topology_map_editor/TopologyEditorTool` |
| 地形 | `topology_map_editor/TerrainEditorPanel` | `topology_map_editor/TerrainEditorTool` |

面板和对应工具需要同时加载。两个编辑面板会停靠在同一个上方位置：
默认显示拓扑面板；激活 TerrainEditorTool 时自动切换到地形面板；切回
TopologyEditorTool 时自动切回拓扑面板。地形语义不会写入 `topology.yaml`。

## 编译与启动

在 ROS 2 Humble 环境中，从工作区根目录执行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch topology_map_editor topology_editor.launch.py
```

需要 ROS 2 Humble、RViz2、Qt 5 Widgets、yaml-cpp 及包清单中的 ROS 依赖。
如需安装工作区缺少的依赖，可在已配置 rosdep 的环境中执行：

```bash
rosdep install --from-paths src --ignore-src -r -y
```

默认 RViz 配置已包含两组插件、地图显示和地形叠加显示。
重新编译后请重启 RViz，使新插件库生效。

打开地图、拓扑和地形的文件对话框会分别记住上一次成功打开的文件，
下次自动定位到对应目录并预填文件名，重启 RViz 后仍保留。
取消选择或加载失败不会覆盖记录。记录通过 Qt 设置保存在当前用户的配置目录中。

## 拓扑编辑

1. 在拓扑面板中打开地图 YAML，插件会发布 `/map`。
2. 选中 `TopologyEditorTool`，通过面板或快捷键切换编辑模式。
3. 在地图上添加区域顶点或连接门端点。
4. 完成编辑后，保存独立的拓扑 YAML 文件。

| 快捷键 | 操作 |
| --- | --- |
| R | 绘制区域 |
| C | 绘制连接门 |
| V | 选择模式 |
| Ctrl+Z | 撤销拓扑编辑 |
| Ctrl+S | 保存拓扑 |
| Enter | 完成区域 |
| Esc | 取消当前绘制 |
| 鼠标滚轮 | 缩放地图视角 |

默认吸附距离为 **0.05 米**：优先吸附已有顶点，再吸附到区域边或连接门线段上的最近投影点。
状态栏中的 `snap(vertex)`、`snap(edge)` 分别表示顶点吸附和边吸附。

## 地形编辑

1. 先打开地图，或由其他节点发布 `/map`。
2. 地形面板显示地图尺寸后，选择“坡道”“隧道”或“擦除”。
3. 点击“启用地形绘制”，按住左键拖动。
4. 点击“保存地形”，默认生成同目录下的 `terrain.yaml` 和 `terrain.pgm`。
5. 点击“打开地形”选择 YAML 文件，恢复语义栅格。

| 操作 | 说明 |
| --- | --- |
| 左键按住并拖动 | 连续涂刷，自动补齐相邻鼠标事件之间的栅格 |
| Shift + 左键 | 按下时确定起点，拖动时显示预览，松开时绘制到终点的直线；整条直线算一笔撤销 |
| ↑ / ↓ | 增大 / 缩小笔刷，范围 1–30 格，默认 3 格 |
| Ctrl+Z / 撤销按钮 | 撤销上一笔或清空操作，最多保留 20 次编辑 |
| 鼠标滚轮 | 缩放地图，不涂刷栅格，也不改变笔刷大小 |
| 清空地形 | 清除地形语义，可撤销 |

笔刷大小表示正方形笔刷的边长，单位为栅格。
地形工具激活时优先接管 Ctrl+Z，避免误撤销拓扑；切回拓扑工具后恢复原快捷键。
直线预览尚未写入栅格；在预览中按 Ctrl+Z、切换工具、切换类型或笔刷、滚轮缩放、
地图几何变化或鼠标离开地图，都会取消预览，且不会在随后松开左键时意外绘制直线。
打开地形文件或地图几何信息改变时，撤销记录会清除；保存不会清除。
其他拓扑快捷键仍属于拓扑功能，例如 Ctrl+S 不用于保存地形。

## 数据格式与坐标

| 编号 | 语义 | 显示 |
| --- | --- | --- |
| 0 | NONE：没有特殊地形语义 | 透明 |
| 1 | SLOPE：坡道 | 红色，透明度 0.4 |
| 2 | TUNNEL：隧道 | 蓝色，透明度 0.4 |

“擦除”将栅格写为 0。PGM 保存原始语义编号，不使用占用阈值、`negate` 或灰度缩放。
保存格式为二进制 P5、最大灰度值 255，但实际像素仍严格为 0、1、2。
加载也支持 P2 和最大灰度值 2。

示例 `terrain.yaml`：

```yaml
image: terrain.pgm
frame_id: map
resolution: 0.05
origin: [0.0, 0.0, 0.0]
width: 100
height: 100
encoding:
  none: 0
  slope: 1
  tunnel: 2
```

以上尺寸与坐标仅作示例，实际保存值来自当前 `/map`。
选择其他 YAML 文件名时，PGM 使用同名主干。

- 内存索引为 `terrain_grid_[my * width + mx]`。
- 鼠标位置先转换到地图坐标系，再减去 origin 并逆旋转 yaw，最后除以分辨率、向下取整。
- PGM 从图像顶行开始存储，而 ROS 栅格从地图底行开始，因此读写都使用 `height - 1 - y` 翻转 Y。
- 加载时检查宽、高、分辨率、origin 和 frame_id；不匹配就拒绝，不自动缩放或重采样。浮点比较允许 `1e-7` 的序列化误差。
- 重复收到相同几何信息的 `/map` 会保留编辑。尺寸、分辨率、origin 或坐标系改变时，栅格会重新初始化。
- 支持平面地图的 yaw 旋转及 TF；非零 origin Z 使用可选的 `origin_z` 字段保留。

## ROS 话题与显示

| 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 地形工具读取地图几何信息 |
| `/topology_editor/markers` | `visualization_msgs/msg/MarkerArray` | 拓扑显示 |
| `/terrain_editor/markers` | `visualization_msgs/msg/MarkerArray` | 地形叠加显示 |

地形工具的地图订阅和标记发布使用 **Reliable + Transient Local**。
自定义 RViz 配置时，请添加地形面板、工具，以及订阅 `/terrain_editor/markers` 的 MarkerArray 显示，并设置相同 QoS。

地形叠加使用两个 `CUBE_LIST`，方块中心对应地图 cell 中心，由地图 origin pose 变换，
高度抬升 0.01 米。清空只删除地形自己的标记。

## 测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=173 ROS_LOCALHOST_ONLY=1 colcon test \
  --packages-select topology_map_editor --event-handlers console_direct+
colcon test-result --verbose
```

测试使用独立 ROS domain，避免与正常运行的地图发布者混用。
覆盖栅格坐标、PGM 原始像素与 Y 翻转、文件校验、撤销、插件加载、ROS 通信和快捷键。
自动测试不能替代真实地图上的交互与视觉验收。

## 实现与限制

- Tool 持有独立的 TerrainMap 数据，Panel 通过 QPointer 绑定工具，以 Qt 信号同步界面。
- ROS 回调在 Qt GUI 线程执行，避免与笔刷同时修改栅格。
- 每次笔刷变化重新发布叠加标记，大面积密集语义地图可能刷新较慢。
- 撤销使用完整栅格快照，最多保留 20 次；尚未实现重做。
- PGM 和 YAML 分别原子替换，但两者不是跨文件事务。

## 许可证

项目采用 [Apache License 2.0](LICENSE)，ROS 包清单中的许可证标识为 `Apache-2.0`。
