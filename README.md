# topology_map_editor

C++ RViz topology map editor.

Important: this editor has two RViz plugins:

- Panel: `topology_map_editor/TopologyEditorPanel`
- Tool: `topology_map_editor/TopologyEditorTool`

The panel buttons only work after the tool is loaded. Add both in RViz, then select the tool in the top toolbar.

Shortcuts:

- `R`: draw region mode
- `C`: draw portal connector mode
- `V`: select mode
- `Ctrl+Z`: undo
- `Ctrl+S`: save
- `Enter`: finish region
- `Esc`: cancel current drawing

Workflow:

1. Open RViz with this package launch.
2. Add Panel and Tool if your rviz config has not saved them.
3. Select `TopologyEditorTool` on RViz toolbar.
4. Use panel buttons or shortcuts to switch edit modes.
5. Left-click in the map display to draw.

## Snap / 吸附功能

当前版本默认开启 0.05 m 吸附：

- 优先吸附已有 region/connector 的顶点；
- 如果没有靠近顶点，则吸附到已有 region 边或 portal 线段上的最近投影点；
- 判断的是点到线段的距离，不是点到无限延长线的距离。

状态栏会显示 `snap(vertex)` 或 `snap(edge)`。
