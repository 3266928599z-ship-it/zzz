# 法奥 FR10 V6.0

> 已接入离线关节预览。显示使用 URDF 指定的 STL 网格，离线规划包含采样碰撞检查。

模型来自 [FAIR-INNOVATION/frcobot_ros](https://github.com/FAIR-INNOVATION/frcobot_ros/tree/04b24d4a178a250c5d1411e8124a22d51cec8500/frcobot_description)。上游 package.xml 标明采用 Apache 2.0 许可，见 LICENSE。

- 建议加载 `urdf/fr10v6_no_tool_mesh.urdf`。该副本移除了缺失的工具外观和碰撞网格引用，保留了 tool_Link 和 106 mm 固定偏移。碰撞检测不覆盖实际末端工具。
- `urdf/fr10v6.urdf` 是上游原件。上游未提供 visual 和 collision 目录下的 tool_Link.STL。
- 将 `package://frcobot_description/` 解析到本目录。meshes/fr10v6 包含底座和六个关节的 7 个 DAE 外观文件及 7 个 STL 碰撞文件。
