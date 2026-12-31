# 焊接工作台与工件调姿

> **工作站功能尚未实现。** 此目录提供示例模型、独立生成脚本和设计方案。现有 STEP 导入可用于单独查看工作台，软件尚不能将它作为固定台面与机械臂和工件共同加载。

- [WeldingTable.step](WeldingTable.step) 为 1600 × 1000 mm、台高 800 mm 的示例工作台。原点位于台面上表面中心，Z 轴朝上。左侧安装板为占位几何，未核定安装孔位和承载能力。
- [build_table.py](build_table.py) 可独立生成模型。安装 gmsh==4.13.1 后运行 `python build_table.py` 会覆盖同目录下的 WeldingTable.step。
- [布局与工件调姿方案](布局与工件调姿.md) 说明如何接入 [FR10 模型](../frcobot_description/)和[模拟焊枪](../tcp250/)、放置工件及更新焊缝坐标。文中的尺寸和姿态供离线预览，未经实机验证。
