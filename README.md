# dianyun 焊接视觉系统

Qt/C++ 桌面应用，支持 STEP 工件放置、焊缝提取、FR10 离线路径规划与仿真，以及点云配准、焊缝映射和设备联动。

## 快速开始

1. 按[编译与使用指南](docs/delivery/03-编译与使用指南.md)配置 Windows 开发环境，用 Visual Studio 打开 [dianyun.sln](dianyun/dianyun.sln)，选择 Release x64 构建。部署时保留 models 目录和授权文件。
2. 启动 dianyun.exe，按 Ctrl+O 导入 STEP，确认工件放置。点击焊缝列表的 +，按住 Ctrl 依次选取两个相交面。重复操作可添加多条焊缝。
3. 在“规划”页勾选任务，选择“综合优化”，生成离线路径。在“优化结果”查看顺序和三项指标，在“仿真”页逐帧检查运动。

离线流程无需连接设备。仿真路径不会下发机械臂，离散干涉检查无法保证实机安全。

## 文档

- [功能说明](docs/delivery/01-项目功能说明.md) · [离线工作站操作和排错](docs/delivery/12-离线工作站使用指南.md)
- [多焊缝规划与优化原理](docs/delivery/13-多焊缝规划与优化原理.md) · [模型匹配算法](docs/delivery/11-模型匹配算法原理与实现详解.md)
- [构建后检查与模型回归数据](dianyun/README.md) · [完整交付文档](docs/delivery/00-交付文档索引.md)
