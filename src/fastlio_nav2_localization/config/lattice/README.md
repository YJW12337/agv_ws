# Smac Lattice 差速运动原语

`5cm_resolution/0.5m_turning_radius/diff/output.json` 随本包安装，供
`nav2_smac_planner/SmacPlannerLattice` 使用。

- 栅格分辨率：0.05 m
- 行驶转弯半径：0.5 m
- 运动模型：差速，可倒车并包含原地旋转原语
- 来源：Nav2 `nav2_smac_planner` 1.1.20 示例运动原语
- 原始文件 SHA256：`105b37351d15e340cc2921fa8878c8ea727a65cd7e89c39c977be0654be3b2a9`

launch 会通过 `fastlio_nav2_localization` 的 package share 动态解析该文件，
不依赖 `/opt/ros`、用户名或工作空间安装位置。
