# positioning_module

这个包把 `Positioning_Module/src/Scancontext` 中的 Scan Context 实现和 `Positioning_Module/src/BTC` 中的 BTC（Binary Triangle Descriptor）实现整理成可复用的 ament CMake 库。后续回环和 Nav2 定位节点可以通过同一个包共享描述子构建、候选检索、BTC 回环检索和几何验证逻辑。

当前导出的库目标：

```cmake
find_package(positioning_module REQUIRED)

target_link_libraries(your_node
  positioning_module::scancontext
  positioning_module::btc
)
```

Scan Context 推荐包含方式：

```cpp
#include <Scancontext.h>
```

或在消费包的 include 路径使用安装后的目录：

```cpp
#include <Scancontext/Scancontext.h>
```

BTC 推荐包含方式：

```cpp
#include <btc.h>
```

或使用安装后的目录形式：

```cpp
#include <BTC/btc.h>
```

BTC 已去掉默认编译路径中的 ROS1 依赖，核心库只依赖 Eigen、PCL、OpenCV、Ceres 和 TBB。原始 ROS1 Marker 可视化函数保留在源码中作为迁移参考，但默认不会参与 ROS2 编译；后续若要在 RViz 中显示 BTC 三角形、匹配线或平面，应在具体 ROS2 节点里用 `visualization_msgs::msg::MarkerArray` 单独封装发布。

后续建议逐步把 `fastlio_loop_backend/src/scan_context_node.cpp`、`fastlio_nav2_localization/src/pcd_relocalization_node.cpp` 和 `fastlio_nav2_localization/src/teaser_feature_relocalization_node.cpp` 中重复的 Scan Context 逻辑迁移到这个库，避免回环和定位维护多份略有差异的实现。

BTC 接入建议先从独立验证节点开始：用历史 `mapping_sessions/<session>/poses_optimized.txt` 和 `keyframes/*.pcd` 离线生成每帧 BTC 描述子，检查候选帧、匹配数量、几何验证分数和估计位姿，再决定接到在线回环或定位恢复链路。这样可以保留可检查的中间结果，避免一开始就把候选检索和位姿发布绑死。
