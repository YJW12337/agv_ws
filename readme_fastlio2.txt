启动fastlio2+回环记录
ros2 launch fastlio_loop_backend rsairy_fastlio_loop_launch.py

# 1. 重建 raw map，确认关键帧和 raw pose 保存正确
ros2 launch fastlio_loop_backend map_rebuilder_launch.py session_dir:=/home/yu/scrubber_ws/mapping_sessions/<session_name>

# 2. 如果没有在线 verifier，离线验证 Scan Context 候选
ros2 launch fastlio_loop_backend loop_geometric_verifier_launch.py session_dir:=/home/yu/scrubber_ws/mapping_sessions/<session_name>

# 3. GTSAM 优化
ros2 launch fastlio_loop_backend pose_graph_optimizer_offline_launch.py session_dir:=/home/yu/scrubber_ws/mapping_sessions/<session_name>

# 4. 用优化位姿重建 corrected map
ros2 launch fastlio_loop_backend corrected_map_builder_launch.py session_dir:=/home/yu/scrubber_ws/mapping_sessions/<session_name>

# 5. 2d map
ros2 launch fastlio_loop_backend grid_mapper_launch.py \
  session_dir:=/home/yu/scrubber_ws/mapping_sessions/<session_name> \
  input_pcd:=map.pcd
  
  
colcon build --parallel-workers 1 \
  --cmake-args -DCMAKE_BUILD_PARALLEL_LEVEL=1

