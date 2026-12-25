// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <mutex>
#include <math.h>
#include <cmath>
#include <thread>
#include <fstream>
#include <filesystem>
#include <stdexcept>
#include <csignal>
#include <chrono>
#include <iomanip>
#include <limits>
#include <algorithm>
#include <cstdint>
#include <atomic>
#include <sstream>
#include <unordered_map>
#include <unistd.h>
#include <Python.h>
#include <so3_math.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/time.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include "preprocess.h"
#include "prior_alignment.hpp"
#include <ikd-Tree/ikd_Tree.h>

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
/**************************/

float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0, scan_count = 0;
std::atomic<int> publish_count{0};
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
bool   point_selected_surf[100000] = {0};
bool   lidar_pushed = false, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool   scan_pub_en = false, scan_world_pub_en = true, dense_pub_en = false;
bool   scan_body_pub_en = false, dense_body_pub_en = true;
bool    is_first_lidar = true;
bool   realtime_lidar_drop_enable = true;
bool   lidar_qos_reliable = false;
bool   imu_qos_reliable = false;
size_t realtime_lidar_max_buffer_size = 3;
double realtime_lidar_max_latency_ms = 300.0;
uint64_t realtime_lidar_drop_count = 0;
uint64_t realtime_lidar_preprocess_drop_count = 0;
int executor_thread_num = 4;
int lidar_qos_depth = 5;
int imu_qos_depth = 20;
bool imu_callback_timing_log_enable = false;
string imu_callback_timing_log_path = "mapping_sessions/fastlio_imu_callback_timing.csv";
double imu_timing_warn_wall_gap_ms = 50.0;
double imu_timing_warn_stamp_gap_ms = 50.0;
double imu_timing_burst_wall_interval_ms = 1.0;
double imu_timing_burst_stamp_interval_ms = 2.0;
size_t imu_callback_queue_warn_size = 200;
uint64_t imu_callback_timing_row = 0;
bool has_last_imu_callback_timing = false;
double last_imu_callback_wall_sec = std::numeric_limits<double>::quiet_NaN();
double last_imu_callback_raw_stamp = std::numeric_limits<double>::quiet_NaN();
double last_imu_callback_adjusted_stamp = std::numeric_limits<double>::quiet_NaN();
ofstream fout_imu_callback_timing;
bool lidar_preprocess_timing_log_enable = false;
string lidar_preprocess_timing_log_path = "mapping_sessions/fastlio_lidar_preprocess_timing.csv";
double lidar_preprocess_warn_ms = 20.0;
double lidar_preprocess_stale_behind_imu_ms = 0.0;
int lidar_preprocess_print_interval = 50;
uint64_t lidar_preprocess_timing_row = 0;
ofstream fout_lidar_preprocess_timing;
mutex mtx_lidar_preprocess_timing;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
deque<double>                     time_buffer;
deque<double>                     wall_time_buffer;
deque<PointCloudXYZI::Ptr>        lidar_buffer;
deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer;
double current_lidar_receive_wall_time = 0.0;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

std::string join_diag_warnings(const std::vector<std::string> &warnings)
{
    if (warnings.empty()) return "OK";
    std::string out;
    for (size_t i = 0; i < warnings.size(); ++i)
    {
        if (i > 0) out += "|";
        out += warnings[i];
    }
    return out;
}

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
vect3 pos_lid;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::Quaternion geoQuat;
geometry_msgs::msg::PoseStamped msg_body_pose;

// ============================================================================
// 匹配先验地图（由导航 launch 或 YAML 配置）
//
// 现状：scan_to_map_enable=true 时本节点在启动时用**第一帧自己的点**建一棵空
// ikd-tree，之后只拿自己的建图结果做匹配。于是「扫描 vs 自己刚建的地图」是自洽的，
// 里程计的漂移在 FAST-LIO 内部完全不可观测（它永远觉得自己没漂）。
//
// legacy 首次获得 map->odom 时把 PCD 变换到 odom 系，保留原建图和导航入口的行为。
// synced / fixed 由 verifier 决定允许哪些更新。首个锚点就绪后，先验树固定在 map 系，
// 每帧用同一份锚点把查询点变到 map 系，把平面法向转回 odom 系，不改滤波器状态。
// ============================================================================
std::string prior_mode = "legacy";
fast_lio::PriorAlignment prior_alignment;
geometry_msgs::msg::TransformStamped accepted_anchor;
bool have_anchor = false;
bool   prior_map_enable = false;
std::string prior_map_pcd_path = "";
std::string prior_map_map_frame = "map";
std::string prior_map_odom_frame = "odom";
double prior_map_leaf_size = 0.4;
double prior_map_max_radius_m = 60.0;
double prior_map_anchor_delay_sec = 60.0;
// 先验地图整体沿 map z 的平移（m）。建图 session 的地图原点不在floors上：这个 session
// 的 leveling_report.txt 记录「地面在原始世界系 y=-1.769」，而地图系 map_z = 原始 y，
// 也就是地面在 map z≈-1.77 处；实时点云在 odom 里地面 ≈ -0.3~-0.5。
// FAST-LIO 的点到面残差会自己把这个 z 差收敛掉（代价是 odom 的 z 平移约 -1.3m，
// 对 2D 导航无影响），填这个参数可以让它一开始就对齐、避免那段收敛过程。
double prior_map_z_offset_m = 0.0;
// 先验地图 PCD 轴线约定：旧 RSAIRY 图是 Z前(-)/X左(-)/Y上(+)，
// Livox 新图是 x前/y左/z上（恒等）。默认保持旧 RSAIRY 行为不变。
std::string prior_map_source_forward_axis = "z";
double prior_map_source_forward_sign = -1.0;
std::string prior_map_source_left_axis = "x";
double prior_map_source_left_sign = -1.0;
std::string prior_map_source_up_axis = "y";
double prior_map_source_up_sign = 1.0;
// 先验地图 PCD 体积上限：超了直接拒绝，避免在 Jetson 上把内存吃爆
// （red_yellow_removed_map.pcd 有 770MB / 2400 万点，不适合直接喂 FAST-LIO）。
double prior_map_max_file_mb = 300.0;
bool   prior_map_applied = false;
// 记录先验图是否“真的替换成功”（加载失败/点太少时 prior_map_applied 也会置 true 以停止重试，
// 此时不能冻结 map_incremental，否则自建图会停止增长）。
bool   prior_map_loaded = false;
// 先验图灌入后是否冻结 ikd-tree（不再执行 map_incremental 把实时点加回先验图）。
// 防止实时点云里的天花板/动态点重新长成自建图、削弱全局约束。
bool   prior_map_freeze_map_after_load = false;
std::shared_ptr<tf2_ros::Buffer> prior_map_tf_buffer;


shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

void SigHandle(int sig)
{
    flg_exit = true;
    std::cout << "catch sig %d" << sig << std::endl;
    sig_buffer.notify_all();
    rclcpp::shutdown();
}

inline void dump_lio_state_to_log(FILE *fp)  
{
    if (fp == nullptr) return;
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}


void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

// 方案2：把先验地图灌进 ikd-tree（见文件上方 prior_map_* 的说明）。
// 返回 true 表示这一次真的替换了地图；false 表示还没到时候（等 map->odom）。
bool try_apply_prior_map()
{
    if (!prior_map_enable || prior_map_applied) return false;
    if (prior_map_pcd_path.empty())
    {
        RCLCPP_WARN(rclcpp::get_logger("laser_mapping"),
            "prior_map.enable=true 但 prior_map.pcd_path 为空：方案2 不生效，保持自建图。");
        prior_map_applied = true;
        return false;
    }
    if (prior_mode != "legacy" && !have_anchor) return false;
    if (prior_mode == "legacy" && !prior_map_tf_buffer) return false;

    // 体积闸门：Jetson 内存紧张（曾因内存不足把 rslidar 驱动 OOM 掉），
    // 770MB / 2400 万点的 red_yellow_removed_map.pcd 直接读进来会顶不住。
    // 超限就放弃方案2并说明该用哪个文件，而不是硬读然后被 OOM 杀掉。
    if (prior_map_max_file_mb > 0.0)
    {
        std::error_code ec;
        const auto bytes = std::filesystem::file_size(prior_map_pcd_path, ec);
        if (!ec)
        {
            const double mb = static_cast<double>(bytes) / (1024.0 * 1024.0);
            if (mb > prior_map_max_file_mb)
            {
                RCLCPP_WARN(rclcpp::get_logger("laser_mapping"),
                    "方案2：先验地图 %s 有 %.1fMB，超过 prior_map.max_file_mb=%.0f，"
                    "为免 Jetson 内存不足放弃加载、保持自建图。"
                    "换截过的文件（同 session 的 elevation_cropped_map.pcd 约 75MB/234万点）"
                    "或调大 max_file_mb。",
                    prior_map_pcd_path.c_str(), mb, prior_map_max_file_mb);
                prior_map_applied = true;
                return false;
            }
        }
    }

    // 限速：找 map->odom 失败时 lookup 会吃掉 timeout，5Hz 点云下不能每帧都试。
    static double last_attempt_wall = -1.0;
    const double now_wall = omp_get_wtime();
    if (now_wall - last_attempt_wall < 1.0) return false;
    last_attempt_wall = now_wall;

    // 等 map->odom：BEVPlace 首帧定位（或停靠纠偏定稿）之后才有。
    geometry_msgs::msg::TransformStamped tf_msg;
    if (prior_mode != "legacy")
    {
        tf_msg = accepted_anchor;
    }
    else
    {
        try
        {
            // lookupTransform(target=map, source=odom) 返回 T_map_odom（odom 在 map 下的位姿），
            // 下面再用它的逆做 odom<-map。之前参数写反成 (odom, map) 拿到的是 T_odom_map，
            // 再求逆后把先验图放成了 T_map_odom，导致灌图后实时扫描附近没有有效平面
            // （FAST-LIO 报 No Effective Points!）。
            tf_msg = prior_map_tf_buffer->lookupTransform(
                prior_map_map_frame, prior_map_odom_frame, tf2::TimePointZero,
                tf2::durationFromSec(0.2));
        }
        catch (const tf2::TransformException &)
        {
            return false;
        }
    }

    const double t_begin = omp_get_wtime();
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(prior_map_pcd_path, *raw) != 0)
    {
        RCLCPP_ERROR(rclcpp::get_logger("laser_mapping"),
            "方案2：读取先验地图失败 %s，保持自建图。", prior_map_pcd_path.c_str());
        prior_map_applied = true;
        return false;
    }

    const auto & t = tf_msg.transform.translation;
    const auto & q = tf_msg.transform.rotation;
    Eigen::Quaterniond q_map_odom(q.w, q.x, q.y, q.z);
    q_map_odom.normalize();
    const Eigen::Matrix3d R_map_odom = q_map_odom.toRotationMatrix();
    const Eigen::Vector3d t_map_odom(t.x, t.y, t.z);
    // 本节点世界系是 odom，需要的是 odom ← map。
    const Eigen::Matrix3d R_odom_map = R_map_odom.transpose();
    const Eigen::Vector3d t_odom_map = -R_odom_map * t_map_odom;

    const Eigen::Vector3d center(state_point.pos(0), state_point.pos(1), state_point.pos(2));
    const double leaf = prior_map_leaf_size > 0.05 ? prior_map_leaf_size : 0.4;
    const double radius2 = prior_map_max_radius_m * prior_map_max_radius_m;
    const bool map_tree = prior_mode != "legacy";
    const Eigen::Vector3d map_center = prior_alignment.mapPoint(center);

    // 体素降采样（手写，避免再依赖 PCL 的另一种点型）：key = 整数体素坐标。
    struct VoxelKey
    {
        int x, y, z;
        bool operator==(const VoxelKey & o) const { return x == o.x && y == o.y && z == o.z; }
    };
    struct VoxelHash
    {
        size_t operator()(const VoxelKey & k) const
        {
            return (static_cast<size_t>(k.x) * 73856093u) ^
                   (static_cast<size_t>(k.y) * 19349663u) ^
                   (static_cast<size_t>(k.z) * 83492791u);
        }
    };
    std::unordered_map<VoxelKey, Eigen::Vector3d, VoxelHash> voxels;
    voxels.reserve(raw->size() / 2 + 1);
    size_t skipped_nan = 0, skipped_far = 0;
    auto axis_index = [](const std::string & name, int fallback) {
        if (name == "x" || name == "X") return 0;
        if (name == "y" || name == "Y") return 1;
        if (name == "z" || name == "Z") return 2;
        return fallback;
    };
    const int fwd_axis = axis_index(prior_map_source_forward_axis, 2);
    const int left_axis = axis_index(prior_map_source_left_axis, 0);
    const int up_axis = axis_index(prior_map_source_up_axis, 1);
    for (const auto & p : raw->points)
    {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
        {
            ++skipped_nan;
            continue;
        }
        // 轴线约定（可配置）：
        //   旧 RSAIRY 默认：PCD 世界系 Z朝前(-) / X朝左(-) / Y朝上(+) → map (x,y,z)；
        //   Livox 新图：x前/y左/z上，参数里设 source_*_axis=x/y/z, sign=+1。
        const double raw_xyz[3] = {p.x, p.y, p.z};
        const Eigen::Vector3d p_map(
            prior_map_source_forward_sign * raw_xyz[fwd_axis],
            prior_map_source_left_sign * raw_xyz[left_axis],
            prior_map_source_up_sign * raw_xyz[up_axis]);
        // z_offset_m：地图系地面与 odom 系地面的高度差补偿（odom 重力对齐，z 朝上，
        // 所以只在 odom 的 z 上加）。本 session 地面在 map z≈-1.77，实时点云地面在
        // odom z≈-0.3~-0.5，不补的话首帧要等点到面残差把 ~1.3m 的 z 差收敛掉。
        Eigen::Vector3d point = p_map;
        if (!map_tree)
        {
            point = R_odom_map * p_map + t_odom_map;
            point.z() += prior_map_z_offset_m;
        }
        if ((point - (map_tree ? map_center : center)).squaredNorm() > radius2)
        {
            ++skipped_far;
            continue;
        }
        const VoxelKey key{
            static_cast<int>(std::floor(point.x() / leaf)),
            static_cast<int>(std::floor(point.y() / leaf)),
            static_cast<int>(std::floor(point.z() / leaf))};
        voxels.emplace(key, point);
    }
    if (voxels.size() < 1000)
    {
        RCLCPP_WARN(rclcpp::get_logger("laser_mapping"),
            "方案2：先验地图在当前位置 %.0fm 内只剩 %zu 个点（PCD 共 %zu 点，NaN %zu），"
            "可能 map->odom 还不对或 PCD 路径/轴线不对，放弃替换、保持自建图。",
            prior_map_max_radius_m, voxels.size(), raw->size(), skipped_nan);
        prior_map_applied = true;
        return false;
    }

    PointVector prior_points;
    prior_points.reserve(voxels.size());
    for (const auto & kv : voxels)
    {
        PointType pt;
        pt.x = static_cast<float>(kv.second.x());
        pt.y = static_cast<float>(kv.second.y());
        pt.z = static_cast<float>(kv.second.z());
        pt.intensity = 0.0f;
        prior_points.push_back(pt);
    }

    // 替换 ikd-tree：Build() 内部会先释放旧节点，不需要手动析构。
    ikdtree.set_downsample_param(filter_size_map_min);
    ikdtree.Build(prior_points);
    // FOV 立方体复位：否则首帧 lasermap_fov_segment 会按旧中心删掉一大块先验地图。
    Localmap_Initialized = false;
    prior_map_applied = true;
    prior_map_loaded = true;

    const double elapsed = omp_get_wtime() - t_begin;
    RCLCPP_INFO(rclcpp::get_logger("laser_mapping"),
        "先验匹配已启用：先验地图 %.0fm 半径内 %zu 点（PCD %zu，NaN %zu，超范围 %zu，"
        "leaf=%.2fm，z_offset=%.2fm），map->odom=xy(%.3f,%.3f) yaw=%.2fdeg，"
        "建树耗时 %.2fs，ikdtree=%d 点",
        prior_map_max_radius_m, prior_points.size(), raw->size(), skipped_nan, skipped_far,
        leaf, prior_map_z_offset_m, t_map_odom.x(), t_map_odom.y(),
        std::atan2(R_map_odom(1, 0), R_map_odom(0, 0)) * 180.0 / M_PI, elapsed, ikdtree.size());
    return true;
}

void clear_lidar_buffer_locked()
{
    lidar_buffer.clear();
    time_buffer.clear();
    wall_time_buffer.clear();
    lidar_pushed = false;
}

bool pop_lidar_front_locked()
{
    if (lidar_buffer.empty()) return false;

    lidar_buffer.pop_front();
    if (!time_buffer.empty()) time_buffer.pop_front();
    if (!wall_time_buffer.empty()) wall_time_buffer.pop_front();
    lidar_pushed = false;
    realtime_lidar_drop_count++;
    return true;
}

size_t drop_lidar_overflow_locked()
{
    if (!realtime_lidar_drop_enable) return 0;

    const size_t max_size = std::max<size_t>(1, realtime_lidar_max_buffer_size);
    size_t dropped = 0;
    while (lidar_buffer.size() > max_size)
    {
        if (!pop_lidar_front_locked()) break;
        dropped++;
    }
    return dropped;
}

struct LidarPreprocessDecision
{
    bool drop = false;
    std::string reason = "OK";
    size_t lidar_buffer_size = 0;
    size_t imu_buffer_size = 0;
    double last_lidar_stamp = 0.0;
    double last_imu_stamp = -1.0;
    double lidar_behind_imu_ms = std::numeric_limits<double>::quiet_NaN();
};

LidarPreprocessDecision inspect_lidar_before_preprocess(double lidar_header_time)
{
    LidarPreprocessDecision decision;
    std::lock_guard<std::mutex> lock(mtx_buffer);
    decision.lidar_buffer_size = lidar_buffer.size();
    decision.imu_buffer_size = imu_buffer.size();
    decision.last_lidar_stamp = last_timestamp_lidar;
    decision.last_imu_stamp = last_timestamp_imu;

    if (!realtime_lidar_drop_enable)
    {
        return decision;
    }

    if (!is_first_lidar && lidar_header_time < last_timestamp_lidar)
    {
        decision.drop = true;
        decision.reason = "STAMP_LOOPBACK_OLD";
    }
    else if (last_timestamp_imu > 0.0 && lidar_preprocess_stale_behind_imu_ms > 0.0)
    {
        decision.lidar_behind_imu_ms = (last_timestamp_imu - lidar_header_time) * 1000.0;
        if (decision.lidar_behind_imu_ms > lidar_preprocess_stale_behind_imu_ms)
        {
            // 订阅端批量补送旧 lidar 时，先丢掉明显落后 IMU 的帧，避免旧帧再做完整预处理。
            decision.drop = true;
            decision.reason = "STALE_BEHIND_IMU";
        }
    }

    if (decision.drop)
    {
        realtime_lidar_drop_count++;
        realtime_lidar_preprocess_drop_count++;
    }
    return decision;
}

void write_lidar_preprocess_timing(
    double header_stamp,
    size_t raw_points,
    size_t output_points,
    double preprocess_ms,
    const LidarPreprocessDecision &decision)
{
    if (!lidar_preprocess_timing_log_enable && lidar_preprocess_print_interval <= 0)
    {
        return;
    }

    const double wall_sec = omp_get_wtime();
    uint64_t row = 0;
    {
        std::lock_guard<std::mutex> lock(mtx_lidar_preprocess_timing);
        row = lidar_preprocess_timing_row++;
        if (lidar_preprocess_timing_log_enable && fout_lidar_preprocess_timing.is_open())
        {
            fout_lidar_preprocess_timing << std::fixed << std::setprecision(9)
                << row << ",standard_pcl_cbk,"
                << wall_sec << ","
                << header_stamp << ","
                << raw_points << ","
                << output_points << ","
                << preprocess_ms << ","
                << (decision.drop ? 1 : 0) << ","
                << decision.reason << ","
                << decision.lidar_buffer_size << ","
                << decision.imu_buffer_size << ","
                << decision.last_lidar_stamp << ","
                << decision.last_imu_stamp << ","
                << decision.lidar_behind_imu_ms << ","
                << realtime_lidar_preprocess_drop_count << "\n";
            if (decision.drop || preprocess_ms > lidar_preprocess_warn_ms || row % 100 == 0)
            {
                fout_lidar_preprocess_timing.flush();
            }
        }
    }

    if (decision.drop ||
        (lidar_preprocess_warn_ms > 0.0 && preprocess_ms > lidar_preprocess_warn_ms) ||
        (lidar_preprocess_print_interval > 0 &&
         row % static_cast<uint64_t>(lidar_preprocess_print_interval) == 0))
    {
        printf("[FASTLIO lidar preprocess] row=%lu stamp=%.6f raw=%zu out=%zu ms=%.3f "
               "drop=%d reason=%s lidar_q=%zu imu_q=%zu last_lidar=%.6f last_imu=%.6f behind_imu_ms=%.3f pre_drop=%lu\n",
               static_cast<unsigned long>(row), header_stamp, raw_points, output_points,
               preprocess_ms, decision.drop ? 1 : 0, decision.reason.c_str(),
               decision.lidar_buffer_size, decision.imu_buffer_size,
               decision.last_lidar_stamp, decision.last_imu_stamp,
               decision.lidar_behind_imu_ms,
               static_cast<unsigned long>(realtime_lidar_preprocess_drop_count));
    }
}

bool should_drop_waiting_lidar_locked(double now_wall_sec)
{
    if (!realtime_lidar_drop_enable || lidar_buffer.empty()) return false;

    if (lidar_buffer.size() > std::max<size_t>(1, realtime_lidar_max_buffer_size))
    {
        return true;
    }

    if (!wall_time_buffer.empty() && realtime_lidar_max_latency_ms > 0.0)
    {
        const double front_age_ms = (now_wall_sec - wall_time_buffer.front()) * 1000.0;
        return front_age_ms > realtime_lidar_max_latency_ms;
    }

    return false;
}

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::UniquePtr msg) 
{
    double cur_time = get_time_sec(msg->header.stamp);
    double preprocess_start_time = omp_get_wtime();
    const size_t raw_points = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    const LidarPreprocessDecision pre_decision = inspect_lidar_before_preprocess(cur_time);
    if (pre_decision.drop)
    {
        write_lidar_preprocess_timing(cur_time, raw_points, 0, 0.0, pre_decision);
        return;
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    const double preprocess_ms = (omp_get_wtime() - preprocess_start_time) * 1000.0;

    {
        std::lock_guard<std::mutex> lock(mtx_buffer);
        scan_count ++;
        if (!is_first_lidar && cur_time < last_timestamp_lidar)
        {
            std::cerr << "lidar loop back, clear buffer" << std::endl;
            clear_lidar_buffer_locked();
        }
        if (is_first_lidar)
        {
            is_first_lidar = false;
        }

        lidar_buffer.push_back(ptr);
        time_buffer.push_back(cur_time);
        wall_time_buffer.push_back(omp_get_wtime());
        last_timestamp_lidar = cur_time;
        s_plot11[scan_count] = preprocess_ms / 1000.0;
        // 实时直连时只保留最新少量帧，避免 timer 被旧 lidar 队首长期阻塞。
        drop_lidar_overflow_locked();
    }

    write_lidar_preprocess_timing(cur_time, raw_points, ptr->size(), preprocess_ms, pre_decision);
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;

void write_imu_callback_timing(
    double raw_timestamp,
    double adjusted_timestamp,
    size_t imu_buffer_size_after_push,
    double last_lidar_stamp_snapshot)
{
    if (!imu_callback_timing_log_enable || !fout_imu_callback_timing.is_open()) return;

    const double wall_sec = omp_get_wtime();
    double wall_interval_ms = std::numeric_limits<double>::quiet_NaN();
    double raw_stamp_interval_ms = std::numeric_limits<double>::quiet_NaN();
    double adjusted_stamp_interval_ms = std::numeric_limits<double>::quiet_NaN();
    double wall_minus_raw_stamp_delta_ms = std::numeric_limits<double>::quiet_NaN();
    std::vector<std::string> warnings;

    if (has_last_imu_callback_timing)
    {
        wall_interval_ms = (wall_sec - last_imu_callback_wall_sec) * 1000.0;
        raw_stamp_interval_ms = (raw_timestamp - last_imu_callback_raw_stamp) * 1000.0;
        adjusted_stamp_interval_ms = (adjusted_timestamp - last_imu_callback_adjusted_stamp) * 1000.0;
        wall_minus_raw_stamp_delta_ms = wall_interval_ms - raw_stamp_interval_ms;

        if (raw_stamp_interval_ms < 0.0 || adjusted_stamp_interval_ms < 0.0)
        {
            warnings.emplace_back("STAMP_LOOPBACK");
        }
        if (imu_timing_warn_wall_gap_ms > 0.0 && wall_interval_ms > imu_timing_warn_wall_gap_ms)
        {
            warnings.emplace_back("WALL_GAP");
        }
        if (imu_timing_warn_stamp_gap_ms > 0.0 && raw_stamp_interval_ms > imu_timing_warn_stamp_gap_ms)
        {
            warnings.emplace_back("STAMP_GAP");
        }
        // wall 间隔很小但 IMU stamp 正常推进，说明 FAST-LIO 订阅端正在批量消化积压 IMU。
        if (imu_timing_burst_wall_interval_ms > 0.0 &&
            imu_timing_burst_stamp_interval_ms > 0.0 &&
            wall_interval_ms < imu_timing_burst_wall_interval_ms &&
            raw_stamp_interval_ms > imu_timing_burst_stamp_interval_ms)
        {
            warnings.emplace_back("BURST_ARRIVAL");
        }
    }

    if (imu_buffer_size_after_push > imu_callback_queue_warn_size)
    {
        warnings.emplace_back("IMU_BUFFER_HIGH");
    }

    fout_imu_callback_timing << std::fixed << std::setprecision(9)
        << imu_callback_timing_row++ << ",fastlio_imu_cb,"
        << wall_sec << ","
        << raw_timestamp << ","
        << adjusted_timestamp << ","
        << wall_interval_ms << ","
        << raw_stamp_interval_ms << ","
        << adjusted_stamp_interval_ms << ","
        << wall_minus_raw_stamp_delta_ms << ","
        << imu_buffer_size_after_push << ","
        << last_lidar_stamp_snapshot << ","
        << join_diag_warnings(warnings) << "\n";
    if (!warnings.empty() || imu_callback_timing_row % 100 == 0)
    {
        fout_imu_callback_timing.flush();
    }

    last_imu_callback_wall_sec = wall_sec;
    last_imu_callback_raw_stamp = raw_timestamp;
    last_imu_callback_adjusted_stamp = adjusted_timestamp;
    has_last_imu_callback_timing = true;
}

void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::UniquePtr msg) 
{
    double cur_time = get_time_sec(msg->header.stamp);
    double preprocess_start_time = omp_get_wtime();
    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);

    {
        std::lock_guard<std::mutex> lock(mtx_buffer);
        scan_count ++;
        if (!is_first_lidar && cur_time < last_timestamp_lidar)
        {
            std::cerr << "lidar loop back, clear buffer" << std::endl;
            clear_lidar_buffer_locked();
        }
        if(is_first_lidar)
        {
            is_first_lidar = false;
        }
        last_timestamp_lidar = cur_time;

        if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
        {
            printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar);
        }

        if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
        {
            timediff_set_flg = true;
            timediff_lidar_wrt_imu = last_timestamp_lidar + 0.1 - last_timestamp_imu;
            printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
        }

        lidar_buffer.push_back(ptr);
        time_buffer.push_back(last_timestamp_lidar);
        wall_time_buffer.push_back(omp_get_wtime());

        s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
        drop_lidar_overflow_locked();
    }

    sig_buffer.notify_all();
}

void imu_cbk(const sensor_msgs::msg::Imu::UniquePtr msg_in)
{
    publish_count.fetch_add(1, std::memory_order_relaxed);
    // cout<<"IMU got at: "<<msg_in->header.stamp.toSec()<<endl;
    const double raw_timestamp = get_time_sec(msg_in->header.stamp);
    sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));
    

    msg->header.stamp = get_ros_time(get_time_sec(msg_in->header.stamp) - time_diff_lidar_to_imu);
    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        msg->header.stamp = \
        rclcpp::Time(timediff_lidar_wrt_imu + get_time_sec(msg_in->header.stamp));
    }

    double timestamp = get_time_sec(msg->header.stamp);
    size_t imu_buffer_size_after_push = 0;
    double last_lidar_stamp_snapshot = 0.0;

    {
        std::lock_guard<std::mutex> lock(mtx_buffer);

        if (timestamp < last_timestamp_imu)
        {
            std::cerr << "imu loop back, clear buffer" << std::endl;
            imu_buffer.clear();
        }

        last_timestamp_imu = timestamp;
        imu_buffer.push_back(msg);
        imu_buffer_size_after_push = imu_buffer.size();
        last_lidar_stamp_snapshot = last_timestamp_lidar;
    }
    write_imu_callback_timing(raw_timestamp, timestamp, imu_buffer_size_after_push, last_lidar_stamp_snapshot);
    sig_buffer.notify_all();
}

double lidar_mean_scantime = 0.0;
int    scan_num = 0;
bool sync_packages(MeasureGroup &meas)
{
    std::lock_guard<std::mutex> lock(mtx_buffer);

    if (lidar_buffer.empty() || imu_buffer.empty()) {
        return false;
    }

    drop_lidar_overflow_locked();
    if (lidar_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        meas.lidar_beg_time = time_buffer.front();
        current_lidar_receive_wall_time = wall_time_buffer.empty() ? 0.0 : wall_time_buffer.front();
        if (meas.lidar->points.size() <= 1) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            std::cerr << "Too few input point cloud!\n";
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num ++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }

        meas.lidar_end_time = lidar_end_time;

        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        if (should_drop_waiting_lidar_locked(omp_get_wtime()))
        {
            meas.imu.clear();
            pop_lidar_front_locked();
        }
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = get_time_sec(imu_buffer.front()->header.stamp);
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = get_time_sec(imu_buffer.front()->header.stamp);
        if(imu_time > lidar_end_time) break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    if (!wall_time_buffer.empty()) wall_time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI());
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
        }

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        // laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFull->publish(laserCloudmsg);
        publish_count.fetch_sub(PUBFRAME_PERIOD, std::memory_order_relaxed);
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    /*
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i], \
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
    */
}

void publish_frame_body(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body)
{
    // 定位轻量模式下可发布降采样后的 body cloud，避免 GICP 与 FAST-LIO 抢占过多 CPU/带宽。
    PointCloudXYZI::Ptr laserCloudBodyRes(dense_body_pub_en ? feats_undistort : feats_down_body);
    int size = laserCloudBodyRes->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&laserCloudBodyRes->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFull_body->publish(laserCloudmsg);
    publish_count.fetch_sub(PUBFRAME_PERIOD, std::memory_order_relaxed);
}

void publish_effect_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = get_ros_time(lidar_end_time);
    laserCloudFullRes3.header.frame_id = "camera_init";
    pubLaserCloudEffect->publish(laserCloudFullRes3);
}

void publish_map(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap)
{
    PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
    int size = laserCloudFullRes->points.size();
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                            &laserCloudWorld->points[i]);
    }
    *pcl_wait_pub += *laserCloudWorld;

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*pcl_wait_pub, laserCloudmsg);
    // laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = "camera_init";
    pubLaserCloudMap->publish(laserCloudmsg);

    // sensor_msgs::msg::PointCloud2 laserCloudMap;
    // pcl::toROSMsg(*featsFromMap, laserCloudMap);
    // laserCloudMap.header.stamp = get_ros_time(lidar_end_time);
    // laserCloudMap.header.frame_id = "camera_init";
    // pubLaserCloudMap->publish(laserCloudMap);
}

void save_to_pcd()
{
    pcl::PCDWriter pcd_writer;
    pcd_writer.writeBinary(map_file_path, *pcl_wait_pub);
}

template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped, std::unique_ptr<tf2_ros::TransformBroadcaster> & tf_br)
{
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "body";
    odomAftMapped.header.stamp = get_ros_time(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    auto P = kf.get_P();
    for (int i = 0; i < 6; i ++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i*6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i*6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i*6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i*6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);
    }
    // 协方差必须在发布前写入，否则 logger 收到的是上一帧甚至全零数据。
    pubOdomAftMapped->publish(odomAftMapped);

    geometry_msgs::msg::TransformStamped trans;
    trans.header.frame_id = "camera_init";
    trans.header.stamp = odomAftMapped.header.stamp;
    trans.child_frame_id = "body";
    trans.transform.translation.x = odomAftMapped.pose.pose.position.x;
    trans.transform.translation.y = odomAftMapped.pose.pose.position.y;
    trans.transform.translation.z = odomAftMapped.pose.pose.position.z;
    trans.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
    trans.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
    trans.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
    trans.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
    tf_br->sendTransform(trans);
}

void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = get_ros_time(lidar_end_time); // ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        pubPath->publish(path);
    }
}

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->resize(feats_down_size);
    corr_normvect->resize(feats_down_size);
    total_residual = 0.0; 

    const bool map_tree = prior_map_loaded && prior_mode != "legacy";
    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        if (map_tree) p_global = prior_alignment.mapPoint(p_global);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                // The signed distance is measured in the tree frame. Feed the
                // existing position, attitude and extrinsic Jacobians in odom.
                V3D normal(pabcd(0), pabcd(1), pabcd(2));
                if (map_tree) normal = prior_alignment.odomNormal(normal);
                normvec->points[i].x = normal.x();
                normvec->points[i].y = normal.y();
                normvec->points[i].z = normal.z();
                normvec->points[i].intensity = pd2;
                res_last[i] = abs(pd2);
            }
        }
    }
    
    effct_feat_num = 0;

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i];
            corr_normvect->points[effct_feat_num] = normvec->points[i];
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }

    if (effct_feat_num < 1)
    {
        ekfom_data.valid = false;
        std::cerr << "No Effective Points!" << std::endl;
        // ROS_WARN("No Effective Points! \n");
        return;
    }

    res_mean_last = total_residual / effct_feat_num;
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12); //23
    ekfom_data.h.resize(effct_feat_num);

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }
    solve_time += omp_get_wtime() - solve_start_;
}

class LaserMappingNode : public rclcpp::Node
{
public:
    LaserMappingNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : Node("laser_mapping", options)
    {
        this->declare_parameter<bool>("publish.path_en", true);
        this->declare_parameter<bool>("publish.effect_map_en", false);
        this->declare_parameter<bool>("publish.map_en", false);
        this->declare_parameter<bool>("publish.scan_publish_en", true);
        this->declare_parameter<bool>("publish.scan_worldframe_pub_en", true);
        this->declare_parameter<bool>("publish.dense_publish_en", true);
        this->declare_parameter<bool>("publish.scan_bodyframe_pub_en", true);
        this->declare_parameter<bool>("publish.dense_bodyframe_pub_en", true);
        this->declare_parameter<int>("max_iteration", 4);
        this->declare_parameter<string>("map_file_path", "");
        this->declare_parameter<string>("common.lid_topic", "/livox/lidar");
        this->declare_parameter<string>("common.imu_topic", "/livox/imu");
        this->declare_parameter<bool>("common.time_sync_en", false);
        this->declare_parameter<double>("common.time_offset_lidar_to_imu", 0.0);
        this->declare_parameter<double>("filter_size_corner", 0.5);
        this->declare_parameter<double>("filter_size_surf", 0.5);
        this->declare_parameter<double>("filter_size_map", 0.5);
        this->declare_parameter<double>("cube_side_length", 200.);
        this->declare_parameter<float>("mapping.det_range", 300.);
        this->declare_parameter<double>("mapping.fov_degree", 180.);
        this->declare_parameter<double>("mapping.gyr_cov", 0.1);
        this->declare_parameter<double>("mapping.acc_cov", 0.1);
        this->declare_parameter<double>("mapping.b_gyr_cov", 0.0001);
        this->declare_parameter<double>("mapping.b_acc_cov", 0.0001);
        this->declare_parameter<double>("preprocess.blind", 0.01);
        this->declare_parameter<int>("preprocess.lidar_type", AVIA);
        this->declare_parameter<int>("preprocess.scan_line", 16);
        this->declare_parameter<int>("preprocess.timestamp_unit", US);
        this->declare_parameter<int>("preprocess.scan_rate", 10);
        // 车体自身结构扇区掩膜（默认关闭）：方位 [az_min,az_max]°、仰角 [el_min,el_max]° 且
        // 距离 < max_range 的点直接丢弃。用于剔除随车固定的近距结构（如雷达安装座）。
        this->declare_parameter<bool>("preprocess.self_mask_enable", false);
        this->declare_parameter<double>("preprocess.self_mask_az_min_deg", 145.0);
        this->declare_parameter<double>("preprocess.self_mask_az_max_deg", 225.0);
        this->declare_parameter<double>("preprocess.self_mask_el_min_deg", -12.0);
        this->declare_parameter<double>("preprocess.self_mask_el_max_deg", 18.0);
        this->declare_parameter<double>("preprocess.self_mask_max_range", 0.35);
        // 高度上限过滤：雷达系 z 朝上，丢掉 z > max_point_z 的高处/天花板点。
        this->declare_parameter<bool>("preprocess.max_z_filter_enable", false);
        this->declare_parameter<double>("preprocess.max_point_z", 3.0);
        this->declare_parameter<int>("point_filter_num", 2);
        this->declare_parameter<bool>("feature_extract_enable", false);
        this->declare_parameter<bool>("scan_to_map_enable", true);
        this->declare_parameter<bool>("runtime_pos_log_enable", false);
        this->declare_parameter<bool>("diagnostics.internal_timing_log_enable", false);
        this->declare_parameter<string>("diagnostics.internal_timing_log_path", "mapping_sessions/fastlio_internal_timing.csv");
        this->declare_parameter<int>("diagnostics.internal_timing_print_interval", 50);
        this->declare_parameter<bool>("diagnostics.mapping_quality_publish_enable", true);
        this->declare_parameter<string>("diagnostics.mapping_quality_topic", "/fastlio/mapping_quality");
        this->declare_parameter<bool>("diagnostics.realtime_lidar_drop_enable", true);
        this->declare_parameter<int>("diagnostics.max_lidar_buffer_size", 3);
        this->declare_parameter<double>("diagnostics.max_lidar_buffer_latency_ms", 300.0);
        this->declare_parameter<int>("diagnostics.executor_threads", 4);
        this->declare_parameter<bool>("diagnostics.lidar_qos_reliable", false);
        this->declare_parameter<int>("diagnostics.lidar_qos_depth", 5);
        this->declare_parameter<bool>("diagnostics.imu_qos_reliable", false);
        this->declare_parameter<int>("diagnostics.imu_qos_depth", 20);
        this->declare_parameter<bool>("diagnostics.imu_callback_timing_log_enable", false);
        this->declare_parameter<string>("diagnostics.imu_callback_timing_log_path", "mapping_sessions/fastlio_imu_callback_timing.csv");
        this->declare_parameter<double>("diagnostics.imu_timing_warn_wall_gap_ms", 50.0);
        this->declare_parameter<double>("diagnostics.imu_timing_warn_stamp_gap_ms", 50.0);
        this->declare_parameter<double>("diagnostics.imu_timing_burst_wall_interval_ms", 1.0);
        this->declare_parameter<double>("diagnostics.imu_timing_burst_stamp_interval_ms", 2.0);
        this->declare_parameter<int>("diagnostics.imu_callback_queue_warn_size", 200);
        this->declare_parameter<bool>("diagnostics.lidar_preprocess_timing_log_enable", false);
        this->declare_parameter<string>("diagnostics.lidar_preprocess_timing_log_path", "mapping_sessions/fastlio_lidar_preprocess_timing.csv");
        this->declare_parameter<double>("diagnostics.lidar_preprocess_warn_ms", 20.0);
        this->declare_parameter<int>("diagnostics.lidar_preprocess_print_interval", 50);
        this->declare_parameter<double>("diagnostics.lidar_preprocess_stale_behind_imu_ms", 0.0);
        this->declare_parameter<bool>("mapping.extrinsic_est_en", true);
        this->declare_parameter<bool>("pcd_save.pcd_save_en", false);
        // 方案2：匹配先验地图（默认关闭，见 try_apply_prior_map 的说明）。
        this->declare_parameter<string>("prior_map.mode", "legacy");
        this->declare_parameter<bool>("prior_map.enable", false);
        this->declare_parameter<string>("prior_map.pcd_path", "");
        this->declare_parameter<string>("prior_map.map_frame", "map");
        this->declare_parameter<string>("prior_map.odom_frame", "odom");
        this->declare_parameter<double>("prior_map.leaf_size", 0.4);
        this->declare_parameter<double>("prior_map.max_radius_m", 60.0);
        this->declare_parameter<double>("prior_map.anchor_delay_sec", 60.0);
        this->declare_parameter<double>("prior_map.z_offset_m", 0.0);
        this->declare_parameter<string>("prior_map.source_forward_axis", "z");
        this->declare_parameter<double>("prior_map.source_forward_sign", -1.0);
        this->declare_parameter<string>("prior_map.source_left_axis", "x");
        this->declare_parameter<double>("prior_map.source_left_sign", -1.0);
        this->declare_parameter<string>("prior_map.source_up_axis", "y");
        this->declare_parameter<double>("prior_map.source_up_sign", 1.0);
        this->declare_parameter<double>("prior_map.max_file_mb", 300.0);
        this->declare_parameter<bool>("prior_map.freeze_map_after_load", false);
        this->declare_parameter<int>("pcd_save.interval", -1);
        this->declare_parameter<vector<double>>("mapping.extrinsic_T", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_R", vector<double>());

        this->get_parameter_or<bool>("publish.path_en", path_en, true);
        this->get_parameter_or<bool>("publish.effect_map_en", effect_pub_en, false);
        this->get_parameter_or<bool>("publish.map_en", map_pub_en, false);
        this->get_parameter_or<bool>("publish.scan_publish_en", scan_pub_en, true);
        this->get_parameter_or<bool>("publish.scan_worldframe_pub_en", scan_world_pub_en, true);
        this->get_parameter_or<bool>("publish.dense_publish_en", dense_pub_en, true);
        this->get_parameter_or<bool>("publish.scan_bodyframe_pub_en", scan_body_pub_en, true);
        this->get_parameter_or<bool>("publish.dense_bodyframe_pub_en", dense_body_pub_en, true);
        this->get_parameter_or<int>("max_iteration", NUM_MAX_ITERATIONS, 4);
        this->get_parameter_or<string>("map_file_path", map_file_path, "");
        this->get_parameter_or<string>("common.lid_topic", lid_topic, "/livox/lidar");
        this->get_parameter_or<string>("common.imu_topic", imu_topic,"/livox/imu");
        this->get_parameter_or<bool>("common.time_sync_en", time_sync_en, false);
        this->get_parameter_or<double>("common.time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
        this->get_parameter_or<double>("filter_size_corner",filter_size_corner_min,0.5);
        this->get_parameter_or<double>("filter_size_surf",filter_size_surf_min,0.5);
        this->get_parameter_or<double>("filter_size_map",filter_size_map_min,0.5);
        this->get_parameter_or<double>("cube_side_length",cube_len,200.f);
        this->get_parameter_or<float>("mapping.det_range",DET_RANGE,300.f);
        this->get_parameter_or<double>("mapping.fov_degree",fov_deg,180.f);
        this->get_parameter_or<double>("mapping.gyr_cov",gyr_cov,0.1);
        this->get_parameter_or<double>("mapping.acc_cov",acc_cov,0.1);
        this->get_parameter_or<double>("mapping.b_gyr_cov",b_gyr_cov,0.0001);
        this->get_parameter_or<double>("mapping.b_acc_cov",b_acc_cov,0.0001);
        this->get_parameter_or<double>("preprocess.blind", p_pre->blind, 0.01);
        this->get_parameter_or<int>("preprocess.lidar_type", p_pre->lidar_type, AVIA);
        this->get_parameter_or<int>("preprocess.scan_line", p_pre->N_SCANS, 16);
        this->get_parameter_or<int>("preprocess.timestamp_unit", p_pre->time_unit, US);
        this->get_parameter_or<int>("preprocess.scan_rate", p_pre->SCAN_RATE, 10);
        this->get_parameter_or<bool>("preprocess.self_mask_enable", p_pre->self_mask_enable, false);
        this->get_parameter_or<double>("preprocess.self_mask_az_min_deg", p_pre->self_mask_az_min_deg, 145.0);
        this->get_parameter_or<double>("preprocess.self_mask_az_max_deg", p_pre->self_mask_az_max_deg, 225.0);
        this->get_parameter_or<double>("preprocess.self_mask_el_min_deg", p_pre->self_mask_el_min_deg, -12.0);
        this->get_parameter_or<double>("preprocess.self_mask_el_max_deg", p_pre->self_mask_el_max_deg, 18.0);
        this->get_parameter_or<double>("preprocess.self_mask_max_range", p_pre->self_mask_max_range, 0.35);
        this->get_parameter_or<bool>("preprocess.max_z_filter_enable", p_pre->max_z_filter_enable, false);
        this->get_parameter_or<double>("preprocess.max_point_z", p_pre->max_point_z, 3.0);
        this->get_parameter_or<int>("point_filter_num", p_pre->point_filter_num, 2);
        this->get_parameter_or<bool>("feature_extract_enable", p_pre->feature_enabled, false);
        this->get_parameter_or<bool>("scan_to_map_enable", scan_to_map_enable_, true);
        this->get_parameter_or<bool>("runtime_pos_log_enable", runtime_pos_log, 0);
        this->get_parameter_or<bool>("diagnostics.internal_timing_log_enable", internal_timing_log_enable_, false);
        this->get_parameter_or<string>("diagnostics.internal_timing_log_path", internal_timing_log_path_, "mapping_sessions/fastlio_internal_timing.csv");
        this->get_parameter_or<int>("diagnostics.internal_timing_print_interval", internal_timing_print_interval_, 50);
        this->get_parameter_or<bool>("diagnostics.mapping_quality_publish_enable", mapping_quality_publish_enable_, true);
        this->get_parameter_or<string>("diagnostics.mapping_quality_topic", mapping_quality_topic_, "/fastlio/mapping_quality");
        int max_lidar_buffer_size_param = 3;
        int executor_thread_num_param = 4;
        this->get_parameter_or<bool>("diagnostics.realtime_lidar_drop_enable", realtime_lidar_drop_enable, true);
        this->get_parameter_or<int>("diagnostics.max_lidar_buffer_size", max_lidar_buffer_size_param, 3);
        this->get_parameter_or<double>("diagnostics.max_lidar_buffer_latency_ms", realtime_lidar_max_latency_ms, 300.0);
        this->get_parameter_or<int>("diagnostics.executor_threads", executor_thread_num_param, 4);
        this->get_parameter_or<bool>("diagnostics.lidar_qos_reliable", lidar_qos_reliable, false);
        this->get_parameter_or<int>("diagnostics.lidar_qos_depth", lidar_qos_depth, 5);
        this->get_parameter_or<bool>("diagnostics.imu_qos_reliable", imu_qos_reliable, false);
        this->get_parameter_or<int>("diagnostics.imu_qos_depth", imu_qos_depth, 20);
        this->get_parameter_or<bool>("diagnostics.imu_callback_timing_log_enable", imu_callback_timing_log_enable, false);
        this->get_parameter_or<string>("diagnostics.imu_callback_timing_log_path", imu_callback_timing_log_path, "mapping_sessions/fastlio_imu_callback_timing.csv");
        this->get_parameter_or<double>("diagnostics.imu_timing_warn_wall_gap_ms", imu_timing_warn_wall_gap_ms, 50.0);
        this->get_parameter_or<double>("diagnostics.imu_timing_warn_stamp_gap_ms", imu_timing_warn_stamp_gap_ms, 50.0);
        this->get_parameter_or<double>("diagnostics.imu_timing_burst_wall_interval_ms", imu_timing_burst_wall_interval_ms, 1.0);
        this->get_parameter_or<double>("diagnostics.imu_timing_burst_stamp_interval_ms", imu_timing_burst_stamp_interval_ms, 2.0);
        int imu_callback_queue_warn_size_param = 200;
        this->get_parameter_or<int>("diagnostics.imu_callback_queue_warn_size", imu_callback_queue_warn_size_param, 200);
        this->get_parameter_or<bool>("diagnostics.lidar_preprocess_timing_log_enable", lidar_preprocess_timing_log_enable, false);
        this->get_parameter_or<string>("diagnostics.lidar_preprocess_timing_log_path", lidar_preprocess_timing_log_path, "mapping_sessions/fastlio_lidar_preprocess_timing.csv");
        this->get_parameter_or<double>("diagnostics.lidar_preprocess_warn_ms", lidar_preprocess_warn_ms, 20.0);
        this->get_parameter_or<int>("diagnostics.lidar_preprocess_print_interval", lidar_preprocess_print_interval, 50);
        this->get_parameter_or<double>("diagnostics.lidar_preprocess_stale_behind_imu_ms", lidar_preprocess_stale_behind_imu_ms, 0.0);
        realtime_lidar_max_buffer_size = static_cast<size_t>(std::max(1, max_lidar_buffer_size_param));
        realtime_lidar_max_latency_ms = std::max(0.0, realtime_lidar_max_latency_ms);
        executor_thread_num = std::max(2, executor_thread_num_param);
        lidar_qos_depth = std::max(1, lidar_qos_depth);
        imu_qos_depth = std::max(1, imu_qos_depth);
        imu_timing_warn_wall_gap_ms = std::max(0.0, imu_timing_warn_wall_gap_ms);
        imu_timing_warn_stamp_gap_ms = std::max(0.0, imu_timing_warn_stamp_gap_ms);
        imu_timing_burst_wall_interval_ms = std::max(0.0, imu_timing_burst_wall_interval_ms);
        imu_timing_burst_stamp_interval_ms = std::max(0.0, imu_timing_burst_stamp_interval_ms);
        imu_callback_queue_warn_size = static_cast<size_t>(std::max(1, imu_callback_queue_warn_size_param));
        lidar_preprocess_warn_ms = std::max(0.0, lidar_preprocess_warn_ms);
        lidar_preprocess_print_interval = std::max(0, lidar_preprocess_print_interval);
        lidar_preprocess_stale_behind_imu_ms = std::max(0.0, lidar_preprocess_stale_behind_imu_ms);
        this->get_parameter_or<bool>("mapping.extrinsic_est_en", extrinsic_est_en, true);
        this->get_parameter_or<bool>("pcd_save.pcd_save_en", pcd_save_en, false);
        this->get_parameter_or<bool>("prior_map.enable", prior_map_enable, false);
        this->get_parameter_or<string>("prior_map.pcd_path", prior_map_pcd_path, "");
        this->get_parameter_or<string>("prior_map.map_frame", prior_map_map_frame, "map");
        this->get_parameter_or<string>("prior_map.odom_frame", prior_map_odom_frame, "odom");
        this->get_parameter_or<double>("prior_map.leaf_size", prior_map_leaf_size, 0.4);
        this->get_parameter_or<double>("prior_map.max_radius_m", prior_map_max_radius_m, 60.0);
        this->get_parameter_or<double>("prior_map.anchor_delay_sec", prior_map_anchor_delay_sec, 60.0);
        this->get_parameter_or<double>("prior_map.z_offset_m", prior_map_z_offset_m, 0.0);
        this->get_parameter_or<string>("prior_map.source_forward_axis", prior_map_source_forward_axis, "z");
        this->get_parameter_or<double>("prior_map.source_forward_sign", prior_map_source_forward_sign, -1.0);
        this->get_parameter_or<string>("prior_map.source_left_axis", prior_map_source_left_axis, "x");
        this->get_parameter_or<double>("prior_map.source_left_sign", prior_map_source_left_sign, -1.0);
        this->get_parameter_or<string>("prior_map.source_up_axis", prior_map_source_up_axis, "y");
        this->get_parameter_or<double>("prior_map.source_up_sign", prior_map_source_up_sign, 1.0);
        this->get_parameter_or<double>("prior_map.max_file_mb", prior_map_max_file_mb, 300.0);
        this->get_parameter_or<bool>("prior_map.freeze_map_after_load", prior_map_freeze_map_after_load, false);
        prior_mode = this->get_parameter("prior_map.mode").as_string();
        if (prior_mode != "legacy" && prior_mode != "synced" && prior_mode != "fixed")
            throw std::invalid_argument("prior_map.mode must be legacy, synced or fixed");
        if (prior_mode != "legacy" && (!prior_map_enable || !prior_map_freeze_map_after_load))
            throw std::invalid_argument("map-frame prior requires prior_map.enable and freeze_map_after_load");
        if (prior_mode != "legacy")
        {
            std::error_code ec;
            const auto bytes = std::filesystem::file_size(prior_map_pcd_path, ec);
            if (ec || bytes == 0 || (prior_map_max_file_mb > 0.0 &&
                bytes > prior_map_max_file_mb * 1024.0 * 1024.0))
                throw std::runtime_error("Missing, empty or oversized prior_map.pcd_path: " + prior_map_pcd_path);
        }
        if (prior_map_enable && prior_mode == "legacy")
        {
            prior_map_tf_buffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            prior_map_tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*prior_map_tf_buffer);
        }
        if (prior_map_enable)
        {
            RCLCPP_INFO(this->get_logger(), "prior_map.mode=%s", prior_mode.c_str());
            RCLCPP_INFO(this->get_logger(),
                "先验匹配已配置：先验地图=%s frame=%s->%s leaf=%.2fm radius=%.0fm delay=%.0fs "
                "z_offset=%.2fm max_file=%.0fMB",
                prior_map_pcd_path.c_str(), prior_map_map_frame.c_str(),
                prior_map_odom_frame.c_str(), prior_map_leaf_size,
                prior_map_max_radius_m, prior_map_anchor_delay_sec,
                prior_map_z_offset_m, prior_map_max_file_mb);
        }
        this->get_parameter_or<int>("pcd_save.interval", pcd_save_interval, -1);
        this->get_parameter_or<vector<double>>("mapping.extrinsic_T", extrinT, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_R", extrinR, vector<double>());

        RCLCPP_INFO(this->get_logger(), "p_pre->lidar_type %d", p_pre->lidar_type);

        path.header.stamp = this->get_clock()->now();
        path.header.frame_id ="camera_init";

        // /*** variables definition ***/
        // int effect_feat_num = 0, frame_num = 0;
        // double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
        // bool flg_EKF_converged, EKF_stop_flg = 0;

        FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
        HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

        _featsArray.reset(new PointCloudXYZI());

        memset(point_selected_surf, true, sizeof(point_selected_surf));
        memset(res_last, -1000.0f, sizeof(res_last));
        downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
        downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
        memset(point_selected_surf, true, sizeof(point_selected_surf));
        memset(res_last, -1000.0f, sizeof(res_last));

        Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
        Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
        p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
        p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
        p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
        p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
        p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));

        fill(epsi, epsi+23, 0.001);
        kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

        /*** debug record ***/
        if (runtime_pos_log)
        {
            string pos_log_dir = root_dir + "/Log/pos_log.txt";
            fp = fopen(pos_log_dir.c_str(),"w");

            fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"),ios::out);
            fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
            fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"),ios::out);
            if (fout_pre && fout_out)
                cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
            else
                cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;
        }
        open_internal_timing_log();
        open_imu_callback_timing_log();
        open_lidar_preprocess_timing_log();

        /*** ROS subscribe initialization ***/
        lidar_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        imu_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        timer_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        map_timer_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        // Serialize anchor changes with the whole scan, including all IEKF
        // iterations and OpenMP workers. Never modify the filter state here.
        if (prior_mode != "legacy")
        {
            rclcpp::SubscriptionOptions options;
            options.callback_group = timer_callback_group_;
            using Anchor = geometry_msgs::msg::TransformStamped;
            anchor_sub_ = create_subscription<Anchor>(
                "/fastlio_nav2/prior_anchor", rclcpp::QoS(1).reliable().transient_local(),
                [this](const Anchor::SharedPtr msg) {
                    const auto & q = msg->transform.rotation;
                    const auto & t = msg->transform.translation;
                    if (msg->header.frame_id != prior_map_map_frame ||
                        msg->child_frame_id != prior_map_odom_frame ||
                        (have_anchor && rclcpp::Time(msg->header.stamp) <= rclcpp::Time(accepted_anchor.header.stamp)) ||
                        !prior_alignment.assign(Eigen::Quaterniond(q.w, q.x, q.y, q.z),
                            V3D(t.x, t.y, t.z), prior_map_z_offset_m))
                    {
                        RCLCPP_WARN(get_logger(), "Ignored invalid or stale prior_anchor");
                        return;
                    }
                    accepted_anchor = *msg;
                    have_anchor = true;
                    RCLCPP_INFO(get_logger(), "prior_anchor mode=%s xy=(%.4f,%.4f) yaw=%.5f deg",
                        prior_mode.c_str(), t.x, t.y,
                        std::atan2(prior_alignment.rotation(1,0), prior_alignment.rotation(0,0)) * 180.0 / M_PI);
                }, options);
        }

        rclcpp::SubscriptionOptions lidar_sub_options;
        lidar_sub_options.callback_group = lidar_callback_group_;
        rclcpp::SubscriptionOptions imu_sub_options;
        imu_sub_options.callback_group = imu_callback_group_;
        auto lidar_pc_qos = rclcpp::QoS(rclcpp::KeepLast(lidar_qos_depth));
        if (lidar_qos_reliable)
        {
            lidar_pc_qos.reliable();
        }
        else
        {
            lidar_pc_qos.best_effort();
        }

        if (p_pre->lidar_type == AVIA)
        {
            sub_pcl_livox_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, 20, livox_pcl_cbk, lidar_sub_options);
        }
        else
        {
            sub_pcl_pc_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, lidar_pc_qos, standard_pcl_cbk, lidar_sub_options);
        }
        auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(imu_qos_depth));
        if (imu_qos_reliable)
        {
            imu_qos.reliable();
        }
        else
        {
            imu_qos.best_effort();
        }
        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic, imu_qos, imu_cbk, imu_sub_options);
        pubLaserCloudFull_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 20);
        pubLaserCloudFull_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
        pubLaserCloudEffect_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 20);
        pubLaserCloudMap_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", 20);
        pubOdomAftMapped_ = this->create_publisher<nav_msgs::msg::Odometry>("/Odometry", 20);
        pubPath_ = this->create_publisher<nav_msgs::msg::Path>("/path", 20);
        if (mapping_quality_publish_enable_)
        {
            pubMappingQuality_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(mapping_quality_topic_, 20);
        }
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        //------------------------------------------------------------------------------------------------------
        auto period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0 / 100.0));
        timer_ = this->create_wall_timer(period_ms, std::bind(&LaserMappingNode::timer_callback, this), timer_callback_group_);

        auto map_period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0));
        map_pub_timer_ = this->create_wall_timer(map_period_ms, std::bind(&LaserMappingNode::map_publish_callback, this), map_timer_callback_group_);

        map_save_srv_ = this->create_service<std_srvs::srv::Trigger>("map_save", std::bind(&LaserMappingNode::map_save_callback, this, std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(this->get_logger(),
                    "FAST-LIO realtime executor: threads=%d lidar_drop=%s max_lidar_q=%zu max_lidar_latency=%.1f ms lidar_qos=%s depth=%d imu_qos=%s depth=%d pre_drop_behind_imu=%.1f ms",
                    executor_thread_num, realtime_lidar_drop_enable ? "true" : "false",
                    realtime_lidar_max_buffer_size, realtime_lidar_max_latency_ms,
                    lidar_qos_reliable ? "reliable" : "best_effort", lidar_qos_depth,
                    imu_qos_reliable ? "reliable" : "best_effort", imu_qos_depth,
                    lidar_preprocess_stale_behind_imu_ms);
        RCLCPP_INFO(this->get_logger(), "Node init finished.");
    }

    ~LaserMappingNode()
    {
        if (fout_out.is_open()) fout_out.close();
        if (fout_pre.is_open()) fout_pre.close();
        if (fout_dbg.is_open()) fout_dbg.close();
        if (fout_internal_timing_.is_open()) fout_internal_timing_.close();
        if (fout_imu_callback_timing.is_open()) fout_imu_callback_timing.close();
        if (fp != nullptr) fclose(fp);
    }

private:
    struct BufferSnapshot
    {
        size_t lidar_size = 0;
        size_t time_size = 0;
        size_t imu_size = 0;
        size_t wall_size = 0;
        double front_wall_age_ms = std::numeric_limits<double>::quiet_NaN();
        double last_lidar_stamp = 0.0;
        double last_imu_stamp = -1.0;
        uint64_t dropped_lidar_frames = 0;
    };

    BufferSnapshot take_buffer_snapshot()
    {
        BufferSnapshot snapshot;
        std::lock_guard<std::mutex> lock(mtx_buffer);
        snapshot.lidar_size = lidar_buffer.size();
        snapshot.time_size = time_buffer.size();
        snapshot.imu_size = imu_buffer.size();
        snapshot.wall_size = wall_time_buffer.size();
        snapshot.last_lidar_stamp = last_timestamp_lidar;
        snapshot.last_imu_stamp = last_timestamp_imu;
        snapshot.dropped_lidar_frames = realtime_lidar_drop_count;
        if (!wall_time_buffer.empty())
        {
            snapshot.front_wall_age_ms = (omp_get_wtime() - wall_time_buffer.front()) * 1000.0;
        }
        return snapshot;
    }

    void publish_mapping_quality()
    {
        if (!mapping_quality_publish_enable_ || !pubMappingQuality_) return;

        std::vector<double> residuals;
        const int residual_count = std::min<int>(effct_feat_num, corr_normvect->points.size());
        residuals.reserve(std::max(0, residual_count));
        double residual_sum = 0.0;
        double residual_square_sum = 0.0;
        double residual_max = 0.0;
        for (int i = 0; i < residual_count; ++i)
        {
            const double residual = std::abs(static_cast<double>(corr_normvect->points[i].intensity));
            if (!std::isfinite(residual)) continue;
            residuals.push_back(residual);
            residual_sum += residual;
            residual_square_sum += residual * residual;
            residual_max = std::max(residual_max, residual);
        }

        const double nan = std::numeric_limits<double>::quiet_NaN();
        double residual_mean = nan;
        double residual_rms = nan;
        double residual_p95 = nan;
        if (!residuals.empty())
        {
            residual_mean = residual_sum / static_cast<double>(residuals.size());
            residual_rms = std::sqrt(residual_square_sum / static_cast<double>(residuals.size()));
            const size_t p95_index = static_cast<size_t>(
                std::ceil(0.95 * static_cast<double>(residuals.size()))) - 1;
            std::nth_element(residuals.begin(), residuals.begin() + p95_index, residuals.end());
            residual_p95 = residuals[p95_index];
        }

        const double effective_ratio = feats_down_size > 0 ?
            static_cast<double>(effct_feat_num) / static_cast<double>(feats_down_size) : nan;
        std_msgs::msg::Float64MultiArray msg;
        // 固定字段顺序由 runtime logger 解析，首项时间戳用于跨 topic 精确对帧。
        msg.data = {
            lidar_end_time,
            residual_mean,
            residual_rms,
            residual_p95,
            residuals.empty() ? nan : residual_max,
            static_cast<double>(feats_undistort->points.size()),
            static_cast<double>(feats_down_size),
            static_cast<double>(effct_feat_num),
            effective_ratio,
            static_cast<double>(ikdtree.size())};
        pubMappingQuality_->publish(msg);
    }

    void open_internal_timing_log()
    {
        if (!internal_timing_log_enable_) return;
        fout_internal_timing_.open(internal_timing_log_path_, ios::out);
        if (!fout_internal_timing_.is_open())
        {
            RCLCPP_WARN(this->get_logger(), "Cannot open FAST-LIO internal timing log: %s",
                        internal_timing_log_path_.c_str());
            internal_timing_log_enable_ = false;
            return;
        }
        fout_internal_timing_
            << "row,phase,timer_wall_sec,lidar_buffer_size,time_buffer_size,imu_buffer_size,wall_time_buffer_size,"
            << "lidar_buffer_size_after_sync,time_buffer_size_after_sync,imu_buffer_size_after_sync,wall_time_buffer_size_after_sync,"
            << "dropped_lidar_frames,dropped_lidar_frames_after_sync,"
            << "sync_success,last_timestamp_lidar,last_timestamp_imu,lidar_beg_time,lidar_end_time,lidar_period_sec,"
            << "current_wall_latency_ms,queue_wait_ms,imu_process_ms,downsample_ms,match_solve_ms,map_incremental_ms,publish_ms,total_frame_ms,"
            << "feats_undistort_size,feats_down_size,effective_points,kdtree_size,add_point_size,match_time_ms,solve_time_ms,construct_h_ms\n";
        fout_internal_timing_.flush();
        RCLCPP_INFO(this->get_logger(), "FAST-LIO internal timing log: %s", internal_timing_log_path_.c_str());
    }

    void open_imu_callback_timing_log()
    {
        if (!imu_callback_timing_log_enable) return;
        fout_imu_callback_timing.open(imu_callback_timing_log_path, ios::out);
        if (!fout_imu_callback_timing.is_open())
        {
            RCLCPP_WARN(this->get_logger(), "Cannot open FAST-LIO IMU callback timing log: %s",
                        imu_callback_timing_log_path.c_str());
            imu_callback_timing_log_enable = false;
            return;
        }
        fout_imu_callback_timing
            << "row,source,callback_wall_sec,raw_header_stamp,adjusted_header_stamp,"
            << "wall_interval_ms,raw_stamp_interval_ms,adjusted_stamp_interval_ms,"
            << "wall_minus_raw_stamp_delta_ms,imu_buffer_size_after_push,last_timestamp_lidar,warning_type\n";
        fout_imu_callback_timing.flush();
        RCLCPP_INFO(this->get_logger(), "FAST-LIO IMU callback timing log: %s",
                    imu_callback_timing_log_path.c_str());
    }

    void open_lidar_preprocess_timing_log()
    {
        if (!lidar_preprocess_timing_log_enable) return;
        fout_lidar_preprocess_timing.open(lidar_preprocess_timing_log_path, ios::out);
        if (!fout_lidar_preprocess_timing.is_open())
        {
            RCLCPP_WARN(this->get_logger(), "Cannot open FAST-LIO lidar preprocess timing log: %s",
                        lidar_preprocess_timing_log_path.c_str());
            lidar_preprocess_timing_log_enable = false;
            return;
        }
        fout_lidar_preprocess_timing
            << "row,source,callback_wall_sec,header_stamp,raw_points,output_points,preprocess_ms,"
            << "dropped_before_preprocess,drop_reason,lidar_buffer_size,imu_buffer_size,"
            << "last_timestamp_lidar,last_timestamp_imu,lidar_behind_imu_ms,preprocess_drop_total\n";
        fout_lidar_preprocess_timing.flush();
        RCLCPP_INFO(this->get_logger(), "FAST-LIO lidar preprocess timing log: %s",
                    lidar_preprocess_timing_log_path.c_str());
    }

    void write_internal_timing(
        const std::string &phase,
        bool sync_success,
        const BufferSnapshot &before,
        const BufferSnapshot &after_sync,
        double timer_wall_sec,
        double lidar_beg,
        double lidar_end,
        double lidar_period_sec,
        double current_wall_latency_ms,
        double queue_wait_ms,
        double imu_process_ms,
        double downsample_ms,
        double match_solve_ms,
        double map_incremental_ms,
        double publish_ms,
        double total_frame_ms,
        int feats_undistort_size,
        int feats_down_size_log,
        int effective_points_log,
        int kdtree_size_log,
        int add_point_size_log)
    {
        if (!internal_timing_log_enable_ || !fout_internal_timing_.is_open()) return;

        fout_internal_timing_ << std::fixed << std::setprecision(6)
            << internal_timing_row_++ << ","
            << phase << ","
            << timer_wall_sec << ","
            << before.lidar_size << ","
            << before.time_size << ","
            << before.imu_size << ","
            << before.wall_size << ","
            << after_sync.lidar_size << ","
            << after_sync.time_size << ","
            << after_sync.imu_size << ","
            << after_sync.wall_size << ","
            << before.dropped_lidar_frames << ","
            << after_sync.dropped_lidar_frames << ","
            << (sync_success ? 1 : 0) << ","
            << after_sync.last_lidar_stamp << ","
            << after_sync.last_imu_stamp << ","
            << lidar_beg << ","
            << lidar_end << ","
            << lidar_period_sec << ","
            << current_wall_latency_ms << ","
            << queue_wait_ms << ","
            << imu_process_ms << ","
            << downsample_ms << ","
            << match_solve_ms << ","
            << map_incremental_ms << ","
            << publish_ms << ","
            << total_frame_ms << ","
            << feats_undistort_size << ","
            << feats_down_size_log << ","
            << effective_points_log << ","
            << kdtree_size_log << ","
            << add_point_size_log << ","
            << match_time * 1000.0 << ","
            << solve_time * 1000.0 << ","
            << solve_const_H_time * 1000.0
            << "\n";
        fout_internal_timing_.flush();

        if (internal_timing_print_interval_ > 0 &&
            sync_success &&
            (internal_timing_row_ % static_cast<uint64_t>(internal_timing_print_interval_) == 0))
        {
            RCLCPP_INFO(
                this->get_logger(),
                "[FASTLIO internal] phase=%s lidar_q=%zu->%zu imu_q=%zu->%zu drop=%lu->%lu period=%.3f latency=%.1f ms imu=%.1f match=%.1f map=%.1f pub=%.1f eff=%d",
                phase.c_str(), before.lidar_size, after_sync.lidar_size, before.imu_size, after_sync.imu_size,
                static_cast<unsigned long>(before.dropped_lidar_frames),
                static_cast<unsigned long>(after_sync.dropped_lidar_frames),
                lidar_period_sec, current_wall_latency_ms, imu_process_ms, match_solve_ms,
                map_incremental_ms, publish_ms, effective_points_log);
        }
    }

    void timer_callback()
    {
        const double timer_wall_sec = omp_get_wtime();
        const BufferSnapshot before_sync = take_buffer_snapshot();
        bool sync_success = sync_packages(Measures);
        if(!sync_success)
        {
            write_internal_timing(
                "no_sync", false, before_sync, take_buffer_snapshot(), timer_wall_sec,
                std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(), before_sync.front_wall_age_ms,
                std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::quiet_NaN(), -1, -1, -1, ikdtree.size(), -1);
            return;
        }

        const BufferSnapshot after_sync = take_buffer_snapshot();
        double lidar_period_sec = std::numeric_limits<double>::quiet_NaN();
        if (std::isfinite(prev_internal_lidar_beg_time_))
        {
            lidar_period_sec = Measures.lidar_beg_time - prev_internal_lidar_beg_time_;
        }
        prev_internal_lidar_beg_time_ = Measures.lidar_beg_time;

        if(sync_success)
        {
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                const double t_done = omp_get_wtime();
                const double latency_ms = current_lidar_receive_wall_time > 0.0 ?
                    (t_done - current_lidar_receive_wall_time) * 1000.0 : std::numeric_limits<double>::quiet_NaN();
                write_internal_timing(
                    "first_scan", true, before_sync, after_sync, timer_wall_sec,
                    Measures.lidar_beg_time, Measures.lidar_end_time, lidar_period_sec,
                    latency_ms, latency_ms, 0.0, 0.0, 0.0, 0.0, 0.0,
                    (t_done - timer_wall_sec) * 1000.0, -1, -1, -1, ikdtree.size(), -1);
                return;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();

            p_imu->Process(Measures, kf, feats_undistort);
            double t_imu_done = omp_get_wtime();
            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                const double t_done = omp_get_wtime();
                const double latency_ms = current_lidar_receive_wall_time > 0.0 ?
                    (t_done - current_lidar_receive_wall_time) * 1000.0 : std::numeric_limits<double>::quiet_NaN();
                write_internal_timing(
                    "no_undistort_points", true, before_sync, after_sync, timer_wall_sec,
                    Measures.lidar_beg_time, Measures.lidar_end_time, lidar_period_sec,
                    latency_ms, (t0 - current_lidar_receive_wall_time) * 1000.0,
                    (t_imu_done - t0) * 1000.0, 0.0, 0.0, 0.0, 0.0,
                    (t_done - t0) * 1000.0, 0, -1, -1, ikdtree.size(), -1);
                return;
            }

            /*** 导航减负：scan_to_map_enable=false 时只去畸变+发 body 点云，跳过 match_solve/建图/odom。 ***/
            if (!scan_to_map_enable_)
            {
                downSizeFilterSurf.setInputCloud(feats_undistort);
                downSizeFilterSurf.filter(*feats_down_body);
                publish_frame_body(pubLaserCloudFull_body_);
                const double t_done = omp_get_wtime();
                const double latency_ms = current_lidar_receive_wall_time > 0.0 ?
                    (t_done - current_lidar_receive_wall_time) * 1000.0 : std::numeric_limits<double>::quiet_NaN();
                write_internal_timing(
                    "undistort_only", true, before_sync, after_sync, timer_wall_sec,
                    Measures.lidar_beg_time, Measures.lidar_end_time, lidar_period_sec,
                    latency_ms, (t0 - current_lidar_receive_wall_time) * 1000.0,
                    (t_imu_done - t0) * 1000.0, (t_done - t_imu_done) * 1000.0, 0.0, 0.0, 0.0,
                    (t_done - t0) * 1000.0, feats_undistort->points.size(),
                    feats_down_body->points.size(), -1, ikdtree.size(), -1);
                return;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;
            /*** 首次定位后用先验地图替换自建 ikd-tree ***/
            if (prior_map_enable && !prior_map_applied &&
                (Measures.lidar_beg_time - first_lidar_time) >= prior_map_anchor_delay_sec)
            {
                try_apply_prior_map();
            }
            /*** Segment the map in lidar FOV ***/
            // FOV boxes are in odom. Never prune an immutable map-frame tree.
            if (!prior_map_loaded || prior_mode == "legacy") lasermap_fov_segment();

            /*** downsample the feature points in a scan ***/
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                RCLCPP_INFO(this->get_logger(), "Initialize the map kdtree");
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                }
                const double t_done = omp_get_wtime();
                const double latency_ms = current_lidar_receive_wall_time > 0.0 ?
                    (t_done - current_lidar_receive_wall_time) * 1000.0 : std::numeric_limits<double>::quiet_NaN();
                write_internal_timing(
                    "init_map", true, before_sync, after_sync, timer_wall_sec,
                    Measures.lidar_beg_time, Measures.lidar_end_time, lidar_period_sec,
                    latency_ms, (t0 - current_lidar_receive_wall_time) * 1000.0,
                    (t_imu_done - t0) * 1000.0, (t1 - t_imu_done) * 1000.0, 0.0, 0.0, 0.0,
                    (t_done - t0) * 1000.0, feats_undistort->points.size(), feats_down_size,
                    -1, ikdtree.size(), -1);
                return;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                const double t_done = omp_get_wtime();
                const double latency_ms = current_lidar_receive_wall_time > 0.0 ?
                    (t_done - current_lidar_receive_wall_time) * 1000.0 : std::numeric_limits<double>::quiet_NaN();
                write_internal_timing(
                    "too_few_downsampled_points", true, before_sync, after_sync, timer_wall_sec,
                    Measures.lidar_beg_time, Measures.lidar_end_time, lidar_period_sec,
                    latency_ms, (t0 - current_lidar_receive_wall_time) * 1000.0,
                    (t_imu_done - t0) * 1000.0, (t1 - t_imu_done) * 1000.0, 0.0, 0.0, 0.0,
                    (t_done - t0) * 1000.0, feats_undistort->points.size(), feats_down_size,
                    -1, ikdtree.size(), -1);
                return;
            }
            
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            if (runtime_pos_log && fout_pre.is_open())
            {
                fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;
            }

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
            state_point = kf.get_x();
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            /******* Publish odometry *******/
            publish_mapping_quality();
            publish_odometry(pubOdomAftMapped_, tf_broadcaster_);

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            if (!(prior_map_freeze_map_after_load && prior_map_loaded))
            {
                map_incremental();
            }
            else
            {
                add_point_size = 0;
            }
            t5 = omp_get_wtime();
            
            /******* Publish points *******/
            double t_publish_start = omp_get_wtime();
            if (path_en)                         publish_path(pubPath_);
            if (scan_pub_en && scan_world_pub_en) publish_frame_world(pubLaserCloudFull_);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body_);
            if (effect_pub_en) publish_effect_world(pubLaserCloudEffect_);
            // if (map_pub_en) publish_map(pubLaserCloudMap_);
            double t_publish_end = omp_get_wtime();

            const double latency_ms = current_lidar_receive_wall_time > 0.0 ?
                (t_publish_end - current_lidar_receive_wall_time) * 1000.0 : std::numeric_limits<double>::quiet_NaN();
            write_internal_timing(
                "mapped", true, before_sync, after_sync, timer_wall_sec,
                Measures.lidar_beg_time, Measures.lidar_end_time, lidar_period_sec,
                latency_ms, (t0 - current_lidar_receive_wall_time) * 1000.0,
                (t_imu_done - t0) * 1000.0, (t1 - t_imu_done) * 1000.0,
                (t_update_end - t_update_start) * 1000.0, (t5 - t3) * 1000.0,
                (t_publish_end - t_publish_start) * 1000.0, (t_publish_end - t0) * 1000.0,
                feats_undistort->points.size(), feats_down_size, effct_feat_num,
                ikdtree.size(), add_point_size);

            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                dump_lio_state_to_log(fp);
            }
        }
    }

    void map_publish_callback()
    {
        if (map_pub_en) publish_map(pubLaserCloudMap_);
    }

    void map_save_callback(std_srvs::srv::Trigger::Request::ConstSharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res)
    {
        RCLCPP_INFO(this->get_logger(), "Saving map to %s...", map_file_path.c_str());
        if (pcd_save_en)
        {
            save_to_pcd();
            res->success = true;
            res->message = "Map saved.";
        }
        else
        {
            res->success = false;
            res->message = "Map save disabled.";
        }
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pubMappingQuality_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox_;
    rclcpp::CallbackGroup::SharedPtr lidar_callback_group_;
    rclcpp::CallbackGroup::SharedPtr imu_callback_group_;
    rclcpp::CallbackGroup::SharedPtr timer_callback_group_;
    rclcpp::CallbackGroup::SharedPtr map_timer_callback_group_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    // legacy 查询 TF；synced / fixed 订阅 verifier 采纳的变换。
    std::shared_ptr<tf2_ros::TransformListener> prior_map_tf_listener_;
    rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr anchor_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr map_pub_timer_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr map_save_srv_;

    bool effect_pub_en = false, map_pub_en = false;
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    double epsi[23] = {0.001};

    FILE *fp = nullptr;
    ofstream fout_pre, fout_out, fout_dbg;
    bool internal_timing_log_enable_ = false;
    string internal_timing_log_path_ = "mapping_sessions/fastlio_internal_timing.csv";
    int internal_timing_print_interval_ = 50;
    bool mapping_quality_publish_enable_ = true;
    string mapping_quality_topic_ = "/fastlio/mapping_quality";
    // 导航减负：false 时跳过 scan-to-map 匹配(match_solve)、建图与 odom，只去畸变+发 body 点云。
    bool scan_to_map_enable_ = true;
    uint64_t internal_timing_row_ = 0;
    double prev_internal_lidar_beg_time_ = std::numeric_limits<double>::quiet_NaN();
    ofstream fout_internal_timing_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    signal(SIGINT, SigHandle);

    auto node = std::make_shared<LaserMappingNode>();
    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), static_cast<size_t>(executor_thread_num));
    executor.add_node(node);
    executor.spin();

    if (rclcpp::ok())
        rclcpp::shutdown();
    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to /PCD/" << file_name<<endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
