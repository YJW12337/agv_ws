/*********************************************************************************************************************
Copyright (c) 2020 RoboSense
All rights reserved

By downloading, copying, installing or using the software you agree to this license. If you do not agree to this
license, do not download, install, copy or use the software.

License Agreement
For RoboSense LiDAR SDK Library
(3-clause BSD License)

Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
disclaimer in the documentation and/or other materials provided with the distribution.

3. Neither the names of the RoboSense, nor Suteng Innovation Technology, nor the names of other contributors may be used
to endorse or promote products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*********************************************************************************************************************/

#pragma once

#include "source/source.hpp"

#include <rs_driver/api/lidar_driver.hpp>
#include <rs_driver/utility/sync_queue.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <sstream>
#include <string>

// mallinfo2（glibc >= 2.33）用来区分「内存是被 malloc 保留在堆里」还是「确实有对象泄漏」：
// uordblks=在用堆字节、fordblks=空闲堆字节、hblkhd=mmap 出去的字节。
// 堆在涨 = 分配后没释放或 arena 保留；mmap 在涨 = 大块分配后未 munmap。
#if defined(__GLIBC__) && (__GLIBC__ > 2 || (__GLIBC__ == 2 && __GLIBC_MINOR__ >= 33))
#include <malloc.h>
#define RS_LIDAR_HAVE_MALLINFO2 1
#endif

namespace robosense
{
namespace lidar
{

namespace
{
// 待发布点云队列深度（帧）。见 point_cloud_queue_ 成员处的说明。
// 2026-10-29: 8 → 2。实测本机 DDS 走 eno1（100Mbps，MTU 1500），两帧 2.2MB 点云
// 按 10Hz 下发就把链路打满（12.3/12.5 MB/s），发送线程卡在 sock_alloc_send_pskb，
// 每帧 publish 180ms，只能发 5.5 帧/秒，队列被顶到 8 帧 → 点云比 IMU 晚 ~970ms，
// 直接超过 FAST-LIO 的 500ms 实时门限，一帧都进不了匹配。深度砍到 2 后，即使发送
// 端仍慢，最坏滞后也只有「2 帧 + 一次 publish」，不会再累积成一秒。
constexpr size_t kPointCloudQueueCapacity = 2;

// 点云缓冲生命周期计数（每秒诊断用）。判据很简单：
//   cloud_new 应该只在启动后前几秒涨几次就停住；如果它持续以帧率增长，
//   说明缓冲没有回到空闲池，每次都要重新 malloc 39MB（= 内存线性上涨）。
//   live = cloud_new - cloud_dead 应稳定在「解码 1 + 队列 8 + 在途几帧」。
std::atomic<uint64_t> g_cloud_new{ 0 };
std::atomic<uint64_t> g_cloud_dead{ 0 };
std::atomic<uint64_t> g_cloud_reused{ 0 };
std::atomic<uint64_t> g_cloud_recycled{ 0 };

// 诊断行落盘：RS_MSG 走的是 std::cout，而 ROS2 launch 只把 /rosout 里的 rclcpp 日志写进
// ~/.ros/log/<node>_<pid>_*.log，stdout 只在终端可见 —— 事后/远程排查时等于没有日志。
// 所以自诊断行额外追加一份到文件（1 秒 1 行、约 150B，超过 8MB 自动截断重来）。
inline void cloudDiagAppend(const std::string& path, const std::string& text)
{
  try
  {
    std::ifstream probe(path, std::ios::ate);
    const bool too_big = probe && probe.tellg() > static_cast<std::streamoff>(8 * 1024 * 1024);
    probe.close();

    std::ofstream ofs(path, too_big ? std::ios::trunc : std::ios::app);
    if (!ofs)
    {
      return;
    }

    std::time_t now = std::time(nullptr);
    char stamp[16] = { 0 };
    std::strftime(stamp, sizeof(stamp), "%H:%M:%S", std::localtime(&now));
    ofs << stamp << " [rslidar cloud diag] " << text << "\n";
  }
  catch (...)
  {
  }
}

// 每秒自诊断用：本进程的 RSS / VmData（VmData 是堆+匿名映射，能区分「队列积压」和
// 「分配器/映射膨胀」）。读不到就返回空串，绝不影响发布路径。
inline std::string procMemText()
{
  long rss_kb = -1;
  long data_kb = -1;
  try
  {
    std::ifstream ifs("/proc/self/status");
    std::string line;
    while (std::getline(ifs, line))
    {
      if (line.compare(0, 6, "VmRSS:") == 0)
        rss_kb = std::stol(line.substr(6));
      else if (line.compare(0, 7, "VmData:") == 0)
        data_kb = std::stol(line.substr(7));
      if (rss_kb >= 0 && data_kb >= 0)
        break;
    }
  }
  catch (...)
  {
    return std::string();
  }
  std::ostringstream oss;
  oss << "rss=" << (rss_kb / 1024) << "MB data=" << (data_kb / 1024) << "MB";
  return oss.str();
}
}  // namespace

class SourceDriver : public Source
{
public:

  virtual void init(const YAML::Node& config);
  virtual void start();
  virtual void stop();
  virtual void regPacketCallback(DestinationPacket::Ptr dst);
  virtual ~SourceDriver();

  SourceDriver(SourceType src_type);

protected:

  std::shared_ptr<LidarPointCloudMsg> getPointCloud(void);
  void putPointCloud(std::shared_ptr<LidarPointCloudMsg> msg);
  void putPacket(const Packet& msg);
  void putException(const lidar::Error& msg);
  void processPointCloud();

  std::shared_ptr<lidar::LidarDriver<LidarPointCloudMsg>> driver_ptr_;
  SyncQueue<std::shared_ptr<LidarPointCloudMsg>> free_point_cloud_queue_;
  // 待发布点云队列**必须限深**：SyncQueue 默认容量 102400，而每条消息是一个 ~2.2MB 的点云
  // （83k 点 × 26B）。发布线程一旦跟不上（现场是 6 核 Jetson 同时跑 torch+rviz+nav2），
  // 队列就按每条 2.2MB 无界堆积 —— 实测驱动 RSS 以 ~13MB/s 单调涨到 1.4GB/2.8GB，最后不是
  // 被内核 global_oom 杀，就是被内存看门狗 SIGTERM 回收。深度 2 足够吸收一帧抖动：满了就丢
  // **最旧**的那帧（见 putPointCloud），而不是丢最新、更不是堆到两 GB。
  // 传感器流本来就该「宁可丢帧，不可积压」：下游拿到的永远是最新的几帧。
  // 注意：深度本身就是延迟预算 —— 每多存一帧，下游拿到的点云就多老 100ms，而 FAST-LIO
  // 的实时门限只有 500ms，深度 8 正好把延迟堆到失控。
  SyncQueue<std::shared_ptr<LidarPointCloudMsg>, kPointCloudQueueCapacity> point_cloud_queue_;
#ifdef ENABLE_IMU_DATA_PARSE
  std::shared_ptr<ImuData> getImuData(void);
  void putImuData(const std::shared_ptr<ImuData>& msg);
  void processImuData();
  SyncQueue<std::shared_ptr<ImuData>> free_imu_data_queue_;
  SyncQueue<std::shared_ptr<ImuData>> imu_data_queue_;
  std::thread imu_data_process_thread_;
#endif
  std::thread point_cloud_process_thread_;
  bool to_exit_process_;

  // 每秒自诊断（ros_cloud_diag_log_enable）：回答「点云积压在哪、发一帧要多久」。
  // 现场症状是驱动 RSS 以 ~13MB/s 涨到 1.4GB 后被回收，必须能从日志里分清是
  // 「队列积压」（queue 列变大）还是「DDS/分配器膨胀」（data 列变大而 queue 不变）。
  bool cloud_diag_log_enable_;
  std::string cloud_diag_log_path_;      // 诊断行另存一份到这里（stdout 不进 launch 日志文件）
  std::atomic<uint64_t> cloud_dropped_;  // 因队列满被丢掉的帧数（丢最旧，见 putPointCloud）
  std::atomic<uint64_t> cloud_sent_;     // 已交给 ROS 发布的帧数
};

SourceDriver::SourceDriver(SourceType src_type)
  : Source(src_type), to_exit_process_(false),
    cloud_diag_log_enable_(false), cloud_dropped_(0), cloud_sent_(0)
{
}

inline void SourceDriver::init(const YAML::Node& config)
{
  YAML::Node driver_config = yamlSubNodeAbort(config, "driver");
  lidar::RSDriverParam driver_param;

  // 点云发布自诊断（每秒一行）。默认关闭，需要排查「驱动内存为什么涨/点云为什么滞后」时打开。
  yamlRead<bool>(config["ros"], "ros_cloud_diag_log_enable", cloud_diag_log_enable_, false);
  yamlRead<std::string>(config["ros"], "ros_cloud_diag_log_path", cloud_diag_log_path_,
                        "/tmp/rslidar_cloud_diag.log");

  // input related
  yamlRead<uint16_t>(driver_config, "msop_port", driver_param.input_param.msop_port, 6699);
  yamlRead<uint16_t>(driver_config, "difop_port", driver_param.input_param.difop_port, 7788);
#ifdef ENABLE_IMU_DATA_PARSE
  yamlRead<uint16_t>(driver_config, "imu_port", driver_param.input_param.imu_port, 6688);
#endif
  yamlRead<std::string>(driver_config, "host_address", driver_param.input_param.host_address, "0.0.0.0");
  yamlRead<std::string>(driver_config, "group_address", driver_param.input_param.group_address, "0.0.0.0");
  yamlRead<bool>(driver_config, "use_vlan", driver_param.input_param.use_vlan, false);
  yamlRead<std::string>(driver_config, "pcap_path", driver_param.input_param.pcap_path, "");
  yamlRead<float>(driver_config, "pcap_rate", driver_param.input_param.pcap_rate, 1);
  yamlRead<bool>(driver_config, "pcap_repeat", driver_param.input_param.pcap_repeat, true);
  yamlRead<uint16_t>(driver_config, "user_layer_bytes", driver_param.input_param.user_layer_bytes, 0);
  yamlRead<uint16_t>(driver_config, "tail_layer_bytes", driver_param.input_param.tail_layer_bytes, 0);
  yamlRead<uint32_t>(driver_config, "socket_recv_buf", driver_param.input_param.socket_recv_buf, 106496);
  // decoder related
  std::string lidar_type;
  yamlReadAbort<std::string>(driver_config, "lidar_type", lidar_type);
  driver_param.lidar_type = strToLidarType(lidar_type);

  // decoder
  yamlRead<bool>(driver_config, "wait_for_difop", driver_param.decoder_param.wait_for_difop, true);
  yamlRead<bool>(driver_config, "use_lidar_clock", driver_param.decoder_param.use_lidar_clock, false);
  yamlRead<float>(driver_config, "min_distance", driver_param.decoder_param.min_distance, 0.2);
  yamlRead<float>(driver_config, "max_distance", driver_param.decoder_param.max_distance, 200);
  yamlRead<float>(driver_config, "start_angle", driver_param.decoder_param.start_angle, 0);
  yamlRead<float>(driver_config, "end_angle", driver_param.decoder_param.end_angle, 360);
  yamlRead<bool>(driver_config, "dense_points", driver_param.decoder_param.dense_points, false);
  yamlRead<bool>(driver_config, "ts_first_point", driver_param.decoder_param.ts_first_point, false);

  // mechanical decoder
  yamlRead<bool>(driver_config, "config_from_file", driver_param.decoder_param.config_from_file, false);
  yamlRead<std::string>(driver_config, "angle_path", driver_param.decoder_param.angle_path, "");

  uint16_t split_frame_mode;
  yamlRead<uint16_t>(driver_config, "split_frame_mode", split_frame_mode, 1);
  driver_param.decoder_param.split_frame_mode = SplitFrameMode(split_frame_mode);

  yamlRead<float>(driver_config, "split_angle", driver_param.decoder_param.split_angle, 0);
  yamlRead<uint16_t>(driver_config, "num_blks_split", driver_param.decoder_param.num_blks_split, 0);

  // transform
  yamlRead<float>(driver_config, "x", driver_param.decoder_param.transform_param.x, 0);
  yamlRead<float>(driver_config, "y", driver_param.decoder_param.transform_param.y, 0);
  yamlRead<float>(driver_config, "z", driver_param.decoder_param.transform_param.z, 0);
  yamlRead<float>(driver_config, "roll", driver_param.decoder_param.transform_param.roll, 0);
  yamlRead<float>(driver_config, "pitch", driver_param.decoder_param.transform_param.pitch, 0);
  yamlRead<float>(driver_config, "yaw", driver_param.decoder_param.transform_param.yaw, 0);

  switch (src_type_)
  {
    case SourceType::MSG_FROM_LIDAR:
      driver_param.input_type = InputType::ONLINE_LIDAR;
      break;
    case SourceType::MSG_FROM_PCAP:
      driver_param.input_type = InputType::PCAP_FILE;
      break;
    default:
      driver_param.input_type = InputType::RAW_PACKET;
      break;
  }

  driver_param.print();

  driver_ptr_.reset(new lidar::LidarDriver<LidarPointCloudMsg>());
  driver_ptr_->regPointCloudCallback(std::bind(&SourceDriver::getPointCloud, this), 
      std::bind(&SourceDriver::putPointCloud, this, std::placeholders::_1));
  driver_ptr_->regExceptionCallback(
      std::bind(&SourceDriver::putException, this, std::placeholders::_1));
  point_cloud_process_thread_ = std::thread(std::bind(&SourceDriver::processPointCloud, this));

#ifdef ENABLE_IMU_DATA_PARSE
  driver_ptr_->regImuDataCallback(std::bind(&SourceDriver::getImuData, this),std::bind(&SourceDriver::putImuData, this, std::placeholders::_1));
  imu_data_process_thread_ = std::thread(std::bind(&SourceDriver::processImuData, this));
#endif

  if (!driver_ptr_->init(driver_param))
  {
    RS_ERROR << "Driver Initialize Error...." << RS_REND;
    exit(-1);
  }
}

inline void SourceDriver::start()
{
  driver_ptr_->start();
}

inline SourceDriver::~SourceDriver()
{
  stop();
}

inline void SourceDriver::stop()
{
  driver_ptr_->stop();

  to_exit_process_ = true;
  // stop() 会被调用两次：NodeManager::stop() 一次、NodeManager 析构里再一次（它的成员
  // source_vec_ 析构时又走 SourceDriver::~SourceDriver -> stop()）。第二次 join() 一个已经
  // 结束的线程会抛 std::system_error("Invalid argument") 直接 terminate，这就是每个回收周期都
  // 掉一次 core dump 的原因。joinable() 判断让 stop() 变成幂等操作。
  // 同时补上 IMU 线程的 join —— 原来只 join 了点云线程，IMU 线程在进程退出时还在跑。
  if (point_cloud_process_thread_.joinable())
  {
    point_cloud_process_thread_.join();
  }
#ifdef ENABLE_IMU_DATA_PARSE
  if (imu_data_process_thread_.joinable())
  {
    imu_data_process_thread_.join();
  }
#endif
}

inline std::shared_ptr<LidarPointCloudMsg> SourceDriver::getPointCloud(void)
{
  std::shared_ptr<LidarPointCloudMsg> point_cloud = free_point_cloud_queue_.pop();
  if (point_cloud.get() != NULL)
  {
    g_cloud_reused.fetch_add(1);
    return point_cloud;
  }

  g_cloud_new.fetch_add(1);
  return std::shared_ptr<LidarPointCloudMsg>(new LidarPointCloudMsg(),
      [](LidarPointCloudMsg* p) { g_cloud_dead.fetch_add(1); delete p; });
}

inline void SourceDriver::regPacketCallback(DestinationPacket::Ptr dst)
{
  Source::regPacketCallback(dst);
  if (pkt_cb_vec_.size() == 1)
  {
    driver_ptr_->regPacketCallback(
        std::bind(&SourceDriver::putPacket, this, std::placeholders::_1));
  }
}

inline void SourceDriver::putPacket(const Packet& msg)
{
  sendPacket(msg);
}

void SourceDriver::putPointCloud(std::shared_ptr<LidarPointCloudMsg> msg)
{
  // 队列满时（push 返回 -1）丢**最旧**那一帧，把位置让给刚解出来的新帧：同步定位要的是最新
  // 点云，积压的旧帧既没用、又会以每帧 ~2.2MB 的代价把驱动内存顶上去（见 point_cloud_queue_）。
  if (point_cloud_queue_.push(msg) == static_cast<size_t>(-1))
  {
    auto oldest = point_cloud_queue_.pop();
    // 关键：旧帧**收回空闲池复用**，不要在这里析构。
    // 析构意味着每帧 ~2.2MB 的缓冲反复 malloc/free，glibc 会把大块留在 arena 里不还给
    // 内核 —— 实测表现正是「每成功发一帧 RSS 就涨一帧」，一路涨到看门狗上限。
    // 收回复用后驱动持有的缓冲数量固定（解码 1 + 待发队列 8 + 少量在途），不再随丢帧增长。
    // 注意：diag 里 free= 会稳定在 8 附近而不是 1，这是缓冲被回收的正常表现。
    if (oldest && oldest.use_count() == 1)
    {
      free_point_cloud_queue_.push(oldest);
      g_cloud_recycled.fetch_add(1);
    }
    point_cloud_queue_.push(msg);
    cloud_dropped_.fetch_add(1);
  }
}
#ifdef ENABLE_IMU_DATA_PARSE
inline std::shared_ptr<ImuData> SourceDriver::getImuData(void)
{
  std::shared_ptr<ImuData> imuDataPtr = free_imu_data_queue_.pop();
  if (imuDataPtr.get() != NULL)
  {
    return imuDataPtr;
  }
  return std::make_shared<ImuData>();
}
void SourceDriver::putImuData(const std::shared_ptr<ImuData>& msg)
{
  imu_data_queue_.push(msg);
}

void SourceDriver::processImuData()
{
  while (!to_exit_process_)
  {
    std::shared_ptr<ImuData> msg = imu_data_queue_.popWait(100);
    if (msg.get() == NULL)
    {
      continue;
    }
    sendImuData(msg);

    free_imu_data_queue_.push(msg);
  }
}
#endif
void SourceDriver::processPointCloud()
{
  using clock = std::chrono::steady_clock;
  auto last_report = clock::now();
  uint64_t prev_sent = cloud_sent_.load();
  uint64_t prev_dropped = cloud_dropped_.load();
  uint64_t prev_new = g_cloud_new.load();
  uint64_t prev_reuse = g_cloud_reused.load();
  uint64_t prev_recycled = g_cloud_recycled.load();
  double publish_ms_sum = 0.0;
  double publish_ms_max = 0.0;

  while (!to_exit_process_)
  {
    std::shared_ptr<LidarPointCloudMsg> msg = point_cloud_queue_.popWait(100);
    if (msg.get() != NULL)
    {
      // 计时只包住 sendPointCloud：既有「本帧发送耗时」，也顺带给出发布线程的吞吐上限。
      const auto begin = clock::now();
      sendPointCloud(msg);
      const auto end = clock::now();
      const double ms = std::chrono::duration<double, std::milli>(end - begin).count();
      publish_ms_sum += ms;
      publish_ms_max = std::max(publish_ms_max, ms);
      cloud_sent_.fetch_add(1);

      free_point_cloud_queue_.push(msg);
    }

    const auto now = clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_report).count();
    if (elapsed < 1.0)
    {
      continue;
    }

    if (cloud_diag_log_enable_)
    {
      const uint64_t sent = cloud_sent_.load();
      const uint64_t dropped = cloud_dropped_.load();
      const uint64_t sent_window = sent - prev_sent;
      std::ostringstream oss;
      oss << procMemText()
          << " sent=" << sent_window << "/s"
          << " dropped=" << (dropped - prev_dropped) << "/s"
          << " pub_ms(avg/max)=" << (sent_window ? publish_ms_sum / sent_window : 0.0)
          << "/" << publish_ms_max
          << " queue=" << point_cloud_queue_.size() << '/' << kPointCloudQueueCapacity
          << " free=" << free_point_cloud_queue_.size()
          << " buff(new/reuse/recyc)=" << (g_cloud_new.load() - prev_new) << '/'
          << (g_cloud_reused.load() - prev_reuse) << '/' << (g_cloud_recycled.load() - prev_recycled)
          << " live=" << (g_cloud_new.load() - g_cloud_dead.load());
#ifdef RS_LIDAR_HAVE_MALLINFO2
      // 内存归因：heap_used 涨 = 分配没释放（真泄漏）或 arena 留着；mmap 涨 = 大块没 munmap；
      // heap_free 很大 = glibc 手里攒着已释放的空闲块不还给内核（MALLOC_TRIM_THRESHOLD_ 可治）。
      const struct mallinfo2 mi = mallinfo2();
      oss << " heap_used=" << (mi.uordblks >> 20) << "MB"
          << " heap_free=" << (mi.fordblks >> 20) << "MB"
          << " mmap=" << (mi.hblkhd >> 20) << "MB";
#endif
      RS_MSG << "[rslidar cloud diag] " << oss.str() << RS_REND;
      cloudDiagAppend(cloud_diag_log_path_, oss.str());
    }
    prev_sent = cloud_sent_.load();
    prev_dropped = cloud_dropped_.load();
    prev_new = g_cloud_new.load();
    prev_reuse = g_cloud_reused.load();
    prev_recycled = g_cloud_recycled.load();
    publish_ms_sum = 0.0;
    publish_ms_max = 0.0;
    last_report = now;
  }
}

inline void SourceDriver::putException(const lidar::Error& msg)
{
  switch (msg.error_code_type)
  {
    case lidar::ErrCodeType::INFO_CODE:
      RS_INFO << msg.toString() << RS_REND;
      break;
    case lidar::ErrCodeType::WARNING_CODE:
      RS_WARNING << msg.toString() << RS_REND;
      break;
    case lidar::ErrCodeType::ERROR_CODE:
      RS_ERROR << msg.toString() << RS_REND;
      break;
  }
}

}  // namespace lidar
}  // namespace robosense
