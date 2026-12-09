#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>
#include <termios.h>
#include <unistd.h>
#include <string>
#include <vector>
#include <cstring>
#include <thread>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <cmath>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <sys/ioctl.h>   //
#include <sys/socket.h>
#include <tf2_ros/transform_broadcaster.h>

std::thread can_receive_thread;
bool g_can_rx_enable = true;

#define CAN_INTERFACE     "can0"       // 你的 CAN 口
// 运行时可覆盖（ROS 参数 can_interface），用于在 vcan0 上做无风险的发送节奏测试。
std::string can_interface_name = CAN_INTERFACE;
// CAN ID 与物理轮子的实际对应（2026-11-09 实测）：
//   0x0004 发 / 0x0002 回 —— 物理右轮
//   0x0005 发 / 0x0003 回 —— 物理左轮
// 历史命名一直把 MOTOR1 当"左"、MOTOR2 当"右"；下面的变量名和里程计
// 计算仍沿用历史命名（left 对应 MOTOR1），这里只纠正 ID 注释，没有改控制映射。
#define CAN_ID_MOTOR1     0x0004   // 右电机CANID（物理右轮）
#define CAN_ID_MOTOR2     0x0005   // 左电机CANID（物理左轮）
#define CAN_ID_FROM_MOTOR1 0x0002  // 右电机反馈
#define CAN_ID_FROM_MOTOR2 0x0003  // 左电机反馈
#define FRAME_HEADER       0x7B
#define FRAME_TAIL         0x7D
#define SEND_DATA_CHECK    1
#define READ_DATA_CHECK    0
// 轮距（左右轮着地中心距），单位 m。两处都用它：
//   反馈：wz = (vL - vR) / wheel_distance   —— 轮速 odom 的 yaw 全靠这一个数
//   前馈：两轮速差 = wz * wheel_distance / 2
// 2026-10-29 标定：原地转 90° 轮速比物理少 1.2°(1.33%)；360° 那组轮速 366.13° vs 陀螺
//   370.85° 少 4.72°(1.27%)。两次独立测试一致 → 0.48 偏大 1.3%，等效真实轮距 0.4739。
// 为什么这个误差一直看不见：反馈和前馈共用同一个（偏大的）L，两个 1.3% 互相抵消 ——
//   指令转 90° 时 odom 正好报 90°，但车实际转了 91.2°。只有地面记号或陀螺能发现。
// 改成 ROS 参数 wheel_distance，可 ros2 param set 运行时调，无需重编译。
float wheel_distance = 0.4739f;
#define Wheel_Diameter     0.2233f
// 右轮里程计测速补偿：走直线时轮速 odom 会累积假 yaw（左右轮反馈速度不一致）。
// 9.3m 直线累计 -8.4°（假右转）说明右轮反馈被多测了约 0.8%，右轮速度乘 <1 的系数即可消除。
// 标定：跑直线看 yaw_turn_calibration.py 的「轮速_yaw」，调到 ≈0。
//   轮速_yaw 为负（假右转）→ 调小（<1）；为正（假左转）→ 调大（>1）。
// 2026-10-26: 已判明左右差异来自「轮子」（前向增益/摩擦）而不是编码器刻度，
//   改由每轮轮速闭环把两轮反馈锁成同一设定值（见 PID 部分）。
//   因此这里必须保持 1.0：环内已经等速，再乘 0.992 会人为制造 -0.8% 的假偏航。
#define Right_Odom_Scale   1.0f
#define Motor_Gear_Ratio   20
#define Motor_Pole_Pair    5
#define PI                 3.1415926535f
#define control_mode_wheelspeed   0x02
#define control_mode_current      0x01
#define control_mode_duty         0x03

#define FRAME_HEADER_ODOM  0x7C
#define FRAME_TAIL_ODOM    0x7E
#define FRAME_HEADER_IMU   0x7B
#define FRAME_TAIL_IMU   0x7D
#define MAX_FRAME_LEN      128

// 串口全局句柄
int stm32_serial_fd = -1;
bool g_rx_enable = true;  // 接收使能
int can_fd = -1;
float vx = 0.0f;
float wz = 0.0f;
float left_erpm = 0.0f;
float right_erpm = 0.0f;
// 全局里程计积分变量
double odom_x = 0.0;
double odom_y = 0.0;
double odom_theta = 0.0;
rclcpp::Time last_time;   // 时间积分

float current_left_erpm  = 0.0f;  // 左电机当前实际速度
float current_right_erpm = 0.0f;  // 右电机当前实际速度
const int STEP_COUNT = 10;        // 过渡10帧

float current_left_current = 0.0f;
float current_right_current = 0.0f;
const float MAX_CURRENT = 300;
const float MIN_CURRENT = -300;

// 占空比控制专用
// 目标 duty 由 cmd_vel 回调写入，current 由发送定时器平滑/写出；
// 两者解耦后 cmd_vel 到达节奏不再决定 CAN 帧节奏（手动控制偶发猛转的根因）。
std::atomic<float> target_left_duty{0.0f};
std::atomic<float> target_right_duty{0.0f};
std::atomic<float> current_left_duty{0.0f};
std::atomic<float> current_right_duty{0.0f};
std::atomic<int64_t> last_cmd_vel_stamp_ns{0};

// 控制模式：0=占空比(0x03) 1=转速(0x02) 2=电流(0x01)。main 里由 control_mode 参数设置。
// 三种模式共用 target_left_duty/current_left_duty 作为「目标/平滑状态」，量纲按模式解释
// （duty ±1000、erpm ±5000、current ±300），仅编码与限幅不同。
std::atomic<int> g_control_mode{0};

// 占空比发送定时器参数（main 中 declare_parameter 覆盖）
// 电控要求：心跳最慢 2Hz（500ms）、占空比控制帧 10Hz（100ms）。
// 注意 500/100 是整数倍，心跳相位会被后移「占空比周期/2」，避免两个定时器同刻触发。
int   duty_send_period_ms  = 100;     // 占空比固定发送周期（10Hz）
int   heartbeat_period_ms  = 500;     // 心跳发送周期（2Hz，两路电机各一帧）
// 一阶低通：按 20ms 名义 tick 折算，τ = divisor × 20ms（与发送周期解耦）。
// 30 → τ≈0.6s：默认手感（10→0.2s 太快，100→2s 又太慢）。
// 做成 atomic，支持 ros2 param set 运行时改，不用重启节点。
std::atomic<float> duty_smooth_divisor{30.0f};
// cmd_vel 断流超时自动归零。这是全模式（手控/导航/路径复现）唯一的失联刹车：
// 上游停止发布后，Duty_Send_Timer 把目标占空比清零并按 τ 平滑降到 0。
// 导航 15Hz、遥控 10Hz，500ms 留了 5~7 帧余量，又能把「到点后不再发消息」的滑行压短。
int   cmd_vel_timeout_ms   = 500;

// CAN 发送统计。write() 的返回值过去被直接丢弃，TX 卡死时节点完全无感；
// 现在记账 + 限频告警，用来判断「底盘不动」到底是没发出去还是底盘没执行。
std::atomic<uint64_t> can_tx_ok_count{0};
std::atomic<uint64_t> can_tx_fail_count{0};
std::atomic<int64_t>  can_tx_last_warn_ns{0};

// ---- CAN TX 看门狗 ----
// 实机故障：mttcan 驱动 echo_skb 记账错位后 TX 通路会卡死 ——
//   RX 照常（底盘一直发），TX 一帧都出不去（/sys/.../tx_packets 不涨），
//   且 socket 缓冲排不空导致 send() 开始返回失败，内核日志刷
//   「can_put_echo_skb: BUG! echo_skb N is occupied!」+ bus-off 死循环。
// 唯一解法是 unbind/bind 驱动（重启节点没用）。本看门狗负责发现 + 可选自动恢复。
bool        can_watchdog_enabled    = true;
int         can_watchdog_period_ms  = 1000;   // 判定窗口
int         can_watchdog_min_frames = 20;     // 窗口内至少递了这么多帧才判定，防误报
int         can_watchdog_consecutive = 2;     // 连续这么多个窗口都成立才认定
bool        can_auto_recover        = false;  // 默认只告警；装了 sudoers 再打开
int         can_recover_cooldown_ms = 10000;  // 两次自动恢复的最小间隔
int         can_recover_max_attempts = 3;     // 连续恢复这么多次仍失败就放弃
int         can_recover_hold_ms     = 1500;   // 恢复后强制零占空比的时长
std::string can_recover_cmd;                  // main 中 declare_parameter 覆盖
std::atomic<int64_t> can_recover_hold_until_ns{0};
const float MAX_DUTY = 1000.0f;   // 占空比上限（绝大多数电机是 1000）
const float MIN_DUTY = -1000.0f;
const float DUTY_GAIN = 750.0f;
// 在全局区添加（放在宏定义附近即可）
// 转弯/旋转占空比增益。0.2 曾把纯旋转占空比砍到 1.4% 导致轮子完全不动，改回 1.0。
// 可通过 ROS 参数 turn_scale 启动时调整，无需重编译。
float turn_scale = 1.0f;

// 左右轮比例增益补偿。实测（8/21~8/22 诊断 CSV）：
// 0.945 时右轮在常速前进/后退下仍比左轮慢约 0.5~2.5%，补偿应略放大到 0.95。
// 可通过 ROS 参数 right_wheel_gain 启动时调整，无需重编译。
float right_wheel_gain = 1.5f;

// 右轮倒车死区补偿：右轮死区比左轮小，低速倒车时右轮先转/转更快导致倒车跑偏。
// 只在倒车方向施加，且随速度线性衰减到 gate 处归零，避免常速倒车被过度修正。
float right_deadzone_rev = 6.0f;   // 倒车死区偏移（占空比单位，满量程 ±1000）
float deadzone_gate_duty = 50.0f;  // 偏移生效的速度上限（占空比），超过则偏移为 0

// 纯旋转起步死区补偿：原地转要同时克服两轮横向静摩擦，占空比低于死区时轮子根本不转，
// 表现为小 turn 的 j/l 原地转无效（只给角速度、线速度为 0 时）。
//   - 开环路径（pid_enable=false）：把每轮占空比至少抬到该值（方向随 wz），
//     让轮子一次冲过静摩擦死区；命令值已超过该值的轮子不动。
//   - 闭环路径（默认）：它不再是常驻前馈下限，而是起步助力想把输出抬到的 duty；
//     只在轮子还没转起来时投入，轮速超过 pid_breakaway_erpm 后按斜率撤掉。
//     常驻下限会让整个旋转过程超速（ω=0.4 时目标只需 ~72 duty，下限 120 会把
//     轮子推到 ~1.37k erpm），起步窜一下、撤销命令时又突然掉下来。
// 调法：从 0 慢慢加，加到「最小 turn 原地转能稳定起步」为止；加过头会起步窜一下。
float rotate_breakaway_duty = 100.0f;

// 轮速 yaw 角速度死区（deg/s）：直行时左右轮反馈速度差会产生假 yaw（约 ±几 °/s），
// 低于该阈值的转向按噪声清零，避免 yaw 只看轮速时静止/直行航向抖动。
// 默认 10°/s 抑制直行假 yaw；自动跟踪路径时由 /path_tracking/active 话题临时关成 0，
// 手动控制保持默认。原子量：ROS 回调线程写、CAN 接收线程读。
std::atomic<float> yaw_deadzone_deg{10.0f};
float yaw_deadzone_default_deg = 10.0f;

// 设定值低通只在「导航跟踪 + 非原地转」时启用：
//   - 手控（键盘/手柄）：要跟手，不用低通；
//   - 导航原地转：低通会让起步慢半拍，还会和起步助力打架，不用；
//   - 导航直行/弧线/到点停车：保留低通，加速/减速更平顺。
// 由 /path_tracking/active 判断是否在导航跟踪；没有该话题消息 = 手控。
std::atomic<bool> path_tracking_active{false};
bool sp_smooth_tracking_straight_only = true;

// 原地转是否走开环：导航层只有「直行 / 原地转」两段，直行走轮速 PI，原地转开环。
// 开环时按运动学直接算占空比（+ 静摩擦下限），不调用 Wheel_Pid_Tick；
// 设 false 可退回「原地转也走闭环（含 rotate_ff_offset / 起步助力）」的旧行为。
bool rotate_open_loop = true;

// 开环原地转的占空比映射（用实测曲线反解，不是 DUTY_GAIN 的过原点直线）：
//   erpm ≈ 18.8·duty − 750  →  duty ≈ 0.0532·erpm + 40 = 40 + 455·|v_wheel|(m/s)
// 实测依据：0.4 rad/s(=0.096 m/s) 稳态要 84~86 duty；DUTY_GAIN 只给 72。
// 这两个值可运行时调：ros2 param set ... rotate_openloop_duty_per_mps 455.0
float rotate_openloop_dz = 40.0f;            // duty，静摩擦死区（速度→0 时的偏置）
float rotate_openloop_duty_per_mps = 455.0f; // duty per (m/s) 轮缘线速度

// 开环原地转是否「完全复用手控那条路」：Cmd_Vel_To_Duty（DUTY_GAIN + 120 地板）
// + 0.6s 输出低通。默认 true —— 手控的原地转手感就是这么来的，跟踪要一样。
// false 才走上面的实测反解映射 + 未起步踢腿（映射更"准"，但 ω 低于 ~0.2 时
// 映射值就贴在静摩擦死区边上，轮子反复停下→踢腿→停下，10Hz 方波抖动）。
bool rotate_openloop_manual_like = true;

// 手控（/path_tracking/active 不为 true，即键盘遥控/手动）是否退回原来的开环占空比。
// true（默认）= 手控走 Cmd_Vel_To_Duty + 输出低通，只有导航跟踪时才用轮速 PI；
// false = 手控也走闭环（2026-10 起 PID 上的行为）。
bool manual_open_loop = true;

// CAN 接收线程与 ROS 回调线程之间通过原子量传递最新电机反馈。
std::atomic<int32_t> latest_left_erpm{0};
std::atomic<int32_t> latest_right_erpm{0};
std::atomic<int64_t> latest_left_erpm_stamp_ns{0};
std::atomic<int64_t> latest_right_erpm_stamp_ns{0};

// ==================== 轮速闭环（仅 duty 模式） ====================
// 现象：同一个占空比下，左右轮稳态反馈转速不同（随负载在 0.98~1.008 之间变化），
// 固定 right_wheel_gain 只能补偿某一个工作点，换个速度/负载又偏。
// 改为每轮独立 PI + 前馈：
//     u = ff(sp) + Kp·(sp - fb) + I
// 两轮共用同一 sp，积分项的稳态值自然就是该轮需要的 duty 偏差。
// 已判明是「轮子前向增益/摩擦差异」而不是「编码器刻度差异」，
// 所以 fb_scale 默认 1.0（若哪天确认是刻度差，只改这个系数，别改 odom 缩放口径）。
bool pid_enable = true;

struct WheelPidParams
{
  float ff = 0.0877f;       // duty/erpm 前馈斜率（≈ DUTY_GAIN / 8553）
  // 静摩擦死区前馈（duty，方向随设定值）。默认 0：DUTY_GAIN 的 750 是实机
  // 按工作点标定的，斜率里已经含了静摩擦；再加常数反而会在常速段系统性超速
  // （积分被迫长期挂一个 -dz 的偏置）。只有低速起步明显无力时才加 20~50。
  float dz = 0.0f;
  float kp = 0.06f;         // duty/erpm
  float ki = 0.20f;         // duty/(erpm·s)
  float i_clamp = 200.0f;   // 积分限幅（duty），必须大于静摩擦死区
  float fb_scale = 1.0f;    // 反馈刻度（编码器刻度差才需要，轮子差异保持 1.0）
};

struct WheelPidState
{
  float sp = 0.0f;          // 平滑后的设定值（erpm）
  float fb = 0.0f;          // 本拍参与计算的反馈（erpm，已乘 fb_scale）
  float integral = 0.0f;
  float assist = 0.0f;      // 起步助力幅值（duty，方向随 sp）；转起来后按斜率撤掉
  float ff = 0.0f;
  float p = 0.0f;
  float u_des = 0.0f;       // 限幅/斜率之前的输出
  float u = 0.0f;           // 上一拍实际输出，用于斜率限制
  bool stale = false;
};

WheelPidParams pid_params_left;
WheelPidParams pid_params_right;
WheelPidState pid_state_left;
WheelPidState pid_state_right;

float pid_sp_max_erpm = 5000.0f;     // 设定值上限（与 0x02 模式的 ±5000 一致）
float pid_stop_erpm = 20.0f;         // 无命令且设定值低于此值 → 输出 0、清积分
float pid_slew_per_s = 1500.0f;      // 输出斜率限制（duty/s），保护电流、压住 P 的突跳
int   pid_feedback_stale_ms = 300;   // 反馈超过这么久没更新 → 退化纯前馈、停止积分
// 静摩擦起步助力：rotate_breakaway_duty 不再是常驻前馈下限，而是「轮子还没转起来时
// 想把输出抬到的 duty」。轮速超过 pid_breakaway_erpm 后不再直接撤到 0，而是在设定值
// 爬坡期间把输出撑在「目标稳态前馈」上，等设定值到目标附近再交给 PI——否则爬坡的
// 0.6s 里 ff 只有 30~60 duty，低于原地转维持转动所需的 ~70~85 duty，轮子刚被
// 推过 80 erpm 就掉回去、助力再投入，表现为第一下卡顿。
float pid_breakaway_erpm = 80.0f;       // 低于此轮速视为未起步（85 erpm ≈ 0.01 m/s 轮速）
float pid_assist_rise_per_s = 600.0f;   // 助力投入斜率（duty/s）
float pid_assist_fall_per_s = 400.0f;   // 助力撤除斜率（duty/s）
// 原地转专用前馈偏置（duty）：原地转时轮子横拖，摩擦比直行大。按 0.0877 的斜率，
// ω=0.4（821 erpm）只给 72 duty，实测稳态要 ~85 duty（积分原本要 2s 才补上）。
// 只对纯旋转生效，直行/前进不受影响。
float rotate_ff_offset = 14.0f;

// cmd_vel 回调写目标 erpm，发送定时器做设定值平滑 + 闭环。
std::atomic<float> pid_target_left_erpm{0.0f};
std::atomic<float> pid_target_right_erpm{0.0f};
// 诊断日志用（定时器里没有原始 Twist）。
std::atomic<float> last_cmd_linear_x{0.0f};
std::atomic<float> last_cmd_angular_z{0.0f};

// 每个 cmd_vel 回调写一行，供离线标定 GAIN、turn_scale 和左右电机一致性。
std::ofstream control_diagnostics_file;
std::mutex control_diagnostics_mutex;
uint64_t control_diagnostics_sequence = 0;
bool control_diagnostics_enabled = true;
bool control_diagnostics_flush_each_row = true;


// 发送数据结构体
struct SendData
{
  unsigned char tx[8];
};

struct OdomData
{
  float Motor1_Linear_Speed;
  float Motor2_Linear_Speed;
  float linear_x;
  float angular_z;
};


OdomData car;
SendData Send_Data_Motor1;
SendData Send_Data_Motor2;
SendData Send_Data_MotorHeartbit;
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub;
std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
// EKF 融合模式下由 robot_localization 广播 odom->base_footprint，这里停发 TF 避免冲突。
bool publish_tf = true;

// 电机回传速度为大端 32 位 ERPM，先完整恢复再换算成轮边线速度。
int32_t Decode_Motor_Erpm(const struct can_frame & frame)
{
  const uint32_t raw =
    (static_cast<uint32_t>(frame.data[2]) << 24) |
    (static_cast<uint32_t>(frame.data[3]) << 16) |
    (static_cast<uint32_t>(frame.data[4]) << 8) |
    static_cast<uint32_t>(frame.data[5]);
  return static_cast<int32_t>(raw);
}

float Erpm_To_Linear_Speed(const int32_t erpm)
{
  const float wheel_rpm =
    static_cast<float>(erpm) / static_cast<float>(Motor_Pole_Pair * Motor_Gear_Ratio);
  return wheel_rpm * (PI * Wheel_Diameter) / 60.0f;
}

// 1 m/s 对应的电机 ERPM：60/(πD)·齿比·极对数 ≈ 8553。
float Erpm_Per_Mps()
{
  return (60.0f / (PI * Wheel_Diameter)) *
         static_cast<float>(Motor_Gear_Ratio * Motor_Pole_Pair);
}

// 反馈帧时间戳（RCL_SYSTEM_TIME）超过 pid_feedback_stale_ms 或从未收到 → 视为失效。
bool Feedback_Stale(const std::atomic<int64_t> & stamp_ns, const int64_t now_ns)
{
  const int64_t stamp = stamp_ns.load(std::memory_order_relaxed);
  return stamp == 0 ||
         now_ns - stamp > static_cast<int64_t>(pid_feedback_stale_ms) * 1000000LL;
}

std::string Default_Control_Diagnostics_Path()
{
  const char * ros_log_dir = std::getenv("ROS_LOG_DIR");
  std::filesystem::path output_dir;
  if (ros_log_dir != nullptr && std::strlen(ros_log_dir) > 0) {
    output_dir = ros_log_dir;
  } else {
    const char * user_home = std::getenv("HOME");
    output_dir =
      (user_home != nullptr && std::strlen(user_home) > 0) ?
      std::filesystem::path(user_home) / ".ros" : std::filesystem::path("/tmp");
  }

  const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  return (output_dir / ("turn_on_robot_control_" + std::to_string(now_ms) + ".csv")).string();
}

bool Open_Control_Diagnostics(const std::string & configured_path)
{
  if (!control_diagnostics_enabled) {
    return true;
  }

  const std::filesystem::path output_path =
    configured_path.empty() ? Default_Control_Diagnostics_Path() : configured_path;
  std::error_code error;
  if (!output_path.parent_path().empty()) {
    std::filesystem::create_directories(output_path.parent_path(), error);
    if (error) {
      RCLCPP_ERROR(
        rclcpp::get_logger("turn_on_robot"), "创建控制诊断目录失败: %s",
        error.message().c_str());
      return false;
    }
  }

  control_diagnostics_file.open(output_path, std::ios::out | std::ios::trunc);
  if (!control_diagnostics_file.is_open()) {
    RCLCPP_ERROR(
      rclcpp::get_logger("turn_on_robot"), "无法创建控制诊断日志: %s",
      output_path.string().c_str());
    return false;
  }
  control_diagnostics_file <<
    "sequence,ros_time_sec,cmd_linear_x,cmd_angular_z,"
    "target_left_duty,target_right_duty,smoothed_left_duty,smoothed_right_duty,"
    "actual_left_erpm,actual_right_erpm,actual_left_mps,actual_right_mps,"
    "actual_vx,actual_wz,left_feedback_age_sec,right_feedback_age_sec,"
    "duty_gain,turn_scale,"
    "pid_active,sp_left_erpm,sp_right_erpm,fb_used_left,fb_used_right,"
    "ff_left,ff_right,p_left,p_right,i_left,i_right,"
    "u_des_left,u_des_right,u_left,u_right,fb_stale_left,fb_stale_right\n";
  control_diagnostics_file.flush();
  RCLCPP_INFO(
    rclcpp::get_logger("turn_on_robot"), "控制诊断日志: %s",
    output_path.string().c_str());
  return true;
}

struct PidDebug
{
  float sp_l = 0.0f, sp_r = 0.0f;
  float fb_l = 0.0f, fb_r = 0.0f;
  float ff_l = 0.0f, ff_r = 0.0f;
  float p_l = 0.0f, p_r = 0.0f;
  float i_l = 0.0f, i_r = 0.0f;
  float u_des_l = 0.0f, u_des_r = 0.0f;
  float u_l = 0.0f, u_r = 0.0f;
  bool stale_l = false, stale_r = false;
};

// 两个入口共用同一行格式：非闭环路径传 pid=nullptr，闭环路径传每拍的控制量。
// 闭环时 target/smoothed 两列分别记录限幅前/后的输出（u_des / u），plot 时更直观。
void Write_Control_Row(
  const float cmd_linear_x, const float cmd_angular_z,
  const float target_left, const float target_right,
  const float smoothed_left, const float smoothed_right,
  const PidDebug * pid)
{
  if (!control_diagnostics_enabled || !control_diagnostics_file.is_open()) {
    return;
  }

  const int32_t left_erpm_feedback = latest_left_erpm.load(std::memory_order_relaxed);
  const int32_t right_erpm_feedback = latest_right_erpm.load(std::memory_order_relaxed);
  const float left_mps = Erpm_To_Linear_Speed(left_erpm_feedback);
  const float right_mps = Erpm_To_Linear_Speed(right_erpm_feedback);
  const float actual_vx = (left_mps + right_mps) / 2.0f;
  const float actual_wz = (left_mps - right_mps) / wheel_distance;
  const int64_t ros_time_ns = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds();
  const double ros_time_sec = static_cast<double>(ros_time_ns) * 1.0e-9;
  const int64_t left_stamp_ns = latest_left_erpm_stamp_ns.load(std::memory_order_relaxed);
  const int64_t right_stamp_ns = latest_right_erpm_stamp_ns.load(std::memory_order_relaxed);
  const double left_feedback_age_sec = left_stamp_ns > 0 ?
    static_cast<double>(ros_time_ns - left_stamp_ns) * 1.0e-9 : -1.0;
  const double right_feedback_age_sec = right_stamp_ns > 0 ?
    static_cast<double>(ros_time_ns - right_stamp_ns) * 1.0e-9 : -1.0;

  std::lock_guard<std::mutex> lock(control_diagnostics_mutex);
  control_diagnostics_file << std::fixed << std::setprecision(9)
                           << control_diagnostics_sequence++ << ',' << ros_time_sec << ','
                           << cmd_linear_x << ',' << cmd_angular_z << ','
                           << target_left << ',' << target_right << ','
                           << smoothed_left << ',' << smoothed_right << ','
                           << left_erpm_feedback << ',' << right_erpm_feedback << ','
                           << left_mps << ',' << right_mps << ','
                           << actual_vx << ',' << actual_wz << ','
                           << left_feedback_age_sec << ',' << right_feedback_age_sec << ','
                           << DUTY_GAIN << ',' << turn_scale << ','
                           << (pid != nullptr ? 1 : 0) << ',';
  if (pid != nullptr) {
    control_diagnostics_file
      << pid->sp_l << ',' << pid->sp_r << ','
      << pid->fb_l << ',' << pid->fb_r << ','
      << pid->ff_l << ',' << pid->ff_r << ','
      << pid->p_l << ',' << pid->p_r << ','
      << pid->i_l << ',' << pid->i_r << ','
      << pid->u_des_l << ',' << pid->u_des_r << ','
      << pid->u_l << ',' << pid->u_r << ','
      << (pid->stale_l ? 1 : 0) << ',' << (pid->stale_r ? 1 : 0) << '\n';
  } else {
    control_diagnostics_file
      << 0 << ',' << 0 << ',' << 0 << ',' << 0 << ',' << 0 << ',' << 0 << ','
      << 0 << ',' << 0 << ',' << 0 << ',' << 0 << ',' << 0 << ',' << 0 << ','
      << 0 << ',' << 0 << ',' << 0 << ',' << 0 << '\n';
  }
  if (control_diagnostics_flush_each_row) {
    control_diagnostics_file.flush();
  }
}

void Write_Control_Diagnostics(
  const geometry_msgs::msg::Twist & command,
  const float target_left_duty, const float target_right_duty)
{
  Write_Control_Row(
    command.linear.x, command.angular.z, target_left_duty, target_right_duty,
    current_left_duty.load(std::memory_order_relaxed),
    current_right_duty.load(std::memory_order_relaxed), nullptr);
}

void Write_Pid_Diagnostics(const PidDebug & pid)
{
  Write_Control_Row(
    last_cmd_linear_x.load(std::memory_order_relaxed),
    last_cmd_angular_z.load(std::memory_order_relaxed),
    pid.u_des_l, pid.u_des_r, pid.u_l, pid.u_r, &pid);
}

// 校验函数（已删除无用参数）
unsigned char Check_Sum(unsigned char Count_Number, unsigned char* tx_data)
{
  unsigned char check_sum = 0;
  for (unsigned char k = 0; k < Count_Number; k++)
  {
    check_sum ^= tx_data[k];
  }
  return check_sum;
}

// 打开串口（原生Linux）
int open_serial(const char* port, int baudrate)
{
  int fd = open(port, O_RDWR | O_NOCTTY | O_NDELAY);
  if (fd < 0) return -1;

  struct termios options;
  tcgetattr(fd, &options);

  switch(baudrate)
  {
    case 9600:   cfsetispeed(&options, B9600);   break;
    case 19200:  cfsetispeed(&options, B19200);  break;
    case 115200: cfsetispeed(&options, B115200); break;
    default:     cfsetispeed(&options, B115200); break;
  }

  options.c_cflag |= CLOCAL | CREAD;
  options.c_cflag &= ~CSIZE;
  options.c_cflag |= CS8;
  options.c_cflag &= ~PARENB;
  options.c_cflag &= ~CSTOPB;
  options.c_oflag &= ~OPOST;
  options.c_lflag &= ~(ICANON | ECHO | ECHONL | ISIG);

  tcsetattr(fd, TCSANOW, &options);
  return fd;
}

// 打开 CAN
int open_can(const char* can_interface)
{
    int sock = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock < 0) return -1;

    struct ifreq ifr;
    strcpy(ifr.ifr_name, can_interface);
    ioctl(sock, SIOCGIFINDEX, &ifr);

    struct sockaddr_can addr;
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(sock, (struct sockaddr*)&addr, sizeof(addr)) < 0)
    {
        close(sock);
        return -1;
    }

    // 加大发送缓冲。CAN 裸 socket 的 skb 要等 TX 完成才归还，can0 的 tx_queue_len
    // 又只有 10，50Hz×2 帧的节奏下容易顶到 ENOBUFS 丢帧（实测 ~20%）。
    // 调大缓冲能吸收突发；注意这只缓解背压，不解决总线本身慢的问题。
    int sndbuf = 1 << 20;  // 1MB
    setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

    return sock;
}


// 串口发送
//void serial_send(int fd, unsigned char* data, int len)
//{
//  if (fd < 0) return;
//  write(fd, data, len);
  //tcdrain(fd);
//}

// 串口读1字节
int serial_read(int fd, unsigned char* ch)
{
  if (fd < 0) return 0;
  return read(fd, ch, 1);
}

// ── CAN 发送全局节流 ────────────────────────────────────────────────────────
// 实机结论（2026-10-17，干净驱动、全零占空比单帧复现）：
//   4 帧（心跳 004/005 + 占空比 004/005）挤在 ~2ms 内时，最后一帧首次收不到 ACK
//   → TEC +8（自动重发才成功）；继续挤会冲到 error-warning / bus-off。
//   同样的 4 帧拉开后：间距 1ms 全绿，0.5ms 必崩。
// 触发场景就是心跳定时器与占空比定时器撞在一起：两个回调各发两帧。
// 所以在发送入口统一限速，任意两帧至少 2ms（对 1ms 阈值留 2 倍余量）。
// 代价：一次 4 帧突发最多占用执行器 ~6ms。
// 现在心跳相位比占空比 tick 后移半个周期，正常情况下每个回调只有 2 帧
// （最多一次 2ms 等待）；即使万一撞在一起，最多也是 ~6ms，100ms 周期内余量充足。
constexpr int64_t kCanTxMinGapNs = 2'000'000;
std::mutex can_tx_gate_mutex;
int64_t    can_tx_last_send_ns = 0;

// ── 临时诊断：记录前 200 帧「发送侧」相邻间隔 ─────────────────────────────
// candump 的时间戳是驱动 TX 完成时才产生回显的，一旦某帧重发，回显会被压缩，
// 不能用来判断 send() 的真实节奏。这里直接在 send 入口记录 steady_clock。
std::atomic<int> can_tx_trace_seq{0};
std::atomic<int> can_tx_trace_limit{0};   // ROS 参数 can_tx_trace_frames，默认关闭

// 指定CAN ID发送
void can_send_by_id(int fd, uint32_t can_id, uint8_t* data, uint8_t len)
{
    if (fd < 0) return;

    // 全局限速：见 kCanTxMinGapNs 注释。sleep 极短且有界（≤2ms）。
    // 持锁睡眠即完成串行化，两个定时器回调谁先跑都不会再挤出 <2ms 的连发。
    {
        std::lock_guard<std::mutex> gate(can_tx_gate_mutex);
        const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        if (can_tx_last_send_ns != 0) {
            const int64_t wait_ns = kCanTxMinGapNs - (now_ns - can_tx_last_send_ns);
            if (wait_ns > 0) {
                std::this_thread::sleep_for(std::chrono::nanoseconds(wait_ns));
            }
        }
        const int64_t after_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        const int64_t real_gap_ns =
            (can_tx_last_send_ns != 0) ? (after_ns - can_tx_last_send_ns) : -1;
        can_tx_last_send_ns = after_ns;

        const int trace_seq = can_tx_trace_seq.fetch_add(1);
        if (trace_seq < can_tx_trace_limit.load(std::memory_order_relaxed)) {
            RCLCPP_INFO(
                rclcpp::get_logger("txtrace"),
                "TXTRACE #%d id=0x%03X d0=0x%02X gap=%.3fms",
                trace_seq, can_id, data[0], static_cast<double>(real_gap_ns) / 1e6);
        }
    }

    struct can_frame frame;
    frame.can_id = can_id;
    frame.can_dlc = len;
    memcpy(frame.data, data, len);

    // MSG_DONTWAIT：发送缓冲满时立刻返回 EAGAIN，而不是阻塞。
    // socket 本身是阻塞的（接收线程靠阻塞 read 挂起），一旦 mttcan 的 TX 完成
    // 中断出问题、缓冲排不空，阻塞写的调用方就是 ROS executor 线程 —— 整个节点
    // （odom、cmd_vel、心跳）会被一起挂死。这里只让「发送」非阻塞，接收路径不动。
    const ssize_t ret = send(fd, &frame, sizeof(struct can_frame), MSG_DONTWAIT);
    if (ret == (ssize_t)sizeof(struct can_frame)) {
        can_tx_ok_count.fetch_add(1, std::memory_order_relaxed);
        return;
    }

    can_tx_fail_count.fetch_add(1, std::memory_order_relaxed);
    const int send_errno = errno;
    const int64_t now_ns = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds();
    int64_t last_warn_ns = can_tx_last_warn_ns.load(std::memory_order_relaxed);
    // 发送频率最高 100Hz，失败时不能每帧打一行日志，限频到 5 秒 1 条。
    if (now_ns - last_warn_ns > 5000000000LL &&
        can_tx_last_warn_ns.compare_exchange_strong(last_warn_ns, now_ns)) {
        RCLCPP_WARN(
            rclcpp::get_logger("turn_on_robot"),
            "CAN 发送丢弃 id=0x%03X errno=%d(%s)；累计成功=%lu 丢弃=%lu。"
            "ENOBUFS(105) 是发送缓冲背压（总线完成得慢），帧一般仍在流动，"
            "只有 tx_packets 完全不动才是驱动卡死",
            can_id, send_errno, strerror(send_errno),
            (unsigned long)can_tx_ok_count.load(std::memory_order_relaxed),
            (unsigned long)can_tx_fail_count.load(std::memory_order_relaxed));
    }
}

// 读 /sys/class/net/<if>/statistics/tx_packets —— 真正上了总线的帧数。
// 驱动 tx_packets 只在「帧发出去且取回 echo」时才累加，所以它不涨就意味着
// 一帧都没真正发上总线。
uint64_t Read_Tx_Packets()
{
    std::ifstream f(std::string("/sys/class/net/") + can_interface_name + "/statistics/tx_packets");
    uint64_t v = 0;
    if (f.is_open()) {
        f >> v;
    }
    return v;
}

// 驱动 unbind/bind 之后，can0 被注销又重建，旧 socket 的绑定随 NETDEV_UNREGISTER
// 被清掉（ifindex 归零），于是 send() 全失败。重新取 ifindex 再 bind 一次即可恢复，
// 不必关掉 socket —— 接收线程正阻塞在这个 fd 的 read() 上，close 会让它永远醒不来。
bool rebind_can(int fd, const char* ifname)
{
    if (fd < 0) return false;

    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    std::strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        return false;
    }

    struct sockaddr_can addr;
    memset(&addr, 0, sizeof(addr));
    addr.can_family  = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    return bind(fd, (struct sockaddr*)&addr, sizeof(addr)) == 0;
}

// CAN TX 看门狗：每个 can_watchdog_period_ms 评估一次，判定标准取二者之一
//   a) 本窗口我们成功递了 >= min_frames 帧，但总线 tx_packets 一帧没涨
//   b) 本窗口 send() 自己失败了 >= min_frames 次（socket 缓冲排不空）
// 命中即报错；can_auto_recover 打开且未超冷却/次数上限时自动 unbind/bind + 重新绑定。
void Can_Tx_Watchdog_Tick()
{
    static int64_t  next_check_ns    = 0;
    static uint64_t last_ok = 0, last_fail = 0, last_tx = 0;
    static bool     primed           = false;
    static bool     was_stuck        = false;
    static int      stuck_streak     = 0;
    static int      recover_attempts = 0;
    static int64_t  cooldown_until_ns = 0;

    if (!can_watchdog_enabled) return;

    const int64_t now_ns = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds();
    if (now_ns < next_check_ns) return;
    next_check_ns = now_ns + (int64_t)can_watchdog_period_ms * 1000000LL;

    const uint64_t ok   = can_tx_ok_count.load(std::memory_order_relaxed);
    const uint64_t fail = can_tx_fail_count.load(std::memory_order_relaxed);
    const uint64_t tx   = Read_Tx_Packets();

    if (!primed) {  // 第一次只记基线
        last_ok = ok; last_fail = fail; last_tx = tx; primed = true;
        return;
    }

    const uint64_t ok_d   = ok - last_ok;
    const uint64_t fail_d = fail - last_fail;
    const uint64_t tx_d   = tx - last_tx;
    last_ok = ok; last_fail = fail; last_tx = tx;

    const uint64_t min_frames = (uint64_t)std::max(1, can_watchdog_min_frames);

    // 判据只看「总线上到底有没有帧出去」：本窗口我们往内核递了（成功+失败）足够多帧，
    // 但 tx_packets 一帧都没涨 —— 这才是 TX 通路真的断了。
    //
    // 绝不能拿 send() 失败数当判据：总线/缓冲有背压时 ENOBUFS(105) 很常见，
    // 此时帧照常在流动。实测反例：send()成功=112 失败=28，tx_packets 仍涨 84，
    // 车开得好好的 —— 拿失败数判定会一直误报。
    const bool window_stuck = (ok_d + fail_d) >= min_frames && tx_d == 0;

    // 连续 can_watchdog_consecutive 个窗口都成立才认定，避开瞬时抖动
    if (window_stuck) {
        stuck_streak++;
    } else {
        stuck_streak = 0;
    }
    const bool stuck = stuck_streak >= std::max(1, can_watchdog_consecutive);

    if (!stuck) {
        if (was_stuck) {
            RCLCPP_INFO(
                rclcpp::get_logger("turn_on_robot"),
                "CAN TX 已恢复正常（本窗口 递帧=%lu 总线=%lu）",
                (unsigned long)ok_d, (unsigned long)tx_d);
            was_stuck = false;
            recover_attempts = 0;
        }
        return;
    }

    was_stuck = true;
    RCLCPP_ERROR(
        rclcpp::get_logger("turn_on_robot"),
        "CAN TX 卡死：连续 %d 个 %dms 窗口内共递帧 %lu（成功 %lu/失败 %lu），"
        "总线 tx_packets 一帧都没涨（RX 正常却发不出去，典型 mttcan echo_skb bug）",
        stuck_streak, can_watchdog_period_ms,
        (unsigned long)(ok_d + fail_d), (unsigned long)ok_d, (unsigned long)fail_d);

    if (!can_auto_recover) {
        RCLCPP_ERROR(
            rclcpp::get_logger("turn_on_robot"),
            "can_auto_recover=false，仅告警。手动恢复：%s", can_recover_cmd.c_str());
        return;
    }
    if (now_ns < cooldown_until_ns) return;
    if (recover_attempts >= can_recover_max_attempts) {
        RCLCPP_ERROR(
            rclcpp::get_logger("turn_on_robot"),
            "自动恢复已连续失败 %d 次，停止尝试，请手动执行：%s",
            recover_attempts, can_recover_cmd.c_str());
        return;
    }

    recover_attempts++;
    cooldown_until_ns = now_ns + (int64_t)can_recover_cooldown_ms * 1000000LL;

    RCLCPP_WARN(
        rclcpp::get_logger("turn_on_robot"),
        "尝试自动恢复（第 %d/%d 次）：%s",
        recover_attempts, can_recover_max_attempts, can_recover_cmd.c_str());

    // 同步执行：这几秒里 executor 被占住、不再发 odom，但车本来就已经不可控了，
    // 换来的是恢复过程与发送线程之间没有竞态。
    const int rc = std::system(can_recover_cmd.c_str());
    if (rc != 0) {
        RCLCPP_ERROR(
            rclcpp::get_logger("turn_on_robot"),
            "自动恢复脚本返回 %d（未装 sudoers 会返回非 0），需手动 unbind/bind", rc);
        return;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if (!rebind_can(can_fd, can_interface_name.c_str())) {
        RCLCPP_ERROR(
            rclcpp::get_logger("turn_on_robot"),
            "can0 已重建但 socket 重新 bind 失败，RECOVER 未完成");
        return;
    }

    // 强制回零并保持一段时间：接口刚回来时不要让残留的目标占空比把车直接弹出去。
    target_left_duty.store(0.0f, std::memory_order_relaxed);
    target_right_duty.store(0.0f, std::memory_order_relaxed);
    current_left_duty.store(0.0f, std::memory_order_relaxed);
    current_right_duty.store(0.0f, std::memory_order_relaxed);
    can_recover_hold_until_ns.store(
        rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds() +
            (int64_t)can_recover_hold_ms * 1000000LL,
        std::memory_order_relaxed);

    RCLCPP_WARN(
        rclcpp::get_logger("turn_on_robot"),
        "CAN 已恢复并重新绑定；强制零占空比 %d ms", can_recover_hold_ms);

    // 下一窗口重新评估；真恢复成功会在上面 !stuck 分支把 recover_attempts 清零。
    primed = false;
}

// 【新增】cmd_vel 差速速度 → 左右目标电流
void Cmd_Vel_To_Current(float *target_left_cur, float *target_right_cur, const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
    float vx = twist_aux->linear.x;
    float wz = twist_aux->angular.z;

    // 差速轮运动学模型
    float left_vel  = vx + (wz * wheel_distance / 2.0f);
    float right_vel = vx - (wz * wheel_distance / 2.0f);

    // 【可调】速度转电流增益，控制整车动力大小
    const float GAIN = 300.0f;

    *target_left_cur  = left_vel  * GAIN;
    *target_right_cur = right_vel * GAIN;

    // 电流限幅
    *target_left_cur = std::clamp(*target_left_cur, MIN_CURRENT, MAX_CURRENT);
    *target_right_cur = std::clamp(*target_right_cur, MIN_CURRENT, MAX_CURRENT);
}


void Cmd_Vel_To_vx_and_wz(float *left_erpm, float *right_erpm, const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
  short transition;

  transition = twist_aux->linear.x * 1000;
  vx = (int16_t)transition;
  vx = (vx < -1000)?-1000 : vx;
  vx = (vx > 1000)?1000 : vx;

  transition = twist_aux->angular.z * 1000;
  wz = (int16_t)transition;
  wz = (wz < -1000)?-1000 : wz;
  wz = (wz > 1000)?1000 : wz;
  
  vx = (float)vx * 0.001f;
  wz = (float)wz * 0.001f;

  float left_vel = vx + (wz * wheel_distance / 2.0f);
	float right_vel = vx - (wz * wheel_distance / 2.0f);
	
	float left_rpm = (left_vel * 60.0f) / ( PI * Wheel_Diameter);
	float right_rpm = (right_vel * 60.0f) / ( PI * Wheel_Diameter);
	
	float l_erpm = left_rpm * Motor_Gear_Ratio * Motor_Pole_Pair;
	float r_erpm = right_rpm * Motor_Gear_Ratio * Motor_Pole_Pair;
	
	l_erpm = (l_erpm < -5000) ? -5000 : l_erpm;
	l_erpm = (l_erpm > 5000) ? 5000 : l_erpm;
	r_erpm = (r_erpm < -5000) ? -5000 : r_erpm;
	r_erpm = (r_erpm > 5000) ? 5000 : r_erpm;
	
	*left_erpm = l_erpm;
	*right_erpm = r_erpm;
}

// cmd_vel 转 占空比（PWM 0x03 模式）
// 与下面「vx/wz 版」是同一份逻辑：手控和导航原地转共用，保证两条路逐位一致。
void Cmd_Vel_To_Duty(
    float vx, float wz, float *target_left_duty, float *target_right_duty)
{
    // 差速模型
    //float left_vel  = vx + (wz * wheel_distance / 2.0f);
    //float right_vel = vx - (wz * wheel_distance / 2.0f);

    float delta = (wz * wheel_distance / 2.0f) * turn_scale;
    float left_vel  = vx + delta;
    float right_vel = (vx - delta) * right_wheel_gain;
    // 速度 → 占空比增益（调这个改变动力）
    *target_left_duty  = left_vel  * DUTY_GAIN;
    *target_right_duty = right_vel * DUTY_GAIN;

    // 右轮倒车死区补偿：只在倒车方向施加，偏移随速度线性衰减到 gate 处归零。
    if (*target_right_duty < 0.0f) {
      const float mag = -*target_right_duty;
      const float scale = std::clamp(1.0f - mag / deadzone_gate_duty, 0.0f, 1.0f);
      const float offset = right_deadzone_rev * scale;
      if (mag > offset) {
        *target_right_duty += offset;
      } else {
        *target_right_duty = 0.0f;
      }
    }

    // 纯旋转起步死区补偿：占空比低于静摩擦死区时轮子不动，把原地转的每轮
    // 至少抬到 rotate_breakaway_duty（方向随 wz），一次冲过死区；带线速度的
    // 弧线转弯（|vx| 不小）不在此列，避免影响正常前进/后退转弯。
    if (std::fabs(wz) > 0.02f && std::fabs(vx) < 0.01f) {
      const float dir = (wz >= 0.0f) ? 1.0f : -1.0f;
      if (std::fabs(*target_left_duty) < rotate_breakaway_duty) {
        *target_left_duty = dir * rotate_breakaway_duty;
      }
      if (std::fabs(*target_right_duty) < rotate_breakaway_duty) {
        *target_right_duty = -dir * rotate_breakaway_duty;
      }
    }

    // 限幅
    *target_left_duty  = std::clamp(*target_left_duty, MIN_DUTY, MAX_DUTY);
    *target_right_duty = std::clamp(*target_right_duty, MIN_DUTY, MAX_DUTY);
}

// cmd_vel → 左右轮目标 ERPM（轮速闭环的设定值）。
// 只做运动学分轮 + turn_scale，不施加 right_wheel_gain / 倒车死区这些执行侧补偿——
// 那些固定补偿正是闭环要取代的东西，叠加会过冲。
void Cmd_Vel_To_Pid_Setpoint(
  const geometry_msgs::msg::Twist & twist, float * left_erpm, float * right_erpm)
{
  const float delta = (twist.angular.z * wheel_distance / 2.0f) * turn_scale;
  const float left_vel = twist.linear.x + delta;
  const float right_vel = twist.linear.x - delta;
  const float k = Erpm_Per_Mps();
  *left_erpm = std::clamp(left_vel * k, -pid_sp_max_erpm, pid_sp_max_erpm);
  *right_erpm = std::clamp(right_vel * k, -pid_sp_max_erpm, pid_sp_max_erpm);
}

// 速度回调(平滑过渡10帧)
void Cmd_Vel_Callback_erpm(const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
    // 1. 计算【目标速度】（你原来的逻辑不变）
    float target_left_erpm, target_right_erpm;
    Cmd_Vel_To_vx_and_wz(&target_left_erpm, &target_right_erpm, twist_aux);

    // ===================== 核心：平滑过渡 10 帧 =====================
    // 每帧步进值
    float step_left  = (target_left_erpm  - current_left_erpm)  / STEP_COUNT;
    float step_right = (target_right_erpm - current_right_erpm) / STEP_COUNT;

    // 更新当前速度（每次只走一步）
    current_left_erpm  += step_left;
    current_right_erpm += step_right;
    // ===============================================================

    // 2. 把【平滑后的当前速度】转成手册要求的 int32 大端 DATA[1..4] 发送
    //    手册示例：4000erpm = 02 00 00 0F A0
    const int32_t speed1 = (int32_t)current_left_erpm;
    const int32_t speed2 = (int32_t)current_right_erpm;

    Send_Data_Motor1.tx[0] = control_mode_wheelspeed;
    Send_Data_Motor1.tx[1] = (speed1 >> 24) & 0xff;
    Send_Data_Motor1.tx[2] = (speed1 >> 16) & 0xff;
    Send_Data_Motor1.tx[3] = (speed1 >> 8) & 0xff;
    Send_Data_Motor1.tx[4] = speed1 & 0xff;
    Send_Data_Motor1.tx[5] = 0x00;
    Send_Data_Motor1.tx[6] = 0x00;
    Send_Data_Motor1.tx[7] = 0x00;

    Send_Data_Motor2.tx[0] = control_mode_wheelspeed;
    Send_Data_Motor2.tx[1] = (speed2 >> 24) & 0xff;
    Send_Data_Motor2.tx[2] = (speed2 >> 16) & 0xff;
    Send_Data_Motor2.tx[3] = (speed2 >> 8) & 0xff;
    Send_Data_Motor2.tx[4] = speed2 & 0xff;
    Send_Data_Motor2.tx[5] = 0x00;
    Send_Data_Motor2.tx[6] = 0x00;
    Send_Data_Motor2.tx[7] = 0x00;

    // 发送CAN
    can_send_by_id(can_fd, CAN_ID_MOTOR1, Send_Data_Motor1.tx, 8);
    can_send_by_id(can_fd, CAN_ID_MOTOR2, Send_Data_Motor2.tx, 8);

    // 高频控制日志会刷屏，调试速度模式时再临时打开。
    // RCLCPP_INFO(rclcpp::get_logger("can"), 
    //     "平滑发送: L=%.1f → %.1f, R=%.1f → %.1f", 
    //     current_left_erpm, target_left_erpm, 
    //     current_right_erpm, target_right_erpm);
}

// 【整体重写】电流控制 + 10帧平滑回调
void Cmd_Vel_Callback_current(const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
    // 【修改1】获取左右目标电流（替代原目标ERPM）
    float target_left_cur, target_right_cur;
    Cmd_Vel_To_Current(&target_left_cur, &target_right_cur, twist_aux);

    // 【修改2】电流平滑过渡（10帧步进，逻辑同原转速平滑）
    float step_left  = (target_left_cur  - current_left_current)  / STEP_COUNT;
    float step_right = (target_right_cur - current_right_current) / STEP_COUNT;

    current_left_current  += step_left;
    current_right_current += step_right;

    // 【新增】二次限幅，防止超流
    current_left_current  = std::clamp(current_left_current,  MIN_CURRENT, MAX_CURRENT);
    current_right_current = std::clamp(current_right_current, MIN_CURRENT, MAX_CURRENT);

    // 【修改3】float电流 → 16位整型（CAN传输格式不变）
    int16_t left_i16  = (int16_t)current_left_current;
    int16_t right_i16 = (int16_t)current_right_current;

    // ===================== 【关键修改4】控制指令码 0x02 → 0x01（电流模式） =====================
    Send_Data_Motor1.tx[0] = 0x01;  // 原:0x02 转速控制 | 现:0x01 电流控制
    Send_Data_Motor1.tx[1] = (left_i16 >> 8) & 0xFF;
    Send_Data_Motor1.tx[2] = left_i16 & 0xFF;
    Send_Data_Motor1.tx[3] = 0x00;
    Send_Data_Motor1.tx[4] = 0x00;
    Send_Data_Motor1.tx[5] = 0x00;
    Send_Data_Motor1.tx[6] = 0x00;
    Send_Data_Motor1.tx[7] = 0x00;

    Send_Data_Motor2.tx[0] = 0x01;  // 原:0x02 转速控制 | 现:0x01 电流控制
    Send_Data_Motor2.tx[1] = (right_i16 >> 8) & 0xFF;
    Send_Data_Motor2.tx[2] = right_i16 & 0xFF;
    Send_Data_Motor2.tx[3] = 0x00;
    Send_Data_Motor2.tx[4] = 0x00;
    Send_Data_Motor2.tx[5] = 0x00;
    Send_Data_Motor2.tx[6] = 0x00;
    Send_Data_Motor2.tx[7] = 0x00;
    // ========================================================================================

    // CAN发送逻辑 完全保留不变
    can_send_by_id(can_fd, CAN_ID_MOTOR1, Send_Data_Motor1.tx, 8);
    can_send_by_id(can_fd, CAN_ID_MOTOR2, Send_Data_Motor2.tx, 8);

    // 高频控制日志会刷屏，调试电流模式时再临时打开。
    // RCLCPP_INFO(rclcpp::get_logger("can"), "电流: L=%.0f R=%.0f", current_left_current, current_right_current);
}

// 占空比(PWM)模式 0x03 控制回调
// 统一控制入口：按 g_control_mode 把 cmd_vel 转成目标值（duty/erpm/current）写进原子变量
// + 更新断流时间戳 + 记诊断。真正往底盘发 CAN 由 Duty_Send_Timer_Callback 按固定周期做。
void Cmd_Vel_Callback(const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
    const int mode = g_control_mode.load(std::memory_order_relaxed);
    // 手控（不在导航跟踪）默认走原开环占空比：键盘遥控要的是原来的手感和
    // 输出低通，不需要轮速闭环；只有 /path_tracking/active=true 才启用 PI。
    const bool manual = !path_tracking_active.load(std::memory_order_relaxed);
    const bool closed_loop = (mode == 0 && pid_enable && !(manual && manual_open_loop));

    last_cmd_linear_x.store(twist_aux->linear.x, std::memory_order_relaxed);
    last_cmd_angular_z.store(twist_aux->angular.z, std::memory_order_relaxed);

    if (closed_loop) {
        // 只写目标轮速，闭环和 CAN 发送都在 10Hz 定时器里做。
        float sp_left = 0.0f, sp_right = 0.0f;
        Cmd_Vel_To_Pid_Setpoint(*twist_aux, &sp_left, &sp_right);
        pid_target_left_erpm.store(sp_left, std::memory_order_relaxed);
        pid_target_right_erpm.store(sp_right, std::memory_order_relaxed);
    } else {
        float target_left, target_right;
        if (mode == 1) {
            Cmd_Vel_To_vx_and_wz(&target_left, &target_right, twist_aux);   // 转速 erpm
        } else if (mode == 2) {
            Cmd_Vel_To_Current(&target_left, &target_right, twist_aux);     // 电流
        } else {
            Cmd_Vel_To_Duty(twist_aux->linear.x, twist_aux->angular.z,
                            &target_left, &target_right);                   // 占空比（默认）
        }

        target_left_duty.store(target_left, std::memory_order_relaxed);
        target_right_duty.store(target_right, std::memory_order_relaxed);

        // 闭环模式由发送定时器按拍记录（带 PID 各分量），这里不重复写。
        Write_Control_Diagnostics(*twist_aux, target_left, target_right);
    }

    last_cmd_vel_stamp_ns.store(
        rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds(),
        std::memory_order_relaxed);
}

// 单轮轮速闭环一拍：设定值低通 → 前馈 + P + I（+ 起步助力）→ 限幅 + 斜率限制。
// 返回值是本拍要发给底盘的 duty，状态写回 st。
// 前馈负责稳态（ff 斜率），P 负责跟随，I 只修残差，起步助力只在静摩擦段投入——
// 所以 I 可以取很慢（τ_i≈1s 量级），不会和 10Hz 的发送节奏打架。
float Wheel_Pid_Tick(
  WheelPidState & st, const WheelPidParams & prm,
  const float sp_target, const float fb_scaled, const bool fb_stale,
  const bool cmd_zero, const bool pure_rotate, const bool smooth_sp,
  const float ff_floor, const float dt_s)
{
    // 设定值平滑：沿用旧版 τ（duty_smooth_divisor × 20ms），手感与原来一致。
    // 关键区别：低通放在设定值上，不再放在输出上，闭环里不会多出 0.6s 的滞后。
    // smooth_sp=false（手控 / 导航原地转）时设定值直接跳到目标，不再有 0.6s 滞后；
    // 输出仍有 pid_slew_per_s 限幅，底盘内部也有自己的平滑，不会变成阶跃电流。
    const double tau_s = std::max(
        0.01, static_cast<double>(duty_smooth_divisor.load(std::memory_order_relaxed)) * 0.02);
    const float alpha = 1.0f - static_cast<float>(std::exp(-dt_s / tau_s));
    const float sp_prev = st.sp;
    if (smooth_sp) {
        st.sp += (sp_target - st.sp) * alpha;
    } else {
        st.sp = sp_target;
    }

    // 设定值过零（前进↔后退）清积分与起步助力，避免换向时积分踹一脚。
    // 原地转 ↔ 直行的切换不需要额外清：方向真的反了的那只轮子会在这里过零，
    // 方向没变的那只轮子应该保留它学到的偏置（否则每次切换都要重新积分）。
    if (sp_prev * st.sp < 0.0f) {
        st.integral = 0.0f;
        st.assist = 0.0f;
    }

    st.fb = fb_scaled;
    st.stale = fb_stale;

    // 命令已撤销（断流/无发布）且设定值已经落到底 → 彻底停机。
    if (cmd_zero && std::fabs(st.sp) < pid_stop_erpm) {
        st.sp = 0.0f;
        st.integral = 0.0f;
        st.assist = 0.0f;
        st.ff = st.p = st.u_des = st.u = 0.0f;
        return 0.0f;
    }

    // 命令撤销/反馈失效时让积分按同一 τ 自然衰减：避免残留偏置在减速段继续推车。
    if (cmd_zero || fb_stale) {
        st.integral *= (1.0f - alpha);
    }

    const float e = st.sp - fb_scaled;
    const float mag_sp = std::fabs(st.sp);
    const float sp_sign = (st.sp >= 0.0f) ? 1.0f : -1.0f;
    float ff = 0.0f;
    if (mag_sp >= pid_stop_erpm) {
        float ff_mag = prm.dz + prm.ff * mag_sp;
        if (pure_rotate) {
            ff_mag += std::max(0.0f, rotate_ff_offset);
        }
        ff = sp_sign * ff_mag;
    }
    // 反馈失效时只保留前馈：CAN RX 断流时宁可退化成开环，也不让积分把输出推到满。
    const float p = fb_stale ? 0.0f : prm.kp * e;

    // 静摩擦起步助力：ff_floor 是「轮子还没转起来时想把输出抬到的 duty」，
    // 不是常驻前馈下限。常驻下限会在整个旋转过程多给一份 duty——ω=0.4 时
    // 下限 120 会把轮子推到 ~1.37k erpm；P 只有 0.06 拉不回来，只能等积分
    // 慢慢学，表现为起步窜一下、转得比命令快。
    // 分两段：
    //   1) |fb| < pid_breakaway_erpm：补足到 rotate_breakaway_duty，冲过静摩擦；
    //   2) 轮子已转起来但设定值还在爬坡：把输出撑在「目标稳态前馈」上
    //      （ff·|sp_target| + rotate_ff_offset）。设定值低通开启时 τ≈0.6s，前 1s
    //      里 ff 只有 30~60 duty，低于原地转维持转动所需的 ~70~85 duty；如果这时
    //      直接把助力撤光，轮子会减速掉回 80 erpm 以下，助力再投入 → 第一下卡顿。
    //      （原地转默认已不滤波，本段只在回退到全局低通时实际生效。）
    //      等设定值升到目标附近（5%/25 erpm）再释放，此时基准 ff 已≈该值，无台阶。
    float assist_target = 0.0f;
    if (ff_floor > 0.0f && !cmd_zero && !fb_stale &&
        mag_sp >= pid_stop_erpm && (fb_scaled * st.sp) >= 0.0f) {
        float floor_duty = 0.0f;
        if (std::fabs(fb_scaled) < pid_breakaway_erpm) {
            floor_duty = ff_floor;
        } else {
            const float close_band = std::max(25.0f, 0.05f * std::fabs(sp_target));
            if (std::fabs(sp_target - st.sp) >= close_band) {
                floor_duty = std::min(
                    ff_floor,
                    std::max(0.0f, prm.ff * std::fabs(sp_target) + rotate_ff_offset));
            }
        }
        if (floor_duty > 0.0f) {
            const float base = ff + p + st.integral;
            assist_target = std::clamp(floor_duty - sp_sign * base, 0.0f, floor_duty);
        }
    }
    if (assist_target > st.assist) {
        st.assist = std::min(assist_target, st.assist + pid_assist_rise_per_s * dt_s);
    } else {
        st.assist = std::max(assist_target, st.assist - pid_assist_fall_per_s * dt_s);
    }

    float u_des = std::clamp(
        ff + p + st.integral + sp_sign * st.assist, MIN_DUTY, MAX_DUTY);
    const float max_step = pid_slew_per_s * dt_s;
    const float u = std::clamp(u_des, st.u - max_step, st.u + max_step);

    // 条件积分，四条同时满足才累积：
    //   1) 设定值已经跟上命令、且轮速也跟到设定值附近（加速段不计分——否则
    //      不滤波时第一拍就有 800 erpm 误差，Ki=0.2 一拍 +16 duty 直接冲过头；
    //      滤 波时则避免坡顶还带着几十 duty 的积分退不下来）；
    //   2) 输出没有被限幅/斜率限制（或误差正在反向解饱和）；
    //   3) 有命令且反馈有效；
    //   4) 起步助力/撑坡没在抬高输出。
    const bool output_limited = std::fabs(u - u_des) > 1.0e-3f;
    const bool push_further = (u_des >= 0.0f) ? (e > 0.0f) : (e < 0.0f);
    const float settle_band = std::max(50.0f, 0.15f * std::fabs(sp_target));
    const bool sp_settled = std::fabs(sp_target - st.sp) < settle_band;
    // 轮速也要跟到设定值附近才积分。不滤波时 sp 第一拍就等于目标，
    // 只看 sp_settled 会让积分在加速段就把 800 erpm 的误差当成稳态误差，
    // 一拍 +16 duty 直接冲过头；加这一条后两种模式共用同一套门控。
    const bool fb_settled = std::fabs(st.sp - fb_scaled) < settle_band;
    // 助力/撑坡期间输出被人为抬高，误差不代表真实稳态偏差，冻结积分，
    // 免得它按「轮子比设定值快」往下学，释放助力时又变成掉速。
    const bool allow_integrate =
        !cmd_zero && !fb_stale && sp_settled && fb_settled && st.assist < 0.5f &&
        (!output_limited || !push_further);
    if (allow_integrate) {
        st.integral = std::clamp(
            st.integral + prm.ki * e * dt_s, -prm.i_clamp, prm.i_clamp);
    }

    st.ff = ff;
    st.p = p;
    st.u_des = u_des;
    st.u = u;
    return u;
}

// 占空比发送定时器：固定节奏发 CAN，与 cmd_vel 到达频率解耦。
// 闭环模式下这里同时完成设定值平滑、每轮 PI 和输出限幅；
// cmd_vel 断流超过 cmd_vel_timeout_ms 时目标强制归零。
void Duty_Send_Timer_Callback()
{
    const int mode = g_control_mode.load(std::memory_order_relaxed);

    // 安全看门狗：cmd_vel 断流超时 → 目标归零（底盘只在持续收到占空比帧时才动作）。
    const int64_t now_ns = rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds();
    const int64_t last_ns = last_cmd_vel_stamp_ns.load(std::memory_order_relaxed);
    const bool cmd_timed_out =
        last_ns > 0 &&
        now_ns - last_ns > static_cast<int64_t>(cmd_vel_timeout_ms) * 1000000LL;

    // CAN 自动恢复后的静默期：接口刚回来时不让残留目标把车直接弹出去。
    const bool recover_hold =
        now_ns < can_recover_hold_until_ns.load(std::memory_order_relaxed);

    // 一阶低通平滑：按真实流逝时间计算，改发送周期不会改变手感。
    // duty_smooth_divisor 沿用旧含义——按 20ms 名义 tick 折算，10 → τ≈0.2s。
    // （旧写法 cur += (target-cur)/divisor 是「每 tick 走 1/divisor」，
    //   周期从 20ms 改成 100ms 会让时间常数变成 5 倍，停车要二十多秒。）
    static int64_t last_smooth_ns = 0;
    const int64_t steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    double dt_s = (last_smooth_ns != 0)
        ? static_cast<double>(steady_ns - last_smooth_ns) / 1e9
        : static_cast<double>(duty_send_period_ms) / 1000.0;
    last_smooth_ns = steady_ns;
    dt_s = std::clamp(dt_s, 0.001, 0.5);

    float cur_l = current_left_duty.load(std::memory_order_relaxed);
    float cur_r = current_right_duty.load(std::memory_order_relaxed);
    // 手控（不在导航跟踪）默认走原开环占空比，与 Cmd_Vel_Callback 里的判定保持一致。
    const bool manual = !path_tracking_active.load(std::memory_order_relaxed);
    const bool closed_loop = (mode == 0 && pid_enable && !(manual && manual_open_loop));

    // 从开环切回闭环（手控 → 导航跟踪）时，把上一拍实际发出的 duty 灌进 PID 状态，
    // 否则斜率限幅会从一个过时的 u 起算，切过去先顿一下。
    static bool prev_closed_loop = false;
    if (closed_loop && !prev_closed_loop) {
        pid_state_left.u = pid_state_left.u_des = cur_l;
        pid_state_right.u = pid_state_right.u_des = cur_r;
    }
    prev_closed_loop = closed_loop;

    // 原地转 → 直行的「起步对称锁」状态（用法见下面 pure_rotate 处）。
    static bool prev_pure_rotate = false;
    static int post_rotate_ticks = 0;
    static float post_rotate_bias = 0.0f;

    if (closed_loop) {
        float raw_l = pid_target_left_erpm.load(std::memory_order_relaxed);
        float raw_r = pid_target_right_erpm.load(std::memory_order_relaxed);
        if (cmd_timed_out || recover_hold) {
            raw_l = 0.0f;
            raw_r = 0.0f;
        }
        const bool cmd_zero = (raw_l == 0.0f && raw_r == 0.0f);

        // 纯旋转（无前进分量）时两轮都要先冲过静摩擦死区；ff_floor 是“起步助力
        // 目标”，由 Wheel_Pid_Tick 在轮子未转起来时投入，转起来后改为按目标稳态
        // 前馈撑住爬坡段，设定值到目标附近再释放。pure_rotate 还决定是否叠加
        // rotate_ff_offset（原地转横拖摩擦比直行大）。
        // 原地转 ↔ 直行切换本身不清积分——方向反了的那只轮子会在过零时自己清，
        // 方向没变的那只轮子应保留学到的偏置。但两只轮「一只被清、一只保留」会
        // 造成起步期 20~40 duty 的不对称，所以离开原地转后先用下面的对称锁兜住。
        const float cmd_vx = last_cmd_linear_x.load(std::memory_order_relaxed);
        const float cmd_wz = last_cmd_angular_z.load(std::memory_order_relaxed);
        const bool pure_rotate =
            !cmd_zero && std::fabs(cmd_wz) > 0.02f && std::fabs(cmd_vx) < 0.01f;

        // 起步对称锁：原地转是两轮反向，转入直行时 Wheel_Pid_Tick 的过零清积分
        // 只会清「反向过的那只轮」，另一只轮保留上一段直行学到的偏置（实测 −50duty）。
        // 于是起步头 1~2s 两轮差 20~40 duty，每段直线开头都朝「上一次转向的反方向」
        // 甩 2~8°；in_place 直行 ω≡0 又不修航向，13m 的直线能偏出 1.8m。
        // 处理：离开原地转的那一拍先记下「转之前那一对积分的平均」（这一拍还没跑
        // Wheel_Pid_Tick，两轮都还是上一段直行的值），随后 2s 把两轮锁成同一个值。
        // 加速段本来就被 fb_settled 门控挡着不积分，锁这段时间不损失学习机会。
        if (prev_pure_rotate && !pure_rotate) {
            post_rotate_bias = 0.5f * (pid_state_left.integral + pid_state_right.integral);
            post_rotate_ticks = 20;  // 10Hz × 2s（含中间那段「停稳」）
        }
        prev_pure_rotate = pure_rotate;

        const float ff_floor = pure_rotate ? rotate_breakaway_duty : 0.0f;
        // 原地转走开环：导航层只有「直行 / 原地转」两段，直行用轮速 PI，
        // 原地转按运动学直接给占空比。rotate_open_loop=false 可退回闭环版本。
        const bool open_loop_rotate = pure_rotate && rotate_open_loop;

        // 设定值低通只在「导航跟踪 + 非原地转」时启用：手控要跟手，导航原地转要
        // 和起步助力配合，都不滤波；导航直行/弧线/到点停车的加减速保留平顺。
        // 用 !pure_rotate 而不是 |wz|≈0：RPP 走直线也会输出小幅 wz 修航向。
        const bool smooth_sp =
            !sp_smooth_tracking_straight_only ||
            (path_tracking_active.load(std::memory_order_relaxed) && !pure_rotate);

        const bool stale_l = Feedback_Stale(latest_left_erpm_stamp_ns, now_ns);
        const bool stale_r = Feedback_Stale(latest_right_erpm_stamp_ns, now_ns);
        const float fb_l =
            static_cast<float>(latest_left_erpm.load(std::memory_order_relaxed)) *
            pid_params_left.fb_scale;
        const float fb_r =
            static_cast<float>(latest_right_erpm.load(std::memory_order_relaxed)) *
            pid_params_right.fb_scale;

        if (open_loop_rotate) {
            float target_l = 0.0f;
            float target_r = 0.0f;
            if (rotate_openloop_manual_like) {
                // 和手控逐位一致：同一个 Cmd_Vel_To_Duty（DUTY_GAIN + 120 地板）
                // + 同一个 0.6s 输出低通。手控的原地转手感就是这么来的。
                // 地板是常驻的，所以低 ω 时也一直有 120 duty，不会掉回静摩擦死区。
                Cmd_Vel_To_Duty(cmd_vx, cmd_wz, &target_l, &target_r);
                const double tau_s = std::max(
                    0.01,
                    static_cast<double>(duty_smooth_divisor.load(std::memory_order_relaxed)) *
                    0.02);
                const double alpha = 1.0 - std::exp(-dt_s / tau_s);
                // cur 从上一拍实发值起算，直行→原地转不跳变（底盘内部还有 10 帧平滑）。
                cur_l += static_cast<float>((target_l - cur_l) * alpha);
                cur_r += static_cast<float>((target_r - cur_r) * alpha);
                cur_l = std::clamp(cur_l, MIN_DUTY, MAX_DUTY);
                cur_r = std::clamp(cur_r, MIN_DUTY, MAX_DUTY);
            } else {
                // 备用：实测曲线反解 duty = 40 + 455·|v|，只在未起步时踢到 120。
                // 更"准"（ω=0.4 真跑 0.4），但 ω 低于 ~0.2 时映射值贴在静摩擦死区边上，
                // 轮子会停下→踢腿→停下地 10Hz 抖，只在需要精确低速时用。
                const float delta = (cmd_wz * wheel_distance / 2.0f) * turn_scale;
                const float v_l = cmd_vx + delta;
                const float v_r = (cmd_vx - delta) * right_wheel_gain;
                const auto openloop_duty = [](float v) {
                    if (std::fabs(v) < 1.0e-4f) {
                        return 0.0f;  // 真为零速（斜坡首尾拍）就别给死区偏置
                    }
                    const float s = (v > 0.0f) ? 1.0f : -1.0f;
                    return s * (rotate_openloop_dz +
                                rotate_openloop_duty_per_mps * std::fabs(v));
                };
                target_l = openloop_duty(v_l);
                target_r = openloop_duty(v_r);
                // 起步破静摩擦：两轮一起判（原地转是两轮对称动作）。逐轮判会出现
                // 「左 98 / 右 78 只踢右轮」这种单轮 120 尖峰，10Hz 来回更晃。
                const float kick = std::max(0.0f, rotate_breakaway_duty);
                const bool stalled =
                    std::max(std::fabs(fb_l), std::fabs(fb_r)) < pid_breakaway_erpm;
                const bool not_coasting =
                    target_l * fb_l >= 0.0f && target_r * fb_r >= 0.0f;
                if (stalled && not_coasting) {
                    if (target_l != 0.0f && std::fabs(target_l) < kick) {
                        target_l = (target_l > 0.0f) ? kick : -kick;
                    }
                    if (target_r != 0.0f && std::fabs(target_r) < kick) {
                        target_r = (target_r > 0.0f) ? kick : -kick;
                    }
                }
                target_l = std::clamp(target_l, MIN_DUTY, MAX_DUTY);
                target_r = std::clamp(target_r, MIN_DUTY, MAX_DUTY);

                const float max_step = pid_slew_per_s * dt_s;
                cur_l = std::clamp(target_l, cur_l - max_step, cur_l + max_step);
                cur_r = std::clamp(target_r, cur_r - max_step, cur_r + max_step);
            }

            // 同步 PID 状态：切回直行时斜率限幅从当前实发 duty 起算（不跳变）；
            // sp 记成运动学目标，方向真的反转时由 Wheel_Pid_Tick 的过零检查清积分。
            // 积分保持冻结（原地转不学习），它代表的是这只轮子的执行侧偏置。
            pid_state_left.sp = raw_l;
            pid_state_left.fb = fb_l;
            pid_state_left.stale = stale_l;
            pid_state_left.ff = pid_state_left.p = 0.0f;
            pid_state_left.assist = 0.0f;
            pid_state_left.u_des = pid_state_left.u = cur_l;
            pid_state_right.sp = raw_r;
            pid_state_right.fb = fb_r;
            pid_state_right.stale = stale_r;
            pid_state_right.ff = pid_state_right.p = 0.0f;
            pid_state_right.assist = 0.0f;
            pid_state_right.u_des = pid_state_right.u = cur_r;

            Write_Control_Row(cmd_vx, cmd_wz, target_l, target_r, cur_l, cur_r, nullptr);
        } else {
            cur_l = Wheel_Pid_Tick(
                pid_state_left, pid_params_left, raw_l, fb_l, stale_l, cmd_zero,
                pure_rotate, smooth_sp, ff_floor, dt_s);
            cur_r = Wheel_Pid_Tick(
                pid_state_right, pid_params_right, raw_r, fb_r, stale_r, cmd_zero,
                pure_rotate, smooth_sp, ff_floor, dt_s);
            cur_l = std::clamp(cur_l, MIN_DUTY, MAX_DUTY);
            cur_r = std::clamp(cur_r, MIN_DUTY, MAX_DUTY);
        }

        // 起步对称锁（置位条件见上面 pure_rotate 处）：加速这段时间把两轮积分锁成
        // 同一个值，消掉「一只轮被过零清零、另一只保留偏置」造成的起步甩尾。
        // 只在有运动命令时施加：原地转出来常有一拍 cmd_zero 的「停稳」，那段时间
        // 积分该按正常规则衰减/清零，不能被锁强行托住（否则停车时轮上留着 −50duty）。
        if (post_rotate_ticks > 0) {
            if (!cmd_zero) {
                pid_state_left.integral = post_rotate_bias;
                pid_state_right.integral = post_rotate_bias;
            }
            --post_rotate_ticks;
        }

        if (stale_l || stale_r) {
            static int64_t last_warn_ns = 0;
            if (now_ns - last_warn_ns > 1000000000LL) {
                last_warn_ns = now_ns;
                RCLCPP_WARN(
                    rclcpp::get_logger("turn_on_robot"),
                    "轮速反馈超过 %dms 未更新（左=%s 右=%s），闭环退化为纯前馈",
                    pid_feedback_stale_ms, stale_l ? "失效" : "正常",
                    stale_r ? "失效" : "正常");
            }
        }

        current_left_duty.store(cur_l, std::memory_order_relaxed);
        current_right_duty.store(cur_r, std::memory_order_relaxed);

        if (!open_loop_rotate) {
            PidDebug dbg;
            dbg.sp_l = pid_state_left.sp;
            dbg.sp_r = pid_state_right.sp;
            dbg.fb_l = pid_state_left.fb;
            dbg.fb_r = pid_state_right.fb;
            dbg.ff_l = pid_state_left.ff;
            dbg.ff_r = pid_state_right.ff;
            dbg.p_l = pid_state_left.p;
            dbg.p_r = pid_state_right.p;
            dbg.i_l = pid_state_left.integral;
            dbg.i_r = pid_state_right.integral;
            dbg.u_des_l = pid_state_left.u_des;
            dbg.u_des_r = pid_state_right.u_des;
            dbg.u_l = cur_l;
            dbg.u_r = cur_r;
            dbg.stale_l = stale_l;
            dbg.stale_r = stale_r;
            Write_Pid_Diagnostics(dbg);
        }
    } else {
        float target_l = target_left_duty.load(std::memory_order_relaxed);
        float target_r = target_right_duty.load(std::memory_order_relaxed);
        if (cmd_timed_out) {
            target_l = 0.0f;
            target_r = 0.0f;
        }
        if (recover_hold) {
            target_l = 0.0f;
            target_r = 0.0f;
        }

        const double tau_s = std::max(
            0.01, static_cast<double>(duty_smooth_divisor.load(std::memory_order_relaxed)) * 0.02);
        const double alpha = 1.0 - std::exp(-dt_s / tau_s);
        cur_l += static_cast<float>((target_l - cur_l) * alpha);
        cur_r += static_cast<float>((target_r - cur_r) * alpha);

        // 限幅按模式：duty ±1000、erpm ±5000、current ±300。
        const float lim = (mode == 1) ? 5000.0f : (mode == 2 ? 300.0f : 1000.0f);
        cur_l = std::clamp(cur_l, -lim, lim);
        cur_r = std::clamp(cur_r, -lim, lim);

        current_left_duty.store(cur_l, std::memory_order_relaxed);
        current_right_duty.store(cur_r, std::memory_order_relaxed);
    }

    // ==================== 按控制模式编码 ====================
    // 用局部缓冲，不和心跳/其他控制模式共用全局结构体（即使以后换成多线程 executor
    // 也不会出现一个回调正在组帧、另一个回调改写内容的情况）。
    uint8_t tx1[8] = {0};
    uint8_t tx2[8] = {0};
    if (mode == 1) {
        // 转速 0x02：int32 大端 DATA[1..4]（手册 4000erpm = 02 00 00 0F A0）
        const int32_t s1 = (int32_t)cur_l, s2 = (int32_t)cur_r;
        tx1[0] = control_mode_wheelspeed; tx2[0] = control_mode_wheelspeed;
        tx1[1] = (s1 >> 24) & 0xFF; tx1[2] = (s1 >> 16) & 0xFF;
        tx1[3] = (s1 >> 8) & 0xFF;  tx1[4] = s1 & 0xFF;
        tx2[1] = (s2 >> 24) & 0xFF; tx2[2] = (s2 >> 16) & 0xFF;
        tx2[3] = (s2 >> 8) & 0xFF;  tx2[4] = s2 & 0xFF;
    } else if (mode == 2) {
        // 电流 0x01：short 大端 DATA[1..2]（10mA 单位）
        const int16_t c1 = (int16_t)cur_l, c2 = (int16_t)cur_r;
        tx1[0] = control_mode_current; tx2[0] = control_mode_current;
        tx1[1] = (c1 >> 8) & 0xFF; tx1[2] = c1 & 0xFF;
        tx2[1] = (c2 >> 8) & 0xFF; tx2[2] = c2 & 0xFF;
    } else {
        // 占空比 0x03：short 大端 DATA[1..2]（-1000~1000）
        const int16_t d1 = (int16_t)cur_l, d2 = (int16_t)cur_r;
        tx1[0] = control_mode_duty; tx2[0] = control_mode_duty;
        tx1[1] = (d1 >> 8) & 0xFF; tx1[2] = d1 & 0xFF;
        tx2[1] = (d2 >> 8) & 0xFF; tx2[2] = d2 & 0xFF;
    }
    // ======================================================

    can_send_by_id(can_fd, CAN_ID_MOTOR1, tx1, 8);
    can_send_by_id(can_fd, CAN_ID_MOTOR2, tx2, 8);

    // TX 卡死检测（内部按 can_watchdog_period_ms 自限频，20ms 调用开销可忽略）
    Can_Tx_Watchdog_Tick();
}



void VCU_To_Motor_HeartBit_Send()
{
	static uint8_t Motor_HeartBit = 0;
	Motor_HeartBit++;
	
	if(Motor_HeartBit >= 255)
	{
		Motor_HeartBit = 0;
	}
	
	
	uint8_t tx[8] = {0};
	tx[0] = 0x00;
	tx[1] = (Motor_HeartBit & 0xff);

  can_send_by_id(can_fd, CAN_ID_MOTOR1, tx, 8);
  can_send_by_id(can_fd, CAN_ID_MOTOR2, tx, 8);

  //RCLCPP_INFO(rclcpp::get_logger("can"), "心跳发送: %d", Motor_HeartBit);
}


void Parse_IMU(uint8_t* buf)
{
  float gyro[3], acc[3], quat[4];

  // 直接按 STM32 格式 memcpy 还原
  memcpy(gyro,  buf + 1,  12);
  memcpy(acc,   buf + 13, 12);
  memcpy(quat,  buf + 25, 16);

  // 发布 IMU 消息
  sensor_msgs::msg::Imu imu_msg;
  imu_msg.header.stamp = rclcpp::Clock().now();
  imu_msg.header.frame_id = "imu_link";

  imu_msg.angular_velocity.x = gyro[0];
  imu_msg.angular_velocity.y = gyro[1];
  imu_msg.angular_velocity.z = gyro[2];

  imu_msg.linear_acceleration.x = acc[0];
  imu_msg.linear_acceleration.y = acc[1];
  imu_msg.linear_acceleration.z = acc[2];

  imu_msg.orientation.w = quat[0];
  imu_msg.orientation.x = quat[1];
  imu_msg.orientation.y = quat[2];
  imu_msg.orientation.z = quat[3];

  imu_pub->publish(imu_msg);
  // 高频 IMU 日志会刷屏，调试串口 IMU 时再临时打开。
  // RCLCPP_INFO(rclcpp::get_logger("imu"), "✅ IMU 解析发布成功");
}

void publish_odom_from_can()
{
    // 计算底盘速度
    const int32_t left_erpm_feedback = latest_left_erpm.load(std::memory_order_relaxed);
    const int32_t right_erpm_feedback = latest_right_erpm.load(std::memory_order_relaxed);
    car.Motor1_Linear_Speed = Erpm_To_Linear_Speed(left_erpm_feedback);
    car.Motor2_Linear_Speed = Erpm_To_Linear_Speed(right_erpm_feedback) * Right_Odom_Scale;
    car.linear_x = (car.Motor1_Linear_Speed + car.Motor2_Linear_Speed) / 2.0f;
    car.angular_z = (car.Motor1_Linear_Speed - car.Motor2_Linear_Speed) / wheel_distance;
    // yaw 死区：|angular_z| 低于阈值按直行处理，清零左右轮不平衡导致的假 yaw。
    const float yaw_deadzone_rad =
      yaw_deadzone_deg.load(std::memory_order_relaxed) * PI / 180.0f;
    if (fabs(car.angular_z) < yaw_deadzone_rad) {
      car.angular_z = 0.0f;
    }

    // 获取时间
    auto current_time = rclcpp::Clock().now();
    static rclcpp::Time last_time = current_time;
    double dt = (current_time - last_time).seconds();
    last_time = current_time;

    // 限制 dt，防止刚开机跳变
    if (dt > 0.1) dt = 0.1;

    // ------------- 里程计积分（位置 + 角度）-------------
    float vx = car.linear_x;
    float wz = car.angular_z;

    odom_x += vx * cos(odom_theta) * dt;
    odom_y += vx * sin(odom_theta) * dt;
    odom_theta += wz * dt;

    // 角度限制在 -PI ~ PI
    if (odom_theta > PI)  odom_theta -= 2 * PI;
    if (odom_theta < -PI) odom_theta += 2 * PI;

    // 角度转四元数
    double qw = cos(odom_theta / 2);
    double qx = 0.0;
    double qy = 0.0;
    double qz = sin(odom_theta / 2);

    // ===================== Odom 消息 =====================
    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header.stamp = current_time;
    odom_msg.header.frame_id = "odom";
    odom_msg.child_frame_id = "base_footprint";

    // 计算出来的位姿
    odom_msg.pose.pose.position.x = odom_x;
    odom_msg.pose.pose.position.y = odom_y;
    odom_msg.pose.pose.position.z = 0.0;

    odom_msg.pose.pose.orientation.w = qw;
    odom_msg.pose.pose.orientation.x = qx;
    odom_msg.pose.pose.orientation.y = qy;
    odom_msg.pose.pose.orientation.z = qz;

    // 速度
    odom_msg.twist.twist.linear.x = vx;
    odom_msg.twist.twist.angular.z = wz;
    odom_msg.twist.twist.linear.y = 0.0;
    odom_msg.twist.twist.linear.z = 0.0;
    odom_msg.twist.twist.angular.x = 0.0;
    odom_msg.twist.twist.angular.y = 0.0;

    // 协方差
    for (int i = 0; i < 36; i++) {
        odom_msg.pose.covariance[i] = 0.0;
        odom_msg.twist.covariance[i] = 0.0;
    }
    odom_msg.pose.covariance[0] = 0.1;
    odom_msg.pose.covariance[7] = 0.1;
    odom_msg.pose.covariance[14] = 0.1;
    odom_msg.twist.covariance[0] = 0.1;   // vx（前进线速度）
    odom_msg.twist.covariance[35] = 0.1;  // vyaw（绕 z 角速度）——EKF 只用 vx+vyaw，之前误填成 vy([7])

    // 发布
    odom_pub->publish(odom_msg);

    // ---- 广播 odom → base_footprint TF (AMCL 运动预测需要) ----
    // EKF 融合模式 (publish_tf=false) 下由 robot_localization 广播，这里停发避免冲突。
    if (publish_tf) {
      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp = current_time;
      tf_msg.header.frame_id = "odom";
      tf_msg.child_frame_id = "base_footprint";
      tf_msg.transform.translation.x = odom_x;
      tf_msg.transform.translation.y = odom_y;
      tf_msg.transform.translation.z = 0.0;
      tf_msg.transform.rotation.w = qw;
      tf_msg.transform.rotation.x = qx;
      tf_msg.transform.rotation.y = qy;
      tf_msg.transform.rotation.z = qz;
      tf_broadcaster->sendTransform(tf_msg);
    }

    // 20Hz odom 日志会刷屏，调试轮速里程计时再临时打开。
    // RCLCPP_INFO(rclcpp::get_logger("odom"),
    //             "✅ 里程计：x=%.2f y=%.2f th=%.1f° vx=%.2f wz=%.2f",
    //             odom_x, odom_y, odom_theta*180/PI, vx, wz);
}

void can_receive_func()
{
    int receive_mode;
    struct can_frame frame;
    while (rclcpp::ok() && g_can_rx_enable)
    {
        // 阻塞读CAN帧
        int n = read(can_fd, &frame, sizeof(struct can_frame));
        if (n <= 0)
        {
            // 5ms 而不是 1ms：自动恢复期间接口会短暂 down，read 会连续返回错误，
            // 别让它变成 1000 次/秒的空转（CPU0 本来就紧张）。
            usleep(5000);
            continue;
        }
        if (frame.can_dlc < 6)
        {
            continue;
        }
        receive_mode = (frame.data[1] & 0xff);
        // 打印原始CAN（调试用）
        //RCLCPP_INFO(rclcpp::get_logger("can_rx"),
        //    "CAN RX: ID=0x%04X DLC=%d | %02X %02X %02X %02X %02X %02X %02X %02X",
        //    frame.can_id, frame.can_dlc,
        //    frame.data[0], frame.data[1], frame.data[2], frame.data[3],
        //    frame.data[4], frame.data[5], frame.data[6], frame.data[7]);

        // ========== 按ID解析 ==========
        if (frame.can_id == CAN_ID_FROM_MOTOR1 && receive_mode == 0x01)
        {
            const int32_t motor_erpm = Decode_Motor_Erpm(frame);
            latest_left_erpm.store(motor_erpm, std::memory_order_relaxed);
            latest_left_erpm_stamp_ns.store(
              rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds(), std::memory_order_relaxed);
            // 高频 CAN 回传日志会刷屏，调试电机反馈时再临时打开。
            // RCLCPP_INFO(
            //     rclcpp::get_logger("can_rx"),
            //     "Motor1 ERPM: %d speed=%.3f m/s",
            //     motor_erpm, car.Motor1_Linear_Speed);
        }
        else if (frame.can_id == CAN_ID_FROM_MOTOR2 && receive_mode == 0x01)
        {
            const int32_t motor_erpm = Decode_Motor_Erpm(frame);
            latest_right_erpm.store(motor_erpm, std::memory_order_relaxed);
            latest_right_erpm_stamp_ns.store(
              rclcpp::Clock(RCL_SYSTEM_TIME).now().nanoseconds(), std::memory_order_relaxed);
            // 高频 CAN 回传日志会刷屏，调试电机反馈时再临时打开。
            // RCLCPP_INFO(
            //     rclcpp::get_logger("can_rx"),
            //     "Motor2 ERPM: %d speed=%.3f m/s",
            //     motor_erpm, car.Motor2_Linear_Speed);
        }
        //publish_odom_from_can();
    }
}
// ======================== MAIN 函数入口（最终版：串口接收 + CAN发送）=========================
int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("serial_can_bridge_node");
  can_interface_name = node->declare_parameter<std::string>("can_interface", CAN_INTERFACE);
  can_tx_trace_limit.store(
      node->declare_parameter<int>("can_tx_trace_frames", 0), std::memory_order_relaxed);
  right_wheel_gain = node->declare_parameter<float>("right_wheel_gain", 0.985f);
  right_deadzone_rev = node->declare_parameter<float>("right_deadzone_rev", 6.0f);
  deadzone_gate_duty = node->declare_parameter<float>("deadzone_gate_duty", 50.0f);
  rotate_breakaway_duty = node->declare_parameter<float>("rotate_breakaway_duty", 120.0f);
  turn_scale = node->declare_parameter<float>("turn_scale", 1.0f);
  wheel_distance = node->declare_parameter<float>("wheel_distance", 0.4739f);
  duty_send_period_ms = node->declare_parameter<int>("duty_send_period_ms", 100);
  heartbeat_period_ms = node->declare_parameter<int>("heartbeat_period_ms", 500);
  duty_smooth_divisor.store(
      node->declare_parameter<float>("duty_smooth_divisor", 30.0f),
      std::memory_order_relaxed);
  cmd_vel_timeout_ms = node->declare_parameter<int>("cmd_vel_timeout_ms", 500);

  // ---- 轮速闭环参数（duty 模式）----
  // 默认值：前馈斜率 = DUTY_GAIN / 8553 ≈ 0.0877（实机 0.354 m/s ↔ duty 266 验证过）；
  // 死区默认 0（斜率已含静摩擦，低速起步无力时再加）；Kp/Ki 起点保守。
  // 全部支持 ros2 param set 运行时调。
  pid_enable = node->declare_parameter<bool>("pid_enable", true);
  pid_params_left.ff = node->declare_parameter<float>("pid_ff_left", 0.0877f);
  pid_params_left.dz = node->declare_parameter<float>("pid_dz_left", 0.0f);
  pid_params_left.kp = node->declare_parameter<float>("pid_kp_left", 0.06f);
  pid_params_left.ki = node->declare_parameter<float>("pid_ki_left", 0.20f);
  pid_params_left.i_clamp = node->declare_parameter<float>("pid_i_clamp_left", 200.0f);
  pid_params_left.fb_scale = node->declare_parameter<float>("pid_fb_scale_left", 1.0f);
  pid_params_right.ff = node->declare_parameter<float>("pid_ff_right", 0.0877f);
  pid_params_right.dz = node->declare_parameter<float>("pid_dz_right", 0.0f);
  pid_params_right.kp = node->declare_parameter<float>("pid_kp_right", 0.06f);
  pid_params_right.ki = node->declare_parameter<float>("pid_ki_right", 0.20f);
  pid_params_right.i_clamp = node->declare_parameter<float>("pid_i_clamp_right", 200.0f);
  pid_params_right.fb_scale = node->declare_parameter<float>("pid_fb_scale_right", 1.0f);
  pid_sp_max_erpm = node->declare_parameter<float>("pid_sp_max_erpm", 5000.0f);
  pid_stop_erpm = node->declare_parameter<float>("pid_stop_erpm", 20.0f);
  pid_slew_per_s = node->declare_parameter<float>("pid_slew_per_s", 1500.0f);
  pid_feedback_stale_ms = node->declare_parameter<int>("pid_feedback_stale_ms", 300);
  pid_breakaway_erpm = node->declare_parameter<float>("pid_breakaway_erpm", 80.0f);
  pid_assist_rise_per_s = node->declare_parameter<float>("pid_assist_rise_per_s", 600.0f);
  pid_assist_fall_per_s = node->declare_parameter<float>("pid_assist_fall_per_s", 400.0f);
  rotate_ff_offset = node->declare_parameter<float>("rotate_ff_offset", 14.0f);
  // true（默认）= 设定值低通只用于导航跟踪的直行段；false = 退回旧行为（所有模式都低通）。
  sp_smooth_tracking_straight_only = node->declare_parameter<bool>(
    "sp_smooth_tracking_straight_only", true);
  // true（默认）= 原地转走开环（纯占空比）；false = 原地转也走轮速闭环（含 +offset/助力）。
  rotate_open_loop = node->declare_parameter<bool>("rotate_open_loop", true);
  // true（默认）= 开环原地转完全复用手控那条路（DUTY_GAIN + 120 地板 + 0.6s 低通）；
  // false = 用实测反解映射 + 未起步踢腿（更准，但低速会抖）。
  rotate_openloop_manual_like = node->declare_parameter<bool>(
    "rotate_openloop_manual_like", true);
  // 开环原地转的占空比映射 duty = dz + K·|v_wheel|（实测反解，见全局定义处）：
  //   ros2 param set /serial_can_bridge_node rotate_openloop_duty_per_mps 455.0
  rotate_openloop_dz = node->declare_parameter<float>("rotate_openloop_dz", 40.0f);
  rotate_openloop_duty_per_mps =
    node->declare_parameter<float>("rotate_openloop_duty_per_mps", 455.0f);
  // true（默认）= 手控（/path_tracking/active 不为 true）走原开环占空比 + 输出低通；
  // false = 手控也走轮速闭环。
  manual_open_loop = node->declare_parameter<bool>("manual_open_loop", true);

  // 平滑时间常数支持运行时调整（不用重启节点）：
  //   ros2 param set /serial_can_bridge_node duty_smooth_divisor 30.0   # τ=0.6s 默认
  //   ros2 param set /serial_can_bridge_node duty_smooth_divisor 10.0   # τ=0.2s 更跟手
  // 参数回调与定时器都跑在同一个单线程 executor 里，这里只做一次原子写。
  auto on_set_parameters = [](const std::vector<rclcpp::Parameter> & params) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & param : params) {
      if (param.get_name() == "pid_enable") {
        const bool enable = param.as_bool();
        if (enable != pid_enable) {
          // 切换时清状态：开环段里积分/上一拍输出都已不适用，不清会带进来一脚。
          pid_state_left = WheelPidState{};
          pid_state_right = WheelPidState{};
          pid_enable = enable;
        }
        RCLCPP_INFO(
            rclcpp::get_logger("turn_on_robot"), "轮速闭环: %s",
            pid_enable ? "开" : "关（回旧开环占空比）");
        continue;
      }
      if (param.get_name() == "manual_open_loop") {
        manual_open_loop = param.as_bool();
        RCLCPP_INFO(
            rclcpp::get_logger("turn_on_robot"), "手控控制: %s",
            manual_open_loop ? "开环占空比 + 输出低通（原手感）"
                             : "轮速闭环（与导航直行相同）");
        continue;
      }
      if (param.get_name() == "rotate_open_loop") {
        rotate_open_loop = param.as_bool();
        RCLCPP_INFO(
            rclcpp::get_logger("turn_on_robot"), "原地转控制: %s",
            rotate_open_loop ? "开环（运动学直给占空比 + 静摩擦下限）"
                             : "轮速闭环（含 rotate_ff_offset / 起步助力）");
        continue;
      }
      if (param.get_name() == "sp_smooth_tracking_straight_only") {
        sp_smooth_tracking_straight_only = param.as_bool();
        RCLCPP_INFO(
            rclcpp::get_logger("turn_on_robot"),
            "设定值低通策略: %s",
            sp_smooth_tracking_straight_only
                ? "仅导航跟踪的非原地转段（手控/原地转不滤波）"
                : "所有模式都低通（旧行为）");
        continue;
      }
      if (param.get_name() == "rotate_openloop_manual_like") {
        rotate_openloop_manual_like = param.as_bool();
        RCLCPP_INFO(
            rclcpp::get_logger("turn_on_robot"), "开环原地转: %s",
            rotate_openloop_manual_like
                ? "复用手控（DUTY_GAIN + 120 地板 + 0.6s 低通）"
                : "实测反解映射（40 + 455·|v|，未起步才踢 120）");
        continue;
      }
      if (param.get_name() == "duty_smooth_divisor") {
        const double value = param.as_double();
        if (!std::isfinite(value) || value < 1.0 || value > 1000.0) {
          result.successful = false;
          result.reason = "duty_smooth_divisor 必须在 [1, 1000]（τ = divisor × 20ms）";
          return result;
        }
        duty_smooth_divisor.store(
            static_cast<float>(value), std::memory_order_relaxed);
        RCLCPP_INFO(
            rclcpp::get_logger("turn_on_robot"),
            "平滑时间常数改为 %.0fms（duty_smooth_divisor=%.1f）",
            value * 20.0, value);
        continue;
      }

      // 闭环开关：运行时 A/B 用。切换时只清目标与积分，保留 current 让输出平滑过渡。
      if (param.get_name() == "pid_enable") {
        const bool value = param.as_bool();
        if (value != pid_enable) {
          pid_enable = value;
          target_left_duty.store(0.0f, std::memory_order_relaxed);
          target_right_duty.store(0.0f, std::memory_order_relaxed);
          pid_target_left_erpm.store(0.0f, std::memory_order_relaxed);
          pid_target_right_erpm.store(0.0f, std::memory_order_relaxed);
          pid_state_left = WheelPidState{};
          pid_state_right = WheelPidState{};
          RCLCPP_INFO(
              rclcpp::get_logger("turn_on_robot"), "轮速闭环 %s",
              value ? "已开启" : "已关闭（回到原开环占空比）");
        }
        continue;
      }

      if (param.get_name() == "pid_feedback_stale_ms") {
        const int value = static_cast<int>(param.as_int());
        if (value < 20 || value > 2000) {
          result.successful = false;
          result.reason = "pid_feedback_stale_ms 必须在 [20, 2000]";
          return result;
        }
        pid_feedback_stale_ms = value;
        RCLCPP_INFO(
            rclcpp::get_logger("turn_on_robot"), "反馈失效阈值改为 %dms", value);
        continue;
      }

      // 浮点 PID 参数表驱动，运行时逐个调：
      //   ros2 param set /serial_can_bridge_node pid_kp_right 0.1
      struct FloatBinding { const char * name; float * value; float min_value; float max_value; };
      static const FloatBinding bindings[] = {
        {"pid_ff_left", &pid_params_left.ff, 0.0f, 1.0f},
        {"pid_ff_right", &pid_params_right.ff, 0.0f, 1.0f},
        {"pid_dz_left", &pid_params_left.dz, 0.0f, 500.0f},
        {"pid_dz_right", &pid_params_right.dz, 0.0f, 500.0f},
        {"pid_kp_left", &pid_params_left.kp, 0.0f, 5.0f},
        {"pid_kp_right", &pid_params_right.kp, 0.0f, 5.0f},
        {"pid_ki_left", &pid_params_left.ki, 0.0f, 10.0f},
        {"pid_ki_right", &pid_params_right.ki, 0.0f, 10.0f},
        {"pid_i_clamp_left", &pid_params_left.i_clamp, 0.0f, 1000.0f},
        {"pid_i_clamp_right", &pid_params_right.i_clamp, 0.0f, 1000.0f},
        {"pid_fb_scale_left", &pid_params_left.fb_scale, 0.5f, 1.5f},
        {"pid_fb_scale_right", &pid_params_right.fb_scale, 0.5f, 1.5f},
        {"pid_sp_max_erpm", &pid_sp_max_erpm, 100.0f, 5000.0f},
        {"pid_stop_erpm", &pid_stop_erpm, 0.0f, 500.0f},
        {"pid_slew_per_s", &pid_slew_per_s, 100.0f, 10000.0f},
        {"pid_breakaway_erpm", &pid_breakaway_erpm, 10.0f, 1000.0f},
        {"pid_assist_rise_per_s", &pid_assist_rise_per_s, 50.0f, 5000.0f},
        {"pid_assist_fall_per_s", &pid_assist_fall_per_s, 50.0f, 5000.0f},
        {"rotate_ff_offset", &rotate_ff_offset, 0.0f, 100.0f},
        {"rotate_breakaway_duty", &rotate_breakaway_duty, 0.0f, 500.0f},
        {"rotate_openloop_dz", &rotate_openloop_dz, 0.0f, 200.0f},
        {"rotate_openloop_duty_per_mps", &rotate_openloop_duty_per_mps, 100.0f, 1200.0f},
        {"turn_scale", &turn_scale, 0.1f, 3.0f},
        {"wheel_distance", &wheel_distance, 0.35f, 0.65f},
      };
      for (const auto & binding : bindings) {
        if (param.get_name() != binding.name) {
          continue;
        }
        const double value = param.as_double();
        if (!std::isfinite(value) ||
            value < binding.min_value || value > binding.max_value) {
          result.successful = false;
          result.reason = std::string(binding.name) + " 超出允许范围";
          return result;
        }
        *binding.value = static_cast<float>(value);
        RCLCPP_INFO(
            rclcpp::get_logger("turn_on_robot"), "%s 改为 %.4f", binding.name, value);
        break;
      }
    }
    return result;
  };
  // 句柄留在 main 作用域，保证参数回调在节点运行期间一直有效。
  [[maybe_unused]] auto parameter_callback_handle =
      node->add_on_set_parameters_callback(on_set_parameters);

  RCLCPP_INFO(
    node->get_logger(),
    "轮速闭环: %s | 前馈 L/R=%.4f/%.4f duty/erpm, 死区=%.0f/%.0f, "
    "Kp=%.3f/%.3f, Ki=%.2f/%.2f, 积分限幅=%.0f/%.0f, 输出斜率=%.0fduty/s, "
    "反馈失效阈值=%dms, 原地转起步助力=%.0fduty@%.0fduty/s（轮速<%.0ferpm 时投入）, "
    "原地转前馈偏置=%.0fduty（爬坡段撑在目标稳态前馈上）, 设定值低通=%s, "
    "原地转=%s, 手控=%s",
    !pid_enable ? "关（全部开环）"
                : (manual_open_loop ? "开（手控开环 / 导航闭环）" : "开（所有模式）"),
    static_cast<double>(pid_params_left.ff), static_cast<double>(pid_params_right.ff),
    static_cast<double>(pid_params_left.dz), static_cast<double>(pid_params_right.dz),
    static_cast<double>(pid_params_left.kp), static_cast<double>(pid_params_right.kp),
    static_cast<double>(pid_params_left.ki), static_cast<double>(pid_params_right.ki),
    static_cast<double>(pid_params_left.i_clamp), static_cast<double>(pid_params_right.i_clamp),
    static_cast<double>(pid_slew_per_s), pid_feedback_stale_ms,
    static_cast<double>(rotate_breakaway_duty),
    static_cast<double>(pid_assist_rise_per_s),
    static_cast<double>(pid_breakaway_erpm),
    static_cast<double>(rotate_ff_offset),
    sp_smooth_tracking_straight_only
        ? "仅导航跟踪的非原地转段（手控/原地转不滤波）"
        : "所有模式都低通（旧行为）",
    rotate_open_loop ? "开环（直行仍闭环）" : "闭环",
    manual_open_loop ? "开环占空比 + 输出低通（原手感）" : "轮速闭环");
  RCLCPP_INFO(
    node->get_logger(),
    "开环原地转: %s | 备用映射 duty = %.0f + %.0f·|v_wheel|(m/s), 破静摩擦踢腿=%.0fduty"
    "（轮速<%.0ferpm 且未反向滑行，两轮同判）",
    rotate_openloop_manual_like
        ? "复用手控（DUTY_GAIN + 抬到 120 地板 + 0.6s 输出低通）"
        : "实测反解映射（不抬地板）",
    static_cast<double>(rotate_openloop_dz),
    static_cast<double>(rotate_openloop_duty_per_mps),
    static_cast<double>(rotate_breakaway_duty), static_cast<double>(pid_breakaway_erpm));

  // 控制模式：duty=占空比(0x03,默认) / erpm=转速(0x02) / current=电流(0x01)
  const std::string control_mode = node->declare_parameter<std::string>("control_mode", "duty");
  if (control_mode == "erpm") {
      g_control_mode.store(1, std::memory_order_relaxed);
  } else if (control_mode == "current") {
      g_control_mode.store(2, std::memory_order_relaxed);
  } else {
      g_control_mode.store(0, std::memory_order_relaxed);
  }

  // CAN TX 看门狗（详见 Can_Tx_Watchdog_Tick 注释）
  can_watchdog_enabled = node->declare_parameter<bool>("can_watchdog_enabled", true);
  can_watchdog_period_ms = node->declare_parameter<int>("can_watchdog_period_ms", 1000);
  can_watchdog_min_frames = node->declare_parameter<int>("can_watchdog_min_frames", 20);
  can_watchdog_consecutive = node->declare_parameter<int>("can_watchdog_consecutive", 2);
  can_auto_recover = node->declare_parameter<bool>("can_auto_recover", false);
  can_recover_cmd = node->declare_parameter<std::string>(
    "can_recover_cmd", "sudo -n /usr/local/bin/can_recover.sh");
  can_recover_cooldown_ms = node->declare_parameter<int>("can_recover_cooldown_ms", 10000);
  can_recover_max_attempts = node->declare_parameter<int>("can_recover_max_attempts", 3);
  can_recover_hold_ms = node->declare_parameter<int>("can_recover_hold_ms", 1500);
  yaw_deadzone_deg.store(node->declare_parameter<float>("yaw_deadzone_deg", 10.0f),
                         std::memory_order_relaxed);
  yaw_deadzone_default_deg = yaw_deadzone_deg.load(std::memory_order_relaxed);
  control_diagnostics_enabled = node->declare_parameter<bool>(
    "control_diagnostics_enabled", true);
  control_diagnostics_flush_each_row = node->declare_parameter<bool>(
    "control_diagnostics_flush_each_row", true);
  publish_tf = node->declare_parameter<bool>("publish_tf", true);
  // 底盘订阅的速度控制话题。遇障处理已移到 RPP 控制器内部，不再经过
  // cmd_vel_safety_stop_node，所以默认直连 /cmd_vel（键盘遥控与 Nav2 都发这个话题）。
  // 若临时需要控制层安全停节点，用 -p cmd_vel_topic:=/cmd_vel_safe 接回去。
  const std::string cmd_vel_topic = node->declare_parameter<std::string>(
    "cmd_vel_topic", "/cmd_vel");
  const std::string control_diagnostics_path = node->declare_parameter<std::string>(
    "control_diagnostics_path", "");
  if (!Open_Control_Diagnostics(control_diagnostics_path)) {
    // 记录失败不阻止底盘控制，但明确关闭写入，避免每帧重复报错。
    control_diagnostics_enabled = false;
  }

  // 发布 odom 和 imu（保留串口接收功能）
  odom_pub = node->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
  tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(node);
  //imu_pub = node->create_publisher<sensor_msgs::msg::Imu>("imu", 10);

  // ======================== 2. 打开 CAN（只用来发送控制指令）=========================
  can_fd = open_can(can_interface_name.c_str());
  if (can_fd < 0)
  {
    RCLCPP_ERROR(node->get_logger(), "❌ CAN 打开失败！");
    return -1;
  }
  RCLCPP_INFO(node->get_logger(), "✅ CAN 打开成功！");
  
  // 打开CAN后立刻加过滤器
  struct can_filter filters[] = {
      {CAN_ID_FROM_MOTOR1, CAN_SFF_MASK},
      {CAN_ID_FROM_MOTOR2, CAN_SFF_MASK}
  };

  setsockopt(can_fd, SOL_CAN_RAW, CAN_RAW_FILTER, filters, sizeof(filters));
  // ======================== 3. 启动串口接收线程（接收VCU回传）=========================
  //std::thread receive_thread(serial_receive_thread);
  //receive_thread.detach();
  // ======================== 启动 CAN 接收线程 =========================
  can_receive_thread = std::thread(can_receive_func);
  can_receive_thread.detach();


  // ======================== 4. 订阅 cmd_vel，通过 CAN 发送 =========================
  auto sub = node->create_subscription<geometry_msgs::msg::Twist>(
    cmd_vel_topic, 10, std::bind(Cmd_Vel_Callback, std::placeholders::_1));

  // 自动跟踪路径时由 path_follower 发布 /path_tracking/active：
  //   1) 临时关闭 yaw 死区（手动控制保持默认死区，抑制直行假 yaw）；
  //   2) 告诉定时器「现在是导航模式」，设定值低通只在这条路径的非原地转段启用。
  // 没有该话题消息 = 手控（path_tracking_active=false）。
  auto tracking_active_sub = node->create_subscription<std_msgs::msg::Bool>(
    "/path_tracking/active",
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
    [node](const std_msgs::msg::Bool::SharedPtr msg) {
      path_tracking_active.store(msg->data, std::memory_order_relaxed);
      yaw_deadzone_deg.store(msg->data ? 0.0f : yaw_deadzone_default_deg,
                             std::memory_order_relaxed);
      RCLCPP_INFO(node->get_logger(), "%s (yaw 死区 %.1f°/s)",
                  msg->data ? "进入导航跟踪：非原地转段启用设定值低通，原地转不滤波"
                            : "退出导航跟踪：手控模式，设定值不滤波",
                  yaw_deadzone_deg.load(std::memory_order_relaxed));
    });

  // ======================== 5. 创建定时器，定时发送心跳 =========================
  // 心跳 500ms、占空比 100ms 是整数倍：两个定时器会在每个 500ms 边界同时到点，
  // 单线程 executor 里连发 4 帧，并被 can_send_by_id 的 2ms 闸门拖住约 6ms。
  // 这里把心跳相位后移「占空比周期/2」，让它稳定落在两个占空比 tick 正中间：
  // 每次回调最多 2 帧（≤2ms），不会同时发布，也不改变 2Hz 的心跳频率。
  const int heartbeat_phase_ms = std::max(1, duty_send_period_ms / 2);
  auto heartbit_timer = node->create_wall_timer(
    std::chrono::milliseconds(heartbeat_period_ms),
    std::bind(&VCU_To_Motor_HeartBit_Send)
  );
  heartbit_timer->cancel();  // 先停住，相位到点后再启动

  // 相位定时器只需触发一次：用静态 shared_ptr 保活（回调里可直接引用静态变量，
  // 无需捕获），触发后把自身 cancel 掉。用 weak_ptr 会导致 holder 析构后
  // 定时器继续每 50ms 触发、反复重置心跳周期。
  static rclcpp::TimerBase::SharedPtr heartbeat_phase_timer;
  heartbeat_phase_timer = node->create_wall_timer(
    std::chrono::milliseconds(heartbeat_phase_ms),
    [heartbit_timer]() {
      heartbit_timer->reset();         // 从当前时刻起按 500ms 周期走
      VCU_To_Motor_HeartBit_Send();    // 立刻补发第一帧，不等一个完整周期
      if (heartbeat_phase_timer) {
        heartbeat_phase_timer->cancel();  // 只负责错开起点，跑一次就停
      }
    });

  auto odom_timer = node->create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&publish_odom_from_can)
  );

  // 占空比发送定时器：固定节奏发 CAN，与 cmd_vel 到达频率解耦。
  auto duty_timer = node->create_wall_timer(
    std::chrono::milliseconds(duty_send_period_ms),
    std::bind(&Duty_Send_Timer_Callback)
  );

  RCLCPP_INFO(
    node->get_logger(),
    "占空比发送: %dms/周期, 心跳: %dms/周期（相位偏移 %dms，两路合计 %d 帧/秒）, "
    "平滑时间常数=%.0fms, cmd_vel 断流 %dms 归零",
    duty_send_period_ms, heartbeat_period_ms, heartbeat_phase_ms,
    2 * (1000 / duty_send_period_ms + 1000 / heartbeat_period_ms),
    static_cast<double>(duty_smooth_divisor.load(std::memory_order_relaxed)) * 20.0,
    cmd_vel_timeout_ms);
  RCLCPP_INFO(
    node->get_logger(),
    "CAN TX 看门狗: %s (窗口 %dms / 递帧阈值 %d / 连续 %d 窗，判据=tx_packets 零增长)，"
    "自动恢复: %s",
    can_watchdog_enabled ? "开" : "关", can_watchdog_period_ms,
    can_watchdog_min_frames, can_watchdog_consecutive,
    can_auto_recover ? can_recover_cmd.c_str() : "关（仅告警）");

  RCLCPP_INFO(node->get_logger(), "✅ 串口接收 + CAN发送 启动完成！");

  // 循环运行
  rclcpp::spin(node);

  // 退出时关闭
  {
    std::lock_guard<std::mutex> lock(control_diagnostics_mutex);
    if (control_diagnostics_file.is_open()) {
      control_diagnostics_file.flush();
      control_diagnostics_file.close();
    }
  }
  close(can_fd);
  close(stm32_serial_fd);
  rclcpp::shutdown();
  return 0;
}
