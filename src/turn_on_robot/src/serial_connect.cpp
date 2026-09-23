#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <termios.h>
#include <unistd.h>
#include <string>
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
#define CAN_ID_MOTOR1     0x0004   // 左电机CANID
#define CAN_ID_MOTOR2     0x0005   // 右电机CANID 
#define CAN_ID_FROM_MOTOR1 0x0002
#define CAN_ID_FROM_MOTOR2 0x0003
#define FRAME_HEADER       0x7B
#define FRAME_TAIL         0x7D
#define SEND_DATA_CHECK    1
#define READ_DATA_CHECK    0
#define Wheel_distance     0.4800f
#define Wheel_Diameter     0.2233f
// 右轮里程计测速补偿：走直线时轮速 odom 会累积假 yaw（左右轮反馈速度不一致）。
// 9.3m 直线累计 -8.4°（假右转）说明右轮反馈被多测了约 0.8%，右轮速度乘 <1 的系数即可消除。
// 标定：跑直线看 yaw_turn_calibration.py 的「轮速_yaw」，调到 ≈0。
//   轮速_yaw 为负（假右转）→ 调小（<1）；为正（假左转）→ 调大（>1）。
#define Right_Odom_Scale   0.992f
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
float current_left_duty = 0.0f;
float current_right_duty = 0.0f;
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

// 轮速 yaw 角速度死区（deg/s）：直行时左右轮反馈速度差会产生假 yaw（约 ±几 °/s），
// 低于该阈值的转向按噪声清零，避免 yaw 只看轮速时静止/直行航向抖动。
// 默认 10°/s 抑制直行假 yaw；自动跟踪路径时由 /path_tracking/active 话题临时关成 0，
// 手动控制保持默认。原子量：ROS 回调线程写、CAN 接收线程读。
std::atomic<float> yaw_deadzone_deg{10.0f};
float yaw_deadzone_default_deg = 10.0f;

// CAN 接收线程与 ROS 回调线程之间通过原子量传递最新电机反馈。
std::atomic<int32_t> latest_left_erpm{0};
std::atomic<int32_t> latest_right_erpm{0};
std::atomic<int64_t> latest_left_erpm_stamp_ns{0};
std::atomic<int64_t> latest_right_erpm_stamp_ns{0};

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
    "duty_gain,turn_scale\n";
  control_diagnostics_file.flush();
  RCLCPP_INFO(
    rclcpp::get_logger("turn_on_robot"), "控制诊断日志: %s",
    output_path.string().c_str());
  return true;
}

void Write_Control_Diagnostics(
  const geometry_msgs::msg::Twist & command,
  const float target_left_duty, const float target_right_duty)
{
  if (!control_diagnostics_enabled || !control_diagnostics_file.is_open()) {
    return;
  }

  const int32_t left_erpm_feedback = latest_left_erpm.load(std::memory_order_relaxed);
  const int32_t right_erpm_feedback = latest_right_erpm.load(std::memory_order_relaxed);
  const float left_mps = Erpm_To_Linear_Speed(left_erpm_feedback);
  const float right_mps = Erpm_To_Linear_Speed(right_erpm_feedback);
  const float actual_vx = (left_mps + right_mps) / 2.0f;
  const float actual_wz = (left_mps - right_mps) / Wheel_distance;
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
                           << command.linear.x << ',' << command.angular.z << ','
                           << target_left_duty << ',' << target_right_duty << ','
                           << current_left_duty << ',' << current_right_duty << ','
                           << left_erpm_feedback << ',' << right_erpm_feedback << ','
                           << left_mps << ',' << right_mps << ','
                           << actual_vx << ',' << actual_wz << ','
                           << left_feedback_age_sec << ',' << right_feedback_age_sec << ','
                           << DUTY_GAIN << ',' << turn_scale << '\n';
  if (control_diagnostics_flush_each_row) {
    control_diagnostics_file.flush();
  }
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

// 指定CAN ID发送
void can_send_by_id(int fd, uint32_t can_id, uint8_t* data, uint8_t len)
{
    if (fd < 0) return;
    struct can_frame frame;
    frame.can_id = can_id;
    frame.can_dlc = len;
    memcpy(frame.data, data, len);
    ssize_t ret = write(fd, &frame, sizeof(struct can_frame));
    (void)ret;  
}

// 【新增】cmd_vel 差速速度 → 左右目标电流
void Cmd_Vel_To_Current(float *target_left_cur, float *target_right_cur, const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
    float vx = twist_aux->linear.x;
    float wz = twist_aux->angular.z;

    // 差速轮运动学模型
    float left_vel  = vx + (wz * Wheel_distance / 2.0f);
    float right_vel = vx - (wz * Wheel_distance / 2.0f);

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

  float left_vel = vx + (wz * Wheel_distance / 2.0f);
	float right_vel = vx - (wz * Wheel_distance / 2.0f);
	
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
void Cmd_Vel_To_Duty(float *target_left_duty, float *target_right_duty, const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
    float vx = twist_aux->linear.x;
    float wz = twist_aux->angular.z;

    // 差速模型
    //float left_vel  = vx + (wz * Wheel_distance / 2.0f);
    //float right_vel = vx - (wz * Wheel_distance / 2.0f);

    float delta = (wz * Wheel_distance / 2.0f) * turn_scale;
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

    // 限幅
    *target_left_duty  = std::clamp(*target_left_duty, MIN_DUTY, MAX_DUTY);
    *target_right_duty = std::clamp(*target_right_duty, MIN_DUTY, MAX_DUTY);
}

// 速度回调(平滑过渡10帧)
void Cmd_Vel_Callback_erpm(const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
    short transition_erpm_H1;
    short transition_erpm_L1;
    short transition_erpm_H2;
    short transition_erpm_L2;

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

    // 2. 把【平滑后的当前速度】转成高低字节发送
    transition_erpm_H1 = (((int16_t)current_left_erpm >> 8) & 0xff);
    transition_erpm_L1 = ((int16_t)current_left_erpm & 0xff);

    Send_Data_Motor1.tx[0] = control_mode_wheelspeed;
    Send_Data_Motor1.tx[1] = transition_erpm_H1;
    Send_Data_Motor1.tx[2] = transition_erpm_L1;
    Send_Data_Motor1.tx[3] = 0x00;
    Send_Data_Motor1.tx[4] = 0x00;
    Send_Data_Motor1.tx[5] = 0x00;
    Send_Data_Motor1.tx[6] = 0x00;
    Send_Data_Motor1.tx[7] = 0x00;

    transition_erpm_H2 = (((int16_t)current_right_erpm >> 8) & 0xff);
    transition_erpm_L2 = ((int16_t)current_right_erpm & 0xff);

    Send_Data_Motor2.tx[0] = control_mode_wheelspeed;
    Send_Data_Motor2.tx[1] = transition_erpm_H2;
    Send_Data_Motor2.tx[2] = transition_erpm_L2;
    Send_Data_Motor2.tx[3] = 0x00;
    Send_Data_Motor2.tx[4] = 0x00;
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
void Cmd_Vel_Callback_duty(const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
    float target_left_duty, target_right_duty;
    Cmd_Vel_To_Duty(&target_left_duty, &target_right_duty, twist_aux);

    // 10帧平滑（让启动/刹车柔和）
    float step_left  = (target_left_duty  - current_left_duty)  / STEP_COUNT;
    float step_right = (target_right_duty - current_right_duty) / STEP_COUNT;

    current_left_duty  += step_left;
    current_right_duty += step_right;

    // 最终限幅
    current_left_duty  = std::clamp(current_left_duty, MIN_DUTY, MAX_DUTY);
    current_right_duty = std::clamp(current_right_duty, MIN_DUTY, MAX_DUTY);

    // 转成 int16 发送
    int16_t left_i16  = (int16_t)current_left_duty;
    int16_t right_i16 = (int16_t)current_right_duty;

    // ==================== 占空比模式 0x03 ====================
    Send_Data_Motor1.tx[0] = control_mode_duty;  // ✔️ 你要的占空比模式
    Send_Data_Motor1.tx[1] = (left_i16 >> 8) & 0xFF;
    Send_Data_Motor1.tx[2] = left_i16 & 0xFF;
    Send_Data_Motor1.tx[3] = 0x00;
    Send_Data_Motor1.tx[4] = 0x00;
    Send_Data_Motor1.tx[5] = 0x00;
    Send_Data_Motor1.tx[6] = 0x00;
    Send_Data_Motor1.tx[7] = 0x00;

    Send_Data_Motor2.tx[0] = control_mode_duty;  // ✔️ 占空比模式
    Send_Data_Motor2.tx[1] = (right_i16 >> 8) & 0xFF;
    Send_Data_Motor2.tx[2] = right_i16 & 0xFF;
    Send_Data_Motor2.tx[3] = 0x00;
    Send_Data_Motor2.tx[4] = 0x00;
    Send_Data_Motor2.tx[5] = 0x00;
    Send_Data_Motor2.tx[6] = 0x00;
    Send_Data_Motor2.tx[7] = 0x00;
    // ======================================================

    can_send_by_id(can_fd, CAN_ID_MOTOR1, Send_Data_Motor1.tx, 8);
    can_send_by_id(can_fd, CAN_ID_MOTOR2, Send_Data_Motor2.tx, 8);

    Write_Control_Diagnostics(*twist_aux, target_left_duty, target_right_duty);

    // 高频控制日志会刷屏，调试占空比模式时再临时打开。
    // RCLCPP_INFO(rclcpp::get_logger("can"), 
    //             "占空比: L=%.0f  R=%.0f", 
    //             current_left_duty, current_right_duty);
}



void VCU_To_Motor_HeartBit_Send()
{
	static uint8_t Motor_HeartBit = 0;
	Motor_HeartBit++;
	
	if(Motor_HeartBit >= 255)
	{
		Motor_HeartBit = 0;
	}
	
	
	Send_Data_MotorHeartbit.tx[0] = 0x00;
	Send_Data_MotorHeartbit.tx[1] = (Motor_HeartBit & 0xff);
	Send_Data_MotorHeartbit.tx[2] = 0x00;
	Send_Data_MotorHeartbit.tx[3] = 0x00;
	Send_Data_MotorHeartbit.tx[4] = 0x00;
	Send_Data_MotorHeartbit.tx[5] = 0x00;
	Send_Data_MotorHeartbit.tx[6] = 0x00;
	Send_Data_MotorHeartbit.tx[7] = 0x00;

  can_send_by_id(can_fd, CAN_ID_MOTOR1, Send_Data_MotorHeartbit.tx, 8);
  can_send_by_id(can_fd, CAN_ID_MOTOR2, Send_Data_MotorHeartbit.tx, 8);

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
    car.angular_z = (car.Motor1_Linear_Speed - car.Motor2_Linear_Speed) / Wheel_distance;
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
            usleep(1000);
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
  right_wheel_gain = node->declare_parameter<float>("right_wheel_gain", 0.985f);
  right_deadzone_rev = node->declare_parameter<float>("right_deadzone_rev", 6.0f);
  deadzone_gate_duty = node->declare_parameter<float>("deadzone_gate_duty", 50.0f);
  turn_scale = node->declare_parameter<float>("turn_scale", 1.0f);
  yaw_deadzone_deg.store(node->declare_parameter<float>("yaw_deadzone_deg", 10.0f),
                         std::memory_order_relaxed);
  yaw_deadzone_default_deg = yaw_deadzone_deg.load(std::memory_order_relaxed);
  control_diagnostics_enabled = node->declare_parameter<bool>(
    "control_diagnostics_enabled", true);
  control_diagnostics_flush_each_row = node->declare_parameter<bool>(
    "control_diagnostics_flush_each_row", true);
  publish_tf = node->declare_parameter<bool>("publish_tf", true);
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
  can_fd = open_can(CAN_INTERFACE);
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
    "cmd_vel", 10, std::bind(Cmd_Vel_Callback_duty, std::placeholders::_1));

  // 自动跟踪路径时由 path_follower 发布 /path_tracking/active 临时关闭 yaw 死区，
  // 手动控制（无该话题消息）保持默认死区，抑制直行假 yaw。
  auto tracking_active_sub = node->create_subscription<std_msgs::msg::Bool>(
    "/path_tracking/active",
    rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
    [node](const std_msgs::msg::Bool::SharedPtr msg) {
      yaw_deadzone_deg.store(msg->data ? 0.0f : yaw_deadzone_default_deg,
                             std::memory_order_relaxed);
      RCLCPP_INFO(node->get_logger(), "yaw 死区 %s (%.1f°/s)",
                  msg->data ? "关闭(自动跟踪)" : "开启(手动)",
                  yaw_deadzone_deg.load(std::memory_order_relaxed));
    });

  // ======================== 5. 创建定时器，定时发送心跳 =========================
  auto heartbit_timer = node->create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&VCU_To_Motor_HeartBit_Send)
  );

  auto odom_timer = node->create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&publish_odom_from_can)
  );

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
