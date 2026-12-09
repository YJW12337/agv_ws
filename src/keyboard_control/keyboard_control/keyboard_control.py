#!/usr/bin/env python3

import os
import select
import signal
import sys
import rclpy

from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile

if os.name == 'nt':
    import msvcrt
else:
    import termios
    import tty

BURGER_MAX_LIN_VEL = 0.22
BURGER_MAX_ANG_VEL = 2.84

WAFFLE_MAX_LIN_VEL = 0.26
WAFFLE_MAX_ANG_VEL = 1.82

LIN_VEL_STEP_SIZE = 0.01
ANG_VEL_STEP_SIZE = 0.1

msg = """
Control Your carrrrrrrrrr!
---------------------------
Moving around:
   u    i    o
   j    k    l
   m    ,    .

q/z : increase/decrease max speeds by 10%
w/x : increase/decrease only linear speed by 10%
e/c : increase/decrease only angular speed by 10%
space key, k : force stop
anything else : stop smoothly
b : switch to OmniMode/CommonMode
CTRL-C to quit
"""

e = """
Communications Failed
"""

moveBindings = {
    'i':( 1, 0),
    'o':( 1,-1),
    'j':( 0, 1),
    'l':( 0,-1),
    'u':( 1, 1),
    ',':(-1, 0),
    '.':(-1, 1),
    'm':(-1,-1),
}

speedBindings={
    'q':(1.1,1.1),
    'z':(0.9,0.9),
    'w':(1.1,1),
    'x':(0.9,1),
    'e':(1,  1.1),
    'c':(1,  0.9),
}

# 速度参数见 main() 中的 speed= / turn=
# 注意: 这里必须直接用 os.read(fd) 读, 不能用 sys.stdin.read(1)。
# sys.stdin 是带缓冲的文本流, select 只看内核 fd 是否可读; 而一次
# sys.stdin.read(1) 会把内核里已经排队的多个按键一起预读进 Python 缓冲区,
# 之后 fd 已空 -> select 报"无数据", 陈键却留在缓冲区里, 要等到下次按键
# 才被吐出来。表现就是"按 A 出的却是 B"、连按丢键, 且只有重启进程才恢复。
def get_key():
    if os.name == 'nt':
        return msvcrt.getch().decode('utf-8', 'ignore')
    fd = sys.stdin.fileno()
    rlist, _, _ = select.select([fd], [], [], 0.1)
    if not rlist:
        return ''
    # fd 已就绪, 读 1 字节不会阻塞; 不预读, 剩余按键留给下一轮
    return os.read(fd, 1).decode('utf-8', 'ignore')

def print_vels(speed, turn):
    print('currently:\tspeed {0}\t turn {1} '.format(speed, turn))

def main():
    settings = None
    fd = None
    if os.name != 'nt':
        fd = sys.stdin.fileno()
        settings = termios.tcgetattr(fd)
        # 同一终端里上一次节点被 kill 时可能没恢复 termios, 输入队列会残留
        # 陈键(包括误触的 'b' -> 切 OmniMode), 先丢掉, 否则第一下按键就错位。
        termios.tcflush(fd, termios.TCIFLUSH)
    rclpy.init()

    qos = QoSProfile(depth=10)
    node = rclpy.create_node('wheeltec_keyboard')
    pub = node.create_publisher(Twist, 'cmd_vel', qos)

    if os.name != 'nt':
        # 整个运行期保持 raw, 不再每 100ms 在 raw/cooked 之间来回切:
        # 切换窗口里到达的键会先进行缓冲, 变成"一次多个字节"的突发。
        tty.setraw(fd)
        # setraw 会把输出侧的 OPOST 也关掉, print 的 '\n' 就不再转 '\r\n',
        # 终端会打出阶梯状。只把输出后处理还回来, 输入侧保持 raw。
        raw = termios.tcgetattr(fd)
        raw[1] |= termios.OPOST | termios.ONLCR
        termios.tcsetattr(fd, termios.TCSANOW, raw)

        def _on_signal(signum, frame):
            raise KeyboardInterrupt

        # 被 kill / 关终端时也要走 finally 恢复 termios, 否则终端会卡在 raw
        signal.signal(signal.SIGTERM, _on_signal)
        signal.signal(signal.SIGHUP, _on_signal)
    speed = 0.2   # 线速度 m/s（可用 w/x 动态调节）
    # 角速度 rad/s（可用 e/c 动态调节）。底盘收到多少就用多少，没有硬限幅：
    # 以前这个限幅在 cmd_vel_safety_stop_node 的 max_angular_vel=0.4 里，节点停用后
    # 手控角速度会直接按这里的值下发。0.4 与 RPP 的 rotate_to_heading_angular_vel 对齐，
    # 也是开环占空比底盘不出现过冲的保守值。
    turn  = 0.4
    x      = 0.0
    th     = 0.0
    count  = 0.0
    target_speed = 0.0
    target_turn  = 0.0
    target_HorizonMove = 0.0
    control_speed = 0.0
    control_turn  = 0.0
    control_HorizonMove = 0.0
    Omni = 0

    try:
        print(msg)
        print_vels(speed, turn)
        while(1):
            key = get_key()
            if key == 'b':
                Omni = 1 - Omni
                if Omni:
                    print("Switch to OmniMode")
                    moveBindings['.'] = [-1,-1]
                    moveBindings['m'] = [-1, 1]
                else:
                    print("Switch to CommonMode")
                    moveBindings['.'] = [-1, 1]
                    moveBindings['m'] = [-1,-1]

            if key in moveBindings.keys():
                x  = moveBindings[key][0]
                th = moveBindings[key][1]
                count = 0

            elif key in speedBindings.keys():
                speed = speed * speedBindings[key][0]
                turn  = turn  * speedBindings[key][1]
                count = 0
                print_vels(speed, turn)

            elif key == ' ' or key == 'k':
                x  = 0
                th = 0.0
                control_speed = 0.0
                control_turn  = 0.0
                control_HorizonMove   = 0.0

            else:
                count = count + 1
                if count > 4:
                    x  = 0
                    th = 0.0
                if key == '\x03':
                    break

            target_speed = speed * x
            target_turn  = turn * th
            target_HorizonMove = speed * th

            # 转弯时降低线速度，直行/倒退不变
            if th != 0:
                target_speed *= 0.7
            # 斜向键 (u/o/m/.) 再压低角速度，增大转弯半径，避免内轮停转/倒转
            if x != 0 and th != 0:
                target_turn *= 0.7

            if target_speed > control_speed:
                control_speed = min(target_speed, control_speed + 0.1)
            elif target_speed < control_speed:
                control_speed = max(target_speed, control_speed - 0.1)
            else:
                control_speed = target_speed

            if target_turn > control_turn:
                control_turn = min(target_turn, control_turn + 0.5)
            elif target_turn < control_turn:
                control_turn = max(target_turn, control_turn - 0.5)
            else:
                control_turn = target_turn

            if target_HorizonMove > control_HorizonMove:
                control_HorizonMove = min(target_HorizonMove, control_HorizonMove + 0.1)
            elif target_HorizonMove < control_HorizonMove:
                control_HorizonMove = max(target_HorizonMove, control_HorizonMove - 0.1)
            else:
                control_HorizonMove = target_HorizonMove

            twist = Twist()
            if Omni == 0:
                twist.linear.x  = control_speed
                twist.linear.y  = 0.0
                twist.linear.z  = 0.0
                twist.angular.x = 0.0
                twist.angular.y = 0.0
                twist.angular.z = control_turn
            else:
                twist.linear.x  = control_speed
                twist.linear.y  = control_HorizonMove
                twist.linear.z  = 0.0
                twist.angular.x = 0.0
                twist.angular.y = 0.0
                twist.angular.z = 0.0
            pub.publish(twist)

    except KeyboardInterrupt:
        pass

    except Exception as e:
        print(e)

    finally:
        twist = Twist()
        twist.linear.x = 0.0
        twist.linear.y = 0.0
        twist.linear.z = 0.0
        twist.angular.x = 0.0
        twist.angular.y = 0.0
        twist.angular.z = 0.0
        pub.publish(twist)

        if os.name != 'nt' and settings is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, settings)

if __name__ == '__main__':
    main()