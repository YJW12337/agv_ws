#!/usr/bin/env python3
"""从 path_follower 导航日志估「行驶状态下的 yaw 陀螺零偏」。

原理：直行且控制器不要求转向时（vx>0.15、|wz|<0.02、|θe|<2°），真实 yaw 角速度
近似为 0，所以这段时间 gyro_wz 的均值就是残余零偏（电机运转、有负载时的值，
比静置采样更接近实际导航工况）。

用法:
    python3 tools/gyro_bias_from_navlog.py mapping_sessions/导航log/nav_follow_xxx.log

换算（与 imu_republish 的关系）:
    日志里 gyro_wz = raw_y*1.046 - gyro_bias_follower,  gyro_bias_follower = -0.004804
    FAST-LIO 吃的是 raw_y*1.046 - gyro_bias_z,          gyro_bias_z       = -0.004941
    → 校准流里的残余 = mean(gyro_wz) + (-0.004941 + 0.004804)
    → 建议新值 gyro_bias_z = 旧值 + 残余
"""
import sys, statistics

BIAS_FOLLOWER = -0.004804      # path_follower 的 gyro_bias 参数
# 从 imu_republish.yaml 读当前 gyro_bias_z（读不到就退回旧值）
def _read_bias_imu():
    import re, os
    for cand in ("src/fastlio_nav2_localization/config/imu_republish.yaml",
                 os.path.expanduser("~/cleaner/src/fastlio_nav2_localization/config/imu_republish.yaml")):
        if os.path.exists(cand):
            for line in open(cand, errors="replace"):
                s = line.strip()
                if s.startswith("gyro_bias_z:"):
                    try:
                        return float(s.split(":")[1].split("#")[0])
                    except ValueError:
                        pass
    return -0.004941
BIAS_IMU = _read_bias_imu()
VX_MIN, WZ_MAX, TE_MAX_DEG = 0.15, 0.02, 2.0

def main(path):
    vals = []
    for line in open(path, errors="replace"):
        if line.startswith("#"):
            continue
        c = line.strip().split(",")
        if len(c) < 18 or ":" not in c[0]:
            continue
        try:
            te, vx, wz, g = float(c[6]), float(c[11]), float(c[12]), float(c[17])
        except ValueError:
            continue
        if g != g:                      # nan
            continue
        if vx > VX_MIN and abs(wz) < WZ_MAX and abs(te) < TE_MAX_DEG:
            vals.append(g)
    if len(vals) < 200:
        print(f"样本太少（{len(vals)}），换个跑得久的日志或放宽条件")
        return
    n = len(vals)
    mean = statistics.mean(vals)
    sd = statistics.pstdev(vals)
    se = sd / (n ** 0.5)
    # calibrated = gyro_wz + BIAS_FOLLOWER - BIAS_IMU
    residual = mean + (BIAS_FOLLOWER - BIAS_IMU)      # 校准流里的残余 rad/s
    heading_deg_90m = residual * 57.2958 * (90.0 / 0.3)      # 90m 累计航向漂移（度）
    lateral_m_90m = 90.0 * abs(0.5 * residual * (90.0 / 0.3))  # 半程按线性算的横向偏移
    print(f"文件      : {path}")
    print(f"直行样本  : n={n}  ({n/20.0:.0f} s 等效，20Hz)")
    print(f"gyro_wz   : 均值 {mean:+.6f} rad/s ({mean*57.2958:+.4f} °/s)  std {sd*57.2958:.3f} °/s")
    print(f"标准误    : ±{se*57.2958:.4f} °/s   ({'显著' if abs(mean) > 2*se else '不显著，±2σ 内可视为 0'})")
    print(f"校准流残余: {residual:+.6f} rad/s ({residual*57.2958:+.4f} °/s)")
    print(f"90m 直线  : 航向累计 {heading_deg_90m:+.1f}°，末端横向约 {lateral_m_90m:.1f} m（0.3m/s 计）")
    print(f"建议      : gyro_bias_z = {mean + BIAS_FOLLOWER:+.6f}   (现值 {BIAS_IMU:+.6f})")
    if abs(mean) <= 2 * se:
        print("            ↑ 不显著，别改；这点量级交给 FAST-LIO 的在线 bg 估计即可")

if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "")
