#!/usr/bin/env python3
"""系统内存看门狗 —— 在 OOM killer 动手之前留下证据。

为什么需要它
------------
Jetson 只有 7.4GB RAM（外加 6 个 zram 设备共 3.7GB swap），而现场同时跑着
rviz2 + Nav2 + map_server + FAST-LIO + bevplace(torch CUDA) + 雷达驱动，本来就在临界点；
再叠上 VS Code/桌面（约 3GB）就会 global_oom。内核 OOM killer 在 global_oom 时挑 RSS
最大的进程杀，实测被杀的往往是**雷达驱动**（journalctl 原文：
`Out of memory: Killed process ... (rslidar_sdk_nod) anon-rss:3206668kB`），点云流一断整轮
定位就废掉，而现场只有事后翻 journalctl 才能判断是 OOM。

本节点每 period_sec 采一次样：

  * /proc/meminfo：MemTotal / MemAvailable / Swap* / Committed_AS / CmaFree
  * 关键进程 RSS（按名字子串匹配 cmdline，多进程求和）
  * 当前 RSS 最大的进程

写入 <output_dir>/log/system_memory.csv（与 fastlio_runtime_log.csv 同目录），并在
MemAvailable 过低 / swap 快用满 / 被监控进程 RSS 过大时打警告并发布状态字符串，
方便在 RViz 或终端里第一时间看到「是谁在涨」。

它只观测、不杀进程：自动 kill 会掩盖真正的增长原因，也可能杀掉不该杀的节点。
退出时会打印本轮汇总（最低 MemAvailable + 各监控进程 RSS 峰值），便于事后归因。

参数
----
  output_dir            : 日志根目录（最终写 <output_dir>/log/system_memory.csv）
  period_sec            : 采样周期（秒）
  warn_available_mb     : MemAvailable 低于此值告警
  warn_swap_used_ratio  : swap 使用率高于此比例告警（0~1）
  warn_process_rss_mb   : 被监控进程 RSS 高于此值告警
  watch_names           : 需要单独记录的进程名列表（cmdline 子串匹配）
  leak_watch_names      : 需要做「无界增长」检测的进程名（默认只盯雷达驱动）
  leak_window_samples   : 泄漏判定窗口内的采样次数（× period_sec = 窗口秒数）
  leak_growth_mb        : 窗口内 RSS 净增长超过此值才判定为泄漏
  leak_monotonic_ratio  : 窗口内单调不减的步数占比（允许小抖动）
  leak_startup_grace_sec: 启动后这段时间内不判泄漏（避开加载期爬坡）
  status_topic          : 状态字符串发布主题
  flush_each_row        : 每写一行就 flush（掉电/被杀也不丢数据）
  rss_limit_targets     : 需要做硬上限保护的进程名（cmdline 子串匹配）
  rss_limit_mb          : 上面这些进程 RSS 超过此值、**且泄漏检测判定它在持续增长**时重启它
                          （只在「确实在涨」时动手，否则稳态占用本来就高的进程会被反复回收）
  rss_limit_hard_mb     : 绝对兜底上限，不看泄漏判定：涨到这里已经离内核 global_oom 很近了
                          （实测 2.91GB 被杀），无论是否判定为泄漏都回收
  rss_limit_action      : true = 超限就 SIGTERM 该进程，让它被 launch 的 respawn 自动拉起
  rss_limit_kill_grace_sec : SIGTERM 之后等这么多秒；进程还活着就补一发 SIGKILL。
                          必须有这一发：实测 rslidar_sdk_node 收到 SIGTERM 后不退出（main 停在
                          g_cv.wait()，rclcpp 的处理器只做 context shutdown），变成「活着但
                          再也不发点云」的僵尸——respawn 等不到它死，点云话题永久断掉。
  rss_limit_avail_below_mb : MemAvailable 低于此值、且受保护进程正好是 RSS 最大那个时，
                          同样回收它——内核 global_oom 成立前先把「最容易涨、且能自愈」
                          的那个交出去，避免内核随机杀掉别的关键节点
"""

from __future__ import annotations

import os
import signal
import sys
import time
from datetime import datetime
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


def read_meminfo() -> Dict[str, float]:
    """/proc/meminfo → {key: kB}。读不到就返回空字典，绝不抛。"""
    info: Dict[str, float] = {}
    try:
        with open("/proc/meminfo", "r", encoding="ascii", errors="ignore") as handle:
            for line in handle:
                key, _, rest = line.partition(":")
                value = rest.strip().split()
                if value:
                    info[key] = float(value[0])
    except OSError:
        pass
    return info


def iter_process_rss() -> List[Tuple[int, str, str, float]]:
    """遍历 /proc，返回 [(pid, comm, cmdline, rss_mb)]。

    用 statm（单行、比 status 便宜）取 RSS，失败直接跳过——采样不能因为某个进程
    刚好退出而中断。
    """
    page_size = os.sysconf("SC_PAGE_SIZE") / (1024.0 * 1024.0)  # MB/page
    processes: List[Tuple[int, str, str, float]] = []
    try:
        entries = os.listdir("/proc")
    except OSError:
        return processes
    for entry in entries:
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            with open(f"/proc/{pid}/statm", "r", encoding="ascii") as handle:
                rss_pages = int(handle.read().split()[1])
            with open(f"/proc/{pid}/comm", "r", encoding="ascii", errors="ignore") as handle:
                comm = handle.read().strip()
            with open(f"/proc/{pid}/cmdline", "rb") as handle:
                cmdline = handle.read().replace(b"\x00", b" ").decode("utf-8", errors="ignore").strip()
        except (OSError, ValueError, IndexError):
            continue
        processes.append((pid, comm, cmdline or comm, rss_pages * page_size))
    return processes


def sanitize(name: str) -> str:
    return "".join(ch if ch.isalnum() else "_" for ch in name).strip("_").lower()


def proc_starttime_ticks(pid: int) -> Optional[int]:
    """读 /proc/<pid>/stat 的 starttime（内核 tick 数，字段 22）；读不到返回 None。

    用来判断「这个 pid 还是当初那个进程吗」：SIGTERM 之后隔几秒再回来看，pid 可能已经被
    系统回收给别的进程了，那时补 SIGKILL 就是杀错人。starttime 唯一标识一次进程启动。
    """
    try:
        with open(f"/proc/{pid}/stat", "r", encoding="ascii", errors="ignore") as handle:
            # 形如 "<pid> (<comm>) <state> <ppid> ..."，comm 可能含 ')'，故从右侧切分。
            fields = handle.read().rsplit(")", 1)[1].split()
        return int(fields[19])  # fields[0] 是 state(字段 3)，故字段 22 落在下标 19
    except (OSError, ValueError, IndexError):
        return None


def comm_matches(comm: str, target: str) -> bool:
    """按「可执行名」判断是否命中目标（用于硬上限保护这种会动手的操作）。

    不能用 cmdline 子串匹配来动手：命令行里只要出现这个名字就会被命中——实测中
    「rss_limit_targets:=['rslidar_sdk_node']」会命中看门狗自己和跑它的 shell
    （它们的 argv 里就写着这个字符串），于是它把自己杀了。comm 是内核给的可执行名
    （最长 15 字符，rslidar_sdk_node 会被截成 rslidar_sdk_nod），只认它才安全。
    """
    comm_lower = comm.lower().strip()
    target_lower = target.lower().strip()
    if not comm_lower or not target_lower:
        return False
    return comm_lower in target_lower or target_lower.startswith(comm_lower)


class SystemMemoryWatchdog(Node):
    def __init__(self) -> None:
        super().__init__("system_memory_watchdog")

        self.declare_parameter("output_dir", str(os.path.expanduser("~/.ros")))
        self.declare_parameter("period_sec", 2.0)
        self.declare_parameter("warn_available_mb", 600.0)
        self.declare_parameter("warn_swap_used_ratio", 0.9)
        # 单进程绝对阈值：rslidar 驱动会涨到 2GB+（硬上限 2200MB 回收），所以不能太低，
        # 否则一启动就误报。
        # 2026-10-31 实测把它从 1800 抬到 2000：bevplace 的合法占用随**关键帧库大小**变，
        # 132 帧的小库时代是 ~1.1GB（torch+模型+库+local_feat 缓存），换成 2585 帧的
        # 2026-10-11 那个 session 后，光是「1576MB 启动基线 + 12×20.7MB 局部特征缓存」
        # 就顶到 1890MB，于是 1800 的门限每 10s 刷一次假告警。2000 仍比驱动的 2200 硬上限
        # 低 200MB，而驱动那条路还有独立的泄漏检测（+200MB/30s 单调）兜着，所以不会漏报。
        self.declare_parameter("warn_process_rss_mb", 2000.0)
        self.declare_parameter("warn_repeat_period_sec", 10.0)
        # 无界增长（泄漏）检测：比绝对阈值更早发现「一路单调上涨、即将 OOM」的进程，
        # 只对 leak_watch_names 里的进程生效，启动后 grace 秒内不判（避开加载期爬坡）。
        self.declare_parameter("leak_watch_names", ["rslidar_sdk_node"])
        self.declare_parameter("leak_window_samples", 15)
        self.declare_parameter("leak_growth_mb", 200.0)
        self.declare_parameter("leak_monotonic_ratio", 0.85)
        self.declare_parameter("leak_startup_grace_sec", 120.0)
        self.declare_parameter(
            "watch_names",
            [
                "rslidar_sdk_node",
                "fastlio_mapping",
                "bevplace_relocalization_node",
                "rviz2",
                "map_server",
                "component_container",
                "turn_on_robot",
                "serial_connect",
            ],
        )
        self.declare_parameter("status_topic", "/fastlio_nav2/memory/status")
        self.declare_parameter("flush_each_row", True)
        # 硬上限保护（只针对 rss_limit_targets 里那几个能自愈的进程）：
        # 现场已确认雷达驱动存在无界增长（实测 +324MB/30s，单调 100%，涨到 anon-rss 2.91GB
        # 被内核 global_oom 杀），而驱动声明里已加 respawn，所以「主动回收它」是安全且划算的：
        # 掉几秒点云然后自己拉起来，而不是等内核随机挑一个大进程杀（日志里 map_server /
        # lifecycle_manager 都曾被连带杀掉，整轮定位报废）。默认只对驱动生效，别的进程依旧只告警。
        # rss_limit_mb 只在「泄漏检测也判定它在涨」时才动手（见 enforce_rss_limits）：
        # 它防的是「一路涨到 OOM」，不是「稳态就是大」。rss_limit_hard_mb 是不看判定的兜底，
        # 因为涨到 2.2GB 时再等泄漏窗口攒够证据就来不及了（内核 2.91GB 时就杀了）。
        self.declare_parameter("rss_limit_targets", ["rslidar_sdk_node"])
        self.declare_parameter("rss_limit_mb", 1400.0)
        self.declare_parameter("rss_limit_hard_mb", 2200.0)
        self.declare_parameter("rss_limit_action", True)
        self.declare_parameter("rss_limit_repeat_period_sec", 60.0)
        # SIGTERM 后的宽限期：driver 的 main 停在 g_cv.wait()，rclcpp 的默认处理器只做
        # context shutdown、不唤醒它，于是它活着但不发点云、也永不退出（respawn 不触发）。
        # 超过宽限期还活着就补 SIGKILL——宁可让它干净地死掉被 respawn 拉起，也不留一个
        # 「活着但不再发布任何数据」的进程：那会让点云话题永久断掉。
        self.declare_parameter("rss_limit_kill_grace_sec", 5.0)
        # 急性压力触发：MemAvailable 已经这么低、且受保护进程正好是当前 RSS 最大那个时，
        # 不等它涨到 rss_limit_mb 就回收——内核 OOM 是在 MemAvailable≈0 时才动手的。
        self.declare_parameter("rss_limit_avail_below_mb", 400.0)

        self.period_sec = float(self.get_parameter("period_sec").value)
        self.warn_available_mb = float(self.get_parameter("warn_available_mb").value)
        self.warn_swap_used_ratio = float(self.get_parameter("warn_swap_used_ratio").value)
        self.warn_process_rss_mb = float(self.get_parameter("warn_process_rss_mb").value)
        self.warn_repeat_period_sec = float(self.get_parameter("warn_repeat_period_sec").value)
        self.leak_watch_names: List[str] = [
            str(item) for item in self.get_parameter("leak_watch_names").value if str(item)
        ]
        self.leak_window_samples = int(self.get_parameter("leak_window_samples").value)
        self.leak_growth_mb = float(self.get_parameter("leak_growth_mb").value)
        self.leak_monotonic_ratio = float(self.get_parameter("leak_monotonic_ratio").value)
        self.leak_startup_grace_sec = float(self.get_parameter("leak_startup_grace_sec").value)
        self.watch_names: List[str] = [
            str(item) for item in self.get_parameter("watch_names").value if str(item)
        ]
        self.flush_each_row = bool(self.get_parameter("flush_each_row").value)
        self.rss_limit_targets: List[str] = [
            str(item) for item in self.get_parameter("rss_limit_targets").value if str(item)
        ]
        self.rss_limit_mb = float(self.get_parameter("rss_limit_mb").value)
        self.rss_limit_hard_mb = float(self.get_parameter("rss_limit_hard_mb").value)
        self.rss_limit_action = bool(self.get_parameter("rss_limit_action").value)
        self.rss_limit_repeat_period_sec = float(
            self.get_parameter("rss_limit_repeat_period_sec").value
        )
        self.rss_limit_kill_grace_sec = float(
            self.get_parameter("rss_limit_kill_grace_sec").value
        )
        self.rss_limit_avail_below_mb = float(
            self.get_parameter("rss_limit_avail_below_mb").value
        )
        if self.period_sec <= 0.0:
            raise ValueError("period_sec 必须大于 0")

        output_dir = os.path.expanduser(str(self.get_parameter("output_dir").value))
        log_dir = os.path.join(output_dir, "log")
        os.makedirs(log_dir, exist_ok=True)
        self.csv_path = os.path.join(log_dir, "system_memory.csv")

        # 监控列固定按 watch_names 顺序生成，列名用 name 的规范化形式。
        self.watch_columns = [f"rss_{sanitize(name)}_mb" for name in self.watch_names]
        self.header = (
            [
                "wall_time",
                "epoch_sec",
                "mem_total_mb",
                "mem_available_mb",
                "swap_total_mb",
                "swap_free_mb",
                "swap_used_ratio",
                "committed_as_mb",
                "cma_free_mb",
                "top_rss_mb",
                "top_rss_name",
            ]
            + self.watch_columns
            + ["warn"]
        )

        self.status_pub = self.create_publisher(String, str(self.get_parameter("status_topic").value), 10)
        self.csv_file = open(self.csv_path, "w", encoding="utf-8")
        self.csv_file.write(",".join(self.header) + "\n")
        if self.flush_each_row:
            self.csv_file.flush()

        self.last_warn_sec = 0.0
        self.last_warn_text = ""
        self.last_limit_action_sec = 0.0
        # 已发 SIGTERM、正在等它自己退出的进程：pid -> (SIGKILL 截止时刻, 进程名, starttime)。
        # starttime 用来防止 pid 被回收后误杀别的进程（见 proc_starttime_ticks）。
        self.pending_kills: Dict[int, Tuple[float, str, Optional[int]]] = {}
        self.warning_active = False
        self.min_available_mb = float("inf")
        self.min_available_time = ""
        self.peak_rss_mb: Dict[str, float] = {name: 0.0 for name in self.watch_names}
        self.sample_count = 0
        self.start_sec = time.time()
        self.rss_history: Dict[str, List[float]] = {}
        # 由 detect_leaks 每轮写回：名字 -> 这一轮是否判定为「持续增长」。
        # enforce_rss_limits 用它来避免「稳态占用本来就 > rss_limit_mb」的进程被反复回收。
        self.leak_flags: Dict[str, bool] = {}

        limit_text = (
            f"；硬上限保护开启：只回收 {'/'.join(self.rss_limit_targets)}，"
            f"其「RSS>{self.rss_limit_mb:.0f}MB 且判定为泄漏」或「RSS>{self.rss_limit_hard_mb:.0f}MB」"
            f"或「MemAvailable<{self.rss_limit_avail_below_mb:.0f}MB 且它是最大进程」时 SIGTERM，"
            f"{self.rss_limit_kill_grace_sec:.0f}s 后仍未退出则补 SIGKILL（靠 launch respawn 自愈）"
            if self.rss_limit_action else "；硬上限保护关闭（只告警）"
        )
        leak_names = "/".join(self.leak_watch_names) if self.leak_watch_names else "无"
        self.publish_status(f"内存看门狗已启动：每 {self.period_sec:.1f}s 采样，写入 {self.csv_path}；"
                            f"告警阈值 MemAvailable<{self.warn_available_mb:.0f}MB、"
                            f"单进程 RSS>{self.warn_process_rss_mb:.0f}MB、"
                            f"swap 使用率>{self.warn_swap_used_ratio * 100:.0f}%、"
                            f"泄漏检测对象[{leak_names}]{limit_text}")
        self.timer = self.create_timer(self.period_sec, self.sample)

    # ---------------- 上报 ----------------

    def publish_status(self, text: str) -> None:
        message = String()
        message.data = text
        self.status_pub.publish(message)

    # ---------------- 采样 ----------------

    def sample(self) -> None:
        try:
            self.sample_once()
        except Exception as error:  # noqa: BLE001 —— 看门狗自身绝不能把节点带崩
            self.get_logger().warn(f"内存采样异常（已跳过本次）：{error}")

    def excluded_pids(self) -> set:
        """自身 + 父进程链（launch / shell / 终端）+ pid 1，绝不作为监控或处置对象。

        这些进程的 argv 里往往就写着监控名单（launch 传参），按 cmdline 匹配会被误伤。
        """
        excluded = {1, os.getpid()}
        pid = os.getpid()
        for _ in range(8):
            try:
                with open(f"/proc/{pid}/stat", "r", encoding="ascii", errors="ignore") as handle:
                    # 形如 "<pid> (<comm>) <state> <ppid> ..."，comm 可能含 ')'，故从右侧切分。
                    fields = handle.read().rsplit(")", 1)[1].split()
                pid = int(fields[1])
            except (OSError, ValueError, IndexError):
                break
            if pid <= 1:
                break
            excluded.add(pid)
        return excluded

    def sample_once(self) -> None:
        now = time.time()
        wall_time = datetime.fromtimestamp(now).strftime("%Y-%m-%d_%H:%M:%S.%f")[:-3]
        meminfo = read_meminfo()
        excluded = self.excluded_pids()
        processes = [item for item in iter_process_rss() if item[0] not in excluded]

        mem_total_mb = meminfo.get("MemTotal", 0.0) / 1024.0
        mem_available_mb = meminfo.get("MemAvailable", 0.0) / 1024.0
        swap_total_mb = meminfo.get("SwapTotal", 0.0) / 1024.0
        swap_free_mb = meminfo.get("SwapFree", 0.0) / 1024.0
        swap_used_ratio = (
            (swap_total_mb - swap_free_mb) / swap_total_mb if swap_total_mb > 0.0 else 0.0
        )
        committed_as_mb = meminfo.get("Committed_AS", 0.0) / 1024.0
        cma_free_mb = meminfo.get("CmaFree", 0.0) / 1024.0

        watched: List[float] = []
        for name in self.watch_names:
            needle = name.lower()
            total_mb = sum(rss for _, comm, cmdline, rss in processes
                           if needle in cmdline.lower() or needle in comm.lower())
            watched.append(total_mb)
            self.peak_rss_mb[name] = max(self.peak_rss_mb[name], total_mb)

        top = max(processes, key=lambda item: item[3], default=(0, "-", "-", 0.0))
        top_rss_mb, top_name = top[3], (top[1] or "-")

        if mem_available_mb < self.min_available_mb:
            self.min_available_mb = mem_available_mb
            self.min_available_time = wall_time

        warnings: List[str] = []
        if mem_available_mb < self.warn_available_mb:
            warnings.append(f"MemAvailable={mem_available_mb:.0f}MB<{self.warn_available_mb:.0f}MB")
        if swap_used_ratio > self.warn_swap_used_ratio:
            warnings.append(f"swap={swap_used_ratio * 100:.0f}%")
        for name, rss_mb in zip(self.watch_names, watched):
            if rss_mb > self.warn_process_rss_mb:
                warnings.append(f"{name} RSS={rss_mb:.0f}MB>{self.warn_process_rss_mb:.0f}MB")
        rss_by_name = dict(zip(self.watch_names, watched))
        warnings.extend(self.detect_leaks(rss_by_name, now))
        warn_text = "; ".join(warnings)

        row = (
            [wall_time, f"{now:.3f}", f"{mem_total_mb:.0f}", f"{mem_available_mb:.0f}",
             f"{swap_total_mb:.0f}", f"{swap_free_mb:.0f}", f"{swap_used_ratio:.3f}",
             f"{committed_as_mb:.0f}", f"{cma_free_mb:.0f}", f"{top_rss_mb:.0f}",
             top_name.replace(",", "_")]
            + [f"{value:.0f}" for value in watched]
            + [warn_text.replace(",", ";")]
        )
        self.csv_file.write(",".join(row) + "\n")
        if self.flush_each_row:
            self.csv_file.flush()
        self.sample_count += 1

        self.emit_warnings(warn_text, mem_available_mb, wall_time, top_name, top_rss_mb,
                           list(zip(self.watch_names, watched)))
        self.enforce_rss_limits(processes, mem_available_mb, top[0])
        self.escalate_pending_kills()

    def detect_leaks(self, rss_by_name: Dict[str, float], now: float) -> List[str]:
        """检测被监控进程的「无界单调增长」（泄漏），返回告警字符串列表。

        只对 leak_watch_names 里的进程生效；启动后 leak_startup_grace_sec 秒内不判定，
        避开加载期的正常爬坡（rslidar SDK 初始化、bevplace 加载模型等）。窗口内 RSS
        净增长超过 leak_growth_mb 且绝大多数采样步单调不减，就认为是泄漏——比绝对阈值
        更早抓到「一路涨到 OOM」的进程。
        """
        flags: List[str] = []
        for name in self.leak_watch_names:
            hist = self.rss_history.setdefault(name, [])
            hist.append(rss_by_name.get(name, 0.0))
            if len(hist) > self.leak_window_samples:
                hist.pop(0)
            if len(hist) < self.leak_window_samples:
                continue
            if (now - self.start_sec) < self.leak_startup_grace_sec:
                continue
            growth = hist[-1] - hist[0]
            steps = len(hist) - 1
            nondec = sum(1 for i in range(1, len(hist)) if hist[i] >= hist[i - 1])
            ratio = nondec / steps if steps else 0.0
            # 供 enforce_rss_limits 复用：只有「确实在涨」的进程才值得主动回收，
            # 否则一旦它的稳态占用本来就高于阈值，就会陷入「回收→重启→又超限」的死循环。
            self.leak_flags[name] = bool(
                growth >= self.leak_growth_mb and ratio >= self.leak_monotonic_ratio)
            if self.leak_flags[name]:
                window_sec = self.leak_window_samples * self.period_sec
                flags.append(
                    f"LEAK {name} +{growth:.0f}MB/{window_sec:.0f}s(单调{ratio * 100:.0f}%)"
                )
        return flags

    def enforce_rss_limits(
        self,
        processes: List[Tuple[int, str, str, float]],
        mem_available_mb: float = float("inf"),
        top_pid: int = 0,
    ) -> None:
        """硬上限保护：只回收 rss_limit_targets 里的进程（SIGTERM，交给 launch 的 respawn 拉起）。

        三个触发条件，任一成立就回收：

          1) 该进程 RSS 超过 rss_limit_mb（默认 1400MB）**且**泄漏检测判定它确实在涨——
             雷达驱动的泄漏实测 +324MB/30s，涨到 2.9GB 就被内核 global_oom 杀掉，这里在它
             涨到 1.4GB 时就先动手。要求「判定为涨」是为了不误伤稳态占用本来就大的进程：
             单看绝对阈值的话，一个合法占 1.5GB 的驱动会被「回收→重启→又超限」反复折腾。
             名字必须同时出现在 leak_watch_names 里，否则这个条件永远不会成立（只有条件 2/3 生效）；
          2) 该进程 RSS 超过 rss_limit_hard_mb（默认 2200MB）——不看泄漏判定的兜底：涨到这里
             已经离内核动手（实测 2.91GB）没多远了，等泄漏窗口攒够证据就来不及了；
          3) MemAvailable 低于 rss_limit_avail_below_mb（默认 400MB）**且**该进程正好是当前
             RSS 最大的那个——内核是在 MemAvailable≈0 时才挑最大的杀，这里提前把「最容易涨、
             又一定能自愈」的那个交出去，保住 map_server / lifecycle_manager 等别被连带杀掉。

        安全边界：动手对象用 comm（内核给的可执行名）匹配，绝不用 cmdline 子串——命令行里
        写着目标名字的看门狗自己/它的 shell 曾经被误杀过（见 comm_matches 注释）。

        动作是两步：先 SIGTERM，把它记进 pending_kills；宽限期到点还没退出就补 SIGKILL
        （见 escalate_pending_kills）。只有 SIGTERM 是不够的——雷达驱动收到它不会退出。
        """
        if not self.rss_limit_action or not self.rss_limit_targets:
            return
        now = time.time()
        for name in self.rss_limit_targets:
            hits = [
                (pid, rss)
                for pid, comm, cmdline, rss in processes
                if comm_matches(comm, name)
            ]
            if not hits:
                continue
            total_mb = sum(rss for _, rss in hits)
            # 条件 1 必须同时满足「超阈值」和「泄漏判定为真」，见 docstring 里的理由。
            over_rss = total_mb > self.rss_limit_mb and self.leak_flags.get(name, False)
            over_hard = total_mb > self.rss_limit_hard_mb
            over_pressure = (
                mem_available_mb < self.rss_limit_avail_below_mb
                and any(pid == top_pid for pid, _ in hits)
            )
            if not (over_rss or over_hard or over_pressure):
                continue
            if (now - self.last_limit_action_sec) < self.rss_limit_repeat_period_sec:
                continue
            self.last_limit_action_sec = now
            pids = [pid for pid, _ in hits]
            if over_hard:
                reason = (
                    f"RSS={total_mb:.0f}MB 超过绝对兜底上限 {self.rss_limit_hard_mb:.0f}MB"
                    "（已逼近内核 global_oom 的动手区间）"
                )
            elif over_rss:
                reason = (
                    f"RSS={total_mb:.0f}MB 超过 {self.rss_limit_mb:.0f}MB 且判定为持续增长"
                )
            else:
                reason = (
                    f"MemAvailable={mem_available_mb:.0f}MB 低于 {self.rss_limit_avail_below_mb:.0f}MB "
                    f"且它是当前 RSS 最大进程（{total_mb:.0f}MB）"
                )
            message = (
                f"内存硬上限：{name} {reason}，发送 SIGTERM 让其重启（pids={pids}）；"
                f"{self.rss_limit_kill_grace_sec:.0f}s 后仍未退出会补 SIGKILL。"
                "点云会中断数秒后由 launch 的 respawn 自动恢复；"
                "这是为了抢在内核 global_oom 随机杀进程之前回收它。"
            )
            self.publish_status("memory_limit_kill " + message)
            self.get_logger().error(message)
            for pid in pids:
                try:
                    os.kill(pid, signal.SIGTERM)
                except OSError as error:
                    self.get_logger().warn(f"重启 {name}(pid={pid}) 失败：{error}")
                    continue
                # 记下来等宽限期：SIGTERM 对它可能无效（见 rss_limit_kill_grace_sec 说明）。
                self.pending_kills[pid] = (
                    now + self.rss_limit_kill_grace_sec, name, proc_starttime_ticks(pid))

    def escalate_pending_kills(self) -> None:
        """SIGTERM 宽限期到了还没死的，补一发 SIGKILL。

        为什么必须补：rslidar_sdk_node 的 main 在 rclcpp::init 之后被 rclcpp 默认信号处理器
        接管，收到 SIGTERM 只做 context shutdown（发布器全废、点云/IMU 归零），但进程停在
        g_cv.wait() 永不退出 —— launch 的 respawn 等不到它退出，话题就永久断掉。现场日志：
        `内存硬上限：rslidar_sdk_node RSS=1410MB ... 发送 SIGTERM` 紧跟一行
        `[rslidar_sdk_node-2] [rclcpp]: signal_handler(SIGINT/SIGTERM)`，此后 RSS 冻结在 1412MB、
        /rslidar_points 与 /rslidar_imu_data 同时归零、再也没恢复。
        （驱动侧已修：init 后注册 on_shutdown 唤醒等待；这一发是兜底，防止别的进程/旧二进制
        出现同样「不理会 SIGTERM」的行为。）
        """
        if not self.pending_kills:
            return
        now = time.time()
        for pid, (deadline, name, starttime) in list(self.pending_kills.items()):
            current_starttime = proc_starttime_ticks(pid)
            if current_starttime is None:
                del self.pending_kills[pid]  # 已经退出，respawn 会把它拉起来
                continue
            if starttime is not None and current_starttime != starttime:
                # pid 被系统回收给别的进程了，绝不能杀，也不再跟踪。
                del self.pending_kills[pid]
                continue
            if now < deadline:
                continue
            del self.pending_kills[pid]
            message = (
                f"内存硬上限：{name}(pid={pid}) 收到 SIGTERM 后 {self.rss_limit_kill_grace_sec:.0f}s "
                "仍未退出（典型原因：进程停在 rclcpp 默认信号处理器的 shutdown 之后不返回，"
                "活着但不再发布任何数据），补发 SIGKILL 让 launch 的 respawn 能拉起它。"
            )
            self.publish_status("memory_limit_kill " + message)
            self.get_logger().error(message)
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError as error:
                self.get_logger().warn(f"补杀 {name}(pid={pid}) 失败：{error}")

    def emit_warnings(
        self,
        warn_text: str,
        mem_available_mb: float,
        wall_time: str,
        top_name: str,
        top_rss_mb: float,
        watched: List[Tuple[str, float]],
    ) -> None:
        now = time.time()
        if warn_text:
            changed = warn_text != self.last_warn_text
            if changed or (now - self.last_warn_sec) >= self.warn_repeat_period_sec:
                self.last_warn_sec = now
                self.last_warn_text = warn_text
                self.warning_active = True
                detail = "，".join(f"{name}={rss:.0f}MB" for name, rss in watched if rss > 0.0)
                message = (
                    f"内存告警：{warn_text}；MemAvailable={mem_available_mb:.0f}MB，"
                    f"当前最大进程 {top_name}={top_rss_mb:.0f}MB；监控进程：{detail}。"
                    "注意：global_oom 时内核会杀掉 RSS 最大的进程（实测常是雷达驱动），"
                    "请尽快降低占用（关掉车上的 VS Code/RViz，或缩短本轮运行）。"
                )
                self.publish_status("memory_warn " + message)
                self.get_logger().warn(message)
            return

        if self.warning_active:
            self.warning_active = False
            self.last_warn_text = ""
            message = f"内存告警解除：MemAvailable={mem_available_mb:.0f}MB，swap 已回落。"
            self.publish_status("memory_ok " + message)
            self.get_logger().info(message)

    # ---------------- 退出汇总 ----------------

    def destroy_node(self) -> bool:
        try:
            if self.sample_count > 0:
                peaks = "，".join(
                    f"{name}={rss:.0f}MB" for name, rss in self.peak_rss_mb.items() if rss > 0.0
                )
                summary = (
                    f"内存看门狗汇总：采样 {self.sample_count} 次，最低 MemAvailable="
                    f"{self.min_available_mb:.0f}MB（{self.min_available_time}）；RSS 峰值：{peaks}；"
                    f"数据见 {self.csv_path}"
                )
                # rclpy 关闭后默认日志处理器已被卸载，get_logger() 的输出会消失；
                # 收尾汇总必须直接写 stderr，否则 Ctrl+C 后什么都看不到。
                # rclpy 关闭后默认日志处理器已卸载、rosout 发布器也失效，再用
                # get_logger()/publish 只会刷 "publisher's context is invalid" 噪音，
                # 所以这里只走 stderr 打印。
                print(f"[{self.get_name()}] {summary}", file=sys.stderr, flush=True)
                if rclpy.ok():
                    self.get_logger().info(summary)
                    self.publish_status("memory_summary " + summary)
            self.csv_file.flush()
            self.csv_file.close()
        except Exception:  # noqa: BLE001
            pass
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node: Optional[SystemMemoryWatchdog] = None
    try:
        node = SystemMemoryWatchdog()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # launch 停止 / timeout 发 SIGTERM 时 rclpy 会抛 ExternalShutdownException，
        # 不是错误：照常走 finally 打印统计收尾，别让节点以「已退出(错误)」的样子死掉。
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
