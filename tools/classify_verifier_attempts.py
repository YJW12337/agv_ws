#!/usr/bin/env python3
"""把 BEVPlace verifier 的每次尝试分类，回答「这次为什么没成/为什么成」。

用法:
    python3 tools/classify_verifier_attempts.py ~/.ros/log/bevplace_registration_verifier_node_*.log
    python3 tools/classify_verifier_attempts.py --since 2026-11-16 <logs...>

分类（按优先级，先命中先算）:
    wrong_place          no_verified_candidate 且 jump_xy > 3 m  → 检索给到的是别处
    poor_match           no_verified_candidate 且 jump 不大      → 位置对但配准不收敛
    degraded_scene       被采纳但 overlap < 0.55                 → 场景与地图不符（货物动了）
    weak_match           被采纳但 fitness > 1.0                  → 勉强通过
    gate_rate            匹配通过、被「修正量合理性门」拒
    gate_quality         匹配通过、被行进中质量门拒
    gate_consistency     匹配通过、被一致性/互证门拒
    superseded           被后来的采纳取代（时序问题，无害）
    good                 被采纳且 fitness<=0.8 且 overlap>=0.6

输出:
    ① 每个日志一张分类计数表 + 该类的 fitness/overlap 中位
    ② 同一日志内、间隔 <15 s 的两次尝试的 dyaw 分歧（衡量航向不确定性）
"""
import argparse
import collections
import datetime
import glob
import os
import re
import statistics


def parse(path):
    out = []
    for line in open(path, errors="replace"):
        if "bevplace_verifier" not in line:
            continue
        m = re.search(r"\[(\d+\.\d+)\]", line)
        if not m:
            continue
        ts = float(m.group(1))
        if " accept" in line:
            kind = "accept"
        elif "reject" in line:
            kind = "reject"
        else:
            continue
        fit = re.search(r"fitness=([\d.]+)", line)
        ov = re.search(r"overlap=([\d.]+)", line)
        jump = re.search(r"jump_xy_m=(-?[\d.]+)", line)
        dy = (re.search(r"dyaw_applied=(-?[\d.]+)", line) or
              re.search(r" dyaw=(-?[\d.]+)deg", line))
        why = re.search(r"reject (\w+)", line)
        out.append(dict(
            ts=ts, kind=kind,
            reason=why.group(1) if why else ("accept" if kind == "accept" else "?"),
            fit=float(fit.group(1)) if fit else None,
            ov=float(ov.group(1)) if ov else None,
            jump=float(jump.group(1)) if jump else None,
            dy=float(dy.group(1)) if dy else None))
    out.sort(key=lambda r: r["ts"])
    return out


def classify(r):
    if r["kind"] == "accept":
        if r["ov"] is not None and r["ov"] < 0.55:
            return "degraded_scene"
        if r["fit"] is not None and r["fit"] > 1.0:
            return "weak_match"
        return "good"
    reason = r["reason"]
    if reason == "no_verified_candidate":
        if r["jump"] is not None and r["jump"] > 3.0:
            return "wrong_place"
        return "poor_match"
    if reason == "superseded_verdict":
        return "superseded"
    if reason == "dyaw_rate_outlier":
        return "gate_rate"
    if reason in ("running_quality", "sparse_source"):
        return "gate_quality"
    if reason.startswith("running_"):
        return "gate_consistency"
    return "other:" + reason


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--since")
    a = ap.parse_args()
    since = (datetime.datetime.strptime(a.since, "%Y-%m-%d")
             if a.since else None)
    files = []
    for pat in a.logs:
        files.extend(glob.glob(os.path.expanduser(pat)))
    files = sorted(set(files), key=os.path.getmtime)
    if since:
        files = [f for f in files if datetime.datetime.fromtimestamp(os.path.getmtime(f)) >= since]

    total = collections.Counter()
    print("%-22s %6s %6s %6s %6s %6s %6s" % (
        "日志(时间)", "good", "wrong", "poor", "scene", "gate", "次/采纳"))
    for f in files:
        ev = parse(f)
        if not ev:
            continue
        c = collections.Counter(classify(r) for r in ev)
        total.update(c)
        acc = sum(1 for r in ev if r["kind"] == "accept")
        t0 = datetime.datetime.fromtimestamp(ev[0]["ts"]).strftime("%m-%d %H:%M")
        print("%-22s %6d %6d %6d %6d %6d   %d/%d" % (
            t0, c.get("good", 0), c.get("wrong_place", 0), c.get("poor_match", 0),
            c.get("degraded_scene", 0) + c.get("weak_match", 0),
            c.get("gate_rate", 0) + c.get("gate_quality", 0) + c.get("gate_consistency", 0),
            len(ev), acc))
        # 同地航向分歧
        dys = [r for r in ev if r["dy"] is not None]
        diffs = [abs(b["dy"] - a2["dy"]) for a2, b in zip(dys, dys[1:])
                 if 0 < b["ts"] - a2["ts"] < 15]
        if diffs:
            print("      └ 15s 内两次 dyaw 分歧: 中位 %.1f° 最大 %.1f° (n=%d)" % (
                statistics.median(diffs), max(diffs), len(diffs)))

    print("\n合计 %d 次尝试：" % sum(total.values()))
    for k, v in total.most_common():
        print("   %-18s %6d  (%.0f%%)" % (k, v, 100.0 * v / max(sum(total.values()), 1)))


if __name__ == "__main__":
    main()
