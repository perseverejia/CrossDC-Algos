#!/usr/bin/env python3
"""
CrossDC-Algos workload algorithm runner(平台版精简)。

与旧版相同的命令行接口:
    python3 examples/CrossDC-Algos/scripts/run_single_workload_algo.py 1 DCQCN

相对旧版的差异:
  - 配置文件默认 examples/CrossDC-Algos/config/platform.txt(--config 可覆盖);
  - FCT / 查询流 FCT / 瓶颈队列 / 吞吐量 / TXRATE 由主函数自动落盘到
    results/{fct,bottleneck_queue_length,throughput,txrate}/,
    文件名 tag = {algo}_{cdf}_load{L},无需再传 --fctOutputFile 等参数;
  - stdout 全量重定向到 results/dump/algo_cc{cc}_load{tag}.log(排查用);
  - 仿真结束后打印查询流 FCT 统计与各结果文件清单(不再从 stdout 提取画图,
    直接解析落盘文件,后续绘图脚本可指向这些文件)。
"""

import argparse
import os
import re
import statistics
import subprocess

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

# 脚本位置: examples/CrossDC-Algos/scripts/run_single_workload_algo.py
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
CROSSDC_ALGOS_DIR = os.path.dirname(SCRIPT_DIR)            # examples/CrossDC-Algos
NS3_DIR = os.path.dirname(os.path.dirname(CROSSDC_ALGOS_DIR))  # ns-3.39
DEFAULT_CONFIG = "examples/CrossDC-Algos/config/platform.txt"
DUMP_DIR = os.path.join(CROSSDC_ALGOS_DIR, "results", "dump")
RESULTS_DIR = os.path.join(CROSSDC_ALGOS_DIR, "results")
BINARY = os.path.join(NS3_DIR, "build/examples/CrossDC-Algos/ns3.39-crossDC-evaluation-workload-optimized")


def load_tag(value):
    """LOAD 值 -> dump 文件名 tag:0/0.0 -> 0pct,0.2 -> 20pct,0.15 -> 15pct"""
    try:
        percent = float(value) * 100
    except (TypeError, ValueError):
        return str(value).replace(".", "p")
    if percent.is_integer():
        return f"{int(percent)}pct"
    return f"{percent:g}pct".replace(".", "p")


def read_config_value(content, key, default=None):
    pattern = rf"^\s*{re.escape(key)}\s+(\S+)"
    match = re.search(pattern, content, re.MULTILINE)
    return match.group(1) if match else default


def resolve_ns3_path(path):
    """相对路径按 ns-3.39 工作目录解析(与仿真进程 cwd 一致)"""
    return path if os.path.isabs(path) else os.path.join(NS3_DIR, path)


def cdf_base_name(cdf_path):
    if not cdf_path:
        return "unknown"
    return os.path.splitext(os.path.basename(cdf_path))[0].lower()


def analyze_query_flow_fct(query_fct_file):
    """打印查询流 FCT 表格与统计(跨域/域内分组)。"""
    if not os.path.exists(query_fct_file):
        print(f"Query flow FCT file not found: {query_fct_file}")
        return

    print(f"\n{'=' * 80}")
    print("Query Flow FCT Analysis")
    print(f"{'=' * 80}")
    print(f"File: {query_fct_file}\n")

    flows = []
    with open(query_fct_file, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("#"):
                continue
            parts = line.strip().split()
            if len(parts) >= 8:
                flows.append({
                    "src": int(parts[0]), "dst": int(parts[1]),
                    "pg": int(parts[2]), "dport": int(parts[3]),
                    "size": int(parts[4]), "start_ns": int(parts[5]),
                    "fct_ns": int(parts[6]), "is_cross_dc": int(parts[7]),
                })

    if not flows:
        print("No query flows found!")
        return

    print(f"{'No.':<6} {'Src':<8} {'Dst':<8} {'Dport':<8} {'Size(MB)':<10} {'FCT(ms)':<12} {'Cross-DC':<10}")
    print("-" * 70)
    for idx, flow in enumerate(flows, 1):
        print(f"{idx:<6} {flow['src']:<8} {flow['dst']:<8} {flow['dport']:<8} "
              f"{flow['size'] / (1024 * 1024):<10.2f} {flow['fct_ns'] / 1e6:<12.3f} "
              f"{'Yes' if flow['is_cross_dc'] else 'No':<10}")

    fct_ms = [fl["fct_ns"] / 1e6 for fl in flows]
    cross = [fl["fct_ns"] / 1e6 for fl in flows if fl["is_cross_dc"] == 1]
    intra = [fl["fct_ns"] / 1e6 for fl in flows if fl["is_cross_dc"] == 0]

    def stat(vals):
        if not vals:
            return "n/a"
        svals = sorted(vals)
        p = lambda q: svals[min(len(svals) - 1, int(round(q * (len(svals) - 1))))]
        return (f"avg={statistics.mean(vals):.3f} ms, min={min(vals):.3f} ms, "
                f"max={max(vals):.3f} ms, p50={p(0.5):.3f} ms, p95={p(0.95):.3f} ms, "
                f"p99={p(0.99):.3f} ms")

    print(f"\nStatistics: total={len(flows)}, cross_dc={len(cross)}, intra_dc={len(intra)}")
    print(f"  All  FCT: {stat(fct_ms)}")
    if cross:
        print(f"  Cross FCT: {stat(cross)}")
    if intra:
        print(f"  Intra FCT: {stat(intra)}")
    print(f"{'=' * 80}\n")


def file_summary(path, max_lines=3):
    """返回文件行数与前几行预览(跳过 # 注释)。"""
    if not os.path.exists(path):
        return "  (missing)"
    data_lines = 0
    preview = []
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            if line.startswith("#"):
                continue
            if not line.strip():
                continue
            data_lines += 1
            if len(preview) < max_lines:
                preview.append(line.rstrip())
    out = [f"  data lines: {data_lines}"]
    out += [f"  | {p}" for p in preview]
    return "\n".join(out)


def main():
    parser = argparse.ArgumentParser(
        description="Run one workload simulation for a single CC algorithm.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="examples:\n"
               "  python3 examples/CrossDC-Algos/scripts/run_single_workload_algo.py 1 DCQCN\n"
               "  python3 examples/CrossDC-Algos/scripts/run_single_workload_algo.py 3 HPCC --topology examples/CrossDC-Algos/config/topology/topology-motivation.txt\n"
               "  python3 examples/CrossDC-Algos/scripts/run_single_workload_algo.py 17 ePFC\n")
    parser.add_argument("ccMode", type=int, help="CC algorithm mode(1=DCQCN 3=HPCC 4=PowerTCP 7=TIMELY 10=DCTCP 17=ePFC)")
    parser.add_argument("algo_name", type=str, help="Algorithm name tag(e.g., DCQCN/HPCC/TIMELY)")
    parser.add_argument("--randomSeed", type=int, default=7, help="Random seed (default: 7)")
    parser.add_argument("--timeout", type=int, default=600, help="Simulation timeout in seconds (default: 600)")
    parser.add_argument("--config", type=str, default=DEFAULT_CONFIG,
                        help="Config file path relative to ns-3.39 (default: examples/CrossDC-Algos/config/platform.txt)")
    parser.add_argument("--topology", type=str, default=None,
                        help="Override TOPOLOGY_FILE in config (relative to ns-3.39)")
    parser.add_argument("--query-flow", type=str, default=None,
                        help="Override QUERY_FLOW_FILE in config (relative to ns-3.39)")
    parser.add_argument("--no-build", action="store_true", help="Skip ./ns3 build before running")
    parser.add_argument("--no-plot", action="store_true", help="Skip plot generation")
    args = parser.parse_args()

    algo = args.algo_name.lower()

    print(f"\n{'=' * 80}")
    print(f"Simulation: {args.algo_name} (ccMode={args.ccMode})")
    print(f"{'=' * 80}\n")

    # 读配置:LOAD/CDF 用于结果 tag(与主函数 resultTag 命名规则一致)
    config_path = resolve_ns3_path(args.config)
    with open(config_path, "r", encoding="utf-8") as f:
        content = f.read()
    load = read_config_value(content, "LOAD", "0")
    cdf_base = cdf_base_name(read_config_value(content, "CDF_FILE_NAME", ""))
    try:
        load_str = f"{float(load):.2f}"
    except ValueError:
        load_str = str(load)
    suffix = f"{algo}_{cdf_base}_load{load_str}"

    # 主函数自动命名的结果文件(与 resultTag 规则严格一致)
    result_files = {
        "FCT(全部流)": os.path.join(RESULTS_DIR, "fct", f"fct_{suffix}.txt"),
        "FCT(查询流)": os.path.join(RESULTS_DIR, "fct", f"query-flow-{algo}.txt"),
        "瓶颈队列": os.path.join(RESULTS_DIR, "bottleneck_queue_length", f"bottleneck_{suffix}.txt"),
        "吞吐量": os.path.join(RESULTS_DIR, "throughput", f"throughput_{suffix}.txt"),
        "TXRATE": os.path.join(RESULTS_DIR, "txrate", f"txrate_{suffix}.txt"),
    }

    os.makedirs(DUMP_DIR, exist_ok=True)
    log_file = os.path.join(DUMP_DIR, f"algo_cc{args.ccMode}_load{load_tag(load)}.log")

    # 1) 构建
    if not args.no_build:
        print("Building crossDC-evaluation-workload...")
        with open(log_file, "w", encoding="utf-8") as log:
            subprocess.run(["./ns3", "build", "crossDC-evaluation-workload"], cwd=NS3_DIR,
                           stdout=log, stderr=subprocess.STDOUT, check=True)

    # 2) 运行(stdout -> dump log)
    # PFC 输出也归位到 results/pfc/(主函数支持 --pfcOutputFile)
    pfc_out = f"examples/CrossDC-Algos/results/pfc/pfc_{suffix}.txt"
    cmd = [
        BINARY,
        f"--conf={args.config}",
        f"--algorithm={args.ccMode}",
        f"--randomSeed={args.randomSeed}",
        f"--pfcOutputFile={pfc_out}",
    ]
    if args.topology:
        cmd.append(f"--topologyFile={args.topology}")
        print(f"Topology override: {args.topology}")
    if args.query_flow:
        cmd.append(f"--queryFlowFile={args.query_flow}")
        print(f"Query flow override: {args.query_flow}")

    print("Running workload simulation...")
    with open(log_file, "a", encoding="utf-8") as log:
        subprocess.run(cmd, cwd=NS3_DIR, stdout=log, stderr=subprocess.STDOUT,
                       timeout=args.timeout, check=True)

    log_size = os.path.getsize(log_file)
    print(f"Simulation complete, dump log: {log_file} ({log_size / 1024:.1f}KB)\n")

    # 3) 结果摘要:控制台输出与 results/analysis/analysis_{algo}_cc{cc}_load{tag}.txt 双写
    ANALYSIS_DIR = os.path.join(RESULTS_DIR, "analysis")
    os.makedirs(ANALYSIS_DIR, exist_ok=True)
    analysis_file = os.path.join(
        ANALYSIS_DIR, f"analysis_{algo}_cc{args.ccMode}_load{load_tag(load)}.txt")

    lines = []

    def emit(line=""):
        print(line)
        lines.append(line)

    # ---- 解析落盘数据(数据源 = results/ 下文件,不再依赖 stdout) ----
    tp_series = {}  # (sport,dport) -> {times(ms), rates(Gbps), src, dst}
    tp_re = re.compile(r"\[FLOW TP\] Src (\d+) Dst (\d+) pg (\d+) sport (\d+) dport (\d+) "
                       r"throughput ([\d.eE+\-]+) time ([\d.eE+\-]+)")
    if os.path.exists(result_files["吞吐量"]):
        with open(result_files["吞吐量"], "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                m = tp_re.search(line)
                if not m:
                    continue
                key = (int(m.group(4)), int(m.group(5)))
                s = tp_series.setdefault(key, {"times": [], "rates": [],
                                               "src": int(m.group(1)), "dst": int(m.group(2))})
                s["times"].append(float(m.group(7)) * 1000)
                s["rates"].append(float(m.group(6)) / 1e9)  # C++ 打印的是 bps，除以 1e9 转为 Gbps 数值

    tx_series = {}  # (sport,dport) -> {times(ms), rates(Gbps), target(Gbps), host}
    tx_re = re.compile(r"\[TX RATE\] Host (\d+) sip (\d+) dip (\d+) sport (\d+) dport (\d+) pg (\d+) "
                       r"txRate ([\d.eE+\-]+)bps rt ([\d.eE+\-]+)bps t (\d+)ns")
    if os.path.exists(result_files["TXRATE"]):
        with open(result_files["TXRATE"], "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                m = tx_re.search(line)
                if not m:
                    continue
                key = (int(m.group(4)), int(m.group(5)))
                s = tx_series.setdefault(key, {"times": [], "rates": [], "target": [],
                                               "host": int(m.group(1)),
                                               "src": None, "dst": None})
                s["times"].append(int(m.group(9)) / 1e6)
                s["rates"].append(float(m.group(7)) / 1e9)
                s["target"].append(float(m.group(8)) / 1e9)

    bn_series = None  # 瓶颈队列: {times(ms), q(KB), sw, port}
    if os.path.exists(result_files["瓶颈队列"]):
        times, queues, sw_cnt = [], [], {}
        with open(result_files["瓶颈队列"], "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                parts = line.split()
                if len(parts) != 4:
                    continue
                times.append(int(parts[0]) / 1e6)
                sw_cnt[(int(parts[1]), int(parts[2]))] = sw_cnt.get((int(parts[1]), int(parts[2])), 0) + 1
                queues.append(int(parts[3]) / 1024.0)
        if times:
            bn_series = {"times": times, "queues": queues,
                         "sw": max(sw_cnt, key=sw_cnt.get)}

    # dport -> (src,dst) 映射(查询流文件首行 = 流数;用于 TX RATE 图标签)
    qf_path = args.query_flow or read_config_value(content, "QUERY_FLOW_FILE", "")
    qf_dport_map = {}
    if qf_path:
        qf_full = resolve_ns3_path(qf_path)
        if os.path.exists(qf_full):
            with open(qf_full, "r", encoding="utf-8", errors="replace") as qf:
                try:
                    n_qf = int(qf.readline().split()[0])
                except (ValueError, IndexError):
                    n_qf = 0
                for _ in range(n_qf):
                    parts = qf.readline().split()
                    if len(parts) >= 4:
                        qf_dport_map[int(parts[3])] = (int(parts[0]), int(parts[1]))
    for key, s in tx_series.items():
        if key[1] in qf_dport_map:
            s["src"], s["dst"] = qf_dport_map[key[1]]

    # ---- dump log 辅助统计(workload 汇总 / 丢包;基线无 [DCQCN_QLEN]/[DROP_STATS] 时自然为空) ----
    totals = {"flow": None, "query": None, "background": None}
    drop_node_packets, drop_node_bytes = {}, {}
    with open(log_file, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            m = re.search(r"Total flows?:\s+(\d+)", line, re.IGNORECASE)
            if m:
                totals["flow"] = int(m.group(1))
            m = re.search(r"Completion target:\s+(\d+)", line)
            if m:
                totals["query"] = int(m.group(1))
            m = re.search(r"Background workload complete\.\s+(\d+) flows", line)
            if m:
                totals["background"] = int(m.group(1))
            if "[DROP_STATS]" in line:
                m = re.search(r"node=(\d+) drop_packets=(\d+) drop_bytes=(\d+)", line)
                if m and int(m.group(2)) > 0:
                    drop_node_packets[int(m.group(1))] = drop_node_packets.get(int(m.group(1)), 0) + int(m.group(2))
                    drop_node_bytes[int(m.group(1))] = drop_node_bytes.get(int(m.group(1)), 0) + int(m.group(3))

    # 全部流 FCT(fct 文件:0bIP dip sport dport size start fct ... ;IP 第 2 字节 = DC 号)
    fct_ms_all, intra_fct_ms = [], []
    if os.path.exists(result_files["FCT(全部流)"]):
        with open(result_files["FCT(全部流)"], "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                parts = line.split()
                if len(parts) < 7 or parts[0].startswith("#"):
                    continue
                try:
                    fv = float(parts[6]) / 1e6
                except ValueError:
                    continue
                fct_ms_all.append(fv)
                if len(parts) >= 9 and parts[0].startswith("0b"):
                    try:
                        sip, dip = int(parts[0], 16), int(parts[1], 16)
                        if (sip >> 16 & 0xFF) == (dip >> 16 & 0xFF):
                            intra_fct_ms.append(fv)
                    except ValueError:
                        pass

    # PFC 统计(type: 0/1 对端通知;2=PAUSE;3=RESUME)
    pfc_pause, pfc_resume, pfc_by_sw = 0, 0, {}
    pfc_path = resolve_ns3_path(pfc_out)
    if os.path.exists(pfc_path):
        with open(pfc_path, "r", encoding="utf-8", errors="replace") as pf:
            for line in pf:
                parts = line.split()
                if len(parts) == 5:
                    ptype = int(parts[4])
                    if ptype == 2:
                        pfc_pause += 1
                        pfc_by_sw[parts[1]] = pfc_by_sw.get(parts[1], 0) + 1
                    elif ptype == 3:
                        pfc_resume += 1

    # ---- 控制台 + analysis 双写(段落结构与旧版一致) ----
    emit(f"{'=' * 80}")
    emit(f"Statistics - {args.algo_name} (ccMode={args.ccMode})")
    emit(f"{'=' * 80}")
    emit(f"Total background flow: {totals['background']}  Total flow: {totals['flow']}  Total Query: {totals['query']}")
    emit(f"Active receiver-side flows: {len(tp_series)}")

    emit(f"\n{'=' * 80}")
    emit("Bottleneck Queue Statistics (monitor_bottleneck_queue: max non-DCI queue)")
    emit(f"{'=' * 80}")
    if bn_series:
        qs = np.array(bn_series["queues"])
        emit(f"Switch/Port: SW{bn_series['sw'][0]} Port{bn_series['sw'][1]}  Samples: {len(qs)}")
        emit(f"Queue: avg={qs.mean():.1f}KB max={qs.max():.1f}KB p99={np.percentile(qs, 99):.1f}KB")
        busy = int((qs > 1).sum())
        emit(f"Non-empty samples: {busy}/{len(qs)}")
    else:
        emit("No bottleneck queue data")

    emit(f"\n{'=' * 80}")
    emit("FCT Statistics (all flows)")
    emit(f"{'=' * 80}")
    if fct_ms_all:
        emit(f"Completed flows: {len(fct_ms_all)}")
        emit(f"Average FCT: {np.mean(fct_ms_all):.6f} ms  Min: {np.min(fct_ms_all):.3f} ms  Max: {np.max(fct_ms_all):.3f} ms")
        emit(f"P50: {np.percentile(fct_ms_all, 50):.3f} ms  P95: {np.percentile(fct_ms_all, 95):.3f} ms  P99: {np.percentile(fct_ms_all, 99):.3f} ms")
    else:
        emit("No completed flow data")

    emit(f"\n{'=' * 80}")
    emit("PFC Statistics")
    emit(f"{'=' * 80}")
    emit(f"PAUSE: {pfc_pause}  RESUME: {pfc_resume}")
    if pfc_by_sw:
        emit("PFC by switch: " + ", ".join(f"SW{k}({v})" for k, v in sorted(pfc_by_sw.items(), key=lambda x: -x[1])))

    emit(f"\n{'=' * 80}")
    emit("Drop Statistics")
    emit(f"{'=' * 80}")
    emit(f"Total dropped packets: {sum(drop_node_packets.values())} ({sum(drop_node_bytes.values())} bytes)")
    for nid in sorted(drop_node_packets, key=lambda n: -drop_node_packets[n])[:5]:
        emit(f"  node {nid}: {drop_node_packets[nid]} packets ({drop_node_bytes[nid]} bytes)")
    if not drop_node_packets:
        emit("  (baseline switch-node has no [DROP_STATS] logs; 0 means no data or no drop)")

    # 查询流 FCT 分析(复用已有函数,把表格同时写入 analysis)
    query_fct = result_files["FCT(查询流)"]
    flows = analyze_query_flow_fct(query_fct)
    if flows:
        emit(f"{'=' * 80}")
        emit("Query Flow FCT Analysis")
        emit(f"{'=' * 80}")
        cross = [f["fct_ns"] / 1e6 for f in flows if f["is_cross_dc"] == 1]
        intra = [f["fct_ns"] / 1e6 for f in flows if f["is_cross_dc"] == 0]
        emit(f"Total query flows: {len(flows)}  Cross-DC: {len(cross)}  Intra-DC: {len(intra)}")
        if cross:
            emit(f"Cross-DC FCT: avg={np.mean(cross):.3f} ms  min={np.min(cross):.3f} ms  max={np.max(cross):.3f} ms")
        if intra:
            emit(f"Intra-DC FCT: avg={np.mean(intra):.3f} ms  min={np.min(intra):.3f} ms  max={np.max(intra):.3f} ms")
        if cross and intra and np.mean(intra) > 0:
            emit(f"Cross-DC / Intra-DC FCT ratio: {np.mean(cross) / np.mean(intra):.1f}x")

    with open(analysis_file, "w", encoding="utf-8") as af:
        af.write("\n".join(lines) + "\n")
    emit(f"\nAnalysis file: {analysis_file}")

    # 4) 画图:吞吐图 -> results/throughput/,TXRATE 图 -> results/txrate/
    if not args.no_plot:
        colors = ["red", "blue", "green", "orange", "purple", "cyan", "lime", "brown", "pink", "gray",
                  "magenta", "olive", "teal", "navy", "maroon", "coral", "gold", "indigo"]
        plt.rcParams["font.family"] = "DejaVu Sans"
        plt.rcParams["axes.unicode_minus"] = False

        # 图 1:查询流接收吞吐 + 瓶颈队列(旧版 workload_* 图,移入 throughput/)
        fig, axes = plt.subplots(2, 1, figsize=(18, 12), sharex=True)
        fig.suptitle(f"{args.algo_name} (ccMode={args.ccMode}) - Workload Traffic Analysis, load={load}",
                     fontsize=18, fontweight="bold")
        ax = axes[0]
        for idx, key in enumerate(sorted(tp_series)):
            s = tp_series[key]
            ax.plot(s["times"], s["rates"], color=colors[idx % len(colors)], lw=2,
                    label=f"{s['src']}->{s['dst']} (dp={key[1]})", alpha=0.85)
        ax.set_ylabel("Receive Throughput (Gbps)", fontsize=14, fontweight="bold")
        ax.set_title(f"RX Throughput - flows ({len(tp_series)} flows)", fontsize=15, fontweight="bold")
        ax.legend(loc="upper right", fontsize=10, ncol=3, framealpha=0.9)
        ax.grid(True, alpha=0.3, linestyle="--")
        ax.set_ylim(0, 40)  # Gbps，与链路满速对齐
        ax.tick_params(labelsize=11)

        ax = axes[1]
        if bn_series:
            ax.fill_between(bn_series["times"], 0, bn_series["queues"], alpha=0.25, color="purple")
            ax.plot(bn_series["times"], bn_series["queues"], color="purple", lw=1.5,
                    label=f"SW{bn_series['sw'][0]} Port{bn_series['sw'][1]}", alpha=0.85)
            ax.legend(loc="upper right", fontsize=10)
        ax.set_ylabel("Queue Length (KB)", fontsize=14, fontweight="bold")
        ax.set_xlabel("Time (ms)", fontsize=14, fontweight="bold")
        ax.set_title("Bottleneck Queue Length (auto-detected max non-DCI switch)", fontsize=15, fontweight="bold")
        ax.grid(True, alpha=0.3, linestyle="--")
        ax.tick_params(labelsize=11)
        plt.tight_layout()
        tp_png = os.path.join(RESULTS_DIR, "throughput", f"throughput_{suffix}_plot.png")
        plt.savefig(tp_png, dpi=150, bbox_inches="tight")
        plt.close(fig)
        print(f"Throughput plot saved: {tp_png}")

        # 图 2:逐流发送速率(旧版 txrate 图,移入 txrate/;含 targetRate 虚线)
        if tx_series:
            fig, ax = plt.subplots(figsize=(18, 7))
            for idx, key in enumerate(sorted(tx_series)):
                s = tx_series[key]
                label = f"Host{s['host']} dp={key[1]}"
                if s["src"] is not None:
                    label = f"{s['src']}->{s['dst']} (dp={key[1]})"
                c = colors[idx % len(colors)]
                ax.plot(s["times"], s["rates"], color=c, lw=2, label=label, alpha=0.85)
                ax.plot(s["times"], s["target"], color=c, lw=1, ls="--", alpha=0.4)
            ax.set_xlabel("Time (ms)", fontsize=14, fontweight="bold")
            ax.set_ylabel("TX Rate (Gbps)", fontsize=14, fontweight="bold")
            ax.set_title(f"{args.algo_name} (ccMode={args.ccMode}) - Per-flow TX Rate (dashed = targetRate), load={load}",
                         fontsize=16, fontweight="bold")
            ax.legend(loc="upper right", fontsize=10, ncol=3, framealpha=0.9)
            ax.grid(True, alpha=0.3, linestyle="--")
            ax.set_ylim(0, max([max(s["rates"] + s["target"], default=0) for s in tx_series.values()], default=10) * 1.15)
            ax.tick_params(labelsize=11)
            plt.tight_layout()
            tx_png = os.path.join(RESULTS_DIR, "txrate", f"txrate_{suffix}_plot.png")
            plt.savefig(tx_png, dpi=150, bbox_inches="tight")
            plt.close(fig)
            print(f"TXRATE plot saved: {tx_png}")

    print(f"{'=' * 80}")
    print("Result files")
    print(f"{'=' * 80}")
    for name, path in result_files.items():
        print(f"[{name}] {path}")
        print(file_summary(path))
    print(f"{'=' * 80}\n")


if __name__ == "__main__":
    main()
