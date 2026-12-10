"""Refresh the experimental matrix and report from recorded evidence."""
import csv
import json
import platform
import shutil

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from data import ROOT, RESULTS, TEMP, GIB, write_json
from run import MODES, now

DATASETS = {
    "driving":"Driving","m2td_dl_gv_01":"M2TD DL-GV-01","iilabs/slippage":"Slippage",
    "iilabs/ramp":"Ramp","iilabs/loop":"Loop","iilabs/elevator":"Elevator",
    "iilabs/nav_a_diff":"Nav A Diff","iilabs/nav_a_omni":"Nav A Omni",
}
ORDER = tuple(MODES)
FIELDS = ("dataset","method","status","input_lidar","input_imu","online","map_online","global",
          "initialized","resets","input_faults","raw_last_scan","bag_s","wall_s","frame_mean_ms",
          "local_ba_mean_ms","mean_cpu_pct","peak_rss_gib","loop_candidates","loop_accepted","gba_s",
          "map","ate_rmse_m","rpe_trans_rmse_m","rpe_rot_rmse_deg","reference_matched",
          "weak_projection_scans","rms_splits","sagitta_splits","reason")


def load(path):
    return json.loads(path.read_text()) if path.exists() else {}


def save_csv(path,columns,rows):
    scratch = path.with_suffix(".tmp")
    with scratch.open("w") as file:
        w = csv.DictWriter(file,fieldnames=columns)
        w.writeheader()
        w.writerows(rows)
    scratch.replace(path)


def save_text(path, lines):
    scratch = path.with_suffix(".tmp")
    scratch.write_text("\n".join(lines)+"\n")
    scratch.replace(path)


def case_path(dataset,mode):
    return RESULTS/dataset/f"{mode}_{MODES[mode][0]}"


def optional(value, digits=4):
    return round(value,digits) if isinstance(value,float) else value


def summarize(key,mode,a,m):
    reference = m.get("reference_evaluation",{})
    return dict(dataset=key,method=mode,status=a.get("status","未测试"),
        input_lidar=m.get("input_lidar"),input_imu=m.get("input_imu"),
        online=m.get("online",{}).get("count"),map_online=m.get("map_online",{}).get("count"),
        **{"global":m.get("global",{}).get("count")},
        initialized=m.get("initialized"),resets=m.get("resets"),input_faults="; ".join(m.get("input_fault_reasons",[])) if m else None,
        raw_last_scan=m.get("raw_last_scan_observed"),bag_s=optional(m.get("bag_s")),wall_s=optional(m.get("wall_s")),
        frame_mean_ms=m.get("rolling_timing_final_ms",{}).get("frame",{}).get("mean"),
        local_ba_mean_ms=m.get("rolling_timing_final_ms",{}).get("local_ba",{}).get("mean"),
        mean_cpu_pct=optional(m.get("mean_cpu_percent_one_core")),
        peak_rss_gib=optional(m["peak_slam_rss_bytes"]/GIB) if m.get("peak_slam_rss_bytes") else None,
        loop_candidates=m.get("loop_btc_positive_candidates"),
        loop_accepted=m.get("loop_edge_file_records") if m.get("loop_edge_file_records") is not None
                      else m.get("loop_addedge_logs") if m.get("finish_parameter_succeeded") else None,
        gba_s=optional(sum(m["gba_s"])) if m.get("gba_s") else None,map=a.get("map_visualization"),
        ate_rmse_m=optional(reference.get("ate_rmse_m")),rpe_trans_rmse_m=optional(reference.get("rpe_trans_rmse_m")),
        rpe_rot_rmse_deg=optional(reference.get("rpe_rot_rmse_deg")),reference_matched=reference.get("matched"),
        weak_projection_scans=m.get("weak_projection_scans"),rms_splits=m.get("rms_splits"),
        sagitta_splits=m.get("sagitta_splits"),reason=a.get("reason"))


def trajectory_delta(a,b):
    if not a.exists() or not b.exists():
        return None
    x,y = (np.loadtxt(p,ndmin=2) for p in (a,b))
    if min(len(x),len(y))<2 or not all(np.isfinite(z).all() for z in (x,y)):
        return None
    if not all(np.all(np.diff(z[:,0])>0) for z in (x,y)):
        return None
    i = np.clip(np.searchsorted(y[:,0],x[:,0]),1,len(y)-1)
    i = np.where(abs(x[:,0]-y[i,0])<abs(x[:,0]-y[i-1,0]),i,i-1)
    keep = abs(x[:,0]-y[i,0])<5e-6
    if not keep.any():
        return None
    delta = np.linalg.norm(x[keep,1:4]-y[i[keep],1:4],axis=1)
    q,r = x[keep,4:8],y[i[keep],4:8]
    dot = np.abs(np.sum(q*r,axis=1))/(np.linalg.norm(q,axis=1)*np.linalg.norm(r,axis=1))
    angle = np.rad2deg(2*np.arccos(np.clip(dot,0,1)))
    return {"matched":len(delta),"position_rmse_m":float(np.sqrt(np.mean(delta**2))),
            "position_max_m":float(delta.max()),"orientation_rmse_deg":float(np.sqrt(np.mean(angle**2)))}


def write_comparison(key,sub,metrics):
    path = RESULTS/key/"comparison"
    path.mkdir(exist_ok=True)
    save_csv(path/"metrics_comparison.csv",FIELDS,sub)
    for field,name,ylabel in (("frame_mean_ms","runtime_comparison","Final rolling mean frame time (ms)"),
                               ("peak_rss_gib","memory_comparison","Peak SLAM RSS (GiB)")):
        valid = [r for r in sub if r[field] is not None]
        if valid:
            fig,ax = plt.subplots(figsize=(7,4.3))
            ax.bar([r["method"] for r in valid],[r[field] for r in valid],color="#217396")
            ax.set(ylabel=ylabel,title=DATASETS[key])
            fig.tight_layout()
            fig.savefig(path/f"{name}.png",dpi=130)
            plt.close(fig)
    diagnostics = [(r["method"],case_path(key,r["method"])/"degeneracy.csv") for r in sub]
    diagnostics = [(m,p) for m,p in diagnostics if p.exists()]
    if diagnostics:
        fig,axes = plt.subplots(2,1,figsize=(8,6),sharex=True)
        first = min(float(np.loadtxt(p,delimiter=",",skiprows=1,ndmin=2)[0,0]) for _,p in diagnostics)
        for name,p in diagnostics:
            rows = np.loadtxt(p,delimiter=",",skiprows=1,ndmin=2)
            valid = rows[:,2]>0
            axes[0].step(rows[valid,0]-first,rows[valid,1],where="post",label=name,alpha=.8)
            axes[1].plot(rows[rows[:,7]>0,0]-first,rows[rows[:,7]>0,7],label=name,alpha=.7)
        axes[0].set(ylabel="Numerical rank",title=DATASETS[key])
        axes[1].set(ylabel="Smallest eigenvalue",xlabel="Elapsed sensor time (s)",yscale="log")
        axes[0].legend()
        fig.tight_layout()
        fig.savefig(path/"degeneracy_comparison.png",dpi=130)
        plt.close(fig)
    if key=="driving":
        comparisons = {}
        for a,b in (("M1","M1G"),("M1G","D"),("M1","D")):
            for kind in ("online","map_online","global"):
                results = trajectory_delta(case_path(key,a)/f"trajectory_{kind}.tum",
                                           case_path(key,b)/f"trajectory_{kind}.tum")
                if results:
                    comparisons[f"{a}_vs_{b}_{kind}"]=results
        if comparisons:
            write_json(path/"gis_equivalence.json",comparisons)
    for row in sub:
        name = row["method"]
        m = metrics.get(name)
        if not m:
            continue
        p = case_path(key,name)
        a = load(p/"acceptance.json")
        text = [f"# {DATASETS[key]} · {name}", "", f"**{row['status']}**", "",
            f"在线里程计 {row['online']} 个，在线全局修正 {row['map_online'] if m['map_online']['count'] else '不支持或未观测到'}，最终 GBA 位姿 {row['global']} 个。",
            f"初始化 {row['initialized']}，重置 {row['resets']} 次，回放退出码 {m.get('bag_exit')}，SLAM 退出码 {m.get('slam_exit')}。最后可用扫描证据 {m.get('last_usable_scan_observed')}。",
            f"关联到的在线扫描区间 {m['online'].get('matched_scan_range','N/A')}，GBA 扫描区间 {m['global'].get('matched_scan_range','N/A')}。关联容差 5 µs。",
            f"峰值 RSS {row['peak_rss_gib']} GiB，回放耗时 {row['bag_s']} s，GBA 耗时 {row['gba_s']} s。回环候选 {row['loop_candidates']}，接受记录 {row['loop_accepted']}。",
            f"地图截图 {a.get('map_visualization')}。参考评价 {m.get('reference_evaluation',{}).get('status','N/A')}。"]
        if a.get("reason"):
            text.extend(["", a["reason"]])
        save_text(p/"result.md",text)


def make_report():
    progress = load(RESULTS/"progress.json")
    started = load(RESULTS/"experiment_start.json")
    statuses,rows,issues,inputs = [],[],[],[]
    for key,label in DATASETS.items():
        status = {"dataset":label}
        info = load(RESULTS/key/"dataset_info.json")
        cases = {}
        for mode in ORDER:
            if key!="driving" and mode in {"M1G","D"}:
                status[mode] = "不适用"
                continue
            case = case_path(key,mode)
            a,m = (load(case/file) for file in ("acceptance.json","metrics.json"))
            if m:
                cases[mode]=m
            row = summarize(key,mode,a,m)
            if not a and progress.get("dataset")==key and progress.get("mode")==mode:
                row["reason"]=progress.get("phase")
            status[mode] = row["status"]
            rows.append(row)
            if status[mode] in {"FAIL","PARTIAL","BLOCKED"}:
                title = f"{label} · {mode} · {status[mode]}"
                level = "P0" if status[mode] in {"FAIL","BLOCKED"} else "P1"
                detail = a.get("reason")
                if not detail and m:
                    detail = (f"重置 {m['resets']} 次，末帧证据 {m['raw_last_scan_observed']}，GBA {m['gba_s']}，"
                              f"投影帧 {m['weak_projection_scans']}，RMS 细分 {m['rms_splits']}，地图 {a.get('map_visualization')}。")
                issues.append((level,title,detail or "见该组验收记录。"))
        statuses.append(status)
        subset = [r for r in rows if r["dataset"]==key and r["status"]!="未测试"]
        if cases and progress.get("dataset")==key and progress.get("phase") in {"case_recorded","sequence_recorded"}:
            write_comparison(key,subset,cases)
        if info:
            imu = info["imu_acc_norm"]
            unmatched = info["unbracketed_corrected_scans"]
            inputs.append(f"| {label} | {info['lidar_frames']} | {info['imu_messages']} | {imu['median']:.3f} | "
                f"{info['imu_header_period_ms']['max']:.3f} | {info['scan_overlap_count_over_1ms']} | {len(unmatched)} |")
            if info["imu_gap_intervals_over_20ms"] or info["scan_overlap_count_over_1ms"]:
                issues.append(("P0",f"{label} · 输入契约",
                    f"全流发现 {len(info['imu_gap_intervals_over_20ms'])} 个超过 20 ms 的 IMU 间隔，"
                    f"{info['scan_overlap_count_over_1ms']} 对扫描重叠超过 1 ms。原始时间戳保留。"))
    save_csv(RESULTS/"experiment_matrix.csv",("dataset",*ORDER),statuses)
    save_csv(RESULTS/"summary.csv",FIELDS,rows)
    count = {k:sum(r["status"]==k for r in rows) for k in ("PASS","PARTIAL","FAIL","BLOCKED","未测试")}
    build = []
    for name in ("baseline","corrected","gis_slam"):
        p=load(RESULTS/"build_provenance"/f"{name}.json")
        if p:
            build.append(f"| {p['branch']} | {p['commit']} | {p['binary_sha256']} |")
    total = sum(p.stat().st_size for p in RESULTS.rglob("*") if p.is_file())
    temporary = sum(p.stat().st_size for p in TEMP.rglob("*") if p.is_file())
    report = [
        "# Voxel-SLAM 多算法、多数据集可行性报告","",
        f"更新时间 {now()}。当前阶段 {progress.get('phase','准备中')}，序列 {progress.get('dataset') or '—'}，方案 {progress.get('mode') or '—'}。",
        f"计划 42 组。PASS {count['PASS']}，PARTIAL {count['PARTIAL']}，FAIL {count['FAIL']}，BLOCKED {count['BLOCKED']}，未测试 {count['未测试']}。",
        "",
        "## 实验环境","",
        f"Ubuntu 22.04.5 LTS，ROS 2 Humble，AMD Ryzen 7 8845H（8 核 16 线程），约 30 GiB RAM，GCC 11。内核 {platform.release()}。",
        "回放为 1.0 倍速，SLAM 串行运行，关闭 RViz，两个传感器话题使用可靠 QoS。地图分片启用，截图在回放后离线生成。",
        "",
        "| 分支 | Git 提交 | 实际运行文件 SHA256 |","|---|---|---|",*build,
        "",
        "## 编译、输入接口和时间同步","",
        "Baseline 的 mid360-validated 提交与 origin/baseline 一致。内嵌 Voxel-SLAM-ROS2 是独立克隆，新构建限定 colcon 的搜索路径为实际包目录。Baseline 与 Corrected 包含多项历史差异。",
        "Corrected 与 GIS 原始构建的 Livox CTest、归一化 Python 测试及数学检查通过。Baseline 独立 Release 重编译。GIS 统计补丁独立 Release 重编译。独立构建的测试、编译和补丁可见 build_provenance。",
        "所有方案回放 /livox/lidar 与 /livox/imu，滤距 0.5 m，点抽样步长 3。Baseline 使用话题名称判定加速度尺度，其余方案显式配置 g。Corrected/GIS 的 blind_m=-1 启用 blind 的米值。",
        "M2TD 正文 CDR 的话题类型名与 bag 元数据不同。公共 PC2 适配使用 timebase + offset_time，并以绝对纳秒 FLOAT64 表示（舍入最大 128 ns）。IILABS 转换保留 LiDAR 原始 XYZ、逐点时间、头部与记录时间。临时 ROS2 Bag 读回后核对 CDR 字节和记录时间。",
        "IILABS 标定给出单位 LiDAR 到 IMU 外参。官方工具将 OptiTrack 参考轨迹定义在 base_link，评估时通过标定外参将估计转换到同一物理主体。",
        "",
        "| 数据集 | LiDAR | IMU | 加速度模长中位数 | 最大 IMU 间隔 ms | 重叠超 1 ms | 未夹持扫描数 |",
        "|---|---:|---:|---:|---:|---:|---:|",*inputs,
        "",
        "## 实验完成矩阵","",
        "| 数据集 | "+" | ".join(ORDER)+" |","|---|"+"---|"*len(ORDER),
    ]
    report.extend("| "+" | ".join([r["dataset"],*(r[m] for m in ORDER)])+" |" for r in statuses)
    report.extend(["","## 结果对比","",
        "| 序列 | 方案 | 输入帧 | 在线位姿 | GBA 位姿 | 初始化 | 重置 | 输入故障 | 最近窗口平均帧耗时 ms | RSS GiB | 回环接受 | GBA s | 截图 | ATE RMSE m | 判定 |",
        "|---|---|---:|---:|---:|---|---:|---|---:|---:|---:|---:|---|---:|---|"])
    keys = ("dataset","method","input_lidar","online","global","initialized","resets","input_faults",
            "frame_mean_ms","peak_rss_gib","loop_accepted","gba_s","map","ate_rmse_m","status")
    for row in rows:
        if row["status"]!="未测试":
            report.append("| "+" | ".join(str(row[k] if row[k] is not None else "N/A") for k in keys)+" |")
    report.extend(["",
        "位姿数取自 ROS 订阅记录和最终 TUM 文件。末帧由与适配器实际扫描结束时间匹配的 /Odometry 证明。GBA 只记录最终优化保存的位姿。Baseline 的 /Odometry 处于 map 坐标系，源码没有独立修正轨迹接口。",
        "帧耗时字段来自 Performance 模块最后滚动窗口（最多 256 个样本）。回放、资源采样和在线位姿到达间隔单独保存。缺少观测的指标记 N/A。",
        "离线地图使用真实 IMU 局部 PCD 与逐扫描 GBA 位姿重建。同一数据集使用共同时间的 GBA 位姿定刚体展示锚点，正交相机显示范围覆盖所有已重建地图。截图渲染点云等间隔抽样，原点数和范围另存。",
        "Driving 无参考轨迹。M2TD 使用 LRAT 融合参考轨迹，参考主体待确认。IILABS 使用无尺度 SE(3) 对齐与有效覆盖关联，评价不跨越缺口。",
        "",
        "## GIS 模块","",
        "每帧谱数据记录按匹配数归一化的局部 LiDAR 六自由度信息矩阵。弱方向为归一化姿态坐标中的最小特征向量。投影触发统计基于迭代中有效谱且秩低于 6 的判定。",
        "体素细分作用于原平面判定通过的节点，使用 PCA 平面残差与可选半径先验。默认 GIS.radius_m=0，弓高先验关闭。体素数量为局部地图根节点数。",
        "| 序列 | 方案 | 谱记录 | 有效谱秩直方图 | 弱方向投影帧 | RMS 细分 | 弓高细分 |","|---|---|---:|---|---:|---:|---:|"])
    for row in rows:
        m=load(case_path(row["dataset"],row["method"])/"metrics.json")
        if m.get("spectrum_records") is not None or m.get("rms_splits") is not None:
            rank=" ".join(f"{k}→{v}" for k,v in (m.get("rank_histogram") or {}).items() if v)
            values=[row["dataset"],row["method"],m.get("spectrum_records"),rank,m.get("weak_projection_scans"),m.get("rms_splits"),m.get("sagitta_splits")]
            report.append("| "+" | ".join(str(v) if v is not None else "N/A" for v in values)+" |")
    compare = load(RESULTS/"driving/comparison/gis_equivalence.json")
    if compare:
        report.extend(["","### Driving 等价性核对","",
            "| 方法对与轨迹 | 关联 | 位置 RMSE m | 最大位置差 m | 姿态 RMSE ° |","|---|---:|---:|---:|---:|"])
        for label,diff in compare.items():
            report.append(f"| {label} | {diff['matched']} | {diff['position_rmse_m']:.6g} | {diff['position_max_m']:.6g} | {diff['orientation_rmse_deg']:.6g} |")
    report.extend(["","## 问题清单",""])
    report.extend(f"- {lvl} · {title}。{detail}" for lvl,title,detail in issues)
    report.extend(["",
        "回环候选、接受约束和 GBA 分别使用日志和 edge.txt 核对。GBA 成功仅证明已保存的位姿经过最终优化。",
        "",
        "## 磁盘占用","",
        f"实验初期可用空间约 28 GiB。流水线开始时 {started.get('disk_available_bytes',0)/GIB:.2f} GiB，当前可用 {shutil.disk_usage(ROOT).free/GIB:.2f} GiB。",
        f"当前结果 {total/1024**2:.1f} MiB，实验临时文件 {temporary/1024**2:.1f} MiB。单序列共用一个临时转换 Bag，序列验收后清理。",
        "",
        "## 数据说明","",
        "- IILABS 官方数据说明及工具文档。[数据说明](https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/) [工具](https://pypi.org/project/iilabs3d-toolkit/)",
        "- M2TD 数据与 LRAT 融合参考。[M2TD 官方仓库](https://github.com/longlongzxl/M2TD)",
    ])
    save_text(RESULTS/"EXPERIMENT_REPORT.md",report)
    save_text(RESULTS/"issues.md",["# 实验问题清单","",*(f"- {l} · {k}。{d}" for l,k,d in issues)])
    if not (RESULTS/"README.md").exists():
        save_text(RESULTS/"README.md",[
            "# Voxel-SLAM 可行性实验","",
            "查看 progress.json、experiment_matrix.csv、summary.csv 和 EXPERIMENT_REPORT.md。",
            "有效配置、运行版本、输入指纹、退出码、TUM 轨迹和验收状态位于各实验子目录。",
            "运行脚本位于 ../feasibility_tools。Baseline 和 GIS 独立构建位于 ../feasibility_tmp/builds。",
        ])


if __name__ == "__main__":
    make_report()
