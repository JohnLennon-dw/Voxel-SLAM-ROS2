"""Compile the six-case stage-two report from run and acceptance records."""
import csv
from pathlib import Path
import shutil
import sys

from postprocess import ROOT,OUT,TEMP,read
from data import write_json

RUNS=(
    ("driving","E01_M0"),("driving","E02_M1"),("driving","E03_M4"),
    ("m2td","E04_M3"),("slippage","E05_M1"),("slippage","E06_M4"),
)
LABELS={"driving":"Driving","m2td":"M2TD DL-GV-01","slippage":"IILABS Slippage"}
FUNCTIONS={
    "build_verified":"构建和来源","input_verified":"数据准备",
    "slam_started":"SLAM 启动","bag_playback_completed":"回放结束",
    "initialization_completed":"初始化","online_trajectory_valid":"在线轨迹",
    "map_online_trajectory_valid":"在线全局修正轨迹","last_scan_confirmed":"末帧确认",
    "finish_request_accepted":"结束请求","global_optimization_verified":"最终优化",
    "global_trajectory_valid":"最终轨迹","map_reconstruction_verified":"地图重建",
    "map_overview_verified":"统一视角概览","map_top_verified":"统一视角俯视",
    "resource_statistics_available":"CPU 和内存","timing_available":"耗时统计",
    "gis_diagnostics":"GIS 退化统计","gis_refinement":"GIS RMS 细分统计","gis_weak_projection":"GIS 弱方向投影观测",
    "accuracy_evaluation_verified":"参考轨迹评价","final_artifact_acceptance":"最终产物验收",
    "temporary_cleanup_completed":"临时地图清理",
}


def cell(val):
    return "N/A" if val is None else f"{val:.5g}" if isinstance(val,float) else str(val)


def csv_table(path, rows):
    with path.open("w") as file:
        writer=csv.DictWriter(file,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


def table(fields,rows):
    return ["| "+" | ".join(fields)+" |","| "+" | ".join(["---"]*len(fields))+" |",
            *("| "+" | ".join(cell(c) for c in row)+" |" for row in rows)]


def main():
    summary=[]; matrix=[]; evidence=[]
    issues=["# 第二阶段问题清单",""]
    for key,name in RUNS:
        case=OUT/key/name
        a=read(case/"acceptance.json")
        m=read(case/"metrics.json")
        manifest=read(case/"manifest.json")
        datasets=read(OUT/key/"dataset_info.json")
        stats=read(case/"map_statistics.json")
        accuracy=read(case/"accuracy.json")
        rss=m.get("peak_slam_rss_bytes")
        gba=m.get("gba_s",[])
        s=dict(id=name.split("_")[0],dataset=LABELS[key],method=name.split("_")[-1],
               duration_s=datasets.get("record_duration_s"),bag_wall_s=m.get("bag_s"),
               lidar=datasets.get("lidar_frames"),imu=datasets.get("imu_messages"),
               online=m.get("online",{}).get("count"),map_online=m.get("map_online",{}).get("count"),
               global_poses=m.get("global",{}).get("count"),initialized=m.get("initialized"),
               degraded_transitions=m.get("degraded_transitions"),resets=m.get("resets"),
               input_fault_types=m.get("input_fault_types"),tail=m.get("last_usable_scan_observed"),
               accepted_loops=m.get("loop_edge_file_records"),
               gba_s=sum(gba) if gba else None,map_points=stats.get("points"),
               unmatched_fragments=stats.get("unmatched_fragments"),
               mean_cpu_one_core_pct=m.get("mean_cpu_percent_one_core"),
               peak_cpu_one_core_pct=m.get("peak_cpu_percent_one_core"),
               mean_rss_mib=m["mean_slam_rss_bytes"]/2**20 if m.get("mean_slam_rss_bytes") else None,
               peak_rss_mib=rss/2**20 if rss else None,projection_scans=m.get("weak_projection_scans"),
               projection_iterations=m.get("weak_projection_iterations"),rms_splits=m.get("rms_splits"),
               evaluation=accuracy.get("status"),algorithm=a.get("algorithm_status","NOT_VERIFIED"),
               toolchain=a.get("toolchain_status","NOT_VERIFIED"))
        summary.append(s)
        matrix.append(dict(id=s["id"],dataset=s["dataset"],method=s["method"],duration_s=s["duration_s"],
                           algorithm=s["algorithm"],toolchain=s["toolchain"],
                           **{k:a.get("checks",{}).get(k,"NOT_VERIFIED") for k in FUNCTIONS}))
        evidence.append((key,name,s,a,m,accuracy,manifest))
        if a.get("toolchain_status")!="PASS":
            issues.append(f"- P0 · {name} 工具链 {a.get('toolchain_status','NOT_VERIFIED')}。{a.get('reason') or '见验收及日志。'}")
        if s["resets"] or s["degraded_transitions"]:
            issues.append(f"- P1 · {name} 退化状态转换 {s['degraded_transitions']} 次，重置 {s['resets']} 次。"
                          f"有效在线位姿 {s['online']} 个，GBA 文件 {s['global_poses']} 个。"
                          f"末帧确认 {s['tail']}。见 slam_status.csv、runtime_evidence.txt 及可用分段。")
        if s["unmatched_fragments"]:
            issues.append(f"- P1 · {name} 有 {s['unmatched_fragments']} 个已保存分片缺少最终位姿文件的同会话对应项。"
                          "地图只使用有同索引 GBA 位姿的分片。")
        if accuracy.get("status")=="NOT_VERIFIED":
            issues.append(f"- P1 · {name} 精度评价暂缓。{accuracy.get('reason','见 accuracy.json')}。")
    issues.extend([
        "- P1 · 本阶段缺少真实接受回环的端到端证据。GBA 由显式结束触发，完成证据可见各组日志。",
        "- P2 · Baseline 缺少独立的在线全局修正话题和帧级计时。Corrected/GIS 性能日志是累计阶段的滚动窗口，P50 和独立 PGO 耗时无观测。",
        "- P2 · 部分短片首个 LiDAR 扫描缺少前置 IMU 边界，原始记录完整保留。估计器按原输入逻辑等待下一帧。",
        "- P2 · 原始 LRAT 参考文件经指纹记录。当前发布说明确认来自多传感器融合，评价主体坐标系仍待确认。",
    ])
    csv_table(OUT/"summary.csv",summary)
    csv_table(OUT/"test_matrix.csv",matrix)
    (OUT/"issues.md").write_text("\n".join(issues)+"\n")
    builds={p.stem:read(p) for p in (OUT/"build_provenance").glob("*.json")}
    write_json(OUT/"build_provenance.json",builds)
    base=int((TEMP/"initial_disk_bytes").read_text()) if (TEMP/"initial_disk_bytes").exists() else read(OUT/"disk_before.json").get("available_bytes")
    if base:
        write_json(OUT/"disk_before.json",{"available_bytes":base})
    remain=shutil.disk_usage(ROOT).free
    retained=sum(p.stat().st_size for p in OUT.rglob("*") if p.is_file())
    temporary=sum(p.stat().st_size for p in TEMP.rglob("*") if p.is_file())
    reports=[
        "# Voxel-SLAM 第二阶段端到端冒烟测试","",
        f"共执行 {sum(bool(x[4]) for x in evidence)}/6 组。算法 PASS {sum(s['algorithm']=='PASS' for s in summary)} 组，"
        f"PARTIAL {sum(s['algorithm']=='PARTIAL' for s in summary)} 组。工具链 PASS {sum(s['toolchain']=='PASS' for s in summary)}/6 组。"
        "实验使用 Release、1.0 倍回放、0.5 m 近距阈值和串行运行。在线阶段关闭 RViz。",
        "",
        "## 实验矩阵","",
        *table(["组","数据集","方案","传感器时长 s","算法状态","工具链状态"],
            [[s[k] for k in ("id","dataset","method","duration_s","algorithm","toolchain")] for s in summary]),
        "",
        "## 功能验收矩阵","",
        *table(["功能",*[s["id"] for s in summary]],
               [[title,*[row[k] for row in matrix]] for k,title in FUNCTIONS.items()]),
        "",
        "## 轨迹、优化与地图","",
        *table(["组","LiDAR 输入","在线","在线全局修正","最终轨迹","重置","回环接受","GBA s","地图点","未关联分片"],
            [[s[k] for k in ("id","lidar","online","map_online","global_poses","resets","accepted_loops","gba_s","map_points","unmatched_fragments")] for s in summary]),
        "",
        "末帧依据是按各分支的采样规则计算的最末可用扫描结束时间，与实际订阅的有效位姿进行 5 µs 匹配。首帧边界、初始化位置及缺失索引分别保存在数据与运行审计中。",
        "Baseline 的 /Odometry 是 map 下的 IMU 位姿。Corrected 与 GIS 的 /Odometry 为 odom 下的 IMU 位姿，/Odometry_Corrected 为 map 下的 IMU 位姿。保存的 GBA TUM 来自 alidarState.txt，尾部未边缘化位姿独立于这一文件。",
        "地图重建用 PCD 文件索引对应本会话的 GBA 位姿，并将每帧 IMU 局部点云作一次刚体变换。记录全部成功关联点数，离线截图以统一规则抽样。相机范围取同序列各已重建地图的联合包围盒。",
        "E03 确认了回放末帧，但 5 次重置后 GBA 只保存了 21 个有对应分片的位姿。截图仅覆盖所保存的优化会话。"
        "在线原始发布流按 5 次重置之后的重新初始化间隔分成 6 段，报告保留重置状态时间、拆分依据和各段的独立显示变换。",
        "6 组短片均已在原配置下完成最终优化，无需延长片段。没有接受回环约束。",

        "",
        "## Slippage 参考评价","",
    ]
    errors=[]
    for _,_,s,_,_,a,_ in evidence:
        for kind, q in a.get("trajectories",{}).items():
            errors.append([s["id"],kind,q.get("matches"),q.get("association_coverage"),q.get("ate_rmse_m"),
                           q.get("rpe_translation_rmse_m"),q.get("rpe_rotation_rmse_deg")])
    reports.extend(table(["组","轨迹","关联位姿","覆盖率","ATE RMSE m","1 s RPE 平移 RMSE m","1 s RPE 旋转 RMSE °"],errors))
    reports.extend([
        "",
        "以 OptiTrack 的 base_link 为参考主体。SLAM 位姿通过 (T_WB = T_WI × T_IB) 转为机器人基座位姿。本地标定给出的内置 IMU 杆臂为 0.4612 m，LiDAR 静态 TF 与名义标定一致。"
        "全部评价使用原始秒时间戳、20 ms 最近邻、拒绝参考间隙、各轨迹独立无尺度 SE(3) 对齐。RPE 间隔为 1.00 ± 0.05 s。"
        "起始时刻不同的轨迹可能覆盖不同区间，误差数值用于验证计算流程。[IILABS 数据说明](https://jorgedfr.github.io/3d_lidar_slam_benchmark_at_iilab/content/dataset/) [IILABS 评价工具说明](https://pypi.org/project/iilabs3d-toolkit/0.2.1/)",
        "评估数学自检记录在 evaluation_self_test.json，覆盖同轨迹、已知刚体变换、尺度变化、无重叠区、参考缺口及杆臂旋转。",
        "M2TD 官方地面平台参考由 LRAT 生成。该短片参考的位姿主体尚待确认，精度评价暂缓。[M2TD 数据说明](https://github.com/longlongzxl/M2TD)",
        "",
        "## GIS 诊断和性能","",
        *table(["组","退化转换","投影扫描","投影迭代","RMS 细分","平均 CPU %","峰值 RSS MiB"],
               [[s[k] for k in ("id","degraded_transitions","projection_scans","projection_iterations",
                                "rms_splits","mean_cpu_one_core_pct","peak_rss_mib")] for s in summary]),
        "",
                "CPU 使用单核 100% 口径。RSS、CPU 采样只监视 SLAM 主进程，渲染和评价在它退出后进行。RMS 数字表示触发事件，局部 LiDAR 信息谱用于测量退化诊断。"
        "E06 的投影配置已启用，测试片段中没有剔除弱方向的迭代。",
        "",
        "## 工具与复现","",
        "复用第一阶段 CDR/ROS1 短片转换、ROS2 数据和标定读取、逐分支位姿末端审计与原生分片变换。扩展 feasibility_tools/run.py 的实际进程控制与 GBA 证据，复用 feasibility_tools/render.py 的点云离线渲染。旧 RViz 发布和截图工具是 GUI 查看流程，本次截图使用离线渲染。",
        "新增 experiment_tools/run_experiment.py 作为统一入口，postprocess.py 处理验收，evaluation.py 执行标定和精度评价。具体命令可见 experiment_tools/README.md。支持全部 8 个数据集和 7 种设置，可选择短片或 full；本阶段实际验收仅限本表 6 组短片。",
        "Baseline、Corrected、GIS 的版本和二进制均按第一阶段可追溯记录复用。GIS 沿用统计补丁，补丁正文与 SHA256 随构建溯源保存。",
        "",
        "## 问题与阶段结论","",
        *issues[2:],
        "",
        "三个构建均已产生真实在线轨迹、GBA 轨迹及固定视角截图，并通过产物验收后清理临时分片。Slippage 已验证带杆臂和统一时间协议的误差评价。"
        "下一阶段可开始完整数据集回放，优先使用短时跟踪稳定的组合，并重点跟踪 GIS 的重置、全局轨迹覆盖和真实回环。完整序列的实时性能、回环闭合和长期覆盖仍需实测。",
        "",
        "## 磁盘使用","",
        f"实验开始前可用 {base/2**30:.2f} GiB，结束时可用 {remain/2**30:.2f} GiB。"
        f"结果大小约 {retained/2**20:.2f} MiB，阶段临时目录文件约 {temporary/2**20:.2f} MiB。",
        f"临时 ROS2 bag 文件 {len(list(TEMP.rglob('*.db3')))} 个，临时 PCD 文件 {len(list(TEMP.rglob('*.pcd')))} 个。",
    ])
    (OUT/"REPORT.md").write_text("\n".join(reports)+"\n")


if __name__=="__main__":
    main()
