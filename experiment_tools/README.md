# Voxel-SLAM 实验执行入口

从工作区根目录运行。每次自动加载一个经过第一阶段溯源的 ROS2 工作空间。命令检查二进制哈希与源代码差异，准备测量时间不变的输入，采集在线轨迹，确认末帧后请求 GBA，最后验收地图截图、轨迹和适用的参考误差。

```bash
cd ~/SLAM_Research
python3 experiment_tools/run_experiment.py --help
python3 experiment_tools/run_experiment.py --dataset driving --method M1 --duration 30 --rate 1.0
```

## 参数和产物

- 数据集选择为 `driving`、`m2td`、`slippage`、`ramp`、`loop`、`elevator`、`nav_a_diff`、`nav_a_omni`。
- 方案选择为 `M0`、`M1`、`M1G`、`D`、`M2`、`M3`、`M4`。
- `--duration` 可取正整数秒或 `full`。Driving 整段直接读取原 ROS2 Bag。M2TD 和 IILABS 生成只含两路传感器的专用 ROS2 Bag，原始 Bag 保留。对于大序列，工具会检查本机磁盘空间。
- `--keep-clip` 保留当前序列的短包和渲染点样本，用于同条件的下一组。最后一组省略该参数，清理短包和该轮渲染样本。地图分片在每组截图和统计通过后独立清理。排查地图问题时用 `--keep-map` 保留该组分片。
- `--prepare-only` 只生成和检查输入，方便先评估数据占用。默认以 domain 176 运行，可用 `--ros-domain` 指定另一个空闲 domain。此工作区的运行入口串行执行。
- 单组目录位于 `e2e_test_results/<dataset>/<id>_<method>/`，没有指定 `--id` 时按启动时间生成新目录。组内保留本次有效配置、相机参数、每阶段耗时及退出证据。同数据集的 `comparison/` 展示最近一轮使用同一短包与倍率的结果。
- 每组包含验收状态与实际指标。短时几何退化或重置写入算法状态，工具链状态取决于末帧、优化、轨迹、截图和适用的评价证据。

## 完整序列示例

```bash
python3 experiment_tools/run_experiment.py --dataset slippage --method M4 --duration full --rate 1.0
```

第二阶段报告覆盖 6 组短片。其他组合已有第一阶段短时启动记录，整段回放与真实回环仍待运行验证。若重建地图只对应优化后的一个会话，依据 `map_statistics.json` 和 `trajectory_segments.json` 检查覆盖区间。

手动逐窗口的 ROS2 话题查看请见 [终端冒烟手册](../MANUAL_SMOKE_TEST.md)。

## Candidate review experiments

Install these tool files into the actual SLAM_Research root, not run from the Git worktree. The local smoke_test_tools/prepare.py and original data/env are required; the smoke converter is not present in this repository snapshot. Preserve historical provenance and results. After checking out the exact candidate SHA in the matching algorithm workspace, build with `python3 experiment_tools/build_review.py gis_slam --commit <exact-sha>`. Use `--build-provenance review_build_provenance.json` for candidate runs. Set VOXEL_EXPERIMENT_RESULTS and VOXEL_EXPERIMENT_TEMP to separate directories for the review round. M2P and M4P use the bounded grace overlays and need the candidate GIS build. Coverage is reported separately from successful tool execution. Disconnected local session TUM files are retained without claiming global optimization. The legacy report summarizer remains stage-two-specific.

M2L / M4L are diagnostic controls with the projected update and a legacy normal-eigenvalue tracking gate plus validity checks. Compare with strict M2 / M4 and bounded M2P / M4P; these labels do not assert higher accuracy. Use the same sensor clips.
