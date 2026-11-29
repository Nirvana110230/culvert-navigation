# R3 三维地图定位使用说明

本阶段使用第三轮走廊最终 C 图、第二轮原始 Bag、Orange Pi 5 Ultra 与 ROS 2 Humble。验收结果、定位失败条件及下一次复访要求见[中文技术报告](R3技术报告.md)。

第一次查看可先打开[第二轮轨迹叠图](evidence/live_long/route.png)、[匹配质量与状态曲线](evidence/live_long/quality.png)或[702 组逐帧表](evidence/live_long/frames.csv)。TUM 轨迹每行是测量时间（秒，9 位小数）、XYZ（m）和四元数 xyzw。[680 个正式地图位姿](evidence/live_long/trusted_map_lidar.tum) · [2,437 个局部位姿](evidence/live_long/local_W_lidar.tum)

导航源码在 `codex/r3-cross-visit`，用于本轮运行与复算的代码提交为 `5ad72f62f9e79bfde7fd40ed8b75ec564a458fe5`。导航交付标签为 `r3-localization-20261129`。FAST-LIVO2 直接使用已有交付 `f6d0792e9aeb5e3825b916451918ac56cba9f1cb`，算法核心为 `59c47ee53aa931bd7766ae0c9045ae8e48083969`。当前定位器沿用其中的源消息接口。[导航源码](https://github.com/Nirvana110230/culvert-navigation/tree/5ad72f62f9e79bfde7fd40ed8b75ec564a458fe5) · [前端源码](https://github.com/Nirvana110230/culvert-fast-livo2/tree/f6d0792e9aeb5e3825b916451918ac56cba9f1cb) · [ARM64 构建身份](evidence/native_build.json)

## 在现有香橙派运行

Windows 通过已登记的 USB SSH 登录。下列命令在板端执行。回放期间可以在第二个 SSH 会话执行状态和停止命令。

```bash
cd /home/orangepi/culvert_navigation_ws/r3_20261129
bash scripts/r3/r3.sh replay round2_150 gicp
bash scripts/r3/r3.sh status
bash scripts/r3/r3.sh stop
```

`round2_362` 包含从静止初始化到走廊运动的连续原始数据。`round3_74` 是第三轮同袋片段。最后一项参数可选 `gicp`、`icp` 或 `none`。每次回放在 `/data/robot/navigation_dev/r3_20261129/runs/` 下建立新目录。正常结束产生 `completed`，中止产生 `interrupted`。程序读取 NVMe 上的冻结地图，只向单机回放域 83 发布测试定位消息。

已经安装的三包可用以下命令从当前源码重新构建。small_gicp 使用 R2 原安装前缀。FAST-LIVO2 使用交付记录对应的 ARM64 可执行文件。

```bash
cd /home/orangepi/culvert_navigation_ws/r3_20261129
bash scripts/r3/r3.sh build
source /opt/ros/humble/setup.bash
ctest --test-dir build/culvert_localization --output-on-failure
```

在线状态主题为 `/culvert_test/localization/state`。JSON 中的 `last_valid_stamp_ns` 是最近可信扫描的测量时刻，`valid_until_ns` 给出当前有效期限，`state` 与 `reason` 解释未锁定或中断。`map_pose`、`correction` 仅在取得新确认时输出，`navigation_permit` 在 R3 全程为 false。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=83 ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1
ros2 topic echo --once /culvert_test/localization/state
```

## 地图与查询输入

板端地图位于 `/data/robot/navigation_dev/r3_20261129/map/`。其中 `prior_xyz_006m.pcd` 和 `manifest.json` 是工作器输入，`entry_second_multi.json` 定义本次实验的两个起始房间粗初值。对自定义入口可设置 `R3_ENTRY` 指向另一份绑定同一地图摘要的入口文件。回放期间地图与初值的实际副本记录在 run 的 `localizer.yaml` 和 `entry_used.json`。制图、入口构造、缓存验证和归档分片复建命令分别见[地图说明](evidence/map_assets.md)和[前端与 Bag 说明](evidence/frontend_validation.md)。

第二轮数据保存在 `E:\FAST-LIVO2_历史实验数据归档_20261129\第二轮走廊建图实验\板端原始目录\data\robot\` 下。实采目录为 `maps/fast_livo2/runs/corridor_baseline02_20261127T111905Z_NqWFM0`，包括 `raw_bag` 和现场运行目录 `20261127T111909Z_85997cf277`。同代前端的历史关键帧在 `livo_pgo_dev/z_geometry_20261128/front_static`，与其配套的事后结构图和轨迹在 `front_structure`。第三轮 C 图及轨迹同属 `corridor03_20261128T072245Z_tzunG9/full_z_5R7iGB/structure`。

## Windows 查看与复算

工作目录为 `E:\涵洞巡检轮式机器人\orangepi-dev\culvert-navigation`。以下均为该目录下实际资产的位置。GitHub 保存小型结果、图表与复建代码，完整 PCD 和冻结扫描保存在 Windows 与板端。

| 想查看的内容 | 打开的位置 |
|---|---|
| 完整冻结先验及入口、长廊、交会处局部图 | `artifacts/R3_2026-11-29/map/prior_xyz_006m.pcd` 和同目录的 `samples/` |
| 原始 Bag 联合回放的轨迹叠图、有效位姿、配准前后 | `artifacts/R3_2026-11-29/live_view/`，先用 CloudCompare 打开 `04_map_and_tracks.pcd` |
| 第二轮第 194.1、194.6 秒的定位分歧 | `artifacts/R3_2026-11-29/live_view/discrepancies/` 内按测量戳分组。将 `*_predicted.pcd`、`*_published.pcd`、`*_retrospective.pcd` 分别与完整先验叠加；调色或开关图层以比较相同点阵。[几何对照](evidence/live_long/discrepancy.json) |
| 第二轮整条历史路线的相同扫描 ICP/GICP 对照 | `artifacts/R3_2026-11-29/extended/trajectories/`、`extended/cases/`，附[有方向的路段对照](evidence/extended_report.md) |
| 典型错误接受、拒绝及几何弱约束 | [四个真实案例图](evidence/extended_cases.png)、[逐帧表](evidence/extended_frames.csv) |
| 新鲜度、失锁恢复、运动闭锁 | [真实回包与受控注入的逐步结果](evidence/state_fault_trace.csv) |

局部轨迹文件 `01_lidar_local_W.pcd` 使用该次前端 W 系。`02_lidar_initial_alignment_only_in_map.pcd` 仅按入口作一次刚体变换，便于与先验叠加。`03_lidar_GICP_trusted_in_map.pcd` 只含状态机正式接受的 LiDAR 位置。`04_map_and_tracks.pcd` 中红色为有效地图定位，青色为固定入口对齐的局部轨迹，灰色为供显示的地图抽点。CloudCompare 可分别选中两份轨迹并增大点尺寸。用户检查精细几何时请加载完整冻结先验。

若要复算新的联合回放，在 Windows 工程根运行以下命令。先把 `$run` 设为板端本次输出目录的名称，输出选用新目录。

```powershell
$run = '板端本次输出目录名'
$a = 'artifacts/R3_2026-11-29'
python scripts/r3/frontend_collect.py $run "$a/$run" "$a/${run}_checks" --joint
python scripts/r3/view_run.py "$a/$run" "$a/map/prior_xyz_006m.pcd" "$a/${run}_view"
```

离线工作器还可读取 `freeze/frames.csv` 与 `freeze/scans/*.pcd`。在板端 R3 工作区使用 `python3 scripts/r3/frozen_match.py --help` 查看固定输入对照与状态跟踪选项。两后端在固定输入对照中显式传入 `--policy common --backend icp` 或 `--policy common --backend gicp`。两次必须共用入口、地图、扫描索引、半径和采样步长。

本轮正式第二轮长段原始输出已归集在 `artifacts/R3_2026-11-29/round2_362_gicp_7w6iqXwT/`。其中 `localization.jsonl` 含全部请求、回包、预测、地图校正和拒绝原因，`source_states.csv` 含连续源状态。`freeze/` 保留同刻索引及 719 张整帧点云。在 Windows 工程根可用以下命令从保存的输出复建正式图表。结构轨迹与地理分区只由该评价命令读取。

```powershell
$a = 'artifacts/R3_2026-11-29'
$e = 'docs/R3_2026-11-29/evidence'
$second = 'E:\FAST-LIVO2_历史实验数据归档_20261129\第二轮走廊建图实验\板端原始目录\data\robot\livo_pgo_dev\z_geometry_20261128\front_structure'
$third = '../data/corridor_runs/20261128_third_mapping/structure'
$geo = '../docs/mainline/2026-11-28/third_corridor_test/geometry/evaluate.py'
python scripts/r3/view_run.py "$a/round2_362_gicp_7w6iqXwT" "$a/map/prior_xyz_006m.pcd" "$a/rebuilt_view" --reference "$second/trajectory_dense_after.tum" --alignment "$e/reference_alignment.json" --regions "$third/trajectory_after.tum" $geo
python scripts/r3/discrepancy.py "$a/round2_362_gicp_7w6iqXwT" "$a/diagnostic_source" "$a/map/prior_xyz_006m.pcd" "$second/trajectory_dense_after.tum" "$e/reference_alignment.json" "$a/rebuilt_view/discrepancies"
```

原始 Bag 复取两个特殊测量戳的板端命令如下。`round2_focus_17` 是从专用分片池用 `bag_window.py --first 0 --last 16` 生成的 212.807 秒连续视图。取证进程输出 `selected_scans/*.pcd`，评价脚本逐一点阵核对原联合请求中的 SHA256。

```bash
cd /home/orangepi/culvert_navigation_ws/r3_20261129
R3_FREEZE_FROM_S=190 R3_EXTRA_READY_FILE=selected_scans.ready R3_INSPECT_STAMPS=1590192332300210176,1590192332800370432 \
  bash scripts/r3/frontend_replay.sh /data/robot/navigation_dev/r3_20261129/bags/round2_focus_17 raw_discrepancy "$PWD/scripts/r3/probe_scans.py"
```

运行上述 Windows 绘图与后验核查使用 NumPy、SciPy、Matplotlib 和 PyYAML。单独克隆 GitHub 分支时，运行回放还需现有板端前端、R2 前缀、源 Bag 和冻结先验；复查历史错锁窗口还需本机 `docs/R2_2026-11-25/evidence` 与 `artifacts/R3_2026-11-29/iterations`。不依赖历史数据的 27 项状态测试可直接执行 `python src/culvert_localization/test/test_r3_state.py`。地图摘要和入口配置的公开副本见[地图清单](evidence/map_manifest.json)与[入口配置](evidence/map_entry_second_multi.json)。
