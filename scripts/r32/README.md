# R3.2 连续地图定位

板端增量工作区为 `/home/orangepi/culvert_navigation_ws/r32_20261129`。它使用相邻的 `r3_20261129` 提供前端回放、适配器、两线程 GICP 及资源观察器。R3.2 的工作区包含本版本的 `src/culvert_localization`、`scripts/r32` 和 `configs/corridor03_wall_axes.npz`。两个版本都用 `/data/robot/navigation_dev/r3_20261129/bags/round2_full` 和同一冻结先验。

```bash
cd /home/orangepi/culvert_navigation_ws/r32_20261129
bash scripts/r32/build.sh
bash scripts/r32/replay_full.sh
```

回放入口将本次结果目录打印到终端。在另一个 USB SSH 终端执行以下命令可查看状态或停止本次回放。

```bash
bash /home/orangepi/culvert_navigation_ws/r3_20261129/scripts/r3/r3.sh status
bash /home/orangepi/culvert_navigation_ws/r3_20261129/scripts/r3/r3.sh stop
```

只复算原失锁窗口时，在 R3.2 板端工作区使用下面的命令。它读取 R3.1 保存的第 729.8 秒检查点与随后 12 张冻结扫描，每次接受后更新下一次 GICP 初值。基点源码中的 `scripts/r3/state_iteration_replay.py` 和 `state_regression.py` 为该工具提供检查点读取。判决和耗时以 JSON 输出到终端。

```bash
cd /home/orangepi/culvert_navigation_ws/r32_20261129
source /data/robot/livo_pgo_dev/candidate_z_20261128/env.sh
source /home/orangepi/culvert_navigation_ws/r3_20261129/install/local_setup.bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 python3 scripts/r32/frozen_follow.py
```

在 Windows 的原导航工程目录运行以下命令。脚本读取实际发布状态、整段局部里程计、可信地图位姿和逐帧回包，从板端取回选中的真实扫描，写入 `docs/R3.2_退化感知与恢复/evidence/` 和 `artifacts/R3.2/CloudCompare/`。传入 `-CloudComparePath` 可同时核对所有 PCD 的实际导入点数。

```powershell
& .\versions\R3.2\scripts\r32\evaluate.ps1 -RunName r32_round2_full_xYgl18D0 -DataProject .
```

从原先验重建方向索引时，在 Windows 原导航工程执行以下命令。输入清单中的 SHA256 绑定 6 cm 几何点云。

```powershell
python versions/R3.2/scripts/r32/build_axes.py artifacts/R3_2026-11-29/map/manifest.json versions/R3.2/configs/corridor03_wall_axes.npz
```

`00_full_map_and_tracks.pcd` 合并灰色先验、青色入口对齐里程计、红色 R3.2 可信定位及紫色结构后验。`04_r31_trusted_blue.pcd` 是同坐标系的蓝色 R3.1 可信轨迹，可单独添加并开关显示。原始状态机输出为运行目录内的 `localization.jsonl`，主要判决字段为 `state`、`reason`、`accepted`、`last_valid_stamp_ns` 与 `candidates`。
