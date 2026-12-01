# 第五轮小推车现场入口

在 Orange Pi 的 VSCode SSH 终端进入 `/home/orangepi/culvert_navigation_ws/p1_r34_field_20261201/scripts/field`。固定先验为第三轮 `corridor03_structure_C`。起始位置为第三轮实验室起点，车头按该次出发方向摆放，静止等待重力初始化与首次有效定位。

```bash
./start.sh corridor05 --minutes 30
./status.sh
./view.sh            # VNC 上的先验地图与全局定位
./view.sh --map      # VNC 上的 P1 实时建图
./view.sh --once     # 当前位姿和定位状态
./stop.sh
RUN=$(readlink -f /data/robot/maps/fast_livo2/field_r34/latest)
cat "$RUN/lifecycle.json" "$RUN/frontend/result.json"
```

`--minutes` 用于按第四轮实测写入量核对容量。实验由人停止，NVMe 可用量降至 3 GiB 时服务会请求正常收尾。系统服务属于 `system.slice`，终端断开后继续工作。重复启动会被拒绝。查看结束用 Ctrl+C；定位有效且 P1、录包都在更新时开始推车。实验结束保持车体静止，执行停止，等待保存结果。现场首次使用前先做独立的实机短测。

ROS 2 现场域为 215，`use_sim_time=false`。P1 广播原生去畸变扫描和相同整数纳秒的 IMU 位姿。R3.4 并行定位订阅这对消息，原始 IMU 头戳建立测量时钟。正式导航许可始终为 false。原始七路 SQLite Bag、现场建图和定位诊断均保存在打印的唯一 RUN 目录。

```bash
./replay.sh "$RUN"               # 现场数据复算，独立域 83
./replay.sh "$RUN" --seconds 18  # 只复算前缀
./optimize.sh "$RUN"            # 采集后自动回环、位姿图、共享平面与运动方向约束
```

`optimize.sh` 支持在 RUN 后附加已确认的静止窗口起止秒数，零点为本次首个 LIO 测量。由独立的新目录保存重建的几何图、彩色图及轨迹。短时静止采集可能不具备建立全局图的路线和关键帧数量。

本候选依赖板端现有 P1 ELF、候选 Z 的相机/雷达驱动和运行库、R3 的 ARM64 registration_server 及第三轮地图。重建定位包运行仓库根目录的 `bash scripts/r34/build.sh`。只查软件及设备枚举可用 `bash frontend.sh software /tmp` 和 `bash frontend.sh preflight /tmp`。两项检查均不启动传感器。
