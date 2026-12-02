# 连续定位与 Nav2 Humble 接口

软件继承第五轮现场入口 `f5327764b36e9d350f1208792dcf91078b169191`、P1 `076411d4aae7a640e225b3b59b3da32dc0255d14`，以及第三轮 C 的 `R3-20261129-v1` 固定先验。R3.4 的签发逻辑和 P1 算法沿用原版本。

## 数据与 TF

| 入口 | 类型和契约 |
|---|---|
| `/culvert_source/state` | `nav_msgs/msg/Odometry`，**P1 同一 LIO 后验**，`camera_init → imu`，原始测量戳 |
| `/culvert_test/localization/map_pose` | `geometry_msgs/msg/PoseStamped`，**R3.4 通过固定先验与可信门后签发**，`map_gravity` 中的 `livo_lidar` 位姿，戳是配准扫描测量时刻 |
| `/clock` | `rosgraph_msgs/msg/Clock`，与上述头戳同域。回放由播放器独占，实机由冻结的原始 IMU 时钟资格逻辑生成 |
| `/culvert/odom` | `nav_msgs/msg/Odometry`，新鲜 P1 测量派生，`odom → base_link`，twist 在 `base_link` 表达 |
| `/culvert/localization/status` | `culvert_livo_adapter/msg/LocalizationStatus`，转换、可信度租约、静止重锚及失效原因 |
| `/culvert/localization/reset_global` | `std_srvs/srv/Trigger`，清全局锚和已排队结果，要求重置时刻之后的新观测，保留当次局部历史 |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray`，持续诊断协方差配置、定位来源及当前拒绝原因 |

`T_A_B` 把 B 系向量变换到 A 系。局部 `T_O_B = T_O_W × T_W_I × T_I_B`，其中 `T_O_W` 用会话初始化重力把 P1 的 W 系转为 Z 向上的 O 系。地图系 M 和冻结 PCD 的 `map_gravity` 是同一原点和轴。先用 `T_M_B = T_M_L × inverse(T_I_L) × T_I_B` 把匹配雷达位姿换算到车体，再用同一测量时刻的 `T_O_B` 计算 `T_M_O`。查不到同戳时只在可信 P1 样本之间插值，平移线性插值、姿态 SLERP。迟到结果只更新锚，将锚乘新的 P1 局部位姿得到当前地图投影。

连续定位节点独占 `map → odom → base_link`、`base_link → imu → livo_lidar` 和配置启用的 `livo_lidar → hik_camera_optical_frame`。回放外参中的 IMU 到车体是合成假设。IMU 到 LiDAR 及 LiDAR 到相机来自第五轮冻结参数，`Rcl/Pcl` 是 LiDAR 到相机坐标的变换，发布相反方向时取逆。启动时应关闭同域旧适配器和外部重复发布者，节点发现自身保留边被其他发布者占用会闭锁。P1 调试边 `camera_init → aft_mapped` 与导航树边分开。

里程计基于相邻车体位姿估计车体系线速度和短弧角速度，含安装杠杆臂的影响。默认对角协方差是软件占位值，在诊断中标识为未标定。每个有效 P1 戳最多发送一条里程计与一组动态 TF。全局锚沿用时，动态 TF 表示该新 P1 测量时刻的坐标关系，校正测量戳和计数保持原值。

## 状态与许可

- `UNINITIALIZED` 等待局部数据或首个可信全局锚。
- `TRACKING` 校正测量年龄不超过 0.85 s，定位建议上限 0.25 m/s。
- `PROPAGATING` 继续使用新 P1 局部数据，校正测量年龄不超过 1.8 s，累计水平行程不超过 1.0 m，定位建议上限 0.15 m/s。
- `DEGRADED` P1 或时钟 250 ms 看门狗、局部 twist 缺样或上游发布进程消失。连续回到有效差分后再判断全局状态。
- `LOST` 传播预算耗尽或拒绝超限全局候选。P1 继续提供局部位姿，保留的地图投影可用于诊断。
- `RELOCKING` 失锁后要求两个一致小校正。大校正及局部链断裂要求三次一致观测和 P1 低速确认，应用后至少等 0.30 s。超过 1 m 或 15° 的观测直接拒绝，按人工对照先验后执行全局重置或检查上游入口。
- `FAULT` 时钟换代或回跳、P1 帧和发布源变化、局部位姿异常跳跃或 TF 发布权冲突。应先检查上游源和测量纪元，再重启整个定位会话。

小校正在 `map → odom` 支路当前车体参考点按 0.10 m/s 和 3°/s 限幅。大校正超过 0.15 m 或 3° 时退出许可，由停稳重锚更新地图投影。低速判据为连续 0.30 s 的线速度不超过 0.05 m/s、角速度不超过 0.10 rad/s。全局输入接受年龄上限 1.10 s，局部历史保留约 4 s（最多 512 样本）。

第二部分消费状态时，以 `motion_allowed` 和本地单调时钟的 `lease_ms` 同时为准。过程重启、状态断流或租约过期按禁止运动处理。禁止时 `recommended_speed_mps=0`。离线仿真可以用 `localization_eligible` 和 `localization_speed_ceiling_mps` 评估定位行为，所有回放和未标定现场档的 `motion_allowed` 均为 false。此包没有底盘速度发布器。

## 运维入口

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-select culvert_livo_adapter --cmake-args -DCMAKE_BUILD_TYPE=Release
ctest --test-dir build/culvert_livo_adapter --output-on-failure

# replay-gravity.json 可以取对应 P1 会话的 gravity_transform.json
export ROS_DOMAIN_ID=223
bash scripts/continuous/control.sh start replay src/culvert_livo_adapter/config/continuous_replay.yaml replay-gravity.json true
bash scripts/continuous/control.sh status
bash scripts/continuous/control.sh stop
```

`start` 使用独立 systemd 用户服务。查看其输出的会话目录中的 `console.log`，用 `status` 查询实时状态。会话目录保存 YAML 和日志。回放必须启动唯一的测量钟和原生两条输入。板端历史复验可以使用 `scripts/continuous/audit_board.sh OUT GRAVITY true --faults`，或者使用历史 P1 CSV 与 R3.4 JSONL。

实机先使用原现场脚本启动 P1 与 R3.4，再在相同 ROS 域调用 `control.sh start live PARAMS P1_FRONTEND_RUN false`。应从本次 P1 的 `gravity_events.jsonl` 读取初始化重力。现场软件调试档可将回放 YAML 复制到私有文件，改为 `profile: live_test` 且保持未校验外参与禁止运动。实测完成后再准备 `profile: live`、独立标定编号及安装外参。启用底盘还需第二、三部分的命令门、停车和现场验收。

板端可把 [软件包摘要](../../scripts/continuous/nav2_packages.sha256) 对应的 ARM64 Debian 包解包到独立的 `nav2/`，由 `env.sh` 加载库与包索引。亦可使用系统中已配备的对应 Humble 包。冒烟 Launch 只含 Controller Server、RPP、Costmap、Lifecycle Manager、Map Server，地图是 4×4 合成夹具，速度重映射到 `/culvert_test/nav2/cmd_vel`。
