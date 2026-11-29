# R3 原始 Bag 回放与冻结扫描核验

本轮在 Orange Pi 5 Ultra／aarch64／ROS 2 Humble 上，用第三轮现场实际运行的 candidate_z 前端和新构建的 R3 测试适配器，分别回放第二轮和第三轮的原始相机、雷达与 IMU。观察器收到第二轮 1,002 对、第三轮 497 对同戳的前端状态和点云。两轮第一帧均用于建立差分速度基线，随后每次适配器输出的里程计、点云、动态 TF 三者同戳。[第二轮原始观测](frontend_round2/frontend_capture.json) · [第三轮原始观测](frontend_round3/frontend_capture.json)

## 选段与输入

第二轮历史轨迹在原 Bag 第 73 秒仍接近起始位置，到第 78 秒已明显运动，第 98～113 秒发生较大转向。短段使用连续分片 0～11，从 0 播到 150.779 秒。长段延伸到分片 28，覆盖 361.598 秒和实际进入走廊的运动。两份索引都链接到 R3 专用只读分片池。每个 SQLite 文件逐件核对 Windows 归档 SHA256，并经 SQLite quick_check 检查，保留原始 7 个话题、CDR 字节、存储时间和分片名。后台播放器只发送前端所订阅的三个传感器话题。[第二轮历史轨迹抽查](frontend_round2_selection.json) · [短段索引](frontend_round2/slice.json) · [长段索引](frontend_round2_362_slice.json)

第二轮共传 29 个原始分片，原件共 15,640,047,616 字节，zstd 数据流 10,801,598,244 字节。Windows 回执文件从创建到最后写入共 446.09 秒，双路合计压缩流约 23.09 MiB/s，折合原始文件约 33.44 MiB/s。这个区间包含分片端到端校验。第三轮从板端原袋复制连续分片 9～14，覆盖原 Bag 第 113.505～187.890 秒，含运动前约 20 秒静止时间。每个副本与板端原件的 SHA256 一致。[第二轮逐件回执](frontend_round2_transfer.jsonl) · [传输统计](frontend_transfer_summary.json) · [第三轮历史轨迹抽查](frontend_round3_selection.json) · [第三轮短段索引](frontend_round3/slice.json)

## 前端身份与坐标系

| 项目 | 本轮值 |
| --- | --- |
| candidate_z ARM64 ELF SHA256 | `9e9fc891dcef46c6859e215467fb1ad9620a7f215a6991e60e9b9eef22fe0bcd` |
| R3 测试适配器 ARM64 ELF SHA256 | `e13a2c2699f12cf0c15144d67a779b657424e8fd01da938c923562be8a521171` |
| 第三轮现场 resolved.yaml SHA256 | `803f4b6445a6386c0af0fc9c1ee75792bdda0470bae34ecf05e710f22b0e1581` |
| 回放 resolved.yaml SHA256 | `2c402d29366999d536d7774d3b6bf3e1fd829789c955052c7fe359f15c8c6e94` |
| 话题与帧 | 状态 `/culvert_source/state` 为 `camera_init → imu`，扫描 `/culvert_source/scan` 在 `livo_lidar` |
| 雷达到 IMU | `T_I_L` 旋转为单位阵，平移为 `[-0.011, -0.02329, 0.04412]` m |
| 隔离设置 | ROS 域 83，DDS 只用 localhost；测试底盘外参配置标记 `SYNTHETIC_TEST_ONLY` |

每次启动都用 ROS 参数服务读取前端实际的 83 个参数。相对第三轮现场只覆盖 `use_sim_time=true`，保留 `imu.interval_deskew=true`、`imu.static_rate_update=true` 以及相机内外参。按原 Bag 存储时间 1× 发送原始序列化消息，`/clock` 取单调递增的原始 IMU 消息戳。现场历史轨迹的选段索引用 Bag 存储时间，冻结扫描、同戳检测和几何计算全部用原测量的估计器戳。板端与工作站各自的墙钟只用于运行记录；本轮运行日期按 Asia/Shanghai 均为 2026-11-29。[ELF、脚本、配置与索引校验和](frontend_round2/sha256.txt) · [实读参数](frontend_round2/active_parameters.json) · [测试外参](frontend_round2/adapter.yaml)

## 前端与适配器实测

| 指标 | 第二轮，0～150.779 s | 第三轮，113.505～187.890 s |
| --- | ---: | ---: |
| 前端实际收到雷达／IMU／图像 | 1,515／30,159／1,485 | 744／14,878／744 |
| 同刻源对／适配器 odom、cloud、TF 三件组 | 1,002／1,001 | 497／496 |
| 源对首末测量戳频率／到达墙钟频率 | 6.759／6.761 Hz | 6.730／6.730 Hz |
| 源姿态相对首姿最大位移／最大旋转 | 6.533 m／179.216° | 3.571 m／179.850° |
| 冻结扫描数／完整 XYZI 点数 | 297／1,572,642 | 149／860,620 |
| 适配后全部 XYZ 最大分量误差 | 6.342 × 10⁻⁷ m | 6.342 × 10⁻⁷ m |
| 原始强度差／odom 与动态 TF 的数值差 | 0／0 | 0／0 |
| 约每秒抽样的前端计算耗时 P95 | 63.07 ms，145 个周期样本 | 52.36 ms，72 个周期样本 |
| 前端整次监控峰值 RSS | 611.89 MiB | 559.97 MiB |
| 播放器耗时折算的实际倍率 | 0.973× | 0.968× |

两轮所有订阅输入均有 DDS 确认，前端计数等于 Bag 中相应话题数量。EOF 时前端分别保留 1／1 帧图像、35／37 条 IMU 和 0／1 帧雷达等待后续时序窗口。源接口在一次 LIO 更新具备匹配约束、有效去畸变参考时刻与有效点序时才发布。源频率与原始雷达包频率分别按各自的消息计算。两轮输出诊断末值均为 `rejects=0`、`pair_stamp_diff_ns=0`。第三轮短段运行前半段另有较长第二轮分片的后台搬运和校验，第三轮资源值单列。[第二轮计数及资源](frontend_round2/frontend_summary.json) · [第三轮计数及资源](frontend_round3/frontend_summary.json)

## 冻结格式与复验

仅按完整、严格同纳秒的源状态和源扫描组成输入，每个绝对传感器时间的 0.5 秒区间取第一对。CSV 中 `stamp_ns,pcd,points,tx,ty,tz,qx,qy,qz,qw` 给出估计器戳、相对 PCD 路径、完整点数和 `T_W_L = T_W_I × T_I_L`。每个 PCD 保留 `livo_lidar` 坐标的全部 XYZI，四个字段均为小端 float32。板端复算器另从完整源状态 CSV 组装 4×4 矩阵，第二轮逐帧比较的平移／旋转矩阵最大分量差为 2.22 × 10⁻¹⁶ m／4.44 × 10⁻¹⁶，第三轮为 4.44 × 10⁻¹⁶ m／0。Windows 回读时对两轮全部 446 个 PCD、两个索引和两个原始参数/资源证据包分别验算。[第二轮回读核验](frontend_round2/transfer_verification.json) · [第三轮回读核验](frontend_round3/transfer_verification.json)

从 `culvert-navigation` 工作目录执行以下命令，可分别复验两套本地冻结输入。大文件在 `artifacts/R3_2026-11-29/frontend/`。核验覆盖纳秒戳唯一、按 0.5 秒规则重新选帧、逐点有限性、PCD 布局、每件哈希和全帧 `T_W_L` 重算。

```powershell
python -B scripts/r3/freeze_verify.py artifacts/R3_2026-11-29/frontend/round2_150
python -B scripts/r3/freeze_verify.py artifacts/R3_2026-11-29/frontend/round3_74
```

板端已安装的启动器在 `/home/orangepi/culvert_navigation_ws/r3_20261129/scripts/r3/`，私有 Bag 在 `/data/robot/navigation_dev/r3_20261129/bags/`。执行 `bash r3.sh replay round2_150 none` 可另开独立结果目录重跑短段。原始两次单前端运行启动器的 SHA256 为 `033f7b764c69c4dbaf32a2a059ef3772b9bf797ffc9c751dd20b24a1419315d5`。现用启动器补充了可查询的 PID 指针、定向停止和独立复算。板端实测定向停止后收到退出码 130，六个曾记录的直接子进程均已退出，运行锁释放，并保留中断标记。[原始启动器快照](frontend_baseline_wrapper.sh) · [定向停止实测](frontend_stop_probe.json)

## 固定 1.10 s 完整组年龄门后的短段

固定配置短段为 `round2_150_gicp_rRFoPdlG`，每个四分之一测量区间分别提交 73、72、72、73 组，共 290 组、301 个候选回复。与下文同一个独跑基线逐项对照，1,002 个源戳和 297 个冻结 PCD 相同；两组前端全程计算周期抽样 P95 为 63.07、77.35 ms。该次的状态、资源解释及长段指标已计入[R3 技术报告](../R3技术报告.md)。[最终配置资源对照](frontend_comparison_final.json) · [冻结扫描核验](live_short/freeze_verification.json)

## 改用二进制点阵传输后的短段

独跑 `round2_frontend_alone_R8GWP1El` 与本次迭代短段 `round2_150_gicp_SgnVa1WG` 使用相同的第二轮原始 Bag、前端 ELF、前端与适配器参数、时钟和观察器。联合组在 8 m 半径、2 线程、500 ms 单候选预算下运行，使用 `/dev/shm` 临时目录中的二进制 float32 XYZ 点云供数值工作进程读取。联合在整个 148.100 秒的源输出时段内提交 291 组、收到 291 条组结果和 299 个候选回复。四等分对应 73、72、73、73 组提交，间隔 P95 为 0.521 秒，最长 0.641 秒。[该轮短段条件](frontend_joint_gicp_binary/localizer.yaml) · [完整负载与差值](frontend_comparison_binary.json)

| 确认持续匹配的共同监测区间，第 13～148 秒 | 独跑 | 联合 GICP |
| --- | ---: | ---: |
| 整板 CPU 忙碌率 | 28.86% | 35.44% |
| 前端 CPU，一核为 100% | 140.38% | 130.96% |
| 前端峰值 RSS | 611.88 MiB | 613.18 MiB |
| 定位节点 CPU／峰值 RSS | — | 46.35%／124.90 MiB |
| 配准子进程 CPU／峰值 RSS | — | 15.87%／214.43 MiB |
| 板端热区最高温度 | 56.38 °C | 59.15 °C |
| 系统最低 MemAvailable | 14,062.09 MiB | 13,931.84 MiB |

两组均接收 1,515 条雷达、30,159 条 IMU 和 1,485 条图像，产生相同的 1,002 个源戳和 1,001 个适配器输出组，全部 297 个冻结 PCD 哈希逐项相同。源消息平均到达频率为 6.761／6.762 Hz，到达间隔 P95 为 213.89／221.37 ms。全程约每秒采一个前端计算周期，独跑／联合分别得到 145／144 个样本，P50 为 30.46／31.62 ms，P95 为 63.07／77.38 ms。本次观察到计算周期 P95 增加 14.31 ms，源输出数量持平。两组 1× 播放器含启动、发现、传输与确认的墙时分别为 154.95／155.31 秒。两次监测初始热区最高温为 53.62／51.77 °C，每组一次。[正式资源复算](frontend_comparison_binary.json)

```powershell
$a = 'artifacts/R3_2026-11-29/frontend'
python -X utf8 -B scripts/r3/frontend_compare.py "$a/round2_150" "$a/joint_gicp_binary_150" docs/R3_2026-11-29/evidence/frontend_comparison_binary.json
```

## 早期联合运行的实际负载

第二轮独跑 `round2_frontend_alone_R8GWP1El` 与 GICP 联合 `round2_150_gicp_MEFVi2L9` 读取同一组原始分片。独立核对 10 项输入、程序或观测工具 SHA256、83 项实读参数、播放器与传感器计数后，两次均得到相同的 1,002 个源戳、1,001 个适配器输出组和 297 个逐文件哈希相同的冻结 PCD。1× 播放器从启动至消息确认结束分别耗时 154.95 秒与 156.03 秒。较早的 `7RpUB5f6` 只有 3 组提交、6 个候选回复，提交时间跨度 1.60 秒，单独保留该次负载记录。[同条件计算结果](frontend_joint_gicp/observed_workload_comparison.json) · [早期空载记录](frontend_joint_early_lost/workload_audit.json)

此次联合处理了 167 组提交、198 个候选回复。按整段源时间四等分，提交数分别为 72、72、23、0。首末提交覆盖 85.70 秒，连续提交间隔中位数 0.517 秒、P95 为 0.521 秒、最大 1.121 秒。在实际匹配跨度内，两次前端各抽到 83 个计算周期，计算耗时 P95 为 66.35／66.38 ms。全段均抽到 145 个周期，对应 P95 为 63.07／72.93 ms。前端的 `processing.csv` 约每秒记录一个当时的计算周期，样本同时包含 LIO 与 VIO。两次全段源消息到达频率为 6.761／6.760 Hz。[资源、时延分布与负载分段](frontend_joint_gicp/observed_workload_comparison.json)

| 监测器启动后第 14～85 秒 | 独跑 | 联合 GICP |
| --- | ---: | ---: |
| 整板 CPU 忙碌率 | 29.10% | 36.08% |
| 前端 CPU，一核为 100% | 139.64% | 128.98% |
| 前端峰值 RSS | 562.29 MiB | 556.66 MiB |
| 定位节点 CPU／峰值 RSS | — | 55.03%／127.35 MiB |
| 配准子进程 CPU／峰值 RSS | — | 25.64%／174.06 MiB |
| 板端热区最高温度 | 55.46 °C | 53.62 °C |
| 系统最低 MemAvailable | 14,090.18 MiB | 13,953.88 MiB |

资源监测器在扫码前启动，并持续到末帧到达、回放结束后的排空阶段。使用这个包含关系可从每次源消息的首末单调到达时刻，求出首帧在监测器时间轴上的上下界。两组取交集、向内取整后的第 14～85 秒，落在两组对应的匹配跨度内。CPU 百分比按同一 PID 的累计 CPU 秒数差与单调实时时间计算，各进程 RSS 包含共享页。全段前端峰值 RSS 分别为 611.89／608.17 MiB，整次监测初始热区最高温分别为 53.62／45.31 °C。两组各跑一次，板温、系统空闲度和调度状态属于当次实测条件。[复算脚本](../../../scripts/r3/frontend_compare.py)

```powershell
$a = 'artifacts/R3_2026-11-29/frontend'
python -B scripts/r3/frontend_compare.py "$a/round2_150" "$a/joint_gicp_round2_150" docs/R3_2026-11-29/evidence/frontend_joint_gicp/observed_workload_comparison.json
```

## 第二轮长段真实扫描的共同初值对照

从长 Bag 回放 `round2_362_gicp_Fy56IrNI` 冻结的 719 帧中，按原索引取第 0、8、…、712 帧。90 个测量戳覆盖 355.800 秒，距最后一帧 3.000 秒。两种方法在同一块板上依次使用独立的工作进程，各测一次。共用第三轮 C 地图、`start_room_center` 入口、8 m 局部图半径、2 个线程和 500 ms 请求预算。每帧实验初值由入口姿态与本地前端自首帧的相对运动直接计算；数值结果不反馈给下一次初值。所有 90 帧都有事后第二轮结构轨迹参考，参考轨迹只用于比较。[逐帧结果](paired_frames.csv) · [原始输入、参考与校验和](paired_provenance.json)

| 指标 | GICP | ICP |
| --- | ---: | ---: |
| 数值门控接受／尝试 | 89／90 | 60／90 |
| 拒绝原因及次数 | 未收敛 1 | 粗配准 fitness 门限 30 |
| 全部尝试耗时 P50／P95 | 176.3／339.1 ms | 106.1／183.3 ms |
| 各自接受帧的局部 RMSE P50／P95 | 0.0572／0.0715 m | 0.0675／0.1259 m |
| 共同接受的 59 帧，结构参考位置差 P50／P95 | 0.0641／0.0907 m | 0.1212／0.3109 m |
| 各自接受帧中最大的结构参考位置差 | 0.921 m | 0.500 m |

独立从冻结 CSV 重算每帧 `T_map_L_at_entry × inverse(T_W_L_first) × T_W_L_current`，两种方法收到的矩阵与复算最大元素差均为 3.55 × 10⁻¹⁵。粗配准门控、局部残差和结构轨迹参考分别给出匹配内部判据与事后位置差。现场绝对真值、实际错锁率与持续跟踪状态需分别验证。[数值汇总](paired_summary.json)
