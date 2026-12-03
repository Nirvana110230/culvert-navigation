# Culvert GICP Localization V1.0

正式定位版本冻结 FAST-LIVO2 P1、small_gicp R3.4 和 C1.1。P1 提供高频相对位姿，R3.4 在第三轮 C 图上低频纠偏，C1.1 维护定位连续性及 `map → odom → base_link`。R3.4 沿用第五轮实际签发的 PoseStamped，包括原轴向有限签发。R3.5 及其有界方向接口仅供研究复算。

| 项目 | 判定 |
| --- | --- |
| 定位软件冻结、离线基线 | GO |
| 第六轮手推采集 | 软件及存储准备完成后，由当天传感器启动检查放行 |
| 最终导航外参与定位门限 | 待现场验证 |
| STM32 自主动力控制 | NO-GO |

[发行清单](MANIFEST.json)锁定源码、先验身份和程序指纹。[定位运行锁](runtime.sha256)、[标定与地图资产锁](prior-assets.sha256)、[R3.4 参数](r34-live.normalized.yaml)、[ROS Humble 软件包](packages.lock)及[可选 Nav2 运行锁](nav-runtime.sha256)用于实机预检。P1 的相机内参、LiDAR–相机及 IMU–LiDAR 外参均内联在冻结展开 YAML，并由原建图入口验签。C1.1 的 IMU–车体外参仍为工程测试值，现场同步绝对曝光对准和车体标定属于独立验收。第三轮先验为 `corridor03_structure_C / R3-20261129-v1`，6 cm，2,021,150 点。

## 运行约定

默认现场档为 `live_test`，P1 测量年龄门保持 250 ms，回放延迟档保持关闭。C1.1 状态的 `localization_eligible` 表示定位数据在当前观测条件下可用，`motion_allowed` 及 `recommended_speed_mps` 在本版本始终为 false 和 0。Nav2 dry-run 可以使用定位资格及 `localization_speed_ceiling_mps` 计算隔离速度。单独采用延迟档离线复算须明确注明输入时序和参数。

`~/culvert-locate` 和 `~/culvert-map` 共享第五轮系统服务、雷达、相机、录包、P1 及 R3.4 的入口锁。正式定位入口为每次 RUN 启动一套 C1.1 和一个公开 `/clock`，两条链以已资格化的同一 MID-360 IMU 时间轴为测量时间，R3.4 保持原先的内部 IMU 时钟检查。ROS 域 215、仅本机通信。P1 归档 TF 使用历史私有名称，C1.1 拥有正式导航 TF。系统服务与 SSH 生命周期独立，使用本次重力事件、现场目录标识及启动锁绑定记录。Nav2 进程启用失败时可继续定位。

## 安装与回退

板端目标目录为 `/data/robot/releases/culvert-localization/v1.0.0`。从 `v1.0.0` 取本目录、保留 LF 文本，运行 `chmod +x culvert-locate`。部署者另外写入该标签解析的 40 位提交至 `deployment-revision`，用 `sha256sum` 为 `culvert-locate env.sh session.py live.yaml replay.sh observe.py MANIFEST.json runtime.sha256 nav-runtime.sha256 packages.lock r34-live.normalized.yaml prior-assets.sha256` 生成 `release.sha256`，再执行 `./culvert-locate verify`。验证通过后将 `~/culvert-locate` 链接指向这个脚本。原 P1/R3.4 与 C1.1 依赖须按发行锁安装。历史回放使用保留的第五轮小型状态导出。

回退时先执行 `~/culvert-locate stop`，等原现场服务正常收尾。需返回旧 P1/R3.4 现场功能时，可执行 `~/culvert-map start NAME --minutes MIN` 或原 `~/culvert_navigation_ws/p1_r34_field_20261201/scripts/field/start.sh`。旧 C1 复算入口为 `~/culvert_navigation_ws/continuous_20261202/scripts/continuous/control.sh`，使用独立回放域与原重力参数。若要停用新入口，从空闲状态移除自己部署的 `~/culvert-locate` 符号链接即可，发行目录保留。R3.5、方向融合与原 C1 的源码提交见清单。

[操作手册与第六轮试验指南](使用手册与第六轮实验指南.md)
