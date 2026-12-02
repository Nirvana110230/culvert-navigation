# 固定巡检路线与虚拟底盘

基于连续定位提交 `22c96a4aea4a642287a26c537d1ef5b35fa5446b` 与 Nav2 Humble 1.1.20。板端使用 ROS 2 Humble 和第一部分私有 Nav2 前缀。零速与安全速度只在 simulation 模式发布到 `/culvert_test/navigation/safe_cmd_vel`。现场 dry-run 仅输出 `/culvert_test/nav2/cmd_vel` 供观测。部署不需要 Gazebo。

## 板端构建和运行

将本目录及 `src/culvert_route_control` 放入新工作区，默认同级既有部署为 `continuous_20261202`。将构建动作限制在新包。

```bash
cd ~/culvert_navigation_ws/route_20261202
source ../continuous_20261202/scripts/continuous/env.sh
colcon build --packages-select culvert_route_control --cmake-args -DCMAKE_BUILD_TYPE=Release
ctest --test-dir build/culvert_route_control --output-on-failure
bash scripts/route_navigation/start.sh simulation branch
bash scripts/route_navigation/status.sh
bash scripts/route_navigation/view.sh route
bash scripts/route_navigation/stop.sh
```

可选场景 `straight`、`curve`、`branch`、`obstacle`、`obstacle-rear`、`gap`、`faults`、`real`。`start.sh history r5-gap` 以既有测量流重建导航接口，保持路线未启动。`simulation … --manual` 等待同域任务服务。默认离线域 231。可通过 `--map`、`--route` 明确指定数据。真实第三轮资产来自现场数据，在板端私有 `assets/r3/` 下为 `corridor.yaml`、其 PGM 与 `route.json`。公共仓库的合成地图可由 `nav2/generate_fixtures.py` 重建。

```bash
source scripts/route_navigation/env.sh
ros2 service call /culvert/navigation/start std_srvs/srv/Trigger '{}'
ros2 service call /culvert/navigation/pause std_srvs/srv/Trigger '{}'
ros2 service call /culvert/navigation/resume std_srvs/srv/Trigger '{}'
ros2 service call /culvert/navigation/cancel std_srvs/srv/Trigger '{}'
```

Route JSON 使用 `frame: map`、`id` 与 `segments`。每段提供 `name`、`direction`（1 或 −1）、`speed`、可选的 `dwell_s` 和 `points`（X/Y/车身偏航，单位 m/m/rad）。倒车位置按行进顺序排列，车身朝向与位置行进方向相反。整个路线以及当前轮廓通过静态已知自由格检查。收到停车、障碍、定位失效或外部优先信号后归零并取消 FollowPath。恢复需定位重新达到 TRACKING、里程计确认静止、旧 Action 返回终态及显式 `resume`。

## 现场输入

`start.sh dry-run real --domain 215` 使用同域已有的连续定位和唯一测量钟。若只启动了第五轮 P1/R3.4，可提供同一运行的 `--p1-session FRONTEND_RUN` 启动该会话连续定位和原始 IMU 测量钟；启动前会检查相关发布者。使用 `--cloud TOPIC` 接入机载实时单帧 PointCloud2。第五轮驱动的 `/livox/lidar` 是 CustomMsg，可以在板端另一个终端使用 `ROS_DOMAIN_ID=215 bash scripts/route_navigation/cloud_bridge.sh` 转换为 `/culvert/navigation/obstacles`，由定位节点提供 `livo_lidar` TF。转换保留扫描头戳和观测坐标，现场需复查单帧时延、覆盖、盲区和 TF。

`view.sh` 支持 `route`、`gate`、`localization`、`speed`、`graph`、`rviz`。最后一项需板端图形会话及 RViz2。每次运行目录保存地图哈希、系统日志、进程资源及该工况原始统计。地图生成入口为 `build_map.py --help`。实测底盘尺寸、安装外参与制动前，应使用现场 dry-run 检查坐标、障碍和速度，不连接动力输出。
