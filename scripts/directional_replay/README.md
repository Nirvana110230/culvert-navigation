# 方向观测 DDS 对照回放

`export_events.py` 用归档的实测单调到达顺序生成事件 CSV。可以从第一条测量钟起截取前缀，后续窗口沿用该前缀建立的定位状态。方向包从同戳旧方向位姿及状态重建，CSV 保留两者各自的观察时刻。

```bash
python3 scripts/directional_replay/export_events.py "$recorded_run" "$events_csv" --seconds 285.20
python3 scripts/directional_replay/replay_dds.py "$events_csv" --check-only
```

在待验工作区载入 Humble 和该候选的安装环境，使用已分配的空域并限制在本机。将 `localizer` 指向一份已安装的候选连续定位 ELF。将 `gravity` 指向同次 P1 的重力 JSON 或对应的 `gravity.yaml`。

```bash
source /opt/ros/humble/setup.bash
source "$candidate_install/local_setup.bash"
export ROS_DOMAIN_ID="$assigned_empty_domain" ROS_LOCALHOST_ONLY=1
python3 scripts/directional_replay/replay_dds.py "$events_csv" \
  --localizer "$localizer" --gravity "$gravity" --output "$new_run"
```

同一进程以记录的单调间隔广播 `/clock`、P1、完整观测和结构化方向观测。两个节点使用同一 ELF、外参、录得的重力和延迟 P1 回放档，`c11_directional` 单独订阅方向观测。各自的心跳、诊断、里程计、TF 和派发日志保存在输出目录下。派发日志保留原时刻和本次发送时刻，汇总记录输入哈希和派发延迟。进程要求 `profile=replay`、实车许可关闭和 `/cmd_vel` 无发布者。

`summarize_dds.py` 按实际发布钟和接收端租约复算连续资格、最长中断及完整参考戳。`--window` 接受原测量钟上的绝对纳秒边界，并保留请求范围和本次实际覆盖范围。
