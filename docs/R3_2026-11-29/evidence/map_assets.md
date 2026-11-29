# 冻结先验地图与第二轮入口

2026-11-29，北京时间 UTC+8。本节中的 G3 是第三轮归档的 `map_gravity`，G2 是第二轮自己的重力系。两轮都没有外部全局原点与航向基准。

## 地图及加载

| 项目 | 文件或实测值 |
|---|---|
| 第三轮冻结源 | `/data/robot/maps/fast_livo2/runs/corridor03_20261128T072245Z_tzunG9/full_z_5R7iGB/structure/map_after.pcd`，6,962,792 个 XYZI 点，SHA256 `c77cc28f0065104dfc0545b192ac544dcad2d4234c2e235633815704a676234e` |
| 配套 C 轨迹 | 同目录 `trajectory_after.tum`，1,287 个位姿，SHA256 `51e37f2e04c92d4fdeef92fc719ee52a653dd716445272f36d6bff16a6124dac` |
| 工作器先验 | `prior_xyz_006m.pcd`，2,021,150 个 XYZ 点，24,253,933 字节，SHA256 `fd40af24e478a4897cca398bb824c555cff79df2557f63dc39dae36634a25fc4` |
| 平面清单 | `manifest.json` 内含相对 PCD 路径、地图 ID、版本、SHA256、坐标、单位、重力与原点。索引另列原件及派生文件逐项校验 |
| 板端目录 | `/data/robot/navigation_dev/r3_20261129/map` |
| Windows 目录 | 项目内 `artifacts/R3_2026-11-29/map` |

原图已在 G3。工具使用全部输入点，以原点固定的 6 cm 三维体素对 XYZ 求算术均值，输出供注册工作器直接读取的 XYZ 二进制 PCD，并保留全空间范围。工作器原图上限为 500 万点。导出坐标范围为 X −6.920 至 63.690 m，Y −45.248 至 100.429 m，Z −4.003 至 8.637 m。Windows 和 RK3588 分别从第三轮原件计算，地图、代表子图与索引 SHA256 逐项相同。[地图索引](map_index.json) · [工作器清单](map_manifest.json)

起始房间、房间至主廊交会、直走廊、北端转弯各保存一个半径 12 m 的全密度先验子集，中心取 C 轨迹第 0、155、240、333 行（首行为零）。点数分别为 323,733、406,484、143,162、240,821。Windows CloudCompare 同一批次成功读取主图与四份样图，读取点数与索引全部相符。这四个 PCD 供人工查看，供算法查询的目标由 R2 在全图树上动态构建。[实际读取日志](map_cloudcompare.log)

板端 R2 正常调用 Python 的 `map_request` 读取平面清单，然后向已安装的 C++ 工作器发送 load。一次加载 1,108 ms、进程峰值 RSS 124,748 KiB，建立 815,307 点细层、164,941 点粗层。10 m 请求在房间、交会、主廊、北端分别取得 104,246、135,578、51,000、86,291 个细层点。起始位置移至同格 0.2 m 时命中，查找耗时 0.053 ms。移至 0.8 m 时换格重建。相邻两格扩展球在 6 cm 先验中分别包含 288,009 和 314,382 个点，交集 288,009，交并比 0.916。访问其他区后返回原点需要重建，最多同时保留两个缓存项。查询图外返回 `insufficient_submap`，全域大半径请求返回 `submap_point_limit`。测试用极小匹配预算在完成查询后立即退出，另以充分预算运行真实第二轮首帧，ICP 耗时 171 ms，内点率 0.9903、内点 RMSE 0.05865 m。[板端完整 JSON 返回](map_worker_validation.json)

## 两次起始位置与可用粗初值

第三轮 C 首 IMU 位姿在 G3 为 (0.010, 0.020, 0.027) m，横滚、俯仰、偏航为 (−1.24°, +19.80°, −0.27°)。第二轮取原生 `front_static/keyframes/clouds/0.pcd` 的 10,227 个 IMU 系点、同戳首行 IMU 里程计和本次 IMU 初始化重力。实测固定倾角为 −1.68°、+20.79°。第二轮独立坐标系中的首帧航向 −0.74°，其北向未作外部标定。时间戳 1590192138200438528 ns 对应历史测量时钟。

入口几何核验先按原始点行号保留每三点中的一点，另外两点用于生成六个高度带的平面相关图。搜索覆盖整张冻结地图 XY，中心网格 0.25 m、航向步长 10°、初始高度假设约 0 m。取 20 个分离粗峰，以重力给定倾角细化平移、偏航。每个候选再对 2,529 个同帧保留体素计算至先验的 3D 最近邻距离。首选 IMU 位置约 (0.004, 0.010, 0.033) m，航向 +0.36°，P50/P90 距离为 0.029/0.049 m，98.85% 在 0.20 m 内。次优位置约 (3.69, 5.16, 0.03) m、反向 179.93°，P90 升至 0.201 m，仍有 89.92% 在 0.20 m 内。单帧搜索保留该空间歧义且不授予跟踪状态。同帧点之间存在空间相关性。[20 个候选与同帧保留点评价](map_entry_geometry.json)

由首帧几何拟合估得，两轮首帧 IMU 位置相距约 0.013 m，姿态相差 1.34°。用这一次拟合倒推出的 G2 至 G3 近似变换平移 (0.015, 0.020, 0.033) m，航向约 +1.10°。这些是跨次点云的一致程度，独立位置及航向误差仍未知。

运行入口采用人工取整的 IMU 位置 (0, 0, 0) m、航向 0°，保留第二轮初始横滚俯仰。约定入口范围 X、Y 各 ±1 m、Z ±0.35 m、航向 ±15°。两个入口假设共用 `third_run_start_room`，第二个采用 (0.5, −0.2, 0) m、航向 +8°。每个入口矩阵都表示首帧雷达至 G3 的变换，按 `T_G3_L0 = T_G3_I0 × T_I_L` 计算。归档 `metadata.txt` 给出 `R_I_L = I`、`t_I_L = (−0.011, −0.02329, +0.04412) m`。此粗值的依据仅限已核对的两轮历史起始场景。[单候选](map_entry_second.json) · [双候选](map_entry_second_multi.json) · [坐标链与输入校验](map_entry_sources.json)

## 复算入口

以下命令从 `culvert-navigation` 根目录执行。结构源目录必须包含前表所列第三轮 C 图和同阶段轨迹。第二轮前端目录为 `z_geometry_20261128/front_static`。

```text
python scripts/r3/map_prior.py --structure <第三轮structure目录> --out <新建地图目录>
python scripts/r3/map_entry.py --frontend <第二轮front_static目录> --map-dir <地图目录> --metadata <新建证据目录>/map_entry_sources.json
python scripts/r3/map_entry_geometry.py --frontend <第二轮front_static目录> --map-dir <地图目录> --out <新建证据目录>/map_entry_geometry.json
python scripts/r3/map_validate.py --map-dir <地图目录> --frontend <第二轮front_static目录> --server <R2工作器> --io <R2的localization_io.py> --out <新建证据目录>/map_worker_validation.json
```

地图构建仅需 NumPy。入口与几何核查需 NumPy、SciPy。板端已有私有 Python 依赖路径 `/data/robot/livo_pgo_dev/backend_dev/pydeps`。本次工作器为 `/home/orangepi/culvert_navigation_ws/r2_runs/run_kxRymzMm/install/culvert_registration/lib/culvert_registration/registration_server`，SHA256 为 `912f30512f2d6ebea6febd13583a5d37982b85e1b91cb5a9b28d9b60a9da8cad`。文件中的板端墙钟与 Windows 记录有偏差，扫描关联使用历史测量戳。
