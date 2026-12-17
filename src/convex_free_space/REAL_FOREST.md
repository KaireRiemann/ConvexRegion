# real_planner 森林场景在线提取

2026-12-10：已将 real_planner 的 `forest.pcd` 原样复制到
`src/marsim/perfect_drone_sim/pcd/real_planner_forest.pcd`，并完成一次
1 m/s、60 s 的在线局部提取测试。原始 real_planner 文件未改动。

地图含 281,253 个点，XYZ 范围分别为 [-28.100, 50.231]、[-17.413, 6.413]、
[-0.595, 14.993] m，约 78.3 × 23.8 × 15.6 m。
SHA256：`7b08e930b7c76c214576ad2e9df76d3de1e5c4cb232c372c535a427ecdcb4b2d`。
来源完整路径见 PCD 旁的 `real_planner_forest.SOURCE.txt`。

## 运行方式

在工作区根目录生成独立的森林测试路线；依赖 NumPy、SciPy、PyYAML 和 Matplotlib。
使用已复制的点云即可重建，无需再访问原始 real_planner 仓库：

```bash
python3 src/convex_free_space/scripts/prepare_real_forest.py \
  --source src/marsim/perfect_drone_sim/pcd/real_planner_forest.pcd
```

在 ROS Noetic 环境（本机为 `ros1_noetic` 容器的 `/root/ws/convex_map_ws`）中：

```bash
source devel/setup.bash
roslaunch convex_free_space real_forest_online.launch
```

默认打开 RViz，速度 1 m/s，运动 60 s；可设置 `duration:=240` 查看更长路线。
MARSIM 需要可用的 OpenGL 显示。原来的 `marsim_online.launch` 默认地图、路线不变。
`maps/` 是生成目录，新检出后必须先执行准备脚本。

准备脚本在 z=2 m 生成约 235.6 m 的预设测试路线。障碍投影采用 z±0.45 m
点云、0.2 m 栅格和 0.6 m 平面膨胀；路线点和线段中点到原始点样本的最小距离
为 0.547 m。这是仿真测试运动，不是在线规划器，也不是连续实体障碍的碰撞证明。
点云真值仅供传感器模拟和测试路线生成；提取器的已知自由空间仍来自在线激光扫描与 ROG-Map。

## 当前默认配置（2026-12-17）

`real_forest_online.launch` 使用 90% 已知自由体积目标、50% ROI 概率格几何预算、K=4 分轮 FIRI、按列分离、Shortcut 和四候选增益补采。局部窗口仍为 7 × 7 × 4 m，分辨率 0.2 m，跨帧复用和严格双重覆盖关闭。独立启动通用 `marsim_online.launch` 保留原有 80% 目标及固定三轮策略。

基础并集每轴分成 2 份，边界按需细分到每轴 8 份。可传 `boundary_subdivisions:=4` 或 `adaptive_coverage:=false` 做对照。查看 `/convex_cover/metrics` 中的 `base_coverage_lower_bound`、`coverage_lower_bound` 和 `boundary_seconds`。详见 [两次在线路线对照和认证规则](issues/008-adaptive-coverage.md)。

## 历史设置与结果（2026-12-10）

流程为 PCD → MARSIM 模拟激光 → ROG-Map → 局部体素快照 → 采样/FIRI →
安全修复与平面精简 → 覆盖累计 → 最终完整体素安全认证 → 发布凸区域。
保持名义 7 × 7 × 4 m ROI、0.2 m 分辨率、80% 目标、2³ 子体素覆盖认证、
几何输出不超过 float32 ROI 载荷的 50%。本次未启用跨帧复用，与现有默认配置一致。
障碍分离性能问题仍单独记录在 [CFS-001](issues/001-obstacle-separation-witness-cost.md)。

实际快照为 34 × 34 × 20 体素（6.8 × 6.8 × 4 m，受栅格对齐影响），
对应 float32 载荷 92,480 B、几何预算 46,240 B。此预算是保留的输出几何载荷，
并非进程总 RSS 限制。采集了全部 695 个快照；完成 534 次提取。
下表统计运动开始至少 8 s 后、按源快照关联的 456 次完整处理，包含未达到目标的结果。

| 指标 | 结果 |
|---|---:|
| 达到 80% 覆盖 | 112 / 456（24.6%） |
| 提前触及几何内存预算 | 344 / 456（75.4%） |
| 认证覆盖率：均值 / 最低 | 74.98% / 64.55% |
| 凸区域数：中位数 / 最大 | 81 / 89 |
| 核心提取：中位数 / P95 | 118.4 / 134.2 ms |
| 完整处理：中位数 / P95 / P99 | 128.3 / 145.5 / 150.1 ms |
| 源快照至输出：中位数 / P95 | 205.6 / 262.9 ms |
| 完整处理低于 100 ms | 72 / 456 |

完整处理计时包含转换、核心提取、最终认证、序列化和发布等；源快照至输出还包含
等待/传输。全 695 次建图平均 23.9 ms、P95 29.2 ms，不能与提取时间简单相加作为端到端延迟。
提取输入采用最新帧策略，完成序列之间跳过 159 帧；录制快照未丢失。

运动阶段核心分项平均：FIRI 53.8 ms、平面精简 20.8 ms（其中分离见证维护
18.9 ms）、采样 11.5 ms、覆盖扫描 11.4 ms、安全修复 6.9 ms。
父子计时不可重复相加。当前 FIRI 总耗时明显高于采样，平均每帧约 77.5 次 FIRI；
同时，复杂障碍使几何预算成为达到 80% 覆盖的主要限制。这里不能据单次场景运行认定
预算内不存在更优分解，只能说明当前算法没有找到达标结果。

在线输出保留原有完整 blocked voxel（占据和未知）安全认证；另外对录制数据每隔
10 帧抽取一次，共 70 帧离线重放，全部通过独立覆盖率核验、完整体素安全认证和
几何预算检查。安全性结论针对当前体素地图，不等同于原始物理场景完备性。
本次没有调整核心算法或放宽约束，也不是森林场景复用开关的 A/B 性能比较。

## 图像与原始数据

本机结果位于工作区 `results/marsim_online/real_forest_1m_20261210/`：

- `forest_sections.png`：实际轨迹、两个局部窗口、输出半空间的 z=1.9 m 水平切片。
  灰色为当前占据或未知，白色为已知自由，蓝色为凸区域截面。
  标注覆盖率是三维认证下界，不是二维图中的面积比。
- `online_015.png`、`online_030.png`、`online_045.png`、`online_060.png`：实际 RViz 截图。
- `online_*_map.json`：截图采集时最近一次区域输出，携带其源序列；RViz 与 JSON
  异步采集，不能保证对应同一显示帧。切片背景则从 bag 按 JSON 源序列精确匹配。
- `summary.json`、`extract.jsonl`、`metrics.jsonl`、`mapping.jsonl`、`odometry.csv`、`snapshots.bag`。
- 独立审计：`results/real_forest/audit_stride10.jsonl`。

密集窗口 A（源序列 168）：79 个区域、71.3% 覆盖、125.9 ms 核心提取，触及预算。
较开阔窗口 B（源序列 469）：49 个区域、80.0% 覆盖、70.2 ms 核心提取，达到目标。
本次只飞行了预设路线前 60 m，没有遍历整张森林地图。

重新采集时使用新的输出名称，在 ROS 环境执行：

```bash
python3 src/convex_free_space/scripts/benchmark_marsim.py \
  --name real_forest_new --speed 1 --duration 60 --cold --render --record-snapshots \
  --sim-config "$PWD/src/convex_free_space/config/marsim_real_forest.yaml" \
  --path "$PWD/maps/real_forest_path.json"

python3 src/convex_free_space/scripts/export_snapshot_grids.py \
  results/marsim_online/real_forest_new
```

在具有 Matplotlib 的环境中绘制匹配快照的切片：

```bash
python3 src/convex_free_space/scripts/plot_real_forest.py \
  --run results/marsim_online/real_forest_new
```

固定快照的完整冷启动/复用对照方法见 [REPLAY.md](REPLAY.md)。
