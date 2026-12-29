# LODESTAR 论文复现 · 基于 FAST-LIO2

Unofficial research implementation of LODESTAR for LiDAR–inertial odometry. The corrected full filter completes Hawkins Long Corridor without runaway drift. The paper’s reported accuracy has not been reproduced.

基于[论文](https://doi.org/10.1109/LRA.2025.3634906)附带的 FAST-LIO2 代码、作者提供的传感器配置和论文式 (1)–(16) 独立实现。提供 ROS1 在线节点、Windows / Linux 离线回放、合成运动生成器和六种运行模式。仓库不含论文全文、原始数据集及其他对照项目。

**历史观测修复**　[式（7）至（11）的推导与 38 组实测](docs/history.md)显示，旧版把同一条缓存观测最多使用了 991 次。新增 `--history-policy tempered`，让单条观测累计权重小于 1。长廊首帧启动时，位置 RMSE 从 1.7543 m 降至 **1.7210 m**，本项目单帧为 1.7287 m。静稳触发时减权版退至 2.6951 m，单帧为 2.6364 m。减权是额外的工程实验，作者没有公布相应处理方法。默认保留 `repeat` 供旧版和论文对照复跑。

**长廊实测**　[Hawkins 全序列报告](docs/hawkins.md)覆盖 2,777 帧点云和 55,957 条 IMU。修正跨帧误差坐标后，完整模式的三维位置 RMSE 从 2,244.882 m 降到 3.612 m。继续核对 FAST-LIO2 的启动、迭代、入图和重力先验后降到 **1.7543 m**。这个结果在 Windows、Linux、ROS1 上一致。**仍未复现论文表 III 的 1.386 m 和方法排名。**

直接编译补充包原版 FAST-LIO2，照原 YAML 为 **3.3090 m**。这份点云记录的是相对秒，仅改时间单位后为 **2.9004 m**。本项目单帧使用不同的前端和 18 维状态，换用 Eigen 3.3.7 和 3.4.0 后分别为 **2.6023 m** 和 **1.7287 m**。完整模式改善了平移条件数，但使用 Eigen 3.4.0 时位置误差比同构建单帧高 2.56 cm。原版与完整模式之间的误差差距无法全部归因于退化处理。

已验证 42 维窗口滤波、数据剪枝与补点、Windows 和 ROS Noetic 构建、HILTI Basement 4 的约 2.6 秒片段和带真值的 10 秒合成测试。长廊实验包括原版 ROS 节点、项目 ROS 节点、两种平台的离线回放和同前端 IKFoM 对照。

- [历史帧耦合与重复观测报告](docs/history.md) · [诊断图](results/history.png) · [复跑矩阵](scripts/audit_history.py)
- [长廊数据恢复及实验报告](docs/hawkins.md) · [十组指标 CSV](results/hawkins_metrics.csv) · [轨迹与误差图](results/hawkins_comparison.png)
- [原版与复现对照 CSV](results/hawkins_references.csv) · [原版 ROS 复跑脚本](scripts/replay_supplement.py) · [Eigen 版本对照](results/hawkins_builds.csv)
- [论文、补充代码、公式与实现选择](docs/reproduction.md)
- [实测结果、真值覆盖和限制](docs/validation.md)
- [六种模式的合成测试指标](results/motion_metrics.csv) · [旧版真实 Livox 轨迹](results/hilti_b4_head.tum) · [逐帧诊断](results/hilti_b4_head.csv)

![Hawkins 长廊实测，左侧从首帧启动，右侧等待 IMU 静稳](results/hawkins_comparison.png)

## 获取源码

```bash
git clone https://github.com/advanceHiyan/LODESTAR-Reproduction.git
cd LODESTAR-Reproduction
```

也可[下载源码 ZIP](https://github.com/advanceHiyan/LODESTAR-Reproduction/archive/refs/heads/main.zip)，解压后在含 `CMakeLists.txt` 的项目根目录打开终端。Linux 离线版和 ROS1 节点的编译方式见下文。

## Windows 编译与试跑

源码仓库不含可执行文件。使用 PowerShell 和支持 pthread 的 MinGW-w64 编译，确保 `g++.exe` 在 PATH 中。把下方 `-EigenDir` 改成包含 `Eigen\Core` 的目录，建议使用 Eigen 3.4.0。脚本会编译并运行回归测试，然后生成 `bin/windows-x64/lodestar_replay.exe`。

合成测试使用 Python 3、PyYAML 和 NumPy。离线程序从标准输入读取传感器消息，请用下面的脚本启动，每次运行选择一个新的输出目录。

```powershell
.\scripts\build_windows.ps1 -EigenDir 'D:\deps\eigen-3.4.0'
python -B scripts/demo.py --exe bin/windows-x64/lodestar_replay.exe --out runs/demo01 --all
Get-Content 'runs/demo01/metrics.csv'
```

生成六模式的 TUM 轨迹和 CSV 诊断、`truth.tum` 与 `metrics.csv`。可选绘图命令依赖 Matplotlib。

```powershell
python -B scripts/plot_demo.py runs/demo01 runs/demo01/motion.png
```

已有 ROS1 bag 时，选择与消息类型及外参相符的 YAML。以下路径是示例。不要同时向同一个实例喂入两台雷达。

```powershell
python -B scripts/replay.py 'D:\datasets\Long_Corridor.bag' --config subt_longcorridor --exe bin/windows-x64/lodestar_replay.exe --out runs/corridor_full
python -B scripts/replay.py 'D:\datasets\Long_Corridor.bag' --config subt_longcorridor --exe bin/windows-x64/lodestar_replay.exe --history-policy tempered --audit-history --out runs/corridor_tempered
python -B scripts/replay.py 'D:\datasets\Long_Corridor.bag' --config subt_longcorridor --exe bin/windows-x64/lodestar_replay.exe --mode baseline --out runs/corridor_single
```

`replay.py` 按记录顺序流式读取 ROS1 bag v2 或含单个 bag 的 ZIP，无需系统安装 ROS。支持未压缩与 bz2，lz4 压缩要求环境中已有 `lz4.frame` 或 `roslz4`。若 VLP-16 原始包的雷达话题为 `/velodyne_packets`，添加 `--vlp16-packets` 解码单回波数据。已有 `/velodyne_points` 时用默认点云入口。特定的长廊精简包需要先按[数据恢复说明](docs/hawkins.md)处理。

`--config` 也可直接指定其他 YAML 文件。`--partial` 只用于明确截断的未归档 bag 片段。`--limit N` 在读取到下一个扫描时结束，若 IMU 尚未覆盖第 N 帧尾，最后一帧会显示为 pending。脚本默认拒绝覆盖已有结果，`--force` 可显式覆盖。输入文件必须从含话题定义的开头开始。

## ROS1 编译与运行

测试环境为 Ubuntu 20.04、ROS Noetic、GCC 9.4、Eigen 3.3.7 或 3.4.0、CMake 和 C++17。复核 Windows 主表时建议明确指定 Eigen 3.4.0，并记录版本。依赖 `roscpp`、`topic_tools`、`geometry_msgs`、`sensor_msgs`、`std_msgs`、`nav_msgs`、Eigen 和 pthread。检测到 `tf2_ros` 时额外广播 `map → body`。RViz 为可选项。节点按 ROS1 原始线格式解码 Livox CustomMsg，回放已有 bag 无需编译 Livox SDK。真实设备采集仍需要相应驱动。

以下命令从项目根目录开始，在新建的 catkin 工作空间中将源码链接为 `src/lodestar`。

```bash
source /opt/ros/noetic/setup.bash
mkdir -p ~/lodestar_ws/src
ln -s "$PWD" ~/lodestar_ws/src/lodestar
cd ~/lodestar_ws
catkin_make -j2 -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
./devel/lib/lodestar/lodestar_test
roslaunch lodestar run.launch config_file:=subt_longcorridor effective:=true log_file_name:=$HOME/corridor01
```

另开终端并加载 ROS 环境后运行 `rosbag play -r 0.8 /path/to/Long_Corridor.bag`。若使用 HILTI 2021，改为 `config_file:=2021hilti`。每次回放新建节点，避免跨序列复用地图、IMU 偏置和锚点。添加 `rviz:=true` 可载入补充包的 RViz 配置。

只有 Eigen 头文件时，在 `catkin_make` 或 `cmake` 中追加 `-DLODESTAR_EIGEN_DIR=/absolute/path/to/eigen`。若希望在 Linux 上使用纯离线版，在本目录执行以下命令。

```bash
cmake -S . -B build -DLODESTAR_ROS=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
./build/lodestar_test
python3 -B scripts/demo.py --exe build/lodestar_replay --out runs/demo01 --all
```

**用 ROS 检查补点。** 在已加载 devel 环境且具备 NumPy 和 ROS Python 的工作空间，在包根目录执行下列命令。第二条命令运行后，在另一终端执行第三条。由脚本生成的运动包使用 `subt_handheld` 配置和合成数据。

```bash
python3 -B scripts/demo.py --exe ~/lodestar_ws/devel/lib/lodestar/lodestar_replay --out runs/ros01 --all --rosbag
roslaunch lodestar run.launch config_file:=subt_handheld effective:=true log_file_name:=$HOME/motion01
rosbag play runs/ros01/demo.bag
```

## 运行模式和参数

| `--mode` / `mode:=` | 历史状态 | 量测 |
|---|---|---|
| `lodestar`，默认 | 2 活动 + 2 固定，按退化度滑动 | 当前和活动剪枝，固定按弱方向增补 |
| `baseline` | 无 | 当前帧全部有效点。共用本实现前端和 18 维状态，原版对照代码需另取论文补充材料中的 `baseline` |
| `vanilla_sw` | 4 个活动 | 当前和历史全用 |
| `vanilla_schmidt` | 4 个固定，无退化准入 | 当前和历史全用 |
| `da_askf` | 自适应滑窗与 Schmidt 更新 | 当前和历史全用 |
| `da_de` | 无 | 仅当前帧贡献度剪枝 |

| 离线参数 | launch 参数 | 默认含义 |
|---|---|---|
| `--active 2 --fixed 2` | `active:=2 fixed:=2` | 历史槽数，当前帧单列 |
| `--cdn-thres 1.5` | `cdn_thres:=1.5` | 严格小于阈值才进入固定区或停止补点 |
| `--contrib-thres 0.8191` | `contrib_thres:=0.8191` | 严格大于该值才保留 |
| `--metric position` | `metric:=position` | 可切换 `worst_block` 或 `joint`，参见[口径说明](docs/reproduction.md) |
| `--normalize-rotation` | `normalize_rotation:=true` | 默认关闭，仅影响贡献度打分 |
| `--out runs/seq01` | `log_file_name:=/tmp/seq01` | 结果前缀。ROS 端默认不写文件，开启时使用已有目录和新前缀，同名前缀会覆盖 |

支持 `2021hilti`、`2021hilti_os`、`2022hilti`、`ntu1`、`ncd`、`subt_longcorridor`、`subt_handheld`、`subt_multifloor`、`subt_ugv`、`mulran`。本包以补充材料 LODESTAR 配置为准，`lidar_type` 分别为 1 Velodyne、2 Ouster、3 Hesai、4 Livox。直接向本包输入 baseline YAML 会导致命名空间和雷达编号不匹配。

## 如何排查一次运行

1. 确认启动时静止、雷达与 IMU 已同步、时间单调、话题与 YAML 相符。`extrinsic_R/T` 表示 LiDAR 到 IMU 的变换。测量插件默认假设外参已知。初始 IMU 估计需要重力方向和角速度偏置。
2. 查看 `.csv` 的 `stage`。`time_origin` 消耗首个同步组以设置时间起点，`initializing` 等待 IMU，`initialized` 完成初始化，`seed` 建图，`updated` 正常更新，`imu_only` 本帧没有雷达更新，`stale` 为非递增帧尾。长期 `imu_only` 要检查时间单位、外参与配准范围。无回波时不会凭空恢复位置。
3. 同一帧查看 `chi_current`、`chi_pruned`、`chi_final`。分别为单帧原始、当前与活动帧剪枝堆叠后、最终选点后的条件数。`inf` 表示缺秩或该阶段无值。`chi_tail` 控制活动区末帧的去留。`active/fixed` 是本轮更新前槽位数量，`promote/discard` 是更新后的滑动动作。`current_used/active_used/fixed_used` 统计最后一次迭代的实际入选点。
4. `.tum` 每行是 `timestamp tx ty tz qx qy qz qw`，时间取雷达帧尾，位姿对应 IMU 原点。需要先统一传感器参考点、时间戳和评测轨迹坐标系。表 IV、VI 的 HILTI 2022 分数及 NTU-VIRAL 的官方流程应单独评测。
5. ROS 发布 `/odometry`、`/path`、`/cloud_registered`、`/calc_time` 和 `/localizability`。`effective:=true` 增加当前、活动、固定三类选点的可视化，话题分别为 `/cloud_registered_effective`、`/cloud_sw_effective`、`/cloud_schmidt_effective`。`/saved_ikdtree` 由 YAML 的 `ikd_visualize_en` 控制。`/lodestar/diagnostics` 依次给出时间、三个条件数、三类点数、升入固定区、丢弃、更新成功、活动槽数、固定槽数。

## 引用与使用说明

Lee, Marsim & Myung. [LODESTAR: Degeneracy-Aware LiDAR-Inertial Odometry With Adaptive Schmidt-Kalman Filter and Data Exploitation](https://doi.org/10.1109/LRA.2025.3634906). *IEEE Robotics and Automation Letters*, 11(1), 922–929, 2026.

本仓库为非官方独立复现，引用或分享时请保留这一说明。

FAST-LIO2 基线及相关代码的授权和署名见 [LICENSE](LICENSE) 和 [NOTICE](NOTICE)。`config/` 下的 YAML 和 RViz 配置随论文补充材料提供，原样保留。原作者对商业使用和修改后再分发有专门说明，详见[原文](third_party/LODESTAR/README.md)。[HILTI 2021](https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2021) 的测试片段和评测限制见[验证记录](docs/validation.md)。
