# SubT-MRS Hawkins 长廊实测

本页记录 [LODESTAR 论文](https://doi.org/10.1109/LRA.2025.3634906) 表 III 中一条序列的独立复现。论文的对照是 FAST-LIO2，本项目的 `baseline` 是共享同一前端、地图和 18 维 IMU 状态的单帧实现。实验使用 Windows x64 的同一个离线程序，来自同一份恢复后的传感器流。本次未运行补充包原版 FAST-LIO2。

[十组指标 CSV](../results/hawkins_metrics.csv) · [恢复脚本](../scripts/prepare_hawkins.py) · [评测脚本](../scripts/evaluate_hawkins.py)

![从首帧与静稳触发两种条件下的轨迹和三维位置误差](../results/hawkins_comparison.png)

## 全序列结果

**默认 LODESTAR 在本次复现中发散，未复现论文表 III 的精度。** 本次恢复得到约 280.073 s 的数据，共 2,777 帧点云、55,957 条 IMU。前六行从同一条消息开始，共匹配 1,363 / 1,385 个真值位姿。论文列只列出作者报告的 APE，供查阅。复现的单帧模型、历史残差缓存和数据恢复过程均有独立实现，不能把本表的差值完全归因于论文算法。

| 模式 | 论文表 III 报告值 (m) | 本次位置 RMSE (m) | 全部十组共有的 1,353 个点上重算 (m) | 使用固定点的帧数 |
|---|---:|---:|---:|---:|
| 单帧 `baseline` | 3.113 | 3.640 | 3.622 | 0 |
| `vanilla_sw` | 3.962 | 29.689 | 28.556 | 0 |
| `vanilla_schmidt` | 4.283 | 30.342 | 29.022 | 2,773 |
| `da_askf` | 1.833 | 675.093 | 676.906 | 2,770 |
| `da_de` | 2.082 | 3.264 | 3.241 | 0 |
| `lodestar` | 1.386 | 2,244.882 | 2,250.656 | 2,406 |
| 静稳触发后单帧 | — | 2.758 | 2.758 | 0 |
| 静稳触发后 LODESTAR | — | 42.223 | 42.223 | 2,282 |
| 仅 2 活动帧 `active_only` | — | 10.256 | 9.708 | 0 |
| 仅 2 固定帧 `fixed_only` | — | 8,098.763 | 8,119.775 | 2,409 |

默认六组均输出 2,775 个位姿，有 2,774 次雷达更新，末尾无待处理帧。两组静稳触发对照各处理 2,753 帧，输出 2,752 个位姿，匹配 1,353 个真值时刻。仅固定帧的消融有 28 帧只能做 IMU 传播，已计入误差。恢复过程中的第一次回放和从重建包独立读取的第二次回放，单帧和完整模式各自的 TUM 文件逐字节一致。

### 如何解读

从首帧启动时，单独使用当前帧贡献度剪枝的模式在默认六组中误差最小。增加两帧活动历史后，误差从 3.264 m 升至 10.256 m。只增加两帧固定历史时发散，活动和固定一起使用时也发散。静稳触发缓解了完整模式的失稳，但在相同真值时间上，误差仍高于对应单帧对照。

目前值得优先核对的是历史观测怎样作用于当前状态，特别是同一批固定帧残差多次使用时的相关性、历史平面是否重匹配，以及活动帧转为固定帧后约束的有效期。消融定位了高风险组合，尚不能确定是哪项实现选择造成发散。见[复现中的推断](reproduction.md#5-仍需用作者代码或完整数据核对的细节)。

## 实验条件

- 默认六种模式均从第一条消息开始。体素大小 0.3 m，窗口 2 个活动帧、2 个固定帧，阈值 1.5 和 0.8191，退化指标 `position`。其他参数保持 [subt_longcorridor.yaml](../config/subt_longcorridor.yaml) 和本项目默认值。
- 两种启动对照只增加 `--wait-still`。另外两种消融仍从首帧启动，分别设置 2 个活动帧、0 个固定帧和 0 个活动帧、2 个固定帧。它们沿用完整模式的数据选择逻辑，与不剪枝的 `vanilla_sw` 和 `vanilla_schmidt` 不同。
- 论文使用 EVO 的绝对位姿误差（APE），没有给出全部命令行参数。这里明确选择 [EVO 的 SE(3) 刚体对齐](https://github.com/MichaelGrupp/evo/wiki/Metrics)，不给时间偏移，不校正尺度，位置取 IMU 原点。每个真值时间匹配最近的估计，最大差 10 ms。对三维欧氏误差计算 RMSE。每次拟合使用该次运行的匹配点。另对所有运行共有的真值时间重新拟合，结果写在 `common_rmse_m`。独立的 NumPy Kabsch 解逐点复核 EVO 误差，容差为 10⁻⁷ m 绝对误差及 10⁻⁷ 相对误差。
- 无论漂移大小，保留所有符合时间条件的点。全程对齐会使后期的严重误差影响前段对齐，因此判断漂移发生时间还应查看相邻位移、局部路程和更新日志。多进程同时运行，不使用本次耗时作性能排名。

### 初始化的影响

传感器流从转动中开始。默认实现假设初始化时静止，将截至第二帧末尾约 0.202 s 的 27 条 IMU 均值当作初始陀螺仪偏置，三轴角速度均值约为 (−0.0955, 0.0074, −0.6496) rad/s。前 55 s 的试跑已出现明显差异，因此额外做了静稳触发对照，主实验保持原样。

`--wait-still` 仅检查 IMU 信号。在连续至少 0.5 s 内，要求相邻样本间隔不超过 20 ms，角速度模长不超过 0.05 rad/s，加速度均值的模长与 9.81 m/s² 相差不超过 0.5 m/s²，三轴加速度标准差组成的向量模长不超过 0.30 m/s²。在本序列第 2.341 s 触发，转发窗口中的 102 条 IMU，并从序号 24 的点云开始处理。原有初始化函数仍会纳入到首个可用帧末尾的 IMU，共 137 条。该规则不能判别匀速直线运动，触发后的运动也会影响结果。此对照为复现实验追加，论文没有规定该门控。

### 回程的失稳

- 默认完整模式在 2,774 次雷达更新中有 2,406 帧用了固定帧点。补点前后的条件数中位数分别为 2.507 和 1.665。只有 591 帧从不低于 1.5 降至 1.5 以下。谱条件改善和位姿误差下降是两个需要分别检验的指标。
- 用传感器流开始时刻作为零点，完整模式在 163.585 s 首次出现相邻估计位置相距大于 1 m，全程有 1,156 次。158–169 s 内有 108 帧雷达和 2,198 条 IMU，扫描间隔约 101 ms，最大 IMU 间隔 10 ms。分别在该时间窗内累加相邻采样点的路程，真值约 32.30 m，单帧约 39.43 m，完整模式约 110.62 m。不同采样频率的路程只作辅助诊断。
- 完整模式在整个输入期间都还在匹配点面，建图和更新计数也持续增长。输出轨迹累计路程约 10.27 km，同期真值轨迹只有约 579 m。只检查进程退出状态或输出行数会漏掉这次发散。
- 10 ms 配对容差下，主实验有 22 个真值点没有匹配。额外放宽到 50 ms，主实验能匹配全部 1,385 个点，单帧和完整模式的 RMSE 分别为 3.629 m 和 2,232.065 m。它们的差距不能用配对丢点解释。

## 数据来源和恢复依据

- [SubT-MRS 官方数据页](https://superodometry.com/datasets) 中的 Hawkins RC2 长廊序列在 SuperLoc 表中名为 `Corridor01`。[原始 ROS bag ZIP](https://drive.google.com/file/d/1aIIqPiE10nX3IhidpxKhc4Psq-AMER1X/view?usp=drive_link) 内含原始 VLP-16 包、IMU 和图像。恢复只读取 ZIP 开头的 160 MiB。
- [雷达与 IMU 精简包 v2.0](https://github.com/a15763155106-beep/slam/releases/tag/2.0) 中的 `long_corridor_lidar_imu.bag` 为 1,738,164,959 字节。这个特定版本开头的 2,097,152 字节均为零，ROS1 文件头和部分消息缺失，尾部的连接记录和 1,389 条数据块索引仍可读取。
- [真值发布页](https://github.com/a15763155106-beep/slam/releases/tag/subt-mrs-hawkins-v1.0) 中的 ZIP 为 124,939 字节，与 [官方真值压缩包](https://drive.google.com/file/d/1cNYOW9zZLzFsNZV2AMqHzhWePx0W4gXE/view) 的 SHA-256 相同。`ground_truth_path.csv` 的纳秒时间换算为秒后，1,385 个位姿与 [Corridor01 TUM 真值](https://drive.google.com/file/d/1QbQamSktPAzJkf0GduAPTqQlxuxM0DBK/view?usp=sharing) 逐项一致。实际真值跨度 279.164 s。
- [官方外参](https://drive.google.com/file/d/1bB3jfEJeTf_XoLUHKOaxCNF_MCkiQTol/view?usp=drive_link) 的 LiDAR 到 IMU 变换与 [论文补充配置](../config/subt_longcorridor.yaml) 一致。转换参考 [ROS Velodyne 驱动](https://github.com/ros-drivers/velodyne/tree/master/velodyne_pointcloud) 的 VLP16db、0.9 m 近距过滤、过零处理和逐点发射时间。

| 输入 | SHA-256 |
|---|---|
| v2.0 精简包 | `3854349637d29cbbc6bf99aabef8e4a4ab9cda274dfdca3fb799140f1dd26e20` |
| 官方原始 ZIP 的前 167,772,160 字节 | `c3a6551fbc7c2ddfbfe3b900555c250b07ee2b4e7243265823ff6bf4c5d6a6e7` |
| 真值 ZIP | `b8e355f153e5d9124ff6b0b976c951598aadbf21dab5c152839acfa86c87e254` |

[恢复脚本](../scripts/prepare_hawkins.py) 只适用于表中两个传感器输入。原始文件保持不变。相同文件名的其他版本会触发校验错误。如果发布者已经重新上传了完整、可读的 ROS1 点云包，请直接用 `replay.py`，不要套用这些偏移量。

1. 根据索引，前 40 块包含 80 帧雷达和 1,600 条 IMU。用原始传感器记录恢复这段，按实际包头时间计算扫描及逐点时间。未插值补帧，未使用任何真值。
2. 从第 41 块（零起始索引 40，文件偏移 49,698,255）开始读取精简包。检查数据块、消息数量、时间单调性和点云序号。交界处之后有 759 条 IMU 和 37 帧点云同时存在于两份输入。IMU 字节一致，1,047,199 个点的线号、强度和逐点时间一致，三维位置最大差约 0.047 mm。重叠段只写入一次。
3. 输出标准 ROS1 bag，使用消息的传感器时间重建记录时间与索引。实测重建包大小 1,738,149,150 字节，最大雷达间隔 100.861 ms，最大 IMU 间隔 14.992 ms。保留 `/imu/data` 和 `/velodyne_points`，不包含图像。点云 `time` 为帧内相对秒，离线解码器会提示覆盖 YAML 中的纳秒单位。位姿输出时刻为扫描末尾。

## 如何复跑

本次使用 Python 3.11、NumPy 1.26.4、PyYAML、rosbags 0.10.11、evo 1.31.1 和 Matplotlib 3.8.0。脚本以仓库根目录为工作目录，先按 [README](../README.md) 编译离线程序。下面用 PowerShell 演示，Linux 下将可执行文件路径改成 `build/lodestar_replay` 即可。原始数据、真值和恢复后的包均由本地保存。

将上述两个 Release 的附件放到同一数据目录。若已有官方原始 ZIP，可直接将 `$prefix` 指向它。否则在支持 HTTP Range 的环境中运行下列命令，只取原始 ZIP 的开头。若服务器返回下载确认页，请从官方链接获取原文件。不能用同名的真值 ZIP 代替原始传感器 ZIP。

```powershell
$data = 'D:\datasets\hawkins'
$prefix = Join-Path $data 'raw.zip.head'
curl.exe -fL --range 0-167772159 --max-filesize 167772160 'https://drive.usercontent.google.com/download?id=1aIIqPiE10nX3IhidpxKhc4Psq-AMER1X&export=download&confirm=t' -o $prefix
```

恢复和评测时选择新的输出路径。正式回放使用新包，起点对照与主实验共享同一份输入。

```powershell
$bag = Join-Path $data 'hawkins_recovered.bag'
$gt = Join-Path $data 'SubT_MRS_Hawkins_Long_Corridor_RC.zip'
$exe = 'bin/windows-x64/lodestar_replay.exe'
$run = 'runs/hawkins_full'
python -B scripts/prepare_hawkins.py (Join-Path $data 'long_corridor_lidar_imu.bag') $prefix $bag
if ($LASTEXITCODE) { throw 'Recovery failed' }

$modes = 'baseline','lodestar','da_askf','da_de','vanilla_sw','vanilla_schmidt'
foreach ($mode in $modes) {
    python -B scripts/replay.py $bag --exe $exe --config subt_longcorridor --mode $mode --out "$run/$mode"
    if ($LASTEXITCODE) { throw "Replay failed for $mode" }
}
foreach ($mode in 'baseline','lodestar') {
    python -B scripts/replay.py $bag --exe $exe --config subt_longcorridor --mode $mode --wait-still --out "$run/quiet_$mode"
    if ($LASTEXITCODE) { throw "Replay failed for quiet_$mode" }
}
python -B scripts/replay.py $bag --exe $exe --config subt_longcorridor --mode lodestar --active 2 --fixed 0 --out "$run/active_only"
if ($LASTEXITCODE) { throw 'Active-only replay failed' }
python -B scripts/replay.py $bag --exe $exe --config subt_longcorridor --mode lodestar --active 0 --fixed 2 --out "$run/fixed_only"
if ($LASTEXITCODE) { throw 'Fixed-only replay failed' }
$paths = ($modes + 'quiet_baseline','quiet_lodestar','active_only','fixed_only') | ForEach-Object { "$run/$_.tum" }
python -B scripts/evaluate_hawkins.py $gt @paths --out "$run/metrics.csv" --plot "$run/comparison.png"
```

运行 `python -B -m unittest discover -s tests` 核对 VLP-16 解码、静稳检测、ROS1 索引往返和轨迹对齐。缺少 rosbags 或 evo 时对应的测试会跳过。直接处理原始 ROS bag 或完整的单 bag ZIP 也可以使用 `replay.py --vlp16-packets`。该路径用本项目的盲距配置，恢复脚本另行匹配精简包原有的 ROS 驱动过滤规则，两者点集可能不同。
