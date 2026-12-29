# SubT-MRS Hawkins 长廊实测

下文完整模式的对照采用 `repeat`。后续对历史观测逐次减权、限制重复使用和按槽分组的实验单列在[历史帧报告](history.md)。首帧启动的减权版 RMSE 为 1.7210 m。

[LODESTAR 论文](https://doi.org/10.1109/LRA.2025.3634906)表 III 报告的 FAST-LIO2 与 LODESTAR 位置误差分别为 3.113 m 和 1.386 m。这里给出同一条长廊上独立复现的修复过程。**完整模式已消除原来的千米级发散，尚未复现论文精度。** 表中 `baseline` 始终表示本项目的单帧实现，使用 18 维 IMU 误差状态及已知外参。补充包 FAST-LIO2 使用 23 维误差状态，两者应分开报告。

[十组指标 CSV](../results/hawkins_metrics.csv) · [原版 ROS 与复现](../results/hawkins_references.csv) · [恢复脚本](../scripts/prepare_hawkins.py) · [评测脚本](../scripts/evaluate_hawkins.py) · [修复前的实验记录](https://github.com/advanceHiyan/LODESTAR-Reproduction/blob/4b95185/docs/hawkins.md)

![全程与静稳触发条件下的两组轨迹和三维位置误差](../results/hawkins_comparison.png)

## 逐步复查

三个阶段的代码修改可以分别检出复跑。输入都是恢复包，从最早消息开始，不裁剪回程。位置 RMSE 单位为 m。

| 版本 | 单帧 | 完整模式 | 仅 2 个活动帧 | 仅 2 个固定帧 | 静稳触发后完整模式 |
|---|---:|---:|---:|---:|---:|
| [初版 4b95185](https://github.com/advanceHiyan/LODESTAR-Reproduction/tree/4b95185) | 3.640 | 2,244.882 | 10.256 | 8,098.763 | 42.223 |
| [仅改误差坐标 eefe746](https://github.com/advanceHiyan/LODESTAR-Reproduction/commit/eefe746b7c60de95e7f79965a627a018eee49ff4) | 3.640¹ | 3.612 | 3.047 | 3.559 | 1.721 |
| [再校正 FAST-LIO2 前端 922223d](https://github.com/advanceHiyan/LODESTAR-Reproduction/tree/922223d) | 6.915 | 3.370 | 3.303 | 5.905 | 2.519 |
| [再换算重力先验 c6bf956](https://github.com/advanceHiyan/LODESTAR-Reproduction/commit/c6bf956759f7bd937dfc9278b98db229d30fb294) | 1.729 | 1.754 | 2.474 | 1.708 | 2.536 |

¹ 仅改误差坐标的版本中，单帧没有历史误差块，表中该项沿用初版。静稳触发对照在前两版各输出 2,752 个位姿，在后两版因跳过首个同步组输出 2,751 个位姿，四版均匹配 1,353 个真值点。1.721 m 来自中间版本和推迟启动的组合，不能作为默认完整模式的成绩。

1. **式 (6)–(9) 的坐标混用。** 旧版把绝对克隆误差当作相邻位姿误差输入链式雅可比。共同平移时，最老点会重复计算五次同一位移。改为用当前各自位姿算式 (8) 的残差，按相邻误差微分变换把式 (9) 换到克隆先验坐标。见[推导和解释边界](reproduction.md#跨帧观测)及[测试](../tests/test.cpp)。该修改单独生效就消除了本序列的发散。将旧版单独改为略过第一帧并不能解决，完整模式仍有 2,285.086 m。
2. **补充包的初始化、重匹配和入图。** `baseline/src/laserMapping.cpp` 的 `sync_packages` 消耗第一组消息，主循环在 `flg_first_scan` 时跳过 IMU 初始化。`IMU_Processing.hpp` 从下一组估计偏置及重力。`esekfom.hpp` 的 `update_iterated_dyn_share_modified` 从 −1 开始迭代，默认最多四次，累计两次收敛才提前结束。`h_share_model` 只在指定轮次重查近邻，其他轮次保留平面并重新检查距离。`map_incremental` 让全部下采样点参与体素入图。修正后单帧误差反而增加，因此不能将第三行的单帧与完整模式之差作为复现论文增益的证据。
3. **重力初始协方差的单位。** 补充包 `IMU_Processing.hpp` 给球面重力的两个切向角度分量各置 10⁻⁵。旧版直接把同一个数字给三轴加速度，导致切向方差过小，且引入了模长方向的不确定性。按 `MTK::S2_Mx` 将先验变换到三维后，横向方差约为旧版的 96.24 倍，径向初始方差为零。只改这个先验，单帧从 6.915 降到 1.729 m，完整模式从 3.370 降到 1.754 m。换算取自源代码和单位关系，未用真值选取参数。

## 修正后全序列结果

同一 Windows x64 程序读取约 280.073 s 的传感器数据，共 2,777 帧点云、55,957 条 IMU。默认六组各输出 2,775 个位姿，完成 2,774 次雷达更新，没有待处理帧。两组静稳触发对照各处理 2,753 帧，完成 2,750 次雷达更新。使用仓库构建脚本从头编译后独立复跑十组，十个 TUM 文件分别与首轮逐字节一致。

| 模式 | 论文表 III (m) | 本次 RMSE (m) | 共有 1,353 个时刻重算 (m) | 真值配对 | 使用固定点的帧数 |
|---|---:|---:|---:|---:|---:|
| 单帧 `baseline` | 3.113 | 1.7287 | 1.7237 | 1363 / 1385 | 0 |
| `vanilla_sw` | 3.962 | 1.7164 | 1.7114 | 1363 / 1385 | 0 |
| `vanilla_schmidt` | 4.283 | 2.9324 | 2.8715 | 1363 / 1385 | 2,773 |
| `da_askf` | 1.833 | 1.7223 | 1.7172 | 1363 / 1385 | 2,771 |
| `da_de` | 2.082 | 1.7310 | 1.7265 | 1363 / 1385 | 0 |
| `lodestar` | 1.386 | 1.7543 | 1.7497 | 1363 / 1385 | 1,790 |
| 静稳触发后单帧 | — | 2.6364 | 2.6364 | 1353 / 1385 | 0 |
| 静稳触发后 LODESTAR | — | 2.5362 | 2.5362 | 1353 / 1385 | 2,409 |
| 仅活动帧 `active_only` | — | 2.4745 | 2.4217 | 1363 / 1385 | 0 |
| 仅固定帧 `fixed_only` | — | 1.7075 | 1.7028 | 1363 / 1385 | 1,959 |

完整模式的位置 RMSE 比同前端、同状态定义的单帧高 0.0256 m，比论文报告的 1.386 m 高 0.3683 m。静稳触发时完整模式比单帧低 0.1002 m。仅固定帧的消融最低，不能据此断言完整方法有效。上表的论文第一行指作者所用的 FAST-LIO2。本次没有复现论文中的方法排名。

### 直接运行补充包 FAST-LIO2

在 Linux 下用补充材料的 `baseline` 目录构建 `fastlio_mapping`。编译完与原件逐文件比较，只多出一个空的 `Log` 目录。此处使用原版消息同步、IMU 初始化和去畸变、PCL、ikd-Tree、23 维 IKFoM 和 ROS 里程计发布。真值只进入离线评测。

[原版与复现对照 CSV](../results/hawkins_references.csv) 包含两个原版节点、同前端 IKFoM、项目单帧和完整模式的结果。没有项目内部逐帧诊断的外部节点对应列留空。以下均为首帧启动，最后一列先取共同的真值时刻，再分别拟合 SE(3)。

| 实际运行的节点或程序 | 输出位姿 | 10 ms 配对 | RMSE (m) | 共同 1,363 点 RMSE (m) |
|---|---:|---:|---:|---:|
| 补充包 ROS 原始 YAML，纳秒 | 2,773 | 1,385 | 3.3090 | 3.3112 |
| 补充包 ROS，仅改为秒 | 2,774 | 1,363 | 2.9004 | 2.9004 |
| 项目前端接补充包 IKFoM | 2,775 | 1,363 | 2.7750 | 2.7750 |
| 项目单帧，Windows，Eigen 3.4.0 | 2,775 | 1,363 | 1.7287 | 1.7287 |
| 项目完整模式，Windows，Eigen 3.4.0 | 2,775 | 1,363 | 1.7543 | 1.7543 |
| 项目完整模式，ROS，Eigen 3.3.7 | 2,775 | 1,363 | 1.7543 | 1.7543 |

**时间单位改变了实际观测。** 这份恢复包的 VLP-16 `time` 为单精度相对秒。各帧最后一个回波距帧头 69.342–100.839 ms。补充包 `preprocess.cpp` 按 `timestamp_unit: 3` 将该数乘 10⁻⁶ 转为毫秒，`laserMapping.cpp` 再除 1,000 转回秒。在本序列的 Unix 时间处，约 10⁻¹⁰ s 的偏移加到帧头后舍入为零。这样会改变 IMU 分组、去畸变和输出时刻。将单位改为 `0` 后，原版节点按末回波时间输出。仅凭当前包与 YAML 的不匹配，无法确定作者实验时输入点云的单位。

前四个点云帧头之前的累计 IMU 数为 0、6、27、47，按实际末回波统计为 6、27、47、67。两组原版都先跳过第一帧，按帧头同步的一组需要多一帧 IMU 初始化。原版不发布首个建图位姿，本项目保留这个位姿。原版三次完整回放都通过逐帧时间检查，两个配置各自的轨迹文件逐字节一致。项目 ROS 完整模式与 Linux 离线同一时刻的位置最大差小于 10⁻⁹ m。

**怎样理解这个差距。** 在同一批真值上，原版仅校正时间单位，RMSE 降低 0.411 m。改用本项目前端同时保留原版 IKFoM 后又降低约 0.125 m，这里涉及帧尾 IMU 插值、体素点顺序、平面运算精度等多处差异。要判断退化策略本身的作用，应在相同前端、相同状态定义和相同构建环境下对比单帧与完整模式。直接拿 3.3090 m 和 1.7543 m 相减会混入这些变化。

### 补充包滤波器对照

[测试适配器](../tests/ikfom_reference.cpp)直接包含作者的 `baseline/include/use-ikfom.hpp` 和 `IKFoM_toolkit`，运行其 23 维状态、预测与迭代更新。只替换本项目的单帧滤波器，保留同一解码、去畸变、平面匹配、ikd-Tree 和已知外参。此项隔离滤波器的影响，不涵盖原版的 ROS 消息同步和 PCL 前端。

| 相同前端 | 从首帧开始 (m) | 静稳触发 (m) |
|---|---:|---:|
| 补充包 IKFoM，球面重力 | 2.7750 | 2.7700 |
| 本项目 18 维单帧，三维重力 | 1.7287 | 2.6364 |
| 本项目 42 维完整模式 | 1.7543 | 2.5362 |

Windows 下两次编译所得 IKFoM 对照轨迹也逐字节一致。原版球面约束会在迭代中保持重力模长，三维加法模型只在初始化处与球面模型一阶等价。两者的差距不能算作退化策略的增益。

### 单帧对 Eigen 版本敏感

在同一个 Linux 容器里固定数据、源码、GCC 9.4、`-O3 -DNDEBUG -std=c++17`，两次离线构建仅更换 Eigen 头文件目录。对照 `flags.make` 确认这一差异。另用启用 ROS 的构建核对，系统 Eigen 下的离线可执行文件与关闭 ROS 时逐字节相同。下表列出 10 ms 容差下的三维位置 RMSE，单位 m。见 [Linux 两套构建的 22 行指标](../results/hawkins_builds.csv) 和 [Windows 主表](../results/hawkins_metrics.csv)。

| 模式 | Windows，3.4.0 | Linux，3.4.0 | Linux，3.3.7 |
|---|---:|---:|---:|
| 单帧 `baseline` | 1.7287 | 1.7287 | 2.6023 |
| `vanilla_sw` | 1.7164 | 1.7164 | 1.7164 |
| `vanilla_schmidt` | 2.9324 | 2.9324 | 2.9324 |
| `da_askf` | 1.7223 | 1.7223 | 1.7223 |
| `da_de` | 1.7310 | 1.7310 | 1.7310 |
| `lodestar` | 1.7543 | 1.7543 | 1.7543 |
| 静稳触发后单帧 | 2.6364 | 2.6364 | 2.6364 |
| 静稳触发后 LODESTAR | 2.5362 | 2.5362 | 2.5362 |
| 仅活动帧 `active_only` | 2.4745 | 2.4745 | 2.4745 |
| 仅固定帧 `fixed_only` | 1.7075 | 1.7075 | 1.7075 |
| 同前端 IKFoM | 2.7750 | 2.7750 | 2.7750 |

完整模式在三种构建中均为 1.7543 m。**相对单帧的结论随 Eigen 变化。** 在 3.3.7 下低 0.8481 m，在 3.4.0 下高 0.0256 m。其余模式的 RMSE 保留四位小数相同。单帧在 Windows 和 Linux 统一使用 3.4.0 时，位置最大差约 2.24 × 10⁻⁹ m。复核单帧结论时应报告构建版本。

从零开始给点云编号，单帧模式按 Eigen 3.4.0 和 3.3.7 的顺序比较，两套 Linux 构建先出现极小数值差异，随后第 335 帧的匹配数变为 934 与 933，第 336 帧的体素数变为 1,461 与 1,460，第 340 帧地图点数不同，第 352 帧迭代次数不同。匹配、体素和收敛门限都是离散决定，后续地图也随之分叉。这个实验隔离了版本敏感性，尚未锁定 Eigen 内部第一个产生舍入差异的指令，也不足以判断哪个版本更准确。

### 轨迹与选点检查

- 初版完整模式累计路程约 10.27 km，相邻位移超过 1 m 有 1,156 次。仅改误差坐标后累计路程为 592.42 m，再修正前端后为 591.41 m，最终为 586.01 m，最大步长 0.372 m。三个修正版本均无超过 1 m 的跳变。真值路径约 579 m，频率不同，路程仅作辅助诊断。
- 全部雷达更新的平移条件数中位数从 1.927 降至 1.532。只看使用固定点的 1,790 帧，中位数从 2.653 降至 1.853。331 帧达到小于 1.5 的停止条件，其他帧用完了候选点。共 2,160,611 条固定点观测，含跨帧重复使用的点。对角测量噪声没有建模重复利用同一平面的全部相关性。
- 默认完整模式保留当前帧已匹配点的 99.572%。论文式 (14) 未显式单位化旋转行。参照论文引用的 [X-ICP](https://arxiv.org/abs/2211.16335) 额外检验了仅评分时将旋转行单位化的开关 `--normalize-rotation`。保留率变为 97.907%，固定点观测数降至 1,083,195，位置 RMSE 为 2.202 m。单独 DA-DE 为 2.123 m，静稳启动的完整模式为 2.565 m。默认设置未变。
- 10 ms 时间容差下主实验有 22 个真值点未配对。放宽到 50 ms 后，主实验匹配全部 1,385 个点，单帧和完整模式分别为 1.732 m 和 1.757 m。没有根据误差大小删点。

## 实验条件

- 默认六种模式均从第一条消息开始。体素大小 0.3 m，窗口 2 个活动帧、2 个固定帧，阈值 1.5 和 0.8191，退化指标 `position`。其他参数保持 [subt_longcorridor.yaml](../config/subt_longcorridor.yaml) 和本项目默认值。
- 两种启动对照只增加 `--wait-still`。另外两种消融仍从首帧启动，分别设置 2 个活动帧、0 个固定帧和 0 个活动帧、2 个固定帧。它们沿用完整模式的数据选择逻辑，与不剪枝的 `vanilla_sw` 和 `vanilla_schmidt` 不同。
- 论文使用 EVO 的绝对位姿误差（APE），没有给出全部命令行参数。这里明确选择 [EVO 的 SE(3) 刚体对齐](https://github.com/MichaelGrupp/evo/wiki/Metrics)，不给时间偏移，不校正尺度，位置取 IMU 原点。每个真值时间匹配最近的估计，最大差 10 ms。对三维欧氏误差计算 RMSE。每次拟合使用该次运行的匹配点。另对所有运行共有的真值时间重新拟合，结果写在 `common_rmse_m`。独立的 NumPy Kabsch 解逐点复核 EVO 误差，容差为 10⁻⁷ m 绝对误差及 10⁻⁷ 相对误差。
- 无论漂移大小，保留所有符合时间条件的点。全程对齐会使后期的严重误差影响前段对齐，因此判断漂移发生时间还应查看相邻位移、局部路程和更新日志。多进程同时运行，不使用本次耗时作性能排名。

### 初始化的影响

传感器流从转动中开始。本次按补充包流程消耗第一帧的 6 条 IMU，第二帧的 21 条均值约为 (−0.0825, −0.0086, −0.7046) rad/s。直接当作初始陀螺零偏会混入实际转动。本文的主实验仍保留这一原版假设。

`--wait-still` 是附加的诊断对照。要求至少 0.5 s 内相邻 IMU 间隔不超过 20 ms，角速度模长不超过 0.05 rad/s，加速度均值模长与 9.81 m/s² 相差不超过 0.5 m/s²，三轴加速度标准差的模长不超过 0.30 m/s²。本序列在第 2.341 s 触发，从序号 24 的点云开始转发。C++ 消耗首个同步组后用下一组初始化，触发条件无法保证下一组仍静止，也无法判断匀速直行。该对照的输入起点与主实验不同。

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
$run = 'runs/hawkins_corrected'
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

### 在同一前端下复测原版 IKFoM

可选目标需要补充包、Boost 头文件和 OpenMP。设 `bag` 和 `gt` 指向上文的恢复包和真值 ZIP，在 Bash 中执行以下命令。将路径改为本地实际位置。普通编译无须补充包。

```bash
cmake -S . -B build -DLODESTAR_ROS=OFF -DLODESTAR_FASTLIO_INCLUDE=/path/to/baseline/include
cmake --build build --target ikfom_reference -j2
python3 -B scripts/replay.py "$bag" --config subt_longcorridor --mode baseline --exe build/ikfom_reference --out runs/ref/ikfom
python3 -B scripts/replay.py "$bag" --config subt_longcorridor --mode baseline --exe build/ikfom_reference --wait-still --out runs/ref/quiet_ikfom
python3 -B scripts/evaluate_hawkins.py "$gt" runs/ref/ikfom.tum runs/ref/quiet_ikfom.tum --out runs/ref/metrics.csv
```

### 原版 ROS 节点复跑

实测环境为 `ros:noetic-perception` 的 Linux amd64 镜像，清单摘要为 `sha256:ef5fdebeaa881604208c067f96d42b61331825309e559c093e24e9e89c7d3d2e`。系统为 Ubuntu 20.04、GCC 9.4、PCL 1.10、Eigen 3.3.7、4 个逻辑核。原版 CMake 选择了 2 个 OpenMP 线程。使用 `catkin_make -j1 -DCMAKE_CXX_FLAGS_DEBUG=-g0` 去掉调试符号，保留原有优化选项。

1. 新建独立 catkin 工作空间，在 `src` 中放入补充包的 `baseline` **副本**，创建 `baseline/Log`。准备 `livox_ros_driver` 的消息定义及生成目标。本次只编译了 [CustomPoint 和 CustomMsg](https://github.com/Livox-SDK/livox_ros_driver/tree/master/livox_ros_driver/msg) 消息，Hawkins 不读取 Livox 数据。编译工作空间并加载 `devel/setup.bash`。
2. 用隔离的 `roscore`，不要与设备采集或其他回放共用。需要项目 ROS 对照时，再用 `source /path/to/lodestar_ws/devel/setup.bash --extend` 加载本项目，确认 `rospack find baseline` 和 `rospack find lodestar` 都能找到包。
3. 回到本仓库根目录，在已加载环境的终端里执行下列命令。第一条回放用 Noetic 的 Python 3，第二条评分使用装有 EVO 的环境。`run` 指向前面十组离线实验的目录，`bag` 和 `gt` 同上。

```bash
python3 -B scripts/replay_supplement.py "$bag" --out runs/native --with-lodestar
python3 -B scripts/evaluate_hawkins.py "$gt" "$run/baseline.tum" "$run/lodestar.tum" runs/ref/ikfom.tum \
  --external runs/native/fastlio_yaml.tum --external runs/native/fastlio_seconds.tum \
  --external runs/native/lodestar_ros.tum --out runs/native/references.csv
```

仅运行原版时，省略 `--with-lodestar` 和对应的 `--external runs/native/lodestar_ros.tum`。脚本从 `roslaunch --dump-params baseline subt_longcorridor.launch` 读取设置，区分节点命名空间和输出话题。用同一个同步发布器向各节点转发每种消息，限制未处理点云积压量。Noetic 会对同步发布的 `queue_size=None` 给出提示。脚本核对消息数、位姿数、每帧时间戳（容差 1 μs）和连续性，专用于上述恢复包。全程没有向节点输入真值。

### Linux 版本对照复跑

从仓库根目录运行。把 `eigen34` 改成 3.4.0 的头文件目录，确保系统 `/usr/include/eigen3` 是 3.3.7。`base_include` 为补充包原版 `baseline/include`，`bag`、`gt` 同上。指标表中 `_linux` 指系统 3.3.7，`_eigen34` 指同一 Linux 上显式指定的 3.4.0。生成的 22 条轨迹一起评测，因此共同真值集合包含 1,353 个时刻。

```bash
set -e
tracks=()
for v in linux eigen34; do
    headers=/usr/include/eigen3
    if [[ "$v" == eigen34 ]]; then headers="$eigen34"; fi
    dir="build-$v"
    cmake -S . -B "$dir" -DLODESTAR_ROS=OFF -DLODESTAR_EIGEN_DIR="$headers" -DLODESTAR_FASTLIO_INCLUDE="$base_include"
    cmake --build "$dir" --target lodestar_replay ikfom_reference -j2
    replay_one() {
        local result="runs/$v/${1}_$v" exe="$dir/$2"
        shift 2
        python3 -B scripts/replay.py "$bag" --config subt_longcorridor --exe "$exe" --out "$result" "$@"
        tracks+=("$result.tum")
    }
    for mode in baseline lodestar da_askf da_de vanilla_sw vanilla_schmidt; do
        replay_one "$mode" lodestar_replay --mode "$mode"
    done
    for mode in baseline lodestar; do
        replay_one "quiet_$mode" lodestar_replay --mode "$mode" --wait-still
    done
    replay_one active_only lodestar_replay --mode lodestar --fixed 0
    replay_one fixed_only lodestar_replay --mode lodestar --active 0
    replay_one ikfom ikfom_reference --mode baseline
done
python3 -B scripts/evaluate_hawkins.py "$gt" "${tracks[@]}" --out runs/builds.csv
```
