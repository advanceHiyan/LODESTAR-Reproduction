# 验证记录与结果边界

**端到端实现已运行。尚未复现论文的公开序列精度排名。** 数值验证支持历史残差和 Schmidt 更新的实现。真实短片段支持验证传感器、ROS 和回放链路。带真值的合成走廊中，补点降低了条件数，完整模式的轨迹误差高于单帧模式。[SubT-MRS Hawkins 长廊实测](hawkins.md)中默认完整模式出现严重发散。

## 1. 可复核的运动实验

![运动测试中条件数、补点数和三维位置误差](../results/motion.png)

用 [demo.py](../scripts/demo.py) 构造可重放的 10 秒运动。起始静止 1 秒，随后在平面内平滑平移并偏航。点按各自采样时刻生成，按补充包 `subt_handheld` 的外参转到雷达系。点坐标加 3 mm 标准差的独立高斯噪声，随机种子 3634906。IMU 为无噪声解析值。场景由六块平面构成，第 30 至 69 帧移除垂直于 x 的两面端墙，第 60 帧整帧无回波。该实验便于验证机制，传感器噪声、多径、视场、遮挡和真实扫描线分布均作了简化。

共输入 2001 个 IMU 样本、100 帧点云，1 帧初始化、1 帧建图、97 次雷达更新、1 次纯 IMU 传播。其中纯 IMU 帧也输出位姿。按每个帧尾真值直接计算 99 个位姿的三维位置误差和四元数夹角，无轨迹拟合或尺度校正。

| 模式 | 位置 RMSE (mm) | 最大位置误差 (mm) | 旋转 RMSE (°) | 使用固定点的帧数 |
|---|---:|---:|---:|---:|
| 单帧 `baseline` | 3.553 | 9.081 | 0.0132 | 0 |
| `vanilla_sw` | 6.087 | 16.040 | 0.0309 | 0 |
| `vanilla_schmidt` | 5.723 | 19.353 | 0.0176 | 96 |
| `da_askf` | 9.647 | 28.344 | 0.0253 | 94 |
| `da_de` | 4.757 | 13.080 | 0.0144 | 0 |
| `lodestar` | 11.860 | 34.551 | 0.0168 | 39 |

[六模式原始指标](../results/motion_metrics.csv) · [完整模式逐帧诊断](../results/motion_frames.csv)

**如何解读。** 完整模式有 56 次全滑动和 39 次部分滑动。39 个实际补点帧的 χ 中位数从 21.9651 降到 1.49959。第 69 帧的三维位置误差最大，x 方向贡献了全程位置平方误差的 99.62%。在整帧无回波时，输出标为 `imu_only`，下一帧恢复 `updated`。阈值停止条件使补点后 χ 集中在 1.5 下方，这是算法行为，不能独立证明精度有所提高。

**待证假设。** 在本测试中 IMU 无噪声，短时间内沿走廊惯性传播已相当准确。历史点重复参与更新、对角噪声模型、旧平面缓存和跨帧约束都可能影响位置偏差。仅凭这些消融结果不能把误差归因于某一项。单独把旋转贡献改为单位化，完整模式 RMSE 变为 37.55 mm，触发 43 帧固定点。没有据此改变阈值或设定逐场景规则。单帧模式共用本项目的 18 维传播、匹配和地图，不能当作补充包原版 FAST-LIO2 的实测成绩。

## 2. 真实 HILTI 2021 Basement 4 片段

从 [HILTI 官方数据集](https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2021) 读取 `rosbags/Basement_4.bag` 开头 167772160 字节。只处理完整的 bz2 块，丢弃最后的未完成块。原包大小 21733903219 字节。片段 SHA-256 为 `b9b74eef140bbe46ecdfdd45e3ab685ec4711e94b673830cf2f4d538d5d114d0`。该片段不随项目分发。可用下面的命令重新取得同一字节范围，下载前核实服务器支持 Range。

```powershell
curl.exe -fL --range 0-167772159 --max-filesize 167772160 "https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2021/resolve/main/rosbags/Basement_4.bag" -o b4_head.bag.active
python -B scripts/replay.py b4_head.bag.active --partial --config 2021hilti --exe bin/windows-x64/lodestar_replay.exe --out runs/b4
```

选出 `/alphasense/imu` 525 条、`/livox/lidar` 26 帧和 `/os_cloud_node/points` 26 帧。三路消息保留原始时间，再在隔离的 ROS1 环境中写成可供 `rosbag play` 播放的 2.6 秒测试包。每次运行只使用一个雷达。

| 检查项 | Livox Mid-70，论文对应配置 | Ouster，补充兼容性验证 |
|---|---:|---:|
| 可处理帧数 / 更新 / 输出位姿 | 26 / 23 / 24 | 26 / 23 / 24 |
| 当前匹配 / 剪枝后合计 | 26306 / 26157 | 98933 / 98018 |
| 活动帧使用点数合计 | 48981 | 183345 |
| 补点前 χ 最大值 | 1.273536 | 1.316063 |
| 活动帧升为固定 / 退化丢弃 | 21 / 0 | 21 / 0 |
| 触发固定帧补点次数 | 0 | 0 |
| 最终有效地图点 | 5424 | 6580 |

[Livox 逐帧记录](../results/hilti_b4_head.csv) · [Livox TUM 轨迹](../results/hilti_b4_head.tum)

同一 Livox 片段另跑了六模式。各模式均完成 23 次雷达更新。完整模式补点前 χ 从未达到 1.5，故不会使用固定点。保留固定帧和实际取用固定帧点是两个不同的事件。可由 `promote`、`fixed`、`fixed_used` 三列分别检查。

Livox 轨迹时间为 1630486019.698445320 至 1630486021.998702526，官方 [Basement 4 棱镜真值](https://huggingface.co/datasets/Hilti-Research/hilti-slam-challenge-2021/resolve/main/ground_truth/Basement_4_prism.txt) 的第一个时间为 1630486029.98。二者没有共同的评测点，因此没有计算该片段的 APE。对完整序列评测时需要明确目标参考点和坐标变换。官方稀疏棱镜点的位置与 IMU 原点存在区别，不可拿最后一帧位移当作定位误差。

## 3. 构建、ROS 与数学检查

- Windows x64 使用 MinGW-w64 GCC 14.2.0、C++17、Eigen 3.4.0。`scripts/build_windows.ps1` 从头编译和运行了测试，离线程序静态链接，大小约 1.40 MiB。Windows 上的完整模式两次回放 Livox，轨迹文件相同。
- ROS Noetic 用官方 `ros:noetic-ros-base`、Ubuntu 20.04、GCC 9.4.0、Eigen 3.4.0，`catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DLODESTAR_EIGEN_DIR=/eigen` 完成。`ctest --output-on-failure` 通过 1/1 个复合测试。十份传感器配置各自加载并通过 `rosnode ping`。容器未安装 `tf2_ros`，故未实测可选 TF 广播和 RViz 窗口。
- 真实片段用 `rosbag play -r 0.8` 播放。两种雷达分别得到 24 个位姿，ROS 与 Linux 离线输出 TUM 字节完全相同。合成 rosbag 以 1.5 倍速播放，ROS 输出 99 个位姿，与 Linux 离线输出相同。`/cloud_schmidt_effective` 第一次非空包含 266 个点。三段轨迹与 Windows 离线输出统一 LF 换行后 SHA-256 均一致。
- [C++ 测试](../tests/test.cpp) 覆盖五个位姿上的链式雅可比，中心差分最大绝对误差 5.52×10⁻¹⁰。压缩法方程与显式 H 对照通过。对满秩 42 和秩 30 的半正定先验，以测量空间稠密增益、非均匀对角噪声、Joseph 更新为参照，Windows 上最大协方差 Frobenius 差约 1.14×10⁻¹⁴。
- 固定均值和 `Pff` 不变、交叉块变化、半正定、克隆与传播、部分滑动保锚点、全滑动逐出旧锚点、空回波回滚和各模式维度均检查通过。独立构造法向缺秩样本，从 15 个候选取 9 个，χ 从无穷降为 √2，第 8 个点恰为阈值而继续补点。四种 ROS1 线格式及截断消息测试均通过。
- 静止六面房间转走廊再整帧断流的 C++ 测试中，11 次雷达更新、5 帧发生补点，最终位移约 8.3×10⁻¹⁷ m。理想平面与精确 IMU 只用于检查数值和数据流。

## 4. SubT-MRS Hawkins 长廊与评测范围

在恢复后的完整雷达与 IMU 序列上跑了六种模式、两组初始化对照和两组窗口消融。主实验匹配 1,385 个真值中的 1,363 个。完整模式的位置 RMSE 为 2,244.882 m，单帧模式为 3.640 m。两种模式分别复跑，TUM 轨迹与首次输出一致。详见[数据恢复、评测口径和失稳分析](hawkins.md)及[十组原始指标](../results/hawkins_metrics.csv)。

没有完整回放五个数据集，也没有用补充包原版 FAST-LIO2 复跑对照组。表 II–VI 的其余序列、官方 HILTI 2022 分数、NTU-VIRAL 评测和图 3 显著性尚未验证。程序 CSV 的 `ms` 统计从同步后到生成输出的时间，未计入解压、线格式解码、ROS 通信和日志落盘，不能直接与论文图 5 比较。
