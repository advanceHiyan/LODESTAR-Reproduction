# 验证记录与结果边界

**Hawkins 的发散已修正，论文精度仍未复现。** [长廊报告](hawkins.md)包含实际数据、旧版对照和推导。独立的合成运动测试仍显示，补点能改善几何条件数，定位精度未必同步改善。下文清楚区分改动后的测试与改动前的 ROS 和 HILTI 记录。

[历史帧复核](history.md)单列了四种观测策略、两版 Eigen 及合成运动的新增实验。下文的合成运动与长廊结果均对应 `repeat`。

## 1. 可复核的运动实验

![运动测试中条件数、补点数和三维位置误差](../results/motion.png)

用 [demo.py](../scripts/demo.py) 构造可重放的 10 秒运动。起始静止 1 秒，随后在平面内平滑平移并偏航。点按各自采样时刻生成，按补充包 `subt_handheld` 的外参转到雷达系。点坐标加 3 mm 标准差的独立高斯噪声，随机种子 3634906。IMU 为无噪声解析值。场景由六块平面构成，第 30 至 69 帧移除垂直于 x 的两面端墙，第 60 帧整帧无回波。该实验便于验证机制，传感器噪声、多径、视场、遮挡和真实扫描线分布均作了简化。

共输入 2,001 条 IMU、100 帧点云。首帧同步，随后 1 帧初始化、1 帧建图、96 次雷达更新、1 次纯 IMU 传播。按每个帧尾真值直接计算 98 个位姿的三维位置误差和四元数夹角，无轨迹拟合或尺度校正。

| 模式 | 位置 RMSE (mm) | 最大位置误差 (mm) | 旋转 RMSE (°) | 使用固定点的帧数 |
|---|---:|---:|---:|---:|
| `baseline` | 2.171 | 6.987 | 0.0182 | 0 |
| `vanilla_sw` | 2.137 | 5.328 | 0.0175 | 0 |
| `vanilla_schmidt` | 1.693 | 4.195 | 0.0217 | 95 |
| `da_askf` | 1.696 | 5.780 | 0.0189 | 93 |
| `da_de` | 4.775 | 12.142 | 0.0179 | 0 |
| `lodestar` | 3.502 | 10.896 | 0.0194 | 39 |

[六模式指标](../results/motion_metrics.csv) · [完整模式逐帧诊断](../results/motion_frames.csv)

完整模式有 55 次全滑动和 39 次部分滑动。39 个实际补点帧的 χ 中位数从 21.254 降到 1.49934。按零起始索引，第 54 帧位置误差最大，x 方向贡献了全程位置平方误差的 98.76%。在整帧无回波时，输出标为 `imu_only`，下一帧恢复 `updated`。IMU 为无噪声解析值，短时间内沿走廊的惯性传播已相当准确。历史点重复参与更新、对角噪声模型和旧平面缓存都可能影响偏差。

## 2. 旧版真实 HILTI 2021 Basement 4 片段

本节的 HILTI 片段与第 3 节的早期 ROS 回放均来自修复前的版本，仅用于保留当时的传感器适配证据。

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

- Windows x64 使用 MinGW-w64 GCC 14.2.0、C++17、Eigen 3.4.0。`scripts/build_windows.ps1` 从头编译和运行了测试，离线程序静态链接，大小约 1.41 MiB。当前版本再次完成独立编译和十组 Hawkins 回放，TUM 轨迹分别与首轮相同。
- 本次修复后在 ROS Noetic、GCC 9.4、Eigen 3.3.7 下重新构建 ROS 节点、离线程序、IKFoM 对照和数值测试。CTest 1/1 通过。原版节点每种配置跑了三遍，项目 ROS 完整模式跑了两遍，各自的 TUM 文件逐字节相同。独立的 ROS 实验和逐点时间校验见[长廊报告](hawkins.md)。
- 修复前 ROS Noetic 用官方 `ros:noetic-ros-base`、Ubuntu 20.04、GCC 9.4.0、Eigen 3.4.0，`catkin_make -j2 -DCMAKE_BUILD_TYPE=Release -DLODESTAR_EIGEN_DIR=/eigen` 完成。`ctest --output-on-failure` 通过 1/1 个复合测试。十份传感器配置各自加载并通过 `rosnode ping`。容器未安装 `tf2_ros`，故未实测可选 TF 广播和 RViz 窗口。
- 修复前真实片段用 `rosbag play -r 0.8` 播放。两种雷达分别得到 24 个位姿，ROS 与 Linux 离线输出 TUM 字节完全相同。合成 rosbag 以 1.5 倍速播放，ROS 输出 99 个位姿，与 Linux 离线输出相同。`/cloud_schmidt_effective` 第一次非空包含 266 个点。三段轨迹与 Windows 离线输出统一 LF 换行后 SHA-256 均一致。
- [C++ 测试](../tests/test.cpp) 覆盖五个位姿上的链式雅可比，中心差分最大绝对误差 5.52×10⁻¹⁰。压缩法方程与显式 H 对照通过。对满秩 42 和秩 30 的半正定先验，以测量空间稠密增益、非均匀对角噪声、Joseph 更新为参照，Windows 上最大协方差 Frobenius 差约 1.22×10⁻¹⁴。
- 固定均值和 `Pff` 不变、交叉块变化、半正定、克隆与传播、部分滑动保锚点、全滑动逐出旧锚点、空回波回滚和各模式维度均检查通过。独立构造法向缺秩样本，从 15 个候选取 9 个，χ 从无穷降为 √2，第 8 个点恰为阈值而继续补点。四种 ROS1 线格式及截断消息测试均通过。
- 静止六面房间转走廊再整帧断流的 C++ 测试中，10 次雷达更新、5 帧发生补点，最终位移约 1.82×10⁻¹⁶ m。理想平面与精确 IMU 只用于检查数值和数据流。

## 4. SubT-MRS Hawkins 长廊与评测范围

在恢复后的完整雷达与 IMU 序列上跑了六种模式、两组初始化对照和两组窗口消融。主实验匹配 1,385 个真值中的 1,363 个。完整模式的位置 RMSE 为 1.7543 m，本项目单帧在 Eigen 3.4.0 下为 1.7287 m，在 3.3.7 下为 2.6023 m。补充包原版 ROS 节点按原始配置为 3.3090 m，按实际逐点时间单位为 2.9004 m。详见[长廊报告](hawkins.md)和[十组指标](../results/hawkins_metrics.csv)。

没有完整回放五个数据集。表 II–VI 的其余序列、官方 HILTI 2022 分数、NTU-VIRAL 评测和图 3 显著性尚未验证。程序 CSV 的 `ms` 从同步后统计到生成输出，未计入解压、线格式解码、ROS 通信和日志落盘，不能直接与论文图 5 比较。
