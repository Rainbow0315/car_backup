# 导航调参与测试说明

本包目前保留三套 DWA 导航配置：

- `n3`：稳定版 DWA，使用 `params/dwa_nav_params.yaml`。
- `n5`：快速版 DWA，使用 `params/dwa_nav_params_fast.yaml`。
- `n6`：候选版 DWA，使用 `params/dwa_nav_params_candidate.yaml`，用于每一轮自动调参后的实车验证。

对比不同配置时，尽量保持地图、路线、障碍物摆放、初始位姿一致。
每条固定测试路线给一个 `route_id`，例如 `lab_loop_a`。

## 测试前校验

重新编译并 source 工作空间后，先运行：

```bash
ros2 run yahboomcar_nav validate_nav_profiles
```

它会检查 DWA、快速 DWA、TEB、GMapping、launch 文件和快捷命令引用是否一致。

## 实车测试命令

先启动底盘和雷达：

```bash
r
n1
```

稳定版 DWA：

```bash
n3
n2
ros2 run yahboomcar_nav nav_test_monitor --ros-args -p profile:=dwa_stable -p route_id:=lab_loop_a
```

快速版 DWA：

```bash
n5
n2
ros2 run yahboomcar_nav nav_test_monitor --ros-args -p profile:=dwa_fast -p route_id:=lab_loop_a
```

TEB：

```bash
n4
n2
ros2 run yahboomcar_nav nav_test_monitor --ros-args -p profile:=teb -p route_id:=lab_loop_a
```

导航 launch、RViz 和 `nav_test_monitor` 建议分别放在不同终端里运行。
每次测试结束后，用 Ctrl+C 停止 `nav_test_monitor`。
它会把本次测试数据写到 `~/.ros/yahboomcar_nav_metrics`。

如果在 RViz 里发布 `/goal_pose`，监控程序会记录：

- `goal_reached`：是否到达目标点。
- `final_goal_distance`：结束时距离目标点还有多远。

为了让不同配置能公平对比，每次测试请用同一条路线和同一种发目标点方式。

## 分析测试结果

测试两到三个配置后，分析当前路线最近的测试数据：

```bash
ros2 run yahboomcar_nav analyze_nav_metrics --route lab_loop_a
```

汇总所有路线和配置，按最近 3 次取平均：

```bash
ros2 run yahboomcar_nav summarize_nav_metrics --trials 3
```

也可以手动指定要分析的 JSON 文件：

```bash
ros2 run yahboomcar_nav analyze_nav_metrics ~/.ros/yahboomcar_nav_metrics/nav_metrics_*.json
```

## 生成下一版 DWA 候选参数

根据当前路线、当前稳定版测试结果，生成下一版候选参数：

```bash
ros2 run yahboomcar_nav tune_dwa_profile --route lab_loop_a --profile dwa_stable
```

如果同一路线已经重复测试多次，建议用最近 3 次平均结果生成：

```bash
ros2 run yahboomcar_nav tune_dwa_profile --route lab_loop_a --profile dwa_stable --trials 3
```

生成后重新编译或 source 工作空间，然后测试候选版：

```bash
n6
n2
ros2 run yahboomcar_nav nav_test_monitor --ros-args -p profile:=dwa_candidate -p route_id:=lab_loop_a
```

## 判断候选参数是否更好

比较候选版和稳定版：

```bash
ros2 run yahboomcar_nav accept_dwa_candidate --route lab_loop_a
```

正式决定是否提升为稳定版前，同一路线每个配置建议至少重复 3 次：

```bash
ros2 run yahboomcar_nav accept_dwa_candidate --route lab_loop_a --trials 3
```

先预览提升操作，不真正覆盖稳定版参数：

```bash
ros2 run yahboomcar_nav promote_dwa_candidate --route lab_loop_a --trials 3
```

确认结果可接受后，再真正提升：

```bash
ros2 run yahboomcar_nav promote_dwa_candidate --route lab_loop_a --trials 3 --yes
```

建议始终把 `n6` 当作实验配置。只有候选版在同一路线验收通过后，才提升到 `n3` 或 `n5`。

如果要对比快速版并把候选参数提升到快速版：

```bash
ros2 run yahboomcar_nav accept_dwa_candidate --route lab_loop_a --baseline dwa_fast
ros2 run yahboomcar_nav promote_dwa_candidate --route lab_loop_a --target fast --baseline dwa_fast --trials 3 --yes
```

## 建图测试命令

```bash
m1
m2
m3
m4
```

## DWA 对比记录表

每次测试都用同一条路线记录。

| 项目 | 稳定版 DWA (`n3`) | 快速版 DWA (`n5`) | 备注 |
| --- | --- | --- | --- |
| 是否到达目标点 |  |  | yes/no |
| 最终目标距离 |  |  | 监控里的 `final_goal_distance` |
| 目标朝向是否到达 |  |  | 监控里的 `goal_yaw_reached` |
| 最终目标朝向误差 |  |  | 监控里的 `final_goal_yaw_error`，单位 rad |
| 目标直线距离 |  |  | 监控里的 `goal_direct_distance` |
| 目标段实际路径长度 |  |  | 监控里的 `goal_path_distance` |
| 目标段路径效率 |  |  | 监控里的 `goal_path_efficiency`，越接近 1 越直接 |
| 到达耗时 |  |  | 优先看 `goal_elapsed_seconds`，不要只看 `duration_seconds` |
| 路线编号 |  |  | 监控里的 `route_id` |
| 最小障碍物距离 |  |  | 可结合 RViz 观察 |
| 路径抖动 |  |  | 无/低/高 |
| 近目标点旋转 |  |  | 平滑/卡住/过冲 |
| 最大速度 |  |  | 来自 `/cmd_vel` |
| 前方最小距离 |  |  | 监控里的 `min_front_range` |
| 转向反复次数 |  |  | 监控里的 `turn_reversals` |
| 卡滞次数 |  |  | 监控里的 `stuck_events` |
| AMCL 位姿跳变 |  |  | 监控里的 `pose_jump_count` |
| AMCL 最大位置不确定性 |  |  | 监控里的 `amcl_max_xy_stddev` |
| AMCL 最大朝向不确定性 |  |  | 监控里的 `amcl_max_yaw_stddev` |
| 控制指令断流次数 |  |  | 监控里的 `cmd_gap_count` |
| 最大控制指令间隔 |  |  | 监控里的 `cmd_max_gap` |
| 速度命令突变次数 |  |  | 监控里的 `cmd_roughness_events` |
| 最大线速度变化率 |  |  | 监控里的 `cmd_max_linear_accel` |
| 最大角速度变化率 |  |  | 监控里的 `cmd_max_angular_accel` |
| 错误日志 |  |  | 粘贴最后 30 行日志 |

常用话题：

```bash
ros2 topic echo /cmd_vel
ros2 topic echo /amcl_pose
ros2 topic echo /local_costmap/costmap
ros2 topic echo /global_costmap/costmap
```

## 现象和调参方向

如果接近目标点时报 `No valid trajectories`：

- 略微增大 `xy_goal_tolerance`。
- 降低 `RotateToGoal.scale`。
- 降低 `RotateToGoal.slowing_factor`。
- 如果原地转向太慢，适当增大 `acc_lim_theta`。

如果位置到了，但 `goal_yaw_reached` 为 false 或 `final_goal_yaw_error` 偏大：

- 检查 RViz 目标箭头方向是否就是你期望的最终朝向。
- 适当提高 `RotateToGoal.scale`。
- 适当提高 `GoalAlign.scale`。
- 如果转向不抖，可以略微提高 `max_vel_theta` 和 `acc_lim_theta`。
- 如果同时有 `turn_reversals` 或 `cmd_roughness_events` 偏高，先处理抖动，不要直接提高角速度。

如果 `amcl_max_xy_stddev` 或 `amcl_max_yaw_stddev` 偏高：

- 先不要继续提高速度。
- 检查初始位姿是否给准。
- 检查地图质量、墙边是否重影、雷达是否被遮挡。
- 检查里程计和雷达坐标系是否稳定。
- 调参脚本会优先提高 `max_beams`、`min_particles` 和 `max_particles`，先稳定位姿再优化速度。

如果沿路径行驶时左右摆动：

- 降低 `PathAlign.scale` 和 `GoalAlign.scale`。
- 如果 CPU 占用高，降低 `vtheta_samples`。
- 适当缩短 `sim_time`。

如果离障碍物太近：

- 增大 `inflation_radius`。
- 增大 `BaseObstacle.scale`。
- 在狭窄区域降低 `max_vel_x`。
- 用 `analyze_nav_metrics` 确认 `min_front_range` 是否改善。

如果开阔区域速度太慢：

- 使用 `n5` 快速版做对比。
- 谨慎增大 `max_vel_x` 和 `max_speed_xy`。
- 保持 `obstacle_range` 和 `raytrace_range` 与雷达能力匹配。
- 只有快速版评分接近或高于稳定版时，才继续提高速度。
- 对比耗时时优先使用 `goal_elapsed_seconds`，它表示从发目标点到真正到点的时间。
- `duration_seconds` 是监控程序总运行时间，会受你什么时候按 Ctrl+C 影响。

如果已经到达目标点，但 `goal_path_efficiency` 偏低：

- 在 RViz 里对比全局路径和实际行走轨迹。
- 检查局部代价地图是否把可走区域膨胀得过窄。
- 适当提高 `PathDist.scale` 和 `GoalDist.scale`，让局部轨迹更贴近全局路径并向目标推进。
- 调参脚本会优先生成更重视路径效率的候选参数，而不是继续加速。

如果 `cmd_gap_count` 或 `cmd_max_gap` 偏高：

- 检查 Nav2 控制器频率和日志。
- 检查 Jetson CPU 占用是否过高。
- 检查 `/cmd_vel` 发布是否有明显停顿。
- 先解决控制指令断流，再继续提高速度参数。
- 调参脚本会优先降低 DWA 计算负载，例如减少采样数、缩短仿真时域、关闭详细轨迹调试。

如果 `cmd_roughness_events`、`cmd_max_linear_accel` 或 `cmd_max_angular_accel` 偏高：

- 先不要继续提高 `max_vel_x`。
- 降低 `acc_lim_x`、`acc_lim_theta`。
- 适当降低 `max_vel_theta`，减少急转。
- 调参脚本会优先生成更平滑的候选参数，降低急加速、急刹和突然转向。

## 建图检查表

使用 `m1` 和 `m2`，然后用 `m3` 慢速驾驶。

| 项目 | 结果 | 备注 |
| --- | --- | --- |
| 墙边是否笔直 |  |  |
| 是否有重影障碍物 |  |  |
| 回环后是否明显漂移 |  |  |
| CPU 占用是否可接受 |  |  |
| 地图保存是否成功 |  |  |

如果墙边噪声大：

- 增大 `minimum_score`。
- 增大 `map_gmapping_4ros_s2_launch.py` 里的 `jump_threshold`。
- 调整 `params/slam_gmapping.yaml` 里的 `sigma` 和 `lsigma`。

如果建图延迟明显或 CPU 占用高：

- 降低 `particles`。
- 增大 `linearUpdate` 和 `angularUpdate`。
- 增大 `map_update_interval`。

如果大面积开阔区域缺失：

- 增大 `maxUrange`。
- 扩大 `xmin`、`xmax`、`ymin` 和 `ymax`。
