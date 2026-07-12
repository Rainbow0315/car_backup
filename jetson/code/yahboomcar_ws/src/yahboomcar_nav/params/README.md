# 导航参数配置说明

## DWA

- `dwa_nav_params.yaml`：稳定版室内导航配置。窄路、第一次测试、障碍物较多的路线优先用它。
- `dwa_nav_params_fast.yaml`：快速版开阔区域配置。只有稳定版已经能可靠到达目标点后，再用它提高速度。
- `dwa_nav_params_candidate.yaml`：下一轮 DWA 测试候选配置，由调参脚本生成，用 `n6` 启动。

## TEB

- `teb_nav_params.yaml`：偏保守的 TEB 配置，只使用雷达代价地图。默认关闭 voxel layer，避免依赖尚未确认的深度点云话题。

## 建图

- `slam_gmapping.yaml`：项目内维护的 GMapping 参数，被 `map_gmapping_a1_launch.py` 和 `map_gmapping_4ros_s2_launch.py` 使用。

## 常用校验和调参命令

- `ros2 run yahboomcar_nav validate_nav_profiles`：实车测试前检查导航配置、launch 引用和快捷命令是否一致。
- `ros2 run yahboomcar_nav nav_test_monitor --ros-args -p profile:=dwa_stable -p route_id:=lab_loop_a`：导航运行时记录可对比的实车测试指标。
- `ros2 run yahboomcar_nav analyze_nav_metrics --route lab_loop_a`：分析最近测试结果，并输出调参建议。
- `ros2 run yahboomcar_nav summarize_nav_metrics --trials 3`：按路线汇总最近 3 次测试，找出每条路线表现最好的配置。
- `ros2 run yahboomcar_nav tune_dwa_profile --route lab_loop_a --profile dwa_stable --trials 3`：根据同一路线重复测试结果生成新的 `dwa_nav_params_candidate.yaml`。
- `ros2 run yahboomcar_nav accept_dwa_candidate --route lab_loop_a --trials 3`：判断候选配置是否安全地优于基准配置。
- `ros2 run yahboomcar_nav promote_dwa_candidate --route lab_loop_a --trials 3`：预览候选配置提升操作。确认无误后再加 `--yes` 真正覆盖目标配置。

如果测试结果里 `cmd_gap_count` 或 `cmd_max_gap` 偏高，调参脚本会优先降低 DWA 控制器计算负载，而不是继续提高速度。

如果测试结果里 `cmd_roughness_events`、`cmd_max_linear_accel` 或 `cmd_max_angular_accel` 偏高，调参脚本会优先降低加速度和角速度上限，让下一版候选参数更平滑。

如果测试结果里 `goal_path_efficiency` 偏低，说明小车虽然可能到点，但实际行走路径绕得多。调参脚本会优先提高路径跟随和目标推进权重。

如果测试结果里 `goal_yaw_reached` 为 false 或 `final_goal_yaw_error` 偏高，说明位置到达但最终朝向不准。调参脚本会在不抖动的前提下增强 rotate-to-goal 收尾行为。

如果测试结果里 `amcl_max_xy_stddev` 或 `amcl_max_yaw_stddev` 偏高，说明定位置信度不足。调参脚本会优先加固 AMCL 粒子和激光束设置，而不是继续提高速度。

完整测试流程见 `docs/navigation_tuning.md`。
