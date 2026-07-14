# 激光跟随优化说明

本次优化对象是 `yahboomcar_laser` 包里的激光跟随节点，常用入口保持不变：

```bash
ros2 run yahboomcar_laser laser_Tracker_a1_X3
```

如果你的旧镜像包名仍是 `icar_laser`，对应命令是：

```bash
ros2 run icar_laser laser_Tracker_a1_X3
```

## 优化内容

1. 缩小目标搜索角度

   原逻辑会在较宽角度里直接取最近点，容易把侧边障碍或墙角当成跟随目标。现在默认只在车头前方约 `20` 度范围内寻找目标，并且按“距离接近期望距离、角度靠近中心、与上一帧连续”综合打分。

2. 优化 PID 减少抖动

   新控制器加入了死区、输出限幅、D 项低通滤波和命令平滑。目标距离或角度只有很小变化时不会来回修正，能减少跟随时左右摆动和前后轻微抽动。

3. 目标丢失后的重捕逻辑

   目标短暂丢失时，小车不会立刻乱跑，而是朝上一次目标方向低速转动，并且只在更窄的重捕角度内尝试重新锁定；连续丢失超过设定帧数后停车。

4. 修复旧实现问题

   旧 `4ROS` 跟随代码里有 `self.laserAngle` 大小写错误，可能导致运行异常。现在所有 `laser_Tracker_*` 入口统一复用新的跟随控制器。

## 新增可调参数

保留原参数：

- `linear`：最大前后跟随速度，默认 `0.35`
- `angular`：最大转向角速度，默认 `0.85`
- `LaserAngle`：正常跟随搜索角度，默认 `20.0`
- `ResponseDist`：期望跟随距离，默认 `0.55`
- `Switch`：跟随开关，默认 `False`

新增参数：

- `TargetMinDist`：目标最小有效距离，默认 `0.12`
- `TargetMaxDist`：目标最大有效距离，默认 `1.0`
- `RecaptureAngle`：目标丢失后的重捕角度，默认 `24.0`
- `RecaptureFrames`：连续丢失多少帧后停止重捕，默认 `15`
- `RecaptureAngular`：重捕时的低速旋转角速度，默认 `0.22`
- `CommandSmooth`：输出速度平滑系数，默认 `0.35`
- `Debug`：打印跟随状态，默认 `False`

## 上车测试命令

推荐用 launch 一次启动底盘、雷达和跟随：

```bash
ros2 launch yahboomcar_laser laser_Tracker_a1_X3.launch.py
```

低速调试：

```bash
ros2 launch yahboomcar_laser laser_Tracker_a1_X3.launch.py linear:=0.22 angular:=0.65 Debug:=true
```

也可以按旧文档分三个终端运行：

```bash
ros2 run yahboomcar_bringup Mcnamu_driver_X3
ros2 launch sllidar_ros2 sllidar_launch.py
ros2 run yahboomcar_laser laser_Tracker_a1_X3 --ros-args -p Debug:=true
```

## 调参建议

如果容易跟到旁边障碍：

```bash
ros2 run yahboomcar_laser laser_Tracker_a1_X3 --ros-args -p LaserAngle:=16.0 -p TargetMaxDist:=0.9 -p RecaptureAngle:=18.0
```

如果目标稍微偏离后容易丢，可以临时略微放宽，但不要一次放太大：

```bash
ros2 run yahboomcar_laser laser_Tracker_a1_X3 --ros-args -p LaserAngle:=24.0 -p RecaptureAngle:=30.0 -p RecaptureFrames:=20
```

如果跟随时左右抖动：

```bash
ros2 run yahboomcar_laser laser_Tracker_a1_X3 --ros-args -p CommandSmooth:=0.25 -p angular:=0.65
```

如果前后距离修正太猛：

```bash
ros2 run yahboomcar_laser laser_Tracker_a1_X3 --ros-args -p linear:=0.25
```

## 测试观察点

- 目标在正前方：小车应平稳接近或后退到 `ResponseDist` 附近。
- 目标轻微左右移动：小车应平滑转向，不应快速摆头。
- 旁边有更近障碍：小车应优先跟随正前方目标，不应轻易切到侧边障碍。
- 目标短暂离开：小车应朝上次目标方向慢速重捕。
- 目标长时间丢失：小车应停止。
