# 激光避障优化说明

本次优化对象是 `yahboomcar_laser` 包里的厂商反应式激光避障节点，入口命令仍然保持原样，例如：

```bash
ros2 run yahboomcar_laser laser_Avoidance_a1_X3
```

如果你的旧文档或镜像里包名仍叫 `icar_laser`，命令形式对应为：

```bash
ros2 run icar_laser laser_Avoidance_a1_X3
```

## 优化内容

1. 绕行方向不再固定

   原逻辑主要按前、左、右三个计数阈值进入固定分支，例如正前方有障碍时偏向固定左转或右转。现在会分别计算左右两侧的障碍密度和最近距离，选择净空更好的一侧绕行。

2. 近障自动减速

   当前方还没达到硬避障阈值、但距离已经偏近时，小车不会继续用满速前进，而是按距离逐步降低线速度。

3. 平滑速度输出

   原代码在激光回调里使用 `sleep()`，会阻塞回调并导致速度命令一段一段输出。现在取消阻塞等待，改为连续发布并对线速度、角速度做平滑，减少左右抖动和突然猛转。

4. 遥控/开关介入更安全

   原代码里 `Moving` 没初始化，`JoyState` 或 `Switch` 介入时可能触发异常。现在启动时会初始化状态，并且只在需要时发布一次停止命令。

## 新增可调参数

保留原参数：

- `linear`：最大前进速度，默认 `0.5`
- `angular`：最大转向角速度，默认 `1.0`
- `LaserAngle`：左右避障扇区角度，默认 `40.0`
- `ResponseDist`：硬避障距离，默认 `0.55`
- `Switch`：避障开关，默认 `False`

新增参数：

- `WarningCount`：一个扇区内多少个近障点算障碍，默认 `10`
- `MinLinear`：绕障时允许的最低前进速度，默认 `0.04`
- `SlowDistanceFactor`：开始减速的距离倍数，默认 `2.2`，实际减速起点约为 `ResponseDist * 2.2`
- `SmoothFactor`：速度平滑系数，默认 `0.35`；越大响应越快，越小越稳
- `TurnHysteresis`：左右净空差距不明显时保持上次转向，默认 `0.08`
- `Debug`：打印避障状态，默认 `False`

## 上车测试命令

推荐用 launch 一次启动底盘、雷达和避障：

```bash
ros2 launch yahboomcar_laser laser_Avoidance_a1_X3.launch.py
```

launch 方式也可以直接传调参参数：

```bash
ros2 launch yahboomcar_laser laser_Avoidance_a1_X3.launch.py linear:=0.25 angular:=0.8 Debug:=true
```

也可以按旧文档拆成三个终端运行：

```bash
ros2 run yahboomcar_bringup Mcnamu_driver_X3
ros2 launch sllidar_ros2 sllidar_launch.py
ros2 run yahboomcar_laser laser_Avoidance_a1_X3
```

如果你的运行环境仍使用厂商旧包名，则第三条换成：

```bash
ros2 run icar_laser laser_Avoidance_a1_X3
```

## 调参建议

先用默认参数低速测试，确认停止和绕行方向正常：

```bash
ros2 run yahboomcar_laser laser_Avoidance_a1_X3 --ros-args -p linear:=0.25 -p angular:=0.8 -p Debug:=true
```

如果距离障碍太近才反应：

```bash
ros2 run yahboomcar_laser laser_Avoidance_a1_X3 --ros-args -p ResponseDist:=0.65
```

如果小车左右抖动：

```bash
ros2 run yahboomcar_laser laser_Avoidance_a1_X3 --ros-args -p SmoothFactor:=0.25 -p TurnHysteresis:=0.12
```

如果绕障太慢：

```bash
ros2 run yahboomcar_laser laser_Avoidance_a1_X3 --ros-args -p MinLinear:=0.06 -p SlowDistanceFactor:=1.8
```

如果障碍误报太多：

```bash
ros2 run yahboomcar_laser laser_Avoidance_a1_X3 --ros-args -p WarningCount:=14
```

## 测试观察点

- 前方单个障碍：小车应根据左右空间选择更空的一侧，而不是总是固定一个方向。
- 右侧障碍：小车应向左轻微修正。
- 左侧障碍：小车应向右轻微修正。
- 前方距离逐渐变近：速度应先下降，进入危险距离后再停止前进并转向。
- 左右空间差不多：小车应保持上次绕行方向，减少来回摆头。
