# LanderPi 三色物块自主搬运

基于 ROS 2 的移动抓取项目。LanderPi 在无地面引导线的场地内识别红、绿、蓝三色物块，一次装载后绕过障碍，再将物块分别送往同色圆靶。车前储物筐只有两个位置，蓝、绿两块先入筐，红块由夹爪夹持。到达投放区后先释放红块，夹爪便可从筐内取出其余两块。

## 实车演示

| 机械臂与前置储物筐 | 取料区与障碍物布局 |
| --- | --- |
| ![夹爪夹住蓝块，绿块位于前筐，红块仍在取料区](media/pickup.jpg) | ![小车位于三色物块旁，纸箱位于取料区一侧](media/test-arena.jpg) |

- [蓝块抓取与入筐 · 41 秒](media/blue-block-pickup.mp4)　绿块已在前筐中。近景可看到夹爪接近蓝块、抬升，再将蓝块送入另一侧筐位。
- [载物绕障与接近红靶 · 38 秒](media/loaded-navigation.mp4)　从场地上方可看到小车离开取料区，载着三块物料绕过纸箱，向红色圆靶靠近。

## 系统流程

| 阶段 | 实现 | 代码入口 |
| --- | --- | --- |
| 找块与装载 | 车端结合 HSV、轮廓与 RGB-D 深度估计色块位置，引导底盘对准车前作业点。电脑端以 Grounding DINO 辅助抓取识别和图像复核，任务程序按筐内库存选择下一块。 | [车端视觉](src/robot/mission_vision.py) · [库存与调度](src/integration/online_navigation/corridor/transport_batch.py) |
| 载物导航 | SLAM Toolbox 从激光扫描构建占据栅格。直行受阻时，八邻域 A* 按包含前筐的矩形车身外廓检查通路，麦克纳姆轮底盘保持朝向完成横移与前进。 | [栅格路径规划](src/integration/online_navigation/corridor/straight_route.py) · [底盘跟随](src/integration/online_navigation/corridor/straight_navigation.py) |
| 对靶与投放 | 车端识别同色圆靶，根据靶心与车前作业点的偏差调整底盘。停车后执行抓放，任务状态机收到作业回执后更新库存。 | [视觉对位](src/integration/online_navigation/corridor/sdk_alignment.py) · [抓放服务](src/transport_service.py) |

## 实测结果

一轮有完整日志的任务按绿、蓝、红的顺序装载，再按红、蓝、绿的顺序投放。从 `IDLE` 到 `COMPLETE` 用时 **648.95 秒**。六项抓放作业均返回 `DONE`，其中五项通过程序图像复核。红块抓取有动作完成回执，但图像判定不确定。该轮未测量物块落点到靶心的距离。[车载相机六阶段画面与逐项记录](results/README.md)

从装载完成到红靶前停车的 **43 秒**内，小车沿通道方向净推进 **2.41 米**。导航记录附有该段的地图、视觉对位曲线，以及另外两轮运输停滞的路线回执和超时分析。[导航实测与停滞排查](docs/navigation.md)

## 快速开始

在仓库根目录执行下列命令，可在无实车环境中运行栅格绕行测试。

```bash
python -m pip install numpy scipy PyYAML
cd src/integration/online_navigation
python -B -m unittest discover -s tests -p "test_translation_route.py"
```

完整测试命令、电脑端与车端入口、检测模型和 ROS 2 驱动依赖见[源码与运行说明](src/README.md)。
