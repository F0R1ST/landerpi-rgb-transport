# LanderPi · 三色物块自主搬运

任务是在无地面引导线的场地里收齐红、绿、蓝三色物块，一次运过箱体障碍，再投向同色地面标靶。LanderPi 的前筐只有两个储位，因此蓝、绿两块先入筐，红块最后抓取并由夹爪夹持。这个装载顺序也决定了到站后先放红块，腾出夹爪再从筐内取物。

## 一次搬运怎样完成

| 阶段 | 小车如何判断和执行 | 对应代码 |
| --- | --- | --- |
| 找块并装载 | 车端用 HSV、轮廓和 RGB-D 深度寻找色块，对准车前作业点并停车。电脑端以 Grounding DINO 辅助抓取识别和图像复核。任务程序根据前筐库存选择下一块。 | [车端视觉](src/robot/mission_vision.py) · [库存与颜色决策](src/integration/online_navigation/corridor/transport_batch.py) |
| 载物绕障 | SLAM Toolbox 根据激光扫描更新占据栅格。直线路径受阻时，规划器把前筐计入矩形车身外廓，以八邻域 A* 搜索通路。麦克纳姆轮底盘保持朝向，沿路径横移和前进。 | [路径规划](src/integration/online_navigation/corridor/straight_route.py) · [底盘跟随](src/integration/online_navigation/corridor/straight_navigation.py) |
| 寻靶并投放 | 车端筛选同色地面圆靶，将靶心到车前作业点的水平偏差换算成底盘位移。停车后，抓放服务执行释放或从筐内取物，状态机根据回执更新库存，直至三项投放结束。 | [视觉对位](src/integration/online_navigation/corridor/sdk_alignment.py) · [抓放服务](src/transport_service.py) |

## 一轮实车测试

2026 年 11 月 17 日这轮测试先收绿、蓝、红三块，再按红、蓝、绿的顺序投放。从三块装载完成到红靶前停车约 **43 秒**，小车沿通道主方向净推进 **2.41 米**。绿块投放作业结束后，状态机进入 `COMPLETE`，最后一条底盘速度指令为零。从 `IDLE` 到任务结束共 **648.95 秒**。

![同一轮实车测试的六个抓放阶段](results/mission-frames.png)

六项抓放作业均有完成回执，其中五项通过程序图像复核。红块抓取时控制器记录了动作完成，画面判定不确定。本轮未测量物块落点到靶心的距离。[六项作业与图像复核](results/README.md) · [全程里程计记录](results/odometry-trace.csv)

## 复核与运行

- **查看导航表现。** 从红靶前停车时刻回看地图和视觉对位偏差，再对照两次较早的运输停滞记录，可查到小车最后收到哪条路线回执，以及停止推进后经历了多久才超时。[地图、曲线与事件表](docs/navigation.md)
- **运行工程。** 代码整理自 2026 年 11 月 24 日保存的电脑端工程和车端快照。运行说明给出离线测试入口、第三方模型版本及实车驱动依赖。[工程代码与运行说明](src/README.md)
