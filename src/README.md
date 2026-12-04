# LanderPi 三色搬运源码

本目录按 2026 年 11 月 24 日归档的项目结构整理。11 月 17 日的一轮整车测试完成三次抓取与三次投放。电脑端运行任务入口和抓放服务，车端运行 ROS 2 建图、导航、视觉与机械臂执行节点。复核时可以先运行导航单元测试，再跟随下表阅读任务与硬件的接口。

| 入口或模块 | 功能 |
| --- | --- |
| `real_mission.py` | 电脑端全流程入口。读取工况、检查控制权、启动抓放服务和车端任务，记录运行状态 |
| `integration/online_navigation/run_full_flow.py` | 车端全流程入口。启动导航节点和抓放桥接，记录阶段及最终状态 |
| `integration/online_navigation/corridor_stack.launch.py` | 启动 slam_toolbox、碰撞监测与任务节点，加载车端 ROS 配置 |
| `integration/online_navigation/corridor/straight_route.py`、`footprint_clearance.py` | 在栅格图上搜索固定朝向的绕行路线，按矩形外廓检查路径 |
| `integration/online_navigation/corridor/transport_batch.py`、`transport_bridge.py` | 跟踪筐内和夹爪中的物块，决定下一目标，向电脑端服务发起抓放作业 |
| `robot/mission_vision.py`、`mission_vision_node.py` | 根据 RGB-D 图像中的色块或圆靶，为底盘提供靠近与停车观测 |
| `transport_service.py`、`transport_jobs.py`、`transport_backend.py` | 提供抓放接口，记录作业状态并执行示教动作与结果核验 |
| `arm_transfer.py`、`red_transfer.py`、`detector.py` | 实现蓝绿入筐、红块夹持，以及抓放环节的 Grounding DINO 图像检测 |
| `ros_driver/teach-transaction.patch` | 归档实车的底层控制器改动，含示教事务服务、舵机读回和协议处理 |

## 离线运行

以下命令在本目录执行。导航测试覆盖栅格绕行、车身外廓检查、目标识别后的停车、任务交接等行为，全部使用本地夹具。安装 `numpy`、`scipy` 与 `PyYAML` 后运行。

```bash
cd integration/online_navigation
python -B -m unittest discover -s tests -p "test_*.py"
```

从本目录运行电脑端算法和任务逻辑测试。电脑端还使用 opencv-contrib-python、SciPy、NumPy、psutil。HTTP 服务的集成测试可单独运行，测试仅绑定本机回环接口。

```bash
python -B -m unittest tests.test_geometry tests.test_robot_clock tests.test_cargo_health tests.test_marker_sweep tests.test_control_ownership tests.test_fixed_geometry_cache tests.test_transport_framework.JobTests tests.test_transport_framework.GateTests tests.test_transport_framework.BatchTests
python -B -m unittest tests.test_three_color_end_to_end
```

2026 年 12 月 4 日复核时，导航目录的 188 项测试全部通过。在 Windows 上运行完整电脑端测试 `python -B -m unittest discover -s tests`，65 项中通过 64 项，包括两种蓝绿装载顺序的本机 HTTP 抓放交接。余下的 `test_real_concurrent_readers_and_writer_have_no_io_or_json_errors` 在多个读者与写者并发替换心跳文件时遇到 `PermissionError`。该用例位于 `tests/test_heartbeat_stream.py`，可单独复测。

## 实车运行环境

电脑端的实车入口沿用 Windows 文件锁，另需 Paramiko、PyTorch、Transformers 及 Pillow。历史环境使用 Transformers 4.57.1 和 OpenCV contrib 4.12。检测器从 `models/grounding-dino-tiny/` 读取权重、模型配置和分词文件。在本目录通过 Hugging Face CLI 获取项目所用的固定版本。[Grounding DINO 模型文件](https://huggingface.co/IDEA-Research/grounding-dino-tiny/tree/a2bb814dd30d776dcf7e30523b00659f4f141c71)

```bash
hf download IDEA-Research/grounding-dino-tiny --revision a2bb814dd30d776dcf7e30523b00659f4f141c71 --local-dir models/grounding-dino-tiny
```

原工程的 `model.safetensors` 为 689,359,096 字节，SHA-256 为 `1a2412ef99bd74bcd3c2a246fa1e48581f8889a1300c9051974741314fc042f3`。

车端使用装有 ROS 2 Humble 的 MentorPi 容器。需要厂家底盘、激光雷达、RGB-D 相机和机械臂驱动，以及 slam_toolbox、碰撞监测、厂家消息与运动学包。启动文件从厂家工作空间读取 SLAM 及导航参数，机械臂间隙检查读取 LanderPi 的 URDF/Xacro 与网格，红块动作还用到厂家的 `init.d6a`。驱动须提供 `/ros_robot_controller/teach/transaction` 服务。在兼容的厂家驱动包中核对 `ros_driver/source_hashes.json` 与补丁，可检查实车使用过的四个控制器文件。SHA-256 对应归档文件的原始字节，补丁按 LF 文本比较。

按原车布局，容器共享的视觉工程目录包含本目录的顶层 Python 文件、`robot/` 和 `config/`。把 `integration/online_navigation/` 放入容器共享区中 `corridor_navigation_20261102/online_navigation/`。源码中的厂家容器挂载关系、坐标系、相机标定、几何参数及示教点都对应当时那台车。换平台时需核对驱动接口、挂载和服务、标定及示教点。几何参考和抓放配置中的历史状态字段按归档原样保留。

远程地址和账号默认留空，通过 `LANDERPI_HOST` 与 `LANDERPI_USER` 或 `config/arm_transfer.json` 设置。密码可交互输入。客户端按标准 SSH 已知主机记录校验主机身份，也可用 `LANDERPI_KNOWN_HOSTS` 指定已核对的文件。容器名和容器内运行用户可用 `LANDERPI_CONTAINER`、`LANDERPI_CONTAINER_USER` 设置。查看 `python real_mission.py --help` 可列出命令。实车流程使用 `full_taught.json` 和 `navigation_straight.json`；`--prepare` 会连接已配置的小车检查环境，`--start` 会发起真实运动。

## 源码来源

主体取自归档中的“电脑端正式工程”，保留了与该版业务代码配套的离线测试。`robot/taught_pick_front.py` 取自同批“车端当前代码”的部署版本。驱动补丁按留存的改动前节点、SDK 与归档当日车端实际文件生成，包含当时新增的两个 Python 模块。为便于在其他环境查阅与配置，本版移除了固定的设备地址、登录账号与旧 SSH 主机密钥文件，并提供容器连接参数。此源码目录未在新设备上完成整车复测。
