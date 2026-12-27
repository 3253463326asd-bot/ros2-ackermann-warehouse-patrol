# ROS 2 Ackermann 仓库巡检与安全导航

一辆前轮转向、后轮独立驱动的巡检车，从 HOME 出发，在 20 × 15 米仓库内依次访问 A 至 F 六个站点，再返回 HOME。两辆模拟推车横穿通道，第三个移动体在 D 到 E 之间封路。任务程序撤回行驶许可，利用激光观测生成绕行候选点，并交给 Nav2 试算和跟踪。

![仓库后轴轨迹、速度、安全余量与位置误差](docs/trajectory.png)

图中实线表示 Gazebo 真实轨迹，虚线表示定位结果，橙色箭头表示移动障碍的运动方向。右上图对照导航请求、安全层输出和车速反馈。

## 仿真记录

| 指标 | 一次完整巡检的结果 |
| --- | ---: |
| 任务状态 | A → B → C → D → E → F → HOME，DOCKED |
| 后轴行驶距离 | 44.48 m |
| 世界位姿记录跨度 | 306.51 s |
| 定位平面误差 RMSE | 5.07 cm |
| 与静态障碍最小包络净距 | 0.407 m |
| 与移动障碍最小包络净距 | 0.415 m |
| 任务重试 | 3 次 |

净距用独立记录的世界位姿、半径 0.62 m 的车身包络圆和障碍几何计算。保护余量还计入制动预留等因素。表中数值仅描述这次低速仿真。场景使用预建地图，移动体按预定轨迹移动。实车需要另行验证感知误差、制动和通信延迟。

## 代码入口

| 功能 | 实现 |
| --- | --- |
| 站点切换、行驶许可与绕行 | [巡检任务](scripts/patrol.py) · [圆柱拟合与候选点](scripts/detour.py) |
| 路径规划与跟踪 | [Nav2 配置](src/ackermann_navigation/config/nav2.yaml) · [速度与转角转换](src/ackermann_navigation/scripts/twist_to_drive) |
| 雷达、里程计和定位 | [感知节点](src/ackermann_perception/scripts/perception_node) · [融合里程计](src/ackermann_perception/scripts/fused_odom) |
| CBF-QP 安全过滤 | [约束和投影](src/ackermann_safety/src/cbf.cpp) · [仓库参数](src/ackermann_navigation/config/warehouse_cbf.yaml) |
| 底盘与关节控制 | [运动学](src/ackermann_chassis/src/kinematics.cpp) · [指令限幅与超时](src/ackermann_chassis/src/chassis_controller.cpp) · [ROS 2 节点](src/ackermann_sim/src/chassis_node.cpp) |
| 车体和仓库 | [SDF 车模](src/ackermann_description/models/inspection_vehicle/model.sdf) · [地图几何](maps/warehouse.json) · [场景生成](src/ackermann_perception/ackermann_perception/scene.py) |
| 独立验证 | [世界位姿采集](scripts/warehouse_truth.py) · [验收与绘图](scripts/assess_warehouse.py) |

## 构建与测试

使用 Ubuntu 22.04、ROS 2 Humble、Ignition Gazebo Fortress 6.18.0、C++17 和 Python 3.10。需预先具备 colcon、ament、各包 package.xml 所列依赖、Nav2 Humble、ros_gz_bridge、Ignition Transport 11 和 Msgs 8 的开发文件、NumPy、PyYAML、Matplotlib，以及仪表盘使用的 PyQt5。导航使用 Smac Hybrid、Dubins 前向搜索和 Regulated Pure Pursuit。

从仓库根目录执行以下命令。脚本使用 install/ros_stage3 定位可执行文件和配置。

~~~bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src --build-base build/ros_stage3 \
  --install-base install/ros_stage3 --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source scripts/source_nav2.sh
ctest --test-dir build/ros_stage3/ackermann_chassis --output-on-failure
ctest --test-dir build/ros_stage3/ackermann_safety --output-on-failure
python3 -B scripts/test_warehouse.py
~~~

项目验证环境使用单独解包的 Nav2 1.1.20。公开版环境脚本优先查找相邻的 vendor/nav2_humble_1.1.20/root，缺少该目录时使用已配置的 Humble Nav2。第三方二进制包与本机渲染补丁由运行环境提供。

## 运行仓库巡检

在已配置依赖的终端中运行无界面测试。传感器仿真需要可用的渲染环境。

~~~bash
bash scripts/run_warehouse.sh --check-control
bash scripts/run_warehouse.sh
~~~

每一次运行都会在 results 下创建新目录。完整运行结束后，在 assessment_* 中查看 report.json 和 trajectory.png，在 replay_* 中用浏览器打开 patrol.html 复盘。

WSLg 图形演示入口为 `bash scripts/show_project_gui.sh`。该脚本专用于已准备 OGRE-Next 2.2.5 GL3Plus 补丁的环境，启动前验证文件与绑定来源。缺少补丁或绑定时默认退出。启动后通过任务面板暂停、恢复、返库或取消。仓库地面采用 1 m 视觉网格，导航占据图分辨率为 0.05 m。

[巡检流程与验收](docs/warehouse.md) · [Ackermann 推导](docs/stage_2_controller.md) · [CBF-QP 推导与适用条件](docs/stage_4_cbf_qp.md)
