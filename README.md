# RM27 导航仿真（WSL / MuJoCo）

完成下文的[首次构建](#从源重建)后，在 WSL 终端运行：

```bash
cd ~/rm_navigate_test && ./scripts/run.sh
```

默认打开三个窗口：二维导航、MuJoCo 三维仿真和三维点云。等二维窗口右下角显示 `LOCALIZED`，在蓝色区域**单击**一个点即可导航。黄箭头是 Point-LIO + 先验重定位给出的实时位姿，青线是 Nav2 全局路径，绿线是 MPC 预测，橙圈是目标。到点显示 `ARRIVED`。浅蓝边缘代价较高，灰色不可通行；隔开的蓝色区域需要从对应区域起车。按住 Shift 单击可在附近重新给定位置，保持上次估计的朝向。关闭二维窗口，或在启动终端按 Ctrl+C 结束。

MuJoCo 窗口读取同一台仿真车的实时三维姿态。默认 `Follow` 跟车；点 `Arena` 切换全场，拖动旋转视角，滚轮缩放。青线显示 Nav2 路径，橙色短桩标记目标；底部显示车体高度、俯仰、云台关节角，以及底盘和云台各自的对地转速。只关点云用 `cloud:=false`，只开二维用 `viewer:=false cloud:=false`，无界面用 `gui:=false`。

点云窗口中，灰蓝是 CAD 先验，青色和橙色是左右雷达的回波（用仿真坐标绘制，便于比较），粉色和紫色是左右雷达被车体截住的位置，绿色是按**估计位姿**投到先验上的 Point-LIO 点云。各层可独立隐藏；选 `Body detail` 可近看自遮挡和方形底盘轮廓，`Follow robot` 跟车，`Field` 看全场。左雷达负责里程计和重定位，右雷达负责实时避障。

## 用键盘制造动态障碍

默认在二维地图和三维仿真中各显示同样的两辆障碍车。点击二维导航窗口使其获得焦点，然后按住按键移动；松开或切到别的窗口即停车。

| 障碍车 | 平移（沿地图方向） | 转向 |
| --- | --- | --- |
| 1 号英雄（橙色） | `W A S D` | `Q / E` |
| 原版 3 号步兵（蓝色） | 方向键 | `U / O` |

地图上的车标显示两辆车的仿真位置，红色点线表示右雷达识别到的障碍和估计的运动方向。绕障时可点击新目标，也可以把障碍车停在路线或狗洞口，观察导航等待或改道。俯视全场可在 MuJoCo 窗口切换 `Arena`。

```bash
# 英雄停在上坡路线中间，龟步应绕行
./scripts/run.sh spawn:=-8,-2.8 demo:=-8,0.3 hero1_spawn:=-8,-1.2 infantry3_spawn:=off
# 北侧远高地狗洞：英雄在出口以东，可以用 A 把它开向洞口
./scripts/run.sh spawn:=-2.45,6.92 yaw:=0.15 demo:=2.35,6.92 hero1_spawn:=3.85,6.92
```

用 `obstacle_robots:=false` 隐藏两辆车；无界面启动时默认不生成，可用 `obstacle_robots:=true` 打开并通过 ROS 控制。用 `dynamic_avoidance:=false` 可以对照关闭右雷达避障，场景碰撞仍生效。障碍车模型来源见 [资产说明](assets/SOURCES.md)。

右雷达以 10 Hz 生成去畸变点云。借鉴 [浙江大学 Hello World](https://bbs.robomaster.com/article/1938205?source=4) 的[先验差分、聚类跟踪和短时预测](https://github.com/Polyacetone/HWSentryNav26/blob/f5f9412/DESIGN.md#13-在线动态障碍层)，先过滤 CAD 已有结构和低地面回波，再对剩余点聚类、关联航迹并估计速度。MPC 检查预测时域内的逐段净空，必要时减速或停车；原地停下也有碰撞风险时，可在开阔区短距离让行。持续受阻时 NavFn 用带障碍物膨胀的实时代价图重新规划。轨迹短暂丢失时保留占用，过期后清除。

参考 [哈工大（威海）HERO](https://bbs.robomaster.com/article/1942944?source=4) 的[双雷达去畸变、在线代价层和等待回退策略](https://github.com/LiuJinbo1027/HERO_2026_Sentry_NAV/tree/d96408c)，将避障层和静态地图分开。避障点使用左侧定位输出、底盘 IMU 和关节测量投到地图，规划器不读取障碍车的仿真位置。

窗口通过 WSLg 显示。本机的 ROS 节点、MuJoCo 和界面都在 WSL 中运行，不需要启动 Windows 仿真器、TCP 转发或 X Server。可另外启动 RViz（本机 Mesa/llvmpipe 可能报代价地图着色器错误）：

```bash
./scripts/run.sh gui:=false rviz:=true
```

可以用脚本直接给定场地坐标（米），或指定起点 `spawn:=x,y` 和朝向 `yaw:=弧度`：

```bash
./scripts/run.sh demo:=-8.0,0.0
./scripts/run.sh gui:=false demo:=-8.0,4.7 csv:=artifacts/runs/manual.csv
```

第一条从默认起点 `(-8,-2)` 驶上约 20 cm 的缓坡。第二条绕过挡住直达路线的地形后到点。可直接观察两段波浪路：

```bash
# 左下波浪路
./scripts/run.sh spawn:=-9.5,-6.5 demo:=-5.65,-6.5
# 右上波浪路
./scripts/run.sh spawn:=9.5,6.5 yaw:=3.141592653589793 demo:=5.65,6.5
```

右上演示让车头朝场内起步，左侧雷达能看到更多可用于定位的结构。波浪段的重复几何会降低单雷达在部分朝向的定位精度。底盘沿地形改变高度和俯仰，假设动力充足；仿真未计算轮胎打滑、悬架或底盘驱动扭矩。

启动时的先验位姿默认故意偏置 `seed_bias:=0.30,-0.20`，可以改成相对于起点的其他已知小偏差。

## 拖拽瞬移与盲重定位

```bash
cd ~/rm_navigate_test && ./scripts/run.sh relocalize_demo:=true
```

在二维窗口确认 `Teleport test` 已选中，从一块远离狗洞梁的蓝色区域按住左键，拖出车头方向，再松开。车从箭头起点和方向继续自转，粉色箭头标记瞬移时的真值，直到 `LOCALIZED` 后黄箭头才重新显示估计。再点一下 `Teleport test` 可切回常规的点击导航。

每次跳转清掉旧轨迹和点云、重启 Point-LIO。底盘暂停平移，底盘和云台分别按各自的对地角速度自转。演示把虚拟 IMU 放在底盘旋转中心，用陀螺仪拼起瞬移后新扫的左雷达点云，向全场先验搜索，再将通过复核的匹配交回 Point-LIO 和 small_gicp。定位器不读取拖拽指定的坐标或方向。

演示默认加一组橙色虚拟定位板，MuJoCo、雷达射线和演示先验都使用同一套几何，原场地和代价地图不变。想测试不加标志的原版 RM27，追加 `relocalize_markers:=false`；当两侧近似对称、测不到足够区分特征时，定位会留在 `RELOCALIZING GLOBAL` 继续收集扫描。可以另选一个位置再试。

## 云台自转与六个狗洞

正常行驶和等待时，底盘对地以 **+4 rad/s** 自转，云台对地以 **−π rad/s** 反向自转。在平地上，大 yaw 关节相对底盘约为 **−7.14 rad/s**。可用 `chassis_spin` 和 `gimbal_spin` 分别覆盖对地角速度，单位均为 rad/s。开阔路段的平移巡航参考速度为 **0.86 m/s**；靠近障碍物或通过狗洞时仍按各自的限速行驶。二维地图的紫线标出限高梁，点击洞另一侧的可通行区域即可交给 Nav2 规划。

下面的命令演示北侧远高地隧道，并在过洞途中给云台施加一次仿真扭矩：

```bash
cd ~/rm_navigate_test && ./scripts/run.sh spawn:=-2.45,6.92 yaw:=0.15 demo:=2.35,6.92 gimbal_bump_at:=passage
```

横向四洞在原来的引道入口停车对齐底盘。方形底盘选四个平行朝向中转角最短的一个，沿中线穿过，可以正向、倒向或侧向平移。云台继续对地自转，直到离梁中心约 **0.67 m** 的停靠点才转回车体正前方并折叠。底盘最后一条边越过保护线就边走边展开；云台展开后恢复自转，底盘保持对齐驶完原出口引道后再恢复自转。

竖向两洞仍在靠近梁的位置对齐。场地网格测得洞口内侧墙相距约 **0.80 m**，中线是 **x = ±4.686 m**，比原路线向场地内侧偏移约 16.4 cm。地图、规划和仿真共用修正后的中线；仿真用网格测得的墙面检查车体足迹。

折叠姿态受扰超限时暂停推进，恢复后继续。可用 `gimbal_bump_at:=passage` 在第一次过梁时触发扰动，也可以指定启动后的仿真秒；默认无人工扰动。各洞的坐标、底盘对齐位置、云台回正位置与墙面余量见 [六洞验收](artifacts/passage_verification.json)。

进洞前探测到出口或中线被占用时会等待；过洞中遇到障碍或长时间没有进展，会沿中线缓速退出，保持底盘对齐，直到整车离开限高区才展开云台。退出后临时封闭该洞，保留目标重规划。有可用替代路线时绕行；没有时等待通道清空。两侧都不安全时显示 `PASSAGE_TRAPPED` 并停车，重新测到安全出口后才尝试脱离。反复无进展会限制重试次数；清除造成机械卡滞的原因后，可以重新点目标发起恢复。

## 地图、车体和 ROS 接口

- **场地**：使用仓库内的 `assets/GROUND_RM27.glb`。它的 Open CASCADE 装配名 `00_RMUC20270001_ASM` 与 `RMUC2027_V1.0.0.stp` 一致，尺寸为 28 × 16 m；文件指纹见 [assets/SOURCES.md](assets/SOURCES.md)。构建时从该网格生成 MuJoCo 场地、8 cm 栅格和约 49 万点的二进制先验 PCD。glTF 的 `(x,y,z)` 转为 `(x,-z,y)`，场地、代价地图和先验点云共用这个坐标。
- **底盘与云台**：保留全向运动学底盘，车身贴合地形高度和坡向。三维视图使用龟步 SolidWorks 总装的现有 CAD 导出，车架、舵轮、全向轮、云台、折叠臂和雷达随对应关节显示。仿真中的 yaw 和折叠关节有惯量、限幅和反馈；底盘和洞口采用几何联锁，不做整车接触动力学。
- **雷达**：左右 MID-360 均按 CAD 位姿计算射线，参考 `rm_TMNT_sim`，让回波随云台、机械臂和相机遮挡变化。两侧使用当前关节姿态、场地网格和障碍车网格；固定外参在 `config/robot.json`。左扫描按每批点的关节角变换到固定在底盘的虚拟 IMU 坐标，独立供 Point-LIO 使用；右扫描独立进入避障管线。虚拟 IMU 默认位于自转中心，减少高速自转时的偏心加速度。
- **定位**：使用从北极熊 [pb2025_sentry_nav](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav) 固定版本引入的 `point_lio` 和 `small_gicp_relocalization`，区分上游版本与本项目改动的说明见 [third_party/README.md](third_party/README.md)。桥接逐帧检查左雷达扫描的静态内点比例和分布，剔除明显偏离地图的点，在后台复核 `map → odom` 候选。短时遮挡时冻结地图纠偏，最多用 **1.5 秒**新鲜连续的 Point-LIO 里程计接续；右雷达仍持续避障。短时遮挡结束时限幅纠偏，遮挡持续时逐步减速，超时或里程计失效时停车。仿真真值用于三维显示、几何联锁和评估，导航使用 `/base_pose`。
- **规划**：全局使用 ROS 2 Nav2 的 NavFn A*，局部使用 OSQP 求解 1.4 秒滚动预测，约束速度、加速度和足迹净空。平移速度按场地坐标规划，结合底盘实测转速及时更新车体坐标中的指令，使底盘能边自转边沿原路线行驶。局部轨迹不安全时会停车并尝试重规划。
- **通行性**：沿垂直射线寻找有净空的支撑面，根据相邻格高差、坡度、缺失支撑和底盘膨胀生成代价。一般路面最大坡度 23°、最大格间高差 6 cm、垂直净空 34 cm、规划膨胀半径 40 cm。在左下及右上两段已知波浪路的范围内，格间高差上限为 6.5 cm；侧墙、落差、坡度和足迹净空仍照常检查。两段波浪路把场地主要分区连通。阈值和区域在 `config/robot.json` 中；坡度、高差和足迹配置会在启动时重新分类，修改净空或网格分辨率需重新生成场地资产。栅格是单层 2.5D，六个经官方图纸和网格复核的狗洞显式选择梁下地面；不在清单中的重叠地形仍按原净空规则选一层。狗洞的中心、轴线、引道和梁深在 `config/passages.json`，停靠与展开位置根据梁边和底盘尺寸计算。

常用 ROS 话题：

| 话题 | 用途 |
| --- | --- |
| `/map` | 先验代价地图，100 为不可通行 |
| `/planning_map` | NavFn 规划地图，叠加当前障碍和临时封闭的狗洞 |
| `/clicked_point`、`/goal_pose` | 地图坐标系的目标点 |
| `/initialpose` | 附近的位置和朝向初值，用于重新重定位 |
| `/base_pose`、`/tf` | 定位输出 |
| `/global_path`、`/mpc_prediction` | Nav2 和 MPC 路径 |
| `/livox/lidar` | 左 MID-360 原始扫描 |
| `/livox/lidar_compensated`、`/livox/imu` | Point-LIO 的雷达与固定 IMU 输入 |
| `/obstacles/right_scan`、`/obstacles/residuals` | 右雷达在地图坐标中的去畸变点云及先验差分后的点 |
| `/obstacles/tracks` | 检出的障碍中心、半径和 XY 速度 |
| `/sim/hero1/cmd_vel`、`/sim/infantry3/cmd_vel` | 两辆障碍车的地图轴平移和转向指令（发送间隔小于 0.35 仿真秒） |
| `/sim/obstacle_robots` | 两辆障碍车的仿真位姿，供界面显示和测试 |
| `/sim/lidar_visibility` | 左右雷达回波及被车体挡住的射线端点，字段 `kind` 为 0、1、2、3 |
| `/localized_scan` | 用估计的地图变换投影后的扫描 |
| `/sim/teleport`、`/sim/last_teleport` | 演示的瞬移输入与测试真值记录 |
| `/joint_states` | 实测大 yaw、折叠 Roll 和小 yaw 的角度及速度 |
| `/cmd_vel`、`/navigation_status` | 底盘控制及状态 |
| `/sim/ground_truth` | 仿真真值，供三维窗口和验收使用 |

从另一 WSL 终端看 ROS 话题时先执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=27 ROS_LOCALHOST_ONLY=1
ros2 topic echo /navigation_status
```

## 从源重建

在 Ubuntu 22.04 或 WSL Ubuntu 22.04 中安装 [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) 后，从仓库根目录执行：

```bash
sudo apt install python3-dev python3-venv python3-pyqt5 python3-colcon-common-extensions \
  build-essential cmake libgl1 libglfw3 libeigen3-dev libpcl-dev libgoogle-glog-dev \
  ros-humble-ament-cmake-auto ros-humble-rosidl-default-generators \
  ros-humble-rclcpp-components ros-humble-tf2-eigen ros-humble-pcl-ros \
  ros-humble-nav2-planner ros-humble-nav2-navfn-planner ros-humble-nav2-lifecycle-manager
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r requirements.txt
./scripts/build_ros.sh
./scripts/run.sh
```

`build_ros.sh` 从仓库内的 [third_party/](third_party/README.md) 构建 ROS 依赖，首次构建不用下载其他 Git 仓库，也不需要 Livox SDK。上面的 apt 和 pip 安装仍需要软件源。此前用旧版脚本编译过的工作区，更新后执行一次 `./scripts/build_ros.sh`。可选的 RViz 入口 `rviz:=true` 需要安装 `ros-humble-rviz2`。

首次启动会从仓库内的 GLB 生成场地网格、栅格、先验 PCD 和过洞几何。用 `./scripts/import_rm27.sh` 手动重建场地，或传入替换用的 GLB 路径。用 `.venv/bin/python scripts/import_guibu.py` 从仓库内的 MJCF 和 STL 重建龟步；也可显式传入另一个 MJCF 文件，或含 `passage.xml` 的目录来更新模型。生成的场地数据、原始 CAD 文件、运行日志、编译产物和编辑器缓存不进 Git。

若要在 WSL 中尝试用 Open CASCADE 从 STEP 重导，可在已有虚拟环境中运行 `.venv/bin/python -m pip install cadquery-ocp==7.8.1.1.post1`，再运行 `.venv/bin/python scripts/step_to_glb.py /path/to/RMUC2027_V1.0.0.stp /path/to/new_rm27.glb`。此工具的单位与轴向转换经过小型 CAD 验证；本次没有完成 653 MB 原场地的重新网格化。工作区已有用于验收的 RM27 GLB，可以独立启动，重导资产需要重新跑验收脚本。

验收入口：

```bash
.venv/bin/python -m unittest discover -s tests
.venv/bin/python scripts/verify.py
.venv/bin/python scripts/verify_passages.py
source /opt/ros/humble/setup.bash && source install/setup.bash
.venv/bin/python scripts/verify_relocalization.py
.venv/bin/python scripts/verify_localization_continuity.py
.venv/bin/python scripts/verify_obstacles.py
```

验证脚本在隔离的 ROS 域中分别跑上坡、绕行和两段波浪路，要求到点、无足迹越界，并检查实际轨迹的起伏和定位误差。日志与轨迹时间序列在 `artifacts/runs/`，摘要在 [verification.json](artifacts/verification.json)。实测记录：[代价地图和轨迹](artifacts/rm27_terrain_preview.png) · [左下三维](artifacts/rm27_wave_mujoco.png) · [右上二维](artifacts/rm27_wave_northeast_navigation.png) · [右上三维](artifacts/rm27_wave_northeast_mujoco.png)。

定位连续性验收会暂时降低送入地图匹配的左雷达点云质量，同时保留实时 Point-LIO 里程计。脚本检查 0.8 秒内的定位输出和车速，以及遮挡持续 2.2 秒时是否能停车并在点云恢复后继续行驶。

六洞验收在两个方向都检查实际位置穿过梁下、折叠和展开的位置、底盘对齐，以及出洞后的对地转速。横向洞另核对云台在引道自转，竖向洞核对车体到实测侧墙的余量；另有一次梁下扰动测试。三维实测见 [龟步过洞](artifacts/rm27_guibu_passage.png) 和 [出洞后的对地转速](artifacts/rm27_ground_spin.png)。

动态验收检查停放障碍绕行、移动障碍横穿和洞内受阻后的折叠回退、重规划、二次通行。障碍车以网格产生真实遮挡和雷达回波，用近似圆形足迹做运动学碰撞联锁。

四座约 249 mm 的低梁与现有 CAD 的某些合页顶点间距不到 1 mm，最小处约有 0.4 mm 重叠。仿真假定底盘动力充足，未模拟轮胎打滑、悬架和驱动扭矩。实车需接入雷达、IMU 和底盘，硬同步双雷达时间并重新标定外参，实测折叠后净空、底盘间隙、允许坡度和台阶高度，用现场点云核对 CAD 先验。


# 移植说明（更像人话版）

先记住一句话：**这个工程并不是一个 ROS 导航工程；它更像一个用 Python 写的 MuJoCo 仿真器**。北极熊的仓库在这里的角色，就像“算法插件库”。

## 一、目录：真正需要看的只有 5 个

```
rm_navigate_test/
├── rm_nav/          仿真、感知、规划执行与界面
├── config/            5 个参数文件（robot.json / point_lio.yaml / nav2.yaml / passages.json / rm27.rviz）
├── launch/            1 个文件，唯一的进程编排入口
├── scripts/           启动、构建、烤地图、验收
├── assets/            场地和龟步源资产；运行时在此生成场地图和先验
├── third_party/       固定版本的 Point-LIO、small_gicp 和 Livox 消息源码
├── build/ install/ log/   colcon 产物，可删，重跑 build_ros.sh 就回来
├── artifacts/runs/    验收产生的 CSV 和 log
├── tests/             2 个单元测试（gimbal / terrain）
└── .venv/             Python 虚拟环境
```

`gitignore` 排除旧版 `upstream/` 下载目录、编译产物、日志和生成的场地文件。`third_party/` 和 `assets/` 中的源资产随仓库分发。

## 二、`rm_nav/` 的主要模块

| 组 | 文件 | 用途 |
|---|---|---|
| 仿真 | `sim.py`、`geometry.py`、`gimbal.py` | 运动学、贴地姿态、关节力矩、逐点时间扫描和网格射线求交 |
| 仿真 | `scene.py`、`obstacle_robots.py` | 组合场地、龟步、障碍车和定位板；模拟障碍车移动与碰撞 |
| 地图 | `assets.py`、`terrain.py`、`passages.py` | 生成先验地图、检查通行性、按狗洞切分路径 |
| 桥接 | `bridge.py` | ROS 接口、定位融合、双雷达分工、过洞与回退状态机 |
| 算法 | `recovery.py`、`prior_alignment.py` | 盲重定位和 GICP 候选复核 |
| 算法 | `obstacles.py`、`mpc.py` | 右雷达检测和跟踪、障碍预测、轨迹控制与碰撞检查 |
| 界面 | `gui.py`、`viewer3d.py`、`cloud_view.py` | 二维地图和键盘控制、三维仿真、点云对照 |

一眼能看出的规律：**越靠下越“物”，越靠上越“人”**。`sim.py` 只管物理，`bridge.py` 只管接口，`gui.py` 只管画。

## 三、北极熊到底贡献了什么（这是“缝合”的真相）

最容易误解的地方：`launch/rm27.launch.py` **没有 include 北极熊的任何一个 launch 文件**。它自己重写了整套编排，北极熊的 `pb2025_nav_bringup` 那四层 launch 完全没用。

| 状态 | 包 | 说明 |
|---|---|---|
| 编译并运行 | `point_lio` | 唯一的里程计来源 |
| 编译并运行 | `small_gicp_relocalization` | 只输出候选 TF `map → gicp_candidate` |
| 编译，仅消息 | `livox_ros_driver2` | 仿真和 Point-LIO 共用两个消息类型 |
| 源码内嵌 | `koide3/small_gicp` | 编译重定位节点时由 CMake 构建 |
| 来自 apt | `nav2_planner` / `nav2_navfn_planner` | 这是 ROS 官方的，**不是**北极熊的 |
| 没编译没运行 | 其余 11 个 | `fake_vel_transform`、`terrain_analysis(_ext)`、`loam_interface`、`sensor_scan_generation`、`pb_nav2_plugins`、`pb_omni_pid_pursuit_controller`、`pb_teleop_twist_joy`、`pointcloud_to_laserscan`、`pb2025_nav_bringup`、`ign_sim_pointcloud_tool` |

所以真正“缝”进来的只有**两个节点 + 一个消息类型**。北极熊原来的三块核心被 Python 重写了：

- `terrain_analysis`（运行时点云转栅格）→ `terrain.py`（**离线烘焙一次**，启动只读 npz）
- `fake_vel_transform`（自旋解耦节点）→ `bridge.tick` 里一行 `planar(-drive_yaw)` 矩阵
- `pb_omni_pid_pursuit_controller` → `mpc.py`

这个替换是有意的：北极熊那套面向真车 + Gazebo，而这工程要的是“单文件可调试、结果可复现”。

## 四、`bridge.py` 到底桥了什么

它负责以下 ROS 接口：

| 方向 | 接口 |
|---|---|
| 仿真 → 算法 | `/livox/lidar`、`/livox/lidar_compensated`、`/livox/imu`、`/clock`、`/joint_states`、三条静态/动态 TF |
| 算法 → 桥 | `/aft_mapped_to_init`（里程计）、`/cloud_registered`（配准云）→ 转成 `/registered_scan` 喂 GICP |
| 桥 → 界面 | `/base_pose`、`/sim/ground_truth`、`/navigation_status`、`/global_path`、`/mpc_prediction`、`/localized_scan`、`/sim/lidar_visibility`、`/sim/obstacle_robots`、`/obstacles/tracks` |
| 界面 → 桥 | `/clicked_point`、`/goal_pose`、`/initialpose`、`/sim/teleport`、`/sim/hero1/cmd_vel`、`/sim/infantry3/cmd_vel` |
| 桥 → 规划/底盘 | Action `compute_path_to_pose`、`/planning_map`、`/cmd_vel` |

记住一句：**除了 point_lio / GICP / NavFn 这三个“别人写的算法”，所有话题的收发都在 bridge.py 里**。你调试任何链路问题，先 `grep` 这个文件。

## 五、一次 tick 的数据怎么走
图里那三个频率值得单独记：**主循环 200 Hz**（`DT=0.005`）、**扫描与导航决策 10 Hz**（每 20 个 tick）、**GICP 复核 0.39 s 一次**（约 2.5 Hz）。另外 `/clock` 和 `/cmd_vel` 是 50 Hz，`/joint_states` 和真值是 25 Hz，这些都可以在 `bridge.tick()` 里查到具体条件。


## 六、两个容易踩的认知坑

1. **定位源码在 `third_party/`。** 查里程计可从 `point_lio/src/laserMapping.cpp` 入手，查先验配准可看 `small_gicp_relocalization` 节点。
2. **改完怎么知道没改坏。** 除了 `tests/` 单元测试，端到端脚本覆盖上坡、绕行、波浪路、六个狗洞、盲重定位和动态避障。各脚本在隔离 ROS 域里运行，轨迹和日志在 `artifacts/runs/`。

补一句和你之前看的 `TMNT_sim` 的区别：那个是**传感器仿真器**（没云台 pitch、没装甲、没协议），这个 `rm_navigate_test` 是**导航闭环验证器**（有完整 Point-LIO + GICP + Nav2 + MPC，但没有自瞄所需的相机和装甲）。两者都出自同一套 MuJoCo 思路，但目标完全不同——别把它们当成一个东西。
