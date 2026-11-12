"""Assemble the report from completed experiments and preserved figures."""
from pathlib import Path
import json,csv,math,subprocess
root=Path(__file__).resolve().parents[1];ev=root.parent/'大作业资料/实施记录_履带版'
load=lambda p:json.loads((ev/p).read_text())
base=load('07_自主巡线/数据/巡线04/evaluation.json');integrated=load('09_集成与提交/数据/干净构建集成01/summary.json');vision=load('08_视觉闭环/数据/视觉开启04/summary.json');ablation=load('08_视觉闭环/数据/vision_ablation.json');sensor=load('05_场景与传感器/数据/正式配置01/sensor_validation.json')
parts=[]
def add(s):parts.append(s.strip()+'\n')
def fig(path,caption):
 if not (ev/path).exists():raise FileNotFoundError(path)
 add(f'![{caption}]({path})\n\n{caption}')
add('''# 履带式水陆两栖无人车仿真实施报告

基于 ROS 2 Jazzy 与 Gazebo Harmonic的两栖改装平台  
实施日期：2026-11-13  
学生姓名、学号、课程班级：提交前填写  
报告范围：模型来源与授权、建模、运动与水陆过渡、传感器、SLAM、相机巡线、视觉避障、数据留存及复现。

## 1. 任务理解与方案修订

根据课程任务，车辆需导入特殊车辆 mesh 并用 URDF/Xacro 参数化，搭建至少四处障碍的闭合环境，装配不少于六个摄像头、两个 RGB-D 和 128 线雷达，完成键盘控制、曲线、计算图、录包回放、slam_toolbox 建图以及自主巡线返回。选做部分要求锥桶识别结果进入代价地图并实际参与避障。

本项目按履带式水陆两栖方案实施，取消旧规划中的八轮约束。选用公开的 OzBot ATR 履带机器人外观，在此基础上增加密封浮体和双水平推进器。因此模型称为“两栖改装仿真平台”，不宣称原厂 OzBot 已具备两栖认证。旧八轮研究作为历史材料保留，未混入本次实现截图。

实施分为九个阶段：环境选型、Xacro、陆上运动、两栖可行性、场景传感器、建图记录、相机巡线、视觉闭环、集成提交。先做各部分物理与数据验证，再串联任务。阶段完成以实际数据为依据。

## 2. 最终验收概览

| 要求 | 实现与证据 |
|---|---|
| Jazzy / Harmonic 目标环境 | 独立 Ubuntu 24.04 容器，ROS 2 Jazzy，Gazebo Sim 8.15.0；硬件 OpenGL 已核验 |
| 特殊车辆 mesh 与参数化 | OzBot 车体、独立左右履带；0.75 / 1 / 1.25 三档模型展开与正定惯量检查 |
| 四处以上障碍闭合场景 | 半径 4 m 的圆形引导线、约 2 m 宽道路、四个实体障碍、外围墙；独立水池与岸坡 |
| 传感器 | 8 RGB、2 RGB-D、128 层 GPU 雷达、IMU；收到实际消息并核验 TF |
| 手动控制与保护 | teleop_twist_keyboard 指令实测；仲裁、0.4 s 超时、限速、急停和解除后等待新命令通过 |
| 陆上与水上运动 | 地面前后行驶/转向；静水浮力平衡、前进/转向；连续入水和倒车上岸 |
| 建图与记录 | slam_toolbox 实际地图、RViz、rosbag MCAP、独立域回放、rqt 与离线规范曲线 |
| 自主巡线返回 | 相机测量参与转向，正常巡线无人工接管；独立干净构建后再次完成 |
| 视觉避障 | 橙色分割 + RGB-D → 点云 → Nav2 代价地图 → 绕行 → 恢复巡线；完成开关对照 |

水陆转换在专门的岸坡实验中验证，闭合巡线与视觉绕行在陆上完成。本报告不把两者拼写成“水陆全路线自主导航”。
''')
add('''## 3. 环境与硬件渲染核验

主机是 Ubuntu 20.04，但已有 Ubuntu 24.04 / Jazzy 容器可用。因此没有升级主机，而是从原容器建立本地快照和独立开发容器 `amphibious-jazzy`。原容器保持原用途。

| 项目 | 实测值 |
|---|---|
| 容器系统 | Ubuntu 24.04.4 LTS |
| ROS / Gazebo | Jazzy / Sim 8.15.0（Harmonic 系列） |
| 渲染器 | Mesa Intel Iris Xe Graphics（ADL GT2） |
| 直接渲染 / 加速 | direct rendering: Yes；Accelerated: yes |
| OpenGL | 4.6；Mesa 25.2.8 |
| 代码 / 数据挂载 | `/work` / `/evidence` |
| 隔离设置 | ROS_DOMAIN_ID=47；GZ_PARTITION=amphibious_course；回放使用域 48 |

原始输出保存在 `01_环境与选型/日志/目标容器实测.txt`。传感器测试 25.00 s 墙钟时间对应约 24.94 s 仿真时间，该短时窗口接近实时。显卡统一内存输出不代表独立显存容量。

## 4. 模型和动力学检索

优先核查 Gazebo 官方履带示例与源码。Harmonic 已提供 `TrackedVehicle` 和 `TrackController`，因此无需从零复制 LAV2 的履带动力学。源码参考固定到 gz-sim8 提交 `fe0517474cc3c038229a06f3ca976c28884d3a81`，许可为 Apache-2.0。
''')
fig('01_环境与选型/截图/01_官方履带实现.png','图 1：公开官方履带实现页面的实际浏览器截图。相关源码及示例另存于本阶段“来源”目录。')
add('''外观采用 Gazebo Fuel 的 `CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1`，固定为版本 10。发布者页面为 OpenRobotics，模型描述署名包含 CSIRO-Data61 与 BIA5 OzBot ATR。该模型有车体 DAE 和履带 STL 分件，适合建立独立左右履带。

模型页面：https://app.gazebosim.org/OpenRobotics/fuel/models/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1  
模型接口：https://fuel.gazebosim.org/1.0/OpenRobotics/models/CSIRO_DATA61_OZBOT_ATR_SENSOR_CONFIG_1

手工拼接模型 ZIP 路径曾返回 404，随后使用 `gz fuel download -u <模型接口>` 成功下载。原件保存在源码 `third_party`，而非只留一个网页链接。
''')
fig('01_环境与选型/截图/02_OzBot模型来源.png','图 2：模型来源页留存，体现检索时选用的履带平台。')
fig('01_环境与选型/截图/03_CC_BY4授权.png','图 3：CC BY 4.0 许可页面。模型元数据确认其许可；来源、署名和修改记录写入 THIRD_PARTY.md。')
add('''### 4.1 可拆分性和转换

车体来源 `Titan_Visual.dae`（23,346 个三角面），履带来源 `Track_Assembly.STL`（6,860 个三角面）。原始履带采用毫米尺度且坐标方向与本模型不同；处理脚本旋转、居中并将包围盒归一化，之后由 Xacro 指定实际尺度。最终同一履带 mesh 在左右两侧复用。

几何转换和文件哈希保存于 `amphibious_ws/docs/mesh_processing.json`。新增密封浮体、推进器、传感器及碰撞体均在署名说明中列为课程修改。CC BY 4.0 要求保留署名和修改说明，提交压缩包包含这些内容。

### 4.2 LAV2 参考结论

只读查看主目录 `/home/zhangenyan/LAV2-1`，参考提交 `2a9b3deb90ac2d6f8a96fbb74925f4bf3055c6c9`。其 track.py 将主动轮角加速度积分为角速度，再计算接触滑移与牵引；预设法向载荷和零轮速分支需要在水陆平台中重新审查。水中浮力会卸载地面接触，不能照搬固定载荷，也不能把飞行推力当成水平水推力。本项目已经找到官方开源接触驱动，所以没有复制或修改 LAV2 源码与 mesh。

## 5. Xacro 模型、惯量和坐标系

车体坐标 X 向前、Y 向左、Z 向上。主要尺寸由 `vehicle.yaml` 配置，`scale` 同步改变几何尺寸和传感器位置；恒密度缩放使质量随 s³、惯量随 s⁵ 变化。

| 参数 | 标称值 |
|---|---:|
| 密封浮体长 × 宽 × 高 | 1.45 × 0.80 × 0.40 m |
| 单侧履带长 × 宽 × 高 | 1.60 × 0.18 × 0.40 m |
| 履带中心距 | 1.00 m |
| 车体 / 每侧履带质量 | 90 / 10 kg |
| 总质量 | 110 kg |
| 允许车体速度 / 横摆角速度 | 0.8 m/s / 0.7 rad/s |
| 履带转向效率配置 | 0.8 |

碰撞用箱体和圆柱近似，外观保留原 mesh。履带固定关节设置 preserveFixedJoint，使物理驱动仍能找到左右 link。箱体惯量按质量与三边长度计算，并对三种尺度展开后的每个惯量矩阵检查正定性。三档总质量分别为 46.40625、110 和 214.84375 kg。
''')
fig('02_Xacro建模/截图/01_Gazebo首次模型.png','图 4：首次在 Gazebo Harmonic 中加载并运行的履带两栖改装模型。')
fig('02_Xacro建模/截图/02_RViz同源模型.png','图 5：RViz 使用同一 Xacro 展开的 robot_description；模型与传感器 TF 可视化。')
add('''实际 TF 采用 `map → odom → base_link → 传感器 link → optical frame`。与初始规划相比，没有再增加 base_footprint；直接保留 base_link 的车体姿态，避免水上三维姿态与冗余 TF 发布冲突。相机 optical 坐标为 X 向右、Y 向下、Z 向前。

三种位姿来源必须区分：Gazebo `/ground_truth/odom` 用于评价；官方履带 `/odom` 是理想履带积分里程计；地图定位由 slam_toolbox 或 AMCL 发布 map→odom。评价真值不作为 SLAM 的输入。

## 6. 履带驱动、控制仲裁与保护

官方 TrackController 通过接触面的切向运动与摩擦约束产生牵引，TrackedVehicle 将车体速度分配给左右履带。近似关系为 `v_left = v − B·r/2`、`v_right = v + B·r/2`，转向效率另由插件处理。该方法不是逐节链板啮合模型，也不直接改写车体位姿。

输入话题为 `/cmd_vel/manual`、`/cmd_vel/navigation`、`/cmd_vel/line`。仲裁顺序为急停、人工、导航、巡线；每个输入有 0.4 s 仿真时间超时。急停锁存后忽略运动输入，解除时清空旧命令。输出统一为 Twist。

`control_validation.json` 中 8 项检查均通过：巡线输入、导航优先、人工优先、超时归零、急停拒绝输入、解除后不恢复旧命令、速度限幅、最终超时。首次验证脚本未等待仿真时钟导致首项没有消息，已修正测试前置条件并保留失败记录。

键盘使用原 `teleop_twist_keyboard`，重映射到人工输入。实际运行 i、k、j、k 按键流程，订阅日志保留了停车与 0.3 rad/s 转向指令。首次前进消息早于订阅建立，不能将日志写成完整捕获所有按键。

### 6.1 陆上运动结果

首次完整运动序列包括静止、前进、停车、倒车、原地左转、曲线行驶和最终停车。前进 5 s、命令 0.5 m/s，真实位移约 2.386 m；停车阶段继续前进约 0.104 m 后收敛。倒车 3 s、命令 −0.3 m/s，位移约 −0.852 m。原地左转末端真实横摆角速度约 0.344 rad/s；曲线命令 0.35 m/s、0.25 rad/s，末端真实值约 0.341 m/s、0.244 rad/s。差异来自加速、接触和滑移转向近似。
''')
fig('03_陆上运动/截图/运动01_final_stop.png','图 6：陆上运动序列结束时的实际仿真窗口。该图只证明结束状态，动态结果以 CSV 为准。')
fig('03_陆上运动/数据/运动验证01/motion_curves.png','图 7：陆上试验的六组真实状态曲线。横轴为仿真经过时间，位姿为世界坐标，速度为车体系，无滤波。')
fig('03_陆上运动/数据/运动验证01/trajectory.png','图 8：陆上前进、倒车及曲线转向的 X–Y 轨迹。')
add('''## 7. 水动力近似和静水试验

水域范围 X=8…18 m、Y=−4…4 m，水面 Z=0.35 m，池底 Z=0。水面只是视觉，不能作为实体地板支撑车辆。

密封浮体被分成 10×6×6 个体积单元，按水面与单元高度的关系估计部分浸没体积。在每个单元的局部作用点施加 `F = ρgV_sub`，保留横滚、俯仰的恢复力矩；加入垂向阻尼、车体系纵横向线性及二次阻力、角速度阻尼。左右推进器根据速度误差产生水平推力，每侧饱和为 ±100 N，并由推进器浸没程度调制。

这是一种适用于本课程小倾角与低速运动的体积分片近似，不是 CFD；阻力和控制增益未作实物标定。尺寸、水域、密度、推进器间距/高度可配置，阻尼和推进增益在 C++ 中明确给定。

静水试验首先单独设置初始水中位置，再等待稳定；初始化不计入自主入水。稳定时基座高度约 0.185 m、浮体浸没比例约 0.237，浮力约 1079.1 N，等于 110×9.81 N。此时履带底部高于池底，因而漂浮不是池底接触造成的假象。

前进命令 0.4 m/s 持续 5 s，实际向前约 1.288 m，末端约 0.337 m/s。切断推力 6 s 后仍继续滑行约 1.475 m，速度降到约 0.176 m/s。水中零命令表示断推，不表示瞬时锁住速度。转向命令 0.3 rad/s 持续 4 s，真实转角约 0.581 rad；后续仍有角动量衰减。
''')
for phase,label in [('float_settle','静水稳定漂浮'),('water_forward','水上推进'),('water_turn','差动水推转向')]:fig(f'04_两栖可行性/截图/静水运动01_{phase}.png',f'图：{label}阶段的实际 Gazebo 窗口，时间记录见该实验“截图时间.json”。')
fig('04_两栖可行性/数据/静水运动01/water_transition.png','图 9：静水浮力、浸没比例、高度和纵向速度。虚线为整车重力。')
add('''## 8. 连续入水与倒车上岸

岸台和坡道位于水池南侧，与陆上闭合跑道分离，避免岸台侵入引导线。实验从 (13, −5.6, 0.65) m 出生，车头朝 +Y；落地稳定后，基座高度约 0.60 m。

按固定速度序列前进 18 s：沿坡道降低高度，进入有限水域，浮力接替地面支撑，最终达到 Y≈0.963 m、Z≈0.185 m。断推滑行 6 s 后到 Y≈2.459 m。随后以 −0.4 m/s 命令倒车 26 s，连续返回岸坡，最后 Y≈−6.442 m、Z≈0.565 m，浸没比例与浮力均降回零。

这一试验验证了连续物理过渡和倒车上岸；没有将它描述成水中掉头后正向上岸，也没有使用位姿服务替代上岸过程。
''')
for phase,label in [('shore_settle','岸台初始状态'),('enter_water','沿坡道驶入水中'),('float_coast','离开坡道后的漂浮滑行'),('reverse_to_shore','反向推进返回岸坡'),('shore_stop','倒车上岸后的停止状态')]:fig(f'04_两栖可行性/截图/岸坡过渡01_{phase}.png',f'图：{label}。截图在阶段切换后约 0.8 s 捕获，不代表该阶段的末端状态。')
fig('04_两栖可行性/数据/岸坡过渡01/water_transition.png','图 10：连续入水和上岸过程的浮力卸载/接管曲线，数据与截图来自同一次实验。')
add('''## 9. 闭合场景与传感器验收

跑道采用半径 4 m 的圆形黄色引导线，以连续曲率减少直角转弯处的识线歧义。道路约宽 2 m。中心有四个不同尺寸的实体障碍，外围有碰撞墙；选做实验在引导线上加入半径 0.23 m、高 0.70 m 的锥桶。锥桶视觉为锥形 mesh，碰撞为包围圆柱，接触判定偏保守。

8 路普通 RGB 按 45° 方位间隔环绕布置；前后各一台 RGB-D，另有顶部 GPU 雷达与 IMU。正式相机输出 320×240、目标 5 Hz；雷达每圈 360 个水平采样、128 个垂直层，目标 5 Hz；IMU 50 Hz。调试配置只降低图像和水平采样，不把低层数雷达充当 128 线。

实际核验收到 24 个图像/内参/深度/点云/IMU 话题，未缺失，所有消息 frame 均可变换到 base_link。相机接收约 5 Hz，IMU 50 Hz；本次短时雷达接收约 4.35 Hz，低于目标 5 Hz，因此报告不将配置频率写成保证吞吐。点云实际为 360×128=46,080 个点，ring 字段出现 0…127 共 128 个不同值。无命中射线可为非有限值，不代表少了一层。
''')
fig('05_场景与传感器/数据/正式配置01/rgb_coverage.png','图 11：8 路原始 RGB 首帧拼图。它是传感器数据排版，不是仿真界面截图；每格标明方位。')
fig('05_场景与传感器/数据/正式配置01/depth_ranges.png','图 12：前后 RGB-D 实际深度数组，可视化色条以米为单位，非有限背景留空。')
fig('05_场景与传感器/数据/正式配置01/lidar_128.png','图 13：实际点云按 ring 着色，绘图仅每 8 点显示一个，原始二进制完整保存。')
add('''## 10. SLAM、地图和 TF

128 层点云在 base_link 坐标系筛选 0.15…1.6 m 高度，转换为二维 LaserScan，输入 slam_toolbox；SLAM 使用理想履带里程计与扫描匹配建立地图。为剔除车体自身回波，扫描最小半径设为 1.05 m。完整 128 层点云仍保留，近距离障碍由 RGB-D 参与补充。

最初仅成功保存地图并不足以证明可导航：第一次 Nav2 规划失败时，检查代价地图发现少量车体自身回波留在静态地图上，被膨胀成较大伪障碍。修正半径过滤后重新跑完一圈，保存 `course_map_clean.pgm` 与 YAML，并将最终地图随源码打包。

建图节点是 lifecycle 节点。启动文件加入生命周期管理器自动 configure/activate；巡线必须等 map→base_link 可查询后才启动。正式视觉实验加载保存地图，用 AMCL 定位，此时不会继续把新锥桶写进静态 SLAM 地图。
''')
fig('06_记录与建图/截图/03_过滤车身后的地图.png','图 14：去除车身回波后，RViz 显示的实际地图、车体、扫描与巡线轨迹。')
fig('06_记录与建图/截图/12_rqt_graph实测连接.png','图 15：最终集成运行的真实 rqt_graph 计算图。节点关系在 DDS 发现后刷新。')
add('''## 11. 录包、回放与曲线来源

使用 `ros2 bag record` 记录 /clock、TF、里程计、真值、命令、扫描、地图、轨迹和前相机图像，存储为 MCAP。每次实验采用新目录，结束时发送 SIGINT 写完元数据。首次正式包含 75,694 条消息、约 142.4 MiB；最终清洁地图版本另存为“巡线建图04”，以其 metadata.yaml 和 bag info 为准。

回放使用 ROS_DOMAIN_ID=48，仅回放观察话题，不把 cmd_vel 送回正在运行的车辆。15 s 核验窗口收到 746 条真值消息，消息时间戳从 1.02 s 递增至 15.92 s，位姿也随之变化，说明回放并非只读到了包信息。

rqt_plot 使用真实 ROS 回放话题绘图。启动时话题尚未被 DDS 发现会造成初始订阅失败，因此辅助启动脚本在发现后重试订阅，并对齐仿真时间。规范离线图另由 CSV 生成，物理量分轴标注单位；不把离线图冒充 rqt 截图。
''')
fig('06_记录与建图/截图/10_rqt_plot规范曲线.png','图 16：原 rqt_plot 插件显示回放状态曲线，横轴为仿真经过时间；x/y 单位 m，u/v 单位 m/s，r 单位 rad/s。')
add(f'''## 12. 相机巡线与返回判定

前向 RGB 图像按黄色 HSV 范围分割引导线，结合相机内参、已知安装高度与俯角，将像素投影到平地。选取前方约 1.7 m 的目标点，按纯追踪曲率 `κ = 2y/(x²+y²)` 计算转向，线速度设为 0.45 m/s。识线不足或图像超时即停止；巡线控制不读取 Gazebo 真值。当前投影安装参数对应标称尺寸，改变 scale 后还应同步校准巡线投影，模型缩放通过不等于控制器已完成所有尺度验证。

任务以定位 TF 的初始位置和朝向为参考，累计行程超过 20 m 后，位置距离小于 0.30 m、朝向差小于 15° 判定返回，然后停车。触发阈值与停车后的真值误差分别记录。

清洁地图版本“巡线04”在正常巡线期间无人工接管、无丢线。真实径向误差 RMSE 为 {base['radial_error_rmse_m']:.4f} m，最大绝对误差 {base['radial_error_max_abs_m']:.4f} m，停车后距初始点 {base['truth_return_distance_m']:.4f} m。统计只取 tracking 状态，不使用长时间停车数据稀释误差。

独立 build_clean / install_clean 构建 5 个包后，统一 launch 再次运行成功：约 {integrated['elapsed_sim_seconds']:.2f} s 完成，定位触发返回距离 {integrated['map_return_distance_m']:.3f} m、朝向差 {math.degrees(integrated['map_return_yaw_rad']):.2f}°、丢线帧数 {integrated['lost_frames']}。这验证了整合入口而非仅测试分散脚本。
''')
fig('07_自主巡线/截图/01_巡线04返回后.png','图 17：清洁地图版本完成巡线返回后的 Gazebo 窗口。')
fig('07_自主巡线/数据/巡线04/motion_curves.png','图 18：巡线真实 x(t)、y(t)、纵横向速度、横摆角速度和高度。停车后只显示两秒收敛段。')
fig('07_自主巡线/数据/巡线04/trajectory.png','图 19：巡线 X–Y 真值轨迹及起终点。')
fig('07_自主巡线/数据/巡线04/tracking_error.png','图 20：相对半径 4 m 引导线的径向误差，正值表示外侧，负值表示内侧。')
add('''## 13. 锥桶视觉—代价地图—导航闭环

前 RGB-D 彩色图像对橙色进行 HSV 分割、连通域筛选，再读取同位置深度，保留有限且合理的深度样本。利用内参恢复 optical 坐标三维表面点，发布 `/vision/cone_points`。没有用 Gazebo 锥桶真值位置代替视觉检测。

Nav2 的全局与局部代价地图均启用静态地图、视觉 obstacle layer 与 inflation layer。动态障碍输入只使用视觉点云，不加入即时雷达扫描；雷达仍供 AMCL 定位。静态地图在无锥桶时建立，因此锥桶代价标记可归因于视觉。

任务节点将实测锥桶位置变换到 map，确认对应代价格达到 99 以上，并等待巡线记录起点后，才发送 NavigateToPose。目标 (3.68, 2.44, 1.17 rad) 是本跑道配置的局部绕行重入点，允许航点组织绕行，但整圈常规驾驶仍由相机巡线完成。Navfn 规划、Regulated Pure Pursuit 跟踪路径，导航命令在仲裁器中优先于巡线。

绕行到达目标后解除巡线 hold，重新识线并返回起点。通过状态与地图值联合记录，验证的不只是锥桶边框，而是感知改变了控制过程。
''')
fig('08_视觉闭环/数据/视觉开启04/detection_00000.20.png','图 21：真实 RGB-D 图像上的颜色检测框和深度标注，截图时间取自消息时间戳。')
fig('08_视觉闭环/截图/01_视觉代价地图与绕行.png','图 22：成功调试实验的 RViz 代价地图和绕行轨迹。该图来自“视觉开启02”，最终数值以“开启04”为准。')
add(f'''### 13.1 最终开启试验

“视觉开启04”中代价格为 100 后发送目标，Nav2 action 返回状态 4（成功），车辆恢复巡线并完成返回。总任务约 {vision['elapsed_sim_seconds']:.2f} s，停车后真值距起点约 {ablation['视觉开启04']['return_distance_m']:.3f} m。按包围车辆的 1.60×1.18 m 保守矩形与半径 0.23 m 锥桶计算，最小几何间隙约 {ablation['视觉开启04']['minimum_conservative_footprint_clearance_m']:.3f} m；该值是几何评价，不是假称力传感器测得的间隙。

绕行期间相机可能看不到引导线，丢线计数包含这些受控接管帧，不能把它解释为无人接管整圈的正常循迹丢线次数。首次复测曾因导航先转动车体、后记录起点而错过返回朝向判定，已增加 `/line/ready` 启动握手，再次通过。

### 13.2 视觉关闭对照

保持同一场景、初始位姿、保存地图、速度和 Nav2 参数，只关闭视觉点云发布与绕行触发。颜色检测仍保留日志。车辆前进约 {ablation['视觉关闭01']['travel_m']:.3f} m 后，锥桶遮挡引导线，进入 line_lost 并停车；没有发送导航目标，也没有完成任务。此处结果是“丢线停止”，不编造为碰撞。

接触监测最初桥接了未实际发布的短话题，检查发布者后改为 Gazebo 生成的完整 contact 话题。在独立阳性校验中，检测到 orange_cone::link::collision 与 amphibious 的 hull 碰撞，并触发急停。阳性校验发生在对照试验结束后，不计入对照轨迹。最终开启试验没有收到车辆—锥桶接触事件，结合正间隙与该阳性校验进行判断。
''')
fig('08_视觉闭环/截图/02_关闭视觉后丢线停车.png','图 23：视觉障碍输入关闭后，车辆在锥桶前因丢线停止的实际仿真窗口。')
fig('08_视觉闭环/数据/vision_ablation.png','图 24：同场景视觉开启/关闭的真实轨迹对照，灰虚线为引导线，橙色为锥桶碰撞半径。')
add('''## 14. 常见问题及修正记录

| 问题 | 依据 | 修正与验证 |
|---|---|---|
| 只查主机而遗漏可用容器 | 主机 20.04，已有容器 24.04 | 独立容器运行目标软件并检查硬件 GL |
| 普通相机话题与桥接不一致 | 话题名存在但没有实际图像 | 修正图像/内参路径，逐路接收测试 |
| lifecycle 未激活 | SLAM 节点在 unconfigured | 加管理器，巡线等待 map TF |
| 旧控制进程继续发布零速度 | ros2 run 外层退出而子进程尚存 | 停止脚本直接结束实际节点，统一启动入口 |
| SLAM 地图自身回波 | 导航膨胀后出现伪障碍 | 排除车体半径内扫描，重建并实际导航 |
| 起点记录晚于导航转向 | 返回位置附近但朝向判据不满足 | 记录起点后发布 ready，导航等待握手 |
| rqt 初始空图 | DDS 发现尚未完成 | 原插件延迟重试订阅/刷新，不伪造界面 |
| 接触话题空数据 | 短话题没有发布者 | 使用实际完整话题，做独立阳性校验 |

失败实验和空界面截图保留在过程目录，未作为通过证据。报告正文选择能够支持结论的图，材料索引保留原始文件与哈希。

## 15. 代码结构与复现

共 5 个 ROS 包：description 管模型；gazebo 管水动力、桥接和仿真；control 管仲裁；perception 管巡线、检测及任务；navigation 管 SLAM/Nav2/RViz 和统一启动。评价脚本放 tools，避免为简单处理再建立无必要的节点包。

```bash
cd amphibious_ws
./tools/start_container.sh
./tools/in_container.sh colcon build --symlink-install --parallel-workers 2
./tools/run_course.sh baseline
# 结束一次后再选另一个模式
./tools/stop_simulation.sh
./tools/run_course.sh vision
# 对照
./tools/stop_simulation.sh
./tools/run_course.sh vision_off
```

默认输出目录带时间戳；若指定已存在 telemetry.csv 的目录，统一 launch 拒绝覆盖。源码包内含车体/履带 mesh、原件署名和最终地图。Dockerfile 提供重新建环境的步骤，但本次实测环境来自本机 Jazzy 容器快照，未声称重新下载镜像后完整复测。当前环境独立 build_clean / install_clean 构建和实际集成运行已通过。

水陆过渡复现：生成无传感器岸坡场景 `--name shore_test --pose 13 -5.6 .65 0 0 1.57079632679`，启动 simulation.launch.py，再运行 run_motion_trial.py 的 `--shore` 序列。静水试验可使用独立水中初始位姿，不能将初始化当作行驶结果。

## 16. 常用 ROS 2 指令

以下命令在已 source 的容器终端中执行；完整说明另见源码 `docs/常用ROS2指令.md`。

```bash
ros2 node list
ros2 topic list -t
ros2 topic info /rgb_0/image --verbose
ros2 topic hz /rgb_0/image
ros2 topic echo /lidar/points --once --field height
ros2 run tf2_ros tf2_echo base_link depth_front_optical
ros2 lifecycle get /slam_toolbox
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel/manual
ros2 service call /control/emergency_stop std_srvs/srv/SetBool '{data: true}'
ros2 bag record -o /evidence/new_bag /clock /tf /tf_static /odom /ground_truth/odom /cmd_vel /scan /map
ros2 bag info /evidence/new_bag
ROS_DOMAIN_ID=48 ros2 bag play /evidence/new_bag --topics /clock /ground_truth/odom /map
ros2 run nav2_map_server map_saver_cli -f /evidence/new_map --ros-args -p use_sim_time:=true
rviz2 -d /work/src/amphibious_navigation/config/course.rviz --ros-args -p use_sim_time:=true
ros2 run rqt_graph rqt_graph
```

话题存在、节点启动、地图文件生成都只是中间检查，还需收到消息、检查坐标、驱动车辆和观察数据。录包命令使用新目录；回放命令避免把旧速度发回实时仿真。

## 17. 曲线分析与工程复盘

陆上速度能跟随设定，但启动、停车和转向存在接触动力学过渡；因此位移不等于命令速度乘持续时间。圆形巡线中 x/y 呈周期变化，纵向速度在约 0.45 m/s 附近，横摆角速度约 0.11 rad/s，与 v/R 的数量级一致。横向速度较小符合本次平地低速设置，不能外推为任意地形都没有侧滑。

水上浮力与重力接近平衡，同时车辆底部离开池底，才支持“漂浮”判断。推进停止后速度缓慢衰减，说明水上安全停车距离应单独设计。入水曲线显示浮力逐步承担载荷；上岸时浮力归零，车辆重新由接触驱动支撑。

视觉对照说明，给图像画框并不足以完成避障。需要通过深度、TF、地图更新、规划和控制逐段验证。关闭视觉后丢线停车是有效的失败模式，它说明现有基础巡线具有停止保护，但缺少绕障能力；开启视觉后能够恢复任务，才体现新增模块的作用。

本次最直接的工程经验是区分“设置值”和“实测值”、“有话题”和“有数据”、“有地图”和“可导航”。把原始数据、失败日志、来源许可和代码版本一并保存，使问题能够回溯，也减少最后写报告时凭记忆补细节的情况。

个人心得应由提交者结合实际参与补充：哪些参数亲自调整、哪些现象最难解释、如何分配时间、还希望怎样改进。这里保留工程复盘，不代写未发生的个人经历。

## 18. 适用范围与后续改进

水动力与履带采用工程近似，未做实车标定；水中急停是断推，不是瞬时停车。巡线假定平坦黄色引导线和固定安装参数，缩放车辆后要重新标定投影；颜色检测尚未验证复杂光照和多种材质。视觉绕行使用本跑道重入点，动态移动障碍的清除、任意路线重入和水上自主定位不在本次已验收范围。

可进一步扩展：从 TF 自动读取巡线相机外参、对水阻系数做辨识、正向掉头上岸、多圈与多随机种子统计、动态障碍清除、跨水域任务规划。本报告的通过结论限于已记录的场景和参数。

## 19. 提交材料索引

- 本报告的 Markdown、HTML 与 PDF：可编辑文字、真实截图和图表。
- `进度.md`：九阶段验收状态；`材料索引.json`：相对路径、字节数和 SHA-256。
- 分阶段目录：原始来源、日志、图片、CSV/JSON、地图与 MCAP。
- 源码压缩包：5 个 ROS 包、工具脚本、模型、许可说明、保存地图与复现文档。
- 代表性验证：control_validation.json、sensor_validation.json、ring_validation.json、巡线04、视觉开启04、视觉关闭01、干净构建集成01。

提交前需要填写个人信息，并按课程实际参与情况补充个人心得。技术数据与截图不需要扩写虚构内容来增加页数。
''')
(ev/'履带式水陆两栖无人车_实施报告.md').write_text('\n'.join(parts))
print('sections',len(parts),'report_chars',sum(map(len,parts)))
