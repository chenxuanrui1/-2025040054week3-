# Week 3 实验报告｜ROS 服务、坐标变换与四轮车运动回放

**姓名** 陈炫睿　　**学号** 2025040054　　**组别** Team 3

## 一、实验目的与环境

本次实验从一次整数求和请求开始，依次验证 ROS 节点间的请求与响应、车体和传感器之间的坐标变换，以及车辆运动数据的记录与回放。实验中需要区分三个量：键盘发出的速度指令、里程计记录的运动状态，以及 RViz 在指定参考系下显示的位姿。

| 项目 | 实验环境与文件 |
|---|---|
| 系统与开发工具 | Ubuntu、ROS 1 Noetic、Python 3、Catkin、VS Code |
| 服务功能包 | `beginner_tutorials`，工作空间为 `~/catkin_ws` |
| 仿真工程 | `~/week3_sim`，包含 `launch/`、`src/`、`urdf/`、`worlds/` |
| 运行与检查工具 | Turtlesim、TF、RViz、Gazebo Classic、rosbag |
| 实验记录 | `images/1.png` 至 `images/6.png`，录包文件为 `car_run.bag` |

以下命令按实验阶段列出。持续运行的节点分别占用独立终端。每个新终端先加载 ROS 和工作空间环境，整个实验保留一个独立的 ROS Master。

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
# 只在一个独立终端中启动
roscore
```

## 二、任务一｜用 Python 实现整数求和服务

### 2.1 服务接口与节点分工

在 `beginner_tutorials` 中定义 `AddTwoInts.srv`。分隔线上方是客户端发送的两个整数，下方是服务端返回的和。

```text
int64 a
int64 b
---
int64 sum
```

服务类型 `beginner_tutorials/AddTwoInts` 规定请求和响应的数据格式。服务名 `/add_two_ints` 用于定位提供计算功能的节点。服务端接收请求后执行加法并返回响应，随后继续等待下一次调用。客户端从命令行读取两个整数，等待服务就绪，再发送请求并打印返回值。

### 2.2 编译与运行

在 `package.xml` 中声明生成服务接口所需的 `message_generation` 和运行时依赖 `message_runtime`。在 `CMakeLists.txt` 中注册服务文件并调用 `generate_messages()`。编译完成后重新加载环境，使 Python 能导入生成的服务类型。

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
rossrv show beginner_tutorials/AddTwoInts

# 服务端
rosrun beginner_tutorials add_two_ints_server.py

# 在另一个已加载环境的终端运行客户端
rosrun beginner_tutorials add_two_ints_client.py 10 20
```

### 2.3 结果核对

| 客户端输入 | 服务端收到的运算 | 预期结果 | 客户端实际输出 |
|---|---|---:|---|
| 10、20 | 10 + 20 | 30 | 收到结果：30 |

图 1 中，服务端日志记录了两个操作数，客户端窗口显示返回值 30。两端的记录对应同一次调用，说明请求已经到达服务端，计算结果也已返回客户端。

![图 1　Catkin 编译、ROS Master、求和服务端与客户端](images/1.png)

## 三、任务二｜从小乌龟位姿建立 TF 树

### 3.1 动态坐标变换

停止求和服务，保留 ROS Master。Turtlesim 阶段使用系统时间。启动一个小乌龟实例，在位姿发布节点取得第一帧数据后再通过键盘控制运动。

```bash
rosparam set /use_sim_time false
rosrun turtlesim turtlesim_node
rosrun beginner_tutorials pose_to_tf.py
rosrun turtlesim turtle_teleop_key
```

位姿节点订阅 `/turtle1/pose`，将第一帧的平面位置记为 $(x_0,y_0)$，以当前 ROS 时间作为时间戳。车体相对 `odom` 的平移为 $(x-x_0,y-y_0,0)$。偏航角沿用小乌龟当前的 $\theta$，四元数按 $(x,y,z,w)$ 排列为

$$
q=(0,0,\sin(\theta/2),\cos(\theta/2)).
$$

因此，小乌龟即使出生在画布中央，车体初始平移也为零。原地转向主要改变四元数，直行主要改变平移量。

![图 2　Turtlesim、TF 终端输出与坐标树中的 odom 到 base_link 分支](images/2.png)

### 3.2 传感器安装关系

图 2 的坐标树中可辨认出 `odom → base_link`。完整传感器分支的核对依据如下。平移单位为米，旋转按滚转、俯仰、偏航排列。

| 父坐标系 | 子坐标系 | 平移 | 方向及含义 |
|---|---|---|---|
| odom | base_link | 随小乌龟运动更新 | 绕 Z 轴旋转 |
| base_link | laser | 由雷达安装位置决定 | 相对车体固定 |
| base_link | imu_link | 由 IMU 安装位置决定 | 相对车体固定 |
| base_link | camera_link | (0.20, 0, 0.30) | 与车体同向，按任务书设置 |
| camera_link | camera_optical_frame | (0, 0, 0) | 按 REP 103 旋转 (-90°, 0°, -90°) |

车体坐标系的 X 轴向前、Y 轴向左、Z 轴向上。光学坐标系的 X 轴向右、Y 轴向下、Z 轴向前。安装坐标系与光学坐标系共用原点，二者之间只有旋转。图 2 未完整展示雷达和 IMU 的安装参数，表中不将其写成实测值。

### 3.3 运动前后如何核对

分别在运动前和停车后查询车体及相机相对 `odom` 的位姿，再检查每个传感器与直接父坐标系之间的变换。每次查询后用 Ctrl+C 退出。

```bash
rosrun tf tf_echo odom base_link
rosrun tf tf_echo odom camera_optical_frame
rosrun tf tf_echo base_link laser
rosrun tf tf_echo base_link imu_link
rosrun tf tf_echo base_link camera_link
rosrun tf tf_echo camera_link camera_optical_frame
cd ~/week3_sim
rosrun tf2_tools view_frames.py
```

从里程计坐标系到相机的路径是 **odom → base_link → camera_link → camera_optical_frame**。设车体平面位置为 $(X,Y)$，按相机安装参数推算，光学原点的位置为

$$
(X+0.20\cos\theta,\;Y+0.20\sin\theta,\;0.30).
$$

例如，车体在原点左转 90° 时，相机原点由 (0.20, 0, 0.30) 移至 (0, 0.20, 0.30)。这是由安装偏移推导出的例子。相机相对车体的位置始终不变。生成 `frames.pdf` 后，还需检查各分支是否连通，以及每个子坐标系是否只有一个父节点。

## 四、任务三｜用 RViz 对比观察参考系

保持 TF 节点运行，执行 `rosrun rviz rviz`。在 Displays 中添加 TF 和 Axes，将 Axes 的 Reference Frame 指向 `camera_link`。为排除显示项变化的影响，两次观察只切换 Global Options 中的 Fixed Frame。

![图 3　小乌龟的折线路径、终端调试信息与 RViz 网格](images/3.png)

图 3 左下角可见小乌龟留下的折线，说明运动过程中发生了转向。RViz 窗口显示了网格。要判断相机与车体的相对位置，还需要结合下面两种参考系下的坐标轴显示。

| Fixed Frame | 固定的观察基准 | 预期可观察到的变化 |
|---|---|---|
| `odom` | 里程计原点 | 车体随运动改变位置和方向，相机跟随车体运动 |
| `base_link` | 车体原点 | 车体固定，相机保持在前方 0.20 米、上方 0.30 米，odom 相对车体移动 |

Fixed Frame 决定 RViz 用哪个坐标系表达整个场景。Axes 的 Reference Frame 决定要绘制哪一组轴。仅改变 Fixed Frame 不会改变传感器的安装参数。若只能看到网格，可先运行 `rosrun tf tf_echo base_link camera_link`，确认 TF 链连通后再调整视角和坐标轴大小。

## 五、任务四｜Gazebo 四轮车仿真与 rosbag 回放

### 5.1 场景与车模

结束 Turtlesim、键盘节点和前一阶段的 TF 发布节点，保留 ROS Master，避免多个节点同时发布 `odom → base_link`。在 Gazebo 空世界中准备场景，世界文件放入 `worlds/`，车模放入 `urdf/`，启动配置放入 `launch/`。

四轮车由底盘、左右各两个车轮和四个车轮关节组成。车体外观决定画面中的形状，碰撞几何决定接触边界，质量与惯性影响车辆加速和转向时的响应。四轮驱动插件接收速度指令，并输出里程计和车体坐标变换。

图 4 记录了 Gazebo 场景中的车模及终端输出。复现时可先列出工程中的实际文件，确认世界、模型和启动配置的名称。

```bash
cd ~/week3_sim
find worlds urdf launch -type f
rostopic info /cmd_vel
rostopic echo -n 1 /odom
rostopic echo -n 2 /clock
```

![图 4　Gazebo 场景中的小车与运行终端](images/4.png)

### 5.2 键盘控制与录包

启动 `rosrun teleop_twist_keyboard teleop_twist_keyboard.py` 后，图 5 的控制终端显示速度设置为 0.5 米/秒，转向设置为 1.0 弧度/秒。它们是键盘节点发送指令时使用的参数。实际车速需要读取里程计并与指令对照。

| 操作 | 按键 | 核对方法 |
|---|---|---|
| 前进、后退 | `i`、`,` | 查看线速度的正负及车体位置变化 |
| 左转、右转 | `j`、`l` | 查看角速度方向和车头朝向 |
| 停车 | `k` | 检查速度指令归零后车体位置是否稳定 |

录制时先启动 rosbag，再执行直行、转向和停车。待车辆停稳后在录制终端按 Ctrl+C，使文件正常写入。工程中的录包文件为 [car_run.bag](car_run.bag)。以下给出同类录制与检查命令，已有录包可直接执行最后一行。

```bash
cd ~/week3_sim
rosbag record -O car_run_new.bag /cmd_vel /odom /tf /tf_static
# 结束录制后，检查工程中保存的原始录包
rosbag info car_run.bag
```

![图 5　键盘速度设置、rosbag 播放进度与 Gazebo 窗口](images/5.png)

图 5 右侧终端显示 `[RUNNING]`、`Bag Time` 和 `Duration`，反映的是播放进度。录包内各话题的消息数量、总时长及频率应由 `rosbag info` 核对。

| 话题 | 数据类型 | 用途 |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | 记录发给驱动插件的线速度和角速度 |
| `/odom` | nav_msgs/Odometry | 记录车辆位姿和速度，供 RViz 保留历史位置 |
| `/tf` | tf2_msgs/TFMessage | 记录车体等坐标系随时间变化的关系 |
| `/tf_static` | tf2_msgs/TFMessage | 记录固定安装关系，车模发布静态变换时才有相应消息 |

### 5.3 独立回放与时钟来源

为了区分实时仿真数据和历史数据，独立回放时应先停止 Gazebo、键盘控制和实时位姿发布进程。保留 ROS Master，启用仿真时间，启动 RViz 后再播放原始录包。

```bash
# 终端 A
rosnode list
rosparam set /use_sim_time true
rosrun rviz rviz

# 终端 B
cd ~/week3_sim
rosbag play --clock car_run.bag
```

实时仿真时，Gazebo 通过 `/clock` 提供时间。关闭 Gazebo 后，`rosbag play --clock` 按录制时间线发布时钟，使 RViz 能根据消息时间戳读取对应的位姿。回放不需要重新计算轮胎与地面的接触过程。

![图 6　RViz 的 Odometry 显示与协方差可视化](images/6.png)

图 6 中 Fixed Frame 为 `odom`，Odometry 订阅 `/odom`，状态为 OK。显示形状为 Arrow，Keep 为 100，位置和角度容差均为 0.1。Keep 限制保留的历史位姿数量，容差影响相邻位姿的显示密度。

**图中的黄色椭圆不能直接解释为小车绕行的路线。** Covariance 处于勾选状态，黄色区域包含位姿不确定性的可视化。要看清路径，可以取消勾选 Covariance，保留 Odometry 箭头并启用 TF，重新播放录包。根据连续箭头的位置判断行驶路线，根据箭头朝向判断转向。

## 六、结果与讨论

| 实验环节 | 已有记录支持的结论 | 进一步核对方法 |
|---|---|---|
| 服务调用 | 输入 10 和 20，客户端收到 30 | 对照服务端日志与客户端返回值 |
| TF 与 Turtlesim | 坐标树可见车体分支，小乌龟留下转向轨迹 | 对照完整 TF 树和四组静态变换读数 |
| RViz 参考系 | 已打开 RViz，并显示网格 | 分别保留 odom 与 base_link 下能辨认车体和相机的画面 |
| 运动回放 | 可见 rosbag 播放进度，RViz 的 Odometry 状态正常 | 核对录包话题，隐藏协方差后检查历史位姿 |

本次实验中，求和服务可以直接用输入和返回值验证。车辆运动则需要把指令、反馈和参考系放在一起分析。键盘上的速度设置只能说明发出的目标速度，判断小车如何移动还要查看里程计。类似地，RViz 中一片连续的颜色可能来自协方差显示。区分这些数据的含义后，才能根据历史位姿判断车辆实际经过的位置。
