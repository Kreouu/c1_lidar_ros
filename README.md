# 泰山派 RK3566：C1 雷达里程计、SLAM 修正与 UART3 输出复现指南

本文档说明如何在一块同型号的立创·泰山派 RK3566 上，从旧系统环境开始，清理会冲突的 ROS 服务，部署 Slamtec C1 雷达驱动，使用 RF2O 计算二维里程计，使用 Hector Mapping 修正累计漂移，并通过泰山派 UART3 向飞控连续发送启动点相对的 X、Y、Yaw。

本文档同时面向人类和自动化 Agent。所有关键步骤都给出成功标准；不要在前一步未验证时继续执行后一步。

## 1. 最终目标

完成后的数据链路为：

```text
Slamtec C1
  -> /scan
  -> RF2O
  -> odom -> base_link 与 /odom_rf2o
  -> Hector Mapping
  -> map -> odom 漂移修正
  -> map -> base_link 修正位姿
  -> 启动点相对坐标
  -> X/Y 从米转换为厘米
  -> /dev/ttyS3
  -> 飞控 USART2
```

最终开机只保留以下 ROS 节点：

```text
/rplidar_c1
/rf2o_laser_odometry
/hector_mapping
/corrected_pose_uart
/base_to_laser
/rosout
```

其中 `/rosout` 是 ROS 必需的日志节点，`/base_to_laser` 是必需的静态 TF，不属于多余业务节点。

### 复现阶段总览

```text
1. 用当前可用的 SSH 或 1500000 调试串口登录
2. 盘点旧 ROS 节点、systemd unit 和串口占用
3. 停止并移除确认废弃的 MAVROS/视觉/坐标服务
4. 确认 C1 的实际 /dev/serial/by-id 和 UART3 /dev/ttyS3
5. 通过 SSH、调试串口或文件介质部署本仓库 src/
6. 安装系统依赖，使用 -j1 和 -O1 编译六个白名单包
7. 运行协议单测
8. 手动启动 C1 -> RF2O -> Hector -> UART3 链路
9. 分别验证 topic、TF、ROS 单位和物理 UART 帧
10. 安装并启用 c1-lidar.service
11. 软件重启后再次完成同一组验收
12. 无桨台架确认飞控坐标方向和接收超时
```

## 2. 已验证环境

本流程已经在以下环境实际跑通：

```text
开发板：立创·泰山派 RK3566
系统：Ubuntu 20.04.6 LTS aarch64
内核：4.19.232
ROS：ROS 1 Noetic
内存：2 GB，无 swap
雷达：Slamtec C1，CP2102N USB 转串口
C1 波特率：460800
泰山派输出串口：/dev/ttyS3
输出串口参数：115200 8N1
```

解压或复制本仓库后，先在操作电脑上进入仓库根目录，并设置后续命令使用的路径变量：

```bash
cd /你的实际路径/c1_lidar_ros
export C1_REPO_ROOT="$PWD"
test -f "$C1_REPO_ROOT/README.md"
```

后文在操作电脑上出现的 `$C1_REPO_ROOT` 均指这个目录，不依赖原作者的 Mac 路径。每次新开终端都要重新设置该变量。

泰山派目标工作空间：

```text
/home/lckfb/catkin_ws
```

如果板上用户名不是 `lckfb`，必须同步修改本文中的路径以及 `deploy/c1-lidar.service` 中的 `User`、`WorkingDirectory`、`ROS_HOME` 和 `ExecStart`。

## 3. 硬件连接

### 3.1 C1 雷达

将 C1 通过 USB 接到泰山派。上电后应出现 `/dev/ttyUSB*` 和稳定的 `/dev/serial/by-id/*` 链接。

### 3.2 UART3 到飞控

单向发送只需要：

```text
泰山派 UART3 TX -> 飞控 USART2 RX
泰山派 GND      -> 飞控 GND
```

已配套的飞控工程中，USART2 RX 是 PD6，波特率为 115200。

注意：

- 使用 3.3 V TTL 电平。
- 不要将 RS-232 电平接入泰山派或飞控。
- 泰山派与飞控必须共地。
- 泰山派单独供电时，不要连接 USB-TTL 模块的 VCC。
- 首次调试应拆下桨叶，只做台架测试。

### 3.3 USB-TTL 验证 UART3

需要独立验证发送数据时，可将泰山派 UART3 TX 接到 USB-TTL RX，并共地。接收端配置为 115200 8N1。

### 3.4 系统交互通道：SSH 与调试串口

复现过程不限定只能使用串口。建议同时准备以下两种入口：

| 通道 | 用途 | 建议 |
| --- | --- | --- |
| SSH | 日常命令、批量传文件、编译、查看日志 | SSH 可达时可选 |
| 调试串口 | 首次开机、无 IP、网络故障、观察启动日志 | 串口可用时可选 |
| UART3 数据串口 | 接收 X/Y/Yaw 业务数据 | 只用于协议验证，不是 shell |

#### SSH

使用板载 Wi-Fi 前先安装天线。没有天线时可能只能偶尔扫描到热点，SSH 会非常不稳定。

如果 Wi-Fi 尚未连接，可通过调试串口执行：

```bash
nmcli radio wifi on
nmcli dev wifi list ifname wlan0
sudo nmcli dev wifi connect '你的SSID' password '你的密码' ifname wlan0
```

不要把真实 Wi-Fi 密码写入仓库、日志或 Agent 最终报告。

连接后在板上或路由器中确认 IP：

```bash
hostname -I
ip -4 -o addr show scope global
```

从 Mac 登录：

```bash
ssh lckfb@泰山派IP
```

SSH 适合：

- 使用 `rsync`/`scp` 上传源码。
- 运行耗时编译。
- 多终端同时查看 `journalctl`、topic 和 TF。
- Agent 通过 SSH MCP/连接器执行命令和传文件。

如果更换了板子但沿用旧 IP，SSH 提示 host key changed，必须先确认 IP 确实属于新板，再移除旧记录：

```bash
ssh-keygen -R 泰山派IP
```

#### 1500000 baud 调试串口

调试串口用于系统控制台，不是 UART3。Mac 上设备名通常类似：

```text
/dev/cu.wchusbserial1140
```

参数：

```text
1500000 baud
8 数据位
1 停止位
无校验
无流控
```

可以使用串口终端或 Serial MCP。串口终端示例：

```bash
screen /dev/cu.wchusbserial1140 1500000
```

同一物理串口同一时间只能被一个程序占用。若 Agent 的 Serial MCP 已打开 1140，人类串口终端会打不开；需要先让 Agent 关闭对应 profile。反过来也一样。

#### UART3/1130 不是系统控制台

Mac 上另一个 USB-TTL 可能显示为：

```text
/dev/cu.wchusbserial1130
```

它接的是泰山派 UART3，使用 115200 8N1，只应接收：

```text
X:123.500,Y:-42.000,YAW:32.58\r\n
```

不要尝试在 1130 上输入 Linux 命令。

#### 人类或 Agent 的通道选择

```text
SSH 正常且适合当前操作：可使用 SSH
无 IP、SSH 失败或需要看启动日志：可使用 1500000 调试串口
两者都可用：按当前连接稳定性、端口占用和操作内容选择
检查物理业务帧：使用 UART3 接收端（115200）
```

SSH/SFTP 可直接批量传输源码；调试串口也可以完成命令和文件传输，但传大包时应分块并在板端核对 SHA-256，不能只凭“命令未报错”认定传输成功。当前已验证流程同时使用过 SSH 与 Serial MCP，复现时按实际可用连接动态切换。

## 4. 仓库内容

```text
c1_lidar_ros/
├── C1里程计串口接入与飞控修改说明.md
├── LICENSE
├── README.md
├── THIRD_PARTY.md
├── deploy/
│   └── c1-lidar.service
├── scripts/
│   └── preflight.sh            # 板端只读环境检查
└── src/
    ├── lidar_pose_ros/          # 本项目的启动与 UART 发送逻辑
    ├── rplidar_ros/             # Slamtec C1 ROS 1 驱动及 SDK
    ├── rf2o_laser_odometry/     # 激光里程计
    ├── hector_mapping/          # SLAM 与 map -> odom 修正
    ├── hector_map_tools/
    └── hector_nav_msgs/
```

仓库已经包含非系统 ROS 包源码。新板不需要重新从网络下载 RPLIDAR、RF2O 或 Hector 源码。

## 5. 新板基础检查

通过 SSH 或 1500000 baud 调试串口登录；两种方式的选择见 3.4 节。

先记录系统和设备状态：

```bash
uname -a
cat /etc/os-release
free -h
df -h
id
```

确认 ROS Noetic：

```bash
test -f /opt/ros/noetic/setup.bash
source /opt/ros/noetic/setup.bash
rosversion -d
which catkin_make
```

成功标准：

```text
rosversion -d 输出 noetic
catkin_make 可以找到
```

### 5.1 ROS Noetic 尚未安装时

本项目要求 Ubuntu 20.04 与 ROS 1 Noetic。推荐在同款泰山派上使用已经包含 ROS Noetic 的 Ubuntu 镜像；这是本流程实际验证的环境。

如果使用纯 Ubuntu 20.04 镜像，应先按照 ROS Noetic 官方安装方式配置 ROS 软件源并安装 `ros-noetic-ros-base`。之后安装构建和依赖工具：

```bash
sudo apt-get update
sudo apt-get install -y \
  build-essential cmake git \
  python3-rosdep \
  ros-noetic-ros-base \
  ros-noetic-catkin \
  ros-noetic-roscpp \
  ros-noetic-rosconsole \
  ros-noetic-rospy \
  ros-noetic-tf \
  ros-noetic-tf2-ros \
  ros-noetic-nav-msgs \
  ros-noetic-geometry-msgs \
  ros-noetic-sensor-msgs \
  ros-noetic-visualization-msgs \
  ros-noetic-std-msgs \
  ros-noetic-std-srvs \
  ros-noetic-message-filters \
  ros-noetic-laser-geometry \
  ros-noetic-message-generation \
  ros-noetic-message-runtime \
  ros-noetic-cmake-modules \
  libeigen3-dev libboost-all-dev
```

发送器直接使用 Python 标准库 `os` 和 `termios` 操作 UART，因此不需要安装 `python3-serial` 或 PySerial。

如果网络可用，也可以在源码复制到工作空间后使用 rosdep 补齐依赖：

```bash
sudo rosdep init 2>/dev/null || true
rosdep update
cd /home/lckfb/catkin_ws
rosdep install --from-paths src --ignore-src -r -y
```

## 6. 清理旧 ROS 服务与串口冲突

### 6.1 先盘点，不要直接删除

```bash
source /opt/ros/noetic/setup.bash

rosnode list 2>/dev/null || true

ps -eo pid,ppid,user,args | \
  grep -E 'ros(master|launch|out)|/opt/ros|catkin_ws/(devel|src)' | \
  grep -v grep || true

systemctl list-unit-files --type=service --no-pager | \
  grep -Ei 'ros|mav|rknn|camera|yolo|image|coordinate|lidar' || true

fuser -v /dev/ttyS3 2>&1 || true
```

重点确认：

- 是否有 MAVROS 占用 `/dev/ttyS3`。
- 是否有旧坐标、相机、YOLO 或图像保存服务拉起自己的 ROS master。
- 是否已有另一个 `roslaunch` 在运行。

### 6.2 已验证旧镜像中的冲突服务

实际清理过的旧服务为：

```text
mavros.service
imgsave_yolo.service
ros_coordinate.service
ros_yolorknn.service
yolo_camera.service
```

先查看 unit 内容和真实路径：

```bash
for service in \
  mavros.service \
  imgsave_yolo.service \
  ros_coordinate.service \
  ros_yolorknn.service \
  yolo_camera.service
do
  echo "===== ${service}"
  systemctl cat --no-pager "${service}" 2>/dev/null || true
done
```

确认这些服务确实是废弃业务后停止并取消开机启动：

```bash
for service in \
  mavros.service \
  imgsave_yolo.service \
  ros_coordinate.service \
  ros_yolorknn.service \
  yolo_camera.service
do
  sudo systemctl disable --now "${service}" 2>/dev/null || true
done
```

如果它们是 `/etc/systemd/system/` 下的自定义 unit，并且确定以后不再使用，可删除：

```bash
sudo rm -f \
  /etc/systemd/system/mavros.service \
  /etc/systemd/system/imgsave_yolo.service \
  /etc/systemd/system/ros_coordinate.service \
  /etc/systemd/system/ros_yolorknn.service \
  /etc/systemd/system/yolo_camera.service

sudo systemctl daemon-reload
sudo systemctl reset-failed
```

不要为了清理运行节点而删除旧源码。保留源码不会产生运行干扰；真正需要清理的是运行进程、开机 unit 和串口占用。本项目编译时也会使用白名单，避免构建无关包。

如果所有旧服务已经停止，但仍残留手动运行的旧 ROS 进程，应在启动 C1 链路之前终止它们。先列出 PID：

```bash
pgrep -af '/opt/ros/noetic/bin/roslaunch|/opt/ros/noetic/bin/rosmaster|/opt/ros/noetic/lib/rosout'
```

核对输出后，对明确属于旧链路的 PID 使用 `kill -TERM PID`。不要在远程 Agent shell 中用宽泛的 `pkill -f ros`，它可能误杀当前控制命令或稍后启动的新链路。

再次确认当前没有旧 ROS 进程，并且 UART3 空闲：

```bash
ps -eo pid,ppid,user,args | \
  grep -E 'ros(master|launch|out)|/opt/ros|catkin_ws/(devel|src)' | \
  grep -v grep || true

fuser -v /dev/ttyS3 2>&1 || true
```

## 7. 检查 C1 与 UART3 设备

### 7.1 C1 设备

```bash
ls -l /dev/ttyUSB*
ls -l /dev/serial/by-id/
udevadm info -q property -n /dev/ttyUSB0 | \
  grep -E 'ID_VENDOR|ID_MODEL|ID_SERIAL'
```

本次实际设备为：

```text
/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_9a3e7bc8cc6ff01188648f301045c30f-if00-port0
```

这个序列号属于当前 USB 转串口器，换雷达或换转接器后很可能不同。新板复现时必须使用该板实际列出的 `/dev/serial/by-id/*`，不要盲目照抄上面的序列号。

当前启动文件中的默认值位于：

```text
src/lidar_pose_ros/launch/c1_rf2o_slam_uart.launch
```

需要修改的参数：

```xml
<arg name="serial_port" default="这里填实际的 /dev/serial/by-id/..."/>
```

临时测试时也可以不改文件，直接覆盖 launch 参数：

```bash
roslaunch lidar_pose_ros c1_rf2o_slam_uart.launch \
  serial_port:=/dev/serial/by-id/实际设备名
```

### 7.2 UART3 设备和权限

```bash
ls -l /dev/ttyS3
id lckfb
```

成功标准：

- `/dev/ttyS3` 存在。
- `lckfb` 属于 `dialout` 组。

如果不在 `dialout`：

```bash
sudo usermod -aG dialout lckfb
```

之后重新登录或重启，让组权限生效。

## 8. 将源码部署到泰山派

### 8.1 方式 A：通过 SSH/rsync 部署

网络正常时，在 Mac 上执行：

```bash
ssh lckfb@泰山派IP 'mkdir -p /home/lckfb/catkin_ws/src'

rsync -av \
  "$C1_REPO_ROOT/src/" \
  lckfb@泰山派IP:/home/lckfb/catkin_ws/src/

ssh lckfb@泰山派IP 'mkdir -p /home/lckfb/c1_lidar_ros_tools'
rsync -av \
  "$C1_REPO_ROOT/scripts/" \
  lckfb@泰山派IP:/home/lckfb/c1_lidar_ros_tools/
```

源码与工具传输完成后，在泰山派上运行只读预检。它不会安装软件、停止服务或修改设备：

```bash
bash /home/lckfb/c1_lidar_ros_tools/preflight.sh
```

必须处理所有 `[FAIL]`；`[WARN]` 需要结合后续旧服务清理和串口占用检查判断。如果没有传输 `scripts/`，则按第 5～7 节的命令逐项手工检查。

不要使用 `--delete`，除非明确希望删除板上其他源码。

在泰山派上检查：

```bash
find /home/lckfb/catkin_ws/src -maxdepth 1 -mindepth 1 -type d -printf '%f\n' | sort
chmod +x /home/lckfb/catkin_ws/src/lidar_pose_ros/scripts/corrected_pose_uart.py
```

至少应存在：

```text
rplidar_ros
rf2o_laser_odometry
hector_mapping
hector_map_tools
hector_nav_msgs
lidar_pose_ros
```

如果这是首次创建的 catkin 工作空间，初始化 source space：

```bash
source /opt/ros/noetic/setup.bash
cd /home/lckfb/catkin_ws/src
catkin_init_workspace
```

### 8.2 无网络时：通过调试串口部署

SSH 不可用时，优先考虑 U 盘、TF 卡或其他可靠文件介质。如果只能使用 1500000 baud 调试串口，建议由 Serial MCP/自动化脚本执行分块十六进制传输。

Mac 侧先生成无 AppleDouble 文件的压缩包和 SHA-256：

```bash
cd "$C1_REPO_ROOT"
find src -name '._*' -type f -delete
COPYFILE_DISABLE=1 tar -czf /tmp/c1_ros1_bundle.tar.gz src
shasum -a 256 /tmp/c1_ros1_bundle.tar.gz
xxd -p -c 1000 /tmp/c1_ros1_bundle.tar.gz > /tmp/c1_ros1_bundle.hex
```

通过调试串口将 `/tmp/c1_ros1_bundle.hex` 按行追加到板端 `/tmp/c1_ros1_bundle.hex`。全部分块完成后在板上还原：

```bash
xxd -r -p /tmp/c1_ros1_bundle.hex > /tmp/c1_ros1_bundle.tar.gz
sha256sum /tmp/c1_ros1_bundle.tar.gz
mkdir -p /home/lckfb/catkin_ws
tar -xzf /tmp/c1_ros1_bundle.tar.gz -C /home/lckfb/catkin_ws
sudo chown -R lckfb:lckfb /home/lckfb/catkin_ws/src
```

板端 SHA-256 必须与 Mac 的值完全一致后才能解压和编译。实际复现中，约 238 KB 的源码压缩包曾通过 2000 个十六进制字符一块的方式可靠传输。不要使用未校验的大段粘贴。

通过调试串口部署后，同样执行：

```bash
source /opt/ros/noetic/setup.bash
cd /home/lckfb/catkin_ws/src
catkin_init_workspace
```

## 9. 编译

泰山派只有 2 GB 内存且没有 swap。RF2O 和 Hector 的 Eigen 模板编译会占用大量内存。不要使用默认多线程 `catkin_make`；实际验证可靠的命令是单线程加 `-O1`：

```bash
cd /home/lckfb/catkin_ws
source /opt/ros/noetic/setup.bash

catkin_make -j1 \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS_RELEASE="-O1 -DNDEBUG" \
  -DCATKIN_WHITELIST_PACKAGES="rplidar_ros;rf2o_laser_odometry;hector_map_tools;hector_nav_msgs;hector_mapping;lidar_pose_ros"
```

该构建在 ARM 板上可能持续数分钟。成功标准是最后出现：

```text
[100%] Built target hector_mapping
```

并且退出码为 0：

```bash
echo $?
```

如果通过不稳定串口操作，建议后台构建并保存日志：

```bash
cd /home/lckfb/catkin_ws
nohup bash -lc '
  source /opt/ros/noetic/setup.bash
  catkin_make -j1 \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS_RELEASE="-O1 -DNDEBUG" \
    -DCATKIN_WHITELIST_PACKAGES="rplidar_ros;rf2o_laser_odometry;hector_map_tools;hector_nav_msgs;hector_mapping;lidar_pose_ros"
' >/tmp/c1_catkin_build.log 2>&1 &

tail -f /tmp/c1_catkin_build.log
```

## 10. 协议单测

测试脚本会导入 `rospy`，因此必须先 source ROS：

```bash
cd /home/lckfb/catkin_ws
source /opt/ros/noetic/setup.bash
python3 -m unittest discover -s src/lidar_pose_ros/test -v
```

成功结果：

```text
test_format ... ok
OK
```

测试覆盖：

- X/Y 从米乘以 100 转换为厘米。
- X/Y 固定 3 位小数。
- Yaw 固定 2 位小数。
- Yaw 包装到 `[-180, 180)`。
- 帧尾为 `\r\n`。

## 11. 手动启动并验证

首次部署不要直接创建开机服务。先手动运行，确认硬件、TF 和协议全部正确：

```bash
cd /home/lckfb/catkin_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch lidar_pose_ros c1_rf2o_slam_uart.launch
```

如果新 C1 的 by-id 与仓库默认值不同，应使用第 7 节中的覆盖参数。

另开终端检查节点：

```bash
source /opt/ros/noetic/setup.bash
rosnode list
```

只应看到：

```text
/base_to_laser
/corrected_pose_uart
/hector_mapping
/rf2o_laser_odometry
/rosout
/rplidar_c1
```

检查关键 topic：

```bash
rostopic list | grep -E '^/(scan|odom_rf2o|map|lidar/)'
rostopic echo -n 1 /scan/header
rostopic echo -n 1 /odom_rf2o/header
rostopic echo -n 3 /lidar/uart_frame
```

应存在：

```text
/scan
/odom_rf2o
/map
/map_metadata
/lidar/fused_odom
/lidar/uart_frame
```

测量频率：

```bash
timeout 8 rostopic hz /scan /odom_rf2o
```

实测正常值：

```text
/scan       约 10 Hz
/odom_rf2o  约 10 Hz
```

检查修正后的 TF：

```bash
timeout 5 rosrun tf tf_echo map base_link
```

必须连续输出 Translation 和 Rotation，而不是持续报 frame 不存在。

检查 ROS 内部仍为米：

```bash
rostopic echo -n 1 /lidar/fused_odom/pose/pose/position
```

检查 UART 文本 topic 已经是厘米：

```bash
rostopic echo -n 3 /lidar/uart_frame
```

## 12. 坐标系与 SLAM 修正逻辑

### 12.1 TF 链

```text
map -> odom -> base_link -> laser
```

- RF2O 发布 `odom -> base_link`，并发布 `/odom_rf2o`。
- Hector Mapping 根据 `/scan` 发布 `map -> odom`，用于修正 RF2O 累计漂移。
- 最终发送器读取 `map -> base_link`，因此串口位姿包含 Hector 修正。
- 当前 `base_link -> laser` 为零平移、绕 Z 轴旋转 180°，因为实际 C1 安装方向与机体前向相反。

当前静态 TF：

```xml
args="0 0 0 3.141592653589793 0 0 base_link laser 100"
```

如果另一个机体的雷达方向或安装位置不同，必须修改这条静态 TF。错误的安装变换会直接造成 X/Y/Yaw 方向错误。

### 12.2 启动点相对坐标

发送器第一次获得有效 `map -> base_link` 时记录：

```text
x0, y0, yaw0
```

之后先计算地图坐标差，再旋转到启动朝向：

```text
dx = x - x0
dy = y - y0

x_rel =  cos(yaw0) * dx + sin(yaw0) * dy
y_rel = -sin(yaw0) * dx + cos(yaw0) * dy
yaw_rel = yaw - yaw0
```

因此每次服务启动后第一帧有效数据为：

```text
X=0 cm, Y=0 cm, YAW=0 deg
```

坐标约定：

```text
+X：启动时机体前方
+Y：启动时机体左方
+Z：机体上方
Yaw>0：从上方看逆时针
Yaw<0：从上方看顺时针
```

这是 ROS 常用右手坐标系。必须在无桨台架上实际前移、左移和正反旋转，确认物理机体与该定义一致。

### 12.3 数据失效保护

发送器同时订阅 `/scan` 和 `/odom_rf2o`。任一数据超过 0.5 秒未更新时：

```text
停止 UART3 发送
```

数据恢复后继续发送。飞控仍应自行使用 `last_update_ms` 做接收超时保护，不能无限使用最后一帧旧坐标。

## 13. UART3 通信协议

### 13.1 串口参数

```text
设备：/dev/ttyS3
波特率：115200
数据位：8
停止位：1
校验位：无
流控：无
方向：泰山派单向发送到飞控
频率：10 Hz
编码：ASCII
```

### 13.2 帧格式

```text
X:<x_cm>,Y:<y_cm>,YAW:<yaw_deg>\r\n
```

示例：

```text
X:123.500,Y:-42.000,YAW:32.58\r\n
```

字段定义：

| 字段 | 单位 | 精度 | 范围或说明 |
| --- | --- | --- | --- |
| `X` | cm | 固定 3 位小数 | 启动点相对 X，向启动时机体前方为正 |
| `Y` | cm | 固定 3 位小数 | 启动点相对 Y，向启动时机体左方为正 |
| `YAW` | deg | 固定 2 位小数 | 范围 `[-180, 180)` |

帧尾为 CRLF：

```text
0x0D 0x0A
```

当前协议没有长度字段和校验和。飞控应按换行符收集一整行，并严格验证 `X:`、`,Y:`、`,YAW:`、字段顺序和数值格式。解析失败的行应整帧丢弃。

### 13.3 ROS 与串口单位边界

```text
ROS / TF / RF2O / Hector：米、弧度
/lidar/fused_odom：米、四元数
/lidar/uart_frame：厘米、度的文本
物理 UART3：厘米、度的文本
```

飞控接收到的 `radar_data.x` 和 `radar_data.y` 已经是厘米，不要再次乘以 100。Yaw 已经是度。

### 13.4 飞控接收要点

飞控结构体至少需要：

```c
typedef struct {
    float x;       /* cm */
    float y;       /* cm */
    float yaw;     /* deg */
    u32 last_update_ms;
    u8 valid;
} radar_data_t;
```

解析顺序：

```c
if (!Radar_Expect(&cursor, "X:") ||
    !Radar_Parse_Value(&cursor, &parsed->x) ||
    !Radar_Expect(&cursor, ",Y:") ||
    !Radar_Parse_Value(&cursor, &parsed->y) ||
    !Radar_Expect(&cursor, ",YAW:") ||
    !Radar_Parse_Value(&cursor, &parsed->yaw) ||
    *cursor != '\0') {
    return 0;
}
```

飞控必须设置接收超时，例如：

```c
if (radar_data.valid != 0 &&
    GetSysRunTimeMs() - radar_data.last_update_ms <= 500U) {
    /* x/y 单位 cm，yaw 单位 deg */
}
```

## 14. 安装 systemd 开机服务

手动启动验证完全通过后，先按 `Ctrl-C` 停止手动 roslaunch，再在 Mac 上复制仓库自带 unit：

```bash
scp \
  "$C1_REPO_ROOT/deploy/c1-lidar.service" \
  lckfb@泰山派IP:/tmp/c1-lidar.service

ssh lckfb@泰山派IP '
  sudo cp /tmp/c1-lidar.service /etc/systemd/system/c1-lidar.service &&
  sudo chmod 644 /etc/systemd/system/c1-lidar.service
'
```

如果当前使用调试串口，则用 8.2 节的分块校验方法将 `deploy/c1-lidar.service` 传到板端 `/tmp/c1-lidar.service`，再执行相同的 `sudo cp` 和 `chmod`。systemd 配置不依赖 SSH。

在泰山派上验证并启用：

```bash
sudo systemd-analyze verify /etc/systemd/system/c1-lidar.service
sudo systemctl daemon-reload
sudo systemctl enable --now c1-lidar.service
```

检查：

```bash
systemctl is-enabled c1-lidar.service
systemctl is-active c1-lidar.service
systemctl status c1-lidar.service --no-pager -l
```

成功标准：

```text
enabled
active
```

开机链接应存在：

```bash
readlink -f /etc/systemd/system/multi-user.target.wants/c1-lidar.service
```

预期：

```text
/etc/systemd/system/c1-lidar.service
```

服务常用命令：

```bash
sudo systemctl restart c1-lidar.service
sudo systemctl stop c1-lidar.service
sudo systemctl start c1-lidar.service
journalctl -u c1-lidar.service -f
```

## 15. 重启后的最终验收

执行正常软件重启：

```bash
sudo reboot
```

系统恢复后检查：

```bash
systemctl is-enabled c1-lidar.service
systemctl is-active c1-lidar.service

source /opt/ros/noetic/setup.bash
rosnode list
timeout 8 rostopic hz /scan /odom_rf2o
rostopic echo -n 3 /lidar/uart_frame
timeout 5 rosrun tf tf_echo map base_link
```

同时在 UART3 接收端确认连续收到类似：

```text
X:0.000,Y:0.000,YAW:0.00
X:0.710,Y:3.843,YAW:-0.85
X:1.040,Y:4.397,YAW:-1.02
```

一次实际验收中，UART3 接收端连续收到 185 个完整合法帧；`/scan` 和 `/odom_rf2o` 都稳定在约 10 Hz。

最终检查旧服务确实不存在：

```bash
for service in \
  mavros.service \
  imgsave_yolo.service \
  ros_coordinate.service \
  ros_yolorknn.service \
  yolo_camera.service
do
  printf '%s=' "${service}"
  systemctl status "${service}" --no-pager 2>&1 | head -1
done
```

并确认 `/dev/ttyS3` 只由发送节点占用：

```bash
fuser -v /dev/ttyS3
```

## 16. 故障排查

### 16.1 C1 没有 `/scan`

```bash
ls -l /dev/ttyUSB* /dev/serial/by-id/*
fuser -v /dev/ttyUSB0
journalctl -u c1-lidar.service -n 100 --no-pager
```

检查：

- C1 是否真正上电。
- launch 中的 by-id 是否属于当前设备。
- 是否有旧驱动占用雷达串口。
- C1 波特率是否为 460800。

### 16.2 RF2O 一直显示 `Waiting for laser_scans`

服务刚启动时短暂出现属于正常初始化。持续出现时检查：

```bash
rostopic echo -n 1 /scan/header
timeout 8 rostopic hz /scan
```

正常 `/scan` 应约为 10 Hz。

### 16.3 `/dev/ttyS3` Permission denied

```bash
ls -l /dev/ttyS3
id lckfb
sudo usermod -aG dialout lckfb
```

重新登录或重启后再试。

### 16.4 UART3 被 MAVROS 占用

```bash
fuser -v /dev/ttyS3
pgrep -af 'mavros|apm.launch'
systemctl status mavros.service --no-pager
```

停用旧服务后重新启动 C1：

```bash
sudo systemctl disable --now mavros.service
sudo systemctl restart c1-lidar.service
```

### 16.5 编译时被 OOM Killer 杀死

不要增加并行度。使用：

```text
-j1
-O1 -DNDEBUG
```

编译期间可监控：

```bash
free -h
ps -o pid,etime,rss,cmd -C cc1plus
```

### 16.6 `ModuleNotFoundError: rospy`

不是项目代码损坏，而是当前 shell 没有加载 ROS：

```bash
source /opt/ros/noetic/setup.bash
```

### 16.7 `ModuleNotFoundError: serial`

本项目不导入 PySerial。确认运行的是本仓库最新的 `corrected_pose_uart.py`。它应包含：

```python
import os
import termios
```

而不是 `import serial`。

### 16.8 源码时间戳在未来

如果新板系统时钟明显错误，tar 解压后可能提示文件时间在未来。先校准系统时间；紧急情况下可以刷新本次复制源码的时间戳：

```bash
cd /home/lckfb/catkin_ws
find \
  src/rplidar_ros \
  src/rf2o_laser_odometry \
  src/hector_map_tools \
  src/hector_nav_msgs \
  src/hector_mapping \
  src/lidar_pose_ros \
  -exec touch {} +
```

### 16.9 ROS topic 正常但 UART3 没数据

检查：

```bash
rostopic echo -n 3 /lidar/uart_frame
fuser -v /dev/ttyS3
journalctl -u c1-lidar.service -n 100 --no-pager
```

如果 `/lidar/uart_frame` 也没有数据，通常是 `/scan`、`/odom_rf2o` 或 `map -> base_link` 未满足发送条件。如果 topic 有数据但物理串口无数据，则检查 UART3 引脚、共地、接收波特率和 TX/RX 方向。

## 17. 安全关机与断电

不要直接拔主电源。正确顺序：

```text
飞控上锁、停止运动
-> sudo systemctl poweroff
-> 等待控制台出现 Power down 或系统完全停止
-> 再等待约 10 秒
-> 拔 USB-TTL/串口连接
-> 最后断泰山派主电源
```

关机后先拔 USB-TTL 是为了避免适配器 TX 或 VCC 通过 IO 给已断电板子反向供电。

如果只能硬件复位，轻按板载 `RST`。不要按住 `REC`；`REC + RST` 会进入 Loader 烧写模式。硬复位不是正常关机方式，不应代替 `poweroff`。

## 18. Agent 执行规则

自动化 Agent 复现本流程时应遵守：

1. 先盘点设备、进程和 unit，再删除旧服务。
2. SSH 与调试串口均可作为控制通道，按实际可达性、稳定性和端口占用动态切换。
3. 不同时占用同一个调试串口；人类接管前先关闭 Serial MCP profile。
4. 不根据 `/dev/ttyUSB0` 猜测设备，优先使用实际 `/dev/serial/by-id/*`。
5. 不删除旧源码来代替停止服务。
6. 编译只使用本文的包白名单、`-j1` 和 `-O1`。
7. 手动链路验证通过后才安装 systemd 服务。
8. 必须同时验证 ROS topic、TF、物理 UART 帧和开机 enabled 状态。
9. X/Y 的单位边界不可混淆：ROS 内部是米，串口和飞控是厘米。
10. 坐标轴和 Yaw 符号属于飞行安全项，必须无桨台架验证。
11. 不使用直接断电测试开机服务；使用 `sudo reboot`。
12. 遇到需要改变雷达安装变换、串口设备或飞控坐标定义时，停止并请求操作者确认。

## 19. 完成清单

- [ ] Ubuntu 20.04 aarch64 与 ROS Noetic 可用
- [ ] C1 的实际 by-id 已写入 launch 或通过参数覆盖
- [ ] `/dev/ttyS3` 存在，服务用户属于 `dialout`
- [ ] MAVROS、视觉、相机、旧坐标服务已停止并取消自启
- [ ] 六个项目包已复制到 `/home/lckfb/catkin_ws/src`
- [ ] 单线程 `-O1` 编译成功
- [ ] 协议单测通过
- [ ] `/scan` 约 10 Hz
- [ ] `/odom_rf2o` 约 10 Hz
- [ ] `map -> base_link` TF 连续可用
- [ ] `/lidar/fused_odom` 为米制
- [ ] `/lidar/uart_frame` 和 UART3 为厘米、度文本
- [ ] UART3 接收端连续收到合法 CRLF 帧
- [ ] `c1-lidar.service` 为 enabled/active
- [ ] 重启后节点集合只包含 C1 链路
- [ ] 飞控无桨台架确认 X/Y/Yaw 方向与超时保护
