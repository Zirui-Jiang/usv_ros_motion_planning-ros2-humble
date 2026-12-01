# 部署手册：把项目搬到另一台电脑

日期：2026-10-12，2026-11-18 按分支 `feature/ubuntu-native` 改写：目标电脑改为原生 Ubuntu 22.04，LaDDS 改由桥直接加载 Linux SDK，Windows 中继和 VcXsrv 相关内容已删除。

本文说明怎样在另一台电脑上从零搭环境、搬代码、构建并跑通仿真。依据是源电脑（下称“本机”）当天实际查到的环境和仓库里的脚本。**整套步骤还没有在第二台电脑上从头到尾执行过**，没在本机验证过的地方会单独注明。

文中的 `~/usv_ros_motion_planning-ros2-humble` 只是示例路径，换成目标电脑上的实际位置。

## 1. 先确定两件事

| 问题 | 选项 | 影响 |
| --- | --- | --- |
| 目标电脑的系统 | x86_64 的原生 Ubuntu 22.04（本文默认） | 按全文执行 |
| | Windows + WSL2 | 只适合开发和本机自测：WSL2 的 NAT 网络出不了局域网，LaDDS 联调收发不到其他电脑；界面要另配 X 服务器，本分支已删掉这部分脚本 |
| 要不要 LaDDS 联调 | 不要 | 做到第 6 节为止 |
| | 要 | 另需厂商 Linux 版 SDK 2.0.2，见第 7 节 |

`docker/humble/Dockerfile` 仍在仓库里，但当前版本没有覆盖 Docker 构建的验证记录，本文不展开。

## 2. 准备目标电脑

### 2.1 系统：Ubuntu 22.04 x86_64

装 Ubuntu 22.04 LTS 桌面版（x86_64）。LaDDS SDK 只有 x86_64 的 Linux 版，ARM（如 Jetson）不能用。Linux 用户名随意，脚本里用的是 `$HOME`。

联调和实船要求系统时间准：装 `chrony` 并对上船上或局域网的时间源。原来在 Windows + WSL 上出现过校时回拨导致决策中止任务（`CLOCK_RESET`），原生 Ubuntu 没有这一层。

### 2.2 Ubuntu：安装 ROS 2 Humble、Gazebo Classic 11 和依赖

以下在 Ubuntu 的 Bash 里执行。先加 ROS 2 软件源：

```bash
sudo apt update
sudo apt install -y curl gnupg lsb-release software-properties-common locales
sudo locale-gen en_US.UTF-8 && sudo update-locale LANG=en_US.UTF-8
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu jammy main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
```

源地址用的是本机同款清华镜像，官方地址是 `http://packages.ros.org/ros2/ubuntu`。密钥下载不下来时，直接把本机的 `/usr/share/keyrings/ros-archive-keyring.gpg` 拷到目标电脑同一位置。

再装软件包。这份清单就是本机手动安装过的包，其余依赖由 apt 自动带上：

```bash
sudo apt install -y \
  ros-humble-desktop ros-dev-tools python3-colcon-common-extensions python3-rosdep \
  gazebo libgazebo-dev ros-humble-gazebo-ros-pkgs \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-robot-localization ros-humble-pointcloud-to-laserscan \
  ros-humble-topic-tools ros-humble-xacro ros-humble-joint-state-publisher \
  ruby python3-numpy python3-yaml python3-pytest libeigen3-dev
```

> **注意：** Gazebo Classic 11 与新版 Gazebo（Garden / gz-sim7）不能共存。本机安装时 apt 自动卸掉了 49 个 Garden 相关的包（见[环境变更](validation/environment-changes.md)）。目标电脑上如果装着 Garden 且还要用，先用 `apt install --no-remove ...` 看看会不会冲突。

初始化 rosdep，并让每个新终端自动加载 ROS：

```bash
sudo rosdep init          # 提示已存在可忽略
rosdep update             # 网络不通时可以跳过，上面的清单已经够构建
echo 'source /opt/ros/humble/setup.bash' >> ~/.bashrc
```

`~/.bashrc` 里只加这一行，不要把仓库的 `install/setup.bash` 也写进去，每次要用时手动加载。

### 2.3 本机版本，供对照

| 项目 | 本机（2026-10-12） |
| --- | --- |
| Windows | Windows 10 专业版 22H2（10.0.19045） |
| WSL | 2.7.10，内核 6.18.33.2，默认 NAT 网络 |
| 发行版 | Ubuntu 22.04.5 LTS |
| ROS 2 | `ros-humble-desktop` 0.10.0，默认 Fast DDS |
| Gazebo | 11.10.2，`gazebo_ros_pkgs` 3.9.0 |
| Nav2 | 1.1.20 |
| 编译工具 | GCC 11.4.0、CMake 3.22.1 |
| Python | 3.10.12，NumPy 1.21.5、PyYAML 5.4.1、pytest 6.2.5 |
| VcXsrv（Windows 侧） | 21.1.16.1 |
| WSL 资源 | 6 核、约 10 GB 内存，显卡 GTX 1660 Ti |

## 3. 把代码搬过去

### 3.1 放在哪里

放在主目录下，例如 `~/usv_ros_motion_planning-ros2-humble`。路径里不要带空格和中文：Humble 的 rosidl 在含中文的路径下生成接口会失败。

### 3.2 方式 A：用 Git

```bash
git clone -b feature/ubuntu-native \
  https://github.com/Zirui-Jiang/usv_ros_motion_planning-ros2-humble.git
```

- **克隆只能拿到已提交并推送的内容。** 本机还有未提交或未推送的改动时，先在本机提交并推送，或者改用方式 B。
- 不要加 `--recursive`。`third_party/vrx_official_humble` 是一条没有 `.gitmodules` 的子模块记录，克隆后是空目录，构建不需要它；加了会报找不到子模块地址。

### 3.3 方式 B：打包当前工作区

在源电脑（Windows 开发机的 WSL）本分支工作树的根目录执行，压缩包生成在上一级目录：

```bash
cd /mnt/e/usv_ros_motion_planning-ros2-humble-ubuntu
tar -czf ../usv-deploy-$(date +%Y%m%d).tar.gz \
  --exclude=./build --exclude=./install --exclude=./log \
  --exclude=./validation-results --exclude=./validation \
  --exclude=./.claude --exclude=./local --exclude=__pycache__ --exclude=.pytest_cache \
  .
```

在目标电脑解开：

```bash
mkdir -p ~/usv_ros_motion_planning-ros2-humble
tar -xzf usv-deploy-*.tar.gz -C ~/usv_ros_motion_planning-ros2-humble
```

这样打出来的包含未提交改动，也含 `.git`。体积主要来自 `docs/`（约 700 MB，多为验证证据）、`.git`（约 600 MB）、`deliverables/`（约 320 MB）；真正构建和运行要用的 `src/` 加 `scripts/` 不到 80 MB。只想运行、不继续开发时，可以再加 `--exclude=./.git --exclude=./docs/validation --exclude=./deliverables`，但全量回归里是否有用例依赖这些目录没有核对过。

### 3.4 哪些要另外带、哪些不能带

| 内容 | 处理 |
| --- | --- |
| `build/`、`install/`、`log/` | **不要拷**。里面写死了本机的绝对路径，必须在目标电脑重新构建 |
| `local/ladds/` | 不在 Git 里（已忽略）。目标电脑上放 Linux 版 SDK（见 7.1）；源电脑上的 `local/` 里是 Windows 的 DLL 和联调工具，用方式 B 时加 `--exclude=./local`，不要带过去 |
| 本机的基线安装区 `~/.local/share/usv_ros_motion_planning/base/install` | 不用拷，目标电脑的替代做法见 7.3 |
| `CLAUDE.md` 里的路径 | 本分支已按原生 Ubuntu 写；只有“在 Windows 开发机上改本分支”一条提到 `/mnt/e/...` |

脚本和 Python 文件由 `.gitattributes` 固定为 LF 换行。两种方式都会保持；如果中途用别的工具转过换行，见第 8 节。

## 4. 构建

在目标电脑的仓库根目录执行：

```bash
cd ~/usv_ros_motion_planning-ros2-humble
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y   # 检查有没有漏装的依赖；rosdep 没初始化成功就跳过
colcon build --base-paths src --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

结束时应显示 21 个包完成。几点注意：

- `--base-paths src` 必须带，否则会把 `deliverables/` 里的旧包副本也收进来。`scripts/build.sh` 没带这个参数，不要用它做首次构建。
- 装了 Conda 时先 `conda deactivate`，让 `python3` 指向系统的 `/usr/bin/python3`。
- 以后改了默认 YAML、world、URDF 都要重新构建才生效，因为 launch 读的是安装区。只重建部分包：`colcon build --base-paths src --packages-select usv_decision usv_control`。改了哪个文件该重建哪个包、怎样清理重来，见[编译手册](build-guide.md)。

## 5. 验证部署

### 5.1 纯算法测试

不需要启动仿真，先确认 Python 环境和源码没问题：

```bash
python3 -m pytest src/core/decision_module/path_planner/test/test_grid_planning.py -q
```

### 5.2 无界面仿真跑一个目标点

终端 1：

```bash
cd ~/usv_ros_motion_planning-ros2-humble
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch sim_env main.launch.py world:=ocean headless:=true
```

终端 2（同样先加载这两个 `setup.bash`），等仿真、定位和代价地图就绪后发目标并看状态：

```bash
ros2 topic pub --once /otter/goal geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: otter/map}, pose: {position: {x: 35.0, y: -10.0}, orientation: {w: 1.0}}}'
ros2 topic echo /otter/navigation_status
```

状态是每秒一条的 JSON。看其中的 `state`：停在 `WAITING_MODULE`、`WAITING_STATE`、`WAITING_MAP` 说明模块、定位或地图还没就绪，稍等再发一次目标；`NAVIGATING` 是正在跟踪；最后出现 `GOAL_REACHED` 就说明“感知 → 决策 → 航控”整条链在目标电脑上通了。用 `Ctrl+C` 结束两个终端。

### 5.3 全量回归（可选）

仿真停掉以后，在新终端运行。两个路径参数都必须是绝对路径，输出目录必须不存在：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
export USV_DISTRIBUTED_INSTALL="$(pwd)/install"
bash scripts/validation/run_distributed_source_tests.bash \
  "$USV_DISTRIBUTED_INSTALL" "$(pwd)/validation-results/source-tests-001"
```

耗时较长（本机常跑的一组测试目录约 8 分钟，全量更久）。被跳过的 `*_ros.py` 用例不能算通过，出现跳过说明安装区没加载好。

## 6. 图形界面

在 Ubuntu 桌面会话的终端里启动，不加 `headless:=true`，Gazebo 和 RViz 直接用当前会话的 `DISPLAY`：

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
source /usr/share/gazebo/setup.sh
ros2 launch sim_env main.launch.py world:=ocean
```

启动后看一眼 launch 输出里 `rviz2`、`gzclient` 有没有 `process has died`。仿真节点在窗口进程退出后照常运行，只看导航状态发现不了。经 SSH 登录、没有桌面时用 `headless:=true`。

## 7. LaDDS 联调（可选）

链路是：联调工具 / 上位机 ⇄ 局域网 LaDDS（DDS 域 1）⇄ Ubuntu 上的 ROS 桥。桥在自己的进程里用 ctypes 加载厂商的 `libLaDDS.so`，没有中继、没有本机 TCP。原理和排错见[通信桥说明](../src/core/communication_module/usv_ladds_bridge/README.md)。

### 7.1 厂商 SDK

厂商给的 `LaDDS2.0.2-ubuntu22-x64` 里有 `include/`、`lib/`，放到仓库 `local/ladds/`：

```bash
mkdir -p local/ladds
cp -r <SDK 目录>/include <SDK 目录>/lib local/ladds/
file -L local/ladds/lib/libLaDDS.so    # 应为 ELF 64-bit LSB shared object, x86-64
```

- `file` 显示 `ASCII text` 时，是符号链接在拷贝中（微信、U 盘、Windows 解压）变成了文本，进 `local/ladds/lib` 执行 `ln -sf libLaDDS.so.2.0.2 libLaDDS.so`，`libLaDDS.so.2`、`libLaDDS.so.2.0` 同理。
- 启动脚本按 `--library FILE` → 环境变量 `LADDS_LIBRARY_PATH` → `local/ladds/lib/libLaDDS.so` 的顺序找 SDK。
- 2.0.2 只依赖系统的 libc、libstdc++，实测不需要授权文件。2026-11-18 在 WSL 里实测：与 ROS 2 Humble 同进程加载正常，与 Windows 上的 1.0.5 双向互通。

### 7.2 网络

- 本机要和上位机、联调工具在同一网段，LaDDS 用 UDP 组播发现对端。Ubuntu 默认不开防火墙；开了 `ufw` 时要放行局域网 UDP，或先关掉试。
- 本机有多块网卡（有线 + 无线、Docker 网桥等）时，在安装区的 `route.yaml`（源码 `src/core/communication_module/usv_ladds_bridge/config/route.yaml`，改完重新构建）的 `usv_ladds_rx` 下设 `bind_ip` 为联调网段的本机 IP。
- 不要在终端里留 `LADDS_TTL`、`LADDS_BINDIP` 等 `LADDS_` 开头的变量：2.0.2 规定它们优先于桥的参数（`LADDS_LIBRARY_PATH` 除外，它只给本项目的脚本用）。
- ROS 侧仍是 `ROS_LOCALHOST_ONLY=1`、ROS 域 42：ROS 话题只在本机，对外只走 LaDDS。

### 7.3 基线安装区

LaDDS 启动和构建脚本会先找历史上留下的基线安装区 `~/.local/share/usv_ros_motion_planning/base/install`。新电脑上没有它，脚本会自动处理，**不用设置任何变量**：

- `start_ladds_route_sim.bash`、`start_ladds_single_leg_sim.bash`、`start_ladds_split_*.bash` 改用仓库自己的 `install/` 作为基线。第 4 节的全量构建已经包含全部 21 个包，同一个安装区加载两遍没有副作用。
- `build_ladds_route.bash` 不加载基线，直接在 `/opt/ros` 上增量构建这 10 个包，所以第 4 节的全量构建必须先做。

### 7.4 启动顺序

终端 1 启动仿真：

```bash
cd ~/usv_ros_motion_planning-ros2-humble
bash scripts/start_ladds_route_sim.bash --headless true
```

终端 2 启动航路适配器和桥：

```bash
cd ~/usv_ros_motion_planning-ros2-humble
bash scripts/start_ladds_route.bash      # SDK 不在 local/ladds 时加 --library FILE
```

WAM-V 用一键入口 `bash scripts/start_ladds_wamv.bash`，见 [WAM-V 联调手册](ladds-wamv-joint-test.md)。两个脚本自己加载安装区，并默认使用 ROS 域 42、`ROS_LOCALHOST_ONLY=1`，终端里不用预先 `source` 任何安装区。桥启动后日志有 `LaDDS bridge started (rx; native SDK 2.0.2 ...)`。之后用联调工具发 `0211`，报文格式、样例和 `0052`/`0053` 的含义见 [0211 多航点快速联调](ladds-multi-waypoint-quickstart.md)。

## 8. 常见问题

| 现象 | 原因与处理 |
| --- | --- |
| `colcon build` 报包名重复，或构建出不认识的包 | 漏了 `--base-paths src`，收进了 `deliverables/` 里的旧副本 |
| 改了 YAML、world、URDF 没有变化 | launch 读安装区，重新构建对应的包。`src/user_config/user_config.yaml` 例外，它直接读源码 |
| bash 报 `$'\r': command not found` 或 `pipefail: invalid option name` | 脚本被转成了 CRLF 换行。重新检出，或 `sed -i 's/\r$//' 文件名` |
| `ERROR: base install has no setup.bash` | 脚本是 2026-10-14 之前的版本，或 `LADDS_BASE_INSTALL`、`--base-install` 指向了不存在的目录，见 7.3 |
| 带界面启动看不到窗口，导航状态却正常 | 不在桌面会话里（如 SSH 登录、`DISPLAY` 为空），见第 6 节 |
| `gzclient` 一启动就退出 | 没有 `source /usr/share/gazebo/setup.sh`，找不到着色器库 |
| 装了 Conda，`ros2 launch` 或节点报 Python 模块找不到 | Conda 的 Python 排在了系统 Python 前面，先 `conda deactivate` |
| 发了目标船不动 | 看 `navigation_status` 的 `state` 和 `reason`。任一模块重启后旧任务不会恢复，要重新发目标 |
| 启动脚本报“LaDDS SDK 不可读” | `local/ladds/` 没放 SDK，或 `--library` 路径不对，见 7.1 |
| 启动脚本报“不是 Linux 动态库” | SDK 的符号链接变成了文本文件，见 7.1 |
| 桥起来了，联调工具收不到 `0051` | 不在同一网段、防火墙拦了 UDP，或多网卡没设 `bind_ip`，见 7.2 |
| `*_ros.py` 测试被跳过 | 没加载 `install/setup.bash`；跳过不算 ROS 集成通过 |

结束仿真一律在原终端按 `Ctrl+C`。不要用 `killall`、`pkill` 或 `scripts/killpro.sh` 批量结束进程，同一 ROS 域里也不要同时跑两套仿真。

## 9. 部署检查清单

- [ ] `lsb_release -a` 为 Ubuntu 22.04，`uname -m` 为 `x86_64`
- [ ] `ros2 --help` 和 `gazebo --version`（应为 11.x）都能执行
- [ ] 代码已到位，且包含需要的未提交改动
- [ ] `colcon build --base-paths src ...` 21 个包全部完成
- [ ] 5.1 的算法测试通过
- [ ] 5.2 无界面仿真发目标后出现 `GOAL_REACHED`
- [ ] 需要界面时：RViz 和 Gazebo 窗口都出现，launch 输出里没有 `process has died`
- [ ] 需要 LaDDS 时：`file -L local/ladds/lib/libLaDDS.so` 是 x86-64 的 ELF，桥日志有 `native SDK 2.0.2`，`start_ladds_route_sim.bash` 不报 `base install has no setup.bash`，联调工具能收到 `0051` 心跳

更详细的日常用法见[项目 README](../README.md)和[三模块普通导航](distributed-navigation/README.md)。
