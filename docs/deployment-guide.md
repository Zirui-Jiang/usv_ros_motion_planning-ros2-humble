# 部署手册：把项目搬到另一台电脑

日期：2026-10-12。对应分支 `chore/reorg-naming-docs`，HEAD `d77440e`，工作区另有未提交改动。

本文说明怎样在另一台电脑上从零搭环境、搬代码、构建并跑通仿真。依据是源电脑（下称“本机”）当天实际查到的环境和仓库里的脚本。**整套步骤还没有在第二台电脑上从头到尾执行过**，没在本机验证过的地方会单独注明。

文中的 `/mnt/d/usv_ros_motion_planning-ros2-humble` 只是示例路径，换成目标电脑上的实际位置。

## 1. 先确定两件事

| 问题 | 选项 | 影响 |
| --- | --- | --- |
| 目标电脑的系统 | Windows 10/11 + WSL2（与本机相同，本文默认） | 按全文执行 |
| | 原生 Ubuntu 22.04 | 跳过 2.1 和第 6 节的 VcXsrv；第 7 节的 Windows 中继用不了 |
| 要不要 LaDDS 联调 | 不要 | 做到第 6 节为止 |
| | 要 | 另需厂商 SDK 和授权文件，见第 7 节 |

`docker/humble/Dockerfile` 仍在仓库里，但当前版本没有覆盖 Docker 构建的验证记录，本文不展开。

## 2. 准备目标电脑

### 2.1 Windows：安装 WSL2 和 Ubuntu 22.04

在管理员 PowerShell 里执行，按提示重启并设置 Linux 用户名和密码：

```powershell
wsl --install -d Ubuntu-22.04
wsl -l -v        # VERSION 一列应为 2
```

发行版名称保持 `Ubuntu-22.04`，`scripts/start_sim_gui.ps1` 默认用这个名字（不同时传 `-Distro`）。Linux 用户名随意，脚本里用的是 `$HOME`。

### 2.2 Ubuntu：安装 ROS 2 Humble、Gazebo Classic 11 和依赖

以下在 Ubuntu（WSL 或原生）的 Bash 里执行。先加 ROS 2 软件源：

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

- **Windows + WSL**：放在 Windows 盘上，例如 `D:\usv_ros_motion_planning-ros2-humble`，WSL 里的路径是 `/mnt/d/usv_ros_motion_planning-ros2-humble`。本机一直这样用；Windows 侧的 `start_sim_gui.ps1` 和 LaDDS 中继也要从 Windows 读到仓库。用不到这两样时，放 WSL 自己的文件系统（如 `~/usv_ros_motion_planning-ros2-humble`）也可以。
- **原生 Ubuntu**：放在主目录下即可。

路径里不要带空格和中文（没有在这种路径下试过）。

### 3.2 方式 A：用 Git

```bash
git clone -b chore/reorg-naming-docs \
  https://github.com/Zirui-Jiang/usv_ros_motion_planning-ros2-humble.git
```

- **克隆只能拿到已提交并推送的内容。** 本机工作区截至当天还有未提交的改动（WAM-V 阻尼与推力插件、`ocean` 世界泊位、横向环航线等，`git status --short` 可见）。要带上它们，先在本机提交并推送，或者改用方式 B。
- 不要加 `--recursive`。`third_party/vrx_official_humble` 是一条没有 `.gitmodules` 的子模块记录，克隆后是空目录，构建不需要它；加了会报找不到子模块地址。

### 3.3 方式 B：打包当前工作区

在本机 WSL 的仓库根目录执行，压缩包生成在上一级目录：

```bash
cd /mnt/e/usv_ros_motion_planning-ros2-humble
tar -czf ../usv-deploy-$(date +%Y%m%d).tar.gz \
  --exclude=./build --exclude=./install --exclude=./log \
  --exclude=./validation-results --exclude=./validation \
  --exclude=./.claude --exclude=__pycache__ --exclude=.pytest_cache \
  .
```

在目标电脑解开：

```bash
mkdir -p /mnt/d/usv_ros_motion_planning-ros2-humble
tar -xzf usv-deploy-*.tar.gz -C /mnt/d/usv_ros_motion_planning-ros2-humble
```

这样打出来的包含未提交改动，也含 `.git`。体积主要来自 `docs/`（约 700 MB，多为验证证据）、`.git`（约 600 MB）、`deliverables/`（约 320 MB）；真正构建和运行要用的 `src/` 加 `scripts/` 不到 80 MB。只想运行、不继续开发时，可以再加 `--exclude=./.git --exclude=./docs/validation --exclude=./deliverables`，但全量回归里是否有用例依赖这些目录没有核对过。

### 3.4 哪些要另外带、哪些不能带

| 内容 | 处理 |
| --- | --- |
| `build/`、`install/`、`log/` | **不要拷**。里面写死了本机的绝对路径，必须在目标电脑重新构建 |
| `local/ladds/` | 不在 Git 里（已忽略）。要做 LaDDS 联调就整个目录拷过去；方式 B 会一起打包，不想带授权文件时加 `--exclude=./local` |
| 本机的基线安装区 `~/.local/share/usv_ros_motion_planning/base/install` | 不用拷，目标电脑的替代做法见 7.3 |
| `CLAUDE.md` 里的路径 | 写的是本机的 `/mnt/e/...` 和基线安装区；目标电脑也用 AI 助手时，改成那边的实际路径 |

脚本和 Python 文件由 `.gitattributes` 固定为 LF 换行。两种方式都会保持；如果中途用别的工具转过换行，见第 8 节。

## 4. 构建

在目标电脑的仓库根目录执行：

```bash
cd /mnt/d/usv_ros_motion_planning-ros2-humble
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
cd /mnt/d/usv_ros_motion_planning-ros2-humble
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

**Windows 10**：窗口靠 Windows 上的 VcXsrv 显示。

1. 安装 VcXsrv：`winget install marha.VcXsrv`，默认装到 `C:\Program Files\VcXsrv\`（装到别处时给脚本传 `-Vcxsrv`）。
2. 在仓库根目录的 PowerShell 里启动 X 服务器，任务栏出现 **X** 图标：

   ```powershell
   powershell -ExecutionPolicy Bypass -File scripts\start_sim_gui.ps1 -XServerOnly
   ```

3. 在 WSL 里启动，不加 `headless:=true`：

   ```bash
   source /opt/ros/humble/setup.bash && source install/setup.bash
   source /usr/share/gazebo/setup.sh
   ros2 launch sim_env main.launch.py world:=ocean
   ```

也可以去掉 `-XServerOnly`，一条命令同时开 X 服务器和仿真。

启动后看一眼 launch 输出里 `rviz2`、`gzclient` 有没有 `process has died`。仿真节点在窗口进程退出后照常运行，只看导航状态发现不了。两种常见原因：

- VcXsrv 没开，或者是用别的方式启动的、没带 `-ac`（关闭访问控制）。脚本发现 VcXsrv 已在运行就不会重启它，这时先从任务栏退出 VcXsrv，再跑一次脚本。
- Windows 防火墙拦了 `vcxsrv.exe`。首次启动弹窗时要允许；WSL 的虚拟网卡通常被归为公用网络。这一条是通用经验，本机没有留下当时的操作记录。

没有可用的显卡加速时，脚本有 `-SoftwareGl` 开关改用软件渲染，本机没有用过。

**Windows 11**：系统自带 WSLg，不开 VcXsrv 时 launch 会直接用它。本机是 Windows 10，这条路径没有验证过。

**原生 Ubuntu**：在桌面环境里直接启动即可，同样要先 `source /usr/share/gazebo/setup.sh`。

## 7. LaDDS 联调（可选）

链路是：LaDDS 联调工具 ⇄ Windows 中继（加载厂商 `LaDDS.dll`）⇄ 本机 TCP 17880 ⇄ WSL 里的 ROS 桥。Linux 版 SDK 在 Ubuntu 里创建句柄时报授权失败，所以默认走 Windows 中继，原因见[通信桥说明](../src/core/communication_module/usv_ladds_bridge/README.md)。

### 7.1 厂商 SDK 和授权

把本机的 `local\ladds\` 整个目录拷到目标仓库的同一位置（约 54 MB，含 `LaDDS.dll`、`ladds.lic`、依赖 DLL、`config\` 和联调工具 `IMQ.exe`）。中继按这个顺序找 DLL：`-LibraryPath` 参数 → 环境变量 `LADDS_LIBRARY_PATH` → `local\ladds\LaDDS.dll`。

仓库里没有记录授权是否绑定机器。换电脑后中继报 `LaDDS_Create returned 0`，就是授权、平台、工作目录或绑定 IP 的问题，需要找厂商；不要改授权文件的内容。

### 7.2 Windows 侧的 Python

中继用 Windows 上的 Python 运行，只用标准库，但必须是 **64 位**（本机用的是 3.12）。脚本按这个顺序找：`-PythonExe` 参数 → 一个本机特有的内置运行时（目标电脑上没有）→ `PATH` 里的 `python`。所以在目标电脑上装一个 64 位 Python 3 并加入 `PATH`，或者启动时传 `-PythonExe`。

### 7.3 基线安装区

LaDDS 启动和构建脚本会先找本机历史上留下的基线安装区 `~/.local/share/usv_ros_motion_planning/base/install`。目标电脑上没有它，这时脚本会自动处理（2026-10-14 起），**不用设置任何变量**：

- `start_ladds_route_sim.bash`、`start_ladds_single_leg_sim.bash`、`start_ladds_split_*.bash` 改用仓库自己的 `install/` 作为基线。第 4 节的全量构建已经包含全部 21 个包，同一个安装区加载两遍没有副作用。
- `build_ladds_route.bash` 不加载基线，直接在 `/opt/ros` 上增量构建这 10 个包，所以第 4 节的全量构建必须先做。

在 2026-10-14 之前的仓库副本里，这三个脚本还没有这个回退，运行时报 `ERROR: base install has no setup.bash: /root/.local/share/...`（路径随用户名不同）。这时拷入新版的这三个脚本，或者在 `~/.bashrc` 里加一行，把基线指到仓库自己的安装区：

```bash
export LADDS_BASE_INSTALL=/mnt/d/usv_ros_motion_planning-ros2-humble/install
```

本机核对过的只是脚本加载了哪些 `setup.bash`，没有在没有基线的电脑上把仿真完整跑一遍。之后的增量构建直接用第 4 节的 `colcon build --base-paths src --packages-select ...` 即可，不必用 `build_ladds_route.bash`。

### 7.4 启动顺序

Windows PowerShell，仓库根目录，保持运行：

```powershell
powershell -ExecutionPolicy Bypass -File scripts\start_ladds_route_relay.ps1
```

启动行末尾会打印 `TCP=<地址>:17880`。WSL 终端 1 启动仿真：

```bash
cd /mnt/d/usv_ros_motion_planning-ros2-humble
bash scripts/start_ladds_route_sim.bash --headless true
```

WSL 终端 2 启动航路适配器和桥：

```bash
cd /mnt/d/usv_ros_motion_planning-ros2-humble
bash scripts/start_ladds_route.bash      # 连不上时加 --relay-host <中继打印的地址>
```

两个脚本自己加载安装区，并默认使用 ROS 域 42、`ROS_LOCALHOST_ONLY=1`，终端里不用预先 `source` 任何安装区。之后用联调工具发 `0211`，报文格式、样例和 `0052`/`0053` 的含义见 [0211 多航点快速联调](ladds-multi-waypoint-quickstart.md)。

文档里出现的 `172.27.x.x` 是本机某次启动时的地址，每台电脑、每次重启都会变，以中继打印的为准。中继靠名为 `vEthernet (WSL...)` 的网卡确定监听地址；目标电脑上找不到或有多块时，用 `-ListenAddress` 指定。中继首次监听时 Windows 防火墙可能弹窗，要允许；本机没有为它改过防火墙规则。

## 8. 常见问题

| 现象 | 原因与处理 |
| --- | --- |
| `colcon build` 报包名重复，或构建出不认识的包 | 漏了 `--base-paths src`，收进了 `deliverables/` 里的旧副本 |
| 改了 YAML、world、URDF 没有变化 | launch 读安装区，重新构建对应的包。`src/user_config/user_config.yaml` 例外，它直接读源码 |
| bash 报 `$'\r': command not found` 或 `pipefail: invalid option name` | 脚本被转成了 CRLF 换行。重新检出，或 `sed -i 's/\r$//' 文件名` |
| `ERROR: base install has no setup.bash` | 脚本是 2026-10-14 之前的版本，或 `LADDS_BASE_INSTALL`、`--base-install` 指向了不存在的目录，见 7.3 |
| 带界面启动看不到窗口，导航状态却正常 | VcXsrv 没开或没带 `-ac`，见第 6 节 |
| `gzclient` 一启动就退出 | 没有 `source /usr/share/gazebo/setup.sh`，找不到着色器库 |
| 装了 Conda，`ros2 launch` 或节点报 Python 模块找不到 | Conda 的 Python 排在了系统 Python 前面，先 `conda deactivate` |
| 发了目标船不动 | 看 `navigation_status` 的 `state` 和 `reason`。任一模块重启后旧任务不会恢复，要重新发目标 |
| 中继报“未找到 LaDDS.dll” | `local\ladds\` 没拷过来，见 7.1 |
| 中继报“无法唯一确定 WSL 虚拟网卡” | 传 `-ListenAddress <Windows 侧 WSL 网卡的 IPv4>` |
| 中继报 `LaDDS_Create returned 0` | 授权、平台或工作目录问题，见 7.1 |
| `*_ros.py` 测试被跳过 | 没加载 `install/setup.bash`；跳过不算 ROS 集成通过 |

结束仿真一律在原终端按 `Ctrl+C`。不要用 `killall`、`pkill` 或 `scripts/killpro.sh` 批量结束进程，同一 ROS 域里也不要同时跑两套仿真。

## 9. 部署检查清单

- [ ] `wsl -l -v` 显示 `Ubuntu-22.04`，版本 2（原生 Ubuntu 跳过）
- [ ] `ros2 --help` 和 `gazebo --version`（应为 11.x）都能执行
- [ ] 代码已到位，且包含需要的未提交改动
- [ ] `colcon build --base-paths src ...` 21 个包全部完成
- [ ] 5.1 的算法测试通过
- [ ] 5.2 无界面仿真发目标后出现 `GOAL_REACHED`
- [ ] 需要界面时：RViz 和 Gazebo 窗口都出现，launch 输出里没有 `process has died`
- [ ] 需要 LaDDS 时：`local\ladds\` 已拷入，中继能启动并打印 `TCP=...`，`start_ladds_route_sim.bash` 不报 `base install has no setup.bash`，联调工具能收到 `0051` 心跳

更详细的日常用法见[项目 README](../README.md)和[三模块普通导航](distributed-navigation/README.md)。
